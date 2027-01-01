/**
 * @file ocpp_client.cpp
 * @brief OCPP 1.6J (JSON over WebSocket) client.
 *
 * Threading: only ocpp_task touches the socket. Every other task just queues a
 * call under s_lock. Outgoing calls are sent strictly one at a time, as OCPP-J
 * requires, and transaction messages stay queued across reconnects.
 * The queue is in RAM: it does not survive a reboot.
 */
#include "ocpp_client.h"
#include "ocpp_profiles.h"
#include "app_config.h"
#include "energy_meter.h"
#include "wifi_app.h"
#include "modem_4g.h"
#include "log_manager.h"
#include "meter_log.h"

#include "esp_log.h"
#include "esp_mac.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_transport.h"
#include "esp_transport_tcp.h"
#include "esp_transport_ssl.h"
#include "esp_transport_ws.h"
#include "esp_crt_bundle.h"
#include "mbedtls/base64.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include <ArduinoJson.h>
#include <deque>
#include <string>
#include <utility>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <sys/time.h>

static const char *TAG = "ocpp";

#define OCPP_RX_CHUNK          1024
#define OCPP_RX_MAX            16384     /* largest message accepted from the CSMS */
#define OCPP_QUEUE_MAX         32
#define OCPP_CALL_TIMEOUT_MS   30000
#define OCPP_TX_ATTEMPTS       3         /* TransactionMessageAttempts */
#define OCPP_TX_RETRY_MS       10000     /* TransactionMessageRetryInterval */
#define OCPP_RESET_WAIT_MS     10000
#define OCPP_METER_GRACE_MS    30000     /* time the meter gets to start after boot */
#define OCPP_IDTAG_LEN         20

typedef enum {
    CALL_OTHER = 0,
    CALL_BOOT,
    CALL_HEARTBEAT,
    CALL_METER,
    CALL_AUTHORIZE,
    CALL_START_TX,
    CALL_STOP_TX,
} call_kind_t;

struct OcppCall {
    call_kind_t  kind     = CALL_OTHER;
    const char  *action   = "";          /* always a string literal */
    std::string  payload;                /* serialized JSON object */
    uint32_t     local_tx = 0;           /* which local session a transaction message belongs to */
    int          attempts = 0;
    bool         triggered = false;      /* asked for by TriggerMessage: allowed before Boot is accepted */
};

/* One charging session. local_id exists at once, tx_id only after the CSMS answers. */
struct Session {
    bool     active     = false;
    uint32_t local_id   = 0;
    bool     has_tx_id  = false;
    int32_t  tx_id      = 0;
    int64_t  started_at = 0;
    char     id_tag[OCPP_IDTAG_LEN + 1] = {0};
};

static SemaphoreHandle_t      s_lock      = NULL;   /* recursive; guards everything below */
static ocpp_status_t          s_st;
static ocpp_profile_store_t   s_profiles;
static Session                s_sess;
static uint32_t               s_next_local_tx = 1;
static std::deque<OcppCall>   s_queue;
static std::deque<std::string> s_replies;
static OcppCall               s_inflight;
static bool                   s_inflight_valid = false;
static char                   s_inflight_id[16];
static int64_t                s_inflight_ms   = 0;
static int64_t                s_tx_retry_at   = 0;
static int                    s_timeouts      = 0;
static uint32_t               s_msg_seq       = 1;
static uint32_t               s_hb_interval_s = 60;
static uint32_t               s_mv_interval_s = 15;
static uint32_t               s_boot_retry_s  = 60;
static bool                   s_simulate      = false;
static bool                   s_unavail_pending = false;
static char                   s_fault[24]     = "NoError";
static int64_t                s_reset_at      = 0;   /* 0 = no reset requested */
static volatile bool          s_reconnect_req = false;

/* Owned by ocpp_task only */
static esp_transport_handle_t s_ws      = NULL;
static esp_transport_handle_t s_base_tp = NULL;

class Lock {
public:
    Lock()  { xSemaphoreTakeRecursive(s_lock, portMAX_DELAY); }
    ~Lock() { xSemaphoreGiveRecursive(s_lock); }
    Lock(const Lock &) = delete;
    Lock &operator=(const Lock &) = delete;
};

static int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

static void copy_str(char *dst, size_t sz, const char *src)
{
    snprintf(dst, sz, "%s", src ? src : "");
}

static void format_iso8601_utc(char *out, size_t len, time_t t)
{
    struct tm tm_utc;
    gmtime_r(&t, &tm_utc);
    strftime(out, len, "%Y-%m-%dT%H:%M:%SZ", &tm_utc);
}

static std::string iso_now(void)
{
    char ts[32];
    format_iso8601_utc(ts, sizeof(ts), time(NULL));
    return ts;
}

/* Follow the CSMS clock only when ours is clearly wrong, so it does not fight NTP */
static void sync_time_from_iso(const char *iso)
{
    int64_t epoch = ocpp_parse_iso8601(iso);
    if (epoch < 1700000000) return;
    int64_t diff = epoch - (int64_t)time(NULL);
    if (diff > -10 && diff < 10) return;
    struct timeval tv = {};
    tv.tv_sec = (time_t)epoch;
    settimeofday(&tv, NULL);
    ESP_LOGI(TAG, "Clock set from CSMS: %s", iso);
}

static uint8_t site_phases(void)
{
    app_config_t cfg;
    app_config_get(&cfg);
    return cfg.phase_count;
}

/* ---- Queueing (any task) ------------------------------------------------ */

static bool is_tx_call(call_kind_t k) { return k == CALL_START_TX || k == CALL_STOP_TX; }

static esp_err_t queue_call(call_kind_t kind, const char *action, const JsonDocument &payload,
                            uint32_t local_tx = 0, bool triggered = false)
{
    Lock l;
    if (!is_tx_call(kind)) {
        if (!s_st.connected) return ESP_ERR_INVALID_STATE;
        /* A newer sample replaces one still waiting, so a slow link cannot build a backlog */
        if (kind == CALL_METER || kind == CALL_HEARTBEAT) {
            for (auto it = s_queue.begin(); it != s_queue.end();) {
                if (it->kind == kind && !it->triggered) it = s_queue.erase(it);
                else ++it;
            }
        }
        if (s_queue.size() >= OCPP_QUEUE_MAX) return ESP_ERR_NO_MEM;
    }

    OcppCall c;
    c.kind      = kind;
    c.action    = action;
    c.local_tx  = local_tx;
    c.triggered = triggered;
    serializeJson(payload, c.payload);
    if (c.payload.empty() || c.payload == "null") c.payload = "{}";
    /* Boot goes first: nothing else may be sent until it is accepted */
    if (kind == CALL_BOOT) s_queue.push_front(std::move(c));
    else                   s_queue.push_back(std::move(c));
    return ESP_OK;
}

static esp_err_t queue_boot(bool triggered)
{
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    char serial[13];
    snprintf(serial, sizeof(serial), "%02X%02X%02X%02X%02X%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    JsonDocument p;
    p["chargePointVendor"]       = "ThivankaEMS";
    p["chargePointModel"]        = "EMS_t1-ESP32S3";
    p["firmwareVersion"]         = "1.1.0-ocpp16j";
    p["chargePointSerialNumber"] = serial;
    return queue_call(CALL_BOOT, "BootNotification", p, 0, triggered);
}

static esp_err_t queue_heartbeat(bool triggered)
{
    JsonDocument p;
    p.to<JsonObject>();
    return queue_call(CALL_HEARTBEAT, "Heartbeat", p, 0, triggered);
}

static esp_err_t queue_status(int connector_id, const char *status, const char *error_code,
                              const char *info, bool triggered)
{
    JsonDocument p;
    p["connectorId"] = connector_id;
    p["status"]      = status;
    p["errorCode"]   = error_code;
    if (info && info[0]) p["info"] = info;
    p["timestamp"]   = iso_now();
    return queue_call(CALL_OTHER, "StatusNotification", p, 0, triggered);
}

/* Report connector 1 from the current state; the single place that decides it */
static esp_err_t report_state(bool triggered = false)
{
    Lock l;
    bool fault = strcmp(s_fault, "NoError") != 0;
    const char *status = fault              ? "Faulted"
                         : s_sess.active    ? (s_sess.has_tx_id ? "Charging" : "Preparing")
                         : s_st.available   ? "Available"
                                            : "Unavailable";
    copy_str(s_st.last_status, sizeof(s_st.last_status), status);
    copy_str(s_st.last_error, sizeof(s_st.last_error), s_fault);
    return queue_status(1, status, s_fault,
                        strcmp(s_fault, "OtherError") == 0 ? "Mains lost or out of range" : NULL,
                        triggered);
}

static esp_err_t queue_meter_values(bool triggered)
{
    energy_meter_snapshot_t m = {};
    if (!energy_meter_get(&m) || !m.valid) return ESP_ERR_NOT_FOUND;   /* never send stale readings */
    const uint8_t phases = site_phases();

    JsonDocument p;
    p["connectorId"] = 1;
    {
        Lock l;
        if (s_sess.active && s_sess.has_tx_id) p["transactionId"] = s_sess.tx_id;
    }
    JsonObject entry = p["meterValue"].to<JsonArray>().add<JsonObject>();
    entry["timestamp"] = iso_now();
    JsonArray sv = entry["sampledValue"].to<JsonArray>();

    auto add_val = [&](const char *meas, const char *unit, const char *phase, double val, int dec) {
        JsonObject o = sv.add<JsonObject>();
        char buf[24];
        snprintf(buf, sizeof(buf), "%.*f", dec, val);
        o["value"]     = buf;
        o["context"]   = triggered ? "Trigger" : "Sample.Periodic";
        o["measurand"] = meas;
        if (phase) o["phase"] = phase;
        if (unit)  o["unit"]  = unit;    /* 1.6 defines no unit for Frequency or Power.Factor */
    };

    add_val("Energy.Active.Import.Register", "Wh", nullptr, (double)m.data.total_energy_kwh * 1000.0, 0);
    add_val(m.exporting ? "Power.Active.Export" : "Power.Active.Import", "W", nullptr,
            (double)m.data.total_active_power_w, 0);
    static const char *const V_PH[3] = { "L1-N", "L2-N", "L3-N" };
    static const char *const I_PH[3] = { "L1", "L2", "L3" };
    const float volts[3] = { m.data.voltage_a, m.data.voltage_b, m.data.voltage_c };
    const float amps[3]  = { m.data.current_a, m.data.current_b, m.data.current_c };
    for (int i = 0; i < phases; i++) add_val("Voltage", "V", V_PH[i], (double)volts[i], 1);
    for (int i = 0; i < phases; i++) {
        add_val((m.phase_export_mask & (1 << i)) ? "Current.Export" : "Current.Import",
                "A", I_PH[i], (double)amps[i], 2);
    }
    add_val("Power.Factor", nullptr, nullptr, (double)m.data.power_factor_total, 2);
    add_val("Frequency",    nullptr, nullptr, (double)m.data.voltage_frequency, 2);

    return queue_call(CALL_METER, "MeterValues", p, 0, triggered);
}

/* Last known register: an old reading is still the best value for a bill, zero never is */
static uint32_t energy_register_wh(void)
{
    energy_meter_snapshot_t m = {};
    energy_meter_get(&m);
    return m.has_data ? (uint32_t)((double)m.data.total_energy_kwh * 1000.0 + 0.5) : 0;
}

/* ---- Sessions ----------------------------------------------------------- */

static void begin_session(const char *id_tag)
{
    Lock l;
    s_sess = Session();
    s_sess.active     = true;
    s_sess.local_id   = s_next_local_tx++;
    s_sess.started_at = (int64_t)time(NULL);
    copy_str(s_sess.id_tag, sizeof(s_sess.id_tag), id_tag);

    JsonDocument p;
    p["connectorId"] = 1;
    p["idTag"]       = s_sess.id_tag;
    p["meterStart"]  = energy_register_wh();
    p["timestamp"]   = iso_now();
    queue_call(CALL_START_TX, "StartTransaction", p, s_sess.local_id);
    report_state();
}

static esp_err_t end_session(const char *reason)
{
    Lock l;
    if (!s_sess.active) return ESP_ERR_INVALID_STATE;

    /* transactionId is filled in when the message is sent: it may not be known yet */
    JsonDocument p;
    if (s_sess.has_tx_id) p["transactionId"] = s_sess.tx_id;
    p["meterStop"] = energy_register_wh();
    p["timestamp"] = iso_now();
    p["idTag"]     = s_sess.id_tag;
    if (reason && reason[0]) p["reason"] = reason;
    queue_call(CALL_STOP_TX, "StopTransaction", p, s_sess.local_id);

    s_sess = Session();
    s_st.active_tx_id = 0;
    ocpp_purpose_t tx_profile = OCPP_PURPOSE_TX;     /* TxProfiles end with their transaction */
    ocpp_profiles_clear(&s_profiles, NULL, NULL, &tx_profile, NULL);
    if (s_unavail_pending) {
        s_unavail_pending = false;
        s_st.available = false;
    }
    report_state();
    return ESP_OK;
}

static ocpp_limit_t limit_at(int64_t t)
{
    ocpp_session_t tx = {};
    tx.active     = s_sess.active;
    tx.tx_id      = s_sess.tx_id;
    tx.started_at = s_sess.started_at;
    return ocpp_profiles_limit_at(&s_profiles, &tx, t, site_phases());
}

static void update_limit(void)
{
    Lock l;
    ocpp_limit_t lim = limit_at((int64_t)time(NULL));
    s_st.profile_active = lim.active;
    s_st.limit_amps     = lim.active ? lim.amps   : 0.0f;
    s_st.limit_watts    = lim.active ? lim.watts  : 0.0f;
    s_st.limit_phases   = lim.active ? lim.phases : 3;
}

/* ---- Replies to our calls ------------------------------------------------ */

/* A StartTransaction answer gives every message of that session its real id */
static void assign_tx_id(uint32_t local_tx, int32_t tx_id)
{
    for (auto &c : s_queue) {
        if (c.kind != CALL_STOP_TX || c.local_tx != local_tx) continue;
        JsonDocument d;
        deserializeJson(d, c.payload);
        d["transactionId"] = tx_id;
        c.payload.clear();
        serializeJson(d, c.payload);
    }
    if (s_sess.active && s_sess.local_id == local_tx) {
        s_sess.has_tx_id  = true;
        s_sess.tx_id      = tx_id;
        s_st.active_tx_id = tx_id;
    }
}

/* The CSMS will never know this transaction, so a queued stop for it is meaningless */
static void drop_session_messages(uint32_t local_tx)
{
    for (auto it = s_queue.begin(); it != s_queue.end();) {
        if (is_tx_call(it->kind) && it->local_tx == local_tx) it = s_queue.erase(it);
        else ++it;
    }
    if (s_sess.active && s_sess.local_id == local_tx) {
        s_sess = Session();
        s_st.active_tx_id = 0;
        report_state();
    }
}

/* Error or timeout: transaction messages are retried, everything else is dropped */
static void call_failed(OcppCall &c, const char *why)
{
    ESP_LOGW(TAG, "%s failed: %s", c.action, why);
    if (!is_tx_call(c.kind)) return;
    if (++c.attempts < OCPP_TX_ATTEMPTS) {
        s_tx_retry_at = now_ms() + (int64_t)OCPP_TX_RETRY_MS * c.attempts;
        s_queue.push_front(std::move(c));
        return;
    }
    log_mgr_event(LOG_LVL_ERR, "OCPP", "%s dropped after %d attempts (%s)", c.action, OCPP_TX_ATTEMPTS, why);
    if (c.kind == CALL_START_TX) drop_session_messages(c.local_tx);
}

static void on_call_result(const char *msg_id, JsonVariant payload)
{
    if (!s_inflight_valid || strcmp(msg_id, s_inflight_id) != 0) return;   /* late or unknown */
    OcppCall c = std::move(s_inflight);
    s_inflight_valid = false;
    s_timeouts = 0;

    switch (c.kind) {
    case CALL_BOOT: {
        const char *status = payload["status"] | "Rejected";
        uint32_t interval  = payload["interval"] | 0U;
        if (interval > 86400U) interval = 86400U;
        sync_time_from_iso(payload["currentTime"] | "");
        bool was_accepted = s_st.boot_accepted;
        s_st.boot_accepted = (strcmp(status, "Accepted") == 0);
        if (s_st.boot_accepted) {
            if (interval > 0) s_hb_interval_s = interval;
        } else {
            s_boot_retry_s = interval >= 10 ? interval : 60;
        }
        log_mgr_event(s_st.boot_accepted ? LOG_LVL_INFO : LOG_LVL_WARN,
                      "OCPP", "BootNotification: %.16s", status);
        if (s_st.boot_accepted && !was_accepted) {
            queue_status(0, s_st.available ? "Available" : "Unavailable", "NoError", NULL, false);
            report_state();
        }
        break;
    }
    case CALL_HEARTBEAT:
        sync_time_from_iso(payload["currentTime"] | "");
        break;
    case CALL_AUTHORIZE: {
        JsonDocument req;
        deserializeJson(req, c.payload);
        const char *tag    = req["idTag"] | "";
        const char *status = payload["idTagInfo"]["status"] | "Invalid";
        log_mgr_event(LOG_LVL_INFO, "OCPP", "Authorize %s: %.16s", tag, status);
        if (strcmp(status, "Accepted") == 0 && !s_sess.active && s_st.available && s_simulate) {
            begin_session(tag);
        }
        break;
    }
    case CALL_START_TX: {
        if (!payload["transactionId"].is<int32_t>()) {
            call_failed(c, "no transactionId in reply");
            break;
        }
        int32_t tx_id = payload["transactionId"];
        assign_tx_id(c.local_tx, tx_id);
        const char *status = payload["idTagInfo"]["status"] | "Invalid";
        log_mgr_event(LOG_LVL_INFO, "OCPP", "StartTransaction %ld: %.16s", (long)tx_id, status);
        if (s_sess.active && s_sess.local_id == c.local_tx) {
            if (strcmp(status, "Accepted") == 0) report_state();
            else                                 end_session("DeAuthorized");
        }
        break;
    }
    default:
        break;
    }
}

/* ---- Calls from the CSMS -------------------------------------------------- */

static void reply(const char *msg_id, const JsonDocument &payload)
{
    JsonDocument f;
    f[0] = 3;
    f[1] = msg_id;
    f[2] = payload;
    std::string out;
    serializeJson(f, out);
    s_replies.push_back(std::move(out));
}

static void reply_status(const char *msg_id, const char *status)
{
    JsonDocument r;
    r["status"] = status;
    reply(msg_id, r);
}

static void reply_error(const char *msg_id, const char *code, const char *desc)
{
    JsonDocument f;
    f[0] = 4;
    f[1] = msg_id;
    f[2] = code;
    f[3] = desc;
    f[4].to<JsonObject>();
    std::string out;
    serializeJson(f, out);
    s_replies.push_back(std::move(out));
}

/* Fixed Core-profile keys. HeartbeatInterval and MeterValueSampleInterval are handled separately. */
static const struct { const char *key; const char *value; } RO_KEYS[] = {
    { "AuthorizeRemoteTxRequests",       "false" },
    { "ClockAlignedDataInterval",        "0" },
    { "ConnectionTimeOut",               "60" },
    { "ConnectorPhaseRotation",          "1.RST" },
    { "GetConfigurationMaxKeys",         "50" },
    { "LocalAuthorizeOffline",           "false" },
    { "LocalPreAuthorize",               "false" },
    { "MeterValuesAlignedData",          "" },
    { "MeterValuesSampledData",          "Energy.Active.Import.Register,Power.Active.Import,Voltage,Current.Import,Power.Factor,Frequency" },
    { "NumberOfConnectors",              "1" },
    { "ResetRetries",                    "0" },
    { "StopTransactionOnEVSideDisconnect", "true" },
    { "StopTransactionOnInvalidId",      "true" },
    { "StopTxnAlignedData",              "" },
    { "StopTxnSampledData",              "" },
    { "SupportedFeatureProfiles",        "Core,SmartCharging,RemoteTrigger" },
    { "TransactionMessageAttempts",      "3" },
    { "TransactionMessageRetryInterval", "10" },
    { "UnlockConnectorOnEVSideDisconnect", "false" },
    { "ChargeProfileMaxStackLevel",      "7" },
    { "ChargingScheduleAllowedChargingRateUnit", "Current,Power" },
    { "ChargingScheduleMaxPeriods",      "24" },
    { "MaxChargingProfilesInstalled",    "8" },
};
static_assert(OCPP_MAX_STACK_LEVEL == 7 && OCPP_MAX_PERIODS == 24 && OCPP_MAX_PROFILES == 8 &&
              OCPP_TX_ATTEMPTS == 3 && OCPP_TX_RETRY_MS == 10000, "update RO_KEYS");

static void on_get_configuration(const char *msg_id, JsonVariant payload)
{
    JsonDocument r;
    JsonArray known   = r["configurationKey"].to<JsonArray>();
    JsonArray unknown = r["unknownKey"].to<JsonArray>();

    auto add_kv = [&](const char *k, const char *v, bool ro) {
        JsonObject o = known.add<JsonObject>();
        o["key"]      = k;
        o["readonly"] = ro;
        o["value"]    = v;
    };
    /* NULL = all keys. Returns false when a named key does not exist. */
    auto emit = [&](const char *want) {
        bool hit = false;
        char buf[16];
        if (!want || strcmp(want, "HeartbeatInterval") == 0) {
            snprintf(buf, sizeof(buf), "%lu", (unsigned long)s_hb_interval_s);
            add_kv("HeartbeatInterval", buf, false);
            hit = true;
        }
        if (!want || strcmp(want, "MeterValueSampleInterval") == 0) {
            snprintf(buf, sizeof(buf), "%lu", (unsigned long)s_mv_interval_s);
            add_kv("MeterValueSampleInterval", buf, false);
            hit = true;
        }
        for (const auto &e : RO_KEYS) {
            if (!want || strcmp(want, e.key) == 0) {
                add_kv(e.key, e.value, true);
                hit = true;
            }
        }
        return hit;
    };

    JsonArray keys = payload["key"];
    if (keys.size() == 0) {
        emit(NULL);
    } else {
        for (JsonVariant k : keys) {
            const char *name = k | "";
            if (!emit(name)) unknown.add(name);
        }
    }
    reply(msg_id, r);
}

static void on_change_configuration(const char *msg_id, JsonVariant payload)
{
    const char *key = payload["key"] | "";
    const char *val = payload["value"] | "";
    const char *res = "NotSupported";

    bool hb = strcmp(key, "HeartbeatInterval") == 0;
    bool mv = strcmp(key, "MeterValueSampleInterval") == 0;
    if (hb || mv) {
        char *end = NULL;
        long v = strtol(val, &end, 10);
        res = "Rejected";
        if (end != val && *end == '\0' && v >= 5 && v <= 3600) {
            ocpp_config_t ocfg;
            app_config_ocpp_get(&ocfg);
            if (hb) { s_hb_interval_s = (uint32_t)v; ocfg.heartbeat_s      = (uint16_t)v; }
            else    { s_mv_interval_s = (uint32_t)v; ocfg.meter_interval_s = (uint16_t)v; }
            if (app_config_ocpp_set(&ocfg) == ESP_OK) res = "Accepted";
        }
    } else {
        for (const auto &e : RO_KEYS) {
            if (strcmp(key, e.key) == 0) { res = "Rejected"; break; }
        }
    }
    reply_status(msg_id, res);
}

static bool purpose_from_str(const char *s, ocpp_purpose_t *out)
{
    if      (strcmp(s, "ChargePointMaxProfile") == 0) *out = OCPP_PURPOSE_CP_MAX;
    else if (strcmp(s, "TxDefaultProfile") == 0)      *out = OCPP_PURPOSE_TX_DEFAULT;
    else if (strcmp(s, "TxProfile") == 0)             *out = OCPP_PURPOSE_TX;
    else return false;
    return true;
}

/* Returns false when a field is missing or malformed; ocpp_profiles_set() does the range checks */
static bool parse_profile(JsonVariant prof, int connector_id, ocpp_profile_t *out)
{
    memset(out, 0, sizeof(*out));
    JsonVariant sched = prof["chargingSchedule"];
    JsonArray periods = sched["chargingSchedulePeriod"];
    if (!prof["chargingProfileId"].is<int32_t>() || !prof["stackLevel"].is<int>()) return false;
    if (periods.size() == 0 || periods.size() > OCPP_MAX_PERIODS) return false;
    if (!purpose_from_str(prof["chargingProfilePurpose"] | "", &out->purpose)) return false;

    const char *kind = prof["chargingProfileKind"] | "";
    if      (strcmp(kind, "Absolute") == 0)  out->kind = OCPP_KIND_ABSOLUTE;
    else if (strcmp(kind, "Recurring") == 0) out->kind = OCPP_KIND_RECURRING;
    else if (strcmp(kind, "Relative") == 0)  out->kind = OCPP_KIND_RELATIVE;
    else return false;
    if (out->kind == OCPP_KIND_RECURRING) {
        const char *rec = prof["recurrencyKind"] | "";
        if      (strcmp(rec, "Daily") == 0)  out->recurrence_s = 86400;
        else if (strcmp(rec, "Weekly") == 0) out->recurrence_s = 7 * 86400;
        else return false;
    }

    const char *unit = sched["chargingRateUnit"] | "";
    if      (strcmp(unit, "W") == 0) out->unit_watts = true;
    else if (strcmp(unit, "A") != 0) return false;

    /* A date that is present but unreadable must not silently become "no date" */
    auto read_date = [](JsonVariant v, int64_t *dst) {
        if (v.isNull()) return true;
        *dst = ocpp_parse_iso8601(v | "");
        return *dst != 0;
    };
    if (!read_date(prof["validFrom"], &out->valid_from) ||
        !read_date(prof["validTo"], &out->valid_to) ||
        !read_date(sched["startSchedule"], &out->start_schedule)) return false;

    out->id           = prof["chargingProfileId"];
    out->stack_level  = prof["stackLevel"];
    out->tx_id        = prof["transactionId"] | 0;
    out->duration_s   = sched["duration"] | 0;
    out->connector_id = connector_id;
    out->received_at  = (int64_t)time(NULL);
    for (JsonVariant per : periods) {
        if (!per["startPeriod"].is<int32_t>() || !per["limit"].is<float>()) return false;
        ocpp_period_t *q = &out->periods[out->period_count++];
        q->start_s = per["startPeriod"];
        q->limit   = per["limit"];
        int ph     = per["numberPhases"] | 3;
        q->phases  = (ph >= 1 && ph <= 3) ? (uint8_t)ph : 0;   /* 0 fails validation */
    }
    return true;
}

static void on_set_charging_profile(const char *msg_id, JsonVariant payload)
{
    static ocpp_profile_t prof;    /* large; only used under s_lock */
    int cid = payload["connectorId"] | -1;
    bool ok = cid >= 0 && cid <= 1 && parse_profile(payload["csChargingProfiles"], cid, &prof);
    if (ok && prof.purpose == OCPP_PURPOSE_TX) {
        ok = s_sess.active && (prof.tx_id == 0 || prof.tx_id == s_sess.tx_id);
    }
    ok = ok && ocpp_profiles_set(&s_profiles, &prof);
    update_limit();
    if (ok) {
        log_mgr_event(LOG_LVL_INFO, "OCPP", "Charging profile %ld set, limit now %.1f A",
                      (long)prof.id, s_st.profile_active ? s_st.limit_amps : -1.0f);
    } else {
        log_mgr_event(LOG_LVL_WARN, "OCPP", "Charging profile rejected");
    }
    reply_status(msg_id, ok ? "Accepted" : "Rejected");
}

static void on_clear_charging_profile(const char *msg_id, JsonVariant payload)
{
    int32_t id = payload["id"] | 0;
    int cid    = payload["connectorId"] | 0;
    int stack  = payload["stackLevel"] | 0;
    ocpp_purpose_t purpose = OCPP_PURPOSE_CP_MAX;
    bool has_purpose = !payload["chargingProfilePurpose"].isNull();
    if (has_purpose && !purpose_from_str(payload["chargingProfilePurpose"] | "", &purpose)) {
        reply_error(msg_id, "PropertyConstraintViolation", "chargingProfilePurpose");
        return;
    }
    int n = ocpp_profiles_clear(&s_profiles,
                                payload["id"].isNull() ? NULL : &id,
                                payload["connectorId"].isNull() ? NULL : &cid,
                                has_purpose ? &purpose : NULL,
                                payload["stackLevel"].isNull() ? NULL : &stack);
    update_limit();
    reply_status(msg_id, n > 0 ? "Accepted" : "Unknown");
}

static void on_get_composite_schedule(const char *msg_id, JsonVariant payload)
{
    int cid      = payload["connectorId"] | -1;
    int duration = payload["duration"] | 0;
    if (cid < 0 || cid > 1 || duration <= 0) {
        reply_status(msg_id, "Rejected");
        return;
    }
    if (duration > 86400) duration = 86400;
    bool watts = strcmp(payload["chargingRateUnit"] | "A", "W") == 0;

    /* Where no profile applies, report the site's configured maximum */
    app_config_t cfg;
    app_config_get(&cfg);
    const int64_t start = (int64_t)time(NULL);
    auto value_at = [&](int off, uint8_t *ph) {
        ocpp_limit_t l = limit_at(start + off);
        *ph = l.active ? l.phases : cfg.phase_count;
        if (!l.active) return watts ? cfg.over_curr_a * OCPP_NOMINAL_VOLTS * (float)cfg.phase_count
                                    : cfg.over_curr_a;
        return watts ? l.watts : l.amps;
    };

    JsonDocument r;
    r["status"]        = "Accepted";
    r["connectorId"]   = cid;
    char ts[32];
    format_iso8601_utc(ts, sizeof(ts), (time_t)start);
    r["scheduleStart"] = ts;
    JsonObject cs = r["chargingSchedule"].to<JsonObject>();
    cs["duration"]         = duration;
    cs["chargingRateUnit"] = watts ? "W" : "A";
    JsonArray arr = cs["chargingSchedulePeriod"].to<JsonArray>();

    float   last = -1.0f;
    uint8_t last_ph = 0;
    int     count = 0;
    auto add = [&](int off, float v, uint8_t ph) {
        JsonObject o = arr.add<JsonObject>();
        o["startPeriod"]  = off;
        o["limit"]        = roundf(v * 10.0f) / 10.0f;
        o["numberPhases"] = ph;
        last = v;
        last_ph = ph;
        count++;
    };
    uint8_t ph;
    float v = value_at(0, &ph);
    add(0, v, ph);
    for (int prev = 0; prev < duration && count < OCPP_MAX_PERIODS;) {
        int next = prev + 60 < duration ? prev + 60 : duration;
        v = value_at(next, &ph);
        if (v != last || ph != last_ph) {
            /* changed within this minute: find the exact second */
            for (int t = prev + 1; t <= next && t < duration; t++) {
                v = value_at(t, &ph);
                if (v != last || ph != last_ph) { add(t, v, ph); break; }
            }
        }
        prev = next;
    }
    reply(msg_id, r);
}

static void on_trigger_message(const char *msg_id, JsonVariant payload)
{
    const char *req = payload["requestedMessage"] | "";
    int cid = payload["connectorId"] | 1;
    bool boot = strcmp(req, "BootNotification") == 0, hb = strcmp(req, "Heartbeat") == 0;
    bool mv = strcmp(req, "MeterValues") == 0, st = strcmp(req, "StatusNotification") == 0;
    if (!boot && !hb && !mv && !st) {
        reply_status(msg_id, "NotImplemented");
        return;
    }
    if (cid < 0 || cid > 1) {
        reply_status(msg_id, "Rejected");
        return;
    }
    /* Replies are always sent before queued calls, which is the order OCPP asks for */
    esp_err_t err = boot ? queue_boot(true)
                    : hb ? queue_heartbeat(true)
                    : mv ? queue_meter_values(true)
                    : cid == 0 ? queue_status(0, s_st.available ? "Available" : "Unavailable", "NoError", NULL, true)
                               : report_state(true);
    reply_status(msg_id, err == ESP_OK ? "Accepted" : "Rejected");
}

static void on_inbound_call(const char *msg_id, const char *action, JsonVariant payload)
{
    ESP_LOGI(TAG, "CSMS call: %s (id=%s)", action, msg_id);

    if (strcmp(action, "GetConfiguration") == 0) {
        on_get_configuration(msg_id, payload);
    } else if (strcmp(action, "ChangeConfiguration") == 0) {
        on_change_configuration(msg_id, payload);
    } else if (strcmp(action, "SetChargingProfile") == 0) {
        on_set_charging_profile(msg_id, payload);
    } else if (strcmp(action, "ClearChargingProfile") == 0) {
        on_clear_charging_profile(msg_id, payload);
    } else if (strcmp(action, "GetCompositeSchedule") == 0) {
        on_get_composite_schedule(msg_id, payload);
    } else if (strcmp(action, "TriggerMessage") == 0) {
        on_trigger_message(msg_id, payload);
    } else if (strcmp(action, "Reset") == 0) {
        reply_status(msg_id, "Accepted");
        end_session(strcmp(payload["type"] | "", "Hard") == 0 ? "HardReset" : "SoftReset");
        s_reset_at = now_ms();
    } else if (strcmp(action, "ChangeAvailability") == 0) {
        bool operative = strcmp(payload["type"] | "", "Operative") == 0;
        if (!operative && s_sess.active) {
            s_unavail_pending = true;
            reply_status(msg_id, "Scheduled");
        } else {
            s_unavail_pending = false;
            s_st.available = operative;
            reply_status(msg_id, "Accepted");
            report_state();
        }
    } else if (strcmp(action, "RemoteStartTransaction") == 0) {
        /* The EMS does not drive a charger yet. Accepting would tell the CSMS that a car is
         * charging when nothing is, so only the explicit test mode accepts. */
        const char *tag = payload["idTag"] | "";
        bool ok = s_simulate && s_st.available && !s_sess.active && tag[0];
        reply_status(msg_id, ok ? "Accepted" : "Rejected");
        if (ok) begin_session(tag);
    } else if (strcmp(action, "RemoteStopTransaction") == 0) {
        bool ok = s_sess.active && s_sess.has_tx_id && payload["transactionId"].is<int32_t>() &&
                  payload["transactionId"].as<int32_t>() == s_sess.tx_id;
        reply_status(msg_id, ok ? "Accepted" : "Rejected");
        if (ok) end_session("Remote");
    } else if (strcmp(action, "UnlockConnector") == 0) {
        reply_status(msg_id, "NotSupported");      /* no connector lock on this hardware */
    } else if (strcmp(action, "ClearCache") == 0) {
        reply_status(msg_id, "Rejected");          /* no authorization cache */
    } else if (strcmp(action, "DataTransfer") == 0) {
        reply_status(msg_id, "UnknownVendorId");
    } else {
        reply_error(msg_id, "NotImplemented", "Action not supported");
    }
}

static void handle_ws_message(const std::string &text)
{
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, text);
    if (err || !doc.is<JsonArray>()) {
        ESP_LOGW(TAG, "Ignoring malformed message (%u bytes): %s", (unsigned)text.size(), err.c_str());
        return;
    }

    Lock l;
    s_st.rx_msgs++;
    int type = doc[0] | 0;
    const char *msg_id = doc[1] | "";
    if (type == 2) {
        on_inbound_call(msg_id, doc[2] | "", doc[3]);
    } else if (type == 3) {
        on_call_result(msg_id, doc[2]);
    } else if (type == 4 && s_inflight_valid && strcmp(msg_id, s_inflight_id) == 0) {
        OcppCall c = std::move(s_inflight);
        s_inflight_valid = false;
        s_timeouts = 0;
        if (c.kind == CALL_BOOT) s_boot_retry_s = 60;
        call_failed(c, doc[2] | "CALLERROR");
    }
}

/* ---- Connection (ocpp_task only) ------------------------------------------ */

static bool parse_ws_url(const char *url, const char *cp_id,
                         bool *is_wss, char *host, size_t host_sz,
                         int *port, char *path, size_t path_sz)
{
    if (!url || !url[0]) return false;
    const char *p = NULL;
    if (strncmp(url, "wss://", 6) == 0) {
        *is_wss = true;
        *port   = 443;
        p       = url + 6;
    } else if (strncmp(url, "ws://", 5) == 0) {
        *is_wss = false;
        *port   = 80;
        p       = url + 5;
    } else {
        return false;
    }

    const char *slash = strchr(p, '/');
    const char *colon = strchr(p, ':');
    if (colon && (!slash || colon < slash)) {
        size_t hlen = (size_t)(colon - p);
        if (hlen == 0 || hlen >= host_sz) return false;
        memcpy(host, p, hlen);
        host[hlen] = '\0';
        *port = atoi(colon + 1);
        if (*port <= 0) *port = *is_wss ? 443 : 80;
    } else {
        size_t hlen = slash ? (size_t)(slash - p) : strlen(p);
        if (hlen == 0 || hlen >= host_sz) return false;
        memcpy(host, p, hlen);
        host[hlen] = '\0';
    }

    const char *raw_path = slash ? slash : "/";
    if (cp_id && cp_id[0] && strstr(raw_path, cp_id) == NULL) {
        size_t plen = strlen(raw_path);
        if (plen > 0 && raw_path[plen - 1] == '/') {
            snprintf(path, path_sz, "%s%s", raw_path, cp_id);
        } else {
            snprintf(path, path_sz, "%s/%s", raw_path, cp_id);
        }
    } else {
        snprintf(path, path_sz, "%s", raw_path);
    }
    return true;
}

static void close_transport(void)
{
    {
        Lock l;
        s_st.connected     = false;
        s_st.boot_accepted = false;
        s_timeouts         = 0;
        s_replies.clear();
        /* An unanswered transaction message goes back to the front; the rest is stale by now */
        if (s_inflight_valid && is_tx_call(s_inflight.kind)) s_queue.push_front(std::move(s_inflight));
        s_inflight_valid = false;
        for (auto it = s_queue.begin(); it != s_queue.end();) {
            if (is_tx_call(it->kind)) ++it;
            else it = s_queue.erase(it);
        }
    }
    if (s_ws) {
        esp_transport_close(s_ws);
        esp_transport_destroy(s_ws);
        s_ws = NULL;
    }
    if (s_base_tp) {
        esp_transport_destroy(s_base_tp);
        s_base_tp = NULL;
    }
}

static bool open_transport(const ocpp_config_t &ocfg)
{
    bool is_wss = false;
    char host[96] = {0};
    char path[192] = {0};
    int  port = 80;
    if (!parse_ws_url(ocfg.url, ocfg.cp_id, &is_wss, host, sizeof(host), &port, path, sizeof(path))) {
        ESP_LOGW(TAG, "Invalid OCPP URL");
        return false;
    }

    s_base_tp = is_wss ? esp_transport_ssl_init() : esp_transport_tcp_init();
    if (!s_base_tp) return false;
    if (is_wss) esp_transport_ssl_crt_bundle_attach(s_base_tp, esp_crt_bundle_attach);
    s_ws = esp_transport_ws_init(s_base_tp);
    if (!s_ws) return false;

    esp_transport_ws_set_path(s_ws, path);
    esp_transport_ws_set_subprotocol(s_ws, "ocpp1.6");

    if (ocfg.auth_key[0]) {
        char creds[120], auth_hdr[192];
        unsigned char b64[168] = {0};
        size_t olen = 0;
        snprintf(creds, sizeof(creds), "%s:%s", ocfg.cp_id, ocfg.auth_key);
        if (mbedtls_base64_encode(b64, sizeof(b64) - 1, &olen,
                                  (const unsigned char *)creds, strlen(creds)) == 0) {
            snprintf(auth_hdr, sizeof(auth_hdr), "Basic %s", (char *)b64);
            esp_transport_ws_set_auth(s_ws, auth_hdr);
        }
    }

    ESP_LOGI(TAG, "Connecting %s://%s:%d%s ...", is_wss ? "wss" : "ws", host, port, path);
    return esp_transport_connect(s_ws, host, port, 10000) >= 0;
}

static bool ws_send(const std::string &txt)
{
    int w = esp_transport_ws_send_raw(s_ws,
                                      (ws_transport_opcodes_t)(WS_TRANSPORT_OPCODES_TEXT | WS_TRANSPORT_OPCODES_FIN),
                                      txt.data(), (int)txt.size(), 5000);
    if (w < 0) return false;
    Lock l;
    s_st.tx_msgs++;
    return true;
}

/* Sends all waiting replies, then at most one call. False = the link is broken. */
static bool pump_output(void)
{
    for (;;) {
        std::string out;
        {
            Lock l;
            if (s_replies.empty()) break;
            out = std::move(s_replies.front());
            s_replies.pop_front();
        }
        if (!ws_send(out)) return false;
    }

    std::string frame;
    {
        Lock l;
        const int64_t t = now_ms();
        if (s_inflight_valid) {
            if (t - s_inflight_ms < OCPP_CALL_TIMEOUT_MS) return true;
            OcppCall c = std::move(s_inflight);
            s_inflight_valid = false;
            call_failed(c, "no reply");
            if (++s_timeouts >= 2) return false;      /* peer is silent: reconnect */
        }

        auto it = s_queue.begin();
        for (; it != s_queue.end(); ++it) {
            if (it->kind == CALL_BOOT || it->triggered) break;
            if (!s_st.boot_accepted) continue;
            if (!is_tx_call(it->kind)) break;
            if (t < s_tx_retry_at) {
                /* keep transaction messages in order: skip them all while waiting */
                continue;
            }
            break;
        }
        if (it == s_queue.end()) return true;

        s_inflight = std::move(*it);
        s_queue.erase(it);
        snprintf(s_inflight_id, sizeof(s_inflight_id), "%lu", (unsigned long)s_msg_seq++);
        s_inflight_ms    = t;
        s_inflight_valid = true;
        frame = std::string("[2,\"") + s_inflight_id + "\",\"" + s_inflight.action + "\"," +
                s_inflight.payload + "]";
    }
    return ws_send(frame);
}

/* Reads what is available; messages may arrive in several reads or several frames.
 * False = the link is broken. */
static bool pump_input(std::string &msg, int &frame_read)
{
    static char chunk[OCPP_RX_CHUNK];
    int pr = esp_transport_poll_read(s_ws, 200);
    if (pr < 0) return false;
    if (pr == 0) return true;

    int r = esp_transport_read(s_ws, chunk, sizeof(chunk), 1000);
    if (r < 0) return false;
    if (r == 0) return true;                          /* control frame, handled by the transport */

    frame_read += r;
    if (msg.size() + (size_t)r > OCPP_RX_MAX) {
        ESP_LOGE(TAG, "Message larger than %d bytes, reconnecting", OCPP_RX_MAX);
        return false;
    }
    msg.append(chunk, (size_t)r);
    if (frame_read < esp_transport_ws_get_read_payload_len(s_ws)) return true;   /* rest of this frame */
    frame_read = 0;
    if (!esp_transport_ws_get_fin_flag(s_ws)) return true;                       /* more frames follow */

    handle_ws_message(msg);
    msg.clear();
    return true;
}

/* OCPP 1.6 errorCode for the present grid state, with the same hysteresis as the event log */
static const char *grid_fault(const char *prev)
{
    app_config_t cfg;
    app_config_get(&cfg);
    energy_meter_snapshot_t m = {};
    energy_meter_get(&m);
    if (!m.valid) {
        return (m.has_data || now_ms() > OCPP_METER_GRACE_MS) ? "PowerMeterFailure" : prev;
    }

    const float v[3] = { m.data.voltage_a, m.data.voltage_b, m.data.voltage_c };
    const float a[3] = { m.data.current_a, m.data.current_b, m.data.current_c };
    float ov = cfg.over_volt_v  - (strcmp(prev, "OverVoltage") == 0        ? 5.0f : 0.0f);
    float uv = cfg.under_volt_v + (strcmp(prev, "UnderVoltage") == 0       ? 7.0f : 0.0f);
    float oc = cfg.over_curr_a  - (strcmp(prev, "OverCurrentFailure") == 0 ? 2.0f : 0.0f);
    bool is_ov = false, is_uv = false, is_oc = false;
    for (int i = 0; i < cfg.phase_count; i++) {
        if (v[i] > ov) is_ov = true;
        if (v[i] > 20.0f && v[i] < uv) is_uv = true;   /* below 20 V the phase is simply not wired */
        if (a[i] > oc) is_oc = true;
    }
    /* Under-voltage is tested before mains loss: a sag below 200 V also clears mains_present */
    if (is_ov) return "OverVoltage";
    if (is_uv) return "UnderVoltage";
    if (!m.mains_present) return "OtherError";
    if (is_oc) return "OverCurrentFailure";
    return "NoError";
}

static void load_intervals(void)
{
    ocpp_config_t ocfg;
    app_config_ocpp_get(&ocfg);
    Lock l;
    s_hb_interval_s = ocfg.heartbeat_s;
    s_mv_interval_s = ocfg.meter_interval_s;
}

static void ocpp_task(void *arg)
{
    (void)arg;
    std::string rx_msg;
    int     rx_frame   = 0;
    int64_t last_hb    = 0, last_mv = 0, last_boot = 0, last_second = 0;

    for (;;) {
        const int64_t t = now_ms();

        if (s_reset_at != 0) {
            bool drained;
            {
                Lock l;
                drained = s_replies.empty() && s_queue.empty() && !s_inflight_valid;
            }
            if (!s_st.connected || (drained && t - s_reset_at > 500) || t - s_reset_at > OCPP_RESET_WAIT_MS) {
                close_transport();
                meter_log_flush();
                vTaskDelay(pdMS_TO_TICKS(200));
                esp_restart();
            }
        }

        if (t - last_second >= 1000) {       /* schedules change with time, online or not */
            last_second = t;
            update_limit();
        }

        ocpp_config_t ocfg;
        app_config_ocpp_get(&ocfg);
        bool online = wifi_app_is_connected() || modem_4g_is_connected();
        if (s_reconnect_req) {
            s_reconnect_req = false;
            close_transport();
            load_intervals();
        }
        if (!ocfg.enabled || !ocfg.url[0] || !online) {
            if (s_ws) close_transport();
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        if (!s_st.connected) {
            if (!open_transport(ocfg)) {
                close_transport();
                vTaskDelay(pdMS_TO_TICKS(5000));
                continue;
            }
            rx_msg.clear();
            rx_frame = 0;
            {
                Lock l;
                s_st.connected = true;
            }
            last_hb = last_mv = last_boot = now_ms();
            queue_boot(false);
        }

        if (!pump_output() || !pump_input(rx_msg, rx_frame) || !pump_output()) {
            ESP_LOGW(TAG, "Connection lost, reconnecting");
            close_transport();
            vTaskDelay(pdMS_TO_TICKS(3000));
            continue;
        }

        uint32_t hb_s, mv_s, boot_s;
        bool accepted;
        {
            Lock l;
            hb_s     = s_hb_interval_s;
            mv_s     = s_mv_interval_s;
            boot_s   = s_boot_retry_s;
            accepted = s_st.boot_accepted;
        }
        if (!accepted) {
            /* Pending/Rejected: nothing but BootNotification until the CSMS accepts us */
            if (t - last_boot >= (int64_t)boot_s * 1000) {
                last_boot = t;
                queue_boot(false);
            }
            last_hb = last_mv = t;
            continue;
        }

        const char *f = grid_fault(s_fault);
        if (strcmp(f, s_fault) != 0) {
            Lock l;
            copy_str(s_fault, sizeof(s_fault), f);
            report_state();
        }
        if (t - last_mv >= (int64_t)mv_s * 1000) {
            last_mv = t;
            queue_meter_values(false);
        }
        if (t - last_hb >= (int64_t)hb_s * 1000) {
            last_hb = t;
            queue_heartbeat(false);
        }
    }
}

/* ---- Public API (any task) -------------------------------------------------- */

esp_err_t ocpp_client_init(void)
{
    if (s_lock) return ESP_OK;
    s_lock = xSemaphoreCreateRecursiveMutex();
    if (!s_lock) return ESP_ERR_NO_MEM;

    memset(&s_st, 0, sizeof(s_st));
    s_st.available    = true;
    s_st.limit_phases = 3;
    copy_str(s_st.last_status, sizeof(s_st.last_status), "Available");
    copy_str(s_st.last_error, sizeof(s_st.last_error), "NoError");
    load_intervals();

    if (xTaskCreate(ocpp_task, "ocpp", 10240, NULL, 4, NULL) != pdPASS) return ESP_ERR_NO_MEM;
    s_st.running = true;
    return ESP_OK;
}

void ocpp_client_reconnect(void)
{
    s_reconnect_req = true;
}

void ocpp_client_get_status(ocpp_status_t *out)
{
    if (!out || !s_lock) return;
    Lock l;
    *out = s_st;
    out->simulate = s_simulate;
    out->queued   = (uint32_t)s_queue.size() + (s_inflight_valid ? 1U : 0U);
}

bool ocpp_client_get_charge_limit(float *limit_amps, float *limit_watts, uint8_t *phases)
{
    if (!s_lock) return false;
    Lock l;
    if (limit_amps)  *limit_amps  = s_st.limit_amps;
    if (limit_watts) *limit_watts = s_st.limit_watts;
    if (phases)      *phases      = s_st.limit_phases;
    return s_st.profile_active;
}

esp_err_t ocpp_client_send_heartbeat(void)    { return s_lock ? queue_heartbeat(false)    : ESP_ERR_INVALID_STATE; }
esp_err_t ocpp_client_send_meter_values(void) { return s_lock ? queue_meter_values(false) : ESP_ERR_INVALID_STATE; }

void ocpp_client_set_simulation(bool on)
{
    if (!s_lock) return;
    Lock l;
    s_simulate = on;
    if (!on) end_session("Local");
}

esp_err_t ocpp_client_start_tx(const char *id_tag)
{
    if (!s_lock || !id_tag || !id_tag[0] || strlen(id_tag) > OCPP_IDTAG_LEN) return ESP_ERR_INVALID_ARG;
    Lock l;
    if (!s_simulate || !s_st.boot_accepted || s_sess.active || !s_st.available) return ESP_ERR_INVALID_STATE;
    JsonDocument p;
    p["idTag"] = id_tag;
    return queue_call(CALL_AUTHORIZE, "Authorize", p);   /* StartTransaction follows if accepted */
}

esp_err_t ocpp_client_stop_tx(const char *reason)
{
    return s_lock ? end_session(reason) : ESP_ERR_INVALID_STATE;
}
