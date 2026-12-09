/**
 * @file ocpp_client.cpp
 * @brief OCPP 1.6J (JSON over WebSocket) client and Smart Charging profile manager.
 */
#include "ocpp_client.h"
#include "app_config.h"
#include "energy_meter.h"
#include "battery.h"
#include "wifi_app.h"
#include "log_manager.h"

#include "esp_log.h"
#include "esp_system.h"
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
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <sys/time.h>

static const char *TAG = "ocpp";

#define MAX_CHARGE_PROFILES 4
#define OCPP_RX_BUF_SZ      2048

typedef struct {
    bool    used;
    int32_t id;
    int     connector_id;
    int     stack_level;
    char    purpose[24];   /* ChargePointMaxProfile, TxDefaultProfile, TxProfile */
    char    rate_unit[4];  /* A or W */
    float   limit;
    uint8_t phases;
} ocpp_profile_t;

typedef enum {
    PEND_NONE = 0,
    PEND_BOOT,
    PEND_HEARTBEAT,
    PEND_START_TX,
    PEND_STOP_TX,
} pending_action_t;

static SemaphoreHandle_t    s_lock          = NULL;
static esp_transport_handle_t s_ws          = NULL;
static esp_transport_handle_t s_base_tp     = NULL;
static TaskHandle_t         s_task          = NULL;
static volatile bool        s_reconnect_req = false;
static volatile bool        s_reset_req     = false;

static ocpp_status_t        s_st;
static ocpp_profile_t       s_profiles[MAX_CHARGE_PROFILES];
static uint32_t             s_msg_seq       = 1;
static char                 s_pend_id[40]   = {0};
static pending_action_t     s_pend_act      = PEND_NONE;
static uint32_t             s_hb_interval_s = 60;
static uint32_t             s_mv_interval_s = 15;

static void format_iso8601_utc(char *out, size_t len)
{
    time_t now = time(NULL);
    struct tm tm_utc;
    gmtime_r(&now, &tm_utc);
    if (tm_utc.tm_year + 1900 < 2024) {
        snprintf(out, len, "2026-01-01T00:00:00Z");
        return;
    }
    strftime(out, len, "%Y-%m-%dT%H:%M:%SZ", &tm_utc);
}

static void sync_time_from_iso(const char *iso)
{
    if (!iso || strlen(iso) < 19) return;
    struct tm t = {};
    if (sscanf(iso, "%d-%d-%dT%d:%d:%d",
               &t.tm_year, &t.tm_mon, &t.tm_mday,
               &t.tm_hour, &t.tm_min, &t.tm_sec) == 6) {
        t.tm_year -= 1900;
        t.tm_mon  -= 1;
        /* Convert UTC struct tm to epoch seconds */
        char *old_tz = getenv("TZ");
        char saved_tz[32] = {0};
        if (old_tz) strncpy(saved_tz, old_tz, sizeof(saved_tz) - 1);
        setenv("TZ", "UTC0", 1);
        tzset();
        time_t epoch = mktime(&t);
        if (saved_tz[0]) setenv("TZ", saved_tz, 1);
        else unsetenv("TZ");
        tzset();
        if (epoch > 1700000000) {
            struct timeval tv = { .tv_sec = epoch, .tv_usec = 0 };
            settimeofday(&tv, NULL);
        }
    }
}

static void recompute_limit(void)
{
    float best_amps   = -1.0f;
    float best_watts  = -1.0f;
    uint8_t phases    = 3;
    int top_stack     = -1;
    bool active       = false;

    for (int i = 0; i < MAX_CHARGE_PROFILES; i++) {
        if (!s_profiles[i].used) continue;
        if (s_profiles[i].stack_level >= top_stack) {
            top_stack = s_profiles[i].stack_level;
            phases    = s_profiles[i].phases ? s_profiles[i].phases : 3;
            active    = true;
            if (s_profiles[i].rate_unit[0] == 'W') {
                best_watts = s_profiles[i].limit;
                best_amps  = best_watts / (230.0f * (float)phases);
            } else {
                best_amps  = s_profiles[i].limit;
                best_watts = best_amps * 230.0f * (float)phases;
            }
        }
    }

    s_st.profile_active = active;
    s_st.limit_amps     = active ? best_amps  : 0.0f;
    s_st.limit_watts    = active ? best_watts : 0.0f;
    s_st.limit_phases   = active ? phases     : 3;
}

static esp_err_t ws_send_text(const char *txt)
{
    if (!s_ws || !s_st.connected || !txt) return ESP_ERR_INVALID_STATE;
    int len = (int)strlen(txt);
    int w = esp_transport_ws_send_raw(s_ws,
                                      (ws_transport_opcodes_t)(WS_TRANSPORT_OPCODES_TEXT | WS_TRANSPORT_OPCODES_FIN),
                                      txt, len, 5000);
    if (w < 0) {
        s_st.connected = false;
        return ESP_FAIL;
    }
    s_st.tx_msgs++;
    return ESP_OK;
}

static esp_err_t send_call(const char *action, JsonDocument &payload_doc, pending_action_t pend)
{
    char msg_id[24];
    snprintf(msg_id, sizeof(msg_id), "%lu", (unsigned long)s_msg_seq++);

    JsonDocument frame;
    frame[0] = 2;
    frame[1] = msg_id;
    frame[2] = action;
    frame[3] = payload_doc.as<JsonVariant>();

    char out[1536];
    size_t n = serializeJson(frame, out, sizeof(out));
    if (n == 0 || n >= sizeof(out)) return ESP_ERR_NO_MEM;

    esp_err_t err = ws_send_text(out);
    if (err == ESP_OK && pend != PEND_NONE) {
        strncpy(s_pend_id, msg_id, sizeof(s_pend_id) - 1);
        s_pend_act = pend;
    }
    return err;
}

static void send_call_result(const char *msg_id, JsonDocument &payload_doc)
{
    JsonDocument frame;
    frame[0] = 3;
    frame[1] = msg_id;
    frame[2] = payload_doc.as<JsonVariant>();

    char out[1024];
    size_t n = serializeJson(frame, out, sizeof(out));
    if (n > 0 && n < sizeof(out)) {
        ws_send_text(out);
    }
}

static void send_call_error(const char *msg_id, const char *code, const char *desc)
{
    JsonDocument frame;
    frame[0] = 4;
    frame[1] = msg_id;
    frame[2] = code;
    frame[3] = desc;
    frame[4].to<JsonObject>();

    char out[512];
    size_t n = serializeJson(frame, out, sizeof(out));
    if (n > 0 && n < sizeof(out)) {
        ws_send_text(out);
    }
}

esp_err_t ocpp_client_send_boot(void)
{
    app_config_t cfg;
    app_config_get(&cfg);

    JsonDocument p;
    p["chargePointVendor"]       = "ThivankaEMS";
    p["chargePointModel"]        = "EMS_t1-ESP32S3";
    p["firmwareVersion"]         = "1.0.0-ocpp16j";
    p["chargePointSerialNumber"] = cfg.location;
    return send_call("BootNotification", p, PEND_BOOT);
}

esp_err_t ocpp_client_send_heartbeat(void)
{
    JsonDocument p;
    p.to<JsonObject>();
    return send_call("Heartbeat", p, PEND_HEARTBEAT);
}

esp_err_t ocpp_client_send_status(int connector_id, const char *status, const char *error_code)
{
    char ts[32];
    format_iso8601_utc(ts, sizeof(ts));

    JsonDocument p;
    p["connectorId"] = connector_id;
    p["status"]      = status ? status : "Available";
    p["errorCode"]   = error_code ? error_code : "NoError";
    p["timestamp"]   = ts;

    if (connector_id == 1) {
        strncpy(s_st.last_status, status ? status : "Available", sizeof(s_st.last_status) - 1);
        strncpy(s_st.last_error, error_code ? error_code : "NoError", sizeof(s_st.last_error) - 1);
    }
    return send_call("StatusNotification", p, PEND_NONE);
}

esp_err_t ocpp_client_send_meter_values(void)
{
    energy_meter_snapshot_t m = {};
    energy_meter_get(&m);
    battery_info_t bat = {};
    battery_get_info(&bat);

    char ts[32];
    format_iso8601_utc(ts, sizeof(ts));

    JsonDocument p;
    p["connectorId"] = 1;
    if (s_st.active_tx_id > 0) {
        p["transactionId"] = s_st.active_tx_id;
    }

    JsonArray mv = p["meterValue"].to<JsonArray>();
    JsonObject entry = mv.add<JsonObject>();
    entry["timestamp"] = ts;
    JsonArray sv = entry["sampledValue"].to<JsonArray>();

    auto add_val = [&](const char *meas, const char *unit, const char *phase, double val, int dec) {
        JsonObject o = sv.add<JsonObject>();
        char buf[24];
        snprintf(buf, sizeof(buf), "%.*f", dec, val);
        o["value"]     = buf;
        o["context"]   = "Sample.Periodic";
        o["measurand"] = meas;
        if (phase) o["phase"] = phase;
        o["unit"]      = unit;
    };

    if (m.valid) {
        add_val("Energy.Active.Import.Register", "Wh",  nullptr, (double)m.data.total_energy_kwh * 1000.0, 0);
        add_val("Power.Active.Import",           "W",   nullptr, (double)m.data.total_active_power_w, 0);
        add_val("Voltage",                       "V",   "L1-N",  (double)m.data.voltage_a, 1);
        add_val("Voltage",                       "V",   "L2-N",  (double)m.data.voltage_b, 1);
        add_val("Voltage",                       "V",   "L3-N",  (double)m.data.voltage_c, 1);
        add_val("Current.Import",                "A",   "L1",    (double)m.data.current_a, 2);
        add_val("Current.Import",                "A",   "L2",    (double)m.data.current_b, 2);
        add_val("Current.Import",                "A",   "L3",    (double)m.data.current_c, 2);
        add_val("Power.Factor",                  "Percent", nullptr, (double)m.data.power_factor_total * 100.0, 1);
        add_val("Frequency",                     "Hertz",   nullptr, (double)m.data.voltage_frequency, 2);
    }
    add_val("SoC", "Percent", nullptr, (double)bat.soc, 0);

    return send_call("MeterValues", p, PEND_NONE);
}

esp_err_t ocpp_client_start_tx(const char *id_tag)
{
    energy_meter_snapshot_t m = {};
    energy_meter_get(&m);
    char ts[32];
    format_iso8601_utc(ts, sizeof(ts));

    JsonDocument p;
    p["connectorId"] = 1;
    p["idTag"]       = (id_tag && id_tag[0]) ? id_tag : "EMS-LOCAL";
    p["meterStart"]  = m.valid ? (uint32_t)(m.data.total_energy_kwh * 1000.0f) : 0;
    p["timestamp"]   = ts;

    esp_err_t err = send_call("StartTransaction", p, PEND_START_TX);
    if (err == ESP_OK) {
        ocpp_client_send_status(1, "Charging", "NoError");
    }
    return err;
}

esp_err_t ocpp_client_stop_tx(const char *reason)
{
    if (s_st.active_tx_id <= 0) return ESP_ERR_INVALID_STATE;
    energy_meter_snapshot_t m = {};
    energy_meter_get(&m);
    char ts[32];
    format_iso8601_utc(ts, sizeof(ts));

    JsonDocument p;
    p["transactionId"] = s_st.active_tx_id;
    p["meterStop"]     = m.valid ? (uint32_t)(m.data.total_energy_kwh * 1000.0f) : 0;
    p["timestamp"]     = ts;
    if (reason && reason[0]) p["reason"] = reason;

    s_st.active_tx_id = 0;
    esp_err_t err = send_call("StopTransaction", p, PEND_STOP_TX);
    if (err == ESP_OK) {
        ocpp_client_send_status(1, s_st.available ? "Available" : "Unavailable", "NoError");
    }
    return err;
}

static void handle_call_result(const char *msg_id, JsonVariant payload)
{
    if (strcmp(msg_id, s_pend_id) != 0) return;

    if (s_pend_act == PEND_BOOT) {
        const char *status = payload["status"] | "Rejected";
        uint32_t interval  = payload["interval"] | 60;
        const char *ctime  = payload["currentTime"] | "";
        sync_time_from_iso(ctime);
        if (interval >= 5 && interval <= 3600) s_hb_interval_s = interval;
        s_st.boot_accepted = (strcmp(status, "Accepted") == 0);
        ESP_LOGI(TAG, "BootNotification -> %s (hb=%lus)", status, (unsigned long)s_hb_interval_s);
        log_mgr_event(LOG_LVL_INFO, "OCPP", "BootNotification: %s", status);
        if (s_st.boot_accepted) {
            ocpp_client_send_status(0, "Available", "NoError");
            ocpp_client_send_status(1, s_st.available ? "Available" : "Unavailable", "NoError");
        }
    } else if (s_pend_act == PEND_HEARTBEAT) {
        const char *ctime = payload["currentTime"] | "";
        sync_time_from_iso(ctime);
    } else if (s_pend_act == PEND_START_TX) {
        int32_t tx_id = payload["transactionId"] | 0;
        if (tx_id > 0) s_st.active_tx_id = tx_id;
        ESP_LOGI(TAG, "StartTransaction -> txId=%ld", (long)s_st.active_tx_id);
    }
    s_pend_act = PEND_NONE;
}

static void handle_inbound_call(const char *msg_id, const char *action, JsonVariant payload)
{
    ESP_LOGI(TAG, "CSMS CALL: %s (id=%s)", action, msg_id);

    if (strcmp(action, "GetConfiguration") == 0) {
        JsonDocument r;
        JsonArray arr = r["configurationKey"].to<JsonArray>();
        auto add_kv = [&](const char *k, const char *v, bool ro) {
            JsonObject o = arr.add<JsonObject>();
            o["key"]      = k;
            o["readonly"] = ro;
            o["value"]    = v;
        };
        char hb[16], mv[16];
        snprintf(hb, sizeof(hb), "%lu", (unsigned long)s_hb_interval_s);
        snprintf(mv, sizeof(mv), "%lu", (unsigned long)s_mv_interval_s);
        add_kv("HeartbeatInterval", hb, false);
        add_kv("MeterValueSampleInterval", mv, false);
        add_kv("NumberOfConnectors", "1", true);
        add_kv("SupportedFeatureProfiles", "Core,SmartCharging,RemoteTrigger", true);
        add_kv("ChargeProfileMaxStackLevel", "4", true);
        add_kv("ChargingScheduleAllowedChargingRateUnit", "Current,Power", true);
        r["unknownKey"].to<JsonArray>();
        send_call_result(msg_id, r);
    } else if (strcmp(action, "ChangeConfiguration") == 0) {
        const char *key = payload["key"] | "";
        const char *val = payload["value"] | "";
        const char *res = "NotSupported";
        ocpp_config_t ocfg;
        app_config_ocpp_get(&ocfg);

        if (strcmp(key, "HeartbeatInterval") == 0) {
            int v = atoi(val);
            if (v >= 5 && v <= 3600) {
                s_hb_interval_s = (uint32_t)v;
                ocfg.heartbeat_s = (uint16_t)v;
                app_config_ocpp_set(&ocfg);
                res = "Accepted";
            } else res = "Rejected";
        } else if (strcmp(key, "MeterValueSampleInterval") == 0) {
            int v = atoi(val);
            if (v >= 5 && v <= 3600) {
                s_mv_interval_s = (uint32_t)v;
                ocfg.meter_interval_s = (uint16_t)v;
                app_config_ocpp_set(&ocfg);
                res = "Accepted";
            } else res = "Rejected";
        }
        JsonDocument r;
        r["status"] = res;
        send_call_result(msg_id, r);
    } else if (strcmp(action, "Reset") == 0) {
        JsonDocument r;
        r["status"] = "Accepted";
        send_call_result(msg_id, r);
        s_reset_req = true;
    } else if (strcmp(action, "ChangeAvailability") == 0) {
        const char *type = payload["type"] | "Operative";
        s_st.available = (strcmp(type, "Operative") == 0);
        JsonDocument r;
        r["status"] = "Accepted";
        send_call_result(msg_id, r);
        ocpp_client_send_status(1, s_st.available ? "Available" : "Unavailable", "NoError");
    } else if (strcmp(action, "RemoteStartTransaction") == 0) {
        const char *id_tag = payload["idTag"] | "REMOTE";
        JsonDocument r;
        r["status"] = s_st.available ? "Accepted" : "Rejected";
        send_call_result(msg_id, r);
        if (s_st.available) ocpp_client_start_tx(id_tag);
    } else if (strcmp(action, "RemoteStopTransaction") == 0) {
        int32_t tx_id = payload["transactionId"] | 0;
        bool ok = (s_st.active_tx_id > 0 && (tx_id == 0 || tx_id == s_st.active_tx_id));
        JsonDocument r;
        r["status"] = ok ? "Accepted" : "Rejected";
        send_call_result(msg_id, r);
        if (ok) ocpp_client_stop_tx("Remote");
    } else if (strcmp(action, "SetChargingProfile") == 0) {
        JsonObject prof = payload["csChargingProfiles"];
        int cid         = payload["connectorId"] | 0;
        int pid         = prof["chargingProfileId"] | 1;
        int stack       = prof["stackLevel"] | 0;
        const char *purp = prof["chargingProfilePurpose"] | "TxDefaultProfile";
        JsonObject sched = prof["chargingSchedule"];
        const char *unit = sched["chargingRateUnit"] | "A";
        JsonArray periods = sched["chargingSchedulePeriod"];

        if (periods.size() > 0) {
            float lim   = periods[0]["limit"] | 0.0f;
            uint8_t ph  = periods[0]["numberPhases"] | 3;

            int slot = -1;
            for (int i = 0; i < MAX_CHARGE_PROFILES; i++) {
                if (s_profiles[i].used && s_profiles[i].id == pid) { slot = i; break; }
            }
            if (slot < 0) {
                for (int i = 0; i < MAX_CHARGE_PROFILES; i++) {
                    if (!s_profiles[i].used) { slot = i; break; }
                }
            }
            if (slot < 0) slot = 0;

            if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
            s_profiles[slot].used         = true;
            s_profiles[slot].id           = pid;
            s_profiles[slot].connector_id = cid;
            s_profiles[slot].stack_level  = stack;
            strncpy(s_profiles[slot].purpose, purp, sizeof(s_profiles[slot].purpose) - 1);
            strncpy(s_profiles[slot].rate_unit, unit, sizeof(s_profiles[slot].rate_unit) - 1);
            s_profiles[slot].limit  = lim;
            s_profiles[slot].phases = ph;
            recompute_limit();
            if (s_lock) xSemaphoreGive(s_lock);

            log_mgr_event(LOG_LVL_INFO, "OCPP", "SetChargingProfile id=%d %.1f%s (%uP)",
                          pid, lim, unit, (unsigned)ph);
            JsonDocument r;
            r["status"] = "Accepted";
            send_call_result(msg_id, r);
        } else {
            JsonDocument r;
            r["status"] = "Rejected";
            send_call_result(msg_id, r);
        }
    } else if (strcmp(action, "ClearChargingProfile") == 0) {
        int pid   = payload["id"] | -1;
        int cid   = payload["connectorId"] | -1;
        int stack = payload["stackLevel"] | -1;
        bool cleared = false;

        if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
        for (int i = 0; i < MAX_CHARGE_PROFILES; i++) {
            if (!s_profiles[i].used) continue;
            if ((pid < 0 || s_profiles[i].id == pid) &&
                (cid < 0 || s_profiles[i].connector_id == cid) &&
                (stack < 0 || s_profiles[i].stack_level == stack)) {
                s_profiles[i].used = false;
                cleared = true;
            }
        }
        recompute_limit();
        if (s_lock) xSemaphoreGive(s_lock);

        JsonDocument r;
        r["status"] = cleared ? "Accepted" : "Unknown";
        send_call_result(msg_id, r);
    } else if (strcmp(action, "GetCompositeSchedule") == 0) {
        JsonDocument r;
        if (s_st.profile_active) {
            r["status"]      = "Accepted";
            r["connectorId"] = payload["connectorId"] | 0;
            JsonObject cs    = r["chargingSchedule"].to<JsonObject>();
            cs["chargingRateUnit"] = "A";
            JsonArray arr    = cs["chargingSchedulePeriod"].to<JsonArray>();
            JsonObject p0    = arr.add<JsonObject>();
            p0["startPeriod"]  = 0;
            p0["limit"]        = s_st.limit_amps;
            p0["numberPhases"] = s_st.limit_phases;
        } else {
            r["status"] = "Rejected";
        }
        send_call_result(msg_id, r);
    } else if (strcmp(action, "TriggerMessage") == 0) {
        const char *req = payload["requestedMessage"] | "";
        bool ok = true;
        if (strcmp(req, "BootNotification") == 0)        ocpp_client_send_boot();
        else if (strcmp(req, "Heartbeat") == 0)          ocpp_client_send_heartbeat();
        else if (strcmp(req, "MeterValues") == 0)        ocpp_client_send_meter_values();
        else if (strcmp(req, "StatusNotification") == 0) ocpp_client_send_status(1, s_st.last_status, s_st.last_error);
        else ok = false;

        JsonDocument r;
        r["status"] = ok ? "Accepted" : "NotImplemented";
        send_call_result(msg_id, r);
    } else {
        send_call_error(msg_id, "NotImplemented", "Action not supported");
    }
}

static void handle_ws_message(const char *json, int len)
{
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, json, len);
    if (err || !doc.is<JsonArray>()) return;

    s_st.rx_msgs++;
    int msg_type       = doc[0] | 0;
    const char *msg_id = doc[1] | "";

    if (msg_type == 2) {
        const char *action = doc[2] | "";
        handle_inbound_call(msg_id, action, doc[3]);
    } else if (msg_type == 3) {
        handle_call_result(msg_id, doc[2]);
    }
}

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
    s_st.connected     = false;
    s_st.boot_accepted = false;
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

static void ocpp_task(void *arg)
{
    (void)arg;
    char *rx_buf = (char *)malloc(OCPP_RX_BUF_SZ);
    if (!rx_buf) {
        vTaskDelete(NULL);
        return;
    }

    TickType_t last_hb    = 0;
    TickType_t last_mv    = 0;
    char prev_err[32]     = "NoError";

    for (;;) {
        if (s_reset_req) {
            vTaskDelay(pdMS_TO_TICKS(500));
            esp_restart();
        }

        ocpp_config_t ocfg;
        app_config_ocpp_get(&ocfg);
        s_hb_interval_s = ocfg.heartbeat_s;
        s_mv_interval_s = ocfg.meter_interval_s;

        if (!ocfg.enabled || !ocfg.url[0] || !wifi_app_is_connected()) {
            if (s_ws) close_transport();
            s_reconnect_req = false;
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        if (s_reconnect_req) {
            close_transport();
            s_reconnect_req = false;
        }

        if (!s_st.connected) {
            bool is_wss = false;
            char host[96] = {0};
            char path[160] = {0};
            int  port = 80;
            if (!parse_ws_url(ocfg.url, ocfg.cp_id, &is_wss, host, sizeof(host), &port, path, sizeof(path))) {
                vTaskDelay(pdMS_TO_TICKS(5000));
                continue;
            }

            s_base_tp = is_wss ? esp_transport_ssl_init() : esp_transport_tcp_init();
            if (is_wss && s_base_tp) {
                esp_transport_ssl_crt_bundle_attach(s_base_tp, esp_crt_bundle_attach);
            }
            s_ws = esp_transport_ws_init(s_base_tp);
            if (!s_ws) {
                close_transport();
                vTaskDelay(pdMS_TO_TICKS(5000));
                continue;
            }

            esp_transport_ws_set_path(s_ws, path);
            esp_transport_ws_set_subprotocol(s_ws, "ocpp1.6");

            char auth_hdr[192] = {0};
            if (ocfg.auth_key[0]) {
                char creds[120];
                snprintf(creds, sizeof(creds), "%s:%s", ocfg.cp_id, ocfg.auth_key);
                unsigned char b64[160] = {0};
                size_t olen = 0;
                if (mbedtls_base64_encode(b64, sizeof(b64) - 1, &olen,
                                          (const unsigned char *)creds, strlen(creds)) == 0) {
                    snprintf(auth_hdr, sizeof(auth_hdr), "Basic %s", (char *)b64);
                    esp_transport_ws_set_auth(s_ws, auth_hdr);
                }
            }

            ESP_LOGI(TAG, "Connecting %s://%s:%d%s ...", is_wss ? "wss" : "ws", host, port, path);
            if (esp_transport_connect(s_ws, host, port, 10000) < 0) {
                ESP_LOGW(TAG, "WS connect failed, retrying in 5 s");
                close_transport();
                vTaskDelay(pdMS_TO_TICKS(5000));
                continue;
            }

            s_st.connected = true;
            last_hb = xTaskGetTickCount();
            last_mv = last_hb;
            ocpp_client_send_boot();
        }

        int pr = esp_transport_poll_read(s_ws, 200);
        if (pr > 0) {
            int r = esp_transport_read(s_ws, rx_buf, OCPP_RX_BUF_SZ - 1, 200);
            if (r > 0) {
                int op = esp_transport_ws_get_read_opcode(s_ws);
                if ((op & 0x0F) == WS_TRANSPORT_OPCODES_TEXT) {
                    rx_buf[r] = '\0';
                    handle_ws_message(rx_buf, r);
                } else if ((op & 0x0F) == WS_TRANSPORT_OPCODES_CLOSE) {
                    ESP_LOGW(TAG, "CSMS closed WebSocket");
                    close_transport();
                    vTaskDelay(pdMS_TO_TICKS(3000));
                    continue;
                }
            } else if (r < 0) {
                ESP_LOGW(TAG, "WS read error, reconnecting");
                close_transport();
                vTaskDelay(pdMS_TO_TICKS(3000));
                continue;
            }
        } else if (pr < 0) {
            close_transport();
            vTaskDelay(pdMS_TO_TICKS(3000));
            continue;
        }

        const TickType_t now = xTaskGetTickCount();
        if (s_st.boot_accepted) {
            /* Fault state monitoring -> StatusNotification on change */
            app_config_t cfg;
            app_config_get(&cfg);
            energy_meter_snapshot_t m = {};
            energy_meter_get(&m);

            const char *cur_err = "NoError";
            if (m.valid) {
                float vmax = m.data.voltage_a;
                if (cfg.phase_count == 3) {
                    if (m.data.voltage_b > vmax) vmax = m.data.voltage_b;
                    if (m.data.voltage_c > vmax) vmax = m.data.voltage_c;
                }
                float imax = m.data.current_a;
                if (cfg.phase_count == 3) {
                    if (m.data.current_b > imax) imax = m.data.current_b;
                    if (m.data.current_c > imax) imax = m.data.current_c;
                }
                if (!m.mains_present)                 cur_err = "PowerLoss";
                else if (vmax > cfg.over_volt_v)      cur_err = "OverVoltage";
                else if (vmax < cfg.under_volt_v)     cur_err = "UnderVoltage";
                else if (imax > cfg.over_curr_a)      cur_err = "OverCurrent";
            }
            if (strcmp(cur_err, prev_err) != 0) {
                strncpy(prev_err, cur_err, sizeof(prev_err) - 1);
                const char *st_str = (strcmp(cur_err, "NoError") != 0) ? "Faulted"
                                     : (s_st.active_tx_id > 0 ? "Charging"
                                        : (s_st.available ? "Available" : "Unavailable"));
                ocpp_client_send_status(1, st_str, cur_err);
            }

            if (now - last_mv >= pdMS_TO_TICKS(s_mv_interval_s * 1000U)) {
                last_mv = now;
                ocpp_client_send_meter_values();
            }
        }

        if (now - last_hb >= pdMS_TO_TICKS(s_hb_interval_s * 1000U)) {
            last_hb = now;
            ocpp_client_send_heartbeat();
        }
    }
}

esp_err_t ocpp_client_init(void)
{
    if (s_st.running) return ESP_OK;
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
        if (!s_lock) return ESP_ERR_NO_MEM;
    }
    memset(&s_st, 0, sizeof(s_st));
    s_st.available    = true;
    s_st.limit_phases = 3;
    snprintf(s_st.last_status, sizeof(s_st.last_status), "Available");
    snprintf(s_st.last_error, sizeof(s_st.last_error), "NoError");

    s_st.running = true;
    xTaskCreate(ocpp_task, "ocpp", 8192, NULL, 4, &s_task);
    return ESP_OK;
}

void ocpp_client_reconnect(void)
{
    s_reconnect_req = true;
}

void ocpp_client_get_status(ocpp_status_t *out)
{
    if (!out) return;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_st;
    if (s_lock) xSemaphoreGive(s_lock);
}

bool ocpp_client_get_charge_limit(float *limit_amps, float *limit_watts, uint8_t *phases)
{
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    bool active = s_st.profile_active;
    if (limit_amps)  *limit_amps  = s_st.limit_amps;
    if (limit_watts) *limit_watts = s_st.limit_watts;
    if (phases)      *phases      = s_st.limit_phases;
    if (s_lock) xSemaphoreGive(s_lock);
    return active;
}
