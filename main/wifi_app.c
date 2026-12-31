#include "wifi_app.h"
#include "log_manager.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NVS_NAMESPACE         "ems_cfg"
#define NVS_KEY_SSID          "wifi_ssid"
#define NVS_KEY_PASS          "wifi_pass"
#define NVS_KEY_LIST          "wifi_list"
#define PORTAL_FALLBACK_MS    120000 /* Wait 2 min for router to boot after outage */
#define STA_RETRY_PERIOD_MS   15000  /* Re-scan/retry STA every 15s while disconnected */
#define WIFI_FALLBACK_RETRIES 3

static const char *TAG = "wifi_app";

static SemaphoreHandle_t s_lock         = NULL;
static bool           s_initialized     = false;
static bool           s_connecting      = false;
static volatile bool  s_scanning        = false;
static volatile bool  s_scan_req        = false;
static bool           s_portal_active   = false;
static wifi_cred_t    s_saved[WIFI_MAX_SAVED];
static size_t         s_saved_cnt       = 0;
static char           s_ssid[33]        = {0};
static char           s_pass[65]        = {0};
static char           s_ap_ssid[24]     = "EMS-Setup";
static char           s_ip_str[16]      = "0.0.0.0";
static int8_t         s_rssi            = 0;
static uint32_t       s_retry_count     = 0;
static httpd_handle_t s_httpd           = NULL;
static TaskHandle_t   s_watchdog_task   = NULL;

/* ---- NVS helpers ------------------------------------------------------- */

static esp_err_t save_list_to_nvs_locked(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;

    err = nvs_set_blob(h, NVS_KEY_LIST, s_saved, sizeof(wifi_cred_t) * s_saved_cnt);
    if (err == ESP_OK && s_saved_cnt > 0) {
        nvs_set_str(h, NVS_KEY_SSID, s_saved[0].ssid);
        nvs_set_str(h, NVS_KEY_PASS, s_saved[0].pass);
    } else if (err == ESP_OK) {
        nvs_erase_key(h, NVS_KEY_SSID);
        nvs_erase_key(h, NVS_KEY_PASS);
    }
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

static void load_credentials_from_nvs(void)
{
    memset(s_saved, 0, sizeof(s_saved));
    s_saved_cnt = 0;

    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        size_t lsz = sizeof(s_saved);
        if (nvs_get_blob(h, NVS_KEY_LIST, s_saved, &lsz) == ESP_OK &&
            lsz > 0 && (lsz % sizeof(wifi_cred_t)) == 0) {
            s_saved_cnt = lsz / sizeof(wifi_cred_t);
            if (s_saved_cnt > WIFI_MAX_SAVED) s_saved_cnt = WIFI_MAX_SAVED;
        } else {
            /* Migrate legacy single wifi_ssid / wifi_pass */
            char leg_ssid[33] = {0}, leg_pass[65] = {0};
            size_t slen = sizeof(leg_ssid), plen = sizeof(leg_pass);
            if (nvs_get_str(h, NVS_KEY_SSID, leg_ssid, &slen) == ESP_OK && leg_ssid[0] != '\0') {
                if (nvs_get_str(h, NVS_KEY_PASS, leg_pass, &plen) != ESP_OK) leg_pass[0] = '\0';
                strncpy(s_saved[0].ssid, leg_ssid, sizeof(s_saved[0].ssid) - 1);
                strncpy(s_saved[0].pass, leg_pass, sizeof(s_saved[0].pass) - 1);
                s_saved_cnt = 1;
            }
        }
        nvs_close(h);
    }

    for (size_t i = 0; i < s_saved_cnt; i++) {
        s_saved[i].ssid[sizeof(s_saved[i].ssid) - 1] = '\0';
        s_saved[i].pass[sizeof(s_saved[i].pass) - 1] = '\0';
    }

    if (s_saved_cnt > 0) {
        strncpy(s_ssid, s_saved[0].ssid, sizeof(s_ssid) - 1);
        strncpy(s_pass, s_saved[0].pass, sizeof(s_pass) - 1);
    } else if (WIFI_DEFAULT_SSID[0] != '\0') {
        strncpy(s_ssid, WIFI_DEFAULT_SSID, sizeof(s_ssid) - 1);
        strncpy(s_pass, WIFI_DEFAULT_PASSWORD, sizeof(s_pass) - 1);
    }
}

/* ---- Minimal URL-form decoder ----------------------------------------- */

static void url_decode(char *dst, const char *src, size_t dst_size)
{
    size_t i = 0;
    while (*src && i + 1 < dst_size) {
        if (*src == '+') {
            dst[i++] = ' ';
            src++;
        } else if (*src == '%' && isxdigit((unsigned char)src[1]) && isxdigit((unsigned char)src[2])) {
            char hex[3] = { src[1], src[2], '\0' };
            dst[i++] = (char)strtol(hex, NULL, 16);
            src += 3;
        } else {
            dst[i++] = *src++;
        }
    }
    dst[i] = '\0';
}

static void extract_form_field(const char *body, const char *key, char *out, size_t out_size)
{
    out[0] = '\0';
    size_t klen = strlen(key);
    const char *p = body;
    while (p && *p) {
        if (strncmp(p, key, klen) == 0 && p[klen] == '=') {
            const char *val = p + klen + 1;
            const char *amp = strchr(val, '&');
            size_t raw_len = amp ? (size_t)(amp - val) : strlen(val);
            char raw[192];
            if (raw_len >= sizeof(raw)) raw_len = sizeof(raw) - 1;
            memcpy(raw, val, raw_len);
            raw[raw_len] = '\0';
            url_decode(out, raw, out_size);
            return;
        }
        p = strchr(p, '&');
        if (p) p++;
    }
}

/* ---- HTTP Setup Portal (http://192.168.4.1) ---------------------------- */

static esp_err_t handle_root_get(httpd_req_t *req)
{
    /* Quick scan of nearby 2.4 GHz networks so the user can pick from a list */
    wifi_scan_config_t scan_cfg = { .show_hidden = false };
    uint16_t ap_num = 0;
    wifi_ap_record_t ap_list[12];
    if (esp_wifi_scan_start(&scan_cfg, true) == ESP_OK) {
        uint16_t max_aps = 12;
        esp_wifi_scan_get_ap_records(&max_aps, ap_list);
        ap_num = max_aps;
    }

    httpd_resp_set_type(req, "text/html");
    httpd_resp_sendstr_chunk(req,
        "<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
        "<title>EMS Wi-Fi Setup</title>"
        "<style>body{font-family:sans-serif;max-width:420px;margin:24px auto;padding:0 16px;background:#f4f6f8;color:#222}"
        ".card{background:#fff;padding:20px;border-radius:10px;box-shadow:0 2px 8px rgba(0,0,0,.08)}"
        "label{display:block;margin:12px 0 4px;font-weight:600}"
        "input,select,button{width:100%;padding:10px;border:1px solid #ccc;border-radius:6px;box-sizing:border-box;font-size:15px}"
        "button{background:#0b6efd;color:#fff;border:none;margin-top:16px;cursor:pointer;font-weight:600}"
        ".st{font-size:13px;color:#555;margin-bottom:12px}</style></head><body><div class='card'>"
        "<h2>EMS Wi-Fi Setup</h2>");

    char info[384];
    snprintf(info, sizeof(info),
             "<div class='st'>Current SSID: <b>%s</b><br>Status: <b>%s</b> (%s)</div>",
             s_ssid[0] ? s_ssid : "(none)",
             wifi_app_get_status_str(),
             wifi_app_get_ip_str());
    httpd_resp_sendstr_chunk(req, info);

    httpd_resp_sendstr_chunk(req,
        "<form method='POST' action='/save'>"
        "<label>Nearby Networks</label>"
        "<select onchange=\"if(this.value)document.getElementById('ssid').value=this.value\">"
        "<option value=''>-- Select a network --</option>");

    for (uint16_t i = 0; i < ap_num; i++) {
        if (ap_list[i].ssid[0] == '\0') continue;
        char opt[128];
        snprintf(opt, sizeof(opt), "<option value='%s'>%s (%d dBm)</option>",
                 (const char *)ap_list[i].ssid, (const char *)ap_list[i].ssid, ap_list[i].rssi);
        httpd_resp_sendstr_chunk(req, opt);
    }

    snprintf(info, sizeof(info),
             "</select><label>Wi-Fi SSID</label>"
             "<input id='ssid' name='ssid' maxlength='32' value='%s' required>"
             "<label>Wi-Fi Password</label>"
             "<input name='pass' type='password' maxlength='64' placeholder='Leave blank if open'>"
             "<button type='submit'>Save &amp; Connect</button></form>"
             "</div></body></html>",
             s_ssid);
    httpd_resp_sendstr_chunk(req, info);
    httpd_resp_sendstr_chunk(req, NULL);
    return ESP_OK;
}

static esp_err_t handle_save_post(httpd_req_t *req)
{
    char body[256] = {0};
    int len = req->content_len;
    if (len <= 0 || len >= (int)sizeof(body)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid form size");
        return ESP_FAIL;
    }
    int r = httpd_req_recv(req, body, len);
    if (r <= 0) {
        return ESP_FAIL;
    }
    body[r] = '\0';

    char new_ssid[33] = {0};
    char new_pass[65] = {0};
    extract_form_field(body, "ssid", new_ssid, sizeof(new_ssid));
    extract_form_field(body, "pass", new_pass, sizeof(new_pass));

    if (new_ssid[0] == '\0') {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "SSID cannot be empty");
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "text/html");
    httpd_resp_sendstr(req,
        "<!DOCTYPE html><html><body style='font-family:sans-serif;max-width:420px;margin:40px auto'>"
        "<h3>Saved!</h3><p>Connecting EMS to the new Wi-Fi network. "
        "This setup hotspot will turn off once connected.</p></body></html>");

    wifi_app_set_credentials(new_ssid, new_pass);
    return ESP_OK;
}

static void start_http_server(void)
{
    if (s_httpd != NULL) return;

    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.lru_purge_enable = true;
    if (httpd_start(&s_httpd, &cfg) == ESP_OK) {
        httpd_uri_t root_uri = { .uri = "/", .method = HTTP_GET, .handler = handle_root_get };
        httpd_uri_t save_uri = { .uri = "/save", .method = HTTP_POST, .handler = handle_save_post };
        httpd_register_uri_handler(s_httpd, &root_uri);
        httpd_register_uri_handler(s_httpd, &save_uri);
        ESP_LOGI(TAG, "Setup web server started at http://192.168.4.1");
    }
}

static void stop_http_server(void)
{
    if (s_httpd != NULL) {
        httpd_stop(s_httpd);
        s_httpd = NULL;
    }
}

/* ---- Wi-Fi Events & Auto-Fallback Watchdog ----------------------------- */

static void apply_sta_config_and_connect(void)
{
    if (s_ssid[0] == '\0') {
        return;
    }
    wifi_config_t sta_cfg = {0};
    memcpy(sta_cfg.sta.ssid, s_ssid, strnlen(s_ssid, sizeof(sta_cfg.sta.ssid)));
    memcpy(sta_cfg.sta.password, s_pass, strnlen(s_pass, sizeof(sta_cfg.sta.password)));
    if (s_pass[0] != '\0') {
        sta_cfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    }
    sta_cfg.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
    sta_cfg.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    sta_cfg.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;

    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta_cfg));
    s_connecting = true;
    esp_wifi_connect();
}

static bool match_known_network(const char *ssid, wifi_cred_t *out)
{
    if (!ssid || ssid[0] == '\0') return false;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    for (size_t i = 0; i < s_saved_cnt; i++) {
        if (strcmp(ssid, s_saved[i].ssid) == 0) {
            if (out) *out = s_saved[i];
            if (s_lock) xSemaphoreGive(s_lock);
            return true;
        }
    }
    if (s_lock) xSemaphoreGive(s_lock);

    if (WIFI_DEFAULT_SSID[0] != '\0' && strcmp(ssid, WIFI_DEFAULT_SSID) == 0) {
        if (out) {
            memset(out, 0, sizeof(*out));
            strncpy(out->ssid, WIFI_DEFAULT_SSID, sizeof(out->ssid) - 1);
            strncpy(out->pass, WIFI_DEFAULT_PASSWORD, sizeof(out->pass) - 1);
        }
        return true;
    }
    return false;
}

static void scan_and_select_strongest(void)
{
    if (!s_initialized) return;

    bool was_connected = wifi_app_is_connected();
    s_scanning = true;
    if (!was_connected && s_connecting) {
        esp_wifi_disconnect();
        vTaskDelay(pdMS_TO_TICKS(200));
    }

    wifi_scan_config_t scan_cfg = {
        .show_hidden = false,
        .scan_type   = WIFI_SCAN_TYPE_ACTIVE,
    };

    wifi_cred_t best_cred = {0};
    int8_t best_rssi = -128;
    bool found = false;

    esp_err_t scan_err = esp_wifi_scan_start(&scan_cfg, true);
    if (scan_err != ESP_OK && was_connected) {
        /* Retry once after disconnecting if AP+STA or current connection blocked scan */
        esp_wifi_disconnect();
        was_connected = false;
        vTaskDelay(pdMS_TO_TICKS(200));
        scan_err = esp_wifi_scan_start(&scan_cfg, true);
    }

    if (scan_err == ESP_OK) {
        uint16_t ap_num = 20;
        wifi_ap_record_t *ap_list = (wifi_ap_record_t *)calloc(ap_num, sizeof(wifi_ap_record_t));
        if (ap_list) {
            if (esp_wifi_scan_get_ap_records(&ap_num, ap_list) == ESP_OK) {
                for (uint16_t i = 0; i < ap_num; i++) {
                    const char *ap_ssid = (const char *)ap_list[i].ssid;
                    wifi_cred_t cand;
                    if (match_known_network(ap_ssid, &cand)) {
                        if (!found || ap_list[i].rssi > best_rssi) {
                            best_rssi = ap_list[i].rssi;
                            best_cred = cand;
                            found = true;
                        }
                    }
                }
            }
            free(ap_list);
        }
    } else {
        ESP_LOGW(TAG, "Wi-Fi scan failed: %s", esp_err_to_name(scan_err));
    }

    s_scanning = false;
    s_retry_count = 0;

    if (found) {
        if (was_connected && strcmp(best_cred.ssid, s_ssid) == 0) {
            ESP_LOGI(TAG, "Already on strongest known Wi-Fi \"%s\" (%d dBm)", s_ssid, (int)best_rssi);
            return;
        }
        if (was_connected) {
            esp_wifi_disconnect();
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        strncpy(s_ssid, best_cred.ssid, sizeof(s_ssid) - 1);
        s_ssid[sizeof(s_ssid) - 1] = '\0';
        strncpy(s_pass, best_cred.pass, sizeof(s_pass) - 1);
        s_pass[sizeof(s_pass) - 1] = '\0';
        ESP_LOGI(TAG, "Strongest known Wi-Fi: \"%s\" (%d dBm)", s_ssid, (int)best_rssi);
        log_mgr_event(LOG_LVL_INFO, "WIFI", "Selected strongest \"%s\" (%d dBm)", s_ssid, (int)best_rssi);
        apply_sta_config_and_connect();
    } else if (!was_connected && s_ssid[0] != '\0') {
        ESP_LOGW(TAG, "No known Wi-Fi seen in scan; retrying \"%s\"", s_ssid);
        apply_sta_config_and_connect();
    }
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    (void)arg;
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        s_scan_req = true;
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        strncpy(s_ip_str, "0.0.0.0", sizeof(s_ip_str));
        if (s_scanning) {
            return;
        }
        if (s_ssid[0] != '\0') {
            s_connecting = true;
            s_retry_count++;
            ESP_LOGW(TAG, "Wi-Fi \"%s\" disconnected (attempt %lu/%d)...",
                     s_ssid, (unsigned long)s_retry_count, WIFI_FALLBACK_RETRIES);

            if (s_retry_count >= WIFI_FALLBACK_RETRIES) {
                s_retry_count = 0;
                s_scan_req = true;
                return;
            }
            esp_wifi_connect();
        } else {
            s_connecting = false;
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        snprintf(s_ip_str, sizeof(s_ip_str), IPSTR, IP2STR(&event->ip_info.ip));
        s_connecting = false;
        s_retry_count = 0;
        ESP_LOGI(TAG, "Wi-Fi Connected! IP: %s (RSSI: %d dBm)", s_ip_str, wifi_app_get_rssi());
        log_mgr_event(LOG_LVL_INFO, "WIFI", "Connected to \"%s\" (%s)", s_ssid, s_ip_str);
        log_manager_sync_time_now();
    }
}

static void portal_watchdog_task(void *arg)
{
    (void)arg;
    uint32_t disconnected_ms = 0;
    uint32_t connected_grace_ms = 0;

    while (1) {
        if (s_scan_req) {
            s_scan_req = false;
            scan_and_select_strongest();
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
        if (wifi_app_is_connected()) {
            disconnected_ms = 0;
            if (s_portal_active) {
                connected_grace_ms += 1000;
                /* Give the user 180s to connect and submit the form */
                if (connected_grace_ms >= 180000) {
                    wifi_app_stop_portal();
                    connected_grace_ms = 0;
                }
            }
        } else {
            connected_grace_ms = 0;
            disconnected_ms += 1000;
            if (!s_portal_active) {
                if ((s_ssid[0] == '\0' && s_saved_cnt == 0) || disconnected_ms >= PORTAL_FALLBACK_MS) {
                    ESP_LOGW(TAG, "Starting Setup AP fallback (%s)", s_ap_ssid);
                    wifi_app_start_portal();
                }
            }
            /* Periodically re-scan known networks by RSSI while disconnected */
            if ((disconnected_ms % STA_RETRY_PERIOD_MS) == 0) {
                s_scan_req = true;
            }
        }
    }
}

/* ---- Public API -------------------------------------------------------- */

esp_err_t wifi_app_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
        if (!s_lock) return ESP_ERR_NO_MEM;
    }

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    if (ret != ESP_OK) return ret;

    ret = esp_netif_init();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) return ret;

    ret = esp_event_loop_create_default();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) return ret;

    if (!esp_netif_get_handle_from_ifkey("WIFI_STA_DEF")) {
        esp_netif_create_default_wifi_sta();
    }
    if (!esp_netif_get_handle_from_ifkey("WIFI_AP_DEF")) {
        esp_netif_create_default_wifi_ap();
    }

    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(s_ap_ssid, sizeof(s_ap_ssid), "EMS-%02X%02X", mac[4], mac[5]);

    load_credentials_from_nvs();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ret = esp_wifi_init(&cfg);
    if (ret != ESP_OK) return ret;

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                                        &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                                        &wifi_event_handler, NULL, NULL));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    if (s_ssid[0] != '\0') {
        wifi_config_t sta_cfg = {0};
        memcpy(sta_cfg.sta.ssid, s_ssid, strnlen(s_ssid, sizeof(sta_cfg.sta.ssid)));
        memcpy(sta_cfg.sta.password, s_pass, strnlen(s_pass, sizeof(sta_cfg.sta.password)));
        if (s_pass[0] != '\0') {
            sta_cfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
        }
        sta_cfg.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta_cfg));
    }
    ESP_ERROR_CHECK(esp_wifi_start());

    s_initialized = true;
    xTaskCreate(portal_watchdog_task, "wifi_portal", 6144, NULL, 2, &s_watchdog_task);
    ESP_LOGI(TAG, "Wi-Fi initialized (%u saved, default: %s, Setup AP: %s)",
             (unsigned)s_saved_cnt,
             WIFI_DEFAULT_SSID[0] ? WIFI_DEFAULT_SSID : "<none>",
             s_ap_ssid);
    return ESP_OK;
}

esp_err_t wifi_app_set_credentials(const char *ssid, const char *password)
{
    if (!ssid || ssid[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }

    wifi_cred_t entry = {0};
    strncpy(entry.ssid, ssid, sizeof(entry.ssid) - 1);
    strncpy(entry.pass, password ? password : "", sizeof(entry.pass) - 1);

    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    int idx = -1;
    for (size_t i = 0; i < s_saved_cnt; i++) {
        if (strcmp(s_saved[i].ssid, entry.ssid) == 0) {
            idx = (int)i;
            break;
        }
    }
    if (idx >= 0) {
        for (int i = idx; i > 0; i--) s_saved[i] = s_saved[i - 1];
        s_saved[0] = entry;
    } else {
        size_t move_cnt = (s_saved_cnt < WIFI_MAX_SAVED) ? s_saved_cnt : (WIFI_MAX_SAVED - 1);
        for (size_t i = move_cnt; i > 0; i--) s_saved[i] = s_saved[i - 1];
        s_saved[0] = entry;
        if (s_saved_cnt < WIFI_MAX_SAVED) s_saved_cnt++;
    }
    esp_err_t err = save_list_to_nvs_locked();
    if (s_lock) xSemaphoreGive(s_lock);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to save Wi-Fi credentials to NVS: %s", esp_err_to_name(err));
        return err;
    }

    strncpy(s_ssid, entry.ssid, sizeof(s_ssid) - 1);
    s_ssid[sizeof(s_ssid) - 1] = '\0';
    strncpy(s_pass, entry.pass, sizeof(s_pass) - 1);
    s_pass[sizeof(s_pass) - 1] = '\0';
    s_retry_count = 0;

    ESP_LOGI(TAG, "Saved Wi-Fi SSID \"%s\" to NVS, connecting...", s_ssid);
    esp_wifi_disconnect();
    apply_sta_config_and_connect();
    return ESP_OK;
}

esp_err_t wifi_app_remove_credentials(const char *ssid)
{
    if (!ssid || ssid[0] == '\0') return ESP_ERR_INVALID_ARG;
    bool removed = false;
    esp_err_t err = ESP_ERR_NOT_FOUND;

    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    for (size_t i = 0; i < s_saved_cnt; i++) {
        if (strcmp(s_saved[i].ssid, ssid) == 0) {
            for (size_t j = i; j + 1 < s_saved_cnt; j++) {
                s_saved[j] = s_saved[j + 1];
            }
            s_saved_cnt--;
            memset(&s_saved[s_saved_cnt], 0, sizeof(wifi_cred_t));
            removed = true;
            break;
        }
    }
    if (removed) {
        err = save_list_to_nvs_locked();
    }
    if (s_lock) xSemaphoreGive(s_lock);
    return err;
}

size_t wifi_app_get_saved_list(wifi_cred_t *out, size_t max_items)
{
    if (!out || max_items == 0) return 0;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    size_t n = (s_saved_cnt < max_items) ? s_saved_cnt : max_items;
    memcpy(out, s_saved, n * sizeof(wifi_cred_t));
    if (s_lock) xSemaphoreGive(s_lock);
    return n;
}

esp_err_t wifi_app_connect_strongest(void)
{
    if (!s_initialized) return ESP_ERR_INVALID_STATE;
    s_scan_req = true;
    return ESP_OK;
}

esp_err_t wifi_app_start_portal(void)
{
    if (!s_initialized) return ESP_ERR_INVALID_STATE;
    if (s_portal_active) return ESP_OK;

    wifi_config_t ap_cfg = {
        .ap = {
            .channel = 1,
            .max_connection = 4,
            .authmode = WIFI_AUTH_OPEN,
        },
    };
    strncpy((char *)ap_cfg.ap.ssid, s_ap_ssid, sizeof(ap_cfg.ap.ssid));
    ap_cfg.ap.ssid_len = (uint8_t)strlen(s_ap_ssid);

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
    start_http_server();
    s_portal_active = true;
    ESP_LOGI(TAG, "Setup AP \"%s\" active -> http://192.168.4.1", s_ap_ssid);
    return ESP_OK;
}

void wifi_app_stop_portal(void)
{
    if (!s_portal_active) return;
    stop_http_server();
    esp_wifi_set_mode(WIFI_MODE_STA);
    s_portal_active = false;
    ESP_LOGI(TAG, "Setup AP stopped (STA connected)");
}

bool wifi_app_is_portal_active(void)
{
    return s_portal_active;
}

const char *wifi_app_get_ap_ssid(void)
{
    return s_ap_ssid;
}

bool wifi_app_is_connected(void)
{
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (netif == NULL) return false;
    esp_netif_ip_info_t ip_info;
    return (esp_netif_get_ip_info(netif, &ip_info) == ESP_OK && ip_info.ip.addr != 0);
}

const char *wifi_app_get_ssid(void)
{
    return (s_ssid[0] != '\0') ? s_ssid : "(none)";
}

const char *wifi_app_get_ip_str(void)
{
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (netif != NULL) {
        esp_netif_ip_info_t ip_info;
        if (esp_netif_get_ip_info(netif, &ip_info) == ESP_OK && ip_info.ip.addr != 0) {
            snprintf(s_ip_str, sizeof(s_ip_str), IPSTR, IP2STR(&ip_info.ip));
            return s_ip_str;
        }
    }
    strncpy(s_ip_str, "0.0.0.0", sizeof(s_ip_str));
    return s_ip_str;
}

const char *wifi_app_get_status_str(void)
{
    if (wifi_app_is_connected()) return "Connected";
    if (s_connecting) return "Connecting...";
    return "Disconnected";
}

int8_t wifi_app_get_rssi(void)
{
    if (wifi_app_is_connected()) {
        wifi_ap_record_t ap_info;
        if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK) {
            s_rssi = ap_info.rssi;
        }
    }
    return s_rssi;
}
