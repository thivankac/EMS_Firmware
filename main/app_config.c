/**
 * @file app_config.c
 * @brief Thread-safe NVS storage for runtime EMS configuration (ems_cfg/cfg_v1).
 */
#include "app_config.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <string.h>

#define CFG_NVS_NS   "ems_cfg"
#define CFG_NVS_KEY  "cfg_v1"
#define OCPP_NVS_KEY "ocpp_v1"

static SemaphoreHandle_t s_lock = NULL;
static app_config_t s_cfg;
static ocpp_config_t s_ocpp;

static void set_defaults(app_config_t *c)
{
    memset(c, 0, sizeof(*c));
    c->over_volt_v    = 253.0f;
    c->under_volt_v   = 195.0f;
    c->over_curr_a    = 32.0f;
    c->bat_low_soc    = 20;
    c->bat_crit_soc   = 10;
    c->eco_delay_s    = 60;
    c->sleep_soc      = 25;
    c->sleep_wake_s   = 300;
    c->csv_interval_s = 5;
    c->beep_on_fault  = false;
    c->phase_count    = 3;
    c->tariff_per_kwh = 0.0f;
    c->admin_pin[0]   = '\0';
    strncpy(c->location, "Site-01", sizeof(c->location) - 1);
    strncpy(c->tz_str, "IST-5:30", sizeof(c->tz_str) - 1);
}

static void clamp_config(app_config_t *c)
{
    if (c->over_volt_v < 220.0f || c->over_volt_v > 300.0f) c->over_volt_v = 253.0f;
    if (c->under_volt_v < 100.0f || c->under_volt_v > 230.0f) c->under_volt_v = 195.0f;
    if (c->over_curr_a < 1.0f || c->over_curr_a > 200.0f) c->over_curr_a = 32.0f;
    if (c->bat_low_soc < 5 || c->bat_low_soc > 80) c->bat_low_soc = 20;
    if (c->bat_crit_soc < 2 || c->bat_crit_soc >= c->bat_low_soc) c->bat_crit_soc = 10;
    if (c->eco_delay_s < 10 || c->eco_delay_s > 3600) c->eco_delay_s = 60;
    if (c->sleep_soc < 5 || c->sleep_soc > 80) c->sleep_soc = 25;
    if (c->sleep_wake_s < 30 || c->sleep_wake_s > 3600) c->sleep_wake_s = 300;
    if (c->csv_interval_s < 1 || c->csv_interval_s > 300) c->csv_interval_s = 5;
    if (c->phase_count != 1 && c->phase_count != 3) c->phase_count = 3;
    if (c->tariff_per_kwh < 0.0f || c->tariff_per_kwh > 10000.0f) c->tariff_per_kwh = 0.0f;
    c->admin_pin[sizeof(c->admin_pin) - 1] = '\0';
    c->location[sizeof(c->location) - 1] = '\0';
    if (c->location[0] == '\0') strncpy(c->location, "Site-01", sizeof(c->location) - 1);
    c->tz_str[sizeof(c->tz_str) - 1] = '\0';
    if (c->tz_str[0] == '\0') strncpy(c->tz_str, "IST-5:30", sizeof(c->tz_str) - 1);
}

static void set_ocpp_defaults(ocpp_config_t *o)
{
    memset(o, 0, sizeof(*o));
    o->enabled          = false;
    o->url[0]           = '\0';
    strncpy(o->cp_id, "EMS-ESP32-01", sizeof(o->cp_id) - 1);
    o->auth_key[0]      = '\0';
    o->heartbeat_s      = 60;
    o->meter_interval_s = 15;
}

static void clamp_ocpp(ocpp_config_t *o)
{
    o->url[sizeof(o->url) - 1] = '\0';
    o->cp_id[sizeof(o->cp_id) - 1] = '\0';
    o->auth_key[sizeof(o->auth_key) - 1] = '\0';
    if (o->cp_id[0] == '\0') strncpy(o->cp_id, "EMS-ESP32-01", sizeof(o->cp_id) - 1);
    if (o->heartbeat_s < 5 || o->heartbeat_s > 3600) o->heartbeat_s = 60;
    if (o->meter_interval_s < 5 || o->meter_interval_s > 3600) o->meter_interval_s = 15;
}

esp_err_t app_config_init(void)
{
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
        if (!s_lock) return ESP_ERR_NO_MEM;
    }

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    if (err != ESP_OK) return err;

    set_defaults(&s_cfg);
    set_ocpp_defaults(&s_ocpp);
    nvs_handle_t h;
    if (nvs_open(CFG_NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        size_t sz = sizeof(s_cfg);
        if (nvs_get_blob(h, CFG_NVS_KEY, &s_cfg, &sz) == ESP_OK && sz == sizeof(s_cfg)) {
            clamp_config(&s_cfg);
        } else {
            set_defaults(&s_cfg);
        }
        size_t osz = sizeof(s_ocpp);
        if (nvs_get_blob(h, OCPP_NVS_KEY, &s_ocpp, &osz) == ESP_OK && osz == sizeof(s_ocpp)) {
            clamp_ocpp(&s_ocpp);
        } else {
            set_ocpp_defaults(&s_ocpp);
        }
        nvs_close(h);
    }
    return ESP_OK;
}

void app_config_get(app_config_t *out)
{
    if (!out) return;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_cfg;
    if (s_lock) xSemaphoreGive(s_lock);
}

esp_err_t app_config_set(const app_config_t *cfg)
{
    if (!cfg) return ESP_ERR_INVALID_ARG;
    app_config_t clean = *cfg;
    clamp_config(&clean);

    nvs_handle_t h;
    esp_err_t err = nvs_open(CFG_NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;

    err = nvs_set_blob(h, CFG_NVS_KEY, &clean, sizeof(clean));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);

    if (err == ESP_OK) {
        if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
        s_cfg = clean;
        if (s_lock) xSemaphoreGive(s_lock);
    }
    return err;
}

esp_err_t app_config_reset(void)
{
    app_config_t def;
    set_defaults(&def);
    return app_config_set(&def);
}

void app_config_ocpp_get(ocpp_config_t *out)
{
    if (!out) return;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_ocpp;
    if (s_lock) xSemaphoreGive(s_lock);
}

esp_err_t app_config_ocpp_set(const ocpp_config_t *cfg)
{
    if (!cfg) return ESP_ERR_INVALID_ARG;
    ocpp_config_t clean = *cfg;
    clamp_ocpp(&clean);

    nvs_handle_t h;
    esp_err_t err = nvs_open(CFG_NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;

    err = nvs_set_blob(h, OCPP_NVS_KEY, &clean, sizeof(clean));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);

    if (err == ESP_OK) {
        if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
        s_ocpp = clean;
        if (s_lock) xSemaphoreGive(s_lock);
    }
    return err;
}
