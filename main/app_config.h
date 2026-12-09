#pragma once

/**
 * @file app_config.h
 * @brief Persistent NVS-backed configuration for EMS fault thresholds,
 *        outage sleep timers, phase mode, tariff, Admin PIN, and device location.
 */

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float    over_volt_v;    /* Default: 253.0 V */
    float    under_volt_v;   /* Default: 195.0 V */
    float    over_curr_a;    /* Default: 32.0 A  */
    uint8_t  bat_low_soc;    /* Default: 20 %    */
    uint8_t  bat_crit_soc;   /* Default: 10 %    */
    uint16_t eco_delay_s;    /* Default: 60 s    */
    uint8_t  sleep_soc;      /* Default: 25 %    */
    uint16_t sleep_wake_s;   /* Default: 300 s   */
    uint16_t csv_interval_s; /* Default: 5 s     */
    bool     beep_on_fault;  /* Default: false   */
    uint8_t  phase_count;    /* 1 or 3 (Default: 3) */
    float    tariff_per_kwh; /* Default: 0.0 (disabled) */
    char     admin_pin[16];  /* Default: "" (unlocked) */
    char     location[32];   /* Default: "Site-01" */
    char     tz_str[24];     /* Default: "IST-5:30" */
} app_config_t;

typedef struct {
    bool     enabled;          /* Default: false */
    char     url[128];         /* ws:// or wss:// CSMS base URL */
    char     cp_id[48];        /* ChargePoint ID appended if not in URL */
    char     auth_key[64];     /* Optional Basic Auth password */
    uint16_t heartbeat_s;      /* Default: 60 s */
    uint16_t meter_interval_s; /* Default: 15 s */
} ocpp_config_t;

esp_err_t app_config_init(void);
void      app_config_get(app_config_t *out);
esp_err_t app_config_set(const app_config_t *cfg);
esp_err_t app_config_reset(void);
void      app_config_ocpp_get(ocpp_config_t *out);
esp_err_t app_config_ocpp_set(const ocpp_config_t *cfg);

#ifdef __cplusplus
}
#endif
