#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "energy_meter.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Mount the 7 MB SPIFFS "storage" partition and prepare /spiffs/meter.csv.
 */
esp_err_t meter_log_init(void);

/**
 * @brief Enable or pause periodic CSV logging.
 */
void meter_log_set_enabled(bool en);
bool meter_log_is_enabled(void);

/**
 * @brief Append one JSY-MK-333G reading row if logging is enabled and valid.
 */
void meter_log_append(uint32_t uptime_s, const energy_meter_snapshot_t *jsy);

/**
 * @brief Return current CSV file size in bytes and row count since boot.
 */
void meter_log_get_stats(size_t *out_bytes, uint32_t *out_rows);

/**
 * @brief Erase /spiffs/meter.csv and write a fresh CSV header.
 */
esp_err_t meter_log_clear(void);

/**
 * @brief Flush any RAM-buffered CSV rows and daily energy totals to SPIFFS.
 */
void meter_log_flush(void);

/**
 * @brief Path to the persistent daily energy rollup CSV (/spiffs/energy_daily.csv).
 */
#define ENERGY_DAILY_CSV_PATH "/spiffs/energy_daily.csv"

typedef struct {
    char     date[12];
    float    kwh;
    uint32_t peak_w;
} energy_day_summary_t;

/**
 * @brief Compute Today / This Week / This Month / This Year kWh totals and
 *        return up to max_days recent daily records (oldest to newest).
 */
void meter_log_get_energy_totals(float *out_today, float *out_week,
                                 float *out_month, float *out_year,
                                 energy_day_summary_t *out_days,
                                 size_t max_days, size_t *out_day_count);

#ifdef __cplusplus
}
#endif
