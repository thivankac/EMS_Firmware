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
 * @brief Stream /spiffs/meter.csv over Clavda serial line by line.
 */
void meter_log_dump_csv(void);

/**
 * @brief Erase /spiffs/meter.csv and write a fresh CSV header.
 */
esp_err_t meter_log_clear(void);

#ifdef __cplusplus
}
#endif
