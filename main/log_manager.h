#pragma once

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    LOG_LVL_INFO = 0,
    LOG_LVL_WARN,
    LOG_LVL_ERR,
} log_lvl_t;

/**
 * @brief Initialize the Log Manager storage, writer queue, and ESP_LOG hook.
 */
esp_err_t log_manager_init(void);

/**
 * @brief Start SNTP time sync and the HTTP Log Manager Web UI on port 8080.
 *        Must be called AFTER wifi_app_init().
 */
void log_manager_start_web(void);

/**
 * @brief Record a timestamped system/fault event to today's daily log
 *        (/spiffs/d_YYYY-MM-DD.log) with 30-day automatic retention.
 */
void log_mgr_event(log_lvl_t level, const char *src, const char *fmt, ...)
    __attribute__((format(printf, 3, 4)));

/**
 * @brief Print recent lines from today's log (or a specific YYYY-MM-DD date).
 */
void log_mgr_dump_events(const char *level_filter, size_t max_lines);
void log_mgr_dump_date(const char *date_yyyy_mm_dd, size_t max_lines);

/**
 * @brief List all available daily log dates stored on SPIFFS.
 */
void log_mgr_list_dates(void);

/**
 * @brief Print recent ESP-IDF runtime warning/error lines to Clavda serial.
 */
void log_mgr_dump_idf(size_t max_lines);

/**
 * @brief Clear all daily event logs or ESP-IDF error logs.
 */
void log_mgr_clear_events(void);
void log_mgr_clear_idf(void);

/**
 * @brief Copy the most recent EMS event summary and severity level (from RAM).
 */
bool log_mgr_get_last_event(char *out_text, size_t out_sz, log_lvl_t *out_lvl);

#ifdef __cplusplus
}
#endif
