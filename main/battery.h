#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BATTERY_DISCHARGING = 0, // Running on battery
    BATTERY_CHARGING,        // Actively charging (TP5400 CHRG active)
    BATTERY_FULL,            // Fully charged (TP5400 STDBY active)
    BATTERY_NOT_CONNECTED    // Voltage < 2.5V (no battery or disconnected)
} battery_state_t;

typedef struct {
    float           voltage;        // Battery voltage in Volts (e.g. 3.95V)
    float           soc;            // State of charge percentage (0..100%)
    battery_state_t state;          // Current state enum
    bool            chrg_active;    // CHRG_N pin is LOW (true = charging)
    bool            stdby_active;   // STDBY_N pin is LOW (true = standby/full)
} battery_info_t;

/**
 * @brief Initialize the battery ADC (GPIO 4 / ADC1_CH3) and calibration.
 * @return ESP_OK on success, or error code on failure.
 */
esp_err_t battery_init(void);

/**
 * @brief Read battery voltage, calculate SoC %, and evaluate charging status.
 * @param out Pointer to battery_info_t to store results.
 * @return ESP_OK on success, or error code on failure.
 */
esp_err_t battery_get_info(battery_info_t *out);

/**
 * @brief Convert battery_state_t enum to printable string.
 */
const char *battery_state_str(battery_state_t state);

#ifdef __cplusplus
}
#endif
