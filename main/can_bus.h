/**
 * @file can_bus.h
 * @brief CAN 2.0B (ESP-IDF TWAI) driver, RX monitor, and periodic EMS telemetry broadcaster.
 *
 * Pins (from board.h):
 *   TX: GPIO 11 (PIN_CAN_TX)
 *   RX: GPIO 10 (PIN_CAN_RX)
 *   5V Transceiver Rail: BOARD_RAIL_CAN485_5V (GPIO 13)
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "energy_meter.h"
#include "battery.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool     initialized;
    uint32_t bitrate_kbps;
    bool     tx_broadcast;
    bool     rx_monitor;
    uint32_t tx_ok;
    uint32_t tx_fail;
    uint32_t rx_ok;
    uint32_t bus_errors;
    char     state_str[16];
} can_bus_stats_t;

esp_err_t can_bus_init(uint32_t bitrate_kbps);
esp_err_t can_bus_set_bitrate(uint32_t bitrate_kbps);
esp_err_t can_bus_send(uint32_t id, const uint8_t *data, uint8_t dlc);
void      can_bus_set_broadcast(bool en);
void      can_bus_set_monitor(bool en);
void      can_bus_publish_ems(const energy_meter_snapshot_t *m, const battery_info_t *bat,
                              bool eco_mode, uint8_t phase_count, uint8_t relay_mask);
void      can_bus_publish_ocpp(bool profile_active, float limit_amps, float limit_watts,
                               uint8_t phases, int32_t tx_id);
void      can_bus_get_stats(can_bus_stats_t *out);

#ifdef __cplusplus
}
#endif
