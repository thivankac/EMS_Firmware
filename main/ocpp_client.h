/**
 * @file ocpp_client.h
 * @brief OCPP 1.6J (JSON over WebSocket) client and Smart Charging profile manager.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool     running;
    bool     connected;
    bool     boot_accepted;
    bool     available;
    int32_t  active_tx_id;
    bool     profile_active;
    float    limit_amps;
    float    limit_watts;
    uint8_t  limit_phases;
    uint32_t tx_msgs;
    uint32_t rx_msgs;
    char     last_status[24];
    char     last_error[32];
} ocpp_status_t;

esp_err_t ocpp_client_init(void);
void      ocpp_client_reconnect(void);
void      ocpp_client_get_status(ocpp_status_t *out);
bool      ocpp_client_get_charge_limit(float *limit_amps, float *limit_watts, uint8_t *phases);

esp_err_t ocpp_client_send_boot(void);
esp_err_t ocpp_client_send_heartbeat(void);
esp_err_t ocpp_client_send_meter_values(void);
esp_err_t ocpp_client_send_status(int connector_id, const char *status, const char *error_code);
esp_err_t ocpp_client_start_tx(const char *id_tag);
esp_err_t ocpp_client_stop_tx(const char *reason);

#ifdef __cplusplus
}
#endif
