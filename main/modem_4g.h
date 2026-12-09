/**
 * @file modem_4g.h
 * @brief Optional Quectel EG800K-CN 4G LTE (Mini PCIe) failover driver.
 *
 * Set EMS_ENABLE_4G_MODEM to 1 when the EG800K-CN module is installed:
 *   1. Run: idf.py add-dependency "espressif/esp_modem^1.1.0"
 *   2. Enable CONFIG_LWIP_PPP_SUPPORT=y in `idf.py menuconfig`
 *   3. Set EMS_4G_APN to your SIM card's APN below
 *   4. Change EMS_ENABLE_4G_MODEM from 0 to 1 and rebuild
 *
 * Note: ESP32-S3 has 3 UARTs (0=Console, 1=Energy Meter, 2=RS-485).
 * When EMS_ENABLE_4G_MODEM == 1, UART_NUM_2 is reassigned to the 4G modem.
 */
#pragma once

#include <stdbool.h>
#include "esp_err.h"

#define EMS_ENABLE_4G_MODEM 0
#define EMS_4G_APN          "internet"
#define EMS_4G_FAILOVER_S   60

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t modem_4g_init(void);
void      modem_4g_poll(bool wifi_connected, bool eco_mode);
bool      modem_4g_is_connected(void);
void      modem_4g_stop(void);

#ifdef __cplusplus
}
#endif
