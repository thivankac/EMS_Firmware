#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Fallback defaults used only when NVS has no saved Wi-Fi credentials yet.
// Set to "" if you want a fresh commercial unit to boot straight into Setup AP mode.
#define WIFI_DEFAULT_SSID       "chargeNET"
#define WIFI_DEFAULT_PASSWORD   "JB390BEAM2D"

/**
 * @brief Initialize NVS, Netif, Wi-Fi STA (from NVS or defaults), and auto-fallback Setup AP.
 */
esp_err_t wifi_app_init(void);

/**
 * @brief Save new Wi-Fi credentials to NVS and reconnect STA immediately.
 */
esp_err_t wifi_app_set_credentials(const char *ssid, const char *password);

/**
 * @brief Start the SoftAP + HTTP configuration portal at http://192.168.4.1.
 */
esp_err_t wifi_app_start_portal(void);

/**
 * @brief Stop the SoftAP + HTTP configuration portal (if running).
 */
void wifi_app_stop_portal(void);

/**
 * @brief True when the SoftAP configuration portal is currently active.
 */
bool wifi_app_is_portal_active(void);

/**
 * @brief Get the Setup AP SSID (e.g. "EMS-Setup-A1B2").
 */
const char *wifi_app_get_ap_ssid(void);

/**
 * @brief Check if Wi-Fi STA is connected and has a valid IPv4 address.
 */
bool wifi_app_is_connected(void);

/**
 * @brief Get the currently configured Wi-Fi SSID (or "(none)" if unconfigured).
 */
const char *wifi_app_get_ssid(void);

/**
 * @brief Get the current assigned STA IPv4 address ("0.0.0.0" when disconnected).
 */
const char *wifi_app_get_ip_str(void);

/**
 * @brief Get current Wi-Fi status text ("Connected", "Connecting...", "Disconnected").
 */
const char *wifi_app_get_status_str(void);

/**
 * @brief Get the current Wi-Fi RSSI in dBm.
 */
int8_t wifi_app_get_rssi(void);

#ifdef __cplusplus
}
#endif
