#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Optional fallback network, used alongside the networks saved in NVS. Define
// WIFI_DEFAULT_SSID and WIFI_DEFAULT_PASSWORD in main/wifi_secrets.h, which Git ignores.
// Without that file a new unit boots straight into Setup AP mode.
#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#endif
#ifndef WIFI_DEFAULT_SSID
#define WIFI_DEFAULT_SSID       ""
#endif
#ifndef WIFI_DEFAULT_PASSWORD
#define WIFI_DEFAULT_PASSWORD   ""
#endif
#define WIFI_MAX_SAVED          5

typedef struct {
    char ssid[33];
    char pass[65];
} wifi_cred_t;

/**
 * @brief Initialize NVS, Netif, Wi-Fi STA (scans known networks for strongest RSSI), and Setup AP.
 */
esp_err_t wifi_app_init(void);

/**
 * @brief Save/update Wi-Fi credentials in the NVS known-network list and connect immediately.
 */
esp_err_t wifi_app_set_credentials(const char *ssid, const char *password);

/**
 * @brief Remove a saved Wi-Fi SSID from the NVS known-network list.
 */
esp_err_t wifi_app_remove_credentials(const char *ssid);

/**
 * @brief Copy saved NVS Wi-Fi credentials into @p out. Returns number of entries.
 */
size_t wifi_app_get_saved_list(wifi_cred_t *out, size_t max_items);

/**
 * @brief Request an immediate Wi-Fi scan and connect to the strongest known network (by RSSI).
 */
esp_err_t wifi_app_connect_strongest(void);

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
