/**
 * @file modem_4g.c
 * @brief Quectel EG800K-CN 4G LTE PPPoS failover (compiled only when EMS_ENABLE_4G_MODEM == 1).
 */
#include "modem_4g.h"

#if EMS_ENABLE_4G_MODEM

#include "board.h"
#include "log_manager.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_modem_api.h"
#include "esp_netif.h"
#include "esp_netif_ppp.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "modem_4g";
static esp_netif_t       *s_ppp_netif = NULL;
static esp_modem_dce_t   *s_dce = NULL;
static bool               s_4g_connected = false;
static bool               s_4g_started = false;
static uint64_t           s_wifi_lost_ms = 0;

static void on_ppp_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)data;
    if (base == IP_EVENT && id == IP_EVENT_PPP_GOT_IP) {
        s_4g_connected = true;
        if (s_ppp_netif) esp_netif_set_default_netif(s_ppp_netif);
        ESP_LOGI(TAG, "4G PPP connected");
        log_mgr_event(LOG_LVL_INFO, "4G", "EG800K-CN connected (PPP)");
    } else if (base == IP_EVENT && id == IP_EVENT_PPP_LOST_IP) {
        s_4g_connected = false;
        ESP_LOGW(TAG, "4G PPP disconnected");
    }
}

esp_err_t modem_4g_init(void)
{
    esp_netif_config_t cfg = ESP_NETIF_DEFAULT_PPP();
    s_ppp_netif = esp_netif_new(&cfg);
    if (!s_ppp_netif) return ESP_ERR_NO_MEM;

    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, ESP_EVENT_ANY_ID, &on_ppp_event, NULL));
    return ESP_OK;
}

static void start_4g(void)
{
    if (s_4g_started || !s_ppp_netif) return;
    board_rail_set(BOARD_RAIL_PCIE_3V3, true);
    gpio_set_level(PIN_MODEM_WDISABLE, 1);
    gpio_set_level(PIN_MODEM_RESET, 0);
    vTaskDelay(pdMS_TO_TICKS(2500));

    esp_modem_dte_config_t dte_cfg = ESP_MODEM_DTE_DEFAULT_CONFIG();
    dte_cfg.uart_config.port_num = UART_NUM_2;
    dte_cfg.uart_config.tx_io_num = PIN_PCI_TX;
    dte_cfg.uart_config.rx_io_num = PIN_PCI_RX;
    dte_cfg.uart_config.baud_rate = 115200;

    esp_modem_dce_config_t dce_cfg = ESP_MODEM_DCE_DEFAULT_CONFIG(EMS_4G_APN);
    s_dce = esp_modem_new_dev(ESP_MODEM_DCE_GENERIC, &dte_cfg, &dce_cfg, s_ppp_netif);
    if (s_dce) {
        esp_modem_set_mode(s_dce, ESP_MODEM_MODE_DATA);
        s_4g_started = true;
    }
}

void modem_4g_stop(void)
{
    if (!s_4g_started) return;
    if (s_dce) {
        esp_modem_destroy(s_dce);
        s_dce = NULL;
    }
    board_rail_set(BOARD_RAIL_PCIE_3V3, false);
    s_4g_connected = false;
    s_4g_started = false;
}

void modem_4g_poll(bool wifi_connected, bool eco_mode)
{
    (void)eco_mode;
    uint64_t now_ms = (uint64_t)(esp_timer_get_time() / 1000ULL);
    if (wifi_connected) {
        s_wifi_lost_ms = 0;
        if (s_4g_started) {
            esp_netif_t *sta = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
            if (sta) esp_netif_set_default_netif(sta);
            modem_4g_stop();
        }
        return;
    }
    if (s_wifi_lost_ms == 0) s_wifi_lost_ms = now_ms;
    if (!s_4g_started && (now_ms - s_wifi_lost_ms) >= ((uint64_t)EMS_4G_FAILOVER_S * 1000ULL)) {
        start_4g();
    }
}

bool modem_4g_is_connected(void) { return s_4g_connected; }

#else /* EMS_ENABLE_4G_MODEM == 0 (no 4G hardware installed) */

esp_err_t modem_4g_init(void)                              { return ESP_OK; }
void      modem_4g_poll(bool wifi_connected, bool eco_mode){ (void)wifi_connected; (void)eco_mode; }
bool      modem_4g_is_connected(void)                      { return false; }
void      modem_4g_stop(void)                              {}

#endif
