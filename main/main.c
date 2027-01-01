/**
 * @file main.c
 * @brief EMS Controller entry point: OLED UI, Clavda CLI/OTA, fault detection
 *        with hysteresis, and 2-stage outage low-power manager.
 */
#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_psram.h"
#include "esp_system.h"
#include "board.h"
#include "energy_meter.h"
#include "ssd1306.h"
#include "wifi_app.h"
#include "battery.h"
#include "rs485_port.h"
#include "meter_log.h"
#include "log_manager.h"
#include "app_config.h"
#include "modem_4g.h"
#include "ems_dash.h"
#include "can_bus.h"
#include "ocpp_client.h"
#include <string.h>
#include <time.h>
#include "esp_timer.h"
#include "esp_sleep.h"
#include "esp_wifi.h"
#include "driver/rtc_io.h"


// 1. Your firmware version. Change it for every build you upload: the
//    console counts an update done once the board reports it.
#define CLAVDA_FIRMWARE_VERSION "1.1.0"

// 2. The library, then this board's credentials from the console.
#include <ClavdaOTA.h>
#include "clavda_EMS-ESP32-01.h"

static const char *TAG = "ems";

static const char *reset_reason_text(esp_reset_reason_t r)
{
    switch (r)
    {
    case ESP_RST_POWERON:   return "power-on";
    case ESP_RST_EXT:       return "external reset pin";
    case ESP_RST_SW:        return "software reset";
    case ESP_RST_PANIC:     return "crash (panic)";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:       return "watchdog";
    case ESP_RST_BROWNOUT:  return "BROWN-OUT (supply problem)";
    default:                return "other";
    }
}

static void print_banner(void)
{
    esp_chip_info_t chip;
    esp_chip_info(&chip);

    uint32_t flash_bytes = 0;
    esp_flash_get_size(NULL, &flash_bytes);

#if CONFIG_SPIRAM
    uint32_t psram_mb = (uint32_t)(esp_psram_get_size() / (1024 * 1024));
#else
    uint32_t psram_mb = 0;
#endif

    ESP_LOGI(TAG, "EMS firmware starting");
    ESP_LOGI(TAG, "cores: %d, flash: %u MB, psram: %u MB",
             chip.cores,
             (unsigned)(flash_bytes / (1024 * 1024)),
             (unsigned)psram_mb);
    ESP_LOGI(TAG, "reset reason: %s", reset_reason_text(esp_reset_reason()));
}

static void heartbeat_task(void *arg)
{
    (void)arg;
    while (1)
    {
        board_led_set(true);
        vTaskDelay(pdMS_TO_TICKS(100));
        board_led_set(false);
        vTaskDelay(pdMS_TO_TICKS(900));
    }
}

typedef enum {
    PAGE_ENERGY_METER = 0,
    PAGE_BATTERY,
    PAGE_NETWORK,
    PAGE_COUNT
} display_page_t;

static display_page_t s_page = PAGE_ENERGY_METER;
static volatile bool s_force_redraw = false;
static bool s_log_pipe = false;
static volatile bool s_eco_mode = false;
static volatile uint64_t s_oled_wake_until_ms = 0;

bool ems_is_eco_mode(void)
{
    return s_eco_mode;
}

static void display_task(void *arg)
{
    (void)arg;

    // Initialize OLED display via I2C (auto-detects 0x3C or 0x3D)
    esp_err_t err = ssd1306_init();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "OLED initialization failed, display disabled");
        vTaskDelete(NULL);
        return;
    }

    ssd1306_set_rotation(SSD1306_ROTATION_90);

    // Splash screen for 2 seconds (64x128 portrait)
    ssd1306_clear();
    ssd1306_draw_rect(0, 0, 64, 128, false, true);
    ssd1306_draw_string(14, 20, " EMS ", false);
    ssd1306_draw_string(2, 34, "CONTROLLER", false);
    ssd1306_draw_string(8, 60, "ENERGY", false);
    ssd1306_draw_string(11, 74, "METER", false);
    ssd1306_draw_string(2, 100, "Starting..", false);
    ssd1306_update();
    vTaskDelay(pdMS_TO_TICKS(2000));

    char line[16];
    bool last_k1 = true;
    uint32_t k1_held_ms = 0;
    bool k1_long_fired = false;
    uint32_t ticks_since_refresh = 0;

    while (1)
    {
        // Poll K1 button (active low with internal pullup on PIN_K1 / GPIO 40)
        // Short press: next OLED page | Hold >= 3 s: open Wi-Fi Setup Portal
        bool k1_now = gpio_get_level(PIN_K1);
        if (last_k1 && !k1_now)
        {
            k1_held_ms = 0;
            k1_long_fired = false;
            s_page = (display_page_t)((s_page + 1) % PAGE_COUNT);
            if (s_eco_mode) {
                ssd1306_set_power(true);
                s_oled_wake_until_ms = (uint64_t)(esp_timer_get_time() / 1000ULL) + 15000ULL;
            }
            board_beep(30);
            ticks_since_refresh = 1000;
        }
        else if (!k1_now)
        {
            k1_held_ms += 50;
            if (!k1_long_fired && k1_held_ms >= 3000)
            {
                k1_long_fired = true;
                wifi_app_start_portal();
                log_mgr_event(LOG_LVL_INFO, "WIFI", "Setup portal started (K1 hold)");
                s_page = PAGE_NETWORK;
                board_beep(80);
                vTaskDelay(pdMS_TO_TICKS(60));
                board_beep(80);
                ticks_since_refresh = 1000;
            }
        }
        last_k1 = k1_now;

        ticks_since_refresh += 50;
        if (s_force_redraw)
        {
            s_force_redraw = false;
            ticks_since_refresh = 1000;
        }
        if (ticks_since_refresh >= 1000)
        {
            ticks_since_refresh = 0;
            ssd1306_clear();

            if (s_page == PAGE_ENERGY_METER)
            {
                app_config_t dcfg;
                app_config_get(&dcfg);
                bool one_phase = (dcfg.phase_count == 1);

                // Top header banner
                ssd1306_draw_rect(0, 0, 64, 10, true, true);
                ssd1306_draw_string(2, 1, one_phase ? "EMS 1-PHASE" : "EMS 3-PHASE", true);

                energy_meter_snapshot_t s;
                if (energy_meter_get(&s) && s.valid)
                {
                    snprintf(line, sizeof(line), "G:%s W:%s",
                             s.mains_present ? "OK" : "NO",
                             wifi_app_is_connected() ? "OK" : "..");
                    ssd1306_draw_string(2, 12, line, false);

                    snprintf(line, sizeof(line), "%5.2f Hz", s.data.voltage_frequency);
                    ssd1306_draw_string(2, 21, line, false);

                    ssd1306_draw_hline(0, 30, 64, true);

                    snprintf(line, sizeof(line), "Va:%5.1fV", s.data.voltage_a);
                    ssd1306_draw_string(2, 33, line, false);
                    snprintf(line, sizeof(line), "Ia:%5.2fA", s.data.current_a);
                    ssd1306_draw_string(2, 42, line, false);

                    if (one_phase)
                    {
                        ssd1306_draw_hline(0, 54, 64, true);
                        snprintf(line, sizeof(line), "P:%5luW", (unsigned long)s.data.total_active_power_w);
                        ssd1306_draw_string(2, 60, line, false);
                        snprintf(line, sizeof(line), "E:%5.1fkWh", s.data.total_energy_kwh);
                        ssd1306_draw_string(2, 74, line, false);
                        snprintf(line, sizeof(line), "PF: %4.2f", s.data.power_factor_total);
                        ssd1306_draw_string(2, 88, line, false);
                    }
                    else
                    {
                        ssd1306_draw_hline(0, 51, 64, true);

                        snprintf(line, sizeof(line), "Vb:%5.1fV", s.data.voltage_b);
                        ssd1306_draw_string(2, 54, line, false);
                        snprintf(line, sizeof(line), "Ib:%5.2fA", s.data.current_b);
                        ssd1306_draw_string(2, 63, line, false);

                        ssd1306_draw_hline(0, 72, 64, true);

                        snprintf(line, sizeof(line), "Vc:%5.1fV", s.data.voltage_c);
                        ssd1306_draw_string(2, 75, line, false);
                        snprintf(line, sizeof(line), "Ic:%5.2fA", s.data.current_c);
                        ssd1306_draw_string(2, 84, line, false);

                        ssd1306_draw_hline(0, 93, 64, true);

                        snprintf(line, sizeof(line), "P:%5luW", (unsigned long)s.data.total_active_power_w);
                        ssd1306_draw_string(2, 96, line, false);

                        static uint8_t alt_cnt = 0;
                        if ((alt_cnt++ & 2) == 0) {
                            snprintf(line, sizeof(line), "E:%5.1fkWh", s.data.total_energy_kwh);
                        } else {
                            snprintf(line, sizeof(line), "PF: %4.2f", s.data.power_factor_total);
                        }
                        ssd1306_draw_string(2, 105, line, false);
                    }
                }
                else
                {
                    ssd1306_draw_string(2, 35, "Waiting for", false);
                    ssd1306_draw_string(2, 48, "meter data", false);
                    snprintf(line, sizeof(line), "%s", jsy_status_str(s.last_status));
                    ssd1306_draw_string(2, 68, line, false);
                }

                // Page indicator footer
                ssd1306_draw_hline(0, 115, 64, true);
                ssd1306_draw_string(2, 118, "[1/3] K1>", false);
            }
            else if (s_page == PAGE_BATTERY)
            {
                // Top header banner
                ssd1306_draw_rect(0, 0, 64, 10, true, true);
                ssd1306_draw_string(2, 1, "BATTERY 18650", true);

                battery_info_t bat;
                if (battery_get_info(&bat) == ESP_OK)
                {
                    snprintf(line, sizeof(line), "SoC: %3.0f%%", bat.soc);
                    ssd1306_draw_string(2, 13, line, false);

                    // Visual battery charge progress bar (outline 60x7 px)
                    ssd1306_draw_rect(2, 23, 60, 7, false, true);
                    int fill_w = (int)((bat.soc / 100.0f) * 56.0f);
                    if (fill_w > 0)
                    {
                        ssd1306_draw_rect(4, 25, fill_w, 3, true, true);
                    }

                    snprintf(line, sizeof(line), "V: %4.2f V", bat.voltage);
                    ssd1306_draw_string(2, 33, line, false);

                    ssd1306_draw_hline(0, 43, 64, true);

                    ssd1306_draw_string(2, 47, "State:", false);
                    snprintf(line, sizeof(line), "%s", battery_state_str(bat.state));
                    ssd1306_draw_string(2, 57, line, false);

                    ssd1306_draw_hline(0, 68, 64, true);

                    ssd1306_draw_string(2, 72, "Charger:", false);
                    snprintf(line, sizeof(line), "CHRG : %s", bat.chrg_active ? "ON" : "OFF");
                    ssd1306_draw_string(2, 83, line, false);
                    snprintf(line, sizeof(line), "STDBY: %s", bat.stdby_active ? "ON" : "OFF");
                    ssd1306_draw_string(2, 94, line, false);
                }
                else
                {
                    ssd1306_draw_string(2, 45, "ADC Error", false);
                }

                // Page indicator footer
                ssd1306_draw_hline(0, 115, 64, true);
                ssd1306_draw_string(2, 118, "[2/3] K1>", false);
            }
            else if (s_page == PAGE_NETWORK)
            {
                // Top header banner
                ssd1306_draw_rect(0, 0, 64, 10, true, true);
                ssd1306_draw_string(2, 1, "SYS NETWORK", true);

                snprintf(line, sizeof(line), "WiFi:%s", wifi_app_is_connected() ? "OK" : "NO");
                ssd1306_draw_string(2, 13, line, false);

                if (wifi_app_is_portal_active())
                {
                    ssd1306_draw_string(2, 24, "Setup AP:", false);
                    ssd1306_draw_string(2, 34, wifi_app_get_ap_ssid(), false);
                    ssd1306_draw_string(2, 46, "192.168.", false);
                    ssd1306_draw_string(2, 56, "4.1", false);
                }
                else if (wifi_app_is_connected())
                {
                    snprintf(line, sizeof(line), "Sig:%ddBm", (int)wifi_app_get_rssi());
                    ssd1306_draw_string(2, 23, line, false);

                    ssd1306_draw_hline(0, 33, 64, true);

                    ssd1306_draw_string(2, 36, "IP Addr:", false);
                    const char *ip = wifi_app_get_ip_str();
                    const char *dot2 = strchr(ip, '.');
                    if (dot2) dot2 = strchr(dot2 + 1, '.');
                    if (dot2)
                    {
                        char p1[12] = {0};
                        char p2[12] = {0};
                        int len1 = (int)(dot2 - ip + 1);
                        strncpy(p1, ip, len1);
                        strncpy(p2, dot2 + 1, sizeof(p2) - 1);
                        ssd1306_draw_string(2, 47, p1, false);
                        ssd1306_draw_string(2, 57, p2, false);
                    }
                    else
                    {
                        ssd1306_draw_string(2, 47, ip, false);
                    }
                }
                else
                {
                    ssd1306_draw_string(2, 28, "Not", false);
                    ssd1306_draw_string(2, 40, "connected", false);
                }

                ssd1306_draw_hline(0, 69, 64, true);

                uint32_t up_s = (uint32_t)(esp_timer_get_time() / 1000000);
                snprintf(line, sizeof(line), "Up: %luh%02lum",
                         (unsigned long)(up_s / 3600),
                         (unsigned long)((up_s % 3600) / 60));
                ssd1306_draw_string(2, 73, line, false);

                energy_meter_snapshot_t s;
                if (energy_meter_get(&s))
                {
                    snprintf(line, sizeof(line), "Polls:%lu", (unsigned long)s.ok_count);
                    ssd1306_draw_string(2, 85, line, false);
                    snprintf(line, sizeof(line), "Fails:%lu", (unsigned long)s.fail_count);
                    ssd1306_draw_string(2, 97, line, false);
                }

                // Page indicator footer
                ssd1306_draw_hline(0, 115, 64, true);
                ssd1306_draw_string(2, 118, "[3/3] K1>", false);
            }

            ssd1306_update();
        }

        vTaskDelay(pdMS_TO_TICKS(50)); // Fast polling for snappy K1 button responsiveness
    }
}

static bool parse_on_off(const char *arg, bool *out)
{
    if (strcmp(arg, "on") == 0 || strcmp(arg, "1") == 0) {
        *out = true;
        return true;
    }
    if (strcmp(arg, "off") == 0 || strcmp(arg, "0") == 0) {
        *out = false;
        return true;
    }
    return false;
}

static void format_uptime(char *buf, size_t size)
{
    uint32_t total_s = (uint32_t)(esp_timer_get_time() / 1000000ULL);
    uint32_t days    = total_s / 86400U;
    uint32_t hours   = (total_s % 86400U) / 3600U;
    uint32_t mins    = (total_s % 3600U) / 60U;
    uint32_t secs    = total_s % 60U;
    snprintf(buf, size, "%lud %02luh %02lum %02lus",
             (unsigned long)days, (unsigned long)hours,
             (unsigned long)mins, (unsigned long)secs);
}

static void write_cli_header_lines(void)
{
    char up[32];
    app_config_t cfg;
    app_config_get(&cfg);
    format_uptime(up, sizeof(up));
    clavda_serial_printf("\033[1;33m========================================\033[K\n");
    clavda_serial_printf("  EMS Online | %s | FW v%s\033[K\n", cfg.location, CLAVDA_FIRMWARE_VERSION);
    clavda_serial_printf("  Up: %s\033[K\n", up);
    clavda_serial_printf("  WiFi: %s (%s)\033[K\n", wifi_app_get_ssid(), wifi_app_get_ip_str());
    clavda_serial_printf("  Type \"help\" for commands\033[K\n");
    clavda_serial_printf("========================================\033[0m\033[K\n");
}

static void print_cli_header(void)
{
    clavda_serial_printf("\033[1;1H");
    write_cli_header_lines();
}

static void update_cli_header_realtime(void)
{
    clavda_serial_printf("\033[s\033[1;1H");
    write_cli_header_lines();
    clavda_serial_printf("\033[u");
}

static void cmd_status(void)
{
    char up[32];
    app_config_t cfg;
    app_config_get(&cfg);
    format_uptime(up, sizeof(up));
    clavda_serial_printf("--- System Status ---\n");
    clavda_serial_printf("  Location   : %s\n", cfg.location);
    clavda_serial_printf("  FW Version : %s\n", CLAVDA_FIRMWARE_VERSION);
    clavda_serial_printf("  Uptime     : %s\n", up);
    clavda_serial_printf("  Free Heap  : %u B\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    clavda_serial_printf("  Reset      : %s\n", reset_reason_text(esp_reset_reason()));
    clavda_serial_printf("  WiFi       : %s\n", wifi_app_get_status_str());
    clavda_serial_printf("  SSID       : %s\n", wifi_app_get_ssid());
    clavda_serial_printf("  IP Addr    : %s\n", wifi_app_get_ip_str());
    clavda_serial_printf("  Log Web UI : http://%s:8080\n", wifi_app_get_ip_str());
    clavda_serial_printf("  RSSI       : %d dBm\n", (int)wifi_app_get_rssi());
    clavda_serial_printf("  OLED Page  : %d/%d\n", (int)s_page + 1, PAGE_COUNT);
}

static void cmd_meter(void)
{
    energy_meter_snapshot_t s;
    if (!energy_meter_get(&s)) {
        clavda_serial_printf("Meter not initialized\n");
        return;
    }
    if (!s.valid) {
        clavda_serial_printf("--- Energy Meter ---\n");
        if (s.has_data) {
            clavda_serial_printf("  Status     : NO DATA for %lu s (%s)\n",
                                 (unsigned long)(s.age_ms / 1000U), jsy_status_str(s.last_status));
        } else {
            clavda_serial_printf("  Status     : Waiting (%s)\n", jsy_status_str(s.last_status));
        }
        clavda_serial_printf("  Polls      : ok=%lu  fail=%lu\n",
                             (unsigned long)s.ok_count, (unsigned long)s.fail_count);
        return;
    }
    app_config_t cfg;
    app_config_get(&cfg);
    clavda_serial_printf("--- Energy Meter (%u-Phase) ---\n", (unsigned)cfg.phase_count);
    clavda_serial_printf("  Mains      : %s\n", s.mains_present ? "OK" : "NO");
    clavda_serial_printf("  Frequency  : %.2f Hz\n", s.data.voltage_frequency);
    clavda_serial_printf("  Total P    : %lu W (%s)\n", (unsigned long)s.data.total_active_power_w,
                         !s.direction_known ? "direction unknown" : s.exporting ? "EXPORT" : "import");
    clavda_serial_printf("  Total E    : %.2f kWh\n", s.data.total_energy_kwh);
    clavda_serial_printf("  Power Fac  : %.2f\n", s.data.power_factor_total);
    clavda_serial_printf("  Phase A    : %.1f V  |  %.2f A  |  %.2f kWh\n", s.data.voltage_a, s.data.current_a, s.data.energy_a_kwh);
    if (cfg.phase_count == 3) {
        clavda_serial_printf("  Phase B    : %.1f V  |  %.2f A  |  %.2f kWh\n", s.data.voltage_b, s.data.current_b, s.data.energy_b_kwh);
        clavda_serial_printf("  Phase C    : %.1f V  |  %.2f A  |  %.2f kWh\n", s.data.voltage_c, s.data.current_c, s.data.energy_c_kwh);
    }
    clavda_serial_printf("  Polls      : ok=%lu  fail=%lu  age=%lu ms\n",
                         (unsigned long)s.ok_count, (unsigned long)s.fail_count,
                         (unsigned long)s.age_ms);
}

static void cmd_bat(void)
{
    battery_info_t bat;
    if (battery_get_info(&bat) != ESP_OK) {
        clavda_serial_printf("Battery ADC read error\n");
        return;
    }
    clavda_serial_printf("--- Battery 18650 ---\n");
    clavda_serial_printf("  Voltage    : %.2f V\n", bat.voltage);
    clavda_serial_printf("  SoC        : %.0f%%\n", bat.soc);
    clavda_serial_printf("  State      : %s\n", battery_state_str(bat.state));
    clavda_serial_printf("  CHRG Pin   : %s\n", bat.chrg_active ? "ON" : "OFF");
    clavda_serial_printf("  STDBY Pin  : %s\n", bat.stdby_active ? "ON" : "OFF");
}

static void cmd_can(const char *args)
{
    while (*args == ' ') args++;
    if (*args == '\0') {
        can_bus_stats_t st;
        can_bus_get_stats(&st);
        clavda_serial_printf("--- CAN Bus (TWAI) ---\n");
        clavda_serial_printf("  State     : %s\n", st.state_str);
        clavda_serial_printf("  Bitrate   : %lu kbps\n", (unsigned long)st.bitrate_kbps);
        clavda_serial_printf("  Broadcast : %s (0x300-0x303)\n", st.tx_broadcast ? "ON" : "OFF");
        clavda_serial_printf("  RX Mon    : %s\n", st.rx_monitor ? "ON" : "OFF");
        clavda_serial_printf("  TX OK/Fail: %lu / %lu\n", (unsigned long)st.tx_ok, (unsigned long)st.tx_fail);
        clavda_serial_printf("  RX OK/Err : %lu / %lu\n", (unsigned long)st.rx_ok, (unsigned long)st.bus_errors);
        return;
    }

    if (strncmp(args, "mon ", 4) == 0) {
        bool en = (strcmp(args + 4, "on") == 0);
        can_bus_set_monitor(en);
        clavda_serial_printf("CAN RX monitor -> %s\n", en ? "ON" : "OFF");
    } else if (strncmp(args, "tx ", 3) == 0) {
        bool en = (strcmp(args + 3, "on") == 0);
        can_bus_set_broadcast(en);
        clavda_serial_printf("CAN EMS broadcast -> %s\n", en ? "ON" : "OFF");
    } else if (strncmp(args, "speed ", 6) == 0) {
        uint32_t kbps = (uint32_t)atoi(args + 6);
        esp_err_t err = can_bus_set_bitrate(kbps);
        if (err == ESP_OK) {
            clavda_serial_printf("CAN bitrate -> %lu kbps\n", (unsigned long)kbps);
        } else {
            clavda_serial_printf("Invalid CAN bitrate (use 125, 250, 500, 1000)\n");
        }
    } else if (strncmp(args, "send ", 5) == 0) {
        const char *p = args + 5;
        char *end = NULL;
        uint32_t id = (uint32_t)strtoul(p, &end, 16);
        if (end == p) {
            clavda_serial_printf("Usage: can send <hex_id> [b0 b1 ... b7]\n");
            return;
        }
        uint8_t data[8] = {0};
        uint8_t dlc = 0;
        p = end;
        while (*p && dlc < 8) {
            while (*p == ' ') p++;
            if (!*p) break;
            data[dlc++] = (uint8_t)strtoul(p, &end, 16);
            if (end == p) break;
            p = end;
        }
        esp_err_t err = can_bus_send(id, data, dlc);
        clavda_serial_printf("CAN TX 0x%03lX [%u]: %s\n",
                             (unsigned long)id, (unsigned)dlc,
                             err == ESP_OK ? "OK" : esp_err_to_name(err));
    } else {
        clavda_serial_printf("Usage: can | can send <id> [bytes...] | can mon <on|off> | can tx <on|off> | can speed <125|250|500|1000>\n");
    }
}

static void cmd_ocpp(const char *args)
{
    while (*args == ' ') args++;
    ocpp_config_t ocfg;
    app_config_ocpp_get(&ocfg);

    if (*args == '\0') {
        ocpp_status_t st;
        ocpp_client_get_status(&st);
        clavda_serial_printf("--- OCPP 1.6J ---\n");
        clavda_serial_printf("  Enabled   : %s | Connected: %s | Boot: %s\n",
                             ocfg.enabled ? "YES" : "NO",
                             st.connected ? "YES" : "NO",
                             st.boot_accepted ? "Accepted" : "Pending");
        clavda_serial_printf("  URL       : %s\n", ocfg.url[0] ? ocfg.url : "(not set)");
        clavda_serial_printf("  CP ID     : %s\n", ocfg.cp_id);
        clavda_serial_printf("  Status    : %s (%s) | TxID: %ld\n",
                             st.last_status, st.last_error, (long)st.active_tx_id);
        if (st.profile_active) {
            clavda_serial_printf("  Limit     : %.1f A / %.0f W (%uP)\n",
                                 st.limit_amps, st.limit_watts, (unsigned)st.limit_phases);
        } else {
            clavda_serial_printf("  Limit     : Unlimited (no active profile)\n");
        }
        clavda_serial_printf("  Msgs TX/RX: %lu / %lu | Queued: %lu | Simulation: %s\n",
                             (unsigned long)st.tx_msgs, (unsigned long)st.rx_msgs,
                             (unsigned long)st.queued, st.simulate ? "ON" : "OFF");
        return;
    }

    if (strcmp(args, "start") == 0) {
        ocfg.enabled = true;
        app_config_ocpp_set(&ocfg);
        ocpp_client_reconnect();
        clavda_serial_printf("OCPP -> ENABLED\n");
    } else if (strcmp(args, "stop") == 0) {
        ocfg.enabled = false;
        app_config_ocpp_set(&ocfg);
        ocpp_client_reconnect();
        clavda_serial_printf("OCPP -> DISABLED\n");
    } else if (strcmp(args, "reconnect") == 0) {
        ocpp_client_reconnect();
        clavda_serial_printf("OCPP reconnecting...\n");
    } else if (strcmp(args, "mv") == 0) {
        esp_err_t err = ocpp_client_send_meter_values();
        clavda_serial_printf("OCPP MeterValues -> %s\n", esp_err_to_name(err));
    } else if (strcmp(args, "hb") == 0) {
        esp_err_t err = ocpp_client_send_heartbeat();
        clavda_serial_printf("OCPP Heartbeat -> %s\n", esp_err_to_name(err));
    } else if (strcmp(args, "sim on") == 0 || strcmp(args, "sim off") == 0) {
        bool on = (strcmp(args, "sim on") == 0);
        ocpp_client_set_simulation(on);
        clavda_serial_printf("OCPP simulation -> %s%s\n", on ? "ON" : "OFF",
                             on ? " (test only: no charger is controlled)" : "");
    } else if (strncmp(args, "tx start", 8) == 0) {
        const char *tag = args + 8;
        while (*tag == ' ') tag++;
        esp_err_t err = ocpp_client_start_tx(*tag ? tag : "EMS-LOCAL");
        clavda_serial_printf("OCPP Authorize + StartTransaction -> %s\n", esp_err_to_name(err));
        if (err == ESP_ERR_INVALID_STATE) clavda_serial_printf("  Needs: connected, no active session, and \"ocpp sim on\"\n");
    } else if (strcmp(args, "tx stop") == 0) {
        esp_err_t err = ocpp_client_stop_tx("Local");
        clavda_serial_printf("OCPP StopTransaction -> %s\n", esp_err_to_name(err));
    } else {
        clavda_serial_printf("Usage: ocpp | ocpp start|stop|reconnect|mv|hb | ocpp sim on|off | ocpp tx start [tag] | ocpp tx stop\n");
    }
}

static void cmd_time(const char *args)
{
    while (*args == ' ') args++;
    if (*args == '\0') {
        app_config_t ac;
        app_config_get(&ac);
        setenv("TZ", ac.tz_str, 1);
        tzset();
        time_t now = time(NULL);
        struct tm tm_now;
        localtime_r(&now, &tm_now);
        char ts[32];
        strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", &tm_now);
        clavda_serial_printf("--- Clock / NTP ---\n");
        clavda_serial_printf("  Local Time : %s (%s)\n", ts,
                             log_manager_is_time_synced() ? "SYNCED" : "NOT SYNCED");
        clavda_serial_printf("  Timezone   : %s\n", ac.tz_str);
        return;
    }
    if (strcmp(args, "sync") == 0) {
        log_manager_sync_time_now();
        clavda_serial_printf("NTP sync triggered (pool.ntp.org)\n");
    } else if (strncmp(args, "set ", 4) == 0) {
        esp_err_t err = log_manager_set_time_manual(args + 4);
        if (err == ESP_OK) {
            clavda_serial_printf("Clock set to %s\n", args + 4);
        } else {
            clavda_serial_printf("Usage: time set YYYY-MM-DD HH:MM:SS\n");
        }
    } else {
        clavda_serial_printf("Usage: time | time sync | time set YYYY-MM-DD HH:MM:SS\n");
    }
}

static void cmd_help(void)
{
    clavda_serial_printf("=== EMS Commands ===\n");
    clavda_serial_printf("  help                           - Show this list\n");
    clavda_serial_printf("  status                         - System, WiFi, heap, uptime\n");
    clavda_serial_printf("  report                         - Print full EMS report once\n");
    clavda_serial_printf("  meter                          - JSY-MK-333G meter data\n");
    clavda_serial_printf("  log [start|stop|clear]         - CSV meter logger\n");
    clavda_serial_printf("  logpipe [on|off]               - Toggle live EMS report stream\n");
    clavda_serial_printf("  events [list|YYYY-MM-DD|err|warn|idf|clear] - 30-day logs\n");
    clavda_serial_printf("  energy                         - Daily/Week/Month/Year kWh\n");
    clavda_serial_printf("  config                         - Show NVS thresholds & settings\n");
    clavda_serial_printf("  set <key> <val>                - Update setting remotely\n");
    clavda_serial_printf("  bat                            - 18650 battery & charger\n");
    clavda_serial_printf("  relays                         - Show relay states\n");
    clavda_serial_printf("  relay <1|2> <on|off>           - Switch relay 1 or 2\n");
    clavda_serial_printf("  rails                          - Show power rail states\n");
    clavda_serial_printf("  rail <em|can485|pcie> <on|off> - Switch power rail\n");
    clavda_serial_printf("  rs485 <text>                   - Send text over RS-485\n");
    clavda_serial_printf("  can [send|mon|tx|speed]        - CAN bus status & control\n");
    clavda_serial_printf("  ocpp [start|stop|mv|hb|sim|tx] - OCPP 1.6J status & control\n");
    clavda_serial_printf("  time [sync|set YYYY-MM-DD HH:MM:SS] - Show/sync/set RTC clock\n");
    clavda_serial_printf("  page <1|2|3>                   - Switch OLED page\n");
    clavda_serial_printf("  wifi <ssid> <pass>             - Save Wi-Fi & connect\n");
    clavda_serial_printf("  wifi <scan|list|del <ssid>>    - Pick strongest RSSI / manage saved\n");
    clavda_serial_printf("  wifi portal                    - Start 192.168.4.1 setup AP\n");
    clavda_serial_printf("  clear                          - Clear serial monitor\n");
    clavda_serial_printf("  beep                           - Sound buzzer\n");
    clavda_serial_printf("  reboot                         - Restart ESP32\n");
}

static void cmd_report(void)
{
    char up[32];
    format_uptime(up, sizeof(up));
    clavda_serial_printf("=== EMS Report (Up: %s) ===\n", up);
    cmd_meter();
    cmd_bat();
    clavda_serial_printf("--- Wi-Fi ---\n");
    clavda_serial_printf("  Status     : %s\n", wifi_app_get_status_str());
    clavda_serial_printf("  SSID       : %s\n", wifi_app_get_ssid());
    clavda_serial_printf("  IP Addr    : %s\n", wifi_app_get_ip_str());
    clavda_serial_printf("  Log Web UI : http://%s:8080\n", wifi_app_get_ip_str());
    clavda_serial_printf("  RSSI       : %d dBm\n", (int)wifi_app_get_rssi());
}

static void cmd_energy(void)
{
    float td = 0, wk = 0, mo = 0, yr = 0;
    energy_day_summary_t days[7];
    size_t cnt = 0;
    meter_log_get_energy_totals(&td, &wk, &mo, &yr, days, 7, &cnt);
    clavda_serial_printf("--- Energy Summary ---\n");
    clavda_serial_printf("  Today : %.2f kWh | Week : %.2f kWh\n", td, wk);
    clavda_serial_printf("  Month : %.2f kWh | Year : %.2f kWh\n", mo, yr);
    for (size_t i = cnt; i > 0; i--) {
        clavda_serial_printf("  %s : %.2f kWh (Peak %lu W)\n",
                             days[i - 1].date, days[i - 1].kwh, (unsigned long)days[i - 1].peak_w);
    }
}

static void cmd_config(void)
{
    app_config_t c;
    app_config_get(&c);
    clavda_serial_printf("--- NVS Settings ---\n");
    clavda_serial_printf("  loc=%.31s | phase=%u | tariff=%.2f | tz=%s\n",
                         c.location, (unsigned)c.phase_count, c.tariff_per_kwh, c.tz_str);
    clavda_serial_printf("  ov=%.1fV | uv=%.1fV | oc=%.1fA | bat_low=%u%% | bat_crit=%u%%\n",
                         c.over_volt_v, c.under_volt_v, c.over_curr_a,
                         (unsigned)c.bat_low_soc, (unsigned)c.bat_crit_soc);
    clavda_serial_printf("  eco_delay=%us | sleep_soc=%u%% | sleep_wake=%us | csv_int=%us | beep=%u\n",
                         (unsigned)c.eco_delay_s, (unsigned)c.sleep_soc, (unsigned)c.sleep_wake_s,
                         (unsigned)c.csv_interval_s, (unsigned)c.beep_on_fault);
    ocpp_config_t oc;
    app_config_ocpp_get(&oc);
    clavda_serial_printf("  ocpp_en=%u | ocpp_id=%s | ocpp_hb=%us | ocpp_mv=%us\n",
                         (unsigned)oc.enabled, oc.cp_id,
                         (unsigned)oc.heartbeat_s, (unsigned)oc.meter_interval_s);
    clavda_serial_printf("  ocpp_url=%s\n", oc.url[0] ? oc.url : "(not set)");
}

static void cmd_set(const char *args)
{
    char key[20] = {0}, val[128] = {0};
    if (sscanf(args, "%19s %127[^\n]", key, val) < 2) {
        clavda_serial_printf("Keys: loc, phase(1|3), ov, uv, oc, bat_low, bat_crit, eco_delay, sleep_soc, sleep_wake, csv_int, tariff, beep(0|1), tz, ocpp_en(0|1), ocpp_url, ocpp_id, ocpp_key, ocpp_hb, ocpp_mv\n");
        return;
    }
    if (strncmp(key, "ocpp_", 5) == 0) {
        ocpp_config_t oc;
        app_config_ocpp_get(&oc);
        if      (strcmp(key, "ocpp_en") == 0)  oc.enabled = (atoi(val) != 0);
        else if (strcmp(key, "ocpp_url") == 0) { strncpy(oc.url, val, sizeof(oc.url) - 1); oc.url[sizeof(oc.url) - 1] = '\0'; }
        else if (strcmp(key, "ocpp_id") == 0)  { strncpy(oc.cp_id, val, sizeof(oc.cp_id) - 1); oc.cp_id[sizeof(oc.cp_id) - 1] = '\0'; }
        else if (strcmp(key, "ocpp_key") == 0) { strncpy(oc.auth_key, val, sizeof(oc.auth_key) - 1); oc.auth_key[sizeof(oc.auth_key) - 1] = '\0'; }
        else if (strcmp(key, "ocpp_hb") == 0)  oc.heartbeat_s = (uint16_t)atoi(val);
        else if (strcmp(key, "ocpp_mv") == 0)  oc.meter_interval_s = (uint16_t)atoi(val);
        else { clavda_serial_printf("Unknown key: %s\n", key); return; }
        app_config_ocpp_set(&oc);
        ocpp_client_reconnect();
        log_mgr_event(LOG_LVL_INFO, "CFG", "CLI set %s", key);
        clavda_serial_printf("Saved %s\n", key);
        return;
    }
    app_config_t c;
    app_config_get(&c);
    if      (strcmp(key, "loc") == 0)        { strncpy(c.location, val, sizeof(c.location) - 1); c.location[sizeof(c.location) - 1] = '\0'; }
    else if (strcmp(key, "tz") == 0)         { strncpy(c.tz_str, val, sizeof(c.tz_str) - 1); c.tz_str[sizeof(c.tz_str) - 1] = '\0'; setenv("TZ", c.tz_str, 1); tzset(); }
    else if (strcmp(key, "phase") == 0)      c.phase_count    = (uint8_t)atoi(val);
    else if (strcmp(key, "ov") == 0)         c.over_volt_v    = strtof(val, NULL);
    else if (strcmp(key, "uv") == 0)         c.under_volt_v   = strtof(val, NULL);
    else if (strcmp(key, "oc") == 0)         c.over_curr_a    = strtof(val, NULL);
    else if (strcmp(key, "bat_low") == 0)    c.bat_low_soc    = (uint8_t)atoi(val);
    else if (strcmp(key, "bat_crit") == 0)   c.bat_crit_soc   = (uint8_t)atoi(val);
    else if (strcmp(key, "eco_delay") == 0)  c.eco_delay_s    = (uint16_t)atoi(val);
    else if (strcmp(key, "sleep_soc") == 0)  c.sleep_soc      = (uint8_t)atoi(val);
    else if (strcmp(key, "sleep_wake") == 0) c.sleep_wake_s   = (uint16_t)atoi(val);
    else if (strcmp(key, "csv_int") == 0)    c.csv_interval_s = (uint16_t)atoi(val);
    else if (strcmp(key, "tariff") == 0)     c.tariff_per_kwh = strtof(val, NULL);
    else if (strcmp(key, "beep") == 0)       c.beep_on_fault  = (atoi(val) != 0);
    else { clavda_serial_printf("Unknown key: %s\n", key); return; }

    app_config_set(&c);
    log_mgr_event(LOG_LVL_INFO, "CFG", "CLI set %s=%s", key, val);
    clavda_serial_printf("Saved %s -> %s\n", key, val);
}

// A line typed in the console's Serial Monitor arrives here.
static void onMessage(const char *line, size_t len, void *user)
{
    (void)len;
    (void)user;
    if (!line || line[0] == '\0') {
        return;
    }

    if (strcmp(line, "help") == 0) {
        cmd_help();
    } else if (strcmp(line, "status") == 0) {
        cmd_status();
    } else if (strcmp(line, "report") == 0) {
        cmd_report();
    } else if (strcmp(line, "meter") == 0) {
        cmd_meter();
    } else if (strcmp(line, "logpipe") == 0) {
        s_log_pipe = !s_log_pipe;
        clavda_serial_capture_logs(s_log_pipe);
        clavda_serial_printf("Log pipe -> %s\n", s_log_pipe ? "ON" : "OFF");
    } else if (strncmp(line, "logpipe ", 8) == 0) {
        bool on = false;
        if (parse_on_off(line + 8, &on)) {
            s_log_pipe = on;
            clavda_serial_capture_logs(s_log_pipe);
            clavda_serial_printf("Log pipe -> %s\n", s_log_pipe ? "ON" : "OFF");
        } else {
            clavda_serial_printf("Usage: logpipe [on|off]\n");
        }
    } else if (strcmp(line, "log") == 0) {
        size_t bytes = 0;
        uint32_t rows = 0;
        meter_log_get_stats(&bytes, &rows);
        clavda_serial_printf("--- CSV Log (/spiffs/meter.csv) ---\n");
        clavda_serial_printf("  Logging : %s\n", meter_log_is_enabled() ? "ON" : "OFF");
        clavda_serial_printf("  Rows    : %lu (this boot)\n", (unsigned long)rows);
        clavda_serial_printf("  Size    : %u bytes\n", (unsigned)bytes);
    } else if (strcmp(line, "log start") == 0) {
        meter_log_set_enabled(true);
        clavda_serial_printf("CSV logging -> ON\n");
    } else if (strcmp(line, "log stop") == 0) {
        meter_log_set_enabled(false);
        clavda_serial_printf("CSV logging -> OFF\n");
    } else if (strcmp(line, "log clear") == 0) {
        meter_log_clear();
        clavda_serial_printf("CSV log cleared\n");
    } else if (strcmp(line, "events") == 0) {
        log_mgr_dump_events(NULL, 20);
    } else if (strcmp(line, "events list") == 0) {
        log_mgr_list_dates();
    } else if (strcmp(line, "events err") == 0) {
        log_mgr_dump_events("[ERR ]", 20);
    } else if (strcmp(line, "events warn") == 0) {
        log_mgr_dump_events("[WARN]", 20);
    } else if (strcmp(line, "events idf") == 0) {
        log_mgr_dump_idf(20);
    } else if (strcmp(line, "events clear") == 0) {
        log_mgr_clear_events();
        log_mgr_clear_idf();
        clavda_serial_printf("Event & IDF logs cleared\n");
    } else if (strncmp(line, "events ", 7) == 0) {
        log_mgr_dump_date(line + 7, 30);
    } else if (strcmp(line, "bat") == 0) {
        cmd_bat();
    } else if (strcmp(line, "relays") == 0) {
        clavda_serial_printf("--- Relays ---\n");
        clavda_serial_printf("  RLY1 : %s\n", board_relay_get(BOARD_RELAY_1) ? "ON" : "OFF");
        clavda_serial_printf("  RLY2 : %s\n", board_relay_get(BOARD_RELAY_2) ? "ON" : "OFF");
    } else if (strncmp(line, "relay ", 6) == 0) {
        int ch = 0;
        char state[8] = {0};
        bool on = false;
        if (sscanf(line + 6, "%d %7s", &ch, state) == 2 &&
            (ch == 1 || ch == 2) && parse_on_off(state, &on)) {
            board_relay_t r = (ch == 1) ? BOARD_RELAY_1 : BOARD_RELAY_2;
            board_relay_set(r, on);
            log_mgr_event(LOG_LVL_INFO, "CLI", "RLY%d -> %s", ch, on ? "ON" : "OFF");
            clavda_serial_printf("RLY%d -> %s\n", ch, on ? "ON" : "OFF");
        } else {
            clavda_serial_printf("Usage: relay <1|2> <on|off>\n");
        }
    } else if (strcmp(line, "rails") == 0) {
        clavda_serial_printf("--- Power Rails ---\n");
        clavda_serial_printf("  EM_3V3    : %s\n", board_rail_get(BOARD_RAIL_EM_3V3) ? "ON" : "OFF");
        clavda_serial_printf("  CAN485_5V : %s\n", board_rail_get(BOARD_RAIL_CAN485_5V) ? "ON" : "OFF");
        clavda_serial_printf("  PCIE_3V3  : %s\n", board_rail_get(BOARD_RAIL_PCIE_3V3) ? "ON" : "OFF");
    } else if (strncmp(line, "rail ", 5) == 0) {
        static const struct {
            const char *name;
            board_rail_t rail;
        } rail_map[] = {
            {"em",     BOARD_RAIL_EM_3V3},
            {"can485", BOARD_RAIL_CAN485_5V},
            {"pcie",   BOARD_RAIL_PCIE_3V3},
        };
        char name[12] = {0}, state[8] = {0};
        bool on = false;
        bool matched = false;
        if (sscanf(line + 5, "%11s %7s", name, state) == 2 && parse_on_off(state, &on)) {
            for (size_t i = 0; i < sizeof(rail_map) / sizeof(rail_map[0]); i++) {
                if (strcmp(name, rail_map[i].name) == 0) {
                    board_rail_set(rail_map[i].rail, on);
                    log_mgr_event(LOG_LVL_INFO, "RAIL", "Rail %s -> %s (CLI)", name, on ? "ON" : "OFF");
                    clavda_serial_printf("Rail %s -> %s\n", name, on ? "ON" : "OFF");
                    matched = true;
                    break;
                }
            }
        }
        if (!matched) {
            clavda_serial_printf("Usage: rail <em|can485|pcie> <on|off>\n");
        }
    } else if (strncmp(line, "rs485 ", 6) == 0 && line[6] != '\0') {
        char tx[132];
        int n = snprintf(tx, sizeof(tx), "%s\r\n", line + 6);
        rs485_port_send((const uint8_t *)tx, (uint16_t)n);
        clavda_serial_printf("RS485 TX (%d B): %s\n", n, line + 6);
    } else if (strncmp(line, "page ", 5) == 0) {
        int p = line[5] - '0';
        if (p >= 1 && p <= PAGE_COUNT && line[6] == '\0') {
            s_page = (display_page_t)(p - 1);
            s_force_redraw = true;
            clavda_serial_printf("OLED page -> %d\n", p);
        } else {
            clavda_serial_printf("Usage: page <1|2|3>\n");
        }
    } else if (strcmp(line, "wifi portal") == 0) {
        wifi_app_start_portal();
        clavda_serial_printf("Setup AP \"%s\" active at http://192.168.4.1\n",
                             wifi_app_get_ap_ssid());
    } else if (strcmp(line, "wifi scan") == 0) {
        wifi_app_connect_strongest();
        clavda_serial_printf("Scanning known Wi-Fi networks for strongest RSSI...\n");
    } else if (strcmp(line, "wifi list") == 0) {
        wifi_cred_t list[WIFI_MAX_SAVED];
        size_t cnt = wifi_app_get_saved_list(list, WIFI_MAX_SAVED);
        clavda_serial_printf("--- Saved Wi-Fi (%u/%d) ---\n", (unsigned)cnt, WIFI_MAX_SAVED);
        for (size_t i = 0; i < cnt; i++) {
            clavda_serial_printf("  %u. %s\n", (unsigned)(i + 1), list[i].ssid);
        }
        if (WIFI_DEFAULT_SSID[0] != '\0') {
            clavda_serial_printf("  Default: %s\n", WIFI_DEFAULT_SSID);
        }
    } else if (strncmp(line, "wifi del ", 9) == 0 && line[9] != '\0') {
        esp_err_t err = wifi_app_remove_credentials(line + 9);
        clavda_serial_printf("Remove \"%s\": %s\n", line + 9,
                             err == ESP_OK ? "OK" : esp_err_to_name(err));
    } else if (strncmp(line, "wifi ", 5) == 0) {
        char new_ssid[33] = {0}, new_pass[65] = {0};
        int n = sscanf(line + 5, "%32s %64s", new_ssid, new_pass);
        if (n >= 1) {
            wifi_app_set_credentials(new_ssid, (n == 2) ? new_pass : "");
            clavda_serial_printf("Wi-Fi saved \"%s\" to NVS\n", new_ssid);
        } else {
            clavda_serial_printf("Usage: wifi <ssid> <pass> | wifi scan | wifi list | wifi del <ssid> | wifi portal\n");
        }
    } else if (strcmp(line, "clear") == 0 || strcmp(line, "cls") == 0) {
        clavda_serial_printf("\033[2J\033[H");
        print_cli_header();
    } else if (strcmp(line, "beep") == 0) {
        board_beep(100);
        log_mgr_event(LOG_LVL_INFO, "BUZZ", "Buzzer beep (CLI)");
        clavda_serial_printf("Beep!\n");
    } else if (strcmp(line, "can") == 0) {
        cmd_can("");
    } else if (strncmp(line, "can ", 4) == 0) {
        cmd_can(line + 4);
    } else if (strcmp(line, "ocpp") == 0) {
        cmd_ocpp("");
    } else if (strncmp(line, "ocpp ", 5) == 0) {
        cmd_ocpp(line + 5);
    } else if (strcmp(line, "time") == 0) {
        cmd_time("");
    } else if (strncmp(line, "time ", 5) == 0) {
        cmd_time(line + 5);
    } else if (strcmp(line, "energy") == 0) {
        cmd_energy();
    } else if (strcmp(line, "config") == 0) {
        cmd_config();
    } else if (strncmp(line, "set ", 4) == 0) {
        cmd_set(line + 4);
    } else if (strcmp(line, "set") == 0) {
        cmd_set("");
    } else if (strcmp(line, "reboot") == 0) {
        clavda_serial_printf("Rebooting...\n");
        meter_log_flush();
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_restart();
    } else {
        clavda_serial_printf("Unknown: %s (try \"help\")\n", line);
    }
}

/* Sound 3 short beeps on critical faults when beep_on_fault is enabled */
static void beep_fault_alert(void)
{
    for (int i = 0; i < 3; i++) {
        board_beep(120);
        if (i < 2) vTaskDelay(pdMS_TO_TICKS(80));
    }
}

/* Evaluate meter & battery snapshots against NVS thresholds with hysteresis */
static void check_ems_fault_events(bool meter_ok, const energy_meter_snapshot_t *s, const app_config_t *cfg)
{
    static int  prev_mains      = -1;
    static int  prev_comm       = -1;
    static bool over_volt_active  = false;
    static bool under_volt_active = false;
    static bool over_curr_active  = false;
    static bool low_bat_logged    = false;
    static bool crit_bat_logged   = false;

    bool comm_ok = (meter_ok && s->age_ms <= 15000);
    if (prev_comm != -1 && (int)comm_ok != prev_comm) {
        log_mgr_event(comm_ok ? LOG_LVL_INFO : LOG_LVL_WARN,
                      "METER", comm_ok ? "Energy meter communication restored"
                                       : "Energy meter communication lost");
    }
    if (meter_ok || prev_comm == 1) {
        prev_comm = comm_ok ? 1 : 0;
    }

    if (meter_ok) {
        int cur_mains = s->mains_present ? 1 : 0;
        if (prev_mains != -1 && cur_mains != prev_mains) {
            log_mgr_event(cur_mains ? LOG_LVL_INFO : LOG_LVL_ERR,
                          "GRID", cur_mains ? "Mains power restored" : "Mains power LOST");
            if (!cur_mains && cfg->beep_on_fault) beep_fault_alert();
        }
        prev_mains = cur_mains;

        float va = s->data.voltage_a, vb = s->data.voltage_b, vc = s->data.voltage_c;
        float vmax = fmaxf(va, fmaxf(vb, vc));
        if (!over_volt_active && vmax > cfg->over_volt_v) {
            log_mgr_event(LOG_LVL_ERR, "VOLT",
                          "Over-voltage: Va=%.1fV Vb=%.1fV Vc=%.1fV", va, vb, vc);
            if (cfg->beep_on_fault) beep_fault_alert();
            over_volt_active = true;
        } else if (over_volt_active && vmax < (cfg->over_volt_v - 5.0f)) {
            log_mgr_event(LOG_LVL_INFO, "VOLT",
                          "Over-voltage cleared (max %.1fV)", vmax);
            over_volt_active = false;
        }

        if (s->mains_present) {
            bool uv = ((va > 20.0f && va < cfg->under_volt_v) ||
                       (vb > 20.0f && vb < cfg->under_volt_v) ||
                       (vc > 20.0f && vc < cfg->under_volt_v));
            bool uv_clr = ((va <= 20.0f || va > (cfg->under_volt_v + 7.0f)) &&
                           (vb <= 20.0f || vb > (cfg->under_volt_v + 7.0f)) &&
                           (vc <= 20.0f || vc > (cfg->under_volt_v + 7.0f)));
            if (!under_volt_active && uv) {
                log_mgr_event(LOG_LVL_WARN, "VOLT",
                              "Under-voltage: Va=%.1fV Vb=%.1fV Vc=%.1fV", va, vb, vc);
                under_volt_active = true;
            } else if (under_volt_active && uv_clr) {
                log_mgr_event(LOG_LVL_INFO, "VOLT", "Under-voltage cleared");
                under_volt_active = false;
            }
        }

        float ia = s->data.current_a, ib = s->data.current_b, ic = s->data.current_c;
        float imax = fmaxf(ia, fmaxf(ib, ic));
        if (!over_curr_active && imax > cfg->over_curr_a) {
            log_mgr_event(LOG_LVL_ERR, "CURR",
                          "Over-current: Ia=%.2fA Ib=%.2fA Ic=%.2fA", ia, ib, ic);
            if (cfg->beep_on_fault) beep_fault_alert();
            over_curr_active = true;
        } else if (over_curr_active && imax < (cfg->over_curr_a - 2.0f)) {
            log_mgr_event(LOG_LVL_INFO, "CURR",
                          "Over-current cleared (max %.2fA)", imax);
            over_curr_active = false;
        }
    }

    battery_info_t bat_chk;
    if (battery_get_info(&bat_chk) == ESP_OK) {
        if (bat_chk.state == BATTERY_DISCHARGING && bat_chk.soc < (float)cfg->bat_crit_soc) {
            if (!crit_bat_logged) {
                log_mgr_event(LOG_LVL_ERR, "BAT", "Critical battery: %.0f%% (%.2fV)",
                              bat_chk.soc, bat_chk.voltage);
                if (cfg->beep_on_fault) beep_fault_alert();
                crit_bat_logged = true;
            }
        } else if (bat_chk.soc > (float)(cfg->bat_crit_soc + 5)) {
            crit_bat_logged = false;
        }

        if (bat_chk.state == BATTERY_DISCHARGING && bat_chk.soc < (float)cfg->bat_low_soc) {
            if (!low_bat_logged) {
                log_mgr_event(LOG_LVL_WARN, "BAT", "Low battery: %.0f%% (%.2fV)",
                              bat_chk.soc, bat_chk.voltage);
                low_bat_logged = true;
            }
        } else if (bat_chk.soc > (float)(cfg->bat_low_soc + 5)) {
            low_bat_logged = false;
        }
    }
}

/* Shut down peripherals and enter ESP32-S3 Deep Sleep; wake on CHRG_N/STDBY_N LOW or timer */
static void enter_deep_sleep_mode(uint16_t wake_s)
{
    meter_log_flush();
    ssd1306_set_power(false);
    esp_wifi_stop();
    board_rails_all_off();

    /* Wake immediately when charger/mains returns (CHRG_N=GPIO5 or STDBY_N=GPIO6 goes LOW) */
    rtc_gpio_init(PIN_CHRG_N);
    rtc_gpio_set_direction(PIN_CHRG_N, RTC_GPIO_MODE_INPUT_ONLY);
    rtc_gpio_pullup_en(PIN_CHRG_N);
    rtc_gpio_pulldown_dis(PIN_CHRG_N);

    rtc_gpio_init(PIN_STDBY_N);
    rtc_gpio_set_direction(PIN_STDBY_N, RTC_GPIO_MODE_INPUT_ONLY);
    rtc_gpio_pullup_en(PIN_STDBY_N);
    rtc_gpio_pulldown_dis(PIN_STDBY_N);

    esp_sleep_enable_ext1_wakeup((1ULL << PIN_CHRG_N) | (1ULL << PIN_STDBY_N),
                                 ESP_EXT1_WAKEUP_ANY_LOW);
    /* Backup timer wakeup to poll AC mains */
    esp_sleep_enable_timer_wakeup((uint64_t)wake_s * 1000000ULL);
    esp_deep_sleep_start();
}

/* 2-stage outage power manager: Eco Mode (light power save) -> Deep Sleep below sleep_soc */
static void manage_outage_power(bool meter_ok, const energy_meter_snapshot_t *s, const app_config_t *cfg)
{
    static uint64_t s_outage_start_ms = 0;
    uint64_t now_ms = (uint64_t)(esp_timer_get_time() / 1000ULL);

    if (meter_ok) {
        if (!s->mains_present) {
            if (s_outage_start_ms == 0) s_outage_start_ms = now_ms;
        } else {
            s_outage_start_ms = 0;
        }
    }

    battery_info_t bat;
    if (battery_get_info(&bat) != ESP_OK) return;

    if (s_eco_mode && ((meter_ok && s->mains_present) || bat.state != BATTERY_DISCHARGING)) {
        s_eco_mode = false;
        s_oled_wake_until_ms = 0;
        esp_wifi_set_ps(WIFI_PS_NONE);
        ssd1306_set_power(true);
        s_force_redraw = true;
        log_mgr_event(LOG_LVL_INFO, "PWR", "Power restored, Normal Mode ON");
        return;
    }

    if (s_outage_start_ms != 0 && (now_ms - s_outage_start_ms) >= ((uint64_t)cfg->eco_delay_s * 1000ULL) &&
        bat.state == BATTERY_DISCHARGING) {
        if (!s_eco_mode) {
            s_eco_mode = true;
            board_rail_set(BOARD_RAIL_CAN485_5V, false);
            board_rail_set(BOARD_RAIL_PCIE_3V3, false);
            esp_wifi_set_ps(WIFI_PS_MAX_MODEM);
            ssd1306_set_power(false);
            log_mgr_event(LOG_LVL_INFO, "PWR", "Outage Eco Mode ON (Wi-Fi modem sleep, OLED/rails off)");
        } else if (s_oled_wake_until_ms > 0 && now_ms >= s_oled_wake_until_ms) {
            s_oled_wake_until_ms = 0;
            ssd1306_set_power(false);
        }

        if (bat.soc < (float)cfg->sleep_soc) {
            log_mgr_event(LOG_LVL_WARN, "PWR",
                          "Battery %.0f%% & mains lost -> Deep Sleep (wake on mains/%us)",
                          bat.soc, (unsigned)cfg->sleep_wake_s);
            vTaskDelay(pdMS_TO_TICKS(200));
            enter_deep_sleep_mode(cfg->sleep_wake_s);
        }
    }
}

void app_main(void)
{
    clavda_serial_begin(115200, 16384);
    clavda_serial_capture_logs(false); /* Keep Clavda Serial Monitor quiet until "log pipe on" */
    clavda_serial_on_message(onMessage, NULL);

    ESP_ERROR_CHECK(board_init());
    print_banner();

    ESP_ERROR_CHECK(app_config_init());
    ESP_ERROR_CHECK(battery_init());

    app_config_t boot_cfg;
    app_config_get(&boot_cfg);

    /* Fast check on Deep Sleep timer wakeup: if still discharging below threshold & no mains, sleep again */
    bool meter_started = false;
    if ((esp_sleep_get_wakeup_causes() & BIT(ESP_SLEEP_WAKEUP_TIMER)) != 0) {
        battery_info_t bat_w;
        if (battery_get_info(&bat_w) == ESP_OK &&
            bat_w.state == BATTERY_DISCHARGING && bat_w.soc < (float)boot_cfg.sleep_soc) {
            ESP_ERROR_CHECK(energy_meter_start());
            meter_started = true;
            bool mains_back = false;
            for (int i = 0; i < 15; i++) {
                vTaskDelay(pdMS_TO_TICKS(200));
                energy_meter_snapshot_t sw;
                if (energy_meter_get(&sw) && sw.valid && sw.mains_present) {
                    mains_back = true;
                    break;
                }
            }
            if (!mains_back) {
                enter_deep_sleep_mode(boot_cfg.sleep_wake_s);
            }
        }
    }

    xTaskCreate(heartbeat_task,  "heartbeat",  3072, NULL, 3, NULL);
#if !EMS_ENABLE_4G_MODEM
    ESP_ERROR_CHECK(rs485_port_init(9600));
#endif
    ESP_ERROR_CHECK(can_bus_init(500));
    ESP_ERROR_CHECK(meter_log_init());
    ESP_ERROR_CHECK(log_manager_init());
    log_mgr_event(LOG_LVL_INFO, "BOOT", "FW v%s started (reset: %s)",
                  CLAVDA_FIRMWARE_VERSION, reset_reason_text(esp_reset_reason()));

    // Create dashboard widgets BEFORE clavda_begin() so initial values &
    // control callbacks are registered as soon as Clavda connects.
    ems_dash_init();

    // 3. Join Wi-Fi via wifi_app (loads credentials from NVS, falls back to
    //    http://192.168.4.1 Setup AP if disconnected for 20s or K1 held 3s).
    ESP_ERROR_CHECK(wifi_app_init());
    ESP_ERROR_CHECK(ocpp_client_init());
    ESP_ERROR_CHECK(modem_4g_init());
    log_manager_start_web();

    // 4. Connect to Clavda. False means device credential header is missing.
    if (!clavda_begin(&CLAVDA_DEVICE)) {
        printf("No credentials: add clavda_EMS-ESP32-01.h from the console.\n");
    }

    xTaskCreate(display_task,    "display",    4096, NULL, 4, NULL);
    if (!meter_started) {
        ESP_ERROR_CHECK(energy_meter_start());
    }

    TickType_t lastReport = 0;
    TickType_t lastCsv    = 0;
    TickType_t lastDash   = 0;
    TickType_t lastHeader = 0;
    size_t prev_monitors  = 0;
    while (1)
    {
        // 5. Keep the connection alive; updates install from here too.
        clavda_loop();

        const TickType_t now = xTaskGetTickCount();
        size_t cur_monitors = clavda_serial_monitors();
        if (prev_monitors == 0 && cur_monitors > 0) {
            clavda_serial_printf("\033[2J\033[H");
            print_cli_header();
            lastHeader = now;
        } else if (cur_monitors > 0 && (now - lastHeader >= pdMS_TO_TICKS(5000))) {
            lastHeader = now;
            update_cli_header_realtime();
        }
        prev_monitors = cur_monitors;

        app_config_t cfg;
        app_config_get(&cfg);
        if (now - lastDash >= pdMS_TO_TICKS(2000)) {
            lastDash = now;
            ems_dash_update();

            energy_meter_snapshot_t sc = {0};
            energy_meter_get(&sc);
            battery_info_t bat = {0};
            battery_get_info(&bat);
            uint8_t relay_mask = (board_relay_get(BOARD_RELAY_1) ? 0x01 : 0x00) |
                                 (board_relay_get(BOARD_RELAY_2) ? 0x02 : 0x00);
            can_bus_publish_ems(&sc, &bat, s_eco_mode, cfg.phase_count, relay_mask);
            ocpp_status_t ost = {0};
            ocpp_client_get_status(&ost);
            can_bus_publish_ocpp(ost.profile_active, ost.limit_amps, ost.limit_watts,
                                 ost.limit_phases, ost.active_tx_id);
        }
        if (now - lastCsv >= pdMS_TO_TICKS((uint32_t)cfg.csv_interval_s * 1000U)) {
            lastCsv = now;
            energy_meter_snapshot_t sc;
            if (energy_meter_get(&sc) && sc.valid) {
                meter_log_append((uint32_t)(now / configTICK_RATE_HZ), &sc);
            }
        }
        if (now - lastReport >= pdMS_TO_TICKS(5000)) {
            lastReport = now;
            static TickType_t lastNtpRetry = 0;
            if (!log_manager_is_time_synced() && wifi_app_is_connected() &&
                (lastNtpRetry == 0 || (now - lastNtpRetry >= pdMS_TO_TICKS(60000)))) {
                lastNtpRetry = now;
                log_manager_sync_time_now();
            }

            energy_meter_snapshot_t s;
            bool meter_ok = (energy_meter_get(&s) && s.valid);
            check_ems_fault_events(meter_ok, &s, &cfg);
            manage_outage_power(meter_ok, &s, &cfg);
            modem_4g_poll(wifi_app_is_connected(), s_eco_mode);

            if (s_log_pipe) {
                char up[32];
                format_uptime(up, sizeof(up));
                ESP_LOGI(TAG, "=== EMS Report (Up: %s) ===", up);
                if (meter_ok) {
                    ESP_LOGI(TAG, "  Mains : %s | Freq: %.2f Hz | P: %lu W | E: %.2f kWh | PF: %.2f",
                             s.mains_present ? "OK" : "NO",
                             s.data.voltage_frequency,
                             (unsigned long)s.data.total_active_power_w,
                             s.data.total_energy_kwh,
                             s.data.power_factor_total);
                    ESP_LOGI(TAG, "  L1    : %.1f V | %.2f A", s.data.voltage_a, s.data.current_a);
                    if (cfg.phase_count == 3) {
                        ESP_LOGI(TAG, "  L2    : %.1f V | %.2f A", s.data.voltage_b, s.data.current_b);
                        ESP_LOGI(TAG, "  L3    : %.1f V | %.2f A", s.data.voltage_c, s.data.current_c);
                    }
                    ESP_LOGI(TAG, "  Polls : ok=%lu | fail=%lu | age=%lu ms",
                             (unsigned long)s.ok_count, (unsigned long)s.fail_count,
                             (unsigned long)s.age_ms);
                } else {
                    ESP_LOGW(TAG, "  Meter : waiting (%s) ok=%lu fail=%lu",
                             jsy_status_str(s.last_status),
                             (unsigned long)s.ok_count, (unsigned long)s.fail_count);
                }

                battery_info_t bat;
                if (battery_get_info(&bat) == ESP_OK) {
                    ESP_LOGI(TAG, "  Bat   : %.2f V (%.0f%%) | %s",
                             bat.voltage, bat.soc, battery_state_str(bat.state));
                }
                ESP_LOGI(TAG, "  WiFi  : %s | %s (%s, %d dBm)",
                         wifi_app_get_status_str(),
                         wifi_app_get_ssid(),
                         wifi_app_get_ip_str(),
                         (int)wifi_app_get_rssi());
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}