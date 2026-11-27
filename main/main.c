#include <stdio.h>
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
#include "ems_dash.h"
#include <string.h>
#include "esp_timer.h"


// 1. Your firmware version. Change it for every build you upload: the
//    console counts an update done once the board reports it.
#define CLAVDA_FIRMWARE_VERSION "1.0.0"

// 2. The library, then this board's credentials from the console.
#include <ClavdaOTA.h>
#include "clavda_device.h"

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
            s_page = (s_page + 1) % PAGE_COUNT;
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
                // Top header banner
                ssd1306_draw_rect(0, 0, 64, 10, true, true);
                ssd1306_draw_string(2, 1, "EMS 3-PHASE", true);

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

                if (wifi_app_is_connected())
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
                else if (wifi_app_is_portal_active())
                {
                    ssd1306_draw_string(2, 24, "Setup AP:", false);
                    ssd1306_draw_string(2, 34, wifi_app_get_ap_ssid(), false);
                    ssd1306_draw_string(2, 46, "192.168.", false);
                    ssd1306_draw_string(2, 56, "4.1", false);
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

static void cmd_status(void)
{
    uint32_t up_s = (uint32_t)(esp_timer_get_time() / 1000000);
    clavda_serial_printf("--- System Status ---\n");
    clavda_serial_printf("  FW Version : %s\n", CLAVDA_FIRMWARE_VERSION);
    clavda_serial_printf("  Uptime     : %lu s\n", (unsigned long)up_s);
    clavda_serial_printf("  Free Heap  : %u B\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    clavda_serial_printf("  Reset      : %s\n", reset_reason_text(esp_reset_reason()));
    clavda_serial_printf("  WiFi       : %s\n", wifi_app_get_status_str());
    clavda_serial_printf("  IP Addr    : %s\n", wifi_app_get_ip_str());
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
        clavda_serial_printf("  Status     : Waiting (%s)\n", jsy_status_str(s.last_status));
        clavda_serial_printf("  Polls      : ok=%lu  fail=%lu\n",
                             (unsigned long)s.ok_count, (unsigned long)s.fail_count);
        return;
    }
    clavda_serial_printf("--- Energy Meter ---\n");
    clavda_serial_printf("  Mains      : %s\n", s.mains_present ? "OK" : "NO");
    clavda_serial_printf("  Frequency  : %.2f Hz\n", s.data.voltage_frequency);
    clavda_serial_printf("  Total P    : %lu W\n", (unsigned long)s.data.total_active_power_w);
    clavda_serial_printf("  Total E    : %.2f kWh\n", s.data.total_energy_kwh);
    clavda_serial_printf("  Power Fac  : %.2f\n", s.data.power_factor_total);
    clavda_serial_printf("  Phase A    : %.1f V  |  %.2f A  |  %.2f kWh\n", s.data.voltage_a, s.data.current_a, s.data.energy_a_kwh);
    clavda_serial_printf("  Phase B    : %.1f V  |  %.2f A  |  %.2f kWh\n", s.data.voltage_b, s.data.current_b, s.data.energy_b_kwh);
    clavda_serial_printf("  Phase C    : %.1f V  |  %.2f A  |  %.2f kWh\n", s.data.voltage_c, s.data.current_c, s.data.energy_c_kwh);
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

static void cmd_help(void)
{
    clavda_serial_printf("=== EMS Commands ===\n");
    clavda_serial_printf("  help                           - Show this list\n");
    clavda_serial_printf("  status                         - System, WiFi, heap, uptime\n");
    clavda_serial_printf("  meter                          - JSY-MK-333G meter data\n");
    clavda_serial_printf("  log [start|stop|dump|clear]    - CSV meter logger\n");
    clavda_serial_printf("  bat                            - 18650 battery & charger\n");
    clavda_serial_printf("  relays                         - Show relay states\n");
    clavda_serial_printf("  relay <1|2> <on|off>           - Switch relay 1 or 2\n");
    clavda_serial_printf("  rails                          - Show power rail states\n");
    clavda_serial_printf("  rail <em|can485|pcie> <on|off> - Switch power rail\n");
    clavda_serial_printf("  rs485 <text>                   - Send text over RS-485\n");
    clavda_serial_printf("  page <1|2|3>                   - Switch OLED page\n");
    clavda_serial_printf("  wifi <ssid> <pass>             - Save Wi-Fi & reconnect\n");
    clavda_serial_printf("  wifi portal                    - Start 192.168.4.1 setup AP\n");
    clavda_serial_printf("  beep                           - Sound buzzer\n");
    clavda_serial_printf("  reboot                         - Restart ESP32\n");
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
    } else if (strcmp(line, "meter") == 0) {
        cmd_meter();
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
    } else if (strcmp(line, "log dump") == 0) {
        meter_log_dump_csv();
    } else if (strcmp(line, "log clear") == 0) {
        meter_log_clear();
        clavda_serial_printf("CSV log cleared\n");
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
    } else if (strncmp(line, "wifi ", 5) == 0) {
        char new_ssid[33] = {0}, new_pass[65] = {0};
        int n = sscanf(line + 5, "%32s %64s", new_ssid, new_pass);
        if (n >= 1) {
            wifi_app_set_credentials(new_ssid, (n == 2) ? new_pass : "");
            clavda_serial_printf("Wi-Fi updated to \"%s\" (saved to NVS)\n", new_ssid);
        } else {
            clavda_serial_printf("Usage: wifi <ssid> <pass>  OR  wifi portal\n");
        }
    } else if (strcmp(line, "beep") == 0) {
        board_beep(100);
        clavda_serial_printf("Beep!\n");
    } else if (strcmp(line, "reboot") == 0) {
        clavda_serial_printf("Rebooting...\n");
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_restart();
    } else {
        clavda_serial_printf("Unknown: %s (try \"help\")\n", line);
    }
}

void app_main(void)
{
    clavda_serial_begin(115200, 0);
    clavda_serial_capture_logs(true);
    clavda_serial_on_message(onMessage, NULL);

    ESP_ERROR_CHECK(board_init());
    print_banner();

    ESP_ERROR_CHECK(battery_init());
    ESP_ERROR_CHECK(rs485_port_init(9600));
    ESP_ERROR_CHECK(meter_log_init());

    // Create dashboard widgets BEFORE clavda_begin() so initial values &
    // control callbacks are registered as soon as Clavda connects.
    ems_dash_init();

    // 3. Join Wi-Fi via wifi_app (loads credentials from NVS, falls back to
    //    http://192.168.4.1 Setup AP if disconnected for 20s or K1 held 3s).
    ESP_ERROR_CHECK(wifi_app_init());

    // 4. Connect to Clavda. False means clavda_device.h is missing.
    if (!clavda_begin(&CLAVDA_DEVICE)) {
        printf("No credentials: add clavda_device.h from the console.\n");
    }

    xTaskCreate(heartbeat_task,  "heartbeat",  3072, NULL, 3, NULL);
    xTaskCreate(display_task,    "display",    4096, NULL, 4, NULL);
    ESP_ERROR_CHECK(energy_meter_start());

    TickType_t lastReport = 0;
    TickType_t lastDash   = 0;
    while (1)
    {
        // 5. Keep the connection alive; updates install from here too.
        clavda_loop();

        const TickType_t now = xTaskGetTickCount();
        if (now - lastDash >= pdMS_TO_TICKS(2000)) {
            lastDash = now;
            ems_dash_update();
        }
        if (now - lastReport >= pdMS_TO_TICKS(5000)) {
            lastReport = now;
            ESP_LOGI(TAG, "=== EMS Report (Up: %lus) ===",
                     (unsigned long)(now / configTICK_RATE_HZ));

            energy_meter_snapshot_t s;
            if (energy_meter_get(&s) && s.valid)
            {
                ESP_LOGI(TAG, "  Mains : %s | Freq: %.2f Hz | P: %lu W | E: %.2f kWh | PF: %.2f",
                         s.mains_present ? "OK" : "NO",
                         s.data.voltage_frequency,
                         (unsigned long)s.data.total_active_power_w,
                         s.data.total_energy_kwh,
                         s.data.power_factor_total);
                ESP_LOGI(TAG, "  L1    : %.1f V | %.2f A", s.data.voltage_a, s.data.current_a);
                ESP_LOGI(TAG, "  L2    : %.1f V | %.2f A", s.data.voltage_b, s.data.current_b);
                ESP_LOGI(TAG, "  L3    : %.1f V | %.2f A", s.data.voltage_c, s.data.current_c);
                ESP_LOGI(TAG, "  Polls : ok=%lu | fail=%lu | age=%lu ms",
                         (unsigned long)s.ok_count, (unsigned long)s.fail_count,
                         (unsigned long)s.age_ms);
            }
            else
            {
                ESP_LOGW(TAG, "  Meter : waiting (%s) ok=%lu fail=%lu",
                         jsy_status_str(s.last_status),
                         (unsigned long)s.ok_count, (unsigned long)s.fail_count);
            }

            meter_log_append((uint32_t)(now / configTICK_RATE_HZ), &s);

            battery_info_t bat;
            if (battery_get_info(&bat) == ESP_OK)
            {
                ESP_LOGI(TAG, "  Bat   : %.2f V (%.0f%%) | %s",
                         bat.voltage, bat.soc, battery_state_str(bat.state));
            }
            ESP_LOGI(TAG, "  WiFi  : %s (%s, %d dBm)",
                     wifi_app_get_status_str(),
                     wifi_app_get_ip_str(),
                     (int)wifi_app_get_rssi());
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}