#include "board.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"  
#include "esp_log.h"

esp_err_t board_init(void)
{
    // 1. Digital Outputs: LED, Buzzer, Relays, Power Enables
    gpio_config_t out_conf = {
        .pin_bit_mask = (1ULL << PIN_LED) |
                        (1ULL << PIN_BUZZER) |
                        (1ULL << PIN_RELAY1) |
                        (1ULL << PIN_RELAY2) |
                        (1ULL << PIN_EN_CAN485_5V) |
                        (1ULL << PIN_EN_EM_3V3) |
                        (1ULL << PIN_EN_PCIE_3V3),
                      
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    esp_err_t err = gpio_config(&out_conf);
    if (err != ESP_OK) return err;

    // Set initial safe states for outputs
    gpio_set_level(PIN_LED, 0);
    gpio_set_level(PIN_BUZZER, 0);
    gpio_set_level(PIN_RELAY1, 0);
    gpio_set_level(PIN_RELAY2, 0);
    gpio_set_level(PIN_EN_CAN485_5V, 0);
    gpio_set_level(PIN_EN_EM_3V3, 0);
    gpio_set_level(PIN_EN_PCIE_3V3, 0);


    // Buttons that pull the line low: internal pull-up is right
gpio_config_t btn_conf = {
    .pin_bit_mask = (1ULL << PIN_BOOT_BUTTON) | (1ULL << PIN_K1),
    .mode = GPIO_MODE_INPUT,
    .pull_up_en = GPIO_PULLUP_ENABLE,
    .pull_down_en = GPIO_PULLDOWN_DISABLE,
    .intr_type = GPIO_INTR_DISABLE
};
err = gpio_config(&btn_conf);
    if (err != ESP_OK) return err;

// Lines that already have external pull-ups or belong to other chips: no internal pull
gpio_config_t plain_in_conf = {
    .pin_bit_mask = (1ULL << PIN_CHRG_N) | (1ULL << PIN_STDBY_N),
    .mode = GPIO_MODE_INPUT,
    .pull_up_en = GPIO_PULLUP_DISABLE,
    .pull_down_en = GPIO_PULLDOWN_DISABLE,
    .intr_type = GPIO_INTR_DISABLE
};
err = gpio_config(&plain_in_conf);
if (err != ESP_OK) return err;

gpio_config_t k4_conf = {
    .pin_bit_mask = (1ULL << PIN_K4),
    .mode = GPIO_MODE_INPUT,
    .pull_up_en = GPIO_PULLUP_DISABLE,      // TPS3422 has its own pull-up; do NOT fight it
    .pull_down_en = GPIO_PULLDOWN_DISABLE,
    .intr_type = GPIO_INTR_DISABLE
};
return gpio_config(&k4_conf);
}

static bool relay_state[BOARD_RELAY_COUNT];

void board_led_set(bool on)
{
    gpio_set_level(PIN_LED, on ? 1 : 0);
}

void board_buzzer_set(bool on)
{
    gpio_set_level(PIN_BUZZER, on ? 1 : 0);
}

esp_err_t board_relay_set(board_relay_t relay, bool on)
{
    if (relay < 0 || relay >= BOARD_RELAY_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    gpio_num_t pin = (relay == BOARD_RELAY_1) ? PIN_RELAY1 : PIN_RELAY2;
    gpio_set_level(pin, on ? 1 : 0);
    relay_state[relay] = on;
    return ESP_OK;
}

bool board_relay_get(board_relay_t relay)
{
    if (relay < 0 || relay >= BOARD_RELAY_COUNT) {
        return false;
    }
    return relay_state[relay];
}

void board_beep(uint32_t duration_ms)
{
    board_buzzer_set(true);
    vTaskDelay(pdMS_TO_TICKS(duration_ms));
    board_buzzer_set(false);
}

static const gpio_num_t rail_pins[BOARD_RAIL_COUNT] = {
    [BOARD_RAIL_CAN485_5V] = PIN_EN_CAN485_5V,
    [BOARD_RAIL_EM_3V3] = PIN_EN_EM_3V3,
    [BOARD_RAIL_PCIE_3V3] = PIN_EN_PCIE_3V3
};

static bool rail_states[BOARD_RAIL_COUNT] ;

esp_err_t board_rail_set(board_rail_t rail, bool on)
{
    if (rail < 0 || rail >= BOARD_RAIL_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    gpio_set_level(rail_pins[rail], on ? 1 : 0);
    rail_states[rail] = on;
    ESP_LOGI("board", "Rail %d set to %s", rail, on ? "ON" : "OFF");
    return ESP_OK;
}

bool board_rail_get(board_rail_t rail)
{
    if (rail < 0 || rail >= BOARD_RAIL_COUNT) {
        return false;
    }
    return rail_states[rail];
}

void board_rails_all_off(void)
{
    for (int i = 0; i < BOARD_RAIL_COUNT; i++) {
        board_rail_set((board_rail_t)i, false);
    }
}