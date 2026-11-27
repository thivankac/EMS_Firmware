#include "rs485_port.h"
#include "board.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define RS485_UART_NUM UART_NUM_2
#define RS485_GAP_MS   20

static const char *TAG = "rs485";
static bool s_initialized = false;

esp_err_t rs485_port_init(uint32_t baud)
{
    if (s_initialized) {
        return ESP_OK;
    }

    esp_err_t err = board_rail_set(BOARD_RAIL_CAN485_5V, true);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    const uart_config_t cfg = {
        .baud_rate  = (int)baud,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    err = uart_param_config(RS485_UART_NUM, &cfg);
    if (err != ESP_OK) {
        return err;
    }

    err = uart_set_pin(RS485_UART_NUM, PIN_RS485_TX, PIN_RS485_RX,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        return err;
    }

    err = uart_driver_install(RS485_UART_NUM, 512, 512, 0, NULL, 0);
    if (err != ESP_OK) {
        return err;
    }

    s_initialized = true;
    ESP_LOGI(TAG, "RS-485 initialized on UART2 (TX=%d, RX=%d, baud=%lu)",
             PIN_RS485_TX, PIN_RS485_RX, (unsigned long)baud);
    return ESP_OK;
}

esp_err_t rs485_port_deinit(void)
{
    if (!s_initialized) {
        return ESP_OK;
    }
    esp_err_t err = uart_driver_delete(RS485_UART_NUM);
    if (err == ESP_OK) {
        s_initialized = false;
    }
    return err;
}

void rs485_port_flush(void)
{
    if (s_initialized) {
        uart_flush_input(RS485_UART_NUM);
    }
}

void rs485_port_send(const uint8_t *data, uint16_t length)
{
    if (!s_initialized || !data || length == 0) {
        return;
    }
    uart_flush_input(RS485_UART_NUM);
    uart_write_bytes(RS485_UART_NUM, (const char *)data, length);
    uart_wait_tx_done(RS485_UART_NUM, pdMS_TO_TICKS(200));
}

uint16_t rs485_port_receive(uint8_t *buffer, uint16_t max_length, uint32_t first_byte_timeout_ms)
{
    if (!s_initialized || !buffer || max_length == 0) {
        return 0;
    }

    int n = uart_read_bytes(RS485_UART_NUM, buffer, 1, pdMS_TO_TICKS(first_byte_timeout_ms));
    if (n <= 0) {
        return 0;
    }

    while (n < max_length) {
        int r = uart_read_bytes(RS485_UART_NUM, buffer + n, max_length - n, pdMS_TO_TICKS(RS485_GAP_MS));
        if (r <= 0) {
            break;
        }
        n += r;
    }
    return (uint16_t)n;
}
