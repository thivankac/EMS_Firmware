#include "em_port.h"
#include "board.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define FIRST_BYTE_WAIT_MS 500   /* how long we wait for a reply to START */
#define GAP_MS             20    /* silence that means "reply finished" */

#define EM_UART_NUM UART_NUM_1

esp_err_t em_port_init(uint32_t baud)
{
    const uart_config_t cfg = {
        .baud_rate  = (int)baud,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_param_config(EM_UART_NUM, &cfg);
    if (err != ESP_OK) return err;
    err = uart_set_pin(EM_UART_NUM, PIN_EM_TX, PIN_EM_RX,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) return err;
    return uart_driver_install(EM_UART_NUM, 256, 256, 0, NULL, 0);
}

void em_port_send(const uint8_t *data, uint16_t length)
{
    uart_flush_input(EM_UART_NUM);
    uart_write_bytes(EM_UART_NUM, (const char *)data, length);
     uart_wait_tx_done(EM_UART_NUM, pdMS_TO_TICKS(100)); // Wait until transmitted
}



uint16_t em_port_receive(uint8_t *buffer, uint16_t max_length)
{
    int n = uart_read_bytes(EM_UART_NUM, buffer, 1, pdMS_TO_TICKS(FIRST_BYTE_WAIT_MS));
    if (n <= 0)
    {
        return 0;
    }

    while (n < max_length)
    {
        int r = uart_read_bytes(EM_UART_NUM, buffer + n, max_length - n, pdMS_TO_TICKS(GAP_MS));
        if (r <= 0)
        {
            break;
        }
        n += r;
    }
    return (uint16_t)n;
}