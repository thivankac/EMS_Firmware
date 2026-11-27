#pragma once

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Power on the 5V CAN/RS485 rail and initialize UART2 for RS-485.
 *
 * Uses PIN_RS485_TX (GPIO 8) and PIN_RS485_RX (GPIO 9).
 * Direction (DE/RE) on SN65HVD11HD is handled automatically in hardware.
 */
esp_err_t rs485_port_init(uint32_t baud);

/**
 * @brief Uninstall the RS-485 UART driver.
 */
esp_err_t rs485_port_deinit(void);

/**
 * @brief Flush any unread bytes in the RS-485 RX buffer.
 */
void rs485_port_flush(void);

/**
 * @brief Transmit a frame over RS-485 and wait until shifting completes.
 */
void rs485_port_send(const uint8_t *data, uint16_t length);

/**
 * @brief Receive a frame over RS-485 using an inter-byte silence gap.
 *
 * @param buffer                Destination buffer
 * @param max_length            Maximum bytes to read
 * @param first_byte_timeout_ms Timeout waiting for the first byte
 * @return Number of bytes received (0 on timeout)
 */
uint16_t rs485_port_receive(uint8_t *buffer, uint16_t max_length, uint32_t first_byte_timeout_ms);

#ifdef __cplusplus
}
#endif
