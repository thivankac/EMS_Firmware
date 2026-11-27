#pragma once
#include <stdint.h>
#include "esp_err.h"
#ifdef __cplusplus
extern "C" {
#endif

esp_err_t em_port_init(uint32_t baud);
void      em_port_send(const uint8_t *data, uint16_t length);
uint16_t  em_port_receive(uint8_t *buffer, uint16_t max_length);

#ifdef __cplusplus
}
#endif