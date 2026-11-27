#pragma once

#include "driver/gpio.h"
#include <stdbool.h>

#include "esp_err.h"
#ifdef __cplusplus
extern "C" {
#endif


/*Indicators and Buttons*/
#define PIN_LED              GPIO_NUM_1
#define PIN_BUZZER           GPIO_NUM_16
#define PIN_BOOT_BUTTON      GPIO_NUM_0

/*Relays */
#define PIN_RELAY1           GPIO_NUM_38
#define PIN_RELAY2           GPIO_NUM_39

/*Power Enables*/
#define PIN_EN_CAN485_5V     GPIO_NUM_13
#define PIN_EN_EM_3V3        GPIO_NUM_17
#define PIN_EN_PCIE_3V3       GPIO_NUM_12

/*Energy Meter UART*/
#define PIN_EM_TX            GPIO_NUM_15
#define PIN_EM_RX            GPIO_NUM_7

/*Battery Backup*/
#define PIN_BAT_ADC         GPIO_NUM_4
#define PIN_CHRG_N          GPIO_NUM_5   //active low
#define PIN_STDBY_N         GPIO_NUM_6   //active low

/* Buses */
#define PIN_RS485_TX       GPIO_NUM_8
#define PIN_RS485_RX       GPIO_NUM_9
#define PIN_CAN_TX         GPIO_NUM_11
#define PIN_CAN_RX         GPIO_NUM_10
#define PIN_I2C_SDA        GPIO_NUM_42
#define PIN_I2C_SCL        GPIO_NUM_2

/* Mini PCIe modem socket */
#define PIN_PCI_TX         GPIO_NUM_21
#define PIN_PCI_RX         GPIO_NUM_14
#define PIN_MODEM_RESET    GPIO_NUM_47
#define PIN_MODEM_WDISABLE GPIO_NUM_48

/* J5 spare lines. K4 shares the supervisor's power-button line (R48, 0 ohm):
   keep it an INPUT. */
#define PIN_K1             GPIO_NUM_40
#define PIN_K4             GPIO_NUM_41

/* DANGER: driving GPIO18 HIGH triggers a full board power cycle.
   Never set it high except on purpose. */
#define PIN_PWR_RST        GPIO_NUM_18

typedef enum {
    BOARD_RELAY_1 = 0,
    BOARD_RELAY_2 = 1,
    BOARD_RELAY_COUNT   
}board_relay_t;

typedef enum {
   BOARD_RAIL_CAN485_5V = 0,
   BOARD_RAIL_EM_3V3 = 1, 
   BOARD_RAIL_PCIE_3V3 = 2,
   BOARD_RAIL_COUNT  
}board_rail_t;

esp_err_t board_rail_set(board_rail_t rail, bool on);
bool board_rail_get(board_rail_t rail);
void board_rails_all_off(void);

void board_led_set(bool on);
void board_buzzer_set(bool on);
void board_beep(uint32_t duration_ms);
esp_err_t board_relay_set(board_relay_t relay, bool on);
bool board_relay_get(board_relay_t relay);


esp_err_t board_init(void);
#ifdef __cplusplus
}
#endif