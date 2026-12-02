/**
 * @file board_pins.h
 * @brief KSC TCU V2.1 (ESP32-S3) - only the pins the data logger needs.
 */
#pragma once

#include "driver/gpio.h"
#include "driver/uart.h"

/* Status LEDs */
#define PIN_LED_RED         GPIO_NUM_1   /* power / flash-error blink   */
#define PIN_LED_GREEN       GPIO_NUM_37  /* logging heartbeat           */
#define PIN_LED_BLUE        GPIO_NUM_36  /* RS-485 activity             */

/* Kill switch / trike power output (driven HIGH, as in the RS-485 unit test) */
#define PIN_TRIKE_PWR       GPIO_NUM_21

/* RS-485 -> WINDCON controller (MC74HC4052 mux: CH1 A=0,B=0 / CH2 A=1,B=0 / CH3 A=0,B=1) */
#define RS485_UART_NUM      UART_NUM_1
#define RS485_TX_PIN        GPIO_NUM_12
#define RS485_RX_PIN        GPIO_NUM_13
#define RS485_BAUD          115200
#define RS485_MUX_SEL_A     GPIO_NUM_39
#define RS485_MUX_SEL_B     GPIO_NUM_40

/* Quectel EG915N main AT UART (used only to read GPS / network time) */
#define MODEM_UART_NUM      UART_NUM_2
#define MODEM_TX_PIN        GPIO_NUM_17
#define MODEM_RX_PIN        GPIO_NUM_18
#define MODEM_BAUD          115200
