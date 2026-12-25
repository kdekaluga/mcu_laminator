// Common assembly/cpp include header. Defines everything needed for the assembly compiler

#pragma once

#include <avr/io.h>
#include <avr/interrupt.h>

// Bit value
#define BV(n) (1 << n)

// *** Pins ***

#define PB_LED 0
#define PB_BUTTON 4

#define PB_OC1A 1

#define PB_MAX_SCK 5
#define PB_MAX_DATA 3
#define PB_MAX_LOAD 2

#define PC_ENC_DT 0
#define PC_ENC_CLK 1
#define PC_ENC_SW 2

#define PC_ADC_HEATER_SENSOR 3
#define PC_ADC_AMBIENT_SENSOR 4

#define PD_8MHZ 3

#define PD_SQ0A 7
#define PD_OC0A 6
#define PD_SQ0B 2
#define PD_OC0B 5

#define LED_PWM_MAX 64

// Display symbols
#define LED_0 0b01111110
#define LED_1 0b00110000
#define LED_2 0b01101101
#define LED_3 0b01111001
#define LED_4 0b00110011
#define LED_5 0b01011011
#define LED_6 0b01011111
#define LED_7 0b01110010
#define LED_8 0b01111111
#define LED_9 0b01111011

#define LED_MINUS 0b00000001
#define LED_DOT 0b10000000

#define LED_A 0b01110111
#define LED_B LED_8
#define LED_BS 0b00011111
#define LED_C 0b01001110
#define LED_CS 0b00001101
#define LED_D 0b00111101
#define LED_E 0b01001111
#define LED_F 0b01000111
#define LED_G 0b01011110
#define LEG_GS LED_9
#define LED_H 0b00110111
#define LED_HS 0b00010111
#define LED_I LED_1
#define LED_IS 0b00010000
#define LED_J 0b00111100
#define LED_K 0b00000111
#define LED_L 0b00001110
#define LED_M1 0b01100110
#define LED_M2 0b01110010
#define LED_N 0b00010101
#define LED_O LED_0
#define LED_OS 0b00011101
#define LED_P 0b01100111
#define LED_Q 0b01110011
#define LED_R 0b01000110
#define LED_RS 0b00000101
#define LED_S LED_5
#define LED_T 0b00001111
#define LED_U 0b00111110
#define LED_US 0b00011100
#define LED_V LED_U
#define LED_VS LED_US
#define LED_W 0b00111111
#define LED_W1 0b00011110
#define LED_W2 0b00111100
#define LED_X LED_H
#define LED_Y 0b00111011
#define LED_Z LED_2

#define LED_DEGREE 0b01100011
