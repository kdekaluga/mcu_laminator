// Common cpp include header

#pragma once

#define VERSION_MAJOR 1
#define VERSION_MINOR 0

#define STRINGIZE1(x) #x
#define STRINGIZE(x) STRINGIZE1(x)

#define VERSION_STRING "v" STRINGIZE(VERSION_MAJOR) "." STRINGIZE(VERSION_MINOR)

#define LOBYTE(n) ((n) & 0xFF)
#define HIBYTE(n) ((n) >> 8)
#define ABS(n) ((n) < 0 ? -(n) : (n))
#define COUNTOF(a) (sizeof(a)/sizeof(a[0]))

#define BREAK asm volatile ("BREAK")

// Constants
#define DDS_DEFAULT_FREQUENCY 50u
#define DDS_FREQUENCY_MAX 70u
#define DDS_ANTI_GAP_FREQUENCY 60u
#define DDS_ANTI_GAP_COUNT 48u

#define USER_MAX_FREQ 70u
#define USER_MIN_FREQ 5u
#define USER_FREQ_STEP 5u

#define HEATER_DEFAULT_TARGET_TEMP 120u
#define HEATER_CORRECTION_FACTOR 1.72f
#define HEATER_PID_KP 0.100f
#define HEATER_PID_KI 0.003f

#define USER_MAX_TEMP 210u
#define USER_MIN_TEMP 30u
#define USER_TEMP_STEP 5u

// Key down delays
#define KD_DELAY_SHORT 2u
#define KD_DELAY_LONG 125u
#define KD_DELAY_EXT 375u

#define TIMER1_PWM_FREQUENCY 4
// Timer1 divider, defines the heater PWM output frequency as
// Fpwm = 62500/(2*div), 15625 for 2 Hz or 31250 for 1 Hz
#define TIMER1_PWM_DIVIDER (31250/TIMER1_PWM_FREQUENCY)

#include <avr/pgmspace.h>
#include <avr/eeprom.h>
#include <stdint.h>

#include "common.h"
#include "data.h"
#include "max7219.h"

extern "C" void Timer125Hz();

namespace utils {
extern "C" {

// Converts 16-bit integer to its decimal representation. Can substitute leading zeros with spaces
void I16ToString(uint16_t value, uint8_t *buffer, uint8_t maxLeadingSpaces);

// The same for 8-bit integer
void I8ToString(uint8_t value, uint8_t* buffer, uint8_t maxLeadingSpaces);

// Performs a hard delay (by using CPU loops) for the specified number of 10 ms ticks
void HardDelay(uint8_t n10msTicks);

// Returns the current encoder key/delta and resets them
KeyState GetEncoderKey();
int8_t GetEncoderDelta();
KeyState GetButtonKey();

} // extern "C"
} // namespace utils
