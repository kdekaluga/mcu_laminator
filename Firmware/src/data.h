#pragma once

// 'var' should be defined to the empty string in one cpp unit to instantiate variables.
#ifndef var
#define var extern
#endif

#include <stdint.h>

// *** DDS ***
// The next PORTD value (used to sync manual output pins with the PWM ones)
var uint8_t volatile g_nextPortD;

// DDS phase accumulator and phase increment
var uint16_t volatile g_ddsPhase;
var uint8_t g_ddsPhaseInc;

// DDS output amplitude 0..255 where 129 and higher means overdrive with distortions
var uint8_t g_ddsAmplitude;

// DDS phase shift for the second channel (normally 90 degrees, i.e. 0x40 or 0xC0)
var int8_t g_ddsCh2PhaseShift;

var uint8_t g_ddsCurrentFrequency;
var bool g_ddsCurrentForwardFlag;
var uint8_t volatile g_ddsAntiGapCounter;

// *** ADC ***
// ADC source: 0x00 = heater sensor, 0x80 = ambient sensor
var uint8_t volatile g_adcSource;
var uint8_t volatile g_adcSampleCount;
var uint8_t volatile g_adcSum[3];

// Heater temperature in 8.8 format (not corrected)
var uint16_t volatile g_heaterTemperature;
// Ambient (board) temperature in 8.8 format
var uint16_t volatile g_ambientTemperature;

// Heater temperature correction factor in 8.8 foramt
var uint16_t g_heaterTempCorrectionFactor;

// Corrected heater temperature in 8.8 format
var uint16_t volatile g_heaterCorrectedTemperature;

// *** PID ***
var bool g_heaterOn;
var uint8_t g_heaterTargetTemperature;

// PID kP: 16.16, PID kI: 16.16, PID I: 24.8
var int32_t g_pidKP;
var int32_t g_pidKI;
var int32_t g_pidI;

// *** Keys ***
enum class KeyState : uint8_t
{
    None = 0u,
    Down,
    Up,
    DownLong,
    UpLong,
    DownExtended,
};

var uint8_t volatile g_encoderPins;
var uint8_t volatile g_encoderAccumulator;
var uint8_t volatile g_encoderPosition;
var KeyState volatile g_encoderKey;
var KeyState volatile g_buttonKey;

// *** Timer ***
// Timer divider for the assembler code which is called 31250 timer per second
var uint8_t volatile g_timer0Divider;
var uint8_t volatile g_timer0LedPwmCounter;
var uint8_t g_timer0LedBrightness;

// 125 Hz timer counter
var uint8_t volatile g_timerCounter;

// Soft PWM for the standalone LED
var uint8_t g_timerSlowPwmValue;
var bool volatile g_timerSlowPwmState;

// *** Display ***
var uint8_t g_display[8];

// *** Const data ***
const extern uint8_t pm_sineTable[256] PROGMEM;
const extern uint16_t pm_adcTempLookupTable[1024] PROGMEM;
const extern uint8_t g_digitMap[10] PROGMEM;
