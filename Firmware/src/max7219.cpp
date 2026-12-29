#include <string.h>

#include "max7219.h"

#include "includes.h"

namespace max7219 {

#define MAX7219_DECODE 0x900
#define MAX7219_INTENSITY 0xA00
#define MAX7219_SCANLIMIT 0xB00
#define MAX7219_SHUTDOWN 0xC00
#define MAX7219_DISPTEST 0xF00

void MaxWriteWord(uint16_t word)
{
	// Use the simple single bit OR and AND operations which are compiled into
	// the non-interruptable sbi and cbi commands. Thus the timer0 interrupt routine
	// can freely implement the soft PWM algorithm to control the LED brightness
	PORTB &= ~BV(PB_MAX_LOAD);

	// Thanks to poor GCC optimization the code below is faster than one-liner
    // for (uint16_t bitVal = 0x8000; bitVal; bitVal >>= 1)
	uint16_t bitVal = 0x8000u;
	for (uint8_t i = 0u; i < 16u; ++i, bitVal >>= 1)
	{
		PORTB &= ~BV(PB_MAX_SCK);

		if (word & bitVal)
			PORTB |= BV(PB_MAX_DATA);
		else
			PORTB &= ~BV(PB_MAX_DATA);

		PORTB |= BV(PB_MAX_SCK);
	}
	
	// Load data to MAX
	PORTB |= BV(PB_MAX_LOAD);
}

void Init()
{
	// Init MAX
	MaxWriteWord(MAX7219_DECODE | 0x00);
	MaxWriteWord(MAX7219_INTENSITY | 0x0F);
	MaxWriteWord(MAX7219_SCANLIMIT | 0x07);
	MaxWriteWord(MAX7219_SHUTDOWN | 0x01);
	MaxWriteWord(MAX7219_DISPTEST | 0x00);
}

void CopyDisplay()
{
	// Init MAX on each copy operation. It adds a little overhead, but ensures that MAX
	// is always initialized and thus is immune to any interferences.
    Init();

	for (uint8_t i = 0u; i < 8u; ++i)
		MaxWriteWord((static_cast<uint16_t>(i + 1u) << 8) | g_display[7u - i]);
}

void ClearScreen()
{
	memset(g_display, 0, sizeof(g_display));
}

} // namespace max7219
