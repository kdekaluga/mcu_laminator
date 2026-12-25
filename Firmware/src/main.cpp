#include "includes.h"

void TimerProcessEncoderButton()
{
    static uint16_t buttonDownTime = 0u;
    if (!(PINC & BV(PC_ENC_SW)))
    {
        // The key is 16 ms down, it's a short click
        if (++buttonDownTime == KD_DELAY_SHORT)
            g_encoderKey = KeyState::Down;

        // The key is 1000 ms down, it's a long click
        else if (buttonDownTime == KD_DELAY_LONG)
            g_encoderKey = KeyState::DownLong;

        // 3 seconds down, extended click
        else if (buttonDownTime == KD_DELAY_EXT)
            g_encoderKey = KeyState::DownExtended;

        // Prevent counter overflow during a long key press
        else if (buttonDownTime == UINT16_MAX)
            buttonDownTime = UINT16_MAX - 1;
    }
    else
    {
        if (buttonDownTime < KD_DELAY_EXT)
        {
            if (buttonDownTime >= KD_DELAY_LONG)
                g_encoderKey = KeyState::UpLong;
            else if (buttonDownTime >= KD_DELAY_SHORT)
                g_encoderKey = KeyState::Up;
        }

        buttonDownTime = 0u;
    }
}

void TimerProcessAdditionalButton()
{
    static uint8_t buttonDownTime = 0u;
    if (!(PINB & BV(PB_BUTTON)))
    {
        if (++buttonDownTime == KD_DELAY_SHORT)
            g_buttonKey = KeyState::Down;

        // Prevent counter overflow
        else if (buttonDownTime == UINT8_MAX)
            buttonDownTime = UINT8_MAX - 1;
    }
    else
    {
        if (buttonDownTime >= KD_DELAY_SHORT)
            g_buttonKey = KeyState::Up;

        buttonDownTime = 0u;
    }
}

void TimerProcessHeaterPid()
{
    static uint8_t pidCounter = 0u;
    constexpr uint8_t counterLimit = 125u;

    if (!g_heaterOn)
    {
        g_pidI = 0;
        OCR1A = 0u;
        g_timerSlowPwmValue = 0u;

        // Run the PID code instantly when the heater is switched on
        pidCounter = counterLimit - 1u;

        return;
    }

    // Compute the PID algorithm once a second
    if (++pidCounter != counterLimit)
        return;

    pidCounter = 0u;
    
    // 24.8
    const int32_t error = (static_cast<int32_t>(g_heaterTargetTemperature) << 8) - g_heaterCorrectedTemperature;
    // (16.16*24.8 + 16.16*(24.8 + 24.8)) >> 8 = 16.16
    int32_t out = (g_pidKP*error + g_pidKI*(g_pidI + error)) >> 8;
    if (out > 0x10000)
    {
        out = 0x10000;
        if (error < 0)
            g_pidI += error;
    }
    else if (out < 0)
    {
        out = 0;
        if (error > 0)
            g_pidI += error;
    }
    else
    {
        g_pidI += error;
    }

    // Adjust the heater hardware PWM and slow software PWM
    OCR1A = static_cast<uint16_t>((out*TIMER1_PWM_DIVIDER) >> 16);
    g_timerSlowPwmValue = static_cast<uint8_t>((out*SLOW_PWM_MAX) >> 16);
}

void TimerProcessSoftPwm()
{
    // Slow Soft PWM for the heater power display
    static uint8_t pwmCounter = 0u;
    static uint8_t pwmValue = 0u;

    if (++pwmCounter == SLOW_PWM_MAX)
    {
        pwmCounter = 0u;

        // Update the PWM value at counter reset to prevent glitching
        pwmValue = g_timerSlowPwmValue;
        if (pwmValue)
            g_timerSlowPwmState = true;
    }

    if (pwmCounter == pwmValue)
        g_timerSlowPwmState = false;
}

void Timer125Hz()
{
    ++g_timerCounter;

    TimerProcessSoftPwm();
    TimerProcessEncoderButton();
    TimerProcessAdditionalButton();
    TimerProcessDds();
    TimerProcessHeaterPid();
}

void Init()
{
    DDRB = DDRC = DDRD = 0;
    PORTB = PORTC = PORTD = 0;

    // *** ADC ***
    // External voltage reference, heater sensor channel, 125 KHz ADC clock
    // Manual triggering
    DIDR0 = BV(PC_ADC_HEATER_SENSOR) | BV(PC_ADC_AMBIENT_SENSOR);
    ADMUX = PC_ADC_HEATER_SENSOR;
    ADCSRB = 0;
    ADCSRA = BV(ADEN) | BV(ADSC) | BV(ADPS2) | BV(ADPS1) | BV(ADPS0);

    // *** Timer2 ***
    // Use Timer2 to generate 8 MHz to clock Timer0.
    // CTC mode with OCR2A as top and toggle OC2B on compare match
    TCCR2A = BV(COM2B0) | BV(WGM21);
    OCR2A = OCR2B = 0;

    // Start timer at 16 MHz (CS2 = 001)
    TCCR2B = BV(CS20);

    // Read the current encoder pins state
    g_encoderPins = PINC & (BV(PC_ENC_DT) | BV(PC_ENC_CLK));

    // *** Timer0 ***
    // Clear OC0A/OC0B on Compare Match, set OC0A/OC0B at BOTTOM (COM0A/COM0B = 10),
    // FastPWM [0 -> 0xFF] (WGM0 = 011)
    OCR0A = OCR0B = 0;
    TCCR0A = BV(COM0A1) | BV(COM0B1) | BV(WGM01) | BV(WGM00);

    // Enable overflow interrupt
    TIMSK0 = BV(TOIE0);

    // Start timer at 8 MHz (from rising edge on the T0 (PD4) pin), CS0 = 111
    TCCR0B = BV(CS02) | BV(CS01) | BV(CS00);

    // *** Timer1 ***
    // Phase-correct PWM mode on OC1A up to ICR1, with 1/256 (62500 Hz) prescaler
    OCR1A = 0;
    ICR1 = TIMER1_PWM_DIVIDER;
    TCCR1A = BV(COM1A1) | BV(WGM11);
    TCCR1B = BV(WGM13) | BV(CS12);

    // Pins
    DDRD = BV(PD_SQ0A) | BV(PD_OC0A) | BV(PD_SQ0B) | BV(PD_OC0B) | BV(PD_8MHZ);
    DDRB = BV(PB_MAX_SCK) | BV(PB_MAX_DATA) | BV(PB_MAX_LOAD) | BV(PB_OC1A) | BV(PB_LED);

    // DDS
    g_ddsCurrentForwardFlag = true;
    SetDdsUser(DDS_DEFAULT_FREQUENCY, true);

    // Enable interrupts and we're done
    sei();
}

uint8_t WaitForTimerTick()
{
    const uint8_t currentTick = g_timerCounter;
    for (;;)
    {
        asm volatile ("sleep");
        const uint8_t elapsed = g_timerCounter - currentTick;
        if (elapsed)
            return elapsed;
    }
}

int main()
{
    // Init some constants
    g_heaterTempCorrectionFactor = static_cast<uint16_t>(HEATER_CORRECTION_FACTOR*256);
    g_pidKP = static_cast<int32_t>(HEATER_PID_KP*0x10000);
    g_pidKI = static_cast<int32_t>(HEATER_PID_KI*0x10000);
    g_heaterTargetTemperature = HEATER_DEFAULT_TARGET_TEMP;

    Init();

    static const uint8_t helloString[8] PROGMEM = {LED_D, LED_I, LED_G, LED_I, LED_L, LED_A, LED_M1, LED_M2};
    memcpy_P(g_display, helloString, sizeof(helloString));
    max7219::CopyDisplay();
    utils::HardDelay(75u);

    // Use the speed table to control the motor speed non-linearly
    static const uint8_t speedTable[27] PROGMEM = {5u, 6u, 7u, 8u, 9u, 10u, 11u, 12u, 13u, 14u, 15u, 17u, 19u,
        21u, 23u, 25u, 27u, 30u, 33u, 36u, 40u, 45u, 50u, 55u, 60u, 65u, 70u};

    // Select the correct initial speed index
    uint8_t speedIndex = COUNTOF(speedTable) - 1;
    for (uint8_t i = 0u; i < COUNTOF(speedTable); ++i)
    {
        if (pgm_read_byte(&speedTable[i]) >= DDS_DEFAULT_FREQUENCY)
        {
            speedIndex = i;
            break;
        }
    }

    // Whether we are changing something
    bool changeMode = false;
    // If we are in the change mode, what we are changing (temperature or speed)
    bool changeTemp = true;
    // Counts how many ticks elapsed since some point of interest
    uint16_t tickCounter = 0u;

    for(;;)
    {
        uint8_t elapsed = WaitForTimerTick();
        if (changeMode)
        {
            tickCounter += elapsed;
    
            // Exit change mode if nothing is happening quite long (5 seconds)
            if (tickCounter >= 660u)
            {
                changeMode = false;
                tickCounter = 0u;
            }
        }

        max7219::ClearScreen();

        // Use the standalone LED to display the whether the heater is on
        g_timer0LedBrightness = g_heaterOn ? LED_BRIGHTNESS : 0u;
        
        // Print temperature:
        // heater temperature in the normal mode and target temperature in the change mode
        if (!changeMode || !changeTemp)
        {
            utils::I8ToString(static_cast<uint8_t>(g_heaterCorrectedTemperature >> 8), g_display, 2u);
        }
        else
        {
            if (!(tickCounter & 0x20u))
                utils::I8ToString(g_heaterTargetTemperature, g_display, 2u);
        }
        g_display[3] = LED_DEGREE;

        // Use the decimal dot to show the actual heater PWM
        if (g_timerSlowPwmState)
            g_display[3] |= LED_DOT;

        if (!changeMode || changeTemp || !(tickCounter & 0x20u))
        {
            utils::I8ToString(g_ddsCurrentFrequency, g_display + 5, 2u);
            if (!g_ddsCurrentForwardFlag)
                g_display[5] = LED_MINUS;
        }

        max7219::CopyDisplay();

        // Process the additional button. It just changes the rotation direction
        if (utils::GetButtonKey() == KeyState::Down)
            SetDdsUser(g_ddsCurrentFrequency, !g_ddsCurrentForwardFlag);

        const KeyState key = utils::GetEncoderKey();
        if (key == KeyState::Up)
        {
            if (changeMode)
                changeTemp = !changeTemp;
            else
                changeMode = true;

            // Reset the tick counter to 0x38 so the value being edited quickly blinks
            tickCounter = 0x38u;
        }
        else if (key == KeyState::DownLong)
        {
            // Long keypress: enable or disable the heater
            g_heaterOn = !g_heaterOn;
        }

        const int8_t delta = utils::GetEncoderDelta();
        if (!delta)
            continue;

        if (!changeMode)
        {
            changeMode = true;
            tickCounter = 0x38u;
            continue;
        }

        const auto processChange = [](const uint8_t value, const int8_t delta, const uint8_t minValue,
             const uint8_t maxValue, const uint8_t step) -> uint8_t
        {
            if (delta < 0)
            {
                const uint8_t uDelta = step*(-delta);
                if (uDelta > value || value - uDelta < minValue)
                    return minValue;

                return value - uDelta;
            }
            else
            {
                const uint8_t uDelta = step*delta;
                if (uDelta > 255u - value || value + uDelta > maxValue)
                    return maxValue;

                return value + uDelta;
            }
        };

        if (changeTemp)
        {
            g_heaterTargetTemperature =
                processChange(g_heaterTargetTemperature, delta, USER_MIN_TEMP, USER_MAX_TEMP, USER_TEMP_STEP);
        }
        else
        {
            speedIndex = processChange(speedIndex, delta, 0, COUNTOF(speedTable) - 1, 1u);
            SetDdsUser(pgm_read_byte(&speedTable[speedIndex]), g_ddsCurrentForwardFlag);
        }

        tickCounter = 0u;
    }

}
