#include "includes.h"

void ProcessEncoderButton()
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

void ProcessAdditionalButton()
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

void SetDdsInternal(uint8_t frequency, const bool forward)
{
    struct Amplitude
    {
        uint8_t m_frequency;
        uint8_t m_amplitude;
    };

    // Amplitude lookup table
    static const Amplitude amplitudePoints[] PROGMEM =
    {
        {5u, 79u},
        {10u, 84u},
        {15u, 89u},
        {20u, 96u},
        {25u, 103u},
        {30u, 111u},
        {35u, 119u},
        {40u, 127u},
        {45u, 140u},
        {50u, 163u},
        {55u, 200u},
        {60u, 255u},
        {0u, 0u},
    };

    // Linearly interpolates the amplitude between two given points
    const auto GetAmplitude = [](const uint8_t frequency) -> uint8_t
    {
        const Amplitude* aTable = amplitudePoints;
        uint8_t prevFreq = pgm_read_byte(&aTable->m_frequency);
        uint8_t prevAmpl = pgm_read_byte(&aTable->m_amplitude);

        // Everything below the first frequency has amplitude of the first record
        if (frequency <= prevFreq)
            return prevAmpl;

        for (;;)
        {
            ++aTable;
            const uint8_t freq = pgm_read_byte(&aTable->m_frequency);
            const uint8_t ampl = pgm_read_byte(&aTable->m_amplitude);

            // If we reach the table end, return the last valid amplitude
            if (!freq)
                return prevAmpl;

            if (frequency < freq)
            {
                // Since max(ampl - prevAmpl) = 55 and max(frequency - prevFreq) = 4,
                // 8-bit calculations are enough here
                return (frequency - prevFreq)*(ampl - prevAmpl)/(freq - prevFreq) + prevAmpl;
            }

            prevFreq = freq;
            prevAmpl = ampl;
        }
    };

    // Don't allow to set 0 Hz
    if (!frequency)
        frequency = 1u;

    // First, calculate the values
    const uint8_t ddsPhaseInc = static_cast<uint8_t>(((static_cast<uint32_t>(frequency) << 16u) + 15625ul)/31250ul);
    const uint8_t ddsAmplitude = GetAmplitude(frequency);

    // And then change them all at once
    g_ddsPhaseInc = ddsPhaseInc;
    g_ddsAmplitude = ddsAmplitude;
    g_ddsCh2PhaseShift = forward ? 64 : -64;
    g_ddsCurrentForwardFlag = forward;
}

void ProcessDds()
{
    // Normal motor rotation
    if (!g_ddsAntiGapCounter)
        return;

    // Check if we've passed the gap
    if (!--g_ddsAntiGapCounter)
        SetDdsInternal(g_ddsCurrentFrequency, g_ddsCurrentForwardFlag);
}

void ProcessHeaterPid()
{
    if (!g_heaterOn)
    {
        g_pidI = 0;
        OCR1A = 0;
        return;
    }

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

    // 16.16
    out *= TIMER1_PWM_DIVIDER;
    OCR1A = static_cast<uint16_t>(out >> 16);
}

void Timer125Hz()
{
    ++g_timerCounter;
    
    ProcessEncoderButton();
    ProcessAdditionalButton();
    ProcessDds();

    // Call the PID algorithm once a second
    static uint8_t pidCounter = 0u;
    if (++pidCounter == 125u)
    {
        pidCounter = 0u;
        ProcessHeaterPid();
    }
}

void SetDdsUser(uint8_t frequency, const bool forward)
{
    // Limit the frequency
    if (!frequency)
        frequency = 1u;
    else if (frequency > DDS_FREQUENCY_MAX)
        frequency = DDS_FREQUENCY_MAX;

    g_ddsCurrentFrequency = frequency;

    // If the target speed is fast enough, just set it
    if (frequency >= DDS_ANTI_GAP_FREQUENCY)
        return SetDdsInternal(frequency, forward);

    // If we don't change the direction, just instantly adjust the speed
    if (forward == g_ddsCurrentForwardFlag)
    {
        // If we're already currently passing the gap, the ProcessDds() function
        // called from the timer ISR will adjust the speed itself when the gap is passed
        if (!g_ddsAntiGapCounter)
            SetDdsInternal(frequency, forward);

        return;
    }

    // Otherwise shortly speed up the motor in reverse direction to quickly pass the gap
    SetDdsInternal(DDS_ANTI_GAP_FREQUENCY, forward);

    // If we're already passing the gap and decided to change the direction, just pass the gap
    // we've already passed backwards
    const uint8_t gapToPass = DDS_ANTI_GAP_COUNT - g_ddsAntiGapCounter;
    g_ddsAntiGapCounter = gapToPass ? gapToPass : 1u;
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
    // Copy some constants
    g_heaterTempCorrectionFactor = static_cast<uint16_t>(HEATER_CORRECTION_FACTOR*256);
    g_pidKP = static_cast<int32_t>(HEATER_PID_KP*0x10000);
    g_pidKI = static_cast<int32_t>(HEATER_PID_KI*0x10000);
    g_heaterTargetTemperature = HEATER_DEFAULT_TARGET_TEMP;

    Init();

    static const uint8_t helloString[8] PROGMEM = {LED_D, LED_I, LED_G, LED_I, LED_L, LED_A, LED_M1, LED_M2};
    memcpy_P(g_display, helloString, sizeof(helloString));
    max7219::CopyDisplay();
    utils::HardDelay(100);

    // Whether we are changing something
    bool changeMode = false;
    // If we are in the change mode, what we are changing (temperature or speed)
    bool changeTemp = true;
    // Counter to exit the change mode when the user does nothing
    uint16_t changeModeExitCounter = 0u;

    for(;;)
    {
        const uint8_t elapsedTicks = WaitForTimerTick();
        if (changeMode)
        {
            changeModeExitCounter += elapsedTicks;
            
            // Exit change mode if nothing is happening
            if (changeModeExitCounter >= 625u)
            {
                changeMode = false;
                changeModeExitCounter = 0u;
            }
        }

        max7219::ClearScreen();

        // Use LED to display the heater state
        if (g_heaterOn)
            PORTB |= BV(PB_LED);
        else
            PORTB &= ~BV(PB_LED);

        // Print temperature.
        // Heater temperature in the normal mode and target temperature in the change mode
        if (!changeMode || !changeTemp)
        {
            utils::I8ToString(g_heaterCorrectedTemperature >> 8, g_display, 2u);
        }
        else
        {
            if (!(changeModeExitCounter & 0x20))
                utils::I8ToString(g_heaterTargetTemperature, g_display, 2u);
        }
        g_display[3] = LED_DEGREE;

        if (!changeMode || changeTemp || !(changeModeExitCounter & 0x20))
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

            changeModeExitCounter = 0u;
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
            SetDdsUser(
                processChange(g_ddsCurrentFrequency, delta, USER_MIN_FREQ, USER_MAX_FREQ, USER_FREQ_STEP),
                g_ddsCurrentForwardFlag
            );
        }

        changeModeExitCounter = 0u;
    }

}
