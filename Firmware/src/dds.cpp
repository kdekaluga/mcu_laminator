#include "dds.h"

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

void TimerProcessDds()
{
    // Normal motor rotation
    if (!g_ddsAntiGapCounter)
        return;

    // Check if we've passed the gap
    if (!--g_ddsAntiGapCounter)
        SetDdsInternal(g_ddsCurrentFrequency, g_ddsCurrentForwardFlag);
}
