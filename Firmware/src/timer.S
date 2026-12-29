#include "assembler_defines.S"

.global TIMER0_OVF_vect

// Two 90-degrees shifted sine waves are produced on the output pairs
// PD_SQ0A-PD_OC0A and PD_SQ0B-PD_OC0B. The first pin in both pairs outputs
// a square wave while the second one outputs the PWM approximation of a half-sine,
// so the result difference voltage between pins in a pair is a standard bipolar sine
// wave:
//
// PD_SQ0A:          PD_OC0A:           Result (OC minus SQ):
//
// ^                 ^                  ^
// |       *******   |   **  *          |   **
// |                 |  *  *  *    *    |  *  *
// |                 | *    *  *  *     | *    *
// |*******------->  |*---------**--->  |*------*------>
//                                      |        *    *
//                                      |         *  *
//                                      |          **
//
// The SQ waves have low frequencies and thus are produced by manual writing to
// the pins while the OC waves are produced using the timer PWM, so only two PWM
// channels are needed.

// Timer 0 is clocked from an 8 MHz source, so the overflow interrupt is invoked
// 31250 times a second. Given this and using the DDS with a 16-bit phase accumulator
// and an 8-bit phase increment we will get possible output frequency range from 0.48 Hz
// up to 121.6 Hz with a frequency step size of 0.48 Hz. This is completely enough to
// slow down the laminator motor up to ten times. Also a slight speed increase (up to 2.4x)
// will also be possible (if supported by the laminator motor). The frequency math:
//
//   Fout = 31250*PhaseInc/65536
//
// Thus
//
//   PhaseInc = Fout*65536/31250 or Fout*32768/15625
//
// With rounding:
//
//   PhaseInc = int(Fout*65536 + 15625)/31250

TIMER0_OVF_vect:
	push	R0
	in		R0, (SREG)
	push    R0

    ; Timer registers are buffered so their values are actually updated when the counter
    ; overflows, i.e. right when this interrupt routine is invoked. So a short while ago
    ; (about 12 clock cycles earlier) the PWM values became those that were written to the
    ; registers on the last ISR call. Therefore, update the square wave outputs now so they are
    ; almost in sync with the PWM outputs.
    lds     R0, (g_nextPortD)
    out     (PORTD), R0

    push    R1
    push    R16
    push    R17
    push    ZL
    push    ZH

    ; *** DDS ***

    ; Advance the DDS phase    
    clr     ZH
    lds     R0, (g_ddsPhaseInc)

    lds     ZL, (g_ddsPhase + 0)
    add     ZL, R0
    sts     (g_ddsPhase + 0), ZL

    lds     ZL, (g_ddsPhase + 1)
    adc     ZL, ZH
    sts     (g_ddsPhase + 1), ZL
    ; ZL = new sine table pos for the first channel

    lds     R17, (g_ddsAmplitude)
    rcall   timer0_calc_pwm

    out     (OCR0A), ZL
    lds     ZL, (g_nextPortD)
    bst     ZH, 0
    bld     ZL, PD_SQ0A
    sts     (g_nextPortD), ZL

    ; Process the second channel
    lds     ZL, (g_ddsPhase + 1)
    lds     ZH, (g_ddsCh2PhaseShift)
    add     ZL, ZH
    clr     ZH
    rcall   timer0_calc_pwm
    
    out     (OCR0B), ZL
    lds     ZL, (g_nextPortD)
    bst     ZH, 0
    bld     ZL, PD_SQ0B
    sts     (g_nextPortD), ZL

    ; *** ADC ***

    ; Check whether the ADIF bit is set (a conversion is complete)
    lds     R16, (ADCSRA)
    sbrs    R16, ADIF
    rjmp    timer0_adc_not_ready

    ; Add a new ADC sample to the sum
    clr     R1
    lds     R17, (ADCL)
    lds     R0, (g_adcSum + 0)
    add     R0, R17
    sts     (g_adcSum + 0), R0

    lds     R17, (ADCH)
    lds     ZL, (g_adcSum + 1)
    adc     ZL, R17
    sts     (g_adcSum + 1), ZL

    lds     ZH, (g_adcSum + 2)
    adc     ZH, R1
    sts     (g_adcSum + 2), ZH
    ; ZH:ZL:R0 = ADC value*256

    ; Increment the current ADC sample number. Calculate the result temperature at every 256th sample
    lds     R17, (g_adcSampleCount)
    inc     R17
    sts     (g_adcSampleCount), R17
    breq    tiemr0_adc_calc_temperature

    rjmp    timer0_adc_start_conversion

tiemr0_adc_calc_temperature:
    ; Reset the ADC sum for the next averaging cycle
    sts     (g_adcSum + 0), R1
    sts     (g_adcSum + 1), R1
    sts     (g_adcSum + 2), R1

    ; Convert 24-bit sum of the raw ADC values into the real temperature.
    ; In C this code could look like:
    ;
    ; uint16_t ConvertRawAdcTemperature(const uint8_t* rawTemperature)
    ; {
    ;     const uint8_t adcFraction = *rawTemperature++;
    ;     const uint16_t adcValue = *reinterpret_cast<const uint16_t*>(rawTemperature);
    ;
    ;     const uint16_t firstTemp = pgm_read_word(&pm_adcTempLookupTable[adcValue]);
    ;     // Check for an invalid value
    ;     if (firstTemp == 0xFFFF)
    ;         return firstTemp;
    ;
    ;     const uint16_t nextTemp = pgm_read_word(&pm_adcTempLookupTable[adcValue + 1]);
    ;     if (nextTemp == 0xFFFF)
    ;         return firstTemp;
    ;
    ;     // Interpolate linearly between firstTemp and nextTemp
    ;     // (don't forget that nextTemp < firstTemp)
    ;     uint32_t diff = firstTemp - nextTemp;
    ;     diff *= adcFraction;
    ;     diff >>= 8;
    ;
    ;     return firstTemp - static_cast<uint16_t>(diff);
    ; }
    ;
    ; ZH:ZL:R0 = raw adc value
    push    R18
    push    R19

    add     ZL, ZL
    adc     ZH, ZH
    subi    ZL, lo8(-(pm_adcTempLookupTable))
    sbci    ZH, hi8(-(pm_adcTempLookupTable))

    lpm     R18, Z+
    lpm     R19, Z+
    ; R19:R18 = firstTemp

    cpi     R18, 0xFF
    cpc     R18, R19
    breq    timer0_adc_error

    lpm     R17, Z+
    lpm     ZH, Z
    ; ZH:R17 = nextTemp

    cpi     R17, 0xFF
    cpc     ZH, R17
    breq    timer0_adc_error

    mov     ZL, R18
    sub     ZL, R17
    mov     R17, R19
    sbc     R17, ZH
    ; R17:ZL = firstTemp - nextTemp = diff

    mov     ZH, R0
    mul     ZH, ZL
    mov     ZL, R1
    ; ZL = (diffL*adcFraction) >> 8

    mul     ZH, R17
    clr     R17
    add     R0, ZL
    adc     R1, R17
    ; R1:R0 = (diff*adcFraction) >> 8

    sub     R18, R0
    sbc     R19, R1
    ; R19:R18 = result

timer0_adc_error:
    movw    Z, R18

    ; Alter the ADC source for the next 256 measurements (heater <-> ambient)
    lds     R17, (g_adcSource)
    subi    R17, 0x80
    sts     (g_adcSource), R17
    brpl    timer0_adc_start_heater_measurement

    ; Store the result temperature
    sts     (g_heaterTemperature + 0), ZL
    sts     (g_heaterTemperature + 1), ZH
    ldi     R17, PC_ADC_AMBIENT_SENSOR
    rjmp    timer0_adc_store_admux_and_start

timer0_adc_heater_cooler:
    add     ZL, R18
    adc     ZH, R19
    rjmp    timer0_adc_store_corrected_temperature

timer0_adc_start_heater_measurement:
    sts     (g_ambientTemperature + 0), ZL
    sts     (g_ambientTemperature + 1), ZH

    ; Now calculate the corrected heater temperature
    ; Use formula Tc = (Th - Ta)*k + Ta
    lds     R18, (g_heaterTemperature + 0)
    lds     R19, (g_heaterTemperature + 1)
    sub     R18, ZL
    sbc     R19, ZH
    brcs    timer0_adc_heater_cooler
    ; R19:R18 = Th - Ta = d

    ; Calculate d*k >> 8:
    ; res = (dl + dh*256)*(kl + kh*256) >> 8
    ; res = (dl*kl + dl*kh*256 + dh*kl*256 + dh*kh*65536) >> 8
    ; res = (dl*kl >> 8) + dl*kh + dh*kl + dh*kh*256
    ; Here we assume that the result can never be greater than 0xFFFF
    lds     R17, (g_heaterTempCorrectionFactor + 0)
    mul     R17, R18
    ; R1:R0 = dl*kl
    mov     ZL, R1
    clr     ZH
    ; ZH:ZL = dl*kl >> 8

    mul     R17, R19
    ; R1:R0 = dh*kl
    add     ZL, R0
    adc     ZH, R1
    ; ZH:ZL = (dl*kl >> 8) + dh*kl

    lds     R17, (g_heaterTempCorrectionFactor + 1)
    mul     R17, R18
    ; R1:R0 = dl*kh
    add     ZL, R0
    adc     ZH, R1
    ; ZH:ZL = (dl*kl >> 8) + dh*kl + dl*kh

    mul     R17, R19
    ; R1:R0 = dh*kh
    add     ZH, R0
    ; ZH:ZL = res

    lds     R18, (g_ambientTemperature + 0)
    lds     R19, (g_ambientTemperature + 1)
    add     ZL, R18
    adc     ZH, R19

timer0_adc_store_corrected_temperature:
    sts     (g_heaterCorrectedTemperature + 0), ZL
    sts     (g_heaterCorrectedTemperature + 1), ZH

    ldi     R17, PC_ADC_HEATER_SENSOR

timer0_adc_store_admux_and_start:
    sts     (ADMUX), R17

    pop     R19
    pop     R18

timer0_adc_start_conversion:
    ; Clear ADIF by writing it back and start a new conversion with ADSC
    ori     R16, BV(ADSC)
    sts     (ADCSRA), R16

timer0_adc_not_ready:

    ; *** Encoder ***

    ; The standard quadrature rotary encoder has two outputs: CLOCK and DATA.
    ; These outputs change their level alternately so we can determine the
    ; rotation direction by analyzing the level change order.
    ; Let the clock pin level be C and the data pin level be D.
    ; The default encoder pin rest state is C1D1 thus the CW rotation sequence is:
    ;
    ; C1D1 -> C0D1 -> C0D0 -> C1D0 -> C1D1
    ;
    ; while the CCW rotation sequence is:
    ;
    ; C1D1 -> C1D0 -> C0D0 -> C0D1 -> C1D1
    ;
    ; Thus we can derive the following transition matrix:
    ;
    ; C0->C1: D0 => CW, D1 => CCW
    ; C1->C0: D0 => CCW, D1 => CW
    ; D0->D1: C0 => CCW, C1 => CW
    ; D1->D0: C0 => CW, C1 => CCW
    ;
    ; Any other transitions (e.g. C1D1 -> C1D1 or C1D1 -> C0D0) are invalid.
    ; Now we can use XOR to simplify the matrix:
    ;
    ; On C change: Cnew XOR D == 1 => CW, 0 => CCW
    ; On D change: Dnew XOR C == 1 => CCW, 0 => CW
    ; or
    ; On D change: Dold XOR C == 1 => CW, 0 => CCW
    ;
    ; So we xor Cnew with Dold and if the result is 1, then the rotation direction is CW,
    ; otherwise its CCW.

    in      R16, (PINC)
    andi    R16, BV(PC_ENC_DT) | BV(PC_ENC_CLK)
    lds     R17, (g_encoderPins)

    ; Check if encoder pins are not changed at all
    eor     R17, R16
    breq    timer0_enc_not_changed

    ; Pins were changed, save the new state
    sts     (g_encoderPins), R16

    ; Check if the change is invalid
    lds     ZL, (g_encoderAccumulator)
    cpi     R17, BV(PC_ENC_DT) | BV(PC_ENC_CLK)
    breq    timer0_enc_invalid

    ; Restore the old value back (R17 = old, R16 = new)
    eor     R17, R16

    ; Move the Dold bit into the Cold position
    bst     R17, PC_ENC_DT
    bld     R17, PC_ENC_CLK

    ; Xor Cnew with Dold, the result is in the CLK bit
    eor     R17, R16

    ; If the result bit is 1, we increment the accumulator and decrement it otherwise
    inc     ZL
    sbrs    R17, PC_ENC_CLK
    subi    ZL, 2

timer0_enc_invalid:
    ; If the new state reached C1D1, we need to update the current encoder position
    cpi     R16, BV(PC_ENC_DT) | BV(PC_ENC_CLK)
    brne    timer0_enc_save_acc

    ; Normally the encoder accumulator (ZL) here should be either -4 or 4 depending on
    ; which direction the encoder was rotated. But if we had some glitches or bouncing,
    ; it can be 0, -2, 2 or (very rarely) its absolute value can even exceed 4.
    ; So a strict -4/4 check is performed here.
    lds     ZH, (g_encoderPosition)
    cpi     ZL, -4
    brne    timer0_enc_not_ccw

    dec     ZH
    rjmp    timer0_enc_save_pos

timer0_enc_not_ccw:
    cpi     ZL, 4
    brne    timer0_enc_reset_acc

    inc     ZH

timer0_enc_save_pos:
    sts     (g_encoderPosition), ZH

timer0_enc_reset_acc:
    clr     ZL

timer0_enc_save_acc:
    sts     (g_encoderAccumulator), ZL

timer0_enc_not_changed:
    ; Reset the watchdog
    wdr

    // Control the standalone LED brightness by a software PWM
    lds     R16, (g_timer0LedPwmCounter)
    lds     R17, (g_timer0LedBrightness)
    inc     R16

    cp      R16, R17
    brcs    timer0_led_not_off
    cbi     PORTB, PB_LED
timer0_led_not_off:

    cpi     R16, LED_PWM_MAX
    brne    timer0_led_save_counter

    clr     R16
    cpse    R16, R17
    sbi     PORTB, PB_LED

timer0_led_save_counter:
    sts     (g_timer0LedPwmCounter), R16

    ; 125 Hz application timer
    ; To get 125 Hz we need to divide 31250 by 250
    lds     R16, (g_timer0Divider)
    inc     R16
    sts     (g_timer0Divider), R16
    cpi     R16, 250
    brne    timer0_not_call_125_hz

    clr     R1
    sts     (g_timer0Divider), R1

    ; Allow the application timer to run longer
    sei

    ; R0, R1, R30 and R31 are already saved
    MPUSH   18, 27
    call    Timer125Hz
    MPOP    18, 27
   
timer0_not_call_125_hz:

    pop     ZH
    pop     ZL
    pop     R17
    pop     R16
    pop     R1

    pop     R0
	out		(SREG), R0
	pop		R0

	reti

; Params:
;   ZL = sine table pos
;   ZH = 0
;   R17 = DDS output amplitude, where 128 means the maximum output signal without overdrive
; Uses:
;   R0, R1, R16, ZL, ZH
; Returns:
;   ZH = SQ bit value (in any bit, i.e. 0 or 255)
;   ZL = PWM value
timer0_calc_pwm:
    subi    ZL, lo8(-(pm_sineTable))
    sbci    ZH, hi8(-(pm_sineTable))
    lpm     R16, Z
    mulsu   R16, R17
    movw    Z, R0
    ; R31:R30 = attenuated current sample value (signed)

    ; Saturate the result value at 0x3FFF
    cpi     ZH, 0x40
    brlt    timer0_no_overflow

    ldi     ZL, 0xFF
    ldi     ZH, 0x3F

timer0_no_overflow:
    ; Saturate the result value from below at -0x3FC0
    cpi     ZL, lo8(-0x3FC0)
    ldi     R16, hi8(-0x3FC0)
    cpc     ZH, R16
    brge    timer0_no_underflow

    ldi     ZL, lo8(-0x3FC0)
    ldi     ZH, hi8(-0x3FC0)

timer0_no_underflow:
    ; Valid result range here is [-0x3FC0, 0x3FFF]
    add     ZL, ZL
    adc     ZH, ZH

    ; Since we actually have 9 output bits (the SQ pin value and an 8-bit PWM value),
    ; the sign bit will go to the SQ pin and the next 8 bits of the result will go to PWM.
    ; Because a zero PWM value actually results in a short output spike,
    ; we subtract one PWM LSB from the result.
    subi    ZL, 0x80
    sbci    ZH, 0x00

    add     ZL, ZL
    adc     ZH, ZH
    mov     ZL, ZH
    sbc     ZH, ZH
    ; ZH = SQ (0 or 255)
    ; ZL = PWM value

    ; Finally we have the following transformation math:
    ; +000 -> SQ(1) PWM(255) = 1.000 - 1 = +0.000
    ; +001 -> SQ(0) PWM(001) = 0.008 - 0 = +0.008
    ; -001 -> SQ(1) PWM(253) = 0.992 - 1 = -0.008
    ; +002 -> SQ(0) PWM(003) = 0.016 - 0 = +0.016
    ; -002 -> SQ(1) PWM(251) = 0.984 - 1 = -0.016
    ; +127 -> SQ(0) PWM(253) = 0.992 - 0 = +0.992
    ; -127 -> SQ(1) PWM(001) = 0.008 - 1 = -0.992
    ; -128 -> SQ(1) PWM(000) = 0.004 - 1 = -0.996

    ; Total 24c-26c/31c-33c (without or with rcall/ret)
    ret
