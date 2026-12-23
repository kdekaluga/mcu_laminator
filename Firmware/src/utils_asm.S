#include "assembler_defines.S"

.global I16ToString, I8ToString, HardDelay, GetEncoderKey, GetEncoderDelta
.global GetButtonKey

; void I16ToString(uint16_t value, char *buffer, uint8_t maxLeadingSpaces);
I16ToString:
    ; R25:R24 = value
    ; R23:R22 = buffer
    ; R20 = maxLeadingSpaces

    movw    X, R22

    ldi     R22, lo8(10000)
    ldi     R23, hi8(10000)
    rcall   dtsCount

    ldi     R22, lo8(1000)
    ldi     R23, hi8(1000)
    rcall   dtsCount

    ldi     R22, lo8(100)
    ldi     R23, hi8(100)
    rcall   dtsCount

    ldi     R22, lo8(10)
    ldi     R23, hi8(10)
    rcall   dtsCount

    mov     ZL, R24
    rjmp    dtsStoreDigit

dtsCount:
    ; Instead of using a real division we continiously subtract divisor from
    ; the divident here and count how many times we succeed. This takes about
    ; <quotient>*5 cycles, which is only 5*5 = 25 for an average digit.
    ; Unfortunately this is much faster than any existing division algorithm
    ; and even faster then the division-by-multiplication ((x*0xCCCD) >> 19)
    ; method which would take about 30 cycles for a digit (since we need to
    ; work with 32 bit values there).
    
    ; R23:R22 = value to subtract
    clr     ZL

    sub     R24, R22
    sbc     R25, R23
    brcs    dtsZero

dtsCountLoop:
    inc     ZL
    sub     R24, R22
    sbc     R25, R23
    brcc    dtsCountLoop

    add     R24, R22
    adc     R25, R23

dtsStoreDigit:
    clr     ZH
    subi    ZL, lo8(-(g_digitMap))
    sbci    ZH, hi8(-(g_digitMap))
    lpm     R21, Z
    st      X+, R21
    
    ; Prevent using spaces for any successive zero digits
    clr     R20
    ret

dtsZero:
    add     R24, R22
    adc     R25, R23

    dec     R20
    brpl    dtsSpace
    ldi     ZL, LED_0

dtsSpace:
    st      X+, ZL
    ret

; void I8ToString(uint8_t value, uint8_t* buffer, uint8_t maxLeadingSpaces);
I8ToString:
    ; R24 = value
    ; R23:R22 = buffer
    ; R20 = maxLeadingSpaces
    movw    X, R22
    ldi     R25, 100
    rcall   I8_digit

    ldi     R25, 10
    rcall   I8_digit

    mov     ZL, R24
    clr     ZH
    rjmp    I8_digit_write

I8_digit:
    clr     ZL
    clr     ZH

    sub     R24, R25
    brcs    I8_digit_zero

I8_digit_count:
    inc     ZL
    sub     R24, R25
    brcc    I8_digit_count

    ; Prevent from writing spaces anymore
    clr     R20

I8_digit_zero:
    add     R24, R25

    dec     R20
    brpl    I8_write_space

I8_digit_write:
    subi    ZL, lo8(-(g_digitMap))
    sbci    ZH, hi8(-(g_digitMap))
    lpm     R25, Z
    st      X+, R25
    ret

I8_write_space:
    st      X+, R1
    ret

; void HardDelay(uint8_t n10msTicks)
HardDelay:
	; R24 = n10msTicks

hd_loop:
	ldi		R26, lo8(10000)
	ldi		R27, hi8(10000)

	; Each loop iteration is 16 cycles or 1 usec.
	; Thus 10K iterations is 10 ms
hd_loop1us:
    rcall   hd_ret
    adiw    R26, 1
    sbiw    R26, 1
    nop

	sbiw	R26, 1
	brne	hd_loop1us

	dec		R24
	brne	hd_loop

hd_ret:
	ret

; EncoderKey GetEncoderKey();
GetEncoderKey:
    cli
    lds     R24, (g_encoderKey)
    sei
    sts     (g_encoderKey), R1
    ret

; int8_t GetEncoderDelta();
GetEncoderDelta:
    cli
    lds     R24, (g_encoderPosition)
    sei
    sts     (g_encoderPosition), R1
    ret

; KeyState GetButtonKey();
GetButtonKey:
    cli
    lds     R24, (g_buttonKey)
    sei
    sts     (g_buttonKey), R1
    ret
