#!/usr/bin/env python3
"""
Generates an ADC-code -> temperature lookup table for an NTC thermistor.

Circuit:   Vref --[ R_FIXED ]--+--[ thermistor ]-- GND
                               |
                              ADC input (10 bit, same Vref)

Input CSV: ';' delimited, column 0 = temperature (deg C),
           column 1 = thermistor resistance in Ohms (no dots).

Output (stdout): C++ array  const uint16_t pm_adcTempLookupTable[1024] PROGMEM
Each value is the temperature in 8.8 fixed point format (temperature * 256):
MSB = integer degrees, LSB = fractional part. 0xFFFF marks an invalid value.

Redirect to a file:  python gen_adc_temp_lut.py > lut.h
"""

import bisect
import csv
import math
import sys

# ----------------------------- Configuration -----------------------------
CSV_FILE_NAME = "50K thermistor resistance.csv"   # input file
R_FIXED = 2400                     # upper-leg fixed resistor, Ohms

ADC_STEPS = 1024                   # 10 bit ADC -> codes 0..1023
# ADC code N means Vin/Vref lies in [N/1024, (N+1)/1024). Using the middle of
# that interval minimises the average error. Set to 0.0 to use the lower edge.
ADC_CODE_OFFSET = 0.5

TEMP_MIN = 0.0                     # valid temperature range, deg C (inclusive)
TEMP_MAX = 250.0
FIXED_POINT_SCALE = 256            # 8.8 format
ERROR_VALUE = 0xFFFF               # emitted for invalid temperatures
VALUES_PER_ROW = 8
ARRAY_DECLARATION = "const uint16_t pm_adcTempLookupTable[1024] PROGMEM"
# -------------------------------------------------------------------------


def load_table(file_name):
    """Returns two parallel lists (resistances, temperatures), sorted by resistance ascending."""
    rows = []
    with open(file_name, newline="", encoding="utf-8-sig") as f:
        for line in csv.reader(f, delimiter=";"):
            if len(line) < 2:
                continue
            try:
                temp = float(line[0].strip())
                res = float(line[1].strip())
            except ValueError:
                continue  # header or junk line
            if res > 0:
                rows.append((res, temp))
    if len(rows) < 2:
        sys.exit("Not enough valid rows found in " + file_name)
    rows.sort()
    return [r for r, _ in rows], [t for _, t in rows]


def resistance_to_temperature(r, res_list, temp_list):
    """Interpolates temperature (linear in ln(R), which suits NTCs well).
    Returns None if r is outside the table range."""
    if r < res_list[0] or r > res_list[-1]:
        return None
    i = bisect.bisect_left(res_list, r)
    if res_list[i] == r:
        return temp_list[i]
    r0, r1 = res_list[i - 1], res_list[i]
    t0, t1 = temp_list[i - 1], temp_list[i]
    k = (math.log(r) - math.log(r0)) / (math.log(r1) - math.log(r0))
    return t0 + k * (t1 - t0)


def build_lut(res_list, temp_list):
    lut = []
    for code in range(ADC_STEPS):
        ratio = (code + ADC_CODE_OFFSET) / ADC_STEPS          # Vin / Vref
        r_ntc = R_FIXED * ratio / (1.0 - ratio)                # divider equation
        temp = resistance_to_temperature(r_ntc, res_list, temp_list)
        if temp is None or temp < TEMP_MIN or temp > TEMP_MAX:
            lut.append(ERROR_VALUE)                            # short / open / out of range
            continue
        lut.append(int(round(temp * FIXED_POINT_SCALE)))
    return lut


def format_lut(lut):
    lines = [ARRAY_DECLARATION + " = {"]
    for start in range(0, len(lut), VALUES_PER_ROW):
        chunk = lut[start:start + VALUES_PER_ROW]
        text = ", ".join("0x%04X" % v for v in chunk)
        if start + VALUES_PER_ROW < len(lut):
            text += ","
        lines.append("    " + text)
    lines.append("};")
    return "\n".join(lines)


def main():
    res_list, temp_list = load_table(CSV_FILE_NAME)
    print(format_lut(build_lut(res_list, temp_list)))


if __name__ == "__main__":
    main()
