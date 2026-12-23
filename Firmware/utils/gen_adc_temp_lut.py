#!/usr/bin/env python3
"""
Generates an ADC-code -> temperature lookup table for an NTC thermistor.

Circuit:   Vref --[ R_FIXED ]--+--[ thermistor ]-- GND
                               |
                              ADC input (10 bit, same Vref)

Input CSV: ';' delimited, column 0 = temperature (deg C, integer),
           column 1 = thermistor resistance in Ohms (integer, no dots).

Output (stdout): C++ array  const uint8_t pm_adcTempLookupTable[1024] PROGMEM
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
EXTRAPOLATION_MARGIN_C = 1.0   # how far above the hottest table entry we still trust

ERROR_VALUE = 0xFF                 # emitted for negative / out-of-range temperatures
VALUES_PER_ROW = 16
ARRAY_DECLARATION = "const uint8_t pm_adcTempLookupTable[1024] PROGMEM"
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
    """Interpolates temperature (linear in ln(R)). Slightly extrapolates at the hot end.
    Returns None if r is outside the usable range."""
    if r > res_list[-1]:
        return None
    # r <= res_list[0]: reuse the first segment for extrapolation
    i = 1 if r <= res_list[0] else bisect.bisect_left(res_list, r)
    r0, r1 = res_list[i - 1], res_list[i]
    t0, t1 = temp_list[i - 1], temp_list[i]
    k = (math.log(r) - math.log(r0)) / (math.log(r1) - math.log(r0))
    temp = t0 + k * (t1 - t0)
    if r < res_list[0] and temp > temp_list[0] + EXTRAPOLATION_MARGIN_C:
        return None
    return temp
    
def build_lut(res_list, temp_list):
    lut = []
    for code in range(ADC_STEPS):
        ratio = (code + ADC_CODE_OFFSET) / ADC_STEPS          # Vin / Vref
        r_ntc = R_FIXED * ratio / (1.0 - ratio)                # divider equation
        temp = resistance_to_temperature(r_ntc, res_list, temp_list)
        if temp is None:
            lut.append(ERROR_VALUE)                            # short / open circuit
            continue
        t = int(round(temp))
        lut.append(t if 0 <= t <= 0xFE else ERROR_VALUE)
    return lut


def format_lut(lut):
    lines = [ARRAY_DECLARATION + " = {"]
    for start in range(0, len(lut), VALUES_PER_ROW):
        chunk = lut[start:start + VALUES_PER_ROW]
        text = ", ".join("0x%02X" % v for v in chunk)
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
