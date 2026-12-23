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

# The datasheet resistances are rounded (e.g. whole Ohms at the hot end, where
# the value is only ~100 Ohm), which makes the raw curve slightly "noisy".
# Before building the table the curve ln(R)(T) is smoothed with a sliding-window
# local polynomial fit (Savitzky-Golay style). Set SMOOTH_WINDOW = 0 to disable.
SMOOTH_WINDOW = 15                 # number of CSV rows in the window (odd)
SMOOTH_DEGREE = 2                  # polynomial degree of the local fit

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


def _solve(a, b):
    """Solves a small linear system (Gaussian elimination with pivoting)."""
    n = len(b)
    m = [a[i][:] + [b[i]] for i in range(n)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(m[r][c]))
        m[c], m[p] = m[p], m[c]
        for r in range(c + 1, n):
            f = m[r][c] / m[c][c]
            for k in range(c, n + 1):
                m[r][k] -= f * m[c][k]
    x = [0.0] * n
    for i in range(n - 1, -1, -1):
        x[i] = (m[i][n] - sum(m[i][k] * x[k] for k in range(i + 1, n))) / m[i][i]
    return x


def smooth_resistances(res_list, temp_list):
    """Smooths ln(R) as a function of T with a sliding-window local polynomial fit.
    Returns a new resistance list (same length, same temperatures)."""
    n_rows = len(res_list)
    win = min(SMOOTH_WINDOW, n_rows)
    if win < SMOOTH_DEGREE + 2:
        return res_list
    ln_r = [math.log(r) for r in res_list]
    n_coef = SMOOTH_DEGREE + 1
    result = []
    for i in range(n_rows):
        lo = min(max(i - win // 2, 0), n_rows - win)   # window is shifted at the edges
        idx = range(lo, lo + win)
        x0 = temp_list[i]
        h = max(abs(temp_list[j] - x0) for j in idx) or 1.0
        xs = [(temp_list[j] - x0) / h for j in idx]
        ys = [ln_r[j] for j in idx]
        a = [[sum(x ** (p + q) for x in xs) for q in range(n_coef)] for p in range(n_coef)]
        b = [sum(y * x ** p for x, y in zip(xs, ys)) for p in range(n_coef)]
        result.append(math.exp(_solve(a, b)[0]))       # polynomial value at x = 0
    return result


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
    if SMOOTH_WINDOW:
        res_list = smooth_resistances(res_list, temp_list)
    print(format_lut(build_lut(res_list, temp_list)))


if __name__ == "__main__":
    main()
