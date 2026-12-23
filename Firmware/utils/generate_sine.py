#!/usr/bin/env python3

"""Generate an 8-bit signed sine table as a C static const uint8_t array.

Values are signed 8-bit (-128..127) stored in two's complement form,
so e.g. -1 is emitted as 0xFF.
"""

import math

TABLE_LENGTH = 256      # number of entries (one full sine period)
AMPLITUDE = 127         # peak amplitude, 0..127 for signed 8-bit
VALUES_PER_LINE = 16
ARRAY_NAME = "pm_sineTable"


def generate_table(length, amplitude):
    table = []
    for i in range(length):
        value = round(amplitude * math.sin(2.0 * math.pi * i / length))
        value = max(-128, min(127, value))   # clamp to int8_t range
        table.append(value & 0xFF)           # two's complement byte
    return table


def format_table(table):
    lines = []
    for i in range(0, len(table), VALUES_PER_LINE):
        chunk = table[i:i + VALUES_PER_LINE]
        lines.append("    " + ", ".join(f"0x{v:02X}" for v in chunk))
    body = ",\n".join(lines)
    return (f"const uint8_t {ARRAY_NAME}[{len(table)}] PROGMEM = {{\n"
            f"{body}\n"
            f"}};")


def main():
    if TABLE_LENGTH < 1:
        raise ValueError("TABLE_LENGTH must be >= 1")
    if not 0 <= AMPLITUDE <= 127:
        raise ValueError("AMPLITUDE must be in the range 0..127")
    print(format_table(generate_table(TABLE_LENGTH, AMPLITUDE)))


if __name__ == "__main__":
    main()
