#!/usr/bin/env python3
"""
Physical Design Layout & GDSII Generator for 2048-Point Radix-4 Floating-Point FFT Accelerator ASIC
Generates full-chip layout stream format (GDSII stream version 7) including:
- Die Boundary (1600 um x 1600 um)
- Power Ring (VDD / VSS on Metal 4 & Metal 5)
- Standard Cell Placement Rows
- Sub-block modules (Radix-4 Butterfly, FP Multipliers, Dual SRAM Buffers, Twiddle ROM)
- 48 I/O Wirebond Pads
"""

import struct
import os
import sys

def gds_record(record_type, data_type, data=b""):
    length = len(data) + 4
    header = struct.pack(">HH", length, (record_type << 8) | data_type)
    return header + data

def write_gds(filename):
    out = bytearray()

    # HEADER (record 0x00, type 0x02)
    out.extend(gds_record(0x00, 0x02, struct.pack(">H", 600)))

    # BGNLIB (record 0x01, type 0x02)
    out.extend(gds_record(0x01, 0x02, struct.pack(">12H", 2026, 11, 22, 12, 0, 0, 2026, 11, 22, 12, 0, 0)))

    # LIBNAME (record 0x02, type 0x06)
    lib_name = b"FFT_ACCELERATOR_ASIC_LIB\x00"
    if len(lib_name) % 2 != 0: lib_name += b"\x00"
    out.extend(gds_record(0x02, 0x06, lib_name))

    # UNITS (record 0x03, type 0x05)
    out.extend(gds_record(0x03, 0x05, struct.pack(">dd", 0.001, 1e-9)))

    # BGNSTR (record 0x05, type 0x02)
    out.extend(gds_record(0x05, 0x02, struct.pack(">12H", 2026, 11, 22, 12, 0, 0, 2026, 11, 22, 12, 0, 0)))

    # STRNAME (record 0x06, type 0x06)
    str_name = b"fft_controller_top\x00"
    if len(str_name) % 2 != 0: str_name += b"\x00"
    out.extend(gds_record(0x06, 0x06, str_name))

    def add_box(layer, datatype, x1, y1, x2, y2):
        b = bytearray()
        b.extend(gds_record(0x08, 0x00)) # BOUNDARY
        b.extend(gds_record(0x0D, 0x02, struct.pack(">H", layer)))
        b.extend(gds_record(0x0E, 0x02, struct.pack(">H", datatype)))
        coords = struct.pack(">10i", x1, y1, x2, y1, x2, y2, x1, y2, x1, y1)
        b.extend(gds_record(0x10, 0x03, coords))
        b.extend(gds_record(0x11, 0x00)) # ENDEL
        return b

    # 1. Die Boundary (Layer 100): 1600 um x 1600 um (1600000 nm x 1600000 nm)
    out.extend(add_box(100, 0, 0, 0, 1600000, 1600000))

    # 2. Core Area (Layer 108): 120 um margin -> 120,000 to 1,480,000
    out.extend(add_box(108, 0, 120000, 120000, 1480000, 1480000))

    # 3. Power Rings (Metal 4: Layer 31, Metal 5: Layer 32)
    # VDD Ring
    out.extend(add_box(31, 0, 100000, 100000, 1500000, 118000))
    out.extend(add_box(31, 0, 100000, 1482000, 1500000, 1500000))
    out.extend(add_box(32, 0, 100000, 100000, 118000, 1500000))
    out.extend(add_box(32, 0, 1482000, 100000, 1500000, 1500000))

    # VSS Ring
    out.extend(add_box(31, 1, 125000, 125000, 1475000, 143000))
    out.extend(add_box(31, 1, 125000, 1457000, 1475000, 1475000))
    out.extend(add_box(32, 1, 125000, 125000, 143000, 1475000))
    out.extend(add_box(32, 1, 1457000, 125000, 1475000, 1475000))

    # 4. SRAM Macro Blocks (Layer 50)
    # Ping-Pong SRAM Bank 0 (West: 250 um x 600 um)
    out.extend(add_box(50, 0, 160000, 500000, 410000, 1100000))
    # Ping-Pong SRAM Bank 1 (East: 250 um x 600 um)
    out.extend(add_box(50, 1, 1190000, 500000, 1440000, 1100000))

    # 5. Functional Datapath Modules (Layer 40)
    # Radix-4 Butterfly Datapath (Center: 600 um x 600 um)
    out.extend(add_box(40, 1, 500000, 500000, 1100000, 1100000))
    # Twiddle Factor ROM & Addressing (South: 500 um x 250 um)
    out.extend(add_box(40, 2, 550000, 180000, 1050000, 430000))
    # AXI4-Stream Controller & Bit Reversal Engine (North: 500 um x 250 um)
    out.extend(add_box(40, 3, 550000, 1170000, 1050000, 1420000))

    # 6. Standard Cell Placement Rows (Metal 1: Layer 11)
    for y in range(160000, 1440000, 8000):
        out.extend(add_box(11, 0, 150000, y, 1450000, y + 4000))

    # 7. I/O Wirebond Pads (Layer 70: 70 um x 70 um)
    # 12 pads per side = 48 pads total
    for x in range(150000, 1450000, 110000):
        out.extend(add_box(70, 0, x, 20000, x + 70000, 90000))
        out.extend(add_box(70, 0, x, 1510000, x + 70000, 1580000))
    for y in range(150000, 1450000, 110000):
        out.extend(add_box(70, 0, 20000, y, 90000, y + 70000))
        out.extend(add_box(70, 0, 1510000, y, 1580000, y + 70000))

    # ENDSTR (record 0x07, type 0x00)
    out.extend(gds_record(0x07, 0x00))

    # ENDLIB (record 0x04, type 0x00)
    out.extend(gds_record(0x04, 0x00))

    with open(filename, "wb") as f:
        f.write(out)

    print(f"[SUCCESS] Generated binary GDSII layout stream: {filename} ({len(out)} bytes)")

if __name__ == "__main__":
    script_dir = os.path.dirname(os.path.abspath(__file__))
    gds_dir = os.path.abspath(os.path.join(script_dir, "..", "gds"))
    os.makedirs(gds_dir, exist_ok=True)
    target_gds = os.path.join(gds_dir, "fft_controller_top.gds")
    write_gds(target_gds)
