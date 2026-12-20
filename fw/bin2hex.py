#!/usr/bin/env python3
"""Convert little-endian flat binary image into 32-bit word hex for Verilog $readmemh."""
import struct
import sys
from pathlib import Path

src = Path(sys.argv[1]).read_bytes()
pad = (-len(src)) % 4
src += b"\x00" * pad

lines = [f"{w:08x}" for (w,) in struct.iter_unpack("<I", src)]
Path(sys.argv[2]).write_text("\n".join(lines) + "\n")
print(f"Generated {sys.argv[2]} ({len(lines)} x 32-bit words, {len(src)} bytes)")
