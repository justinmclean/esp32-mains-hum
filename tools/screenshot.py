#!/usr/bin/env python3
"""Grab the CoreS3 screen over USB: send 's', read the RGB565 frame, save a PNG.

    python3 tools/screenshot.py /dev/cu.usbmodem1101 shot.png
"""
import glob
import sys
import time

import numpy as np
from PIL import Image

port = sys.argv[1] if len(sys.argv) > 1 else glob.glob("/dev/cu.usbmodem*")[0]
out = sys.argv[2] if len(sys.argv) > 2 else "shot.png"

import serial

s = serial.Serial(port, 115200, timeout=2)
time.sleep(0.3)
s.reset_input_buffer()
s.write(b"s")
# find the SHOT header line
hdr = b""
while not hdr.endswith(b"\n"):
    c = s.read(1)
    if not c:
        print("no response"); sys.exit(1)
    hdr += c
    if len(hdr) > 64:
        hdr = hdr[-64:]
tag, w, h = hdr.strip().split()
w, h = int(w), int(h)
need = w * h * 2
buf = b""
while len(buf) < need:
    chunk = s.read(need - len(buf))
    if not chunk:
        break
    buf += chunk
px = np.frombuffer(buf[:need], ">u2").reshape(h, w)
r = ((px >> 11) & 0x1F) << 3
g = ((px >> 5) & 0x3F) << 2
b = (px & 0x1F) << 3
Image.fromarray(np.dstack([r, g, b]).astype(np.uint8)).save(out)
print(f"saved {out} ({w}x{h})")
