#!/usr/bin/env python3
"""Grab the knob's current frame over USB serial and save it as a PNG.  usage: screenshot.py out.png [face 0|1] [port]"""
import sys, time, serial
from PIL import Image
out = sys.argv[1]; face = sys.argv[2] if len(sys.argv) > 2 else None; port = sys.argv[3] if len(sys.argv) > 3 else "/dev/ttyACM0"
s = serial.Serial(port, 115200, timeout=3)
if face is not None: s.write(face.encode()); time.sleep(0.4)
s.reset_input_buffer(); s.write(b"S")
buf = b""; t = time.time()
while b"\nFB " not in buf and time.time() - t < 5: buf += s.read(4096)
i = buf.index(b"\nFB "); j = buf.index(b"\n", i + 1)
w, h, rot = (int(v) for v in buf[i + 4:j].split())
data = buf[j + 1:]; need = w * h * 2
while len(data) < need and time.time() - t < 15: data += s.read(need - len(data))
assert len(data) >= need, "short frame: %d of %d" % (len(data), need)
im = Image.frombytes("RGB", (w, h), b"".join(bytes(((v >> 8) & 0xF8, (v >> 3) & 0xFC, (v << 3) & 0xF8)) for v in (int.from_bytes(data[k:k + 2], "little") for k in range(0, need, 2))))
if rot: im = im.rotate(-90 * rot if rot != 2 else 180)
mask = Image.new("L", (w, h), 0)
from PIL import ImageDraw
ImageDraw.Draw(mask).ellipse((0, 0, w - 1, h - 1), fill=255)
bg = Image.new("RGB", (w, h), (24, 26, 30)); bg.paste(im, (0, 0), mask); bg.save(out); print("saved", out, "rot", rot)
