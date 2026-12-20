#!/usr/bin/env python3
"""Build + run the native preview (tools/preview/preview.cpp compiles the firmware's src/ui.h), then write
gauges/screens/gauge-b1-<screen>-<day|night>.png, a sheet of every face and a sheet of the three-screen pictures
laid out like the v27 face plate (47.4 mm apart, centre 20.1 mm higher).
Run from anywhere: python3 gauges/firmware/tools/preview/render.py"""
import os, subprocess, tempfile, glob
from PIL import Image, ImageDraw, ImageFont
HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.normpath(os.path.join(HERE, "..", ".."))
SCREENS = os.path.normpath(os.path.join(FW, "..", "screens"))
LIB = os.path.normpath(os.path.join(FW, "..", "..", "knob", "firmware", "lib", "tclink"))
FD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..", "app", "app", "src", "main", "res", "font") + "/"
PREFIX = "gauge-b1-"
os.makedirs(SCREENS, exist_ok=True)
tmp = tempfile.mkdtemp(prefix="gaugeprev-"); exe = os.path.join(tmp, "preview")
subprocess.check_call(["g++", "-O2", "-std=c++17", "-Wall", "-Wno-unused-function", "-Wno-misleading-indentation",
                       "-I", os.path.join(HERE, "stub"), "-I", LIB, os.path.join(HERE, "preview.cpp"), "-o", exe])
subprocess.check_call([exe, tmp])
for f in glob.glob(os.path.join(SCREENS, PREFIX + "*.png")): os.remove(f)
shots = {}
def roundify(im, s=None):
    s = s or im.size[0]; im = im.resize((s, s), Image.LANCZOS) if im.size[0] != s else im
    out = Image.new("RGB", (s + 12, s + 12), (24, 25, 28)); d = ImageDraw.Draw(out); d.ellipse((0, 0, s + 11, s + 11), fill=(52, 55, 60))
    m = Image.new("L", (s, s), 0); ImageDraw.Draw(m).ellipse((0, 0, s - 1, s - 1), fill=255); out.paste(im, (6, 6), m); return out
for ppm in sorted(glob.glob(os.path.join(tmp, "*.ppm"))):
    name = os.path.basename(ppm)[:-4]; im = Image.open(ppm).convert("RGB"); shots[name] = im
    roundify(im).save(os.path.join(SCREENS, PREFIX + name + ".png"))
F = lambda px, b=True: ImageFont.truetype(FD + ("archivo_black.ttf" if b else "archivo_bold.ttf"), px)
# sheet 1: every face (day) + states, numbered
faces = sorted(k[:-4] for k in shots if k.startswith("face") and k.endswith("-day"))
states = sorted(k[:-4] for k in shots if k.startswith("state") and k.endswith("-day"))
T, cols, pad = 280, 6, 22
items = [(k, "%d. %s" % (i + 1, k.split("-", 1)[1].replace("_", " ").title())) for i, k in enumerate(faces)] + [(k, k[6:].replace("-", " ")) for k in states]
rows = (len(items) + cols - 1) // cols
sh = Image.new("RGB", (cols * (T + 12 + pad) + pad, 110 + rows * (T + 70)), (24, 25, 28)); d = ImageDraw.Draw(sh)
d.text((pad, 30), "GAUGE FIRMWARE build 1 - every face, drawn by the real ui.h (demo data)", font=F(28), fill=(240, 240, 240))
for i, (k, lab) in enumerate(items):
    x, y = pad + (i % cols) * (T + 12 + pad), 100 + (i // cols) * (T + 70)
    sh.paste(roundify(shots[k + "-day"], T), (x, y)); d.text((x, y + T + 18), lab, font=F(18, False), fill=(220, 220, 220))
sh.save(os.path.join(SCREENS, PREFIX + "sheet-faces.png"))
# sheet 2: three screens together on the plate spacing
trios = sorted({k.rsplit("-", 2)[0] for k in shots if k.startswith("trio")})
T2 = 260; pitch = int(T2 * 47.4 / 46.0); rz = int(T2 * 20.1 / 46.0); sw = 2 * pitch + T2 + 12
cols2 = 2; rowh = T2 + rz + 90
s2 = Image.new("RGB", (cols2 * (sw + 60) + 60, 100 + ((len(trios) + 1) // 2) * rowh), (24, 25, 28)); d = ImageDraw.Draw(s2)
d.text((60, 30), "GAUGE FIRMWARE build 1 - all three screens together (v27 plate spacing)", font=F(28), fill=(240, 240, 240))
LAB = {"0daily": "DAILY", "1spirited": "SPIRITED", "2parked": "PARKED, KEY ON", "3warnhot": "WARNING: ENGINE HOT", "4warnlow": "WARNING: LOW VOLTAGE",
       "5start": "START-UP (end)", "6starthalf": "START-UP (sweep halfway)", "7keyoff": "ENGINE OFF: TRIP"}
for i, t in enumerate(trios):
    x0, y0 = 60 + (i % 2) * (sw + 60), 100 + (i // 2) * rowh
    d.text((x0, y0), LAB.get(t.split("-", 1)[1], t), font=F(20), fill=(25, 211, 255))
    for p in range(3):
        im = roundify(shots["%s-%d-day" % (t, p)], T2); m = Image.new("L", im.size, 0); ImageDraw.Draw(m).ellipse((0, 0, im.size[0] - 1, im.size[1] - 1), fill=255)
        s2.paste(im, (x0 + p * pitch, y0 + 36 + (0 if p == 1 else rz)), m)
s2.save(os.path.join(SCREENS, PREFIX + "sheet-together.png"))
print("wrote %d screens + 2 sheets to %s" % (len(shots), SCREENS))
