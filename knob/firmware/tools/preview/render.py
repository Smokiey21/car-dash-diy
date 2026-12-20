#!/usr/bin/env python3
"""PPM scenes from the native preview -> PNGs (round screen mask) + contact sheet + an edge report.
Usage: render.py <ppm dir> <out dir> <prefix>   (run.sh calls it)"""
import math, os, sys
from PIL import Image, ImageDraw, ImageFont

src, dst, prefix = sys.argv[1], sys.argv[2], sys.argv[3]
os.makedirs(dst, exist_ok=True)
R = 233                                   # physical edge of the 466 px round panel
SAFE = 224                                # nothing but the rim should pass this
names = sorted(f[:-4] for f in os.listdir(src) if f.endswith(".ppm"))
order = ["tach", "tach-shift", "gforce", "gforce-after-trail", "gps", "sprint", "vitals", "gate", "nav-noroute", "nav-route",
         "nav-longstreet", "nav-popup", "info-pairing", "warn-hot", "warn-lowvolts", "calibration", "calibration-neutral",
         "toast-1line", "toast-2line", "toast-vitals", "testmode-info", "heat-resting"]
names = [n for n in order if n in names] + [n for n in names if n not in order]
tiles = []
print("scene                 max lit radius (px)   pixels past r=%d" % SAFE)
for n in names:
    im = Image.open(os.path.join(src, n + ".ppm")).convert("RGB")
    w, h = im.size; cx, cy = w / 2 - 0.5, h / 2 - 0.5
    px = im.load(); far = 0; past = 0
    for y in range(h):
        for x in range(w):
            r, g, b = px[x, y]
            if r + g + b > 60:
                d = math.hypot(x - cx, y - cy)
                if d > far: far = d
                if d > SAFE: past += 1
    print("%-22s %6.1f %12d" % (n, far, past))
    mask = Image.new("L", (w, h), 0); ImageDraw.Draw(mask).ellipse((cx - R, cy - R, cx + R, cy + R), fill=255)
    out = Image.new("RGB", (w, h), (24, 26, 30)); out.paste(im, (0, 0), mask)
    ImageDraw.Draw(out).ellipse((cx - R, cy - R, cx + R, cy + R), outline=(52, 56, 62))
    out.save(os.path.join(dst, "%s-%s.png" % (prefix, n)))
    tiles.append((n, out))
cols = 5; tw = 466; lab = 30
rows = (len(tiles) + cols - 1) // cols
sheet = Image.new("RGB", (cols * tw + (cols + 1) * 10, rows * (tw + lab) + (rows + 1) * 10), (14, 15, 18))
d = ImageDraw.Draw(sheet)
try: f = ImageFont.truetype(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..", "app", "app", "src", "main", "res", "font", "archivo_bold.ttf"), 20)
except OSError: f = ImageFont.load_default()
for i, (n, t) in enumerate(tiles):
    x = 10 + (i % cols) * (tw + 10); y = 10 + (i // cols) * (tw + lab + 10)
    d.text((x + 4, y + 2), n.upper(), font=f, fill=(170, 176, 186))
    sheet.paste(t, (x, y + lab))
sheet.save(os.path.join(dst, "%s-sheet.png" % prefix))
# 3.0.5.0: one strip per filming demo, frames in order at half size
for grp in ("film", "tour", "solo-tour"):
    fr = [(n, t) for n, t in tiles if n.startswith(grp + "-") and not (grp == "tour" and n.startswith("solo"))]
    if not fr: continue
    c = 6; s2 = 233; r2 = (len(fr) + c - 1) // c
    st = Image.new("RGB", (c * s2 + (c + 1) * 6, r2 * (s2 + 22) + (r2 + 1) * 6), (14, 15, 18)); d2 = ImageDraw.Draw(st)
    for i, (n, t) in enumerate(fr):
        x = 6 + (i % c) * (s2 + 6); y = 6 + (i // c) * (s2 + 28)
        d2.text((x + 2, y), n[len(grp) + 1:].upper(), font=f, fill=(170, 176, 186)); st.paste(t.resize((s2, s2)), (x, y + 22))
    st.save(os.path.join(dst, "%s-%s-strip.png" % (prefix, grp)))
print("wrote %d scenes + %s-sheet.png to %s" % (len(tiles), prefix, dst))
