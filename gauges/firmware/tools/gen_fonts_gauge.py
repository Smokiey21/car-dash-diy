#!/usr/bin/env python3
"""Pre-render the gauge box screens''s fonts (same files and look as the shift knob) to 4-bit alpha maps (src/fonts_gauge.h).
Run from gauges/firmware/:  python3 tools/gen_fonts_gauge.py
Fonts come from the app's res/font (app/app/src/main/res/font) so the knob matches the head unit.
Format: struct Glyph { ch, w, h, xo, yo, adv, off }; 4-bit alpha, 2 px per byte, high nibble first, stride (w+1)/2.
Glow variants are the same glyphs Gaussian-blurred (drawn first, in the colour, at reduced alpha, under the sharp copy).
Build 7: sizes chosen for a 466 px / 36 mm screen read from ~70 cm (0.078 mm per px):
  F_HUGE    Archivo Black italic, digit height 84 px (6.6 mm)  - the one number a page is about
  F_DIAL    Archivo Black italic, digit height 46 px (3.6 mm)  - fan scale 0-4, gear, secondary numbers ('.' added)
  F_LABEL_L Archivo Black italic, cap height 32 px (2.5 mm)    - every word the driver must read
  F_CAP     Archivo Bold upright, cap height 20 px (1.6 mm)    - non-essential captions only (units, field names)
  F_BTN     Archivo Black upright, cap height 46 px (3.6 mm)   - "A/C" in the temperature knob's centre
The degree sign is stored as character code 0xB0 (Latin-1): write it as "\xB0" in C strings (then close the string
before a following hex digit, e.g. "\xB0" "C")."""
import math, os
from PIL import Image, ImageDraw, ImageFont, ImageFilter

# Fonts come from the app's res/font (same repo). Override with FONTS_DIR=... if you keep them elsewhere.
FONTS = os.environ.get("FONTS_DIR") or os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "app", "app", "src", "main", "res", "font")
# Start-up badge text (drawn big, italic, with a glow). Plain text only: no car-maker logos or badges.
# Firmware draws BADGE_TEXT (main.cpp / ui.h); keep the two in step and regenerate this file after a change.
BADGE = os.environ.get("BADGE", "DASHKNOB")
BLACK, BOLD, MONO = (os.path.join(FONTS, f) for f in ("archivo_black.ttf", "archivo_bold.ttf", "jetbrains_mono_semibold.ttf"))

def size_for_height(path, target, probe="3"):
    lo, hi = 8, 600
    while hi - lo > 1:
        mid = (lo + hi) // 2
        b = ImageFont.truetype(path, mid).getbbox(probe)
        if b[3] - b[1] < target: lo = mid
        else: hi = mid
    return hi

def badge_size(path, target_h, text, max_w):
    """Font size for the badge: cap height target_h, made smaller until the whole text is at most max_w px wide."""
    px = size_for_height(path, target_h, "C")
    while px > 12 and ImageFont.truetype(path, px).getlength(text) > max_w: px -= 1
    return px

def render(path, px, chars, shear=0.0, blur=0, gain=1.0):
    font = ImageFont.truetype(path, px)
    out = []
    pad = int(px * 0.6) + blur * 3
    for ch in chars:
        W = int(font.getlength(ch)) + 2 * pad + px
        H = px * 2 + 2 * pad
        ox, oy = pad + px // 2, pad + int(px * 1.3)                 # baseline origin
        im = Image.new("L", (W, H), 0)
        ImageDraw.Draw(im).text((ox, oy), ch, font=font, fill=255, anchor="ls")
        if shear:                                                    # synthetic italic: x' = x + shear*(oy - y)
            im = im.transform(im.size, Image.AFFINE, (1, shear, -shear * oy, 0, 1, 0), resample=Image.BICUBIC)
        if blur:
            im = im.filter(ImageFilter.GaussianBlur(blur))
            if gain != 1.0: im = im.point(lambda v: min(255, int(v * gain)))
        bb = im.point(lambda v: 255 if v >= 9 else 0).getbbox()
        adv = int(round(font.getlength(ch)))
        if bb is None:
            out.append((ch, 0, 0, 0, 0, adv, b"")); continue
        crop = im.crop(bb)
        w, h = crop.size
        px4 = [min(15, (v + 8) // 17) for v in crop.tobytes()]
        data = bytearray()
        for y in range(h):
            row = px4[y * w:(y + 1) * w]
            if w % 2: row.append(0)
            for i in range(0, len(row), 2): data.append(row[i] << 4 | row[i + 1])
        out.append((ch, w, h, bb[0] - ox, bb[1] - oy, adv, bytes(data)))
    return out

def emit(name, glyphs, f):
    blob = b"".join(g[6] for g in glyphs)
    f.write("static const uint8_t %s_DATA[] PROGMEM = {\n" % name)
    for i in range(0, len(blob), 24):
        f.write("  " + ",".join(str(b) for b in blob[i:i + 24]) + ",\n")
    f.write("};\nstatic const Glyph %s_GLYPHS[] = {\n" % name)
    off = 0
    for ch, w, h, xo, yo, adv, data in glyphs:
        f.write("  {%d, %d, %d, %d, %d, %d, %d},  // '%s'\n" % (ord(ch), w, h, xo, yo, adv, off, ch if ch != "\\" else "bs"))
        off += len(data)
    f.write("};\nstatic const Font %s = {%s_GLYPHS, %d, %s_DATA};\n\n" % (name, name, len(glyphs), name))
    return len(blob)

SHEAR = math.tan(math.radians(10))
TEXT = " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.-/\u00b0:%+=!?'&,"
NUM = "0123456789.:-\u00b0%"
ASCII = "".join(chr(c) for c in range(32, 127)) + "\u00b0"
MONO_SET = " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.:/-"
# Gauge build 1 sizes, 0.078 mm per px read from ~70 cm:
#   F_HUGE   84 px digits  - the one number a face is about (coolant, range, volts, rpm, clock, 0-60)
#   F_BIG    56 px digits  - stacked rows (trip, vitals, tires, key-off), warning words use F_WARN
#   F_WARN   46 px caps    - warning takeover words (ENGINE HOT, PULL OVER)
#   F_LABEL_L 32 px caps   - every word the driver must read
#   F_WORD   24 px caps    - status words under the hero number (NORMAL, MILES LEFT)
#   F_CAP    20 px caps    - captions (COOLANT, THIS TRIP); F_SMALL 15 px caps = hints you never need while driving
#   F_TITLE  30 px mixed   - song title; F_BODY 22 px mixed = artist, fault-code sentence
#   F_MONO   40 / F_MONO_S 22 px - fault code, song time, BEST lap
sets = [
    ("F_HUGE",        render(BLACK, size_for_height(BLACK, 84), NUM, SHEAR)),
    ("F_HUGE_GLOW",   render(BLACK, size_for_height(BLACK, 84), NUM, SHEAR, blur=10, gain=1.3)),
    ("F_BIG",         render(BLACK, size_for_height(BLACK, 56), NUM, SHEAR)),
    ("F_BIG_GLOW",    render(BLACK, size_for_height(BLACK, 56), NUM, SHEAR, blur=8, gain=1.3)),
    ("F_WARN",        render(BLACK, size_for_height(BLACK, 46, "H"), TEXT, SHEAR)),
    ("F_WARN_GLOW",   render(BLACK, size_for_height(BLACK, 46, "H"), TEXT, SHEAR, blur=8, gain=1.3)),
    ("F_LABEL_L",     render(BLACK, size_for_height(BLACK, 32, "H"), TEXT, SHEAR)),
    ("F_LABEL_L_GLOW", render(BLACK, size_for_height(BLACK, 32, "H"), TEXT, SHEAR, blur=5, gain=1.3)),
    ("F_WORD",        render(BLACK, size_for_height(BLACK, 24, "H"), TEXT, SHEAR)),
    ("F_CAP",         render(BOLD, size_for_height(BOLD, 20, "H"), TEXT)),
    ("F_SMALL",       render(BOLD, size_for_height(BOLD, 15, "H"), TEXT)),
    ("F_TITLE",       render(BLACK, size_for_height(BLACK, 30, "H"), ASCII)),
    ("F_BODY",        render(BOLD, size_for_height(BOLD, 21, "H"), ASCII)),
    ("F_LOGO",        render(BLACK, badge_size(BLACK, 96, BADGE, 300), BADGE, SHEAR)),
    ("F_LOGO_GLOW",   render(BLACK, badge_size(BLACK, 96, BADGE, 300), BADGE, SHEAR, blur=12, gain=1.3)),
    ("F_MONO",        render(MONO, size_for_height(MONO, 40, "H"), MONO_SET)),
    ("F_MONO_S",      render(MONO, size_for_height(MONO, 20, "H"), MONO_SET)),
]
with open("src/fonts_gauge.h", "w") as f:
    f.write("// GENERATED by tools/gen_fonts_gauge.py — do not edit. 4-bit alpha, 2 px per byte, rows padded to a byte.\n#pragma once\n#include <Arduino.h>\n\n")
    f.write("struct Glyph { uint8_t ch; uint16_t w, h; int16_t xo, yo; uint16_t adv; uint32_t off; };\nstruct Font { const Glyph *g; uint8_t n; const uint8_t *data; };\n\n")
    total = 0
    for name, g in sets: total += emit(name, g, f)
print("fonts_gauge.h written, %d KB of glyph data" % (total // 1024))
for name, g in sets: print(name, [(x[0], x[1], x[2]) for x in g[:3]])
