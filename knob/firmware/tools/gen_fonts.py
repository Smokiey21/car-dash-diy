#!/usr/bin/env python3
"""Pre-render the knob's fonts to 4-bit alpha maps (src/fonts.h). Run from firmware/: python3 tools/gen_fonts.py
Fonts come from Car Home's res/font so the knob matches the head unit."""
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

def render(path, px, chars, shear=0.0, blur=0, gain=1.0, xscale=1.0):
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
        if xscale != 1.0:                                           # condensed: squeeze horizontally about the pen origin
            im = im.resize((max(1, int(round(W * xscale))), H), Image.LANCZOS); ox = int(round(ox * xscale))
        if blur:
            im = im.filter(ImageFilter.GaussianBlur(blur))
            if gain != 1.0: im = im.point(lambda v: min(255, int(v * gain)))
        bb = im.point(lambda v: 255 if v >= 9 else 0).getbbox()
        adv = int(round(font.getlength(ch) * xscale))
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
        f.write("  {%d, %d, %d, %d, %d, %d, %d},  // '%s'\n" % (ord(ch), w, h, xo, yo, adv, off, {"\\": "bs", "\u00b0": "deg"}.get(ch, ch)))
        off += len(data)
    f.write("};\nstatic const Font %s = {%s_GLYPHS, %d, %s_DATA};\n\n" % (name, name, len(glyphs), name))
    return len(blob)

SHEAR = math.tan(math.radians(10))
GEAR_CHARS = "N123456-R"
EXTRA = "/=:\u00b0"
sets = [
    ("F_GEAR",      render(BLACK, size_for_height(BLACK, 128), GEAR_CHARS, SHEAR)),
    ("F_GEAR_GLOW", render(BLACK, size_for_height(BLACK, 128), GEAR_CHARS, SHEAR, blur=9, gain=1.3)),
    ("F_SPEED",     render(BLACK, size_for_height(BLACK, 62), "0123456789.-", SHEAR)),
    ("F_NUM",       render(BLACK, size_for_height(BLACK, 104), "0123456789.-", SHEAR)),
    ("F_NUM_GLOW",  render(BLACK, size_for_height(BLACK, 104), "0123456789.-", SHEAR, blur=8, gain=1.3)),
    ("F_MED",       render(BLACK, size_for_height(BLACK, 52), GEAR_CHARS)),
    ("F_LOGO",      render(BLACK, badge_size(BLACK, 130, BADGE, 340), BADGE, SHEAR)),
    ("F_LOGO_GLOW", render(BLACK, badge_size(BLACK, 130, BADGE, 340), BADGE, SHEAR, blur=14, gain=1.3)),
    # 3.0.3.0: '/', '=', ':' and the degree sign (stored as byte 0xB0; main.cpp maps UTF-8 "\u00b0" to it) APPENDED, so every
    # existing glyph keeps its bytes and offset. F_LABEL_L (new) = the same Archivo Bold with ~24 px capitals (~2.3 mm on the
    # 1.75" panel) for text that matters while driving: toasts, warning titles, rev-match, nav unit + street. Condensed to 84 %
    # width: full-width Archivo at that size is too wide for the chord near the bottom of the round screen.
    ("F_LABEL",     render(BOLD, 20, " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.-" + EXTRA)),
    ("F_MONO",      render(MONO, 30, " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.-g" + EXTRA)),
    ("F_LABEL_L",   render(BOLD, size_for_height(BOLD, 24, "H"), " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.-" + EXTRA, xscale=0.84)),
]
with open("src/fonts.h", "w") as f:
    f.write("// GENERATED by tools/gen_fonts.py — do not edit. 4-bit alpha, 2 px per byte, rows padded to a byte.\n#pragma once\n#include <Arduino.h>\n\n")
    f.write("struct Glyph { uint8_t ch; uint16_t w, h; int16_t xo, yo; uint16_t adv; uint32_t off; };\nstruct Font { const Glyph *g; uint8_t n; const uint8_t *data; };\n\n")
    total = 0
    for name, g in sets: total += emit(name, g, f)
print("fonts.h written, %d KB of glyph data" % (total // 1024))
for name, g in sets: print(name, "%d glyphs, %d bytes, cap H = %s px" % (len(g), sum(len(x[6]) for x in g), [x[2] for x in g if x[0] == "H"]))
