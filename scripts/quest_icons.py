"""The Quest app's icons, drawn procedurally: the launcher icon (two arms over a folded cloth) and a
small atlas of options-menu icons. Original artwork, made only from the shapes below.

Each icon is one list of shapes, written twice from the same list: as an SVG (the committed source,
quest_app/icons/) and rasterised with Pillow at 4x and downsampled (no SVG renderer needed):
    quest_app/app/src/main/res/mipmap-*/ic_launcher.png, ic_launcher_round.png
    quest_app/app/src/main/cpp/menu_icons.h   (coverage atlas, kIconSize px a side, white on clear)

    uv run python scripts/quest_icons.py
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[1]
APP = ROOT / "quest_app"
SVG_DIR = APP / "icons"
RES = APP / "app/src/main/res"
HEADER = APP / "app/src/main/cpp/menu_icons.h"
MIPMAPS = {"mdpi": 48, "hdpi": 72, "xhdpi": 96, "xxhdpi": 144, "xxxhdpi": 192}
ICON_PX = 40         # menu icon size in the atlas
SS = 4               # supersampling

# shapes, in a 100 x 100 box:  ("rect", x, y, w, h, r, fill) ("poly", [(x, y)...], fill)
# ("circle", cx, cy, r, fill) ("line", [(x, y)...], width, colour) round caps and joins
# ("arc", cx, cy, r, deg0, deg1, width, colour) clockwise from +x, y down


def launcher() -> list:
    bg, cloth, fold, arm, joint, grip = "#1d2733", "#5fa8d3", "#3a7aa8", "#f2c230", "#2b2f36", "#d9dde2"
    s = [("rect", 0, 0, 100, 100, 22, bg),
         ("poly", [(22, 84), (78, 84), (78, 62), (22, 62)], cloth),          # the towel, lying flat
         ("poly", [(22, 62), (78, 62), (50, 46)], fold),                     # its far half folded over
         ("poly", [(22, 62), (50, 46), (50, 50), (26, 63)], "#7cbde0")]       # the crease's light edge
    for sx in (1, -1):                                                        # left arm, then its mirror
        X = (lambda x: x) if sx == 1 else (lambda x: 100 - x)
        s += [("rect", X(16) - (8 if sx == 1 else 8), 78, 16, 8, 2, joint),  # base
              ("line", [(X(16), 80), (X(16), 46), (X(36), 24), (X(44), 40)], 7.5, arm),
              ("circle", X(16), 46, 4.2, joint), ("circle", X(36), 24, 4.2, joint),
              ("line", [(X(41), 41), (X(40), 49)], 2.6, grip), ("line", [(X(47), 39), (X(49), 47)], 2.6, grip)]
    return s


def menu_icons() -> dict:
    w = "#ffffff"
    cam = [("rect", 12, 30, 76, 50, 8, w), ("rect", 34, 20, 32, 14, 4, w), ("circle", 50, 55, 17, "#000000"),
           ("circle", 50, 55, 10, w)]
    return {
        "camera": cam,
        "views": cam,
        "layout": [("rect", 10, 18, 36, 28, 4, w), ("rect", 54, 18, 36, 28, 4, w), ("rect", 10, 54, 80, 28, 4, w)],
        "size": [("line", [(18, 82), (82, 18)], 8, w), ("line", [(52, 18), (82, 18), (82, 48)], 8, w),
                 ("line", [(18, 52), (18, 82), (48, 82)], 8, w)],
        "distance": [("line", [(14, 50), (86, 50)], 8, w), ("line", [(30, 34), (14, 50), (30, 66)], 8, w),
                     ("line", [(70, 34), (86, 50), (70, 66)], 8, w)],
        "crop": [("line", [(28, 10), (28, 72), (90, 72)], 9, w), ("line", [(10, 28), (72, 28), (72, 90)], 9, w)],
        "source": [("rect", 10, 22, 50, 36, 5, w), ("rect", 28, 62, 14, 8, 0, w), ("rect", 18, 70, 34, 6, 2, w),
                   ("arc", 66, 54, 14, -60, 60, 6, w), ("arc", 66, 54, 26, -60, 60, 6, w)],
        "place": [("circle", 50, 50, 30, w), ("circle", 50, 50, 22, "#000000"), ("circle", 50, 50, 8, w),
                  ("line", [(50, 6), (50, 22)], 7, w), ("line", [(50, 78), (50, 94)], 7, w),
                  ("line", [(6, 50), (22, 50)], 7, w), ("line", [(78, 50), (94, 50)], 7, w)],
        "parts": [("poly", [(50, 14), (90, 34), (50, 54), (10, 34)], w),
                  ("line", [(14, 50), (50, 68), (86, 50)], 7, w), ("line", [(14, 66), (50, 84), (86, 66)], 7, w)],
        "replace": [("poly", [(50, 12), (78, 30), (78, 64), (50, 82), (22, 64), (22, 30)], w),
                    ("poly", [(50, 26), (66, 36), (66, 58), (50, 68), (34, 58), (34, 36)], "#000000"),
                    ("circle", 50, 47, 7, w)],
        "reset": [("arc", 50, 52, 30, -140, 160, 9, w), ("poly", [(14, 18), (36, 22), (20, 40)], w)],
        "home": [("poly", [(50, 12), (90, 46), (80, 46), (80, 86), (20, 86), (20, 46), (10, 46)], w),
                 ("rect", 42, 60, 16, 26, 2, "#000000")],
        "assembly": [("line", [(24, 76), (58, 42)], 12, w), ("circle", 66, 34, 20, w), ("circle", 72, 28, 9, "#000000"),
                     ("rect", 62, 10, 26, 12, 0, "#000000")],
        "close": [("line", [(24, 24), (76, 76)], 10, w), ("line", [(76, 24), (24, 76)], 10, w)],
        "back": [("line", [(60, 18), (30, 50), (60, 82)], 10, w)],
    }


# ---- one shape list -> SVG and raster -------------------------------------------------------------------
def svg(shapes, size=100, clip_circle=False) -> str:
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 100 100" width="{size}" height="{size}">']
    if clip_circle:
        out.append('<clipPath id="c"><circle cx="50" cy="50" r="50"/></clipPath><g clip-path="url(#c)">')
    for sh in shapes:
        k = sh[0]
        if k == "rect":
            _, x, y, w, h, r, f = sh
            out.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{r}" fill="{f}"/>')
        elif k == "poly":
            out.append(f'<polygon points="{" ".join(f"{x},{y}" for x, y in sh[1])}" fill="{sh[2]}"/>')
        elif k == "circle":
            out.append(f'<circle cx="{sh[1]}" cy="{sh[2]}" r="{sh[3]}" fill="{sh[4]}"/>')
        elif k == "line":
            out.append(f'<polyline points="{" ".join(f"{x},{y}" for x, y in sh[1])}" fill="none" stroke="{sh[3]}" '
                       f'stroke-width="{sh[2]}" stroke-linecap="round" stroke-linejoin="round"/>')
        elif k == "arc":
            _, cx, cy, r, a0, a1, wdt, c = sh
            p0 = (cx + r * math.cos(math.radians(a0)), cy + r * math.sin(math.radians(a0)))
            p1 = (cx + r * math.cos(math.radians(a1)), cy + r * math.sin(math.radians(a1)))
            large = 1 if (a1 - a0) % 360 > 180 else 0
            out.append(f'<path d="M{p0[0]:.2f},{p0[1]:.2f} A{r},{r} 0 {large} 1 {p1[0]:.2f},{p1[1]:.2f}" fill="none" '
                       f'stroke="{c}" stroke-width="{wdt}" stroke-linecap="round"/>')
    if clip_circle:
        out.append("</g>")
    return "\n".join(out + ["</svg>"]) + "\n"


def raster(shapes, px: int, clip_circle=False) -> Image.Image:
    n = px * SS
    s = n / 100
    img = Image.new("RGBA", (n, n), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    for sh in shapes:
        k = sh[0]
        if k == "rect":
            _, x, y, w, h, r, f = sh
            d.rounded_rectangle([x * s, y * s, (x + w) * s, (y + h) * s], radius=r * s, fill=f)
        elif k == "poly":
            d.polygon([(x * s, y * s) for x, y in sh[1]], fill=sh[2])
        elif k == "circle":
            _, cx, cy, r, f = sh
            d.ellipse([(cx - r) * s, (cy - r) * s, (cx + r) * s, (cy + r) * s], fill=f)
        elif k == "line":
            pts = [(x * s, y * s) for x, y in sh[1]]
            wd = sh[2] * s
            d.line(pts, fill=sh[3], width=int(round(wd)), joint="curve")
            for x, y in (pts[0], pts[-1]):
                d.ellipse([x - wd / 2, y - wd / 2, x + wd / 2, y + wd / 2], fill=sh[3])
        elif k == "arc":
            _, cx, cy, r, a0, a1, wd, c = sh
            hw = wd / 2
            d.arc([(cx - r - hw) * s, (cy - r - hw) * s, (cx + r + hw) * s, (cy + r + hw) * s], a0, a1, fill=c,
                  width=int(round(wd * s)))
            for a in (a0, a1):
                x, y = (cx + r * math.cos(math.radians(a))) * s, (cy + r * math.sin(math.radians(a))) * s
                d.ellipse([x - hw * s, y - hw * s, x + hw * s, y + hw * s], fill=c)
    if clip_circle:
        mask = Image.new("L", (n, n), 0)
        ImageDraw.Draw(mask).ellipse([0, 0, n - 1, n - 1], fill=255)
        img.putalpha(Image.fromarray(np.minimum(np.asarray(img.getchannel("A")), np.asarray(mask))))
    return img.resize((px, px), Image.LANCZOS)


def coverage(shapes, px) -> np.ndarray:
    """Menu icons: white shapes, black "holes" cut back out; returns coverage 0..255."""
    img = raster(shapes, px)
    a = np.asarray(img, np.float32)
    lum = a[..., :3].mean(-1) / 255
    return np.clip(a[..., 3] * lum, 0, 255).astype(np.uint8)


def main():
    SVG_DIR.mkdir(parents=True, exist_ok=True)
    (SVG_DIR / "menu").mkdir(exist_ok=True)
    L = launcher()
    (SVG_DIR / "launcher.svg").write_text(svg(L, 512))
    (SVG_DIR / "launcher_round.svg").write_text(svg(L, 512, clip_circle=True))
    for dpi, px in MIPMAPS.items():
        d = RES / f"mipmap-{dpi}"
        d.mkdir(parents=True, exist_ok=True)
        raster(L, px).save(d / "ic_launcher.png", optimize=True)
        raster(L, px, clip_circle=True).save(d / "ic_launcher_round.png", optimize=True)
    raster(L, 512).save(SVG_DIR / "launcher_512.png", optimize=True)
    icons = menu_icons()
    names = list(icons)
    tiles = []
    for nm in names:
        (SVG_DIR / "menu" / f"{nm}.svg").write_text(svg(icons[nm], 100))
        tiles.append(coverage(icons[nm], ICON_PX))
    atlas = np.hstack(tiles)
    Image.fromarray(atlas).save(SVG_DIR / "menu_atlas.png", optimize=True)
    rows = [", ".join(str(int(v)) for v in atlas.ravel()[i:i + 40]) for i in range(0, atlas.size, 40)]
    HEADER.write_text(
        "// Generated by scripts/quest_icons.py from the shapes in that script (sources: quest_app/icons/menu/*.svg).\n"
        "// Do not edit.\n#pragma once\n#include <cstdint>\n\n"
        f"static const int kIconPx = {ICON_PX}, kIconCount = {len(names)};\n"
        f"static const char* const kIconNames[{len(names)}] = {{{', '.join(f'"{n}"' for n in names)}}};\n"
        f"// coverage, {len(names)} icons side by side: row y of icon i starts at y * kIconPx * kIconCount + i * kIconPx\n"
        f"static const uint8_t kIconAtlas[{atlas.size}] = {{\n" + ",\n".join(rows) + "\n};\n")
    print(f"launcher: {len(MIPMAPS)} mipmaps + round; menu: {len(names)} icons -> {HEADER.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
