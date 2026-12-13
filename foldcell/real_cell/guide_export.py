"""The assembly guide's file for the headset app: assembly.bin, pushed like scene.bin.

Everything the app draws comes from `build_guide.build()`: the step model, the placed meshes
(decimated by vertex clustering, `b601.lite_mesh`), and the text, laid out here into images with
Pillow so the app needs no font engine. The app only reads this file; when the manual changes,
re-export and push (`scripts/xr_assembly.py push`).

assembly.bin, little-endian, 4-byte aligned:
    b"FCAS", u32 version=3
    u32 nmesh;  per mesh: u32 nvert (3 per triangle), nvert x 6 f32 (position m, normal), cell frame
    u32 ntex;   per image: u32 nbytes, PNG or JPEG bytes, zero padding to 4
    u32 nstep;  per step:
        u32 where (0 table, 1 bench), i32 panel image, i32 picture image (-1: none)
        u32 ninst;  per instance: u32 mesh, 3 f32 at (m), 3 f32 explode (m), 3 f32 rgb,
                    u32 role (0 install, 1 target: already there, worked on, 2 the breadboard hole grid)
        u32 nhole;  per hole: 3 f32 position (m, top of the part at the hole), u32 kind (0 round, 1 slot), u32 flags (1: from FACTS)
        u32 ncheck; per touch-check: 3 f32 point (m), f32 tolerance (m), i32 label image
    u32 nreg;   per registration hole: 3 f32 point (m, board top), i32 label image
    f32 x of the boards' front edge (m), f32 hole pitch (m), u32 rows per board, u32 holes per row
        (row r, hole h of the left board is at (x - r * pitch, +h * pitch, 0); the right board -y)
    i32 step-list image, u32 nrow, nrow x 2 f32 (top, bottom of each step's row, 0..1 down the image)
    i32 font image: ASCII 32..127 in 16 x 6 cells of a monospace font, for numbers the app writes itself
    per step: u32 bytes, its title in UTF-8, zero padding to 4 (for the options menu)
    u32 json bytes, the step model as JSON (for logs and tools; the app does not parse it)

Cell frame: the spec's (x forward, y left, z up, z = 0 on the breadboard tops), metres.
"""

from __future__ import annotations

import hashlib
import io
import json
import struct
import subprocess
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from . import b601
from . import build_guide as G
from . import layout as L

VERSION = 3
CELL = 0.002                      # m: clustering grid for printed parts and boxes
CELL_COARSE = {"arm": 0.004, "psu_slider": 0.004, "psu_front": 0.003, "psu_bolts": 0.003, "mast_foot": 0.003,
               "plate": 0.003, "sys_clamps": 0.003, "camera_bolts": 0.003}
HOLE_DOT_R = 0.0032               # m: drawn breadboard hole, 1/4-20 tap (spec: 1 in grid of 1/4-20)

FONT = "/System/Library/Fonts/HelveticaNeue.ttc"     # index 0 regular, 1 bold
MONO = "/System/Library/Fonts/Menlo.ttc"
PANEL_PX = (1400, 1000)           # px; the app draws it about 0.34 x 0.243 m
BG = (22, 25, 28, 235)
FG, DIM, RED, ACC, HEAD = (240, 242, 244, 255), (160, 168, 176, 255), (255, 110, 96, 255), (120, 200, 255, 255), (255, 214, 102, 255)


# ---------------------------------------------------------------- meshes
def _flat(v: np.ndarray, f: np.ndarray) -> np.ndarray:
    """(nvert, 6) float32: per-triangle positions with their face normal."""
    tri = v[f]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    out = np.concatenate([tri, np.repeat(n[:, None], 3, 1)], axis=2)
    return out.reshape(-1, 6).astype(np.float32)


def _box(lo, hi) -> tuple[np.ndarray, np.ndarray]:
    """A box's 8 corners (index bits: 4 = x, 2 = y, 1 = z, as headset_scene) and 12 triangles."""
    c = np.array([[(hi if i >> 2 & 1 else lo)[0], (hi if i >> 1 & 1 else lo)[1], (hi if i & 1 else lo)[2]] for i in range(8)])
    f = np.array([[0, 2, 3], [0, 3, 1], [4, 5, 7], [4, 7, 6], [0, 1, 5], [0, 5, 4],
                  [2, 6, 7], [2, 7, 3], [0, 4, 6], [0, 6, 2], [1, 3, 7], [1, 7, 5]])
    return c, f


def _boxes_mesh(boxes) -> np.ndarray:
    return np.concatenate([_flat(*_box(np.array(lo), np.array(hi))) for lo, hi in boxes])


def boards_mesh() -> np.ndarray:
    """The two breadboards (layout.BOARDS), split at the seam."""
    x, y, z = L.BOARDS["x"], L.BOARDS["y"], L.BOARDS["z"]
    return _boxes_mesh([((x[0], 0.0005, z[0]), (x[1], y[1], z[1])), ((x[0], y[0], z[0]), (x[1], -0.0005, z[1]))])


def grid_counts() -> tuple[int, int]:
    """Rows per board (front to back) and holes per row (out from the seam): a 1 in margin each side."""
    return int(round((L.BOARDS["x"][1] - L.BOARDS["x"][0]) / G.IN)) - 1, int(round(L.BOARDS["y"][1] / G.IN)) - 1


def board_holes_mesh(sides: int = 8) -> np.ndarray:
    """A dark disc on every breadboard hole, counted the manual's way (G.board_grid_hole)."""
    nx, ny = grid_counts()
    a = np.linspace(0, 2 * np.pi, sides, endpoint=False)
    ring = np.stack([np.cos(a), np.sin(a), np.zeros(sides)], 1) * HOLE_DOT_R
    tris = []
    for left in (True, False):
        for r in range(1, nx + 1):
            for h in range(1, ny + 1):
                c = G.board_grid_hole(r, h, left) + [0, 0, 0.0004]
                for k in range(sides):
                    tris.append([c, c + ring[k], c + ring[(k + 1) % sides]])
    tri = np.array(tris)
    n = np.broadcast_to([0, 0, 1.0], tri.shape)
    return np.concatenate([tri, n], 2).reshape(-1, 6).astype(np.float32)


def panel_mesh() -> np.ndarray:
    return _boxes_mesh([((L.PANEL_X[0], L.PANEL_Y[0], 0.0), (L.PANEL_X[1], L.PANEL_Y[1], L.SURFACE_Z))])


def part_mesh(name: str, side: str = "", src: Path = G.CAD_DIR) -> np.ndarray:
    """A viewer model in metres, decimated; `side` keeps the L (y > 0) or R half of a shared mesh."""
    cell = next((c for k, c in CELL_COARSE.items() if name.startswith(k)), CELL)
    v, f = b601.lite_mesh(str(src / G.MODELS / f"{name}.stl"), cell * 1000)
    v = v.astype(np.float64) / 1000
    if side:
        cy = v[f][:, :, 1].mean(1)
        f = f[cy > 0] if side == "L" else f[cy < 0]
    return _flat(v, f)


def srgb_to_linear(rgb) -> list:
    """Display colours (the manual's palette) to linear: the app's swapchain is sRGB and encodes
    whatever the shader writes (passed through, colours wash out)."""
    c = np.asarray(rgb, float)
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4).tolist()


# ---------------------------------------------------------------- text into images
def _font(size: int, bold: bool = False):
    return ImageFont.truetype(FONT, size, index=1 if bold else 0)


def _wrap_runs(runs, width, size, draw):
    """Lay (text, bold) runs into lines no wider than `width`: [[(x, text, bold), ...], ...]."""
    lines, cur, x = [], [], 0.0
    space = draw.textlength(" ", font=_font(size))
    for text, bold in runs:
        f = _font(size, bold)
        for k, word in enumerate(text.split(" ")):
            if k > 0:
                x += space
            if not word:
                continue
            w = draw.textlength(word, font=f)
            if x + w > width and cur:
                lines.append(cur)
                cur, x = [], 0.0
            cur.append((x, word, bold))
            x += w
    if cur:
        lines.append(cur)
    return lines


def _png(img: Image.Image) -> bytes:
    b = io.BytesIO()
    img.save(b, "PNG", optimize=True)
    return b.getvalue()


def _layout_step(step, nsteps, size, draw, W, H):
    """Draw commands for one step panel at font `size`; returns (commands, bottom y)."""
    cmds = []
    pad, gap = 36, 34
    y = pad
    cmds.append(("text", pad, y, f"STEP {step.index} OF {nsteps}" + ("   at the bench" if step.where == "bench" else ""),
                 _font(int(size * 0.8), True), ACC))
    y += int(size * 1.15)
    for line in _wrap_runs([(step.title, True)], W - 2 * pad, int(size * 1.35), draw):
        cmds.append(("runs", pad, y, line, int(size * 1.35), FG))
        y += int(size * 1.35 * 1.25)
    y += 10
    left_w = int(W * 0.30)
    lx, rx = pad, pad + left_w + gap
    rw = W - rx - pad
    # left column: you need, tools
    yl = y
    cmds.append(("text", lx, yl, "YOU NEED", _font(int(size * 0.8), True), HEAD))
    yl += int(size * 1.2)
    for item in step.need:
        lines = _wrap_runs(G.runs(item), left_w - 22, size, draw)
        for k, line in enumerate(lines):
            if k == 0:
                cmds.append(("text", lx, yl, "•", _font(size), DIM))
            cmds.append(("runs", lx + 22, yl, line, size, FG))
            yl += int(size * 1.22)
        yl += 4
    # right column: do this, warnings, notes
    yr = y
    cmds.append(("text", rx, yr, "DO THIS", _font(int(size * 0.8), True), HEAD))
    yr += int(size * 1.2)
    for k, a in enumerate(step.actions, 1):
        col = RED if a.warning else FG
        mark = f"{k}." if not a.check else f"{k}.✓"
        lines = _wrap_runs(G.runs(a.html), rw - 58, size, draw)
        cmds.append(("text", rx, yr, mark, _font(size, True), ACC if a.check and not a.warning else col))
        for line in lines:
            cmds.append(("runs", rx + 58, yr, line, size, col))
            yr += int(size * 1.22)
        yr += 6
    for w in [x for x in step.warnings if x not in [a.text for a in step.actions]]:
        for line in _wrap_runs([("⚠ " + w, True)], rw, size, draw):
            cmds.append(("runs", rx, yr, line, size, RED))
            yr += int(size * 1.22)
        yr += 6
    for n in step.notes:
        for line in _wrap_runs([(n, False)], rw, int(size * 0.9), draw):
            cmds.append(("runs", rx, yr, line, int(size * 0.9), DIM))
            yr += int(size * 0.9 * 1.22)
        yr += 6
    return cmds, max(yl, yr) + pad


def _draw(cmds, img):
    d = ImageDraw.Draw(img)
    for c in cmds:
        if c[0] == "box":
            _, x, y, b, col = c
            d.rectangle((x, y, x + b, y + b), outline=col, width=3)
        elif c[0] == "text":
            _, x, y, s, f, col = c
            d.text((x, y), s, font=f, fill=col)
        else:
            _, x, y, line, size, col = c
            for dx, word, bold in line:
                d.text((x + dx, y), word, font=_font(size, bold), fill=col)


def step_panel(step, nsteps: int) -> Image.Image:
    """One step's panel: the largest font (34 px down to 18) at which everything fits."""
    W, H = PANEL_PX
    img = Image.new("RGBA", (W, H), BG)
    d = ImageDraw.Draw(img)
    for size in range(34, 17, -1):
        cmds, bottom = _layout_step(step, nsteps, size, d, W, H)
        if bottom <= H - 48:                          # the footer line
            break
    footer = "A next    B back    right stick: step list    trigger: touch-check    boxed = a check"
    cmds.append(("text", 36, H - 40, footer, _font(20), DIM))
    _draw(cmds, img)
    return img


def text_image(lines: list[tuple[str, tuple, bool]], width: int = 1000, size: int = 34) -> Image.Image:
    """A small label: lines of (text, colour, bold), wrapped."""
    probe = ImageDraw.Draw(Image.new("RGBA", (8, 8)))
    laid = []
    for text, col, bold in lines:
        for line in _wrap_runs([(text, bold)], width - 48, size, probe):
            laid.append((line, col))
    H = 24 * 2 + int(size * 1.25) * len(laid)
    img = Image.new("RGBA", (width, H), BG)
    y = 24
    cmds = []
    for line, col in laid:
        cmds.append(("runs", 24, y, line, size, col))
        y += int(size * 1.25)
    _draw(cmds, img)
    return img


def step_list(steps) -> tuple[Image.Image, list[tuple[float, float]]]:
    W, size = 1000, 30
    row = int(size * 1.5)
    H = 70 + row * len(steps) + 24
    img = Image.new("RGBA", (W, H), BG)
    d = ImageDraw.Draw(img)
    d.text((28, 20), "ASSEMBLY STEPS", font=_font(26, True), fill=HEAD)
    rows = []
    for k, s in enumerate(steps):
        y = 70 + k * row
        d.text((28, y + 6), f"{s.index:2d}", font=_font(size, True), fill=ACC)
        d.text((86, y + 6), s.title + ("  (bench)" if s.where == "bench" else ""), font=_font(size), fill=FG)
        rows.append((y / H, (y + row) / H))
    return img, rows


def font_atlas(cell=(32, 56)) -> Image.Image:
    """ASCII 32..127, 16 x 6 cells, white on transparent, for text the app composes at run time."""
    f = ImageFont.truetype(MONO, 44)
    img = Image.new("RGBA", (16 * cell[0], 6 * cell[1]), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    for c in range(32, 128):
        i = c - 32
        d.text(((i % 16) * cell[0] + 2, (i // 16) * cell[1] + 2), chr(c) if c < 127 else "█", font=f, fill=(255, 255, 255, 255))
    return img


def _ordinal(n: int) -> str:
    return f"{n}{'th' if 10 <= n % 100 <= 20 else {1: 'st', 2: 'nd', 3: 'rd'}.get(n % 10, 'th')}"


def registration_label(r: dict) -> Image.Image:
    return text_image([(f"Hole {r['label']}", HEAD, True),
                       (f"{r['board']} board, {_ordinal(r['rows_from_front'])} row from the front edge, "
                        f"{_ordinal(r['holes_from_seam'])} hole out from the seam", FG, False),
                       ("Seat the right controller's handle end in it. Hold the trigger and slowly tilt the "
                        "controller around, about 20 degrees each way, then let go.", DIM, False)], 900, 32)


# ---------------------------------------------------------------- the file
def _git_rev(path: Path) -> str:
    try:
        return subprocess.run(["git", "-C", str(path), "rev-parse", "HEAD"], capture_output=True, text=True,
                              check=True).stdout.strip()
    except Exception:
        return "unknown"


def export(path: Path, src: Path = G.CAD_DIR) -> dict:
    """Write assembly.bin; returns a summary (counts, bytes, sha256, the sources' git revision)."""
    g = G.build(src)
    meshes: list[np.ndarray] = []
    mesh_ix: dict = {}

    def mesh(key, make):
        if key not in mesh_ix:
            mesh_ix[key] = len(meshes)
            meshes.append(make())
        return mesh_ix[key]

    images: list[bytes] = []

    def image(data: bytes) -> int:
        images.append(data)
        return len(images) - 1

    out = bytearray()
    steps_bin = bytearray()
    for s in g.steps:
        panel = image(_png(step_panel(s, len(g.steps))))
        pic = -1
        if s.pictures:
            p = src / G.IMG / f"{s.pictures[0]}.jpg"
            if p.exists():
                im = Image.open(p).convert("RGB")
                im.thumbnail((1200, 1200))
                b = io.BytesIO()
                im.save(b, "JPEG", quality=85)
                pic = image(b.getvalue())
        insts = []
        for p in s.parts:
            role = 0 if p.role == "install" else 1
            if p.name == "boards":
                insts.append((mesh("boards", boards_mesh), p, p.color, role))
                insts.append((mesh("board_holes", board_holes_mesh), p, [0.12, 0.13, 0.14], 2))
            elif p.name == "panel":
                insts.append((mesh("panel", panel_mesh), p, p.color, role))
            else:
                insts.append((mesh((p.name, p.side), lambda p=p: part_mesh(p.name, p.side, src)), p, p.color, role))
        steps_bin += struct.pack("<Iii", 0 if s.where == "table" else 1, panel, pic)
        steps_bin += struct.pack("<I", len(insts))
        for m, p, rgb, role in insts:
            steps_bin += struct.pack("<I3f3f3fI", m, *p.at, *p.explode, *srgb_to_linear(rgb), role)
        holes = []
        for f in s.fasteners:
            if f.kind == "screw" and f.into == "board":
                for h in f.holes:
                    kind = next((hh[3] for p in s.parts for hh in p.holes if hh[:3] == h), "round")
                    holes.append((h, 1 if kind == "slot" else 0, 1 if f.from_facts else 0))
        steps_bin += struct.pack("<I", len(holes))
        for h, kind, flags in holes:
            steps_bin += struct.pack("<3fII", *h, kind, flags)
        touch = [c for c in s.checks if c.kind == "touch"]
        steps_bin += struct.pack("<I", len(touch))
        for c in touch:
            lab = image(_png(text_image([("Touch-check", HEAD, True), (c.text, FG, False),
                                         ("Hold the trigger and tilt the controller around in the hole.", DIM, False)],
                                        900, 32)))
            steps_bin += struct.pack("<3ffi", *c.point, c.tol, lab)

    reg_bin = struct.pack("<I", len(g.registration))
    for r in g.registration:
        reg_bin += struct.pack("<3fi", *r["point"], image(_png(registration_label(r))))
    nrows, nholes = grid_counts()
    reg_bin += struct.pack("<2f2I", L.BOARDS["x"][1], G.IN, nrows, nholes)
    lst, rows = step_list(g.steps)
    list_bin = struct.pack("<iI", image(_png(lst)), len(rows)) + b"".join(struct.pack("<2f", *r) for r in rows)
    font_bin = struct.pack("<i", image(_png(font_atlas())))
    for s in g.steps:
        t = f"{s.index}. {s.title}".encode()
        font_bin += struct.pack("<I", len(t)) + t + b"\0" * (-len(t) % 4)
    summary = dict(version=VERSION, steps=len(g.steps), meshes=len(meshes),
                   triangles=int(sum(len(m) for m in meshes) // 3), images=len(images),
                   source_rev=_git_rev(src), manual_gaps=g.manual_gaps)
    doc = json.dumps(dict(summary=summary, guide=g.to_dict()), default=float).encode()

    out += b"FCAS" + struct.pack("<II", VERSION, len(meshes))
    for m in meshes:
        out += struct.pack("<I", len(m)) + np.ascontiguousarray(m, "<f4").tobytes()
    out += struct.pack("<I", len(images))
    for b in images:
        out += struct.pack("<I", len(b)) + b + b"\0" * (-len(b) % 4)
    out += struct.pack("<I", len(g.steps)) + steps_bin + reg_bin + list_bin + font_bin
    out += struct.pack("<I", len(doc)) + doc + b"\0" * (-len(doc) % 4)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(bytes(out))
    summary.update(bytes=len(out), sha256=hashlib.sha256(out).hexdigest())
    return summary


def read(path: Path) -> dict:
    """Parse assembly.bin back (the app's reader, in Python): for tests and tools."""
    b = Path(path).read_bytes()
    o = 0

    def u(fmt):
        nonlocal o
        v = struct.unpack_from("<" + fmt, b, o)
        o += struct.calcsize("<" + fmt)
        return v

    assert b[:4] == b"FCAS"
    o = 4
    ver, nmesh = u("II")
    meshes = []
    for _ in range(nmesh):
        (nv,) = u("I")
        meshes.append(np.frombuffer(b, "<f4", nv * 6, o).reshape(nv, 6))
        o += nv * 24
    (nimg,) = u("I")
    images = []
    for _ in range(nimg):
        (n,) = u("I")
        images.append(b[o:o + n])
        o += n + (-n % 4)
    (nstep,) = u("I")
    steps = []
    for _ in range(nstep):
        where, panel, pic = u("Iii")
        (ni,) = u("I")
        insts = [dict(mesh=v[0], at=v[1:4], explode=v[4:7], rgb=v[7:10], role=v[10]) for v in (u("I3f3f3fI") for _ in range(ni))]
        (nh,) = u("I")
        holes = [dict(p=v[0:3], kind=v[3], flags=v[4]) for v in (u("3fII") for _ in range(nh))]
        (nc,) = u("I")
        checks = [dict(p=v[0:3], tol=v[3], label=v[4]) for v in (u("3ffi") for _ in range(nc))]
        steps.append(dict(where=where, panel=panel, picture=pic, insts=insts, holes=holes, checks=checks))
    (nreg,) = u("I")
    reg = [dict(p=v[0:3], label=v[3]) for v in (u("3fi") for _ in range(nreg))]
    grid = dict(zip(("front", "pitch", "rows", "holes"), u("2f2I")))
    lst, nrow = u("iI")
    rows = [u("2f") for _ in range(nrow)]
    (font,) = u("i")
    titles = []
    for _ in range(nstep):
        (n,) = u("I")
        titles.append(b[o:o + n].decode())
        o += n + (-n % 4)
    (nj,) = u("I")
    doc = json.loads(b[o:o + nj])
    o += nj + (-nj % 4)
    assert o == len(b), (o, len(b))
    return dict(version=ver, meshes=meshes, images=images, steps=steps, registration=reg, grid=grid, step_list=lst, rows=rows,
                font=font, titles=titles, doc=doc)
