"""The real cell's assembly manual as a structured step model, for the in-headset guide.

Generated, never hand-copied, from the CAD folder (`cad/parts/`, `CAD_DIR`; override with
$FOLDCELL_CAD_DIR). Nothing in this file restates a number from there:

- `manual_text.py`: the words. `ST` = (title, picture ids, what you need, steps, notes); a note or
  step starting with "!" is a warning. `FACTS` and the "Tools:" line. Read with `ast`, not run
  (the file writes the HTML page when executed).
- `make_manual.py`: one entry per picture (`SH`): what is new in it, what is already there, and
  where it is drawn. Loaded with runpy (its draw() only runs under __main__). The "all" picture
  holds every part at its final place; a step picture draws a part at an `at` offset from that
  (lifted to show where it goes), which becomes the part's `explode` vector here. A picture whose
  new parts are all `part=1` meshes (print layout, the plate on the arm) is a BENCH picture: it
  happens off the table and places nothing.
- `viewer/models/*.stl` (built by the CAD scripts, see cad/README.md): every part placed in the world frame, mm (only `plate.stl` is centred and
  placed by `at`). The board screw holes are found in these meshes by slicing (`board_holes`),
  never typed: 7 mm or 6.8 mm through-holes, round or slotted, inside the part's outline.
- `layout` (this repo, from the same spec) for the two breadboards and the folding panel.

Frame: the spec's. x forward from the line through both arm bases, y left, z up, z = 0 on the
breadboard tops, y = 0 on their seam. The model is in METRES; mm only where a name says so.

What the manual does not say, the model does not invent: a step's fasteners are parsed from its
"you need" list; where its holes need more board screws than that list names, the extra ones come
from FACTS ("Screws into the boards") and are flagged `from_facts`, which is a gap in the manual
to close in the manual, not something to paper over.
"""

from __future__ import annotations

import ast
import hashlib
import html
import os
import re
import runpy
from dataclasses import asdict, dataclass, field
from functools import lru_cache
from pathlib import Path

import numpy as np

from . import b601
from . import layout as L

ROOT = Path(__file__).resolve().parents[2]
CAD_DIR = Path(os.environ.get("FOLDCELL_CAD_DIR", ROOT / "cad" / "parts"))
MODELS = "viewer/models"
PARTS = "viewer/manual/parts"
IMG = "viewer/manual/img"

IN = 0.0254                       # m: the breadboards' hole pitch, 1 in (spec section 5)
BOARD_HOLE_D = (6.5, 7.5)         # mm: what counts as a board screw hole (the CAD draws 6.8 and 7.0; 1/4-20 is 6.35)
SLOT_MAX = 11.0                   # mm: a slotted hole's long side (6.8 + 2 x 1.5 in the CAD)
SLICE_Z = (3.0, 10.0)             # mm: a board hole must be open at both heights (below every land, above the board)
PROCEDURAL = {"boards", "panel", "towel", "m4x75", "cyl"}
TOOL_WORDS = re.compile(r"hex key|screwdriver|crimp tool|multimeter|tape measure|stripper|wrench")
CHECK_WORDS = re.compile(r"^(Check|Turn the base by hand|Open and close|Measure|Press the stop)|\bshould\b|\bmust\b|\btug\b",
                         re.I)
TOUCH_TOL = 0.003                 # m: horizontal error a touch-check accepts (E: about the registration's own error)


# ---------------------------------------------------------------- sources
def sources(src: Path = CAD_DIR) -> dict:
    """Every file the model is generated from, with its SHA-256: the export records these."""
    files = ["manual_text.py", "make_manual.py", "viewer/system.json", "viewer/params.json"]
    files += sorted(str(p.relative_to(src)) for p in (src / MODELS).glob("*.stl"))
    files += sorted(str(p.relative_to(src)) for p in (src / IMG).glob("*.jpg"))
    return {f: hashlib.sha256((src / f).read_bytes()).hexdigest() for f in files}


def read_manual(src: Path = CAD_DIR) -> tuple[list, list, str]:
    """(ST, FACTS, tools line) from manual_text.py, without running it."""
    text = (src / "manual_text.py").read_text()
    got = {}
    for node in ast.parse(text).body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            if node.targets[0].id in ("ST", "FACTS"):
                got[node.targets[0].id] = ast.literal_eval(node.value)
    m = re.search(r"<p>Tools: (.*?)</p>", text)
    return got["ST"], got["FACTS"], (m.group(1) if m else "")


@lru_cache(maxsize=2)
def read_globals(src: Path = CAD_DIR) -> dict:
    """make_manual.py's module globals (its draw() only runs under __main__)."""
    return runpy.run_path(str(src / "make_manual.py"), run_name="make_manual_import")


def read_shots(src: Path = CAD_DIR) -> tuple[dict, dict]:
    """(SH, P) from make_manual.py: the pictures and the part colours."""
    g = read_globals(src)
    return g["SH"], g["P"]


def plain(s: str) -> str:
    """Manual HTML to plain text."""
    return html.unescape(re.sub(r"<[^>]+>", "", s)).strip()


def runs(s: str) -> list[tuple[str, bool]]:
    """Manual HTML to (text, bold) runs, for the panel renderer. Links and code become plain text."""
    out, bold = [], False
    for tok in re.split(r"(<[^>]+>)", s):
        if not tok:
            continue
        if tok.startswith("<"):
            t = tok.lower()
            if t in ("<b>", "<strong>"):
                bold = True
            elif t in ("</b>", "</strong>"):
                bold = False
            continue
        out.append((html.unescape(tok), bold))
    return out


# ---------------------------------------------------------------- geometry
def _entries(lst) -> list[dict]:
    return [dict(n=e) if isinstance(e, str) else dict(e) for e in lst]


def is_bench(shot: dict) -> bool:
    """A picture of something done off the table: every new part is a loose print (`part=1`)."""
    new = [e for e in _entries(shot["new"]) if e["n"] not in PROCEDURAL]
    return bool(new) and all(e.get("part") for e in new)


@lru_cache(maxsize=256)
def mesh_mm(name: str, src: Path = CAD_DIR) -> tuple[np.ndarray, np.ndarray]:
    """A viewer model's (vertices mm, faces), in the world frame (plate: centred)."""
    return b601._stl(src / MODELS / f"{name}.stl")


def _slice_loops(v: np.ndarray, f: np.ndarray, z0: float) -> list[np.ndarray]:
    """Closed xy loops where the plane z = z0 cuts the mesh."""
    T = v[f]
    z = T[:, :, 2] - z0
    cross = (z.min(1) < 0) & (z.max(1) > 0)
    segs = []
    for t, zz in zip(T[cross], z[cross]):
        p = [t[a] + zz[a] / (zz[a] - zz[b]) * (t[b] - t[a]) for a, b in ((0, 1), (1, 2), (2, 0)) if (zz[a] < 0) != (zz[b] < 0)]
        if len(p) == 2:
            segs.append(p)
    if not segs:
        return []
    segs = np.array(segs)[:, :, :2]
    key = lambda p: (round(float(p[0]), 3), round(float(p[1]), 3))
    adj: dict = {}
    for i, (a, b) in enumerate(segs):
        adj.setdefault(key(a), []).append(i)
        adj.setdefault(key(b), []).append(i)
    used = np.zeros(len(segs), bool)
    loops = []
    for i in range(len(segs)):
        if used[i]:
            continue
        used[i] = True
        pts, cur = [segs[i][0], segs[i][1]], key(segs[i][1])
        while True:
            nxt = [j for j in adj.get(cur, []) if not used[j]]
            if not nxt:
                break
            j = nxt[0]
            used[j] = True
            a, b = segs[j]
            q = b if key(a) == cur else a
            pts.append(q)
            cur = key(q)
        loops.append(np.array(pts))
    return loops


def _holes_at(v, f, z0) -> list[tuple[np.ndarray, str]]:
    loops = _slice_loops(v, f, z0)
    boxes = [(l.min(0), l.max(0)) for l in loops]
    out = []
    for lo, hi in boxes:
        ext = np.sort(hi - lo)
        if not (BOARD_HOLE_D[0] < ext[0] < BOARD_HOLE_D[1] and ext[1] < SLOT_MAX):
            continue
        # a hole lies inside a bigger loop (the part's outline); a screw shank does not
        inside = any((lo2 < lo - 1).all() and (hi2 > hi + 1).all() for lo2, hi2 in boxes)
        if inside:
            out.append(((lo + hi) / 2, "slot" if ext[1] - ext[0] > 1.0 else "round"))
    return out


@lru_cache(maxsize=256)
def board_holes(name: str, src: Path = CAD_DIR) -> tuple[tuple[float, float, float, str], ...]:
    """Board screw holes of one viewer model (mm, its own placed frame): (x, y, z top, kind).

    A hole has to be open at both SLICE_Z heights, so blind pockets (the plate's table-side pockets
    for the arm's own screws) do not count. z is the highest point of the part within 12 mm of the
    hole, where the washer and screw head end up."""
    v, f = mesh_mm(name, src)
    if v[:, 2].min() > SLICE_Z[0] or v[:, 2].max() < SLICE_Z[1]:
        return ()
    lo_holes = _holes_at(v, f, SLICE_Z[0])
    hi_holes = _holes_at(v, f, SLICE_Z[1])
    out = []
    for c, kind in lo_holes:
        if any(np.linalg.norm(c - c2) < 0.5 for c2, _ in hi_holes):
            near = np.linalg.norm(v[:, :2] - c, axis=1) < 12
            out.append((float(c[0]), float(c[1]), float(v[near, 2].max()), kind))
    return tuple(sorted(out))


def board_grid_hole(rows_from_front: int, holes_from_seam: int, left: bool) -> np.ndarray:
    """A breadboard hole as the manual counts them ("10th hole out from the seam, 4th row from the
    back"): row k sits k pitches in from the board's edge. Metres, z = 0 (board top)."""
    x = L.BOARDS["x"][1] - rows_from_front * IN
    y = (1 if left else -1) * holes_from_seam * IN
    return np.array([x, y, 0.0])


# ---------------------------------------------------------------- model
@dataclass
class Fastener:
    text: str                      # the "you need" line, or the FACTS line it came from
    kind: str                      # "screw" | "washer" | "nut"
    thread: str | None             # "1/4-20", "M4", ...
    length_mm: float | None
    count: int | None
    into: str = "part"             # "board": into the breadboard holes listed in `holes`
    holes: list = field(default_factory=list)   # [x, y, z] m, cell frame
    from_facts: bool = False       # the manual's need list does not name these: a gap in the manual


@dataclass
class Part:
    name: str                      # viewer model name (mesh file stem), or "boards" / "panel"
    at: list                       # m, offset of the mesh from its file frame (plates), cell frame
    explode: list                  # m, where the step's picture draws it relative to its final place
    color: list                    # rgb 0..1, from make_manual's palette
    role: str = "install"          # "install": put in place in this step; "target": already there, worked on
    side: str = ""                 # "L" / "R": only that half of a mesh shared by both sides
    holes: list = field(default_factory=list)   # board holes [x, y, z, kind] m


@dataclass
class Action:
    text: str
    html: str
    warning: bool = False
    check: bool = False


@dataclass
class Check:
    kind: str                      # "manual": read and confirm; "touch": seat the controller in a hole
    text: str
    point: list | None = None      # m, cell frame (touch)
    tol: float | None = None       # m, horizontal (touch)
    part: str | None = None


@dataclass
class Step:
    index: int                     # 1-based, as the manual numbers them
    title: str
    pictures: list
    where: str                     # "table" | "bench"
    need: list
    tools: list
    fasteners: list
    parts: list
    actions: list
    notes: list                    # plain notes
    warnings: list                 # every "!" line, from steps and notes
    checks: list
    context: list = field(default_factory=list)   # names of parts already in place that the picture shows


@dataclass
class Guide:
    steps: list
    facts: list
    tools: str
    sources: dict
    registration: list             # [{"label", "point" m}] holes to touch when registering
    manual_gaps: list              # what the model had to fill in: gaps in the manual

    def to_dict(self) -> dict:
        return asdict(self)


_FAST = re.compile(r"^(?:(\d+)\s+)?(screws?|washers?|nuts?)?\s*(?:(1/4-20|M\d+(?:\.\d+)?)\s*(?:x\s*([\d/.]+)\s*(in|mm))?)?",
                   re.I)


def parse_fasteners(line: str) -> list[Fastener]:
    """One "you need" line to fasteners: "12 screws 1/4-20 x 3/4 in", "3 M5 x 30 mm screws, nuts and
    washers", "2 screws M4 x 12 mm with washers", "8 screws and washers". Not a fastener line: []."""
    s = line.strip()
    low = s.lower()
    if not re.search(r"\bscrews?\b|\bwashers?\b|\bnuts?\b", low) or re.search(r"screwdriver|terminal", low):
        return []
    m = re.match(r"^(\d+)\s+(.*)$", s)
    count = int(m.group(1)) if m else None
    rest = m.group(2) if m else s
    t = re.search(r"(1/4-20|M\d+(?:\.\d+)?)(?:\s*x\s*([\d/.]+)\s*(in|mm))?", rest)
    thread = t.group(1) if t else None
    length = None
    if t and t.group(2):
        num = t.group(2)
        val = float(num.split("/")[0]) / float(num.split("/")[1]) if "/" in num else float(num)
        length = val * 25.4 if t.group(3) == "in" else val
    out = []
    if re.search(r"\bscrews?\b", rest, re.I):
        out.append(Fastener(s, "screw", thread, length, count))
    if re.search(r"\bwashers?\b", rest, re.I):
        # "with washers" / "and washer" go one per screw; a bare "12 washers" line is its own count
        out.append(Fastener(s, "washer", None, None, count))
    if re.search(r"\bnuts?\b", rest, re.I):
        out.append(Fastener(s, "nut", thread, None, count))
    return out


def _mirror(name: str) -> str | None:
    for a, b in ((r"_L(\d?)$", r"_R\1"), (r"_R(\d?)$", r"_L\1"), (r"^wristL_", "wristR_"), (r"^wristR_", "wristL_"),
                 (r"^armL_", "armR_"), (r"^armR_", "armL_")):
        if re.search(a, name):
            return re.sub(a, b, name)
    return None


def _side_of_title(title: str) -> str:
    t = title.lower()
    return "L" if "left arm" in t else "R" if "right arm" in t else ""


def _rgb(c) -> list:
    if isinstance(c, str):
        c = c.strip()
        if c.startswith("#"):
            c = int(c[1:], 16)
        elif c.startswith("rgb("):
            r, g, b = (int(x) for x in c[4:-1].split(","))
            return [r / 255, g / 255, b / 255]
    c = int(c)
    return [(c >> 16 & 255) / 255, (c >> 8 & 255) / 255, (c & 255) / 255]


BOARD_RGB, PANEL_RGB = [0.76, 0.78, 0.80], [0.79, 0.60, 0.37]


def build(src: Path = CAD_DIR) -> Guide:
    ST, FACTS, tools_line = read_manual(src)
    SH, P = read_shots(src)
    have = {p.stem for p in (src / MODELS).glob("*.stl")}

    final: dict[str, list[np.ndarray]] = {}
    for e in _entries(SH["all"]["new"]):
        final.setdefault(e["n"], []).append(np.array(e.get("at", [0, 0, 0]), float))

    facts = dict(FACTS)
    board_fact = next((f"{k}: {v}" for k, v in FACTS if "board" in k.lower()), None)
    furniture = set(read_globals(src).get("TABLE", []))   # the room's own table: there before step 1
    placed: set = set()               # (name, at mm, side) already installed
    gaps: list[str] = []
    steps = []
    for i, (title, pics, need, do, notes) in enumerate(ST, 1):
        # "all" draws the finished cell: context for the last steps, it installs nothing
        table = [p for p in pics if p in SH and p != "all" and not is_bench(SH[p])]
        side = _side_of_title(title)
        words = set(re.findall(r"[a-z]+", " ".join(plain(x) for x in [title, *need, *do]).lower()))
        found: list[tuple[str, np.ndarray, np.ndarray, list, str]] = []   # name, final mm, at mm, rgb, side
        context = []
        for pid in table:
            sh = SH[pid]
            for e in _entries(sh["old"]):
                n = e["n"]
                context.append(n)
                # a part the picture shows as already there, never installed before and named in this
                # step's words (the lamp in "Camera pole", the laptop and stand in "USB cables"), goes in here
                token = re.sub(r"^(sys|psu)_", "", n).split("_")[0]
                if (n in final and n in have and n not in furniture and token not in ("screws", "bolts")
                        and not any(k[0] == n for k in placed) and token in words):
                    found.append((n, final[n][0], final[n][0], _rgb(P.get(n, {}).get("color", 0x8A949C)), ""))
            for e in _entries(sh["new"]):
                n = e["n"]
                if n.startswith("screws:") or n in ("towel", "m4x75", "cyl") or e.get("part"):
                    continue
                at = np.array(e.get("at", [0, 0, 0]), float)
                if n in ("boards", "panel"):
                    fin = np.zeros(3)
                elif n in final and n in have:
                    fin = min(final[n], key=lambda a: np.linalg.norm(a - at))
                else:
                    continue
                c = {"boards": BOARD_RGB, "panel": PANEL_RGB}.get(n) or _rgb(e.get("c") or P.get(n, {}).get("color", 0x8A949C))
                found.append((n, fin, at, c, ""))
        # a picture that shows one side of a pair stands for both, unless the step is about one side
        if not side:
            for n, fin, at, c, _ in list(found):
                m = _mirror(n)
                if m and m in have and m in final:
                    found.append((m, final[m][0], final[m][0] + (at - fin), c, ""))
        else:
            # meshes holding both sides' pieces (WAGOs, USB-CAN boards, fuses) keep this side's half
            for k, (n, fin, at, c, _) in enumerate(found):
                if n in have and _mirror(n) is None:
                    v, _f = mesh_mm(n, src)
                    if (v[:, 1] > 0).any() and (v[:, 1] < 0).any() and n.startswith("sys_"):
                        found[k] = (n, fin, at, c, side)
        parts: list[Part] = []
        seen = set()
        for n, fin, at, c, sd in found:
            key = (n, tuple(np.round(fin, 3)), sd)
            if key in seen:
                continue
            seen.add(key)
            halves = sd == "" and all((n, key[1], h) in placed for h in "LR")
            role = "target" if key in placed or halves else "install"
            parts.append(Part(n, (fin / 1000).tolist(), ((at - fin) / 1000).tolist(), c, role, sd))
        for p in parts:
            if p.role == "install":
                placed.add((p.name, tuple(np.round(np.array(p.at) * 1000, 3)), p.side))
        # board holes of the parts installed here
        for p in parts:
            if p.role != "install" or p.name in PROCEDURAL:
                continue
            for x, y, z, kind in board_holes(p.name, src):
                q = np.array([x, y, z]) / 1000 + np.array(p.at)
                if p.side and np.sign(q[1]) != (1 if p.side == "L" else -1):
                    continue
                p.holes.append([*q.round(6).tolist(), kind])

        # fasteners: the need list, then board holes shared out to its board screws
        per_line = [parse_fasteners(line) for line in need]
        fast = [f for fs in per_line for f in fs]
        holes = [h[:3] for p in parts for h in p.holes]
        board_screws = [f for f in fast if f.kind == "screw" and f.thread in ("1/4-20", None)]
        left = list(holes)
        for f in board_screws:
            if not left:
                break
            take = left[: f.count or len(left)]
            if f.thread is None and board_fact:       # "8 screws and washers": the board screw, per FACTS
                f.thread, f.length_mm = _board_screw(board_fact)
            f.into, f.holes, left = "board", take, left[len(take):]
        for f in board_screws:
            if f.into == "board" and f.length_mm is None and board_fact:
                f.length_mm = _board_screw(board_fact)[1]
        board_holes_used = [h for b in board_screws for h in b.holes]
        for fs in per_line:
            screw = next((f for f in fs if f.kind == "screw"), None)
            for f in fs:
                if f.kind == "washer" and not f.holes:
                    if screw is not None:                 # "... with washers": one per screw, where the screw goes
                        f.into, f.holes = screw.into, list(screw.holes)
                    elif board_holes_used:                # a bare "12 washers" line beside board screws
                        f.into, f.holes = "board", board_holes_used[: f.count or None]
        if left and board_fact:
            th, ln = _board_screw(board_fact)
            fast.append(Fastener(board_fact, "screw", th, ln, len(left), "board", left, True))
            fast.append(Fastener(board_fact, "washer", None, None, len(left), "board", left, True))
            gaps.append(f"Step {i} ({title}): {len(left)} board hole(s) in "
                        f"{', '.join(sorted({p.name for p in parts if p.holes}))} but no board screws in its "
                        f"'you need' list; the model adds {len(left)} from FACTS ({board_fact}).")

        actions = []
        for s in do:
            w = s.startswith("!")
            body = s[1:] if w else s
            actions.append(Action(plain(body), body, w, bool(CHECK_WORDS.search(plain(body)))))
        warn = [a.text for a in actions if a.warning] + [plain(n[1:]) for n in notes if n.startswith("!")]
        plain_notes = [plain(n) for n in notes if not n.startswith("!")]
        checks = [Check("manual", a.text) for a in actions if a.check]
        for p in parts:
            if p.role == "install" and len(p.holes) >= 2:
                for label, h in _touch_holes(p.holes):
                    checks.append(Check("touch", f"Seat the controller in the {_nice(p.name, p.at)}'s {label} hole, "
                                                 f"before its screw goes in", h[:3], TOUCH_TOL, p.name))
        steps.append(Step(i, title, list(pics), "table" if table or "all" in pics else "bench", list(need),
                          [n for n in need if TOOL_WORDS.search(n.lower())], fast, parts, actions, plain_notes,
                          warn, checks, sorted(set(context))))

    reg = [dict(label=lab, point=board_grid_hole(r, s, left).tolist(), rows_from_front=r, holes_from_seam=s,
                board="left" if left else "right") for lab, r, s, left in REGISTRATION]
    return Guide(steps, [list(f) for f in FACTS], tools_line, sources(src), reg, gaps)


# Holes touched to register: far apart, on bare board in every step (clear of plates, trays, stops,
# clamps, cables and the mast foot; tests/test_build_guide.py checks 15 mm of clearance). Counted the manual's way, rows from the front edge, holes from the seam.
REGISTRATION = (("A", 3, 20, True), ("B", 3, 20, False), ("C", 19, 21, True), ("D", 21, 15, False))


def _board_screw(fact: str) -> tuple[str, float]:
    f = parse_fasteners("1 screw " + fact.split(":", 1)[-1])[0]
    return f.thread, f.length_mm


def _touch_holes(holes):
    """Two diagonal holes of a part, which fix both its place and its turn: front-left and back-right."""
    a = np.array([h[:2] for h in holes])
    fl = int(np.argmax(a[:, 0] + a[:, 1]))
    br = int(np.argmax(-a[:, 0] - a[:, 1]))
    out = [("front-left", holes[fl])]
    if br != fl:
        out.append(("back-right", holes[br]))
    return out


def _nice(name: str, at=None) -> str:
    if name == "plate":
        return ("left" if at is not None and at[1] > 0 else "right") + " base plate"
    n = re.sub(r"^(sys_|psu_)", "", name)
    n = re.sub(r"_([LR])(\d?)$", "", n)
    return n.replace("_", " ")


def board_screw_total(g: Guide) -> int:
    return sum(len(f.holes) for s in g.steps for f in s.fasteners if f.kind == "screw" and f.into == "board")
