"""Everything in the cell that is not an arm, the towel or a cube: the table and its frame, the
breadboards, the folding panel and its corner stops, the printed base plates, the camera mast with
its foot and the overhead camera, the power supplies in their printed covers, the e-stop, the board
trays and their electronics, the cables, the hub, laptop and lamp, the wrist cameras on their
mounts, and the room floor. Visual only (contype 0), for the headset scene and its camera views.

Geometry comes from two places and is never retyped:
- `layout` for the boxes it defines (breadboards, table top, folding panel, room floor height);
- the placed meshes of the CAD (`cad/parts/`), pinned in `cad/real_cell_parts/` by
  `scripts/setup/pin_parts.py`: spec frame, mm, every part already where it goes. `plate.stl` is
  centred and goes under each arm base; the wrist camera parts are placed for `layout.PAGE_POSE`
  and are carried into each arm's `end_link` frame by the inverse of that pose, so they ride the
  gripper.

Parts made by modifying Seeed's own CAD (the base plate, the power supply covers, the wrist camera
mount: `SEEED_DERIVED`) are not in the repository. `scripts/setup/build_cad.py` builds them
from Seeed's files into `third_party/seeed_derived/`; until then the scene leaves them out.

Colours: `system.json` (per part) and, for the parts the CAD viewer colours itself (plates, stops,
coupler, mast, wrist cameras), the same hex values copied from `cad/parts/viewer/index.html`
(`PAGE`). Breadboard, panel and table colours are the viewer's too. All are design colours, not
measured.

Meshes are decimated by vertex clustering (`b601.lite_mesh`) on a per-part grid, so the headset
keeps its frame rate; `CELL` is the default cell, `COARSE` the parts with dense detail that the
headset cannot resolve at arm's length (hole grids, bolt threads).

Each group of parts is one static body `fx_<group>` (wrist parts: `<arm>_wrist_<sub>` under the
arm's `end_link`), so the headset can hide a group by body.
"""

from __future__ import annotations

import json
from functools import lru_cache
from pathlib import Path

import mujoco
import numpy as np

from . import b601 as B
from . import layout as L

ROOT = Path(__file__).resolve().parents[2]
PARTS_DIR = ROOT / "cad" / "real_cell_parts"
DERIVED_DIR = ROOT / "third_party" / "seeed_derived"
SEEED_DERIVED = ("plate", "psu_front_L", "psu_front_R", "psu_rear_L", "psu_rear_R", "psu_slider_L", "psu_slider_R",
                 "wristL_mount", "wristR_mount")
CELL = 0.002          # m: default clustering grid
COARSE = {"psu_slider": 0.005, "psu_front": 0.004, "psu_bolts": 0.004, "sys_screws": 0.004, "camera_bolts": 0.004,
          "mast_foot": 0.003, "plate": 0.003, "sys_clamps": 0.004, "wrist_screws": 0.003}
PLATE_LIFT = 0.0003   # m: our plate drawn this much proud of Seeed's (its base mesh has the same 14 mm plate)

# The CAD viewer's own colours (cad/parts/viewer/index.html)
PAGE = {
    "plate": (0xE2703A, "plates"), "coupler_front": (0x3F9B8F, "stops"),
    "stop_back_left": (0x8A6BB5, "stops"), "stop_back_right": (0x8A6BB5, "stops"),
    "stop_front_left": (0x8A6BB5, "stops"), "stop_front_right": (0x8A6BB5, "stops"),
    "camera_pole": (0xC4C9CE, "mast"), "mast_foot": (0xC2527A, "mast"), "camera_sleeve": (0xD97B9C, "mast"),
    "camera_cradle": (0xC2527A, "highcam"), "camera_body": (0x23272B, "highcam"), "camera_bolts": (0xD9A441, "mast"),
}
WRIST_PARTS = {"mount": (0x7FB03A, "mount"), "board": (0x1D6B3A, "lens"), "lens": (0x1B1D20, "lens"),
               "cable": (0x5573A3, "mount"), "screws": (0xD9A441, "mount")}
BOARDS_RGB, PANEL_RGB = 0xB9BEC3, 0xC9A26B          # page: aluminium breadboards, plywood panel
FLOOR_RGB = 0x8A8F95                                # page: hemisphere light's ground colour
FLOOR_HALF = (1.2, 1.2)                             # m: room floor drawn about the table (E)
GROUP_OF = {"table": "table", "power": "power", "cables": "cables", "computer": "computer", "screws": "screws"}


def rgba(hexv: int) -> list:
    return [((hexv >> 16) & 255) / 255, ((hexv >> 8) & 255) / 255, (hexv & 255) / 255, 1.0]


@lru_cache(maxsize=1)
def system_parts() -> tuple:
    """(file stem, colour, group) for every part in system.json."""
    sysj = json.loads((PARTS_DIR / "system.json").read_text())
    out = []
    for p in sysj["parts"]:
        stem = p["file"].removesuffix(".stl")
        grp = "lamp" if stem.startswith("sys_lamp") else GROUP_OF.get(p["group"], p["group"])
        out.append((stem, int(p["color"]), grp))
    return tuple(out)


def part_path(stem: str) -> Path | None:
    """The STL of a placed part, or None for a Seeed-derived part that has not been built."""
    if stem in SEEED_DERIVED:
        p = DERIVED_DIR / f"{stem}.stl"
        return p if p.exists() else None
    return PARTS_DIR / f"{stem}.stl"


def have_derived() -> bool:
    return all(part_path(s) is not None for s in SEEED_DERIVED)


def _mesh(stem: str) -> tuple[np.ndarray, np.ndarray]:
    """Decimated (vertices m in the spec frame, faces) of a placed part."""
    key = "wrist_screws" if stem.startswith("wrist") and stem.endswith("screws") else stem.removesuffix("_L").removesuffix("_R")
    v, f = B.lite_mesh(str(part_path(stem)), COARSE.get(key, CELL) * 1e3)   # STL in mm
    return v.astype(float) * 1e-3, f


def _add_mesh(spec, body, name: str, v: np.ndarray, f: np.ndarray, colour: int, group: int = 1):
    """A visual mesh geom on `body`, vertices in that body's frame (m)."""
    spec.add_mesh(name=name, uservert=v.ravel().tolist(), userface=f.ravel().tolist(),
                  inertia=mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL)
    body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_MESH, meshname=name, rgba=rgba(colour), contype=0,
                  conaffinity=0, group=group, mass=0, density=0)


def _box(body, name, lo, hi, colour, z_shift=-L.SURFACE_Z):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    c = (lo + hi) / 2 + [0, 0, z_shift]
    body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, pos=c.tolist(), size=((hi - lo) / 2).tolist(),
                  rgba=rgba(colour), contype=0, conaffinity=0, group=1, mass=0)


def end_link_poses(spec_names=L.ARM_NAMES) -> dict:
    """{arm: (R, p)} of `end_link` in the simulation frame at `layout.PAGE_POSE`, the pose the wrist
    parts were placed for."""
    spec = mujoco.MjSpec()
    for n, base, yaw in zip(spec_names, L.BASES, L.YAWS):
        B.attach(spec, f"{n}_", base, yaw, visual=False)
    m = spec.compile()
    d = mujoco.MjData(m)
    for n in spec_names:
        for j, q in zip(B.JOINTS, L.PAGE_POSE[n]):
            d.qpos[m.jnt_qposadr[m.joint(f"{n}_{j}").id]] = q
    mujoco.mj_kinematics(m, d)
    out = {}
    for n in spec_names:
        b = m.body(f"{n}_{L.WRIST['body']}").id
        out[n] = (d.xmat[b].reshape(3, 3).copy(), d.xpos[b].copy())
    return out


def add(spec: mujoco.MjSpec, floor: bool = True, boxes: bool = True) -> dict:
    """Add the fixtures to `spec`, which must already hold the arms (prefixes `layout.ARM_NAMES`).
    `boxes=False` leaves out the breadboards and the panel (a caller that draws its own).
    Returns {body name: group} for every body added."""
    groups = {}

    def body(name, group, parent=None):
        b = (parent or spec.worldbody).add_body(name=name)
        groups[name] = group
        return b

    z = np.array([0.0, 0.0, -L.SURFACE_Z])
    # ---- layout boxes
    tb = body("fx_table", "table")
    _box(tb, "fx_table_top", *zip(L.TABLE_TOP["x"], L.TABLE_TOP["y"], L.TABLE_TOP["z"]), 0xB98A56)
    if boxes:
        cb = body("fx_cell", "cell")
        _box(cb, "fx_boards", *zip(L.BOARDS["x"], L.BOARDS["y"], L.BOARDS["z"]), BOARDS_RGB)
        c, h = np.asarray(L.BENCH_CENTRE), np.asarray(L.BENCH_HALF)
        _box(cb, "fx_panel", c - h, c + h, PANEL_RGB, z_shift=0.0)
    if floor:
        fb = body("fx_floor", "floor")
        fz = L.ROOM_FLOOR_Z
        cx = (L.TABLE_TOP["x"][0] + L.TABLE_TOP["x"][1]) / 2
        _box(fb, "fx_floor", (cx - FLOOR_HALF[0], -FLOOR_HALF[1], fz - 0.01), (cx + FLOOR_HALF[0], FLOOR_HALF[1], fz),
             FLOOR_RGB)
    # ---- placed parts, static
    bodies = {"table": tb}
    items = [(s, c, g) for s, (c, g) in PAGE.items() if s != "plate"] + list(system_parts())
    for stem, colour, grp in items:
        if part_path(stem) is None:
            continue
        if grp not in bodies:
            bodies[grp] = body(f"fx_{grp}", grp)
        v, f = _mesh(stem)
        _add_mesh(spec, bodies[grp], f"fx_{stem}", v + z, f, colour)
    # base plates: centred mesh, one per arm base
    v, f = _mesh("plate") if part_path("plate") else (None, None)
    for n, base in zip(L.ARM_NAMES, L.BASES if v is not None else ()):
        if "plates" not in bodies:
            bodies["plates"] = body("fx_plates", "plates")
        off = np.array([base[0], base[1], base[2] + PLATE_LIFT])
        # proud of Seeed's identical plate on every face, not only the top
        c = v.mean(0)
        vv = c + (v - c) * np.array([1 + 2 * PLATE_LIFT / np.ptp(v[:, 0]), 1 + 2 * PLATE_LIFT / np.ptp(v[:, 1]), 1.0])
        _add_mesh(spec, bodies["plates"], f"fx_plate_{n}", vv + off, f, PAGE["plate"][0])
    # ---- wrist cameras, carried by each arm's end_link
    poses = end_link_poses()
    for n, side in zip(L.ARM_NAMES, "LR"):
        R, p = poses[n]
        el = spec.body(f"{n}_{L.WRIST['body']}")
        subs = {}
        for part, (colour, sub) in WRIST_PARTS.items():
            if part_path(f"wrist{side}_{part}") is None:
                continue
            if sub not in subs:
                subs[sub] = body(f"{n}_wrist_{sub}", f"wrist_{sub}", parent=el)
            v, f = _mesh(f"wrist{side}_{part}")
            _add_mesh(spec, subs[sub], f"{n}_wrist_{part}", (v + z - p) @ R, f, colour)
    return groups


def lens_check() -> dict:
    """Where the pinned wrist lens mesh sits in end_link against `layout.WRIST['pos']` (m): the
    two come from different CAD scripts, so this ties them together."""
    out = {}
    poses = end_link_poses()
    for n, side in zip(L.ARM_NAMES, "LR"):
        R, p = poses[n]
        v, _ = _mesh(f"wrist{side}_lens")
        loc = (v - [0, 0, L.SURFACE_Z] - p) @ R
        out[n] = dict(lens_centre=loc.mean(0).tolist(), lens_min=loc.min(0).tolist(), lens_max=loc.max(0).tolist(),
                      wrist_pos=list(L.WRIST["pos"]))
    return out


def triangles(m: mujoco.MjModel) -> int:
    n = 0
    for g in range(m.ngeom):
        if m.geom_group[g] == 3 or m.geom_rgba[g][3] == 0:
            continue
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
            n += int(m.mesh_facenum[m.geom_dataid[g]])
        elif m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
            n += 12
    return n


__all__ = ["add", "lens_check", "end_link_poses", "triangles", "system_parts", "have_derived", "PARTS_DIR",
           "SEEED_DERIVED"]
