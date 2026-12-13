"""Where everything in the cell sits. Numbers from the cell spec, `docs/real_cell_spec.md` (written
2026-12-12, nothing measured on the real cell yet), whose labels are kept: V vendor, N measured
from a part on hand, D design choice, C computed, E estimate.

FRAME. The spec's frame is x forward from the line through both arm bases toward the towel, y left,
z up, z = 0 on the breadboard tops. The simulation puts z = 0 on the FOLDING SURFACE instead,
because the cloth model's bench top is z = 0: every spec z is
lowered by `SURFACE_Z` = 19.05 mm. x and y are the spec's, in metres.
"""

from __future__ import annotations

import math

import numpy as np

SPEC_DOC = "docs/real_cell_spec.md"
SURFACE_Z = 0.01905                 # m: panel top above the breadboards, 3/4 in (D)


def from_spec(p_mm) -> np.ndarray:
    """A spec point (mm, breadboard-top frame) in the simulation frame (m, surface-top frame)."""
    p = np.asarray(p_mm, float) * 1e-3
    return p - np.array([0.0, 0.0, SURFACE_Z])


# ---- arms (section 2): Seeed's base_link origin is the underside of its 14 mm base plate, on the boards
BASE_Y = 0.254                      # m, 508 mm apart (D); left arm at +y
BASE_Z = -SURFACE_Z                 # base_link origin in the simulation frame
BASES = ((0.0, BASE_Y, BASE_Z), (0.0, -BASE_Y, BASE_Z))      # A = left (+y), B = right (-y)
YAWS = (0.0, 0.0)                   # both face +x, not mirrored (same model, same joint signs)
ARM_NAMES = ("A", "B")              # A is the left arm seen from the high camera

# ---- folding surface (section 5): 381 x 508 mm panel, top 19.05 mm above the boards
PANEL_X = (0.084, 0.465)
PANEL_Y = (-0.254, 0.254)
BENCH_HALF = ((PANEL_X[1] - PANEL_X[0]) / 2, (PANEL_Y[1] - PANEL_Y[0]) / 2, SURFACE_Z / 2)
BENCH_CENTRE = ((PANEL_X[0] + PANEL_X[1]) / 2, 0.0, -SURFACE_Z / 2)
BOARDS = dict(x=(-0.1016, 0.508), y=(-0.6096, 0.6096), z=(-0.0249, 0.0))       # spec frame, m (V size, D place)
TABLE_TOP = dict(x=(-0.0508, 0.508), y=(-0.762, 0.762), z=(-0.0504, -0.025))   # spec frame, m (N size, D place)
ROOM_FLOOR_Z = -0.75                # spec frame, m: under the table, for what a camera sees past its edge (E)

# ---- towel (section 6): 300 mm square, centred at (274.5, 0) mm, flat (D)
SIDE = 0.300
CLOTH_HOME = (0.2745, 0.0, 0.0)     # centre x, y (m) and yaw of the flat start

# ---- camera mast (section 1): 25.4 mm square pole centred at x = -50.8, y = 0, z 4..1223.2 mm;
# foot -95..45 x -95..95 x 0..104 mm
POLE = dict(centre=(-0.0508, 0.0), half=0.0127, z=(0.004, 1.2232))
MAST_FOOT = dict(x=(-0.095, 0.045), y=(-0.095, 0.095), z=(0.0, 0.104))

# ---- cameras (section 4), MuJoCo convention (looks along -z, +y up in the picture)
# Overhead: Logitech C920x on the mast. Pose (C), lens figures are Logitech's for the C920 (V), not
# the C920x. 1920 x 1080 native; pinhole fx = fy = 1360 px (C, uncalibrated).
HIGH = dict(pos=(0.0449, 0.0, 0.8489), xyaxes=(0, -1, 0, 0.9659, 0, 0.2588), fovy=43.3, hfov=70.42,
            native=(1920, 1080), model="Logitech C920x (C920 lens figures)")
# Wrist: innomaker U20CAM-1080P on Seeed's UVC32 mount, on end_link (C). 106 deg horizontal across
# 1920 px with angle linear in picture radius (equidistant, the spec's lens model; V manual);
# 130 deg diagonal (V). Which way up the picture is is unknown until mounted.
WRIST = dict(body="end_link", pos=(-0.10407, 0.0, -0.09376), xyaxes=(0, 1, 0, 0.5658, 0, -0.8246),
             hfov=106.0, dfov=130.0, native=(1920, 1080), lens="equidistant",
             model="innomaker U20CAM-1080P (130 deg diagonal)")
# A 16:9 picture goes to a policy at 224 x 224 one of two ways: resize-with-pad ("pad":
# 224 x 126 of picture, black bars) or a centre square ("center": 224 x 224 of the middle 9:16).
# A design choice per camera, judged on simulated frames; it is software, so real frames are cropped
# the same way:
#   mast  "center": the towel fills about three times the pixels, at the cost of losing the
#         fingertips at the parked poses, which sit far out to the sides;
#   wrist "pad": "center" would give more towel pixels but cut the towel at a side edge far more
#         often, and would keep only 60 of the lens's 106 deg, the width the wrist study chose.
POLICY_CROP = "high=center,wrist=pad"
# Wrist picture orientation: landscape, the fingers at the BOTTOM centre of the picture (the
# `xyaxes` above). A board mounted the other way up is a 180 deg rotation of every real frame in
# software; only a portrait (90 deg) mount would change what the 16:9 field covers.

# ---- reach the spec computed (section 2, C): gripper straight down, from the base axis
REACH_DOWN_SURFACE = 0.500
REACH_DOWN_80MM = 0.450

# ---- Seeed's start pose, signs mapped to the URDF (section 3)
SEEED_START = (0.0, -0.8, -0.8, 0.2, 0.0, 0.0)
# the pose the spec's 3D page draws: fingertips at (424.5, +-150, 49) mm (spec frame), fingers 40 mm apart
PAGE_POSE = dict(A=(-0.2402, -2.2840, -1.9475, 1.2342, 0.0, 1.3307),
                 B=(0.2402, -2.2840, -1.9475, 1.2342, 0.0, -1.3305),
                 tip_mm=dict(A=(424.5, 150.0, 49.0), B=(424.5, -150.0, 49.0)), gap=0.040)


def rotz(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], float)


def as_dict() -> dict:
    """Every layout number, for the record of a run."""
    return dict(spec=SPEC_DOC, surface_z=SURFACE_Z, bases=BASES, yaws=YAWS, panel_x=PANEL_X, panel_y=PANEL_Y,
                bench_half=BENCH_HALF, bench_centre=BENCH_CENTRE, side=SIDE, cloth_home=CLOTH_HOME, pole=POLE,
                mast_foot=MAST_FOOT, high=HIGH, wrist=WRIST, policy_crop=POLICY_CROP)
