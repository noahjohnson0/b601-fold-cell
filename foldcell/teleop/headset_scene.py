"""The simulated cell drawn inside the headset, over passthrough.

The Mac owns the scene: it exports the visual meshes once (`export`, a file pushed to the app over adb),
then streams every body's pose each tick (`pose_packet`, one UDP datagram). The app only draws.

Where the cell sits in the room is the `Anchor`: a yaw and an origin in the operator frame. By default it
is placed in front of the operator's head when first seen, at a comfortable working height, so the arms
appear on an imaginary bench ahead; the operator can re-place it (scripts/quest_sim.py: left stick press).

scene.bin (little-endian):  b"FCSC", u32 version=1, u32 nbody,
    per body: u32 nvert (3 per triangle), then nvert vertices of 9 float32 (position xyz, normal xyz, colour rgb),
    in the body's own frame (MuJoCo body frame, metres).
pose packet:                b"FCPS", u32 seq, u32 nbody, nbody * 7 float32 (x y z qx qy qz qw),
    in WebXR / OpenXR stage coordinates (y up), the app's own space.
cloth packet:               b"FCCL", u32 seq, u16 nx, u16 ny, 3 float32 origin, float32 scale, 3 float32 rgb,
    then nx*ny*3 int16: vertex = origin + scale * q, stage coordinates, row-major grid (i * ny + j).
    The app triangulates the grid and computes normals itself.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from .quest import XR_TO_OP, QuestFrame
from .mapping import head_yaw, rotz, yaw_of

MAGIC_SCENE, MAGIC_POSE, MAGIC_CLOTH = b"FCSC", b"FCPS", b"FCCL"
CLOTH_SCALE = 1e-4  # m per int16 step: 0.1 mm, +-3.2 m about the cloth's centre
_BOX_FACES = np.array([  # 12 triangles of a unit cube, corners indexed by bits (x, y, z)
    [0, 2, 3], [0, 3, 1], [4, 5, 7], [4, 7, 6], [0, 1, 5], [0, 5, 4],
    [2, 6, 7], [2, 7, 3], [0, 4, 6], [0, 6, 2], [1, 3, 7], [1, 7, 5]])


def _geom_triangles(m: mujoco.MjModel, g: int) -> np.ndarray | None:
    """(n, 3, 3) triangles of one geom in its body's frame, or None for types not drawn."""
    t = m.geom_type[g]
    if t == mujoco.mjtGeom.mjGEOM_MESH:
        mid = m.geom_dataid[g]
        v0, nv = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
        f0, nf = m.mesh_faceadr[mid], m.mesh_facenum[mid]
        tri = m.mesh_vert[v0:v0 + nv][m.mesh_face[f0:f0 + nf]]
    elif t == mujoco.mjtGeom.mjGEOM_BOX:
        h = m.geom_size[g]
        corners = np.array([[(i >> 2 & 1) * 2 - 1, (i >> 1 & 1) * 2 - 1, (i & 1) * 2 - 1] for i in range(8)]) * h
        tri = corners[_BOX_FACES]
    else:
        return None
    R = Rotation.from_quat(m.geom_quat[g], scalar_first=True).as_matrix()
    return tri @ R.T + m.geom_pos[g]


def _colour(m: mujoco.MjModel, g: int) -> np.ndarray:
    """The geom's colour, LINEAR. MuJoCo's rgba are display (sRGB) values, and the app renders into
    an sRGB swapchain, which encodes whatever the shader writes: passing rgba through as it is
    drew everything washed out (matte black 0.07 showed as 0.29)."""
    mat = m.geom_matid[g]
    rgba = m.mat_rgba[mat] if mat >= 0 else m.geom_rgba[g]
    return srgb_to_linear(np.asarray(rgba[:3], np.float32))


def srgb_to_linear(c: np.ndarray) -> np.ndarray:
    c = np.asarray(c, np.float32)
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4).astype(np.float32)


def export(m: mujoco.MjModel, path: Path, skip_groups=(3,)) -> list[int]:
    """Write scene.bin for every body with a drawable geom; returns those body ids in file order."""
    per_body: dict[int, list[np.ndarray]] = {}
    for g in range(m.ngeom):
        if m.geom_group[g] in skip_groups or m.geom_rgba[g][3] == 0:
            continue
        tri = _geom_triangles(m, g)
        if tri is None:
            continue
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
        v = np.concatenate([tri, np.repeat(n[:, None], 3, 1), np.broadcast_to(_colour(m, g), tri.shape)], axis=2)
        per_body.setdefault(int(m.geom_bodyid[g]), []).append(v.astype(np.float32))
    bodies = sorted(per_body)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "wb") as f:
        f.write(MAGIC_SCENE + struct.pack("<II", 1, len(bodies)))
        for b in bodies:
            v = np.concatenate(per_body[b]).reshape(-1, 9)
            f.write(struct.pack("<I", len(v)))
            f.write(np.ascontiguousarray(v).tobytes())
    return bodies


@dataclass
class Anchor:
    """The cell's frame in the operator frame: p_op = R @ p_cell + origin."""

    yaw: float = 0.0
    origin: np.ndarray = None

    @property
    def R(self) -> np.ndarray:
        return rotz(self.yaw)

    @classmethod
    def in_front(cls, frame: QuestFrame, ahead: float = 0.55, below: float = 0.55) -> Anchor:
        """Cell origin (the line between the arm bases) `ahead` in front of the head, `below` under it."""
        yaw = head_yaw(frame)
        h = np.asarray(frame.head_pos if frame.head_pos is not None else [0.0, 0.0, 1.5], float)
        return cls(yaw, h + rotz(yaw) @ [ahead, 0.0, -below])


def pose_packet(m: mujoco.MjModel, d: mujoco.MjData, bodies: list[int], anchor: Anchor, seq: int) -> bytes:
    """Every exported body's pose in the headset's stage coordinates."""
    Rc = anchor.R
    M = XR_TO_OP
    out = np.empty((len(bodies), 7), np.float32)
    for i, b in enumerate(bodies):
        p_op = Rc @ d.xpos[b] + anchor.origin
        R_op = Rc @ d.xmat[b].reshape(3, 3)
        out[i, :3] = M.T @ p_op
        # body-local vertices stay in MuJoCo axes (scene.bin), so no trailing M: this maps them straight to stage
        out[i, 3:] = Rotation.from_matrix(M.T @ R_op).as_quat()
    return MAGIC_POSE + struct.pack("<II", seq & 0xFFFFFFFF, len(bodies)) + out.tobytes()


def cloth_packet(x: np.ndarray, nx: int, ny: int, anchor: Anchor, seq: int, rgb=(0.55, 0.75, 0.95)) -> bytes:
    """The cloth's vertices (world, (nx*ny, 3)) in stage coordinates, quantised to CLOTH_SCALE."""
    p = (np.asarray(x, float) @ anchor.R.T + anchor.origin) @ XR_TO_OP  # = M.T @ (Rc x + origin), per row
    o = p.mean(axis=0)
    q = np.clip(np.round((p - o) / CLOTH_SCALE), -32767, 32767).astype("<i2")
    head = MAGIC_CLOTH + struct.pack("<IHH3ff3f", seq & 0xFFFFFFFF, nx, ny, *o, CLOTH_SCALE, *rgb)
    return head + q.tobytes()


class AnchorDrag:
    """Grab the cell with one controller: it follows the hand's motion and its twist about z.

    The cell turns about the hand, so it feels held rather than spun about some far-off origin.
    """

    def __init__(self, anchor: Anchor, hand_pos, hand_quat):
        self.a0, self.h0, self.y0 = anchor, np.asarray(hand_pos, float).copy(), yaw_of(hand_quat)

    def update(self, hand_pos, hand_quat) -> Anchor:
        dyaw = yaw_of(hand_quat) - self.y0
        h = np.asarray(hand_pos, float)
        return Anchor(self.a0.yaw + dyaw, h + rotz(dyaw) @ (self.a0.origin - self.h0))
