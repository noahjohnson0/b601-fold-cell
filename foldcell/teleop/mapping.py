"""Hands to arm targets: a clutch per arm, and a joint-space tracker that follows the target.

Clutch. Holding the grip (squeeze) engages: the controller pose and the tool pose at that moment
become the references, and from then on the tool moves by the controller's motion since then, scaled
by `scale`. Letting go freezes the arm, so the operator can reposition a hand and grab again
(the "ratchet" every VR teleop uses). Disengaged arms hold still.

Which way is forward. The headset's frame is the room's (the guardian's), not the cell's. With
`cell_yaw` set (the cell drawn in the headset at a known yaw), motions are rotated into the cell by
it, so a hand moves the arm the way it looks. Without it, the head yaw at each engage is taken as the
cell's +x: "forward is where I'm looking when I grab".

Tracker. A few damped-least-squares steps per tick from the current joints toward the target pose
(position and full orientation), with each joint's step capped at `max_qd` so a jump in the target
(tracking glitch, reach limit) turns into a bounded motion, not a snap.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from scipy.spatial.transform import Rotation

from .quest import Hand, QuestFrame


def rotz(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def yaw_of(quat) -> float:
    """Yaw of a headset or controller's pointing direction in the operator frame (0 = +x).

    WebXR/OpenXR poses point along their local -z, which `xr_to_operator` turns into local +x."""
    f = Rotation.from_quat(quat).apply([1.0, 0.0, 0.0])
    return math.atan2(f[1], f[0])


def head_yaw(frame: QuestFrame) -> float:
    """Yaw of the operator's gaze in the operator frame (0 = the frame's +x)."""
    return 0.0 if frame.head_quat is None else yaw_of(frame.head_quat)


@dataclass
class Clutch:
    engage_at: float = 0.6  # squeeze above this engages ...
    release_at: float = 0.4  # ... and below this releases (hysteresis)
    scale: float = 1.0
    cell_yaw: float | None = None  # the cell's yaw in the operator frame, when known
    engaged: bool = False
    epoch: int | None = None
    _c0_p: np.ndarray = field(default=None, repr=False)
    _c0_R: np.ndarray = field(default=None, repr=False)
    _e0_p: np.ndarray = field(default=None, repr=False)
    _e0_R: np.ndarray = field(default=None, repr=False)
    _align: np.ndarray = field(default=None, repr=False)

    def update(self, hand: Hand | None, frame: QuestFrame, tool_p, tool_R) -> tuple[np.ndarray, np.ndarray] | None:
        """Target (position, rotation matrix) in the arm's world frame, or None when not engaged.

        Returns "engaged" transitions through `self.engaged`; tool_p/tool_R are the arm's current
        tool pose, read only at the moment of engaging.
        """
        live = hand is not None and hand.tracked
        if self.engaged and (not live or hand.squeeze < self.release_at or frame.epoch != self.epoch):
            self.engaged = False
        if not self.engaged:
            if not (live and hand.squeeze > self.engage_at):
                return None
            self.engaged = True
            self.epoch = frame.epoch
            self._c0_p = hand.pos.copy()
            self._c0_R = Rotation.from_quat(hand.quat).as_matrix()
            self._e0_p = np.asarray(tool_p, float).copy()
            self._e0_R = np.asarray(tool_R, float).copy()
            self._align = rotz(-(head_yaw(frame) if self.cell_yaw is None else self.cell_yaw))
        A = self._align
        d = A @ (hand.pos - self._c0_p) * self.scale
        dR = A @ (Rotation.from_quat(hand.quat).as_matrix() @ self._c0_R.T) @ A.T
        return self._e0_p + d, dR @ self._e0_R


def rot_err(R: np.ndarray, R_target: np.ndarray) -> np.ndarray:
    """Rotation vector taking R to R_target, in world axes."""
    return Rotation.from_matrix(R_target @ R.T).as_rotvec()


@dataclass
class Tracker:
    """Follows a target with one arm's `Kin` (fk(q) -> (p, R), jac(q) -> 6xN, lo, hi)."""

    kin: object
    q: np.ndarray
    max_qd: float = 3.0  # rad/s per joint
    iters: int = 4
    rot_weight: float = 0.3  # metres per radian, trading orientation error against position error
    damping: float = 1e-3

    def step(self, p_target, R_target, dt: float) -> np.ndarray:
        q = self.q.copy()
        w = self.rot_weight
        for _ in range(self.iters):
            p, R = self.kin.fk(q)
            e = np.concatenate([np.asarray(p_target) - p, w * rot_err(R, R_target)])
            J = self.kin.jac(q).copy()
            J[3:] *= w
            q = q + J.T @ np.linalg.solve(J @ J.T + self.damping * np.eye(6), e)
            q = np.clip(q, self.kin.lo, self.kin.hi)
        cap = self.max_qd * dt
        self.q = np.clip(self.q + np.clip(q - self.q, -cap, cap), self.kin.lo, self.kin.hi)
        return self.q

    def toward(self, q_goal, dt: float) -> np.ndarray:
        """Joint-space move toward a pose (going home), same speed cap."""
        cap = self.max_qd * dt * 0.5
        self.q = self.q + np.clip(np.asarray(q_goal) - self.q, -cap, cap)
        return self.q
