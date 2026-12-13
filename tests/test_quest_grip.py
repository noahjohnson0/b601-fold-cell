"""The headset sim's gripper opens again after a cloth pinch, however the pinch ends.

An early headset session once left the right gripper closed through a thumbstick reset and a
send-home. These drive the same code the loop runs (finger_target, slew, CellCloth) through
MuJoCo: pinch the cloth, release, and release after a reset or a send-home mid-pinch.
"""
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

QS = pytest.importorskip("quest_sim")
from foldcell.real_cell import b601, layout  # noqa: E402
from foldcell.teleop import cloth_rt as CR  # noqa: E402

DT = 1 / 120
ARM = "B"                                   # the right gripper


class Rig:
    def __init__(self):
        self.m = QS.scene()
        self.d = mujoco.MjData(self.m)
        self.home = {n: np.array(layout.PAGE_POSE[n], float) for n in layout.ARM_NAMES}
        self.gq = {n: self.m.jnt_qposadr[self.m.joint(f"{n}_gl").id] for n in layout.ARM_NAMES}
        for n in layout.ARM_NAMES:
            self.d.qpos[self.m.jnt_qposadr[self.m.joint(f"{n}_gl").id]] = b601.GRIP_TRAVEL
            self.d.qpos[self.m.jnt_qposadr[self.m.joint(f"{n}_gr").id]] = -b601.GRIP_TRAVEL
        self.arms = QS.Arms(self.m, self.d, self.home)
        self.cc = QS.CellCloth(self.m, self.d)
        self.act = {n: self.m.actuator(f"{n}_grip").id for n in layout.ARM_NAMES}
        self.cmd = {n: b601.GRIP_TRAVEL for n in layout.ARM_NAMES}
        self.trigger = {n: 0.0 for n in layout.ARM_NAMES}
        self.t = 0
        mujoco.mj_forward(self.m, self.d)
        self.cloth_in_jaw()

    def cloth_in_jaw(self):
        """A small cloth held still in the plane of arm B's open jaw (w = 0: it does not fall)."""
        gl, gr = self.cc.pads[ARM]
        c = (self.d.geom_xpos[gl] + self.d.geom_xpos[gr]) / 2
        self.cc.cloth = CR.Cloth(centre=(c[0], c[1]), n=11, side=0.10, z=c[2])
        self.cc.cloth.w[:] = 0.0

    def opening(self, n=ARM):
        return float(self.d.qpos[self.gq[n]])

    def tick(self, k=1):
        for _ in range(k):
            want = {}
            for n in layout.ARM_NAMES:
                tgt, want[n] = QS.finger_target(self.trigger[n], self.cc.floor(n))
                self.cmd[n] = QS.slew(self.cmd[n], tgt, DT)
                self.d.ctrl[self.act[n]] = self.cmd[n]
            b0 = self.cc.boxes()[0]
            self.t += int(DT * 1e9)
            for n in layout.ARM_NAMES:
                self.arms.backend[n].command(self.home[n], None, self.t)
            self.arms.advance(DT, self.t)
            self.cc.step(DT, b0, want)

    def close(self):
        self.trigger[ARM] = 1.0
        self.tick(int(1.5 * b601.GRIP_TRAVEL / b601.FINGER_SPEED / DT) + 30)

    def release(self):
        self.trigger[ARM] = 0.0
        self.tick(int(1.5 * b601.GRIP_TRAVEL / b601.FINGER_SPEED / DT) + 30)


@pytest.fixture
def rig():
    return Rig()


def test_pinch_then_release_opens(rig):
    rig.close()
    assert rig.cc.pinched[ARM] and rig.cc.cloth.held(1) > 0
    assert rig.opening() > 0.5 * CR.THICKNESS            # stopped on the cloth, not through it
    rig.release()
    assert not rig.cc.pinched[ARM] and rig.cc.cloth.held(1) == 0
    assert rig.opening() > 0.9 * b601.GRIP_TRAVEL


def test_reset_mid_pinch_then_release_opens(rig):
    rig.close()
    assert rig.cc.pinched[ARM]
    rig.cc.reset()                                        # right thumbstick, trigger still held
    rig.tick(30)
    rig.release()
    assert not rig.cc.pinched[ARM]
    assert rig.opening() > 0.9 * b601.GRIP_TRAVEL


def test_release_during_reset_opens(rig):
    rig.close()
    rig.trigger[ARM] = 0.0                                # let go on the same tick as the reset
    rig.cc.reset()
    rig.release()
    assert not rig.cc.pinched[ARM]
    assert rig.opening() > 0.9 * b601.GRIP_TRAVEL


def test_both_arms_independent(rig):
    rig.close()
    assert rig.opening("A") > 0.9 * b601.GRIP_TRAVEL     # the other gripper never closed
    rig.release()
    assert rig.opening() > 0.9 * b601.GRIP_TRAVEL
