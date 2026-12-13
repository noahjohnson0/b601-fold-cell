"""Arm backends for teleop: one interface for the simulated and the real B601, so t3 and t4 of the
latency chain (foldcell.teleop.latency) are taken the same way for both.

    backend.command(q, seq, t_ns)   # t3: joint target after IK, for input sample `seq` (None: untracked)
    backend.poll() -> [Motion]      # drains the timestamped feedback, returns the commands seen moving (t4)

A backend implements `send(q, t_ns)` and `read_feedback() -> [Feedback]`; the base class does the rest.
t4 is the first feedback sample, at or after the command, in which some joint has moved past the
encoder-noise threshold from where it was at the command, in the direction of the command
(`MotionDetector`). Joints the command does not move by more than the threshold are not watched, and
a command that moves none of them is not tracked. Feedback arrives at the host's command rate (the
Damiao drives answer each MIT command with one feedback frame: 500 Hz for b601 `sdk_gff`), so t4 is
quantised to that period.

Two backends:
- `SimB601Cell` / `SimB601Backend`: arms in a MuJoCo model through foldcell.real_cell.b601's motor model
  (Plant/Controller), the same drive quest_sim used. Feedback is the quantised encoder at the host
  rate, stamped in modelled time from the start of the simulated interval, so command_to_motion is
  the modelled motion delay.
- `B601DMBackend`: the real Seeed reBot B601-DM (24 V Damiao drives on CAN). A stub until the arms
  arrive: same interface, raises NotImplementedError with the transport TODO.
"""

from __future__ import annotations

import abc
import collections
import time
from dataclasses import dataclass

import numpy as np

from foldcell.real_cell import b601

# 3 counts of the 14-bit drive encoder: above quantisation (1 count) and the count or two of jitter a
# magnetic encoder shows at rest. Set per joint on the real arms from a recording at rest.
DEFAULT_THRESHOLD = 3 * b601.ENC_LSB


@dataclass(frozen=True)
class Feedback:
    t_ns: int          # server time.monotonic_ns() of the sample
    q: np.ndarray      # joint angles, rad, as the encoders read them


@dataclass(frozen=True)
class Motion:
    seq: int           # the input sample the command came from
    t_cmd_ns: int      # t3
    t_ns: int          # t4
    joint: int         # first joint past the threshold
    onset: bool        # at rest when issued, and the step beyond the drive's deadband
    onset_any: bool = False  # the definition before 2026-12-13: at rest, command past the threshold from feedback
    step: float = 0.0  # rad, largest joint step asked for, from the held command


@dataclass
class _Pending:
    t_ns: int
    q0: np.ndarray
    sign: np.ndarray
    watch: np.ndarray
    onset: bool
    onset_any: bool = False
    step: float = 0.0


class MotionDetector:
    """t4 from feedback. `observe` every sample, `issue` every tracked command.

    onset: every joint stayed within the threshold over the last `rest_s` of feedback before the
    command (short history at start-up counts as rest).

    The step a command asks for is measured from the command the arm is HOLDING (the last one sent
    before it came to rest), not from where it rests. An arm at rest sits off its command by its
    friction deadband and any gravity or contact offset; measured from the feedback, a still hand's
    every frame looked like a fresh step past the threshold that the arm never answered, and those
    stuck-arm samples were the command_to_motion spikes (scripts/xr_lat/loop_bench.py)."""

    def __init__(self, threshold=DEFAULT_THRESHOLD, timeout_s: float = 1.0, rest_s: float = 0.05,
                 keep: int = 256, deadband=0.0):
        self.threshold = np.asarray(threshold, float)
        # rad per joint: a step under it does not move a resting drive at all (Coulomb friction / kp),
        # so it times nothing but the hand. A step must clear max(threshold, deadband) to be an onset.
        self.deadband = np.asarray(deadband, float)
        self.timeout_ns, self.rest_ns, self.keep = int(timeout_s * 1e9), int(rest_s * 1e9), keep
        self._hist: collections.deque[Feedback] = collections.deque()
        self._pending: collections.OrderedDict[int, _Pending] = collections.OrderedDict()
        self._seen: collections.OrderedDict[int, None] = collections.OrderedDict()
        self._held: np.ndarray | None = None  # the command the arm was given when it came to rest

    def sent(self, q_cmd) -> None:
        """Every command, tracked or not: while the arm moves, the latest one is what it will hold."""
        if self._held is None or not self.at_rest():
            self._held = np.asarray(q_cmd, float).copy()

    @property
    def pending(self) -> int:
        return len(self._pending)

    def at_rest(self) -> bool:
        if not self._hist:
            return False
        last = self._hist[-1].q
        return all(np.all(np.abs(f.q - last) <= self.threshold) for f in self._hist)

    def issue(self, seq: int, t_ns: int, q_cmd) -> bool:
        """Track the first command made from input `seq`. False when it is not tracked: a repeat of a
        seq, no feedback yet, or no joint asked to move past the threshold."""
        if seq in self._seen:
            return False
        self._seen[seq] = None
        while len(self._seen) > 4 * self.keep:
            self._seen.popitem(last=False)
        if not self._hist:
            return False
        q0 = self._hist[-1].q
        rest = self.at_rest()
        q_cmd = np.asarray(q_cmd, float)
        d_fb = q_cmd - q0                                     # the old measure, kept in every row
        d = q_cmd - (self._held if rest and self._held is not None else q0)
        watch_any = np.abs(d_fb) > self.threshold
        watch = np.abs(d) > np.maximum(self.threshold, self.deadband)
        if not (watch.any() or watch_any.any()):
            return False
        w, sg = (watch, np.sign(d)) if watch.any() else (watch_any, np.sign(d_fb))
        self._pending[seq] = _Pending(t_ns, q0.copy(), sg, w, rest and bool(watch.any()),
                                      rest and bool(watch_any.any()), float(np.abs(d).max()))
        while len(self._pending) > self.keep:
            self._pending.popitem(last=False)
        return True

    def observe(self, fb: Feedback) -> list[Motion]:
        q = np.asarray(fb.q, float)
        self._hist.append(Feedback(fb.t_ns, q))
        while len(self._hist) > 2 and fb.t_ns - self._hist[0].t_ns > self.rest_ns:
            self._hist.popleft()
        out = []
        for seq, p in list(self._pending.items()):
            if fb.t_ns < p.t_ns:
                continue
            if fb.t_ns - p.t_ns > self.timeout_ns:
                del self._pending[seq]
                continue
            hit = p.watch & (p.sign * (q - p.q0) > self.threshold)
            if hit.any():
                out.append(Motion(seq, p.t_ns, fb.t_ns, int(np.argmax(hit)), p.onset, p.onset_any, p.step))
                del self._pending[seq]
        return out


class ArmBackend(abc.ABC):
    """One arm. `command` and `poll` are the whole interface the teleop loop uses."""

    name = "arm"

    def __init__(self, threshold=DEFAULT_THRESHOLD, timeout_s: float = 1.0, deadband=0.0):
        self.detector = MotionDetector(threshold, timeout_s, deadband=deadband)
        self.last: Feedback | None = None

    def command(self, q, seq: int | None = None, t_ns: int | None = None) -> int:
        """Send joint target q (rad). seq: the input sample it was made from, to time it (t3 = t_ns)."""
        t = time.monotonic_ns() if t_ns is None else int(t_ns)
        q = np.asarray(q, float)
        self.send(q, t)
        if seq is not None:
            self.detector.issue(seq, t, q)
        self.detector.sent(q)
        return t

    def poll(self) -> list[Motion]:
        """Drain the feedback; returns the tracked commands seen moving since the last poll."""
        out = []
        for fb in self.read_feedback():
            self.last = fb
            out += self.detector.observe(fb)
        return out

    @abc.abstractmethod
    def send(self, q: np.ndarray, t_ns: int) -> None:
        """Hand q to the drives."""

    @abc.abstractmethod
    def read_feedback(self) -> list[Feedback]:
        """Every feedback sample since the last call, oldest first, stamped in time.monotonic_ns()."""


# ---------------------------------------------------------------- MuJoCo, through the B601 motor model
class SimB601Backend(ArmBackend):
    """One simulated B601 in a `SimB601Cell`; the cell steps the physics and fills its feedback."""

    name = "sim-b601"

    def __init__(self, plant: b601.Plant, ctrl: b601.Controller, threshold=DEFAULT_THRESHOLD):
        # the modelled drives' deadband: Coulomb friction over the position gain, per joint
        super().__init__(threshold, deadband=np.array([dr.friction for dr in b601.DRIVES]) / plant.kp)
        self.plant, self.ctrl = plant, ctrl
        self.ref = plant.q.copy()      # the reference at the end of the last advance
        self.target = self.ref.copy()  # the last command
        self._inbox: list[Feedback] = []

    def send(self, q, t_ns):
        self.target = np.asarray(q, float).copy()

    def read_feedback(self):
        out, self._inbox = self._inbox, []
        return out


class SimB601Cell:
    """B601 arms on one (m, d), named by their MJCF prefix (`<name>_joint1`...), each a SimB601Backend.

    `advance(dt, t_ns)` integrates dt of physics with each arm's joint reference swept linearly from
    the last command to the new one, every drive in the loop every physics step (the host sends at
    `GAINS[gains]["hz"]`, the drives run their PD every step). Feedback, the quantised encoder angle,
    is sampled at the host rate and stamped t_ns + simulated time, t_ns being the wall time the
    interval starts (the command time). The physics of a tick is computed ahead of the wall clock, so
    in the sim t4 can fall after the t5 of a packet that already shows the motion, by up to one tick.
    """

    def __init__(self, m, d, home: dict, gains: str = b601.DEFAULT_GAINS, threshold=DEFAULT_THRESHOLD):
        import mujoco

        self._mujoco = mujoco
        self.m, self.d = m, d
        self.backend: dict[str, SimB601Backend] = {}
        for n, q in home.items():
            pl = b601.Plant(m, d, f"{n}_", gains=gains, dt=m.opt.timestep)
            pl.set_q(q)
            self.backend[n] = SimB601Backend(pl, b601.Controller(gains, dt=m.opt.timestep), threshold)
        self.every = next(iter(self.backend.values())).ctrl.every if self.backend else 1
        self._k = 0

    def advance(self, dt: float, t_ns: int | None = None) -> None:
        t0 = time.monotonic_ns() if t_ns is None else int(t_ns)
        ts = self.m.opt.timestep
        steps = max(1, round(dt / ts))
        arms = list(self.backend.values())
        q0 = [b.ref for b in arms]
        qd = [(b.target - a) / (steps * ts) for b, a in zip(arms, q0)]
        for k in range(steps):
            a = (k + 1) / steps
            for b, s, v in zip(arms, q0, qd):
                pl = b.plant
                b.ctrl.update(pl, pl.sense(), s + (b.target - s) * a, v, 0.0)
                pl.drive()
            self._mujoco.mj_step(self.m, self.d)
            self._k += 1
            if self._k % self.every == 0:
                t = t0 + int(round((k + 1) * ts * 1e9))
                for b in arms:
                    b._inbox.append(Feedback(t, b.plant.sense().q_out.copy()))
        for b in arms:
            b.ref = b.target.copy()

    def lag(self, n) -> np.ndarray:
        """Reference minus measured joint angle, rad."""
        b = self.backend[n]
        return b.ref - b.plant.q

    def torque_use(self, n) -> float:
        """Largest |torque| / peak over the six drives, last step."""
        pl = self.backend[n].plant
        return float(np.max(np.abs(pl.tau_out) / pl.peak))


# ---------------------------------------------------------------- the real arm (stub)
TODO_CAN = (
    "B601-DM CAN transport is not written yet. TODO(can): open the CAN adapter (SocketCAN or a USB-CAN "
    "adapter, at the bit rate the drives are configured for), enable the six Damiao drives (DM-J4340P on joints 1-3, DM-J4310 on "
    "4-6, 24 V), and per command send one MIT-mode frame per drive (position, velocity, kp, kd, torque "
    "feed-forward, packed to the ranges set in each drive's parameters; Seeed's reBotArm_control_py "
    "driver is the reference), with b601.GAINS kp/kd and the gravity feed-forward. Parse each drive's "
    "reply frame (position, velocity, torque), stamp it with time.monotonic_ns() on receipt, and hand "
    "out a Feedback once all six joints of a cycle have answered. Check joint order, signs and zero "
    "offsets against b601.Kin before the first closed-loop command.")


class B601DMBackend(ArmBackend):
    """The real Seeed reBot B601-DM: six Damiao drives in MIT mode on one CAN bus. Same interface as
    the sim backend, so `scripts/b601_step_response.py` and the teleop loop will run on either once
    the CAN transport exists (TODO_CAN); until then every call raises NotImplementedError."""

    name = "b601-dm"

    def __init__(self, channel: str = "can0", motor_ids=(1, 2, 3, 4, 5, 6), gains: str = b601.DEFAULT_GAINS,
                 threshold=DEFAULT_THRESHOLD):
        super().__init__(threshold)
        self.channel, self.motor_ids, self.gains = channel, tuple(motor_ids), gains
        g = b601.GAINS[gains]
        self.kp, self.kd = np.array(g["kp"], float), np.array(g["kd"], float)
        self.hz = g["hz"]

    def connect(self) -> None:
        raise NotImplementedError(TODO_CAN)

    def send(self, q, t_ns):
        raise NotImplementedError(TODO_CAN)

    def read_feedback(self):
        raise NotImplementedError(TODO_CAN)

    def close(self) -> None:
        """Nothing open yet. TODO(can): disable the drives (they hold position otherwise), close the bus."""
