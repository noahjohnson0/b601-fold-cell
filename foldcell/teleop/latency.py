"""End-to-end teleop latency: one timestamp chain per input sample, keyed by the headset's frame seq.

    t0  pose sample time on the headset (native: the time the poses were located at, i.e. the
        CLOCK_MONOTONIC instant converted to XrTime with xrConvertTimespecTimeToTimeKHR; WebXR: the
        XRFrame time)
    t1  headset send
    t2  server receive
    t3  arm command issued, after IK (ArmBackend.command)
    t4  arm observed moving toward that command (first feedback sample past the encoder-noise
        threshold, foldcell.teleop.arm_backend.MotionDetector)
    t5  the first arm-state packet sent to the headset after t4
    t6  headset receive of the packet that was displayed
    t7  display time of the first frame showing that packet (native: the predictedDisplayTime given
        to xrEndFrame; WebXR: the next requestAnimationFrame time)

t0, t1, t6 and t7 are headset times (ms on the headset's clock). They are mapped onto the server's
time.monotonic_ns() with the same lowest-RTT ping offset `QuestServer` uses for send-to-receive
latency, once, when the sample completes. t2..t5 are server times already.

Four segments are reported, under these names everywhere (server stats, JSONL rows, the CLI, the
step-response script), so sim and real numbers line up:

    input_to_command    t0 -> t3
    command_to_motion   t3 -> t4
    motion_to_photon    t4 -> t7
    hand_to_photon      t0 -> t7

A sample's `onset` flag says the arm was at rest when the command was issued AND the command asked
for a step past the drive's deadband (Coulomb friction / kp), measured from the command the arm was
holding. Only onset samples go into the p50/p95: mid-motion, the arm is already moving from earlier
commands, so "first moved toward this command" happens almost at once and says nothing about this
command's delay; and a step inside the deadband never moves a resting drive, so it times how long
the hand takes to build a bigger one. Every completed sample is still written to the record, with
`onset`, `onset_any` (the definition before 2026-12-13: at rest, command past the threshold from
where the arm rests) and `step_deg`.
"""

from __future__ import annotations

import collections
from dataclasses import dataclass
from typing import Callable

import numpy as np

SEGMENTS: dict[str, tuple[str, str]] = {
    "input_to_command": ("t0", "t3"),
    "command_to_motion": ("t3", "t4"),
    "motion_to_photon": ("t4", "t7"),
    "hand_to_photon": ("t0", "t7"),
}
SHORT = {"input_to_command": "in>cmd", "command_to_motion": "cmd>mot", "motion_to_photon": "mot>ph",
         "hand_to_photon": "hand>ph"}
STAMPS = ("t0", "t1", "t2", "t3", "t4", "t5", "t6", "t7")


def segments_ms(t: dict) -> dict[str, float | None]:
    """The four segments in ms from stamps in ns (any may be None)."""
    out = {}
    for name, (a, b) in SEGMENTS.items():
        out[name] = None if t.get(a) is None or t.get(b) is None else (t[b] - t[a]) / 1e6
    return out


@dataclass
class _Sample:
    t0_ms: float | None  # headset
    t1_ms: float | None  # headset
    t2: int              # server ns
    t3: int | None = None
    t4: int | None = None
    arm: str | None = None
    onset: bool = False
    onset_any: bool = False
    step: float | None = None
    pkt: int | None = None   # first state packet sent after t4


class LatencyChain:
    """Server-side bookkeeping for the chain. Not thread-safe: QuestServer holds its lock round every call.

    received() on each frame, motion() when a backend sees the arm move (carries t3 and t4),
    state_sent() for each arm-state packet, shown() when the headset reports a packet on screen;
    shown() returns the completed rows.
    """

    def __init__(self, keep: int = 1024, timeout_s: float = 2.0, window: int = 400):
        self.keep, self.timeout_ns = keep, int(timeout_s * 1e9)
        self._samples: collections.OrderedDict[int, _Sample] = collections.OrderedDict()
        self._sent: collections.OrderedDict[int, int] = collections.OrderedDict()  # packet id -> t5
        self._window = {name: collections.deque(maxlen=window) for name in SEGMENTS}
        self.completed = 0
        self.unmapped = 0  # completed without a clock offset: dropped

    def reset(self) -> None:
        """A different headset client: its seqs and clock are not the last one's."""
        self._samples.clear()
        self._sent.clear()

    def received(self, seq: int, t0_ms: float | None, t1_ms: float | None, t2_ns: int) -> None:
        self._samples.pop(seq, None)
        self._samples[seq] = _Sample(t0_ms, t1_ms, t2_ns)
        self._prune(t2_ns)

    def _prune(self, now_ns: int) -> None:
        while self._samples:
            seq, s = next(iter(self._samples.items()))
            if len(self._samples) > self.keep or now_ns - s.t2 > self.timeout_ns:
                self._samples.popitem(last=False)
            else:
                break

    def motion(self, seq: int, t3_ns: int, t4_ns: int, arm: str | None = None, onset: bool = True,
               onset_any: bool | None = None, step: float | None = None) -> None:
        """An arm moved toward the command made from input `seq`. With two arms on one input, the
        earlier motion wins, as long as no state packet has been sent for the sample yet."""
        s = self._samples.get(seq)
        if s is None or s.pkt is not None:
            return
        if s.t4 is None or t4_ns < s.t4:
            s.t3, s.t4, s.arm, s.onset = t3_ns, t4_ns, arm, bool(onset)
            s.onset_any, s.step = bool(onset if onset_any is None else onset_any), step

    def state_sent(self, pkt: int, t5_ns: int) -> bool:
        """Packet `pkt` (its header seq) left the server. True when a sample is waiting on it, so the
        caller knows the headset should report when it is shown."""
        waiting = False
        for s in self._samples.values():
            if s.t4 is not None and s.pkt is None:
                s.pkt = pkt
                waiting = True
        # every packet's send time is kept: the native app reports each new packet it draws, and the
        # one it draws may be a later packet than the one a sample was first assigned to
        self._sent[pkt] = t5_ns
        while len(self._sent) > 256:
            self._sent.popitem(last=False)
        return waiting

    def shown(self, pkt: int, t6_ms: float, t7_ms: float,
              to_server_ns: Callable[[float], float | None]) -> list[dict]:
        """The headset displayed packet `pkt` (received at t6, on screen at t7). Completes every sample
        waiting on that packet or an earlier one: a later packet shows the same motion, so its frame is
        the first photon of the motion either way, and t5/t6 are that packet's."""
        if pkt not in self._sent:
            return []
        t5 = self._sent[pkt]
        done = [q for q, s in self._samples.items() if s.pkt is not None and s.pkt <= pkt]
        rows = []
        for q in done:
            s = self._samples.pop(q)
            raw = {"t0": s.t0_ms, "t1": s.t1_ms, "t6": t6_ms, "t7": t7_ms}
            mapped = {k: (None if v is None else to_server_ns(v)) for k, v in raw.items()}
            if any(v is not None and mapped[k] is None for k, v in raw.items()):
                self.unmapped += 1
                continue
            t = {k: (None if v is None else int(round(v))) for k, v in mapped.items()}
            t.update(t2=s.t2, t3=s.t3, t4=s.t4, t5=t5)
            seg = segments_ms(t)
            row = {"seq": q, "arm": s.arm, "onset": s.onset, "onset_any": s.onset_any,
                   "step_deg": None if s.step is None else round(float(np.degrees(s.step)), 4), "pkt": pkt,
                   **{k: t[k] for k in STAMPS}, "ms": seg}
            rows.append(row)
            self.completed += 1
            if s.onset:
                for name, v in seg.items():
                    if v is not None:
                        self._window[name].append(v)
        for p in [p for p in self._sent if p <= pkt]:
            del self._sent[p]
        return rows

    def summary(self) -> dict[str, dict]:
        """p50/p95 in ms and the count, per segment, over the last `window` onset samples."""
        out = {}
        for name, w in self._window.items():
            if w:
                a = np.asarray(w)
                out[name] = {"p50": float(np.percentile(a, 50)), "p95": float(np.percentile(a, 95)), "n": len(a)}
        return out


def readout(summary: dict[str, dict]) -> str:
    """One short line for a status display: p50/p95 ms per segment."""
    if not summary:
        return "latency -"
    parts = []
    for name in SEGMENTS:
        s = summary.get(name)
        parts.append(f"{SHORT[name]} {s['p50']:.0f}/{s['p95']:.0f}" if s else f"{SHORT[name]} -")
    n = max(s["n"] for s in summary.values())
    return " ".join(parts) + f" ms (n={n})"
