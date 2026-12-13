"""Command-to-motion per joint of a B601, by step response: the `command_to_motion` segment of the teleop
latency chain (foldcell.teleop.latency), measured one joint at a time from rest.

    uv run python scripts/b601_step_response.py --backend sim                  # the B601 motor model
    uv run python scripts/b601_step_response.py --backend b601-dm --can can0   # the real arm (CAN: TODO)

For each joint and rep: command the start pose and wait until the arm is at rest, command a step of
--step-deg on that one joint (toward the middle of its range), and poll feedback until the backend's
MotionDetector reports the joint moving past the encoder-noise threshold (t4) or --timeout passes.
t4 - t3 is the sample. The detector, threshold and segment name are the ones the teleop loop uses, so
these numbers line up with the sim's and the headset's.

The real backend is a stub until the arms arrive (arm_backend.TODO_CAN): with --backend b601-dm the
script stops at connect() with that TODO. The sim runs on a simulated clock (no wall time), so its
numbers are the modelled delay at the host's feedback rate.

Output: one JSON file (default results/latency/step_response_<backend>_<UTC stamp>.json) holding the
per-joint p50/p95/max and every sample, with the host manifest and every parameter of the run.
"""
import argparse
import datetime as dt
import json
import platform
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from foldcell.real_cell import b601, layout  # noqa: E402
from foldcell.teleop import arm_backend as AB  # noqa: E402
from foldcell.teleop.latency import SEGMENTS  # noqa: E402

SEGMENT = "command_to_motion"
assert SEGMENT in SEGMENTS


def manifest(args) -> dict:
    """Where and with what this ran: every result names its environment."""
    def git(*a):
        r = subprocess.run(["git", *a], cwd=ROOT, capture_output=True, text=True)
        return r.stdout.strip() if r.returncode == 0 else None

    import mujoco

    return {"platform": platform.platform(), "machine": platform.machine(),
            "python": platform.python_version(), "numpy": np.__version__, "mujoco": mujoco.__version__,
            "commit": git("rev-parse", "HEAD"), "dirty": bool(git("status", "--porcelain")),
            "utc": dt.datetime.now(dt.UTC).isoformat(timespec="seconds"), "argv": sys.argv,
            "params": {k: (str(v) if isinstance(v, Path) else v) for k, v in vars(args).items()}}


class SimRig:
    """One simulated B601 on its own, on a simulated clock: pump(dt) advances physics and time."""

    def __init__(self, gains: str, threshold: float):
        import mujoco

        spec = mujoco.MjSpec.from_string('<mujoco><option timestep="2e-4"/><worldbody/></mujoco>')
        b601.attach(spec, "A_", (0.0, 0.0, 0.0), 0.0, visual=False)
        m = spec.compile()
        d = mujoco.MjData(m)
        self.cell = AB.SimB601Cell(m, d, {"A": np.array(layout.PAGE_POSE["A"], float)}, gains, threshold)
        self.backend = self.cell.backend["A"]
        self.t_ns = 0

    def now(self) -> int:
        return self.t_ns

    def pump(self, dt_s: float) -> None:
        self.cell.advance(dt_s, self.t_ns)
        self.t_ns += int(round(dt_s * 1e9))


class RealRig:
    """The real arm, on the wall clock. TODO(can): everything below connect() is untested until it exists."""

    def __init__(self, channel: str, gains: str, threshold: float):
        import time

        self._time = time
        self.backend = AB.B601DMBackend(channel, gains=gains, threshold=threshold)
        self.backend.connect()   # raises NotImplementedError(TODO_CAN) for now

    def now(self) -> int:
        return self._time.monotonic_ns()

    def pump(self, dt_s: float) -> None:
        self._time.sleep(dt_s)


def settle(rig, q, period_s: float, hold_s: float, limit_s: float) -> bool:
    """Command q every period and pump until the detector has seen the arm at rest for hold_s."""
    rest_since, t_end = None, rig.now() + int(limit_s * 1e9)
    while rig.now() < t_end:
        rig.backend.command(q, None, rig.now())
        rig.pump(period_s)
        rig.backend.poll()
        if rig.backend.detector.at_rest():
            rest_since = rest_since if rest_since is not None else rig.now()
            if rig.now() - rest_since >= hold_s * 1e9:
                return True
        else:
            rest_since = None
    return False


def step(rig, q0, j: int, step_rad: float, seq: int, period_s: float, timeout_s: float):
    """One step on joint j from q0. Returns (ms or None, the joint that moved first)."""
    q = q0.copy()
    q[j] += step_rad
    t3 = rig.backend.command(q, seq, rig.now())
    t_end = t3 + int(timeout_s * 1e9)
    while rig.now() < t_end:
        rig.pump(period_s)
        for mo in rig.backend.poll():
            if mo.seq == seq:
                return (mo.t_ns - mo.t_cmd_ns) / 1e6, mo.joint
        rig.backend.command(q, None, rig.now())  # keep the drives fed, as the host does
    return None, None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--backend", choices=["sim", "b601-dm"], default="sim")
    ap.add_argument("--can", default="can0", help="CAN channel for b601-dm")
    ap.add_argument("--gains", default=b601.DEFAULT_GAINS, choices=sorted(b601.GAINS))
    ap.add_argument("--joints", default="1,2,3,4,5,6", help="1-based, comma separated")
    ap.add_argument("--reps", type=int, default=10)
    ap.add_argument("--step-deg", type=float, default=2.0)
    ap.add_argument("--threshold-lsb", type=float, default=3.0, help="encoder-noise threshold, encoder counts")
    ap.add_argument("--timeout", type=float, default=0.5, help="s to wait for motion")
    ap.add_argument("--out", type=Path)
    args = ap.parse_args()

    threshold = args.threshold_lsb * b601.ENC_LSB
    period = 1.0 / b601.GAINS[args.gains]["hz"]
    try:
        rig = SimRig(args.gains, threshold) if args.backend == "sim" else RealRig(args.can, args.gains, threshold)
    except NotImplementedError as e:
        sys.exit(f"{args.backend}: {e}")

    q0 = np.array(layout.PAGE_POSE["A"], float)
    mid = (b601.LO + b601.HI) / 2
    joints = [int(j) - 1 for j in args.joints.split(",")]
    samples, seq = [], 0
    for j in joints:
        sgn = 1.0 if q0[j] <= mid[j] else -1.0
        for r in range(args.reps):
            if not settle(rig, q0, period, hold_s=0.1, limit_s=5.0):
                samples.append({"joint": j + 1, "rep": r, "ms": None, "note": "never at rest"})
                continue
            ms, first = step(rig, q0, j, sgn * np.radians(args.step_deg), seq, period, args.timeout)
            samples.append({"joint": j + 1, "rep": r, "ms": ms, "first_joint": None if first is None else first + 1})
            seq += 1
            print(f"J{j + 1} rep {r}: {SEGMENT} " + ("timeout" if ms is None else f"{ms:.1f} ms"))

    per_joint = {}
    for j in joints:
        v = np.array([s["ms"] for s in samples if s["joint"] == j + 1 and s["ms"] is not None])
        per_joint[f"J{j + 1}"] = ({"p50": float(np.percentile(v, 50)), "p95": float(np.percentile(v, 95)),
                                   "max": float(v.max()), "n": len(v)} if len(v) else {"n": 0})
    stamp = dt.datetime.now(dt.UTC).strftime("%Y%m%dT%H%M%SZ")
    out = args.out or ROOT / "results" / "latency" / f"step_response_{args.backend}_{stamp}.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({"segment": SEGMENT, "backend": rig.backend.name, "threshold_rad": threshold,
                               "feedback_hz": b601.GAINS[args.gains]["hz"], "per_joint": per_joint,
                               "samples": samples, "manifest": manifest(args)}, indent=1))
    for k, v in per_joint.items():
        print(k, "-" if not v["n"] else f"p50 {v['p50']:.1f} p95 {v['p95']:.1f} max {v['max']:.1f} ms (n={v['n']})")
    print(out)


if __name__ == "__main__":
    main()
