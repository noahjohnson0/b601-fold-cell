"""quest_sim's teleop loop, headless, driven by a recorded session (quest_sim --record JSONL).

Feeds the recorded frames by their receive time on a virtual 120 Hz clock through the loop's own
pieces (Clutch, Tracker, SimB601Cell, MotionDetector, CellCloth, the packet builders), and reports
(1) wall time per stage, every tick, and (2) for every command the detector tracked as an onset, how
far the arm already sat from it: a command the arm never reaches is a stuck arm, not a latency.

    python scripts/xr_lat/loop_bench.py <record.jsonl> [--from-s 0 --secs 120] [--out x.json]
"""
from __future__ import annotations

import argparse
import gc
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

import quest_sim as QS  # noqa: E402
from foldcell.real_cell import b601, layout  # noqa: E402
from foldcell.teleop import headset_scene as HS  # noqa: E402
from foldcell.teleop import quest as Q  # noqa: E402
from foldcell.teleop.mapping import Clutch, Tracker  # noqa: E402

STAGES = ("input", "track", "command", "advance", "poll", "cloth", "packets")


def tracking_delay(qc, qf, dt, win=1.0, min_speed_deg=5.0, max_lag=0.3):
    """The shift tau (s) that best lines feedback up with the command, qf(t) ~ qc(t - tau), per window
    of `win` s where the command moves at >= min_speed_deg/s on some joint. A slow hand cannot fake
    this the way it fakes a threshold onset: it is the whole trajectory's lag, not a first crossing."""
    n, w, L = len(qc), int(win / dt), int(max_lag / dt)
    out = []
    for s in range(L, n - w, w):
        c = qc[s:s + w]
        if np.degrees(np.abs(np.diff(c, axis=0)).max(0) / dt).max() < min_speed_deg:
            continue
        err = [np.sqrt(((qf[s:s + w] - qc[s - k:s - k + w]) ** 2).mean()) for k in range(L)]
        out.append(int(np.argmin(err)) * dt)
    return np.array(out)


def frames(path, t_from, secs):
    out, t_first = [], None
    for line in open(path):
        if '"type": "frame"' not in line:
            continue
        r = json.loads(line)
        t_first = r["recv_ns"] if t_first is None else t_first
        rel = (r["recv_ns"] - t_first) / 1e9
        if rel < t_from:
            continue
        if secs and rel > t_from + secs:
            break
        try:
            out.append(Q.parse_frame(r["msg"], r["recv_ns"]))
        except Q.FrameError:
            pass
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("rec")
    ap.add_argument("--from-s", type=float, default=0.0)
    ap.add_argument("--secs", type=float, default=0.0)
    ap.add_argument("--max-gap-s", type=float, default=2.0, help="skip idle gaps longer than this")
    ap.add_argument("--gc", choices=("on", "off"), default="on")
    ap.add_argument("--friction-scale", type=float, default=1.0,
                    help="A/B: scale the arm joints' modelled Coulomb friction (b601.DRIVES, est.)")
    ap.add_argument("--out")
    a = ap.parse_args()
    if a.gc == "off":
        gc.disable()
    F = frames(a.rec, a.from_s, a.secs)
    m = QS.scene()
    for n in layout.ARM_NAMES:
        for j in range(1, 7):
            m.dof_frictionloss[m.jnt_dofadr[m.joint(f"{n}_joint{j}").id]] *= a.friction_scale
    d = mujoco.MjData(m)
    bodies = HS.export(m, ROOT / ".scratch" / "lat" / "scene.bin")
    kin = b601.Kin()
    home = {n: np.array(layout.PAGE_POSE[n], float) for n in layout.ARM_NAMES}
    side = {"A": "left", "B": "right"}
    w0 = np.array([dr.w0 for dr in b601.DRIVES])
    track = {n: Tracker(kin, home[n].copy(), max_qd=w0) for n in layout.ARM_NAMES}
    clutch = {n: Clutch() for n in layout.ARM_NAMES}
    going_home = {n: False for n in layout.ARM_NAMES}
    grip = {n: 0.0 for n in layout.ARM_NAMES}
    grip_want = {n: b601.GRIP_TRAVEL for n in layout.ARM_NAMES}
    grip_cmd = {n: b601.GRIP_TRAVEL for n in layout.ARM_NAMES}
    grip_act = {n: m.actuator(f"{n}_grip").id for n in layout.ARM_NAMES}
    for n in layout.ARM_NAMES:
        d.qpos[m.jnt_qposadr[m.joint(f"{n}_gl").id]] = b601.GRIP_TRAVEL
        d.qpos[m.jnt_qposadr[m.joint(f"{n}_gr").id]] = -b601.GRIP_TRAVEL
    arms = QS.Arms(m, d, home)
    cc = QS.CellCloth(m, d)
    cc.step(1 / 120, cc.boxes()[0], grip_want)
    anchor, stick_was, drag = None, False, None

    # issue-time diagnostics: wrap the detector so every tracked onset logs |cmd - feedback|
    onsets = []
    for n, be in arms.backend.items():
        det = be.detector
        orig = det.issue

        def issue(seq, t_ns, q_cmd, det=det, orig=orig, n=n):
            q0 = det._hist[-1].q.copy() if det._hist else None
            held = None if det._held is None else det._held.copy()
            ok = orig(seq, t_ns, q_cmd)
            if ok and det._pending[seq].onset:
                err = np.abs(np.asarray(q_cmd) - q0) / det.threshold
                step = np.abs(np.asarray(q_cmd) - (held if held is not None else q0))
                sd = np.asarray(q_cmd) - (held if held is not None else q0)
                touching = sum(1 for c in d.contact[:d.ncon]
                               for g in (c.geom1, c.geom2) if m.geom(g).name.startswith(f"{n}_"))
                onsets.append(dict(arm=n, seq=seq, t=t_ns, err_lsb3=float(err.max()),
                                   step_deg=float(np.degrees(step.max())), joint=int(np.argmax(step)),
                                   step_vec_deg=np.degrees(sd).round(3).tolist(),
                                   rest_off_deg=np.degrees(np.asarray(q_cmd) - q0).round(3).tolist(),
                                   contacts=touching, grip=float(grip_cmd[n]), motion=None))
            return ok
        det.issue = issue

    dt = 1 / 120
    tick_ns = int(dt * 1e9)
    now = F[0].recv_ns
    k, wall, motions = 0, {s: [] for s in STAGES}, []
    qlog = {n: ([], []) for n in layout.ARM_NAMES}
    i = 0
    while i < len(F):
        if F[i].recv_ns - now > a.max_gap_s * 1e9:
            now = F[i].recv_ns
        while i + 1 < len(F) and F[i + 1].recv_ns <= now:
            i += 1
        T = [time.perf_counter_ns()]
        f = F[i] if F[i].recv_ns <= now else None
        fresh = f is not None and (now - f.recv_ns) < 0.2e9
        if fresh and f.head_pos is not None:
            stick = bool(f.left and f.left.stick_press)
            moved = False
            if anchor is None or (stick and not stick_was):
                anchor, moved = HS.Anchor.in_front(f), True
            stick_was = stick
            if drag is not None:
                h = f.hand(drag[0])
                if h is None or not h.tracked or not h.b:
                    drag = None
                else:
                    anchor, moved = drag[1].update(h.pos, h.quat), True
            if drag is None:
                for hs in ("right", "left"):
                    h = f.hand(hs)
                    if h is not None and h.tracked and h.b:
                        drag = (hs, HS.AnchorDrag(anchor, h.pos, h.quat))
                        break
            if moved:
                for n in layout.ARM_NAMES:
                    clutch[n].engaged = False
                    clutch[n].cell_yaw = anchor.yaw
        T.append(time.perf_counter_ns())
        cmd_seq = {n: None for n in layout.ARM_NAMES}
        for n in layout.ARM_NAMES:
            tr, h = track[n], (f.hand(side[n]) if fresh else None)
            if h is not None and h.a:
                going_home[n], clutch[n].engaged = True, False
            if going_home[n]:
                tr.toward(home[n], dt)
                going_home[n] = bool(np.abs(tr.q - home[n]).max() > 1e-3)
            elif fresh:
                p, R = kin.fk(tr.q)
                target = clutch[n].update(h, f, p, R)
                if target is not None:
                    tr.step(*target, dt)
                    cmd_seq[n] = f.seq
            if h is not None:
                grip[n] = h.trigger
            want, grip_want[n] = QS.finger_target(grip[n], cc.floor(n))
            grip_cmd[n] = QS.slew(grip_cmd[n], want, dt)
            d.ctrl[grip_act[n]] = grip_cmd[n]
        if fresh and f.right is not None and f.right.stick_press:
            cc.reset()
        boxes0 = cc.boxes()[0]
        T.append(time.perf_counter_ns())
        for n in layout.ARM_NAMES:
            arms.backend[n].command(track[n].q, cmd_seq[n], now)
        T.append(time.perf_counter_ns())
        arms.advance(dt, now)
        T.append(time.perf_counter_ns())
        for n in layout.ARM_NAMES:
            qlog[n][0].append(track[n].q.copy())
            qlog[n][1].append(arms.backend[n].plant.sense().q_out.copy())
        for n in layout.ARM_NAMES:
            for mo in arms.backend[n].poll():
                motions.append((n, mo.seq, mo.onset, (mo.t_ns - mo.t_cmd_ns) / 1e6))
        T.append(time.perf_counter_ns())
        cc.step(dt, boxes0, grip_want)
        T.append(time.perf_counter_ns())
        if anchor is not None:
            HS.pose_packet(m, d, bodies, anchor, k)
            HS.cloth_packet(cc.cloth.x, cc.cloth.nx, cc.cloth.ny, anchor, k)
        T.append(time.perf_counter_ns())
        for s, x, y in zip(STAGES, T, T[1:]):
            wall[s].append((y - x) / 1e6)
        now += tick_ns
        k += 1
        if i == len(F) - 1 and F[i].recv_ns <= now - 0.2e9:
            break

    by = {(o["arm"], o["seq"]): o for o in onsets}
    for n, s, onset, ms in motions:
        if (n, s) in by:
            by[(n, s)]["motion"] = ms
    tot = np.sum([wall[s] for s in STAGES], axis=0)
    rep = dict(ticks=k, frames=len(F), gc=a.gc, friction_scale=a.friction_scale,
               wall_ms={s: dict(p50=float(np.median(v)), p95=float(np.percentile(v, 95)),
                                p99=float(np.percentile(v, 99)), max=float(np.max(v))) for s, v in wall.items()},
               total_ms=dict(p50=float(np.median(tot)), p95=float(np.percentile(tot, 95)),
                             p99=float(np.percentile(tot, 99)), max=float(tot.max()),
                             over_8ms=int((tot > 1000 / 120).sum())))
    on = [o for o in onsets if o["motion"] is not None]
    late = [o for o in on if o["motion"] > 100]
    fast = [o for o in on if o["motion"] <= 100]
    rep["onsets"] = dict(n=len(onsets), seen=len(on), timed_out=len(onsets) - len(on), late_100ms=len(late),
                         cmd_to_motion_p50=float(np.median([o["motion"] for o in on])) if on else None,
                         cmd_to_motion_p95=float(np.percentile([o["motion"] for o in on], 95)) if on else None,
                         err_late_p50=float(np.median([o["err_lsb3"] for o in late])) if late else None,
                         err_fast_p50=float(np.median([o["err_lsb3"] for o in fast])) if fast else None)
    td = {}
    for n in layout.ARM_NAMES:
        tau = tracking_delay(np.array(qlog[n][0]), np.array(qlog[n][1]), dt)
        td[n] = dict(windows=len(tau), p50_ms=float(np.median(tau) * 1e3) if len(tau) else None,
                     p95_ms=float(np.percentile(tau, 95) * 1e3) if len(tau) else None)
    rep["tracking_delay"] = td
    print(json.dumps(rep, indent=1))
    if a.out:
        Path(a.out).write_text(json.dumps(dict(rep, onset_rows=onsets), indent=1))


if __name__ == "__main__":
    main()
