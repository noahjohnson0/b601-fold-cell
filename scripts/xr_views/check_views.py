"""Do the headset's camera views match the policy cameras? And what does each view source cost in lag?

    uv run python scripts/xr_views/check_views.py --push      # pushes a check scene and RESTARTS the app
    uv run python scripts/xr_views/check_views.py             # the app already has the check scene

Ask before running with --push: it restarts the headset app (someone may be wearing it).

Geometry: the headset is given RealCameras' OWN render model (saved by the policy worker, exported to
scene.bin with `foldcell.teleop.views.scene_meta` cameras), the same arm pose and cloth, and asked to
dump its views ({"type":"views_dump"}). The same state is rendered by RealCameras. Per
camera the two frames are compared on their edges (lighting and shading differ by design): the
shift between them by phase correlation (px, sub-pixel), and the normalised correlation of the edge
maps at zero shift. Then the policy-exact stream is dumped the same way (its JPEGs, decoded on the
headset) as a check of the stream path's orientation and crop.

Frame rate: the app's frame intervals (perf reports) with no views, then with each source.

Lag: with the arms swinging (a scripted joint sinusoid, no operator), each source runs for --secs
and the app's vshown reports give each view's display lag behind the scene showing the same pose
packet (`dt`, headset clock). A view's hand-to-photon is the scene's (foldcell.teleop.latency) + dt.

Writes results/views/views_check.json and side-by-side PNGs next to it.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import platform
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from foldcell.real_cell import b601, layout as L  # noqa: E402
from foldcell.teleop import cloth_rt as CR  # noqa: E402
from foldcell.teleop import headset_scene as HS  # noqa: E402
from foldcell.teleop import quest as Q  # noqa: E402
from foldcell.teleop import views as VW  # noqa: E402

PKG = "dev.foldcell.quest"
FILES = f"/sdcard/Android/data/{PKG}/files"
OUT = ROOT / "results" / "views"
STATES = {"page_pose": L.PAGE_POSE, "seeed_start": {"A": L.SEEED_START, "B": L.SEEED_START}}


def adb(*a, check=True, capture=False):
    exe = shutil.which("adb") or sys.exit("adb not found")
    return subprocess.run([exe, *a], check=check, capture_output=capture, text=capture)


def edges(img: np.ndarray) -> np.ndarray:
    g = img[..., :3].astype(float).mean(-1)
    gx = np.zeros_like(g)
    gy = np.zeros_like(g)
    gx[:, 1:-1] = g[:, 2:] - g[:, :-2]
    gy[1:-1] = g[2:] - g[:-2]
    return np.hypot(gx, gy)


def shift(a: np.ndarray, b: np.ndarray) -> tuple[float, float, float]:
    """(dx, dy) that moves b onto a, by phase correlation with a parabolic sub-pixel peak; and the peak."""
    A, B = np.fft.fft2(a - a.mean()), np.fft.fft2(b - b.mean())
    r = A * np.conj(B)
    c = np.fft.ifft2(r / (np.abs(r) + 1e-9)).real
    iy, ix = np.unravel_index(np.argmax(c), c.shape)
    h, w = c.shape

    def sub(cm, c0, cp):
        d = cm - 2 * c0 + cp
        return 0.0 if abs(d) < 1e-12 else 0.5 * (cm - cp) / d

    dy = iy + sub(c[(iy - 1) % h, ix], c[iy, ix], c[(iy + 1) % h, ix])
    dx = ix + sub(c[iy, (ix - 1) % w], c[iy, ix], c[iy, (ix + 1) % w])
    dy = dy - h if dy > h / 2 else dy
    dx = dx - w if dx > w / 2 else dx
    return float(dx), float(dy), float(c[iy, ix])


def ncc(a, b) -> float:
    a, b = a - a.mean(), b - b.mean()
    return float((a * b).sum() / (np.sqrt((a * a).sum() * (b * b).sum()) + 1e-12))


def compare(head: np.ndarray, ref: np.ndarray, bars: tuple[int, int]) -> dict:
    """Edges inside the picture only (the letterbox bars are black in both)."""
    top, bottom = bars
    ea, eb = edges(ref)[top:ref.shape[0] - bottom], edges(head)[top:head.shape[0] - bottom]
    dx, dy, peak = shift(ea, eb)
    return dict(dx_px=round(dx, 3), dy_px=round(dy, 3), phase_peak=round(peak, 4), edge_ncc=round(ncc(ea, eb), 4),
                mean_abs_rgb=round(float(np.abs(head[..., :3].astype(float) - ref[..., :3]).mean()), 2))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--push", action="store_true", help="push the check scene and restart the app")
    ap.add_argument("--secs", type=float, default=20.0, help="lag measurement per source")
    ap.add_argument("--udp-port", type=int, default=8444)
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)

    cloth = CR.Cloth(centre=L.CLOTH_HOME[:2], yaw=L.CLOTH_HOME[2])
    tris = VW.grid_tris(cloth.nx, cloth.ny)
    raw = VW.PolicyStream(cloth.x, tris, CR.THICKNESS, raw=True)
    jpg = VW.PolicyStream(cloth.x, tris, CR.THICKNESS)
    tmp = Path(tempfile.mkdtemp(dir=ROOT / ".scratch"))
    info = raw.save_model(tmp / "rc.mjb")
    m = mujoco.MjModel.from_binary_path(str(tmp / "rc.mjb"))
    d = mujoco.MjData(m)
    names = {n: m.jnt_qposadr[m.joint(n).id] for n in raw.info["joints"]}
    mujoco.mj_forward(m, d)
    bin_ = tmp / "scene.bin"
    bodies = HS.export(m, bin_)
    VW.scene_meta(m, d, bodies, {}, tmp / "scene.txt")
    if args.push:
        adb("push", "-q", str(bin_), f"{FILES}/scene.bin")
        adb("push", "-q", str(tmp / "scene.txt"), f"{FILES}/scene.txt")
        adb("shell", "am", "force-stop", PKG)
        adb("shell", "am", "start", "-n", f"{PKG}/android.app.NativeActivity", capture=True)
        print("check scene pushed, app restarted")

    anchor = HS.Anchor(0.0, np.array([0.0, 0.0, 1.0]))
    server = Q.QuestServer("0.0.0.0", 0, None, None, udp_port=args.udp_port)
    seq = 0
    record = dict(script="scripts/xr_views/check_views.py", when=time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                  mac=dict(os=platform.platform(), python=platform.python_version(),
                           mujoco=mujoco.__version__),
                  commit=subprocess.run(["git", "-C", str(ROOT), "rev-parse", "HEAD"], capture_output=True,
                                        text=True).stdout.strip(),
                  dirty=bool(subprocess.run(["git", "-C", str(ROOT), "status", "--porcelain", "foldcell", "scripts",
                                             "quest_app"], capture_output=True, text=True).stdout.strip()),
                  real_cell=dict(rev=raw.info["rev"], dirty=raw.info["dirty"], spec=raw.info["spec"],
                                 gl=raw.info["gl"], render_model=info),
                  headset=dict(fingerprint=adb("shell", "getprop", "ro.build.fingerprint", capture=True).stdout.strip(),
                               apk_sha256=hashlib.sha256((ROOT / "quest_app/app/build/outputs/apk/debug/app-debug.apk")
                                                         .read_bytes()).hexdigest()),
                  cloth=dict(nx=cloth.nx, ny=cloth.ny, thickness=CR.THICKNESS), anchor=dict(yaw=0.0, origin=[0, 0, 1]))

    def send_state(q: dict):
        nonlocal seq
        for k, v in q.items():
            d.qpos[names[k]] = v
        mujoco.mj_kinematics(m, d)
        server.send_state(HS.pose_packet(m, d, bodies, anchor, seq))
        server.send_bytes(HS.cloth_packet(cloth.x, cloth.nx, cloth.ny, anchor, seq))
        seq += 1

    def qstate(arms: dict, t: float = 0.0, amp: float = 0.0) -> dict:
        q = {}
        for n in L.ARM_NAMES:
            for i, (j, v) in enumerate(zip(b601.JOINTS, arms[n])):
                q[f"{n}_{j}"] = v + (amp * np.sin(2 * np.pi * 0.5 * t + i) if i < 4 else 0.0)
            q[f"{n}_gl"], q[f"{n}_gr"] = 0.02, -0.02
        return q

    def options(**o):
        server.send_bytes(json.dumps({"type": "options_set", "options": o}).encode())

    def hold(q, secs, policy=False):
        t_end = time.monotonic() + secs
        while time.monotonic() < t_end:
            send_state(q)
            if policy:
                fr, _ = jpg.render(q, cloth.x)
                for i, c in enumerate(VW.CAMERAS):
                    server.send_bytes(VW.image_packet(seq - 1, i, fr[c], 224, 224))
            for msg in server.messages():
                if msg.get("type") == "views_dump":
                    return msg
            time.sleep(1 / 60)
        return None

    def dump(q, tag, policy=False) -> dict:
        hold(q, 1.5, policy)
        server.send_bytes(json.dumps({"type": "views_dump", "tag": tag}).encode())
        msg = None
        for _ in range(20):
            msg = hold(q, 0.25, policy) or msg
            if msg:
                break
        if not msg:
            sys.exit(f"no views_dump reply for {tag}")
        out = {}
        for c in VW.CAMERAS:
            adb("pull", f"{FILES}/views_{c}.rgba", str(tmp / f"{c}.rgba"), capture=True)
            adb("pull", f"{FILES}/views_{c}.txt", str(tmp / f"{c}.txt"), capture=True)
            meta = dict(ln.split(" ", 1) for ln in (tmp / f"{c}.txt").read_text().splitlines())
            w, h = int(meta["w"]), int(meta["h"])
            out[c] = np.frombuffer((tmp / f"{c}.rgba").read_bytes(), np.uint8).reshape(h, w, 4)[..., :3]
        return out

    with server:
        print("waiting for the headset ...")
        t0 = time.monotonic()
        while not server.stats().connected:
            if time.monotonic() - t0 > 60:
                sys.exit("no headset after 60 s")
            time.sleep(0.2)
        options(**{"views.source": "headset", "views.crop": "policy", "view.high": 1, "view.left_wrist": 1,
                   "view.right_wrist": 1})
        geo = {}
        for sname, arms in STATES.items():
            q = qstate(arms)
            ref, _ = raw.render(q, cloth.x)
            for src in ("headset", "policy"):
                options(**{"views.source": src})
                head = dump(q, f"{sname}/{src}", policy=src == "policy")
                rows = {}
                for c in VW.CAMERAS:
                    crop = VW._crop(c)
                    ph = 224 if crop == "center" else round(224 * 9 / 16)
                    bars = ((224 - ph) // 2, 224 - ph - (224 - ph) // 2)
                    rows[c] = compare(head[c], ref[c], bars)
                    Image.fromarray(np.hstack([ref[c], head[c]])).resize((896, 448), Image.NEAREST).save(
                        OUT / f"views_check_{sname}_{src}_{c}.png")
                geo[f"{sname}/{src}"] = rows
                print(sname, src, json.dumps(rows))
        record["geometry"] = geo
        # lag: arms swinging, each source in turn
        lag = {}
        for src in ("off", "headset", "policy"):     # off: no views, the frame-rate baseline
            on = 0 if src == "off" else 1
            options(**{"views.source": "headset" if src == "off" else src, "view.high": on, "view.left_wrist": on,
                       "view.right_wrist": on})
            server.messages()
            t_start = time.monotonic()
            dts = {c: [] for c in VW.CAMERAS}
            mac, perf = [], []
            while time.monotonic() - t_start < args.secs:
                q = qstate(L.PAGE_POSE, time.monotonic() - t_start, amp=0.25)
                send_state(q)
                if src == "policy":
                    fr, ms = jpg.render(q, cloth.x)
                    mac.append(ms)
                    for i, c in enumerate(VW.CAMERAS):
                        server.send_bytes(VW.image_packet(seq - 1, i, fr[c], 224, 224))
                for msg in server.messages():
                    if msg.get("type") == "vshown" and msg.get("src") == src:
                        dts[msg["cam"]].append(float(msg["dt"]))
                    elif msg.get("type") == "perf" and time.monotonic() - t_start > 3:   # skip the switch-over
                        perf.append(msg)
                time.sleep(max(0.0, 1 / 90 - 0.0))
            lag[src] = {c: dict(n=len(v), p50=float(np.percentile(v, 50)) if v else None,
                                p95=float(np.percentile(v, 95)) if v else None) for c, v in dts.items()}
            if perf:
                lag[src]["app_frame_ms"] = dict(mean=float(np.mean([p["mean_ms"] for p in perf])),
                                                p95_max=float(max(p["p95_ms"] for p in perf)),
                                                max=float(max(p["max_ms"] for p in perf)), reports=len(perf))
            if mac:
                a = np.array([[x["render"], x["encode"], x["call"]] for x in mac])
                lag[src]["mac_ms"] = dict(render_p50=float(np.median(a[:, 0])), encode_p50=float(np.median(a[:, 1])),
                                          call_p50=float(np.median(a[:, 2])), n=len(a))
            print(src, json.dumps(lag[src]))
        record["lag_dt_ms"] = lag
        record["note"] = ("dt: view on screen minus the scene showing the same pose packet, headset clock. "
                          "policy source: pose packets and frames sent from one loop, so dt includes the Mac's "
                          "render (call_p50) and the wire; headset source: up to one round-robin turn.")
    raw.close()
    jpg.close()
    (OUT / "views_check.json").write_text(json.dumps(record, indent=1) + "\n")
    shutil.rmtree(tmp)
    print("wrote", (OUT / "views_check.json").relative_to(ROOT))


if __name__ == "__main__":
    main()
