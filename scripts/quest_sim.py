"""Drive the two simulated B601 arms of the real cell with the Quest controllers, live, and see them
in the headset over passthrough.

    uv run mjpython scripts/quest_sim.py          # macOS needs mjpython for the viewer
    uv run mjpython scripts/quest_sim.py --no-push    # headset already has this scene.bin
    uv run mjpython scripts/quest_sim.py --record .scratch/quest/sim.jsonl   # + one row per latency sample

At start it exports the arm meshes, pushes them to the app over adb and restarts the app. The cell
appears in front of you at about desk height. Hold B or Y and move that controller to carry the cell:
it follows your hand and turns with your wrist about the vertical. LEFT thumbstick click re-places it
in front of where you look.
Hold a grip to move that side's arm: left hand -> left arm (A), right hand -> right arm (B). Let go to
reposition your hand, grab again to continue. Trigger closes the gripper. A / X sends that arm home.

Three 4 cm cubes (red, green, blue) sit on the bench, in real contact: the finger pads squeeze with
the gripper's force limit and friction holds what they squeeze, so both grippers can hold, pass or
fight over the same cube. RIGHT thumbstick click puts the cubes back.

The arms are driven, not posed: the tracker's joint path (each joint capped at its motor's no-load
speed) goes to the B601 drive model, foldcell.real_cell.b601 Plant/Controller: the host sends q_ref,
qd_ref and a gravity feed-forward at 500 Hz, and each Damiao drive runs a PD on its own encoder,
clipped to its peak torque and torque-speed line, every 0.2 ms physics step. So the arms lag, sag
and stall as that model predicts (its friction, damping and inertia figures are estimates, not
measured on the real arms). The fingers are Seeed's slides on a force-limited position
servo, slewed at the published finger speed (b601 GRIP_*, FINGER_SPEED). Contact: finger pads,
cubes, bench.

The whole real cell is drawn (foldcell.real_cell.fixtures: table, mast and overhead camera, PSUs, e-stop,
trays, cables, hub, laptop, lamp, wrist cameras on the grippers); the room floor is hidden over
passthrough by default (menu: Cell parts shown).

LEFT menu button: the options menu (point a controller, pull its trigger): camera views, cell parts,
re-place the cell, reset cloth and cubes, arms home. While it is open the arms hold.
Camera panels (foldcell.teleop.views): the HIGH and both WRIST policy cameras, rendered in the headset
or streamed policy-exact from the Mac (RealCameras, in a worker process). With the menu closed:
RIGHT stick left/right cycles which views show, up/down the panel size; LEFT stick left/right the
layout (near the cell / on the left wrist / fixed in the room). Choices persist in the app's
options.json; --options pushes one.

Latency: the arms are foldcell.teleop.arm_backend SimB601Backends, and each command made from a headset
frame is timed from the pose sample to the first frame showing the arm move (foldcell.teleop.latency). The
status line ends with p50/p95 of the four segments; --record writes every sample as a JSONL row.
"""
import argparse
import shutil
import subprocess
import sys
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from foldcell.real_cell import b601, fixtures, layout  # noqa: E402
from foldcell.teleop import cloth_rt as CR  # noqa: E402
from foldcell.teleop import headset_scene as HS  # noqa: E402
from foldcell.teleop import quest as Q  # noqa: E402
from foldcell.teleop.mapping import Clutch, Tracker  # noqa: E402
from foldcell.teleop import arm_backend as AB  # noqa: E402
from foldcell.teleop import latency as LT  # noqa: E402
from foldcell.teleop import views as VW  # noqa: E402

PKG = "dev.foldcell.quest"


def push_scene(path: Path, options: Path | None = None) -> None:
    """scene.bin and scene.txt (its bodies' groups and the policy cameras, foldcell.teleop.views), and
    options.json if given (otherwise the app keeps its own, which the menu saves), then restart."""
    adb = shutil.which("adb")
    if not adb or b"\tdevice" not in subprocess.run([adb, "devices"], capture_output=True).stdout:
        print("no headset on adb: not pushing the scene (the app keeps the one it has)")
        return
    files = f"/sdcard/Android/data/{PKG}/files"
    subprocess.run([adb, "shell", "mkdir", "-p", files], check=True)
    subprocess.run([adb, "push", "-q", str(path), f"{files}/scene.bin"], check=True)
    subprocess.run([adb, "push", "-q", str(path.with_name("scene.txt")), f"{files}/scene.txt"], check=True)
    if options is not None:
        subprocess.run([adb, "push", "-q", str(options), f"{files}/options.json"], check=True)
    subprocess.run([adb, "shell", "am", "force-stop", PKG], check=True)
    subprocess.run([adb, "shell", "am", "start", "-n", f"{PKG}/android.app.NativeActivity"], check=True,
                   capture_output=True)
    print(f"scene pushed ({path.stat().st_size / 1e6:.1f} MB), app restarted")


CUBE = 0.02  # half size, m
# Direct contact stiffness/damping (N/m, N s/m) for cubes and pads. MuJoCo's default solref scales with
# body mass, so a 30 g cube is mush against the gripper's ~46 N and the pads squeeze through it.
CONTACT_SOLREF = (-20000.0, -60.0)
# beside the washcloth (layout.CLOTH_HOME, 30 cm square), not under it
CUBES = (("red", (0.9, 0.15, 0.15), (0.22, 0.205)), ("green", (0.15, 0.75, 0.25), (0.32, 0.205)),
         ("blue", (0.15, 0.35, 0.9), (0.27, -0.205)))


class CellCloth:
    """The real-time washcloth (foldcell.teleop.cloth_rt) in this cell: its colliders read from MuJoCo
    each tick (bench, breadboards, cubes, the four finger pads), and the pinch rule per gripper.

    A gripper pinches when its pads are within PINCH_GAP of each other and still closing: whatever
    cloth is between them is carried in the pads' frame, and the finger servo is held at the cloth's
    thickness (the fingers stop on the cloth, as they would on the real one). Opening the trigger
    releases it."""

    PINCH_GAP = 0.012   # m between pad faces
    PAD_MU = 0.9

    def __init__(self, m, d):
        self.m, self.d = m, d
        cx, cy, yaw = layout.CLOTH_HOME
        self.cloth = CR.Cloth(centre=(cx, cy), yaw=yaw)
        I = np.eye(3)
        bx, by = layout.BOARDS["x"], layout.BOARDS["y"]
        self.static = [CR.Box(np.array(layout.BENCH_CENTRE, float), I, np.array(layout.BENCH_HALF, float), 0.6),
                       CR.Box(np.array([(bx[0] + bx[1]) / 2, (by[0] + by[1]) / 2, layout.BASE_Z - 0.0125]), I,
                              np.array([(bx[1] - bx[0]) / 2, (by[1] - by[0]) / 2, 0.0125]), 0.6)]
        self.cube_geoms = [next(g for g in range(m.ngeom) if m.geom_bodyid[g] == m.body(f"cube_{n}").id)
                           for n, _, _ in CUBES]
        self.pads = {n: (m.geom(f"{n}_pad_l").id, m.geom(f"{n}_pad_r").id) for n in layout.ARM_NAMES}
        self.pinched = {n: False for n in layout.ARM_NAMES}
        self.ms = 0.0

    def _geom_box(self, g, mu):
        return CR.Box(self.d.geom_xpos[g].copy(), self.d.geom_xmat[g].reshape(3, 3).copy(),
                      self.m.geom_size[g].copy(), mu)

    def _pinch_box(self, n):
        gl, gr = self.pads[n]
        R = self.d.geom_xmat[gl].reshape(3, 3).copy()
        c = (self.d.geom_xpos[gl] + self.d.geom_xpos[gr]) / 2
        h = self.m.geom_size[gl]
        gap = max(0.0, abs(float(R[:, 0] @ (self.d.geom_xpos[gl] - self.d.geom_xpos[gr]))) - 2 * h[0])
        return CR.Box(c, R, np.array([gap / 2, h[1], h[2]]), -1.0), gap

    def boxes(self):
        """Fixed order: static, cubes, pads (A l, A r, B l, B r), pinch frames (A, B)."""
        out = list(self.static) + [self._geom_box(g, 0.6) for g in self.cube_geoms]
        for n in layout.ARM_NAMES:
            out += [self._geom_box(g, self.PAD_MU) for g in self.pads[n]]
        gaps = {}
        for n in layout.ARM_NAMES:
            b, gaps[n] = self._pinch_box(n)
            out.append(b)
        return out, gaps

    def pinch_index(self, k):
        return len(self.static) + len(self.cube_geoms) + 2 * len(layout.ARM_NAMES) + k

    def step(self, dt, boxes0, grip_want: dict):
        """Advance the cloth over dt with the colliders moving from boxes0 (taken before the physics
        step) to now; then update the pinches. grip_want: commanded finger opening per arm."""
        boxes1, gaps = self.boxes()
        t0 = time.perf_counter()
        self.cloth.step(dt, boxes0, boxes1)
        for k, n in enumerate(layout.ARM_NAMES):
            closing = grip_want[n] < b601.GRIP_TRAVEL * 0.5
            if self.pinched[n] and not closing:
                self.cloth.release(k)
                self.pinched[n] = False
            elif not self.pinched[n] and closing and gaps[n] < self.PINCH_GAP:
                self.pinched[n] = self.cloth.pinch(k, self.pinch_index(k), boxes1[self.pinch_index(k)]) > 0
        self.ms = 1000 * (time.perf_counter() - t0)
        return boxes1

    def floor(self, n) -> float:
        """Lowest finger opening while pinching: pad faces a cloth thickness apart per finger."""
        return CR.THICKNESS if self.pinched[n] else 0.0

    def reset(self):
        for k in range(len(layout.ARM_NAMES)):
            self.cloth.release(k)
        self.pinched = {n: False for n in layout.ARM_NAMES}
        self.cloth.reset()


def finger_target(trigger: float, floor: float) -> tuple[float, float]:
    """(servo target, commanded opening) for one arm's fingers, m of travel per finger: the trigger
    closes them, and while the cloth is pinched they stop at `floor` (CellCloth.floor)."""
    asked = (1.0 - trigger) * b601.GRIP_TRAVEL
    return max(asked, floor), asked


def slew(cmd: float, want: float, dt: float) -> float:
    """The finger servo target moved toward `want` at the real finger speed."""
    step = b601.FINGER_SPEED * dt
    return cmd + float(np.clip(want - cmd, -step, step))


def draw_cloth(scn, x: np.ndarray, n: int, every: int = 2, rgb=(0.55, 0.75, 0.95)):
    """The cloth in the Mac viewer's user scene, as triangles on every `every`-th grid vertex."""
    g = x.reshape(n, n, 3)[::every, ::every]
    k = g.shape[0]
    scn.ngeom = 0
    rgba = np.array([*rgb, 1.0], np.float32)
    for i in range(k - 1):
        for j in range(k - 1):
            for a, b, c in ((g[i, j], g[i + 1, j], g[i + 1, j + 1]), (g[i, j], g[i + 1, j + 1], g[i, j + 1])):
                if scn.ngeom >= scn.maxgeom:
                    return
                u, v = b - a, c - a
                nr = np.cross(u, v)
                nr /= np.linalg.norm(nr) + 1e-12
                mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_TRIANGLE, np.ones(3), a,
                                    np.column_stack([u, v, nr]).ravel(), rgba)
                scn.ngeom += 1


def rounded_slab(hx: float, hy: float, hz: float, r: float, seg: int = 8) -> str:
    """Vertices of a box with rounded vertical edges (radius r), centred at 0, for a MuJoCo mesh.
    Convex, so MuJoCo's hull is exact for collision and the headset draws the same shape."""
    pts = []
    for cx, cy, a0 in ((hx - r, hy - r, 0), (-hx + r, hy - r, 90), (-hx + r, -hy + r, 180), (hx - r, -hy + r, 270)):
        for k in range(seg + 1):
            a = np.radians(a0 + 90 * k / seg)
            pts.append((cx + r * np.cos(a), cy + r * np.sin(a)))
    return " ".join(f"{x:.5f} {y:.5f} {z:.5f}" for x, y in pts for z in (-hz, hz))


def b601_dt() -> float:
    """The physics step the drive model is built for (`foldcell.real_cell.scene.DT`): the wrist PD's kd
    over its small inertia is too stiff for an explicit step much longer than this."""
    return 2e-4


# Both arms' drives on (m, d), one SimB601Backend each (arms.backend[name]): `advance(dt, t_ns)`
# integrates dt of physics with the joint reference swept from the last command to the new one, each
# motor in the loop every step, and stamps the encoder feedback for the latency chain.
Arms = AB.SimB601Cell


def scene(groups: dict | None = None) -> mujoco.MjModel:
    """The cell. `groups`, when given, is filled with {body name: group} of the fixtures."""
    bx0, bx1 = layout.BOARDS["x"]
    by0, by1 = layout.BOARDS["y"]
    cx, cy, cz = layout.BENCH_CENTRE
    hx, hy, hz = layout.BENCH_HALF
    spec = mujoco.MjSpec.from_string(f"""
<mujoco>
  <option timestep="{b601_dt()}" cone="elliptic" impratio="10" noslip_iterations="4"/>
  <visual><headlight diffuse="0.6 0.6 0.6" ambient="0.45 0.45 0.45" specular="0.1 0.1 0.1"/></visual>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.95 0.96 0.98" rgb2="0.78 0.82 0.88" width="256" height="256"/>
    <mesh name="boards" vertex="{rounded_slab((bx1 - bx0) / 2, (by1 - by0) / 2, 0.0125, 0.06)}"/>
    <mesh name="bench" vertex="{rounded_slab(hx, hy, hz, 0.03)}"/>
  </asset>
  <worldbody>
    <light pos="0 0 2" dir="0 0 -1" diffuse="0.6 0.6 0.6"/>
    <light pos="-1 0.8 1.5" dir="1 -0.8 -1.5" diffuse="0.4 0.4 0.4" directional="true"/>
    <geom type="mesh" mesh="boards" pos="{(bx0 + bx1) / 2} {(by0 + by1) / 2} {layout.BASE_Z - 0.0125}"
          rgba="0.07 0.07 0.075 1"/>
    <geom type="mesh" mesh="bench" pos="{cx} {cy} {cz}" rgba="0.02 0.02 0.022 1"/>
    {"".join(f'<body name="cube_{n}" pos="{x} {y} {CUBE}"><freejoint/><geom type="box" size="{CUBE} {CUBE} {CUBE}" '
             f'rgba="{r} {g} {b} 1" mass="0.03" friction="1.2 0.02 0.001" condim="4" '
             f'solref="{CONTACT_SOLREF[0]} {CONTACT_SOLREF[1]}"/></body>'
             for n, (r, g, b), (x, y) in CUBES)}
  </worldbody>
</mujoco>""")
    for name, base, yaw in zip(layout.ARM_NAMES, layout.BASES, layout.YAWS):
        b601.attach(spec, f"{name}_", base, yaw)
        for g in ("pad_l", "pad_r"):  # the fingertip pads touch cubes (finger envelopes overlap each other)
            geom = spec.geom(f"{name}_{g}")
            geom.contype = geom.conaffinity = 1
            geom.friction = [1.5, 0.02, 0.001]
            geom.condim = 4
            geom.solref = list(CONTACT_SOLREF)
    g = fixtures.add(spec, boxes=False)  # the rest of the real cell (visual): table, mast, power, cables, wrist cameras
    if groups is not None:
        groups.update(g)
    return spec.compile()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scale", type=float, default=1.0, help="arm motion per hand motion")
    ap.add_argument("--max-qd", type=float, default=None,
                    help="joint speed cap, rad/s (default: each motor's no-load speed)")
    ap.add_argument("--udp-port", type=int, default=8444)
    ap.add_argument("--port", type=int, default=8443)
    ap.add_argument("--no-push", action="store_true", help="don't push scene.bin / restart the app")
    ap.add_argument("--record", type=Path, help="append raw messages and latency rows to this JSONL file")
    ap.add_argument("--options", type=Path, help="push this options.json to the headset (camera panels, hidden parts)")
    args = ap.parse_args()

    groups: dict = {}
    m = scene(groups)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    scene_bin = ROOT / ".scratch" / "quest" / "scene.bin"
    bodies = HS.export(m, scene_bin)
    VW.scene_meta(m, d, bodies, groups, scene_bin.with_name("scene.txt"))
    if not args.no_push:
        push_scene(scene_bin, args.options)
    anchor = None
    stick_was = False
    drag = None  # (hand side, HS.AnchorDrag) while B / Y is held
    seq = 0
    kin = b601.Kin()
    home = {n: np.array(layout.PAGE_POSE[n], float) for n in layout.ARM_NAMES}
    gadr = {n: [m.jnt_qposadr[m.joint(f"{n}_g{s}").id] for s in "lr"] for n in layout.ARM_NAMES}
    side = {"A": "left", "B": "right"}
    w0 = np.array([dr.w0 for dr in b601.DRIVES])
    max_qd = w0 if args.max_qd is None else np.minimum(w0, args.max_qd)
    track = {n: Tracker(kin, home[n].copy(), max_qd=max_qd) for n in layout.ARM_NAMES}
    clutch = {n: Clutch(scale=args.scale) for n in layout.ARM_NAMES}
    going_home = {n: False for n in layout.ARM_NAMES}
    grip = {n: 0.0 for n in layout.ARM_NAMES}
    grip_want = {n: b601.GRIP_TRAVEL for n in layout.ARM_NAMES}

    cubes = [m.body(f"cube_{n}").id for n, _, _ in CUBES]
    cq = {b: m.jnt_qposadr[m.body_jntadr[b]] for b in cubes}
    cv = {b: m.jnt_dofadr[m.body_jntadr[b]] for b in cubes}
    grip_act = {n: m.actuator(f"{n}_grip").id for n in layout.ARM_NAMES}
    # finger servo target, slewed at the real gripper's finger speed: an instant step lets the light
    # fingers reach metres per second and tunnel through a cube within one physics step
    grip_cmd = {n: b601.GRIP_TRAVEL for n in layout.ARM_NAMES}
    rstick_was = False

    def reset_cubes():
        for b, (_, _, (x, y)) in zip(cubes, CUBES):
            d.qpos[cq[b]:cq[b] + 7] = (x, y, CUBE, 1, 0, 0, 0)
            d.qvel[cv[b]:cv[b] + 6] = 0

    for n in layout.ARM_NAMES:  # start at home with the fingers open
        d.qpos[gadr[n][0]], d.qpos[gadr[n][1]] = b601.GRIP_TRAVEL, -b601.GRIP_TRAVEL
    arms = Arms(m, d, home)
    cell_cloth = CellCloth(m, d)
    cell_cloth.step(1 / 120, cell_cloth.boxes()[0], {n: b601.GRIP_TRAVEL for n in layout.ARM_NAMES})  # jit

    ip = Q.lan_ip()
    host = __import__("socket").gethostname().removesuffix(".local") + ".local"
    cert, key = Q.ensure_cert(ROOT / ".scratch" / "quest", [i for i in [ip, "127.0.0.1"] if i], [host, "localhost"])
    server = Q.QuestServer("0.0.0.0", args.port, Q.ssl_context(cert, key), args.record, udp_port=args.udp_port)
    views = VW.HeadsetViews(m, cell_cloth.cloth.nx, cell_cloth.cloth.ny, CR.THICKNESS, server.send_bytes)

    with server, mujoco.viewer.launch_passive(m, d, show_left_ui=False, show_right_ui=False) as v:
        v.cam.lookat[:] = (0.2, 0.0, 0.1)
        v.cam.distance, v.cam.azimuth, v.cam.elevation = 1.3, 0.0, -28.0
        print(f"waiting for the headset (UDP {server.udp_port}, or https://{ip}:{args.port}/)")
        last, last_print = time.monotonic(), 0.0
        while v.is_running():
            now = time.monotonic()
            dt, last = min(now - last, 0.05), now
            f = server.latest()
            fresh = f is not None and (time.monotonic_ns() - f.recv_ns) < 0.2e9
            # the app's options menu (quest_app menu.cpp): its actions, and while it is open the
            # controllers point at it, so they drive nothing here
            for msg in server.messages():
                views.on_message(msg)
                if msg.get("type") == "action":
                    act = msg.get("name")
                    if act == "replace" and fresh and f.head_pos is not None:
                        anchor = HS.Anchor.in_front(f)
                        for n in layout.ARM_NAMES:
                            clutch[n].engaged = False
                            clutch[n].cell_yaw = anchor.yaw
                    elif act == "reset":
                        reset_cubes()
                        cell_cloth.reset()
                    elif act == "home":
                        for n in layout.ARM_NAMES:
                            going_home[n], clutch[n].engaged = True, False
                    print(f"\nmenu: {act}")
            if fresh and f.menu:
                for n in layout.ARM_NAMES:
                    clutch[n].engaged = False
                drag = None
                fresh = False  # arms hold, grippers keep their opening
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
                            server.haptic(hs, 0.3, 30)
                            break
                if moved:
                    for n in layout.ARM_NAMES:
                        clutch[n].engaged = False
                        clutch[n].cell_yaw = anchor.yaw
            cmd_seq = {n: None for n in layout.ARM_NAMES}  # input seq a command came from, for the latency chain
            for n in layout.ARM_NAMES:
                tr, h = track[n], (f.hand(side[n]) if fresh else None)
                was = clutch[n].engaged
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
                    if clutch[n].engaged and not was:
                        server.haptic(side[n], 0.6, 40)
                if h is not None:
                    grip[n] = h.trigger
                want, grip_want[n] = finger_target(grip[n], cell_cloth.floor(n))
                grip_cmd[n] = slew(grip_cmd[n], want, dt)
                d.ctrl[grip_act[n]] = grip_cmd[n]

            if fresh and f.right is not None:
                if f.right.stick_press and not rstick_was:
                    reset_cubes()
                    cell_cloth.reset()
                rstick_was = f.right.stick_press
            boxes0 = cell_cloth.boxes()[0]
            t3 = time.monotonic_ns()
            for n in layout.ARM_NAMES:
                arms.backend[n].command(track[n].q, cmd_seq[n], t3)
            arms.advance(dt, t3)
            for n in layout.ARM_NAMES:
                for mo in arms.backend[n].poll():
                    server.mark_motion(mo.seq, mo.t_cmd_ns, mo.t_ns, n, mo.onset, mo.onset_any, mo.step)
            cell_cloth.step(dt, boxes0, grip_want)
            for b in cubes:
                if d.xpos[b][2] < -0.3:  # fell off the table
                    reset_cubes()
                    break
            if cell_cloth.cloth.x[:, 2].mean() < -0.3:
                cell_cloth.reset()
            if seq % 3 == 0:
                with v.lock():
                    draw_cloth(v.user_scn, cell_cloth.cloth.x, cell_cloth.cloth.nx)
            v.sync()
            if anchor is not None:
                server.send_state(HS.pose_packet(m, d, bodies, anchor, seq))
                server.send_bytes(HS.cloth_packet(cell_cloth.cloth.x, cell_cloth.cloth.nx, cell_cloth.cloth.ny,
                                                  anchor, seq))
                views.snapshot(d, cell_cloth.cloth.x, seq)
            seq += 1
            if now - last_print > 0.5:
                st = server.stats()
                eng = " ".join(f"{n}:{'ON ' if clutch[n].engaged else 'off'} lag {np.degrees(np.abs(arms.lag(n)).max()):4.1f}deg "
                               f"tau {100 * arms.torque_use(n):3.0f}%" for n in layout.ARM_NAMES)
                held = " ".join(f"{n}:{cell_cloth.cloth.held(k)}" for k, n in enumerate(layout.ARM_NAMES))
                print(f"\r{'headset' if st.connected else 'no headset'} {st.hz:5.1f}Hz {eng} cloth {cell_cloth.ms:3.1f}ms "
                      f"held {held}   ", end="", flush=True)
                print(f" | {LT.readout(st.chain)} | {views.readout()}", end="", flush=True)
                last_print = now
            time.sleep(max(0.0, 1 / 120 - (time.monotonic() - now)))
    views.close()
    print()


if __name__ == "__main__":
    main()
