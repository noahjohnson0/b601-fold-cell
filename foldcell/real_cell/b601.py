"""One Seeed reBot Arm B601-DM, as the fold cell simulates it.

Geometry, masses and inertias are Seeed's: `rebotarm_b601_colored.xml` from the pinned description
(scripts/setup/fetch_b601.py, reBot-DevArm @ afdbca9), body tree, joint axes and ranges as
published. What this file adds, each marked with its source in `DRIVES` / the constants below:

- the drive of each joint: a Damiao motor in MIT mode, i.e. a PD on the motor's own encoder
  with a torque feed-forward, evaluated at every physics step (the motor runs its loop far faster
  than the 1 kHz command rate), clipped to the motor's peak torque and its torque-speed line;
  reflected rotor inertia (armature), viscous and Coulomb friction at the output.
- the gripper: Seeed's two finger slides tied finger to finger (the crossed rack), one position
  servo on the left finger with a force limit, slewed at the published finger speed.
- the TCP: the fingertip end on the tool axis, 155.4 mm out from joint 6 (where Seeed's
  `end_link` is). Tool frame: z along the fingers toward the tip, x the closing axis (toward the LEFT finger), y = z x x.
- the cloth-facing pads: the front finger segment of Seeed's MuJoCo finger collision meshes
  (30 mm long, 21 mm wide, 12.7 mm thick, measured from the meshes), as boxes named `pad_l` /
  `pad_r`.
- envelope boxes: an oriented box around each moving link's collision mesh, for the cloth model
  (cloth cannot pass through an arm) and for arm-to-arm clearance. Hidden (group 3).

Nothing in the arm collides in MuJoCo (contype 0): all cloth contact is in the cloth model
(`foldcell.teleop.cloth_rt` reads the pads and envelope boxes from the MuJoCo model).

Naming: with prefix "A_", joints `A_joint1..6`, finger joints `A_gl` / `A_gr`, actuators
`A_a1..6` (torque) and `A_grip`, site `A_tcp`, geoms `A_pad_l` / `A_pad_r`.
"""

from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SEEED_DIR = Path(os.environ.get("FOLDCELL_B601_DIR", ROOT / "third_party" / "seeed_b601"))
SEEED_MJCF = "mjcf/rebotarm_b601_colored.xml"
SEEED_REV = "afdbca95a088a2510375db7808abb2e0a36ac44b"

JOINTS = tuple(f"joint{i}" for i in range(1, 7))
LINKS = ("link1", "link2", "link3", "link4", "link5", "link6", "end_link")

# ---------------------------------------------------------------- the tool
TIP = 0.15539            # m: link6 origin to the fingertip end along link6 z (Seeed's end_link offset)
# front finger segment, Seeed mujoco_collision/{left,right}_finger_front.stl, measured in end_link:
# x -30.0..0 (0 = tip), closing axis 0..12.7 mm out from the inner face, z -10.5..10.5
PAD_HALF = (0.00635, 0.0105, 0.015)        # (closing, width, length) half sizes, m: the pad convention
GRIP_TRAVEL = 0.050      # m per finger: Seeed's finger_left range 0..0.05; gap = 2 x travel, 0..100 mm
# The gripper is a DM-J4310 turning a pinion between two crossed racks. LeRobot drives it in degrees
# of motor rotation, -270 (open) .. 0 (closed), so 50 mm of finger travel is 4.71 rad: a 10.6 mm pinion.
GRIP_PINION_R = GRIP_TRAVEL / math.radians(270.0)
# LeRobot's DM gripper mode `force_pos`, gripper_torque_ratio=0.07 of the 4310's 7 N m peak, 900 deg/s.
# Reading the ratio as a fraction of peak torque is an interpretation (est.). Seeed's URDF says
# effort 8 N and velocity 0.08 m/s per finger, which look like placeholders.
FINGER_SPEED = math.radians(900.0) * GRIP_PINION_R        # 0.167 m/s per finger
GRIP_FORCE = 0.07 * 7.0 / GRIP_PINION_R                   # 46 N on the rack, est.
GRIP_KP, GRIP_KV = 20000.0, 40.0           # finger position servo, est.


@dataclass(frozen=True)
class Drive:
    """One joint's motor at the OUTPUT (after the gearbox). Sources in `DRIVE_SOURCES`."""
    motor: str
    ratio: float          # gearbox
    peak: float           # N m, peak output torque (Seeed's URDF effort limit for this joint)
    rated: float          # N m, continuous
    w0: float             # rad/s, no-load output speed at 24 V
    armature: float       # kg m^2, rotor inertia reflected to the output (rotor x ratio^2)
    damping: float        # N m s/rad, viscous at the output
    friction: float       # N m, Coulomb at the output
    kp: float             # N m/rad, MIT-mode position gain the arm's controller sends
    kd: float             # N m s/rad, MIT-mode velocity gain


# Sources (research 2026-12-12, each read from the page unless marked):
#  peak torque     Seeed URDF effort: 27 N m (J1-J3), 7 N m (J4-J6). Damiao's own DM-J4340P-2EC V1.1
#                  manual says 14/40 N m rated/peak; Seeed's product page and URDF say 9/27. Seeed's used.
#  rated           DM-J4340P 9 N m, DM-J4310-2EC 3 N m (Seeed product pages)
#  no-load speed   DM-J4340P 52 rpm, DM-J4310-2EC 200 rpm at 24 V (Seeed product pages)
#  ratio           40:1 and 10:1 (Damiao manuals)
#  armature        rotor inertia 2.0e-5 (4340P) and 1.8e-5 (4310) kg m^2 (wiki.seeedstudio.com/damiao_series;
#                  the table does not say motor or output side) x ratio^2: 0.032 and 0.0018 kg m^2. est.
#  damping, friction   NOT published for these drives: est. (a planetary stage's few per cent of rated as
#                  Coulomb, light viscous). Seeed's MJCF has damping 0.8 / armature 0.01 on every joint,
#                  which look like file defaults.
#  kp, kd          GAINS below (which controller the real cell runs is not decided)
_W = lambda rpm: rpm * 2 * math.pi / 60
DRIVES = (
    Drive("DM-J4340P", 40.0, 27.0, 9.0, _W(52), 2.0e-5 * 40 ** 2, 0.10, 0.30, 0.0, 0.0),
    Drive("DM-J4340P", 40.0, 27.0, 9.0, _W(52), 2.0e-5 * 40 ** 2, 0.10, 0.30, 0.0, 0.0),
    Drive("DM-J4340P", 40.0, 27.0, 9.0, _W(52), 2.0e-5 * 40 ** 2, 0.10, 0.30, 0.0, 0.0),
    Drive("DM-J4310", 10.0, 7.0, 3.0, _W(200), 1.8e-5 * 10 ** 2, 0.02, 0.06, 0.0, 0.0),
    Drive("DM-J4310", 10.0, 7.0, 3.0, _W(200), 1.8e-5 * 10 ** 2, 0.02, 0.06, 0.0, 0.0),
    Drive("DM-J4310", 10.0, 7.0, 3.0, _W(200), 1.8e-5 * 10 ** 2, 0.02, 0.06, 0.0, 0.0),
)
DRIVE_EST = ("damping", "friction", "armature")

# MIT-mode gains the arm's host controller sends with every command (N m/rad, N m s/rad), and
# whether it adds a gravity feed-forward.
GAINS = {
    # Seeed's reBotArm_control_py (github.com/Seeed-Projects/reBotArm_control_py) config/rebotarm_dm.yaml:
    # kp 120/18, kd 8/2, 500 Hz; its gravity mode is separate. Run here WITH the model's gravity
    # feed-forward, as the community Quest/phone teleop project listed in Seeed's README describes
    # ("a 200 Hz MIT driver with gravity feedforward", tested there on a B601-RS).
    "sdk_gff": dict(kp=(120, 120, 120, 18, 18, 18), kd=(8, 8, 8, 2, 2, 2), gravity_ff=True, hz=500),
}
DEFAULT_GAINS = "sdk_gff"
ENC_LSB = 2 * math.pi / 2 ** 14     # 14-bit single-turn encoder (Damiao manuals)

# envelope boxes: every moving link carries one (`env_<link>`, arm-to-arm clearance); these are the
# ones the cloth model also gets: the links that come near the cloth. link1/link2 (shoulder, upper arm) stay above it in every fold pose.
ENVELOPE_BODIES = ("fenv_l", "fenv_r", "end_link", "link6", "link5", "link4", "link3")   # given to the cloth


def seeed_path(rel: str) -> Path:
    p = SEEED_DIR / rel
    if not p.exists():
        raise FileNotFoundError(f"{p}: run `uv run python scripts/setup/fetch_b601.py` first (Seeed's description, pinned)")
    return p


# ---------------------------------------------------------------- mesh boxes
def _mesh_vertices(mesh_file: Path) -> np.ndarray:
    m = mujoco.MjSpec()
    m.meshdir = str(mesh_file.parent)
    m.add_mesh(name="x", file=mesh_file.name)
    b = m.worldbody.add_body()
    b.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname="x")
    mm = m.compile()
    # the compiled mesh is re-centred on its inertial frame: put it back
    a, k = mm.mesh_vertadr[0], mm.mesh_vertnum[0]
    v = mm.mesh_vert[a:a + k].astype(float)
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, mm.geom_quat[0])
    return mm.geom_pos[0] + v @ R.reshape(3, 3).T


# ---- what the cameras draw. Seeed's colored MJCF names its materials (matte black, yellow,
# anodized grey...) but gives them no colour, so MuJoCo draws the whole arm white. The colours
# below are read off the names, not measured (est.). Its visual meshes are 431k triangles per arm,
# which llvmpipe draws at ~0.5 s for three 224 px views; they are merged on a VISUAL_CELL grid
# (vertex clustering, deterministic) for the cameras. Collision and inertia never use them.
MAT_RGBA = {"matte_black": (0.07, 0.07, 0.08, 1), "hardware_black": (0.12, 0.12, 0.13, 1),
            "anodized_grey": (0.42, 0.44, 0.47, 1), "seeed_yellow": (0.90, 0.72, 0.12, 1),
            "silver_trim": (0.72, 0.73, 0.75, 1), "gripper_grey": (0.30, 0.34, 0.33, 1),
            "gripper_finger_black": (0.08, 0.08, 0.09, 1), "gripper_carriage_grey": (0.35, 0.37, 0.38, 1),
            "gripper_rack_metal": (0.68, 0.69, 0.71, 1), "gripper_seeed_yellow": (0.90, 0.72, 0.12, 1),
            "gripper_hardware_black": (0.12, 0.12, 0.13, 1), "gripper_base_metal": (0.68, 0.69, 0.71, 1)}
VISUAL_CELL = 0.003       # m: 53.7k triangles for every visual mesh against 431k per arm


def _stl(path: Path):
    """Triangles of an STL (binary or ASCII) as (vertices (3n, 3), faces (n, 3))."""
    raw = path.read_bytes()
    n = int(np.frombuffer(raw[80:84], np.uint32)[0]) if len(raw) >= 84 else 0
    if len(raw) == 84 + 50 * n:
        rec = np.frombuffer(raw[84:], np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), n)
        v = rec["v"].reshape(-1, 3).astype(float)
    else:
        v = np.array([[float(t) for t in ln.split()[1:4]] for ln in raw.decode(errors="ignore").splitlines()
                      if ln.strip().startswith("vertex")])
    return v, np.arange(len(v)).reshape(-1, 3)


@lru_cache(maxsize=None)
def lite_mesh(path: str, cell: float):
    """Vertex clustering on a `cell` grid: every vertex moves to the mean of its cell, faces that
    collapse are dropped. Returns (vertices, faces) as float32 / int32 arrays."""
    v, f = _stl(Path(path))
    key = np.floor(v / cell).astype(np.int64)
    _, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.ravel()
    nv = inv.max() + 1
    out = np.zeros((nv, 3))
    np.add.at(out, inv, v)
    out /= np.bincount(inv, minlength=nv)[:, None]
    ff = inv[f]
    ff = ff[(ff[:, 0] != ff[:, 1]) & (ff[:, 1] != ff[:, 2]) & (ff[:, 0] != ff[:, 2])]
    _, first = np.unique(np.sort(ff, axis=1), axis=0, return_index=True)
    ff = ff[np.sort(first)]
    used = np.unique(ff)
    remap = -np.ones(nv, np.int64)
    remap[used] = np.arange(len(used))
    return out[used].astype(np.float32), remap[ff].astype(np.int32)


def _obb(v: np.ndarray):
    """Oriented bounding box (PCA axes): centre, half sizes, rotation (columns = box axes)."""
    c = v.mean(0)
    _, _, vt = np.linalg.svd(v - c, full_matrices=False)
    R = vt.T
    if np.linalg.det(R) < 0:
        R[:, 2] *= -1
    loc = (v - c) @ R
    lo, hi = loc.min(0), loc.max(0)
    centre = c + R @ ((lo + hi) / 2)
    return centre, (hi - lo) / 2, R


def _quat(R) -> list:
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).ravel())
    return q.tolist()


def _f(v) -> str:
    return " ".join(f"{float(x):.6g}" for x in v)


# ---------------------------------------------------------------- the arm XML
@lru_cache(maxsize=4)
def arm_xml(visual: bool = True, lite: bool = True) -> str:
    """The arm as a standalone MJCF document whose worldbody holds one body, `base_link`, at the
    origin. `visual=False` drops every mesh geom (kinematics, dynamics and planning copies)."""
    src = seeed_path(SEEED_MJCF)
    root = ET.parse(src).getroot()
    meshdir = (src.parent / root.find("compiler").get("meshdir")).resolve()
    asset = root.find("asset")
    world = root.find("worldbody")
    base = next(b for b in world.findall("body") if b.get("name") == "base_link")
    mesh_file = {m.get("name"): meshdir / m.get("file") for m in asset.findall("mesh")}
    bodies = {b.get("name"): b for b in base.iter("body")}
    # collision mesh per body, for the envelope boxes: Seeed's collision STLs (the arm links) and
    # the finger collision pieces behind the pad
    coll = {f"link{i}": meshdir / f"collision/link{i}.STL" for i in range(1, 7)}
    coll["end_link"] = meshdir / "collision/gripper_base.stl"
    # --- strip collisions, keep visuals
    for b in base.iter("body"):
        for g in list(b.findall("geom")):
            name = g.get("name", "")
            if "collision" in name or (not visual and g.get("type") == "mesh"):
                b.remove(g)
                continue
            g.set("contype", "0")
            g.set("conaffinity", "0")
            g.set("group", "1")
            for k in ("condim", "friction", "solref", "solimp", "margin", "mass"):
                g.attrib.pop(k, None)
        for s in list(b.findall("site")):
            b.remove(s)
    # --- joints: names stay Seeed's; drive parameters at the output
    for i, jn in enumerate(JOINTS):
        j = next(x for x in base.iter("joint") if x.get("name") == jn)
        d = DRIVES[i]
        j.set("armature", f"{d.armature:.6g}")
        j.set("damping", f"{d.damping:.6g}")
        j.set("frictionloss", f"{d.friction:.6g}")
        j.set("limited", "true")
    # --- the tool: TCP at the fingertip end, tool x = end_link +y (left finger), z = end_link +x
    end = bodies["end_link"]
    R_tool = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)      # columns: tool x, y, z in end_link
    ET.SubElement(end, "site", name="tcp", pos="0 0 0", quat=_f(_quat(R_tool)), size="0.004", rgba="1 0.3 0.1 1",
                  group="3")
    # --- fingers: rename the slides, pads on the front segment
    for side, s in (("left", "l"), ("right", "r")):
        fb = bodies[f"finger_{side}_link"]
        jt = fb.find("joint")
        jt.set("name", f"g{s}")
        jt.set("damping", "2")
        jt.set("armature", "0.02")
        sgn = 1.0 if s == "l" else -1.0
        hx, hy, hz = PAD_HALF
        # pad box frame: x along end_link y (closing), y along end_link z, z along end_link x (to the tip)
        ET.SubElement(fb, "geom", name=f"pad_{s}", type="box", size=_f(PAD_HALF),
                      pos=_f([-hz, sgn * hx, 0.0]), quat=_f(_quat(R_tool)), contype="0", conaffinity="0",
                      group="3", rgba="0.95 0.5 0.2 0.5", mass="0")
        # the rest of the finger (mid + rear segments) as one envelope box
        v = np.vstack([_mesh_vertices(mesh_file[f"finger_{side}_{p}_collision_mesh"]) for p in ("mid", "rear")])
        c, h, Rb = _obb(v)
        # in a body of its own (welded to the finger), so the cloth coupling can list it as an
        # envelope without also taking the pad on the finger body as one
        eb = ET.SubElement(fb, "body", name=f"fenv_{s}")
        ET.SubElement(eb, "geom", name=f"fenv_{s}", type="box", size=_f(h), pos=_f(c), quat=_f(_quat(Rb)),
                      contype="0", conaffinity="0", group="3", rgba="0.2 0.6 1 0.3", mass="0")
    # --- envelope boxes on the links
    for bn, f in coll.items():
        c, h, Rb = _obb(_mesh_vertices(f))
        ET.SubElement(bodies[bn], "geom", name=f"env_{bn}", type="box", size=_f(h), pos=_f(c), quat=_f(_quat(Rb)),
                      contype="0", conaffinity="0", group="3", rgba="0.2 0.6 1 0.3", mass="0")
    # --- assemble
    keep_mesh = set()
    for g in base.iter("geom"):
        if g.get("type") == "mesh":
            keep_mesh.add(g.get("mesh"))
    parts = []
    for a in asset:
        if a.tag == "material" and a.get("texture") is None:
            key = a.get("name", "").removesuffix("_mat")
            if key in MAT_RGBA and a.get("rgba") is None:
                a.set("rgba", " ".join(f"{c:g}" for c in MAT_RGBA[key]))
            parts.append(ET.tostring(a, encoding="unicode"))
        elif a.tag == "mesh" and a.get("name") in keep_mesh:
            if lite and a.get("file"):
                v, f = lite_mesh(str(meshdir / a.get("file")), VISUAL_CELL)
                a.attrib.pop("file")
                a.set("vertex", " ".join(f"{x:.6g}" for x in v.ravel()))
                a.set("face", " ".join(str(int(i)) for i in f.ravel()))
            parts.append(ET.tostring(a, encoding="unicode"))
    asset_xml = "".join(parts)
    acts = "".join(f'<motor name="a{i + 1}" joint="{jn}" ctrllimited="true" ctrlrange="{-d.peak} {d.peak}"/>'
                   for i, (jn, d) in enumerate(zip(JOINTS, DRIVES)))
    acts += (f'<position name="grip" joint="gl" kp="{GRIP_KP}" kv="{GRIP_KV}" forcelimited="true" '
             f'forcerange="{-GRIP_FORCE} {GRIP_FORCE}" ctrllimited="true" ctrlrange="0 {GRIP_TRAVEL}"/>')
    return (f'<mujoco model="b601"><compiler angle="radian" meshdir="{meshdir}" autolimits="true"/>'
            f'<asset>{asset_xml}</asset><worldbody>{ET.tostring(base, encoding="unicode")}</worldbody>'
            f'<equality><joint name="rack" joint1="gr" joint2="gl" polycoef="0 -1 0 0 0" solref="0.002 1"/></equality>'
            f'<actuator>{acts}</actuator></mujoco>')


def attach(spec: mujoco.MjSpec, prefix: str, pos, yaw: float, visual: bool = True, lite: bool = True):
    """Add one arm to `spec` at world `pos` (base_link origin) turned `yaw` about z."""
    a = mujoco.MjSpec.from_string(arm_xml(visual, lite))
    f = spec.worldbody.add_frame(pos=list(map(float, pos)), quat=[math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)])
    f.attach_body(a.body("base_link"), prefix, "")
    return f


# ---------------------------------------------------------------- kinematics
LO = np.array([-2.8, -3.14, -3.14, -1.87, -1.57, -3.14])     # Seeed's URDF / MJCF joint ranges, rad
HI = np.array([2.8, 0.0, 0.0, 1.57, 1.57, 3.14])
DOWN = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]], float)


class Kin:
    """Kinematics and rigid-body dynamics of one arm in its base frame: the interface of
    the usual arm kinematics (fk, jac, ik, gravity, mass, bias, lo, hi) on Seeed's model."""

    def __init__(self):
        spec = mujoco.MjSpec.from_string('<mujoco><option timestep="0.0002"/><worldbody/></mujoco>')
        attach(spec, "k_", (0.0, 0.0, 0.0), 0.0, visual=False)
        self.m = spec.compile()
        self.m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
        self.data = mujoco.MjData(self.m)
        m = self.m
        self.qa = np.array([m.jnt_qposadr[m.joint("k_" + j).id] for j in JOINTS])
        self.qv = np.array([m.jnt_dofadr[m.joint("k_" + j).id] for j in JOINTS])
        self.ga = [m.jnt_qposadr[m.joint("k_" + g).id] for g in ("gl", "gr")]
        self.site = m.site("k_tcp").id
        self.lo, self.hi = LO.copy(), HI.copy()
        self.arm = np.array([d.armature for d in DRIVES])

    def _set(self, q, qd=None, grip=0.0):
        self.data.qpos[:] = 0
        self.data.qpos[self.qa] = q
        self.data.qpos[self.ga[0]], self.data.qpos[self.ga[1]] = grip, -grip
        self.data.qvel[:] = 0
        if qd is not None:
            self.data.qvel[self.qv] = qd

    def fk(self, q):
        self._set(q)
        mujoco.mj_kinematics(self.m, self.data)
        return self.data.site_xpos[self.site].copy(), self.data.site_xmat[self.site].reshape(3, 3).copy()

    def gravity(self, q):
        self._set(q)
        self.data.qacc[:] = 0
        mujoco.mj_inverse(self.m, self.data)
        return self.data.qfrc_inverse[self.qv].copy()

    def mass(self, q):
        """Joint-space inertia, armature included (it is in the model)."""
        self._set(q)
        mujoco.mj_forward(self.m, self.data)
        full = np.zeros((self.m.nv, self.m.nv))
        mujoco.mj_fullM(self.m, self.data, full)
        return full[np.ix_(self.qv, self.qv)].copy()

    def bias(self, q, qd):
        self._set(q, qd)
        mujoco.mj_forward(self.m, self.data)
        return self.data.qfrc_bias[self.qv].copy()

    def jac(self, q):
        self._set(q)
        mujoco.mj_kinematics(self.m, self.data)
        mujoco.mj_comPos(self.m, self.data)
        jp = np.zeros((3, self.m.nv))
        jr = np.zeros((3, self.m.nv))
        mujoco.mj_jacSite(self.m, self.data, jp, jr, self.site)
        return np.vstack([jp[:, self.qv], jr[:, self.qv]])

    def ik(self, pos, R=DOWN, q0=None, iters=200, tol=1e-6, yaw_free=True):
        """Damped least squares, position + orientation (`rot_err`), clipped to the joint
        ranges. With iters >= 100 a failed warm start is retried from `SEEDS`. Returns (q, ok)."""
        q, ok = self._solve(pos, R, q0, iters, tol, yaw_free)
        if not ok and iters >= 100:
            for seed in SEEDS:
                s = np.array(seed, float)
                s[0] = float(np.clip(math.atan2(pos[1], pos[0]), LO[0], HI[0]))
                q2, ok2 = self._solve(pos, R, s, iters, tol, yaw_free)
                if ok2:
                    return q2, True
        return q, ok

    def _solve(self, pos, R, q0, iters, tol, yaw_free):
        q = np.array(SEEDS[0] if q0 is None else q0, float)
        lam = 1e-3
        pos = np.asarray(pos, float)
        for _ in range(iters):
            p, Rc = self.fk(q)
            ep = pos - p
            er = rot_err(Rc, R, yaw_free)
            if np.linalg.norm(ep) < tol and np.linalg.norm(er) < 1e-4:
                return q, True
            e = np.concatenate([ep, 0.3 * er])
            J = self.jac(q)
            J[3:] *= 0.3
            dq = J.T @ np.linalg.solve(J @ J.T + lam * np.eye(6), e)
            q = np.clip(q + dq, self.lo, self.hi)
        p, Rc = self.fk(q)
        er = rot_err(Rc, R, yaw_free)
        return q, bool(np.linalg.norm(pos - p) < 1e-4 and np.linalg.norm(er) < 1e-3)


def rot_err(Rc, R, yaw_free):
    """World-frame rotation vector taking the current tool frame Rc to the target R (log map, so no false
    minimum at 180 deg). yaw_free: only align the tool z axis."""
    if yaw_free:
        a, b = Rc[:, 2], R[:, 2]
        c = np.cross(a, b)
        s_, co = np.linalg.norm(c), float(np.dot(a, b))
        if s_ < 1e-12:
            return np.zeros(3) if co > 0 else np.array([Rc[0, 0], Rc[1, 0], Rc[2, 0]]) * math.pi
        return c / s_ * math.atan2(s_, co)
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, (R @ Rc.T).flatten())
    v = q[1:]
    n = np.linalg.norm(v)
    if n < 1e-12:
        return np.zeros(3)
    return v / n * 2 * math.atan2(n, q[0])


# tool down in front of the base at r = 30, 20, 45 cm (the one family the joint ranges allow: J5 = 0)
SEEDS = [[0.0, -1.76, -1.19, 1.0, 0.0, 0.0], [0.0, -1.43, -0.72, 0.86, 0.0, 0.0], [0.0, -2.36, -1.97, 1.17, 0.0, 0.0]]


# ---------------------------------------------------------------- runtime: drive, controller, arm
class Sensed:
    """What the arm's host reads back: the motors' own encoders (output side, quantised)."""

    def __init__(self, t, q, qd):
        self.t, self.q_out, self.q_mot, self.qd = t, q, q, qd
        self.tau_meas = np.full(6, np.nan)
        self.bus_fresh = True


class Plant:
    """The six MIT-mode drives of one arm on a shared (model, data). Each physics step every motor
    computes   tau = kp (q_ref - q_enc) + kd (qd_ref - qd) + tau_ff   on its own encoder, clips it
    to its peak and to its torque-speed line (peak at standstill, zero at the no-load speed, both
    at 24 V), and applies it at the joint. q_ref, qd_ref, tau_ff are what the host last sent."""

    def __init__(self, m, data, prefix: str, gains: str = DEFAULT_GAINS, dt: float = 2e-4):
        self.m, self.data, self.dt = m, data, dt
        n = lambda s: prefix + s
        self.qa = np.array([m.jnt_qposadr[m.joint(n(j)).id] for j in JOINTS])
        self.qv = np.array([m.jnt_dofadr[m.joint(n(j)).id] for j in JOINTS])
        self.ma, self.mv = self.qa, self.qv          # no separate rotor DOF: the gear is stiff here
        self.act = np.array([m.actuator(n(f"a{i + 1}")).id for i in range(6)])
        self.site = m.site(n("tcp")).id
        self.tool = m.body(n("end_link")).id
        g = GAINS[gains]
        self.gains = gains
        self.kp, self.kd = np.array(g["kp"], float), np.array(g["kd"], float)
        self.peak = np.array([d.peak for d in DRIVES])
        self.w0 = np.array([d.w0 for d in DRIVES])
        self.q_ref, self.qd_ref, self.tau_ff = np.zeros(6), np.zeros(6), np.zeros(6)
        self.cmd = np.zeros(6)
        self.tau_out = np.zeros(6)
        self.t = 0.0

    @property
    def q(self):
        return self.data.qpos[self.qa].copy()

    @property
    def qm(self):
        return self.data.qpos[self.qa].copy()

    def set_q(self, q):
        q = np.asarray(q, float)
        self.data.qpos[self.qa] = q
        self.data.qvel[self.qv] = 0
        self.q_ref[:] = q
        self.qd_ref[:] = 0
        mujoco.mj_forward(self.m, self.data)

    def settle_gravity(self, gtau):
        """No gear train to pre-load (stiff gears, no backlash modelled); the feed-forward the
        first command carries is set by the controller."""
        return None

    def tcp(self):
        return self.data.site_xpos[self.site].copy()

    def tcp_R(self):
        return self.data.site_xmat[self.site].reshape(3, 3).copy()

    def transmitted(self):
        return self.tau_out.copy()

    def drive(self):
        d = self.data
        q = np.round(d.qpos[self.qa] / ENC_LSB) * ENC_LSB
        w = d.qvel[self.qv]
        tau = self.kp * (self.q_ref - q) + self.kd * (self.qd_ref - w) + self.tau_ff
        # torque-speed line: a motor driving WITH its speed has peak (1 - |w|/w0); braking has peak
        lim = np.where(tau * w > 0, self.peak * np.clip(1.0 - np.abs(w) / self.w0, 0.0, 1.0), self.peak)
        tau = np.clip(tau, -lim, lim)
        self.tau_out = tau
        d.ctrl[self.act] = tau

    def sense(self) -> Sensed:
        d = self.data
        return Sensed(self.t, np.round(d.qpos[self.qa] / ENC_LSB) * ENC_LSB, d.qvel[self.qv].copy())


class Controller:
    """The host side: sends (q_ref, qd_ref, tau_ff) to the six motors at `GAINS[...]["hz"]` (held
    between sends), with the model's gravity torque at the measured pose as tau_ff when the stack
    does that. `update` is called every 1 kHz control tick."""

    def __init__(self, gains: str = DEFAULT_GAINS, dt: float = 1e-3):
        self.dt = dt
        self.kin = Kin()
        self.gains = gains
        g = GAINS[gains]
        self.every = max(1, int(round(1.0 / (g["hz"] * dt))))
        self.gff = bool(g["gravity_ff"])
        self._n = 0
        self._qref_last = np.zeros(6)
        self._ie = None
        self.gear_ff = False
        self.sign_w = 0.0

    def reset_int(self):
        self._ie = np.zeros(6)

    def update(self, plant, s, q_ref, qd_ref, qdd_ref):
        self._qref_last = np.asarray(q_ref, float).copy()
        if self._n % self.every == 0:
            plant.q_ref[:] = q_ref
            plant.qd_ref[:] = qd_ref
            plant.tau_ff[:] = self.kin.gravity(s.q_out) if self.gff else 0.0
        self._n += 1
        return np.asarray(q_ref, float)
