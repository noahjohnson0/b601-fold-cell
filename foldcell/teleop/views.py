"""The policy cameras (HIGH, and WRIST on arms A and B) shown as panels in the headset.

Two sources, chosen in the headset's options menu ("Camera views" > "Source"):

- headset (default): the app renders each view itself from its own copy of the scene: scene.bin's
  meshes, the pose packets it already gets, and the cameras described here (`scene_meta`): pose on
  its parent body and lens from `layout.HIGH` / `layout.WRIST`, the policy crop from
  `layout.POLICY_CROP`. Nothing extra crosses the network; the view is as fresh as the scene.
- policy-exact: the Mac renders the frames a policy would get, with
  `foldcell.real_cell.cameras.RealCameras` itself (`PolicyStream`, in a worker process,
  scripts/xr_views/policy_worker.py), and streams them as JPEG ("FCIM" packets). Costs a render,
  an encode and a datagram per camera per frame.

scene.txt (pushed beside scene.bin), one record per line, space-separated:
    body <index> <name> <group>
    panels x y z                      (the "near the cell" panel row, cell frame)
    camera <name> <parent body index> pos x y z quat x y z w lens <pinhole|equidistant>
           fov <deg> native <w> <h> crop <pad|center> hide <body index>...
`fov` is the vertical fov for a pinhole, the horizontal one for an equidistant lens. pos/quat put
the camera frame (MuJoCo's: looks along -z, +y up in the picture) in the parent body's frame.

image packet: b"FCIM", u32 pose seq the frame was rendered from, u8 camera index (scene.txt
order), u8 format (1 = JPEG), u16 width, u16 height, then the encoded bytes (one datagram).

View latency: the app reports, for each new view frame it puts on screen, `dt` = its display time
minus the display time of the first frame that drew the scene from the same pose packet (both on
the headset's clock). A view's hand-to-photon is therefore the scene's (`foldcell.teleop.latency`)
plus `dt`; `ViewLatency` keeps p50/p95 of `dt` per source.
"""

from __future__ import annotations

import collections
import json
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from ..real_cell import layout as L

ROOT = Path(__file__).resolve().parents[2]
MAGIC_IMAGE = b"FCIM"
CAMERAS = ("high", "left_wrist", "right_wrist")    # = cameras.CAMERAS: A is the left arm
# where the "near the cell" panel row sits, cell frame (m): over the panel's far edge, 30 cm up (plus
# the menu's Distance along x)
PANELS_AT = (L.PANEL_X[1], 0.0, 0.30)


def _crop(name: str) -> str:
    d = dict(kv.split("=") for kv in L.POLICY_CROP.split(","))
    return d["high"] if name == "high" else d["wrist"]


def cameras(m: mujoco.MjModel, d: mujoco.MjData, bodies: list[int], groups: dict[str, str]) -> list[dict]:
    """The three policy cameras on the exported bodies, from layout. `bodies` is scene.bin's order,
    `groups` maps body name -> group (fixtures.add's return)."""
    index = {b: i for i, b in enumerate(bodies)}

    def body_index(name):
        return index[m.body(name).id]

    def hide(*grps):
        return [index[b] for b in bodies if groups.get(m.body(b).name) in grps]

    out = []
    # HIGH: fixed in the cell. Parent: the world body if exported, else a static body at the origin.
    parent = 0 if 0 in index else next(b for b in bodies if m.body_parentid[b] == 0 and m.body_jntnum[b] == 0
                                       and np.allclose(d.xpos[b], 0) and np.allclose(d.xquat[b], [1, 0, 0, 0]))
    hp = np.asarray(L.HIGH["pos"], float) - [0.0, 0.0, L.SURFACE_Z]
    out.append(dict(name="high", parent=index[parent], pos=hp, R=_xyaxes(L.HIGH["xyaxes"]), lens="pinhole",
                    fov=L.HIGH["fovy"], native=L.HIGH["native"], crop=_crop("high"), hide=hide("highcam")))
    for arm, cam in zip(L.ARM_NAMES, CAMERAS[1:]):
        out.append(dict(name=cam, parent=body_index(f"{arm}_{L.WRIST['body']}"), pos=np.asarray(L.WRIST["pos"], float),
                        R=_xyaxes(L.WRIST["xyaxes"]), lens=L.WRIST["lens"], fov=L.WRIST["hfov"],
                        native=L.WRIST["native"], crop=_crop("wrist"),
                        hide=[index[m.body(f"{arm}_wrist_lens").id]] if f"{arm}_wrist_lens" in groups else []))
    return out


def _xyaxes(xy) -> np.ndarray:
    x, y = np.asarray(xy[:3], float), np.asarray(xy[3:], float)
    x /= np.linalg.norm(x)
    y -= (y @ x) * x
    y /= np.linalg.norm(y)
    return np.column_stack([x, y, np.cross(x, y)])


def scene_meta(m: mujoco.MjModel, d: mujoco.MjData, bodies: list[int], groups: dict[str, str], path: Path) -> str:
    """Write scene.txt for the exported bodies; returns its text."""
    lines = [f"body {i} {m.body(b).name or 'world'} {groups.get(m.body(b).name, 'cell')}" for i, b in enumerate(bodies)]
    lines.append(f"panels {' '.join(f'{v:.4f}' for v in PANELS_AT)}")
    for c in cameras(m, d, bodies, groups):
        q = Rotation.from_matrix(c["R"]).as_quat()      # x y z w
        lines.append(f"camera {c['name']} {c['parent']} pos {' '.join(f'{v:.6f}' for v in c['pos'])} "
                     f"quat {' '.join(f'{v:.7f}' for v in q)} lens {c['lens']} fov {c['fov']} "
                     f"native {c['native'][0]} {c['native'][1]} crop {c['crop']} hide {' '.join(map(str, c['hide']))}")
    text = "\n".join(lines) + "\n"
    path.write_text(text)
    return text


def image_packet(seq: int, cam: int, jpeg: bytes, w: int, h: int) -> bytes:
    return MAGIC_IMAGE + struct.pack("<IBBHH", seq & 0xFFFFFFFF, cam, 1, w, h) + jpeg


class ViewLatency:
    """p50/p95 of the app's per-view `dt` (view on screen after the scene showed the same packet)."""

    def __init__(self, window: int = 600):
        self.dt = collections.defaultdict(lambda: collections.deque(maxlen=window))

    def add(self, msg: dict) -> None:
        try:
            self.dt[(str(msg["src"]), str(msg["cam"]))].append(float(msg["dt"]))
        except (KeyError, TypeError, ValueError):
            pass

    def summary(self) -> dict:
        out = {}
        for (src, cam), w in self.dt.items():
            if w:
                a = np.asarray(w)
                out[f"{src}/{cam}"] = {"p50": float(np.percentile(a, 50)), "p95": float(np.percentile(a, 95)), "n": len(a)}
        return out

    def readout(self) -> str:
        s = self.summary()
        return " ".join(f"{k} +{v['p50']:.0f}/{v['p95']:.0f}" for k, v in sorted(s.items())) or "views -"


class PolicyStream:
    """RealCameras in a worker process. `render(qpos, x)` returns
    {camera: JPEG bytes} plus timings; thread-safe, one request at a time."""

    def __init__(self, x0: np.ndarray, tris: np.ndarray, thickness: float, crop: str | None = None,
                 root: Path | None = None, jpeg: int = 92, raw: bool = False):
        self.root = root or ROOT
        py = Path(sys.executable)
        self.raw = raw
        self.p = subprocess.Popen([str(py), str(ROOT / "scripts" / "xr_views" / "policy_worker.py"), str(self.root)],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE, cwd=str(self.root))
        self.lock = threading.Lock()
        self.info = self._call({"op": "init", "thickness": float(thickness), "crop": crop or L.POLICY_CROP, "jpeg": jpeg},
                               x0=np.asarray(x0, np.float32), tris=np.asarray(tris, np.int32))[0]

    def _call(self, head: dict, **arrays):
        head = dict(head, arrays=list(arrays), shapes={k: list(v.shape) for k, v in arrays.items()},
                    dtypes={k: v.dtype.str for k, v in arrays.items()})
        b = json.dumps(head).encode()
        with self.lock:
            self.p.stdin.write(struct.pack("<I", len(b)) + b)
            for v in arrays.values():
                self.p.stdin.write(np.ascontiguousarray(v).tobytes())
            self.p.stdin.flush()
            n = self.p.stdout.read(4)
            if len(n) < 4:
                raise RuntimeError("policy worker died (see its stderr)")
            h = json.loads(self.p.stdout.read(struct.unpack("<I", n)[0]))
            blobs = [self.p.stdout.read(k) for k in h.get("blobs", [])]
        if "error" in h:
            raise RuntimeError(h["error"])
        return h, blobs

    def render(self, qpos: dict, x: np.ndarray) -> tuple[dict, dict]:
        t0 = time.perf_counter()
        h, blobs = self._call({"op": "render", "qpos": {k: float(v) for k, v in qpos.items()}, "raw": self.raw},
                              x=np.asarray(x, np.float32))
        ms = dict(h["ms"], call=1e3 * (time.perf_counter() - t0))
        if self.raw:
            shp = tuple(h["shape"])
            return {k: np.frombuffer(b, np.uint8).reshape(shp) for k, b in zip(h["cams"], blobs)}, ms
        return dict(zip(h["cams"], blobs)), ms

    def save_model(self, path: Path) -> dict:
        return self._call({"op": "model", "path": str(Path(path).resolve())})[0]

    def close(self):
        if self.p.poll() is None:
            self.p.stdin.close()
            self.p.wait(5)


def grid_tris(nx: int, ny: int) -> np.ndarray:
    """Triangles of a row-major nx x ny vertex grid (cloth_rt's layout, i * ny + j)."""
    i, j = np.meshgrid(np.arange(nx - 1), np.arange(ny - 1), indexing="ij")
    a = (i * ny + j).ravel()
    b, c, dd = a + ny, a + ny + 1, a + 1
    return np.concatenate([np.stack([a, b, c], 1), np.stack([a, c, dd], 1)]).astype(np.int32)


class HeadsetViews:
    """quest_sim's side of the camera panels: follows the app's options ({"type": "options"}),
    streams policy-exact frames while the app asks for them, and keeps the view latency.

    `snapshot(...)` each tick hands it the state; the stream renders on its own thread, so the
    teleop loop never waits on RealCameras."""

    def __init__(self, m: mujoco.MjModel, cloth_nx: int, cloth_ny: int, thickness: float, send, fps: float = 30.0):
        self.m, self.send, self.period = m, send, 1.0 / fps
        self.names = [m.joint(i).name for i in range(m.njnt)
                      if m.joint(i).name.split("_", 1)[0] in L.ARM_NAMES and m.jnt_type[i] != mujoco.mjtJoint.mjJNT_FREE]
        self.adr = [m.jnt_qposadr[m.joint(n).id] for n in self.names]
        self.tris = grid_tris(cloth_nx, cloth_ny)
        self.thickness = thickness
        self.options: dict = {}
        self.perf: dict = {}          # the app's frame intervals over the last 2 s (overlay.cpp)
        self.latency = ViewLatency()
        self.stream: PolicyStream | None = None
        self.stream_error: str | None = None
        self.stream_ms = collections.deque(maxlen=300)   # (render, encode, call) ms per frame set
        self.stream_bytes = collections.deque(maxlen=300)
        self._snap = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def wanted(self) -> list[int]:
        """Camera indexes (CAMERAS order) to stream: none unless the source is policy-exact."""
        o = self.options
        if o.get("views.source", "headset") != "policy":
            return []
        return [i for i, c in enumerate(CAMERAS) if float(o.get(f"view.{c}", 1)) != 0]

    def on_message(self, msg: dict) -> None:
        if msg.get("type") == "options" and isinstance(msg.get("options"), dict):
            self.options = msg["options"]
            if self.wanted() and self._thread is None:
                self._thread = threading.Thread(target=self._run, name="policy-views", daemon=True)
                self._thread.start()
        elif msg.get("type") == "vshown":
            self.latency.add(msg)
        elif msg.get("type") == "perf":
            self.perf = msg

    def snapshot(self, d: mujoco.MjData, cloth_x: np.ndarray, seq: int) -> None:
        if self._thread is None:
            return
        q = {n: float(d.qpos[a]) for n, a in zip(self.names, self.adr)}
        with self._lock:
            self._snap = (q, np.array(cloth_x, np.float32), seq)

    def _run(self) -> None:
        while not self._stop.is_set():
            cams = self.wanted()
            with self._lock:
                snap = self._snap
            if not cams or snap is None:
                time.sleep(0.05)
                continue
            t0 = time.monotonic()
            try:
                if self.stream is None:
                    self.stream = PolicyStream(snap[1], self.tris, self.thickness)
                frames, ms = self.stream.render(snap[0], snap[1])
            except Exception as e:                       # noqa: BLE001  (no worker: say so, keep teleop)
                self.stream_error = f"{type(e).__name__}: {e}"
                time.sleep(2.0)
                continue
            size = int(self.stream.info["spec"]["picture"]["high"][0]) if self.stream else 224
            nbytes = 0
            for i in cams:
                jpg = frames[CAMERAS[i]]
                nbytes += len(jpg)
                self.send(image_packet(snap[2], i, jpg, size, size))
            self.stream_ms.append((ms["render"], ms["encode"], ms["call"]))
            self.stream_bytes.append(nbytes)
            time.sleep(max(0.0, self.period - (time.monotonic() - t0)))

    def readout(self) -> str:
        s = self.latency.readout()
        if self.perf.get("mean_ms"):
            s = f"app {1e3 / self.perf['mean_ms']:.0f}Hz p95 {self.perf['p95_ms']:.1f}ms | " + s
        if self.stream_error:
            s += f" | stream: {self.stream_error[:60]}"
        elif self.stream_ms:
            a = np.asarray(self.stream_ms)
            s += f" | mac render {np.median(a[:, 0]):.0f} ms {np.median(self.stream_bytes) / 1e3:.0f} kB"
        return s

    def close(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(2.0)
        if self.stream:
            self.stream.close()
