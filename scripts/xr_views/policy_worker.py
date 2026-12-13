"""The cell's cameras exactly as a policy would get them: `foldcell.real_cell.cameras.RealCameras`,
in a worker process so its offscreen GL context stays out of the teleop loop's process.

    python scripts/xr_views/policy_worker.py <repo root>

Started by `foldcell.teleop.views.PolicyStream` (never by hand). Talks over stdin/stdout,
length-prefixed:

    request  u32 n, then n bytes of JSON header, then the arrays the header lists (float32, raw)
    reply    u32 n, then n bytes of JSON header, then the blobs it lists

    init:   {"op": "init", "nx": vertices, "tris": T, "thickness": m, "crop": "...", "jpeg": q,
             "arrays": ["x0", "tris"]}           -> {"joints": [...names in qpos order...], "spec": ..., "rev": ...}
    render: {"op": "render", "qpos": {name: value}, "arrays": ["x"]}
                                                  -> {"cams": [...], "ms": {...}, "blobs": [jpeg sizes]}
    model:  {"op": "model", "path": "..."}        -> writes the render model as .mjb (for the views check)
"""
from __future__ import annotations

import io
import json
import os
import struct
import subprocess
import sys
import time
from pathlib import Path

RC_ROOT = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else Path(__file__).resolve().parents[2]
sys.path.insert(0, str(RC_ROOT))
os.environ.setdefault("MUJOCO_GL", "cgl" if sys.platform == "darwin" else "egl")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

from foldcell.real_cell import b601 as B  # noqa: E402
from foldcell.real_cell import layout as L  # noqa: E402
from foldcell.real_cell.cameras import RealCameras  # noqa: E402

IN, OUT = sys.stdin.buffer, sys.stdout.buffer


def read_msg():
    head = IN.read(4)
    if len(head) < 4:
        return None, {}
    h = json.loads(IN.read(struct.unpack("<I", head)[0]))
    arrays = {}
    for name in h.get("arrays", []):
        shape = h["shapes"][name]
        dtype = np.dtype(h.get("dtypes", {}).get(name, "<f4"))
        n = int(np.prod(shape)) * dtype.itemsize
        arrays[name] = np.frombuffer(IN.read(n), dtype).reshape(shape)
    return h, arrays


def reply(h: dict, blobs=()):
    b = json.dumps(h).encode()
    OUT.write(struct.pack("<I", len(b)) + b)
    for x in blobs:
        OUT.write(x)
    OUT.flush()


class _Cloth:
    def __init__(self, x, tris):
        self._x, self.tris = np.asarray(x, float), np.asarray(tris, int)

    def x(self):
        return self._x


class _Params:
    def __init__(self, thickness):
        self.thickness = thickness


class StubWorld:
    """What RealCameras reads from a world: the two arms' joints (same names and order as its own
    render model), their qpos, and the cloth."""

    def __init__(self, x0, tris, thickness):
        spec = mujoco.MjSpec()
        for n, base, yaw in zip(L.ARM_NAMES, L.BASES, L.YAWS):
            B.attach(spec, n + "_", base, yaw, visual=False)
        self.m = spec.compile()
        self.data = mujoco.MjData(self.m)
        self.cloth = _Cloth(x0, tris)
        self.p = _Params(thickness)


def main():
    cams = world = None
    jpeg_q = 92
    while True:
        h, a = read_msg()
        if h is None:
            return
        op = h["op"]
        if op == "init":
            world = StubWorld(a["x0"], a["tris"], float(h["thickness"]))
            cams = RealCameras(world, crop=h.get("crop"), shadows=bool(h.get("shadows", True)))
            jpeg_q = int(h.get("jpeg", 92))
            rev = subprocess.run(["git", "-C", str(RC_ROOT), "rev-parse", "HEAD"], capture_output=True,
                                 text=True).stdout.strip()
            dirty = subprocess.run(["git", "-C", str(RC_ROOT), "status", "--porcelain", "foldcell/real_cell"],
                                   capture_output=True, text=True).stdout.strip()
            m = world.m
            reply({"joints": [m.joint(i).name for i in range(m.njnt)], "spec": cams.spec(), "rev": rev,
                   "dirty": bool(dirty), "gl": cams.gl_info(), "mujoco": mujoco.__version__})
        elif op == "render":
            m, d = world.m, world.data
            for name, v in h["qpos"].items():
                d.qpos[m.jnt_qposadr[m.joint(name).id]] = v
            world.cloth._x = a["x"].astype(float)
            t0 = time.perf_counter()
            frames = cams.render(world)
            t1 = time.perf_counter()
            blobs, names = [], []
            for k, img in frames.items():
                if h.get("raw"):
                    blobs.append(np.ascontiguousarray(img).tobytes())
                else:
                    buf = io.BytesIO()
                    Image.fromarray(img).save(buf, "JPEG", quality=jpeg_q)
                    blobs.append(buf.getvalue())
                names.append(k)
            t2 = time.perf_counter()
            reply({"cams": names, "shape": list(next(iter(frames.values())).shape), "blobs": [len(b) for b in blobs],
                   "ms": {"render": 1e3 * (t1 - t0), "encode": 1e3 * (t2 - t1)}}, blobs)
        elif op == "model":
            mujoco.mj_saveModel(cams.m, h["path"], None)
            reply({"path": h["path"], "cameras": [cams.m.camera(i).name for i in range(cams.m.ncam)],
                   "src_fovy": cams.src_fovy, "src": [cams.src_w, cams.src_h], "hfov_out": cams.hfov_out})
        else:
            reply({"error": f"unknown op {op}"})


if __name__ == "__main__":
    main()
