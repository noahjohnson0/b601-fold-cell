"""Render the cell model the teleop sim runs (`quest_sim.scene()`: both arms, the fixtures, the
cubes) with the headset's washcloth lying flat, as a still image. Plain MuJoCo offscreen render,
no post-processing.

    MUJOCO_GL=cgl uv run python scripts/render_cell.py [--out media/cell.png] [--pose page|start]

`page` is the pose the CAD viewer draws (fingertips over the towel's corners, `layout.PAGE_POSE`);
`start` is Seeed's start pose (`layout.SEEED_START`).
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

import quest_sim as QS  # noqa: E402
from foldcell.real_cell import b601, layout  # noqa: E402
from foldcell.teleop import cloth_rt as CR  # noqa: E402


def add_cloth(scn, x: np.ndarray, n: int, rgba=(0.16, 0.42, 0.78, 1.0)) -> None:
    """Append the cloth's triangles to a rendered scene (after update_scene)."""
    g = x.reshape(n, n, 3)
    c = np.asarray(rgba, np.float32)
    for i in range(n - 1):
        for j in range(n - 1):
            for a, b, cc in ((g[i, j], g[i + 1, j], g[i + 1, j + 1]), (g[i, j], g[i + 1, j + 1], g[i, j + 1])):
                if scn.ngeom >= scn.maxgeom:
                    return
                u, v = b - a, cc - a
                nr = np.cross(u, v)
                nr /= np.linalg.norm(nr) + 1e-12
                mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_TRIANGLE, np.ones(3), a,
                                    np.column_stack([u, v, nr]).ravel(), c)
                scn.ngeom += 1


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=ROOT / "media" / "cell.png")
    ap.add_argument("--pose", choices=("page", "start"), default="page")
    ap.add_argument("--size", default="1600x900")
    ap.add_argument("--azimuth", type=float, default=200.0)
    ap.add_argument("--elevation", type=float, default=-28.0)
    ap.add_argument("--distance", type=float, default=1.55)
    a = ap.parse_args()
    w, h = (int(v) for v in a.size.split("x"))

    m = QS.scene()
    m.vis.global_.offwidth, m.vis.global_.offheight = max(w, m.vis.global_.offwidth), max(h, m.vis.global_.offheight)
    d = mujoco.MjData(m)
    for n in layout.ARM_NAMES:
        q = layout.PAGE_POSE[n] if a.pose == "page" else layout.SEEED_START
        for j, v in zip(b601.JOINTS, q):
            d.qpos[m.jnt_qposadr[m.joint(f"{n}_{j}").id]] = v
        gl, gr = (m.jnt_qposadr[m.joint(f"{n}_g{s}").id] for s in "lr")
        d.qpos[gl], d.qpos[gr] = layout.PAGE_POSE["gap"] / 2, -layout.PAGE_POSE["gap"] / 2
    mujoco.mj_forward(m, d)
    cloth = CR.Cloth(centre=layout.CLOTH_HOME[:2], yaw=layout.CLOTH_HOME[2])

    cam = mujoco.MjvCamera()
    cam.lookat[:] = (0.15, 0.0, 0.12)
    cam.azimuth, cam.elevation, cam.distance = a.azimuth, a.elevation, a.distance
    r = mujoco.Renderer(m, h, w)
    r.update_scene(d, cam)
    add_cloth(r.scene, cloth.x, cloth.nx)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(r.render()).save(a.out)
    print(a.out.relative_to(ROOT) if a.out.is_relative_to(ROOT) else a.out)


if __name__ == "__main__":
    main()
