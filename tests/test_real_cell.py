"""The cell (foldcell/real_cell): Seeed's B601-DM against the numbers the spec and Seeed publish.
Needs Seeed's description fetched (`python scripts/setup/fetch_b601.py`); skipped without it.
Kinematics and one small render: seconds."""

from __future__ import annotations

import os
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]

from foldcell.real_cell import b601 as B  # noqa: E402
from foldcell.real_cell import layout as L  # noqa: E402

pytestmark = pytest.mark.skipif(not (B.SEEED_DIR / B.SEEED_MJCF).exists(), reason="Seeed's B601 description not fetched")


def test_tip_at_zero_matches_spec():
    p, R = B.Kin().fk(np.zeros(6))
    assert np.allclose(p * 1e3, [260.3, 0.0, 191.7], atol=0.05)
    assert np.allclose(R[:, 2], [1, 0, 0], atol=1e-4)            # tool z along the fingers, forward


@pytest.mark.parametrize("arm", ["A", "B"])
def test_page_pose_fingertips(arm):
    i = L.ARM_NAMES.index(arm)
    p = np.array(L.BASES[i]) + B.Kin().fk(np.array(L.PAGE_POSE[arm]))[0]
    spec_mm = (p + [0, 0, L.SURFACE_Z]) * 1e3
    assert np.linalg.norm(spec_mm - L.PAGE_POSE["tip_mm"][arm]) < 0.1


def test_gap_is_twice_travel():
    k = B.Kin()
    import mujoco
    for g in (0.0, 0.0125, 0.025, 0.05):
        k._set(np.zeros(6), grip=g)
        mujoco.mj_kinematics(k.m, k.data)
        pl, pr = (k.data.geom_xpos[k.m.geom(f"k_pad_{s}").id] for s in "lr")
        R = k.data.geom_xmat[k.m.geom("k_pad_l").id].reshape(3, 3)
        gap = float((pl - pr) @ R[:, 0]) - 2 * B.PAD_HALF[0]
        assert abs(gap - 2 * g) < 2e-4, (g, gap)


def test_ik_round_trip():
    k = B.Kin()
    for p in ((0.30, 0.0, 0.05), (0.20, 0.0, 0.02), (0.45, 0.0, 0.02), (0.30, 0.15, 0.10)):
        q, ok = k.ik(np.array(p), iters=400)
        assert ok, p
        assert np.linalg.norm(k.fk(q)[0] - p) < 1e-4
        assert np.all(q >= k.lo - 1e-9) and np.all(q <= k.hi + 1e-9)


def test_rot_err_has_no_false_minimum_at_180():
    R = np.diag([1.0, -1.0, -1.0])                                # 180 deg about x
    e = B.rot_err(np.eye(3), R, yaw_free=False)
    assert abs(np.linalg.norm(e) - np.pi) < 1e-6


def test_lite_mesh_deterministic():
    f = sorted((B.seeed_path(B.SEEED_MJCF).parent / "../meshes/visual").resolve().glob("*.stl"))[0]
    a = B.lite_mesh.__wrapped__(str(f), B.VISUAL_CELL)
    b = B.lite_mesh.__wrapped__(str(f), B.VISUAL_CELL)
    assert all(np.array_equal(x, y) for x, y in zip(a, b))


def test_scene_holds_both_arms_with_their_drives():
    from foldcell.real_cell import scene as S
    m = S.arm_spec().compile()
    for n in L.ARM_NAMES:
        for j in B.JOINTS:
            m.joint(f"{n}_{j}")
        for a in range(1, 7):
            m.actuator(f"{n}_a{a}")
        m.actuator(f"{n}_grip")
    assert m.ngeom > 0 and all(m.geom_contype[g] == 0 for g in range(m.ngeom) if m.geom(g).name != "table")


@pytest.mark.skipif(os.environ.get("MUJOCO_GL") == "disable", reason="no OpenGL")
def test_cameras_render_the_cell():
    import mujoco
    from foldcell.real_cell import cameras as CAM
    from foldcell.teleop import cloth_rt as CR

    class World:
        pass

    w = World()
    spec = mujoco.MjSpec()
    for n, base, yaw in zip(L.ARM_NAMES, L.BASES, L.YAWS):
        B.attach(spec, n + "_", base, yaw, visual=False)
    w.m = spec.compile()
    w.data = mujoco.MjData(w.m)
    c = CR.Cloth(n=11)
    w.cloth = type("C", (), {"x": lambda self: c.x.copy(), "tris": c.tris})()
    w.p = type("P", (), {"thickness": CR.THICKNESS})()
    try:
        cams = CAM.RealCameras(w, size=64, shadows=False)
    except Exception as e:                                    # noqa: BLE001
        pytest.skip(f"no offscreen GL here: {e}")
    out = cams.render(w)
    assert set(out) == set(CAM.CAMERAS)
    for img in out.values():
        assert img.shape == (64, 64, 3) and img.std() > 1.0     # not a blank frame
