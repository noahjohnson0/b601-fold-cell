"""The whole real cell in the headset scene (foldcell.real_cell.fixtures)."""
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from foldcell.real_cell import b601, fixtures as FX, layout as L  # noqa: E402

pytestmark = pytest.mark.skipif(not (b601.SEEED_DIR / b601.SEEED_MJCF).exists(), reason="Seeed's B601 files not fetched")


def _arms():
    spec = mujoco.MjSpec()
    for n, base, yaw in zip(L.ARM_NAMES, L.BASES, L.YAWS):
        b601.attach(spec, f"{n}_", base, yaw)
    return spec


def test_pinned_parts_match_manifest():
    r = subprocess.run([sys.executable, str(ROOT / "scripts/setup/pin_parts.py"), "check"], capture_output=True)
    assert r.returncode == 0, r.stdout.decode()


def test_fixtures_leave_the_arms_dynamics_alone():
    m0 = _arms().compile()
    spec = _arms()
    groups = FX.add(spec)
    m1 = spec.compile()
    assert m1.nq == m0.nq and m1.nv == m0.nv and m1.nu == m0.nu
    for b in range(m0.nbody):
        name = m0.body(b).name
        assert m1.body(name).mass[0] == pytest.approx(m0.body(b).mass[0]), name
    want = {"table", "mast", "highcam", "power", "cables", "floor"} | ({"plates"} if FX.have_derived() else set())
    assert want <= set(groups.values())
    assert all(m1.geom_contype[g] == 0 for g in range(m1.ngeom) if m1.geom(g).name.startswith("fx_"))


def test_triangle_budget():
    spec = _arms()
    FX.add(spec)
    assert FX.triangles(spec.compile()) < 200_000     # the headset draws every one twice a frame


def test_wrist_lens_on_the_camera_axis():
    """The pinned lens mesh (placed by make_wrist_camera.py) and layout.WRIST (place_wrist_camera.py)
    agree: the lens point is on the mesh's axis and at its front face, within 2 mm."""
    view = np.array(L.WRIST["xyaxes"][:3]), np.array(L.WRIST["xyaxes"][3:])
    z = -np.cross(*view)                                  # MuJoCo cameras look along -z
    for n, c in FX.lens_check().items():
        d = np.asarray(c["lens_centre"]) - np.asarray(c["wrist_pos"])
        lateral = d - (d @ z) * z
        assert np.linalg.norm(lateral) < 0.002, (n, lateral)
        assert d @ z < 0, n                               # the barrel is behind the lens point
