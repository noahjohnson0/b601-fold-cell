"""The headset guide's math (quest_app/.../asm_math.h), compiled on the Mac and checked against numpy:
the pivot solve that turns a controller tilted in a hole into a point, and the rigid fit that places
the cell on the table."""

import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from foldcell.teleop.quest import XR_TO_OP

ROOT = Path(__file__).resolve().parents[1]
CPP = ROOT / "quest_app/app/src/main/cpp"

pytestmark = pytest.mark.skipif(shutil.which("clang++") is None, reason="no host clang++")


@pytest.fixture(scope="module")
def driver(tmp_path_factory):
    exe = tmp_path_factory.mktemp("asm") / "asm_math_driver"
    subprocess.run(["clang++", "-std=c++17", "-O1", "-I", str(CPP), str(ROOT / "tests/cpp/asm_math_driver.cpp"),
                    "-o", str(exe)], check=True)

    def run(text: str) -> list[list[float]]:
        out = subprocess.run([str(exe)], input=text, capture_output=True, text=True, check=True).stdout
        return [[float(x) for x in line.split()] for line in out.strip().split("\n")]

    return run


def _pivot_samples(P, o, n, tilt_deg, noise, rng):
    R = Rotation.from_rotvec(rng.normal(size=(n, 3)) * np.radians(tilt_deg) / 1.7) * Rotation.from_euler("x", -60, degrees=True)
    p = P - R.apply(o) + rng.normal(scale=noise, size=(n, 3))
    q = R.as_quat()                       # x y z w, the OpenXR order
    return f"pivot {n}\n" + "\n".join(" ".join(f"{v:.8f}" for v in (*a, *b)) for a, b in zip(p, q)) + "\n"


def test_pivot_recovers_point_and_tip(driver):
    rng = np.random.default_rng(0)
    P, o = np.array([0.31, 0.74, -0.42]), np.array([0.004, -0.021, 0.085])
    ok, *v = driver(_pivot_samples(P, o, 240, 25, 0.0005, rng))[0]
    assert ok == 1
    assert np.linalg.norm(np.array(v[0:3]) - P) < 0.0005
    assert np.linalg.norm(np.array(v[3:6]) - o) < 0.001
    assert 0.3 < v[6] < 1.2               # rms (mm) about the 0.5 mm-per-axis noise put in
    assert v[7] > 15


def test_pivot_refuses_too_little_tilt(driver):
    rng = np.random.default_rng(1)
    ok, *_ = driver(_pivot_samples(np.zeros(3), np.array([0, 0, 0.09]), 200, 4, 0.0005, rng))[0]
    assert ok == 0




def test_cell_axes_match_quest_py(driver):
    A = np.array(driver("axes\n")[0]).reshape(3, 3)
    assert np.allclose(A, XR_TO_OP.T)


def _fit(driver, c, w):
    text = f"fit {len(c)}\n" + "\n".join(" ".join(f"{v:.8f}" for v in (*a, *b)) for a, b in zip(c, w)) + "\n"
    r = driver(text)[0]
    return np.array(r[0:9]).reshape(3, 3), np.array(r[9:12]), r[12]


def test_fit_four_points_full_rotation(driver):
    rng = np.random.default_rng(2)
    c = np.array([[0.4318, 0.508, 0.02], [0.4318, -0.508, 0.02], [0.0254, 0.5334, 0.02], [-0.0254, -0.381, 0.02]])
    R = Rotation.from_euler("yxz", [37, 1.5, -0.8], degrees=True).as_matrix() @ XR_TO_OP.T
    T = np.array([0.2, 0.75, -0.9])
    w = c @ R.T + T + rng.normal(scale=0.0007, size=c.shape)
    Rf, Tf, rms = _fit(driver, c, w)
    assert np.allclose(Rf @ Rf.T, np.eye(3), atol=1e-5) and np.isclose(np.linalg.det(Rf), 1, atol=1e-5)
    assert np.degrees(Rotation.from_matrix(Rf @ R.T).magnitude()) < 0.15
    # where the far corner of the boards lands, the error that matters on the table
    corner = np.array([0.508, 0.6096, 0.0])
    assert np.linalg.norm((Rf @ corner + Tf) - (R @ corner + T)) < 0.0015
    assert rms < 0.0012


def test_fit_two_points_is_yaw_only(driver):
    c = np.array([[0.4318, 0.508, 0.02], [0.4318, -0.508, 0.02]])
    R = Rotation.from_euler("y", -123, degrees=True).as_matrix() @ XR_TO_OP.T
    T = np.array([-0.4, 0.8, 0.3])
    Rf, Tf, rms = _fit(driver, c, c @ R.T + T)
    assert np.allclose(Rf, R, atol=1e-5) and np.allclose(Tf, T, atol=1e-5) and rms < 1e-6
