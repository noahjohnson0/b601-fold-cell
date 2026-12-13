"""Camera panels (foldcell.teleop.views): scene.txt cameras, as the app composes them from pose packets,
land where layout puts the policy cameras."""
import struct
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))
from foldcell.real_cell import b601, layout as L  # noqa: E402
from foldcell.teleop import headset_scene as HS, views as VW  # noqa: E402
from foldcell.teleop.quest import XR_TO_OP  # noqa: E402

pytestmark = pytest.mark.skipif(not (b601.SEEED_DIR / b601.SEEED_MJCF).exists(), reason="Seeed's B601 files not fetched")


def _parse(text):
    cams = {}
    for ln in text.splitlines():
        t = ln.split()
        if t and t[0] == "camera":
            i = t.index("pos")
            cams[t[1]] = dict(parent=int(t[2]), pos=np.array(t[i + 1:i + 4], float),
                              quat=np.array(t[t.index("quat") + 1:t.index("quat") + 5], float),
                              fov=float(t[t.index("fov") + 1]), crop=t[t.index("crop") + 1])
    return cams


def test_cameras_composed_like_the_app_match_layout(tmp_path):
    import quest_sim as QS
    groups = {}
    m = QS.scene(groups)
    d = mujoco.MjData(m)
    for n in L.ARM_NAMES:                                 # a non-trivial pose
        for j, q in zip(b601.JOINTS, L.PAGE_POSE[n]):
            d.qpos[m.jnt_qposadr[m.joint(f"{n}_{j}").id]] = q
    mujoco.mj_forward(m, d)
    bodies = HS.export(m, tmp_path / "scene.bin")
    cams = _parse(VW.scene_meta(m, d, bodies, groups, tmp_path / "scene.txt"))
    anchor = HS.Anchor(0.7, np.array([0.3, -0.2, 1.1]))
    pkt = HS.pose_packet(m, d, bodies, anchor, 7)
    poses = np.frombuffer(pkt[12:], np.float32).reshape(-1, 7).astype(float)
    # back from stage to the cell (MuJoCo world) frame: p_cell = Rc^T (M p_stage - origin)
    M, Rc = XR_TO_OP, anchor.R
    for name, c in cams.items():
        pb, qb = poses[c["parent"], :3], poses[c["parent"], 3:]
        Rb = Rotation.from_quat(qb)
        p_stage = pb + Rb.apply(c["pos"])                 # views.cpp camera_pv
        R_stage = (Rb * Rotation.from_quat(c["quat"])).as_matrix()
        p = Rc.T @ (M @ p_stage - anchor.origin)
        R = Rc.T @ M @ R_stage
        if name == "high":
            want_p = np.asarray(L.HIGH["pos"]) - [0, 0, L.SURFACE_Z]
            want_R = VW._xyaxes(L.HIGH["xyaxes"])
            assert c["fov"] == L.HIGH["fovy"]
        else:
            arm = "A" if name == "left_wrist" else "B"
            b = m.body(f"{arm}_{L.WRIST['body']}").id
            Rb_w = d.xmat[b].reshape(3, 3)
            want_p = d.xpos[b] + Rb_w @ np.asarray(L.WRIST["pos"])
            want_R = Rb_w @ VW._xyaxes(L.WRIST["xyaxes"])
            assert c["fov"] == L.WRIST["hfov"]
        np.testing.assert_allclose(p, want_p, atol=2e-6)      # float32 packets
        np.testing.assert_allclose(R, want_R, atol=2e-6)
    assert cams["high"]["crop"] == "center" and cams["left_wrist"]["crop"] == "pad"   # layout.POLICY_CROP


def test_grid_tris_and_image_packet():
    t = VW.grid_tris(3, 4)
    assert t.shape == (2 * 2 * 3, 3) and t.max() == 11 and len({tuple(sorted(r)) for r in t}) == 12
    p = VW.image_packet(5, 2, b"\xff\xd8jpeg", 224, 224)
    assert p[:4] == b"FCIM" and struct.unpack("<IBBHH", p[4:14]) == (5, 2, 1, 224, 224) and p[14:] == b"\xff\xd8jpeg"


def test_stream_only_when_asked():
    m = mujoco.MjModel.from_xml_string("<mujoco/>")
    hv = VW.HeadsetViews(m, 3, 3, 0.003, lambda b: None)
    assert hv.wanted() == []
    hv.options = {"views.source": "policy", "view.left_wrist": 0}
    assert hv.wanted() == [0, 2]
    hv.latency.add({"src": "headset", "cam": "high", "dt": 11.0})
    assert hv.latency.summary()["headset/high"]["p50"] == 11.0
