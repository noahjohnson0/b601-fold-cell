import asyncio
import json
import ssl
import sys
import time
import urllib.request
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from foldcell.teleop import quest as Q  # noqa: E402

IDENTITY = [0.0, 0.0, 0.0, 1.0]


def frame_msg(seq=0, right=None, left=None, head=True, t=1000.0, epoch=0):
    hands = {}
    if right is not None:
        hands["right"] = right
    if left is not None:
        hands["left"] = left
    msg = {"type": "frame", "seq": seq, "t": t, "epoch": epoch, "hands": hands}
    if head:
        msg["head"] = {"p": [0.0, 1.6, 0.0], "q": IDENTITY}
    return msg


def hand(p=(0.1, 1.0, -0.4), q=IDENTITY, **kw):
    return {"tracked": True, "p": list(p), "q": list(q), "trigger": 0.0, "squeeze": 0.0, **kw}


# -- frames ---------------------------------------------------------------------------------------
def test_axes_map_forward_left_up():
    # XR: -z is forward, -x is left, +y is up.
    for xr, op in [((0, 0, -1), (1, 0, 0)), ((-1, 0, 0), (0, 1, 0)), ((0, 1, 0), (0, 0, 1))]:
        p, _ = Q.xr_to_operator(xr, IDENTITY)
        np.testing.assert_allclose(p, op, atol=1e-12)
    assert np.isclose(np.linalg.det(Q.XR_TO_OP), 1.0)


def test_turning_left_stays_turning_left():
    # +30 deg about XR up (a left turn) is +30 deg about operator up.
    q_xr = Rotation.from_euler("y", 30, degrees=True).as_quat()
    _, q = Q.xr_to_operator([0, 0, 0], q_xr)
    np.testing.assert_allclose(Rotation.from_quat(q).as_euler("xyz", degrees=True), [0, 0, 30], atol=1e-9)


def test_controller_pointing_forward_points_along_x():
    # A WebXR grip with identity orientation points its -z (forward) along the room's -z.
    q_xr = Rotation.from_euler("x", 20, degrees=True).as_quat()  # tipped up 20 deg
    _, q = Q.xr_to_operator([0, 0, 0], q_xr)
    pointer = Rotation.from_quat(q).apply(Q.XR_TO_OP @ [0, 0, -1])
    assert pointer[0] > 0.9 and pointer[2] > 0.3  # forward and up


def test_parse_frame_converts_and_clips():
    f = Q.parse_frame(frame_msg(right=hand(trigger=1.7, squeeze=-1, a=True, stick=[2, 0])), 123)
    np.testing.assert_allclose(f.right.pos, [0.4, -0.1, 1.0])
    assert f.right.tracked and f.right.trigger == 1.0 and f.right.squeeze == 0.0 and f.right.a
    assert f.right.stick == (1.0, 0.0)
    assert f.left is None and f.recv_ns == 123
    np.testing.assert_allclose(f.head_pos, [0, 0, 1.6])
    assert not f.right.pos.flags.writeable


def test_untracked_hand_without_pose():
    f = Q.parse_frame(frame_msg(left={"tracked": False, "trigger": 0.3}), 0)
    assert not f.left.tracked and f.left.pos is None and f.left.trigger == pytest.approx(0.3)


@pytest.mark.parametrize("bad", [
    {"hands": {"right": hand(p=[0, float("nan"), 0])}},
    {"hands": {"right": hand(q=[0, 0, 0, 0])}},
    {"hands": {"right": hand(p=[0, 1])}},
    {"hands": {"right": {**hand(), "trigger": "x"}}},
    {"hands": "nope"},
    {"seq": None},
])
def test_bad_frames_rejected(bad):
    with pytest.raises(Q.FrameError):
        Q.parse_frame({**frame_msg(right=hand()), **bad}, 0)


# -- server ---------------------------------------------------------------------------------------
def run(coro):
    return asyncio.run(coro)


def wait_for(pred, timeout=3.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if pred():
            return True
        time.sleep(0.01)
    return False


def test_serves_page_and_404():
    with Q.QuestServer("127.0.0.1", 0) as s:
        html = urllib.request.urlopen(f"http://127.0.0.1:{s.port}/").read().decode()
        assert "immersive-ar" in html and "/ws" in html
        with pytest.raises(urllib.error.HTTPError):
            urllib.request.urlopen(f"http://127.0.0.1:{s.port}/nope")


def test_frames_pings_and_haptics_round_trip():
    from websockets.asyncio.client import connect

    with Q.QuestServer("127.0.0.1", 0, ping_s=0.05) as s:
        async def headset():
            got = []
            async with connect(f"ws://127.0.0.1:{s.port}/ws") as ws:
                await ws.send(json.dumps({"type": "start", "mode": "immersive-ar"}))
                t0 = time.monotonic()
                seq = 0
                while time.monotonic() - t0 < 0.6:
                    try:
                        m = json.loads(await asyncio.wait_for(ws.recv(), 0.01))
                        got.append(m)
                        if m["type"] == "ping":
                            await ws.send(json.dumps({"type": "pong", "s": m["s"], "t": time.monotonic() * 1e3}))
                    except TimeoutError:
                        pass
                    await ws.send(json.dumps(frame_msg(seq, right=hand(squeeze=1.0), t=time.monotonic() * 1e3)))
                    seq += 1
                    if seq == 20:
                        s.haptic("right", 0.7, 25)
                await ws.send("not json")
                await asyncio.sleep(0.05)
            return got

        got = run(headset())
        st = s.stats()
        assert st.frames >= 20 and st.bad_frames == 1 and st.mode == "immersive-ar"
        assert st.rtt_ms is not None and st.latency_ms_p50 is not None and st.latency_ms_p50 < 50
        assert s.latest().right.squeeze == 1.0
        assert {"type": "haptic", "hand": "right", "intensity": 0.7, "ms": 25.0} in got
        assert wait_for(lambda: not s.stats().connected)


def test_reset_and_records(tmp_path):
    from websockets.asyncio.client import connect

    rec = tmp_path / "run.jsonl"
    with Q.QuestServer("127.0.0.1", 0, record=rec) as s:
        async def headset():
            async with connect(f"ws://127.0.0.1:{s.port}/ws") as ws:
                await ws.send(json.dumps(frame_msg(0, right=hand())))
                await ws.send(json.dumps({"type": "reset", "epoch": 1}))
                await ws.send(json.dumps(frame_msg(1, right=hand(), epoch=1)))
                await asyncio.sleep(0.1)

        run(headset())
        assert wait_for(lambda: s.latest() is not None and s.latest().seq == 1)
        assert s.latest().epoch == 1 and s.stats().resets == 1
    kinds = [json.loads(line)["msg"]["type"] for line in rec.read_text().splitlines()]
    assert kinds == ["frame", "reset", "frame"]


def test_cert_covers_ips_and_is_reused(tmp_path):
    from cryptography import x509

    cert, key = Q.ensure_cert(tmp_path, ["192.0.2.50", "127.0.0.1"], ["host.local", "localhost"])
    san = x509.load_pem_x509_certificate(cert.read_bytes()).extensions.get_extension_for_class(
        x509.SubjectAlternativeName).value
    assert {str(i) for i in san.get_values_for_type(x509.IPAddress)} == {"192.0.2.50", "127.0.0.1"}
    first = cert.read_bytes()
    Q.ensure_cert(tmp_path, ["192.0.2.50"], ["host.local"])
    assert cert.read_bytes() == first  # subset: kept, so the headset keeps trusting it
    Q.ensure_cert(tmp_path, ["192.0.2.51"], ["host.local"])
    assert cert.read_bytes() != first  # new address: new cert
    Q.ssl_context(cert, key)


def test_tls_server_serves_page(tmp_path):
    cert, key = Q.ensure_cert(tmp_path, ["127.0.0.1"], ["localhost"])
    with Q.QuestServer("127.0.0.1", 0, Q.ssl_context(cert, key)) as s:
        ctx = ssl.create_default_context(cafile=str(cert))
        html = urllib.request.urlopen(f"https://127.0.0.1:{s.port}/", context=ctx).read().decode()
        assert "fold-cell teleop" in html


def test_native_app_over_udp_gets_pings_and_haptics():
    import socket

    with Q.QuestServer("127.0.0.1", 0, udp_port=0, beacon_port=None, ping_s=0.05) as s:
        app = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        app.settimeout(0.01)
        got = []
        app.sendto(json.dumps({"type": "start", "mode": "native"}).encode(), ("127.0.0.1", s.udp_port))
        t0 = time.monotonic()
        seq = 0
        while time.monotonic() - t0 < 0.5:
            try:
                m = json.loads(app.recv(4096))
                got.append(m)
                if m["type"] == "ping":
                    app.sendto(json.dumps({"type": "pong", "s": m["s"], "t": time.monotonic() * 1e3}).encode(),
                               ("127.0.0.1", s.udp_port))
            except TimeoutError:
                pass
            app.sendto(json.dumps(frame_msg(seq, left=hand(trigger=0.4), t=time.monotonic() * 1e3)).encode(),
                       ("127.0.0.1", s.udp_port))
            seq += 1
            if seq == 10:
                s.haptic("left", 1.0, 20)
        st = s.stats()
        assert st.connected and st.mode == "native" and st.frames >= 10 and st.bad_frames == 0
        assert st.latency_ms_p50 is not None and st.latency_ms_p50 < 50
        assert s.latest().left.trigger == pytest.approx(0.4)
        assert {"type": "haptic", "hand": "left", "intensity": 1.0, "ms": 20.0} in got
        app.close()
        assert wait_for(lambda: not s.stats().connected, 2.0)


def test_beacon_names_udp_port():
    import socket

    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    rx.bind(("", 0))
    rx.settimeout(2.0)
    port = rx.getsockname()[1]
    with Q.QuestServer("0.0.0.0", 0, udp_port=0, beacon_port=port, beacon_s=0.05) as s:
        try:
            msg = json.loads(rx.recv(1024))
        except TimeoutError:
            pytest.skip("no broadcast route on this machine")
        assert msg == {"type": "beacon", "port": s.udp_port}
    rx.close()


# -- mapping --------------------------------------------------------------------------------------
def _qframe(pos, quat=IDENTITY, squeeze=1.0, epoch=0, head_yaw_deg=0.0, tracked=True):
    hq = Rotation.from_euler("y", head_yaw_deg, degrees=True).as_quat()  # XR yaw about up
    msg = frame_msg(right={"tracked": tracked, "p": list(pos), "q": list(quat), "squeeze": squeeze}, epoch=epoch)
    msg["head"]["q"] = list(hq)
    return Q.parse_frame(msg, 0)


def test_clutch_moves_by_hand_delta_and_releases():
    from foldcell.teleop.mapping import Clutch

    c = Clutch()
    tool_p, tool_R = np.array([0.3, 0.0, 0.1]), np.eye(3)
    f0 = _qframe([0.0, 1.0, -0.4])
    p, R = c.update(f0.right, f0, tool_p, tool_R)
    np.testing.assert_allclose(p, tool_p)
    f1 = _qframe([0.0, 1.1, -0.5])  # hand 10 cm forward (-z XR) and 10 cm up
    p, R = c.update(f1.right, f1, None, None)
    np.testing.assert_allclose(p, tool_p + [0.1, 0.0, 0.1], atol=1e-9)
    np.testing.assert_allclose(R, np.eye(3), atol=1e-9)
    f2 = _qframe([0.0, 1.1, -0.5], squeeze=0.2)
    assert c.update(f2.right, f2, None, None) is None and not c.engaged


def test_forward_is_where_you_look_and_recenter_drops_clutch():
    from foldcell.teleop.mapping import Clutch

    c = Clutch()
    f0 = _qframe([0.0, 1.0, 0.0], head_yaw_deg=90)  # looking left in the room
    c.update(f0.right, f0, np.zeros(3), np.eye(3))
    f1 = _qframe([-0.1, 1.0, 0.0], head_yaw_deg=90)  # hand 10 cm toward the gaze (room left = XR -x)
    p, _ = c.update(f1.right, f1, None, None)
    np.testing.assert_allclose(p, [0.1, 0.0, 0.0], atol=1e-9)  # arm goes cell-forward
    f2 = _qframe([-0.1, 1.0, 0.0], epoch=1)
    assert c.update(f2.right, f2, np.zeros(3), np.eye(3)) is not None  # re-engages on the new epoch...
    assert c.epoch == 1  # ...with fresh references


def test_tracker_reaches_and_caps_speed():
    from foldcell.real_cell import b601, layout
    from foldcell.teleop.mapping import Tracker

    if not (b601.SEEED_DIR / b601.SEEED_MJCF).exists():
        pytest.skip("Seeed B601 files not fetched (scripts/setup/fetch_b601.py)")
    kin = b601.Kin()
    q0 = np.array(layout.PAGE_POSE["A"])
    p0, R0 = kin.fk(q0)
    t = Tracker(kin, q0.copy(), max_qd=3.0)
    target = p0 + [0.0, 0.0, 0.05]  # reachable with the tool still pointing down (J4 limits more)
    q = t.step(target, R0, 1 / 120)
    assert np.abs(q - q0).max() <= 3.0 / 120 + 1e-12
    for _ in range(240):
        t.step(target, R0, 1 / 120)
    p, R = kin.fk(t.q)
    assert np.linalg.norm(p - target) < 1e-3
    assert np.linalg.norm(Rotation.from_matrix(R @ R0.T).as_rotvec()) < 1e-2


def test_headset_scene_export_and_pose_packet(tmp_path):
    import struct

    import mujoco

    from foldcell.teleop import headset_scene as HS

    m = mujoco.MjModel.from_xml_string("""<mujoco><worldbody>
      <body name="b" pos="1 0 0"><geom type="box" size="0.1 0.2 0.3" rgba="1 0 0 1"/></body>
      <body name="hidden" pos="0 1 0"><geom type="box" size="0.1 0.1 0.1" group="3"/></body>
    </worldbody></mujoco>""")
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    bodies = HS.export(m, tmp_path / "scene.bin")
    assert bodies == [m.body("b").id]
    raw = (tmp_path / "scene.bin").read_bytes()
    assert raw[:4] == b"FCSC" and struct.unpack_from("<III", raw, 4) == (1, 1, 36)
    v = np.frombuffer(raw, np.float32, offset=16).reshape(36, 9)
    np.testing.assert_allclose(np.abs(v[:, :3]).max(0), [0.1, 0.2, 0.3], atol=1e-6)  # body frame
    np.testing.assert_allclose(v[:, 6:], np.tile([1, 0, 0], (36, 1)))

    pkt = HS.pose_packet(m, d, bodies, HS.Anchor(0.0, np.array([0.0, 0.0, 0.8])), seq=7)
    assert pkt[:4] == b"FCPS" and struct.unpack_from("<II", pkt, 4) == (7, 1)
    pose = np.frombuffer(pkt, np.float32, offset=12)
    np.testing.assert_allclose(pose[:3], [0.0, 0.8, -1.0], atol=1e-6)  # 1 m ahead = XR -z, 0.8 m up = XR +y
    # a vertex of the body, as the app draws it (pose applied to the body-local vertex), lands where MuJoCo has it
    vert_local = v[0, :3]
    vert_world = d.xpos[bodies[0]] + d.xmat[bodies[0]].reshape(3, 3) @ vert_local + [0, 0, 0.8]
    drawn = Rotation.from_quat(pose[3:]).apply(vert_local) + pose[:3]
    np.testing.assert_allclose(drawn, Q.XR_TO_OP.T @ vert_world, atol=1e-6)


def test_headset_pose_keeps_rotated_links_together():
    import mujoco

    from foldcell.teleop import headset_scene as HS

    m = mujoco.MjModel.from_xml_string("""<mujoco><worldbody>
      <body pos="0.2 0.1 0.3" euler="30 40 50"><geom type="box" size="0.1 0.02 0.02"/></body>
    </worldbody></mujoco>""")
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    anchor = HS.Anchor(0.7, np.array([0.3, -0.2, 0.9]))
    pose = np.frombuffer(HS.pose_packet(m, d, [1], anchor, 0), np.float32, offset=12)
    tip_local = np.array([0.1, 0.0, 0.0])
    tip_cell = d.xpos[1] + d.xmat[1].reshape(3, 3) @ tip_local
    tip_xr = Q.XR_TO_OP.T @ (anchor.R @ tip_cell + anchor.origin)
    np.testing.assert_allclose(Rotation.from_quat(pose[3:]).apply(tip_local) + pose[:3], tip_xr, atol=1e-5)


def test_anchor_drag_moves_and_turns_about_the_hand():
    from foldcell.teleop import headset_scene as HS

    a = HS.Anchor(0.0, np.array([1.0, 0.0, 0.8]))
    yaw = lambda deg: Rotation.from_euler("z", deg, degrees=True).as_quat()  # operator-frame quats
    drag = HS.AnchorDrag(a, [0.5, 0.0, 1.0], yaw(0))
    moved = drag.update([0.6, 0.2, 1.1], yaw(0))
    np.testing.assert_allclose(moved.origin, [1.1, 0.2, 0.9])
    assert moved.yaw == pytest.approx(0.0)
    turned = drag.update([0.5, 0.0, 1.0], yaw(90))
    assert turned.yaw == pytest.approx(np.pi / 2)
    np.testing.assert_allclose(turned.origin, [0.5, 0.5, 0.8], atol=1e-9)  # swung about the hand


# ---------------------------------------------------------------- real-time cloth
def test_cloth_settles_on_a_box_and_stays():
    from foldcell.teleop import cloth_rt as CR
    b = CR.Box(np.array([0.3, 0.0, -0.01]), np.eye(3), np.array([0.3, 0.3, 0.01]))
    cl = CR.Cloth(centre=(0.3, 0.0), n=11, side=0.2, z=0.01)
    for _ in range(120):
        cl.step(1 / 120, [b], [b])
    assert np.allclose(cl.x[:, 2], CR.RADIUS, atol=2e-4)
    assert np.abs(cl.x[:, :2].mean(0) - [0.3, 0.0]).max() < 1e-3   # friction: no drift


def test_cloth_pinch_carries_and_releases():
    from foldcell.teleop import cloth_rt as CR
    floor = CR.Box(np.array([0.0, 0.0, -0.01]), np.eye(3), np.array([1.0, 1.0, 0.01]))
    cl = CR.Cloth(centre=(0.0, 0.0), n=11, side=0.2)
    corner = cl.x[0].copy()
    pin0 = CR.Box(corner, np.eye(3), np.array([0.01, 0.01, 0.01]), -1.0)
    assert cl.pinch(0, 1, pin0) > 0
    for k in range(120):  # lift the pinch 15 cm over a second
        pin = CR.Box(corner + [0, 0, 0.15 * (k + 1) / 120], np.eye(3), pin0.h, -1.0)
        prev = CR.Box(corner + [0, 0, 0.15 * k / 120], np.eye(3), pin0.h, -1.0)
        cl.step(1 / 120, [floor, prev], [floor, pin])
    assert abs(cl.x[0, 2] - (corner[2] + 0.15)) < 1e-6 and cl.held(0) > 0
    cl.release(0)
    for _ in range(120):
        cl.step(1 / 120, [floor, pin], [floor, pin])
    assert cl.held(0) == 0 and cl.x[:, 2].max() < 0.03


def test_cloth_packet_round_trip():
    import struct
    from foldcell.teleop import headset_scene as HS
    a = HS.Anchor(0.3, np.array([0.5, 0.2, 0.8]))
    x = np.random.default_rng(0).uniform(-0.2, 0.2, (16, 3))
    pkt = HS.cloth_packet(x, 4, 4, a, 7)
    assert pkt[:4] == b"FCCL"
    seq, nx, ny, ox, oy, oz, scale, *_ = struct.unpack_from("<IHH3ff3f", pkt, 4)
    q = np.frombuffer(pkt, "<i2", offset=4 + struct.calcsize("<IHH3ff3f")).reshape(-1, 3)
    stage = np.array([ox, oy, oz]) + scale * q
    want = (x @ a.R.T + a.origin) @ Q.XR_TO_OP
    assert (seq, nx, ny) == (7, 4, 4) and np.abs(stage - want).max() < 1e-4
