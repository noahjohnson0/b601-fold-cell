"""The end-to-end latency chain (foldcell.teleop.latency), t4 detection and the arm backends (arm_backend),
on fake clocks. Fast: no sim, no headset."""
import asyncio
import json
import struct
import sys
import time
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from foldcell.real_cell import b601  # noqa: E402
from foldcell.teleop import arm_backend as AB  # noqa: E402
from foldcell.teleop import latency as LT  # noqa: E402
from foldcell.teleop import quest as Q  # noqa: E402

OFF = 5_000_000_000  # server ns at headset 0 ms
THR = AB.DEFAULT_THRESHOLD


def to_server(ms):
    return ms * 1e6 + OFF


def ns(ms):
    return int(round(to_server(ms)))


# -- clock offset ---------------------------------------------------------------------------------
def test_clock_maps_headset_time_through_the_lowest_rtt_ping():
    c = Q._Clock()
    assert c.to_server_ns(1.0) is None
    # (server send, uplink, downlink) ns; the headset answers on its own clock, server - OFF
    for sent, up, down in [(OFF + 1_000_000_000, 9e6, 1e6), (OFF + 2_000_000_000, 1e6, 1e6),
                           (OFF + 3_000_000_000, 2e6, 12e6)]:
        page_ms = (sent + up - OFF) / 1e6
        c.pong(sent, page_ms, int(sent + up + down))
    assert c.rtt_ms == pytest.approx(2.0)
    assert c.to_server_ns(1234.5) == pytest.approx(to_server(1234.5), abs=1)  # the symmetric ping is exact


# -- segment math ---------------------------------------------------------------------------------
def test_segment_names_are_the_four_and_fixed():
    assert list(LT.SEGMENTS) == ["input_to_command", "command_to_motion", "motion_to_photon", "hand_to_photon"]
    assert LT.SEGMENTS["hand_to_photon"] == ("t0", "t7")
    seg = LT.segments_ms({"t0": 0, "t3": 10_000_000, "t4": 25_000_000, "t7": 45_000_000})
    assert seg == {"input_to_command": 10.0, "command_to_motion": 15.0, "motion_to_photon": 20.0,
                   "hand_to_photon": 45.0}
    assert LT.segments_ms({"t3": 0, "t4": 1_000_000})["hand_to_photon"] is None


def test_chain_maps_headset_stamps_and_reports_segments():
    ch = LT.LatencyChain()
    ch.received(7, 100.0, 101.0, ns(103))
    ch.motion(7, ns(110), ns(125), arm="A", onset=True)
    assert ch.state_sent(40, ns(126))
    rows = ch.shown(40, 130.0, 145.0, to_server)
    assert len(rows) == 1
    r = rows[0]
    assert (r["seq"], r["arm"], r["onset"], r["pkt"]) == (7, "A", True, 40)
    assert [r[k] for k in LT.STAMPS] == [ns(x) for x in (100, 101, 103, 110, 125, 126, 130, 145)]
    assert r["ms"] == pytest.approx({"input_to_command": 10.0, "command_to_motion": 15.0,
                                     "motion_to_photon": 20.0, "hand_to_photon": 45.0})
    s = ch.summary()
    assert s["hand_to_photon"] == {"p50": pytest.approx(45.0), "p95": pytest.approx(45.0), "n": 1}
    assert "in>cmd 10/10" in LT.readout(s) and LT.readout({}) == "latency -"


def test_chain_waits_for_motion_and_takes_the_packet_on_screen():
    ch = LT.LatencyChain()
    ch.received(1, 0.0, 1.0, ns(2))
    assert not ch.state_sent(10, ns(5))            # nothing moved yet: no sample waits on packet 10
    ch.motion(1, ns(4), ns(9), onset=False)
    assert ch.state_sent(11, ns(10))               # the first packet after the motion
    ch.state_sent(12, ns(18))
    assert ch.shown(99, 1.0, 2.0, to_server) == []  # a packet never sent
    rows = ch.shown(12, 20.0, 30.0, to_server)     # 11 was overtaken: 12 is what reached the screen
    assert len(rows) == 1 and rows[0]["t5"] == ns(18) and rows[0]["t7"] == ns(30)
    assert ch.summary() == {}                      # mid-motion samples are recorded, not summarised
    assert ch.shown(12, 20.0, 30.0, to_server) == []  # each sample completes once


def test_chain_earliest_arm_wins_and_unmapped_is_dropped():
    ch = LT.LatencyChain()
    ch.received(3, 0.0, 1.0, ns(2))
    ch.motion(3, ns(5), ns(20), arm="A")
    ch.motion(3, ns(5), ns(12), arm="B")
    ch.motion(3, ns(5), ns(30), arm="A")
    ch.state_sent(1, ns(31))
    assert ch.shown(1, 33.0, 40.0, to_server)[0]["arm"] == "B"

    ch.received(4, 0.0, 1.0, ns(2))
    ch.motion(4, ns(5), ns(6))
    ch.state_sent(2, ns(7))
    assert ch.shown(2, 8.0, 9.0, lambda ms: None) == [] and ch.unmapped == 1
    ch.motion(999, ns(5), ns(6))                   # never received: ignored
    assert not ch.state_sent(3, ns(8))


def test_chain_forgets_old_and_reset():
    ch = LT.LatencyChain(timeout_s=1.0)
    ch.received(1, 0.0, 1.0, ns(2))
    ch.received(2, 0.0, 1.0, ns(2) + 2_000_000_000)   # 2 s later: sample 1 timed out
    ch.motion(1, ns(3), ns(4))
    assert not ch.state_sent(1, ns(5))
    ch.reset()
    ch.motion(2, ns(3), ns(4))
    assert not ch.state_sent(2, ns(5))


# -- t4 detection ---------------------------------------------------------------------------------
class FakeArm(AB.ArmBackend):
    name = "fake"

    def __init__(self, q0, **kw):
        super().__init__(**kw)
        self.sent, self.queue = [], [AB.Feedback(0, np.asarray(q0, float))]

    def send(self, q, t_ns):
        self.sent.append((t_ns, q.copy()))

    def read_feedback(self):
        out, self.queue = self.queue, []
        return out

    def feed(self, t_ms, q):
        self.queue.append(AB.Feedback(int(t_ms * 1e6), np.asarray(q, float)))


def q_at(**joints):
    q = np.zeros(6)
    for k, v in joints.items():
        q[int(k[1:]) - 1] = v
    return q


def test_t4_is_the_first_sample_past_the_threshold_toward_the_command():
    arm = FakeArm(np.zeros(6))
    arm.poll()
    assert arm.command(q_at(j1=0.1), seq=5, t_ns=10_000_000) == 10_000_000 and len(arm.sent) == 1
    arm.feed(5, q_at(j1=10 * THR))            # before the command: not its motion
    arm.feed(11, q_at(j1=THR))                # at the threshold, not past it
    arm.feed(12, q_at(j1=-5 * THR))           # past it, the wrong way
    arm.feed(13, q_at(j2=10 * THR))           # a joint the command does not move
    assert arm.poll() == []
    arm.feed(14, q_at(j1=1.5 * THR))
    (mo,) = arm.poll()
    assert (mo.seq, mo.t_cmd_ns, mo.t_ns, mo.joint) == (5, 10_000_000, 14_000_000, 0)
    assert arm.detector.pending == 0


def test_detector_ignores_small_repeated_and_blind_commands():
    blind = FakeArm(np.zeros(6))              # no feedback read yet
    blind.queue = []
    blind.command(q_at(j1=1.0), seq=1, t_ns=0)
    assert blind.detector.pending == 0

    arm = FakeArm(np.zeros(6))
    arm.poll()
    arm.command(q_at(j3=0.5 * THR), seq=1, t_ns=0)   # inside the noise: nothing to see
    arm.command(q_at(j3=-1.0), seq=2, t_ns=1)
    arm.command(q_at(j3=+1.0), seq=2, t_ns=2)        # the first command of an input counts, once
    assert arm.detector.pending == 1
    arm.feed(3, q_at(j3=-2 * THR))
    (mo,) = arm.poll()
    assert (mo.seq, mo.t_cmd_ns) == (2, 1)
    arm.command(q_at(j3=1.0), seq=3, t_ns=int(4e6))
    arm.feed(4 + 1001, q_at(j3=0.0))                  # past the 1 s timeout: dropped
    assert arm.poll() == [] and arm.detector.pending == 0


def test_onset_only_from_rest():
    arm = FakeArm(np.zeros(6))
    for k in range(10):                               # 2 ms feedback, jitter within the threshold
        arm.feed(2 * k, q_at(j4=THR if k % 2 else 0.0))
    arm.poll()
    arm.command(q_at(j4=1.0), seq=1, t_ns=int(20e6))
    arm.feed(22, q_at(j4=3 * THR))
    assert arm.poll()[0].onset

    for k in range(12, 40):                           # now moving steadily
        arm.feed(2 * k, q_at(j4=k * 2 * THR))
    arm.poll()
    arm.command(q_at(j4=10.0), seq=2, t_ns=int(80e6))
    arm.feed(82, q_at(j4=80 * THR))
    assert not arm.poll()[0].onset


# -- backends -------------------------------------------------------------------------------------
def test_real_b601_dm_stub_has_the_interface_and_says_what_is_missing():
    real = AB.B601DMBackend("can0")
    assert isinstance(real, AB.ArmBackend) and real.name == "b601-dm"
    assert np.all(real.detector.threshold == AB.DEFAULT_THRESHOLD)
    assert real.hz == b601.GAINS[b601.DEFAULT_GAINS]["hz"] and real.kp.shape == (6,)
    for call in (real.connect, lambda: real.send(np.zeros(6), 0), real.read_feedback,
                 lambda: real.command(np.zeros(6), 1, 0), real.poll):
        with pytest.raises(NotImplementedError, match="TODO\\(can\\)"):
            call()
    assert real.detector.pending == 0                 # a failed command is not tracked
    real.close()
    for meth in ("command", "poll", "send", "read_feedback"):
        assert callable(getattr(AB.SimB601Backend, meth)) and callable(getattr(AB.B601DMBackend, meth))
    assert not AB.SimB601Backend.__abstractmethods__ and not AB.B601DMBackend.__abstractmethods__


def test_step_response_script_and_clients_use_the_same_names():
    src = (ROOT / "scripts" / "b601_step_response.py").read_text()
    assert 'SEGMENT = "command_to_motion"' in src
    page = (ROOT / "foldcell" / "teleop" / "quest.html").read_text()
    native = (ROOT / "quest_app" / "app" / "src" / "main" / "cpp" / "main.cpp").read_text()
    for text in (page, native):
        assert "shown" in text and "t6" in text and "t7" in text and "t0" in text


# -- through the server ---------------------------------------------------------------------------
def test_server_completes_a_sample_from_a_web_client(tmp_path):
    from websockets.asyncio.client import connect

    rec = tmp_path / "run.jsonl"
    now_ms = lambda: time.monotonic() * 1e3  # the fake headset shares the server's clock: offset ~0
    with Q.QuestServer("127.0.0.1", 0, record=rec, ping_s=0.05) as s:
        async def headset():
            async with connect(f"ws://127.0.0.1:{s.port}/ws") as ws:
                deadline, sent_frame, moved = time.monotonic() + 2.0, False, False
                while time.monotonic() < deadline:
                    try:
                        m = json.loads(await asyncio.wait_for(ws.recv(), 0.01))
                    except TimeoutError:
                        m = None
                    if m and m["type"] == "ping":
                        await ws.send(json.dumps({"type": "pong", "s": m["s"], "t": now_ms()}))
                    if m and m["type"] == "state":
                        await ws.send(json.dumps({"type": "shown", "id": m["id"], "t6": now_ms(),
                                                  "t7": now_ms() + 11.0}))
                        await asyncio.sleep(0.05)
                        return
                    if not sent_frame and s.stats().rtt_ms is not None:
                        t = now_ms()
                        await ws.send(json.dumps({"type": "frame", "seq": 5, "t0": t - 4.0, "t": t, "hands": {}}))
                        sent_frame = True
                    if sent_frame and not moved and s.latest() is not None:
                        t3 = time.monotonic_ns()
                        s.mark_motion(5, t3, t3 + 8_000_000, "A", True)
                        s.send_state(b"FCPS" + struct.pack("<II", 77, 0))
                        moved = True
                raise AssertionError("no state packet reached the page")

        asyncio.run(headset())
        st = s.stats()
    assert set(st.chain) == set(LT.SEGMENTS)
    assert st.chain["command_to_motion"]["p50"] == pytest.approx(8.0)
    # t0 is 4 ms before send, t7 11 ms after the shown report; allow 1 ms for the ping offset's error
    assert st.chain["input_to_command"]["p50"] > 4.0 - 1.0
    assert 11.0 - 8.0 - 1.0 < st.chain["motion_to_photon"]["p50"] < 1000
    assert 4.0 + 11.0 - 1.0 < st.chain["hand_to_photon"]["p50"] < 1000
    rows = [json.loads(line) for line in rec.read_text().splitlines()]
    lat = [r["latency"] for r in rows if "latency" in r]
    assert len(lat) == 1 and lat[0]["seq"] == 5 and lat[0]["pkt"] == 77 and set(lat[0]["ms"]) == set(LT.SEGMENTS)
    assert all(lat[0][k] is not None for k in LT.STAMPS)


def test_a_still_hand_on_an_arm_resting_off_its_command_is_not_an_onset():
    """Friction or sag leaves the arm resting off its command; a still hand re-sends that command
    every frame. Measured from the feedback each frame was a new step the arm never answered."""
    arm = FakeArm(q_at(j2=0.0))
    held = q_at(j2=5 * THR)                           # the arm rests 5 thresholds short of this
    for k in range(10):
        arm.feed(2 * k, q_at(j2=0.0))
        arm.poll()
        arm.command(held, seq=None, t_ns=int(2 * k * 1e6))
    for s in range(1, 20):                            # still hand: same command, new seqs
        arm.command(held + q_at(j2=0.3 * THR * (s % 2)), seq=s, t_ns=int((20 + s) * 1e6))
    # tracked under the old definition (kept in every row as onset_any), but none is an onset
    assert all(p.onset_any and not p.onset for p in arm.detector._pending.values())
    arm.command(held + q_at(j2=2 * THR), seq=50, t_ns=int(60e6))   # a real step from the held command
    assert arm.detector._pending[50].onset
    arm.feed(62, q_at(j2=1.5 * THR))
    mos = arm.poll()
    assert [mo.seq for mo in mos if mo.onset] == [50]


def test_a_step_inside_the_deadband_is_not_an_onset_but_is_kept_as_onset_any():
    det_db = 4 * THR
    arm = FakeArm(np.zeros(6))
    arm.detector.deadband = np.full(6, det_db)
    arm.feed(0, np.zeros(6))
    arm.poll()
    arm.command(np.zeros(6), seq=None, t_ns=0)
    arm.command(q_at(j1=2 * THR), seq=1, t_ns=int(1e6))   # past the threshold, inside the deadband
    arm.feed(3, q_at(j1=1.5 * THR))
    (mo,) = arm.poll()
    assert not mo.onset and mo.onset_any and abs(mo.step - 2 * THR) < 1e-12


def test_sim_backend_deadband_is_friction_over_kp():
    import mujoco
    spec = mujoco.MjSpec()
    b601.attach(spec, "A_", (0, 0, 0), 0.0)
    m = spec.compile()
    cell = AB.SimB601Cell(m, mujoco.MjData(m), {"A": np.zeros(6)})
    db = cell.backend["A"].detector.deadband
    assert db.shape == (6,) and np.all(db > AB.DEFAULT_THRESHOLD)   # each drive sticks past 3 counts
