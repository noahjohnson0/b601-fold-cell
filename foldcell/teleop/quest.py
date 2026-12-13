"""Quest 3 controllers to the Mac: a WebXR page in the headset browser and the server it talks to.

The page (`quest.html`, served by this server) runs a passthrough session and sends one JSON frame per XR
frame over a WebSocket on the same origin. `QuestServer` runs in a background thread and keeps only the
latest frame; the teleop loop reads it with `latest()` whenever it ticks.

Frames (`QuestFrame`) are in the **operator frame**: x forward (where the headset faced when the session
started), y left, z up, metres, origin on the floor under the starting head position. WebXR's local-floor
space is x right, y up, z back, so `xr_to_operator` is a fixed proper rotation. Quaternions are [x, y, z, w].

Two ways for the headset to reach the page:
- Wi-Fi: HTTPS with a self-signed certificate (`ensure_cert`); accept it once in the Quest browser.
- USB: `adb reverse` and plain http://localhost, which browsers treat as secure. Needs developer mode.

When the user recenters, the page bumps `epoch`: the origin has moved, so anything holding a clutch
reference must drop it rather than follow the jump.

End-to-end latency (foldcell.teleop.latency): frames carry t0 (pose sample time) and t (send); the robot
loop reports motion with `mark_motion`, sends arm state with `send_state`, and the headset answers each
state packet it puts on screen with {"type": "shown", "id", "t6", "t7"}. `stats().chain` holds p50/p95
of the four segments; with `record` set, each completed sample is one {"latency": {...}} row.
"""

from __future__ import annotations

import asyncio
import collections
import datetime as dt
import ipaddress
import json
import math
import socket
import ssl
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .latency import LatencyChain

PAGE = Path(__file__).with_name("quest.html")

# Rows are operator axes written in XR axes: forward = -z_xr, left = -x_xr, up = +y_xr.
XR_TO_OP = np.array([[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
_XR_TO_OP_ROT = Rotation.from_matrix(XR_TO_OP)


def xr_to_operator(pos, quat) -> tuple[np.ndarray, np.ndarray]:
    """Position and [x, y, z, w] orientation from WebXR local-floor into the operator frame."""
    p = XR_TO_OP @ np.asarray(pos, dtype=float)
    r = _XR_TO_OP_ROT * Rotation.from_quat(quat) * _XR_TO_OP_ROT.inv()
    return p, r.as_quat()


class FrameError(ValueError):
    pass


@dataclass(frozen=True)
class Hand:
    tracked: bool
    pos: np.ndarray | None  # operator frame, m
    quat: np.ndarray | None  # operator frame, [x, y, z, w]
    trigger: float = 0.0
    squeeze: float = 0.0
    a: bool = False  # A on the right controller, X on the left
    b: bool = False  # B on the right, Y on the left
    stick: tuple[float, float] = (0.0, 0.0)
    stick_press: bool = False


@dataclass(frozen=True)
class QuestFrame:
    seq: int
    epoch: int
    recv_ns: int  # time.monotonic_ns() when the server got it
    page_ms: float  # performance.now() in the headset when sent
    head_pos: np.ndarray | None = None
    head_quat: np.ndarray | None = None
    left: Hand | None = None
    right: Hand | None = None
    t0_ms: float | None = None  # headset time the poses were sampled at (latency chain t0)
    menu: bool = False  # the app's options menu is open: its controllers point at the menu, not the arms

    def hand(self, side: str) -> Hand | None:
        return self.left if side == "left" else self.right


def _vec(value, n: int, name: str) -> np.ndarray:
    try:
        v = np.asarray(value, dtype=float)
    except (TypeError, ValueError) as e:
        raise FrameError(f"{name}: not numbers") from e
    if v.shape != (n,) or not np.all(np.isfinite(v)):
        raise FrameError(f"{name}: need {n} finite numbers")
    return v


def _pose(obj: dict, name: str) -> tuple[np.ndarray, np.ndarray]:
    p = _vec(obj.get("p"), 3, f"{name}.p")
    q = _vec(obj.get("q"), 4, f"{name}.q")
    norm = float(np.linalg.norm(q))
    if not 0.5 < norm < 1.5:
        raise FrameError(f"{name}.q: norm {norm:.3f} is not a rotation")
    pos, quat = xr_to_operator(p, q / norm)
    pos.flags.writeable = False
    quat.flags.writeable = False
    return pos, quat


def _unit(value, name: str) -> float:
    try:
        x = float(value)
    except (TypeError, ValueError) as e:
        raise FrameError(f"{name}: not a number") from e
    if not math.isfinite(x):
        raise FrameError(f"{name}: not finite")
    return min(1.0, max(0.0, x))


def parse_hand(obj: dict, side: str) -> Hand:
    if not isinstance(obj, dict):
        raise FrameError(f"{side}: not an object")
    pos = quat = None
    if "p" in obj or "q" in obj:
        pos, quat = _pose(obj, side)
    stick = _vec(obj.get("stick", [0.0, 0.0]), 2, f"{side}.stick")
    return Hand(
        tracked=bool(obj.get("tracked", False)) and pos is not None,
        pos=pos,
        quat=quat,
        trigger=_unit(obj.get("trigger", 0.0), f"{side}.trigger"),
        squeeze=_unit(obj.get("squeeze", 0.0), f"{side}.squeeze"),
        a=bool(obj.get("a", False)),
        b=bool(obj.get("b", False)),
        stick=(float(np.clip(stick[0], -1, 1)), float(np.clip(stick[1], -1, 1))),
        stick_press=bool(obj.get("stick_press", False)),
    )


def parse_frame(msg: dict, recv_ns: int) -> QuestFrame:
    """Validate one page frame. Raises FrameError rather than letting a bad number reach a robot."""
    if msg.get("type") != "frame":
        raise FrameError("not a frame")
    hands = msg.get("hands", {})
    if not isinstance(hands, dict):
        raise FrameError("hands: not an object")
    head_pos = head_quat = None
    if msg.get("head") is not None:
        head_pos, head_quat = _pose(msg["head"], "head")
    try:
        seq, epoch, page_ms = int(msg["seq"]), int(msg.get("epoch", 0)), float(msg.get("t", 0.0))
    except (KeyError, TypeError, ValueError) as e:
        raise FrameError("seq/epoch/t missing or not numbers") from e
    t0_ms = None
    if msg.get("t0") is not None:
        try:
            t0_ms = float(msg["t0"])
        except (TypeError, ValueError) as e:
            raise FrameError("t0: not a number") from e
        if not math.isfinite(t0_ms):
            raise FrameError("t0: not finite")
    return QuestFrame(
        seq=seq,
        epoch=epoch,
        recv_ns=recv_ns,
        page_ms=page_ms,
        head_pos=head_pos,
        head_quat=head_quat,
        left=parse_hand(hands["left"], "left") if "left" in hands else None,
        right=parse_hand(hands["right"], "right") if "right" in hands else None,
        t0_ms=t0_ms,
        menu=bool(msg.get("menu", False)),
    )


@dataclass
class Stats:
    connected: bool = False
    mode: str | None = None  # immersive-ar / immersive-vr (WebXR) or native, once a session starts
    frames: int = 0
    bad_frames: int = 0
    resets: int = 0
    hz: float = 0.0
    latency_ms_p50: float | None = None  # headset send to server receive, clock offset from pings
    latency_ms_p95: float | None = None
    rtt_ms: float | None = None
    last_error: str | None = None
    # end-to-end chain, foldcell.teleop.latency.SEGMENTS name -> {"p50", "p95", "n"} in ms (onset samples)
    chain: dict = field(default_factory=dict)


class _Clock:
    """Headset performance.now() to server monotonic time, from the lowest-RTT ping of the recent ones."""

    def __init__(self, keep: int = 20):
        self.samples: collections.deque[tuple[int, float]] = collections.deque(maxlen=keep)

    def pong(self, sent_ns: int, page_ms: float, now_ns: int) -> None:
        rtt = now_ns - sent_ns
        self.samples.append((rtt, sent_ns + rtt / 2 - page_ms * 1e6))

    @property
    def rtt_ms(self) -> float | None:
        return min(self.samples)[0] / 1e6 if self.samples else None

    def to_server_ns(self, page_ms: float) -> float | None:
        if not self.samples:
            return None
        return page_ms * 1e6 + min(self.samples)[1]


# messages from the app's overlays (quest_app overlay.h) that the loop drains with QuestServer.messages()
APP_KINDS = ("action", "options", "vshown", "views_dump", "perf")


@dataclass
class _State:
    lock: threading.Lock = field(default_factory=threading.Lock)
    frame: QuestFrame | None = None
    stats: Stats = field(default_factory=Stats)
    arrivals: collections.deque = field(default_factory=lambda: collections.deque(maxlen=400))
    latencies: collections.deque = field(default_factory=lambda: collections.deque(maxlen=400))
    chain: LatencyChain = field(default_factory=LatencyChain)
    inbox: collections.deque = field(default_factory=lambda: collections.deque(maxlen=256))


class QuestServer:
    """Serves the page and its WebSocket, and a UDP port for the native app; keeps the latest frame.

    Two clients speak the same JSON messages: the WebXR page over the WebSocket, and the native Quest app
    (quest_app/) over UDP datagrams. With udp_port set, the server also broadcasts a beacon on
    beacon_port so the app finds this Mac without being told its address.

    ssl_context None means plain http/ws (for the USB route through adb reverse, or tests).
    One headset at a time: whichever client spoke last gets pings and haptics (a reloaded page, say).
    """

    def __init__(self, host: str = "0.0.0.0", port: int = 8443, ssl_context: ssl.SSLContext | None = None,
                 record: Path | None = None, ping_s: float = 1.0, udp_port: int | None = None,
                 beacon_port: int | None = 8445, beacon_s: float = 1.0):
        self.host, self.port, self.ssl_context = host, port, ssl_context
        self.record, self.ping_s = record, ping_s
        self.udp_port, self.beacon_port, self.beacon_s = udp_port, beacon_port, beacon_s
        self._state = _State()
        self._clock = _Clock()
        self._loop: asyncio.AbstractEventLoop | None = None
        self._stop: asyncio.Event | None = None
        self._client = None  # the live WebSocket, if any
        self._send = None  # sends a str to whichever client spoke last; call on the loop
        self._udp = None
        self._udp_addr = None
        self._udp_last_ns = 0
        self._thread: threading.Thread | None = None
        self._ready = threading.Event()
        self._error: BaseException | None = None

    # -- public, thread-safe -------------------------------------------------------------------
    def start(self, timeout: float = 5.0) -> QuestServer:
        self._thread = threading.Thread(target=self._run, name="quest-server", daemon=True)
        self._thread.start()
        if not self._ready.wait(timeout):
            raise TimeoutError("quest server did not start")
        if self._error is not None:
            raise RuntimeError(f"quest server failed: {self._error}") from self._error
        return self

    def stop(self) -> None:
        if self._loop and self._stop:
            self._loop.call_soon_threadsafe(self._stop.set)
        if self._thread:
            self._thread.join(5.0)

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.stop()

    def latest(self) -> QuestFrame | None:
        with self._state.lock:
            return self._state.frame

    def age_s(self) -> float | None:
        f = self.latest()
        return None if f is None else (time.monotonic_ns() - f.recv_ns) / 1e9

    def stats(self) -> Stats:
        s = self._state
        now = time.monotonic_ns()
        with s.lock:
            recent = [t for t in s.arrivals if now - t < 2e9]
            s.stats.hz = (len(recent) - 1) / ((recent[-1] - recent[0]) / 1e9) if len(recent) > 2 else 0.0
            if s.latencies:
                lat = np.asarray(s.latencies)
                s.stats.latency_ms_p50 = float(np.percentile(lat, 50))
                s.stats.latency_ms_p95 = float(np.percentile(lat, 95))
            s.stats.rtt_ms = self._clock.rtt_ms
            s.stats.connected = self._client is not None or now - self._udp_last_ns < 1e9
            s.stats.chain = s.chain.summary()
            return Stats(**vars(s.stats))

    def messages(self) -> list[dict]:
        """Drain the app's own messages (APP_KINDS: menu actions, its options, camera-view reports),
        oldest first, each with "recv_ns"."""
        with self._state.lock:
            out = list(self._state.inbox)
            self._state.inbox.clear()
        return out

    def haptic(self, hand: str, intensity: float = 0.5, ms: float = 30.0) -> None:
        """Buzz a controller (clutch engaged, a fault). Silently does nothing with no headset."""
        msg = json.dumps({"type": "haptic", "hand": hand, "intensity": float(np.clip(intensity, 0, 1)),
                          "ms": float(ms)})
        send, loop = self._send, self._loop
        if send is not None and loop is not None:
            loop.call_soon_threadsafe(send, msg)

    def send_bytes(self, data: bytes) -> None:
        """One raw datagram to the native app (the headset scene's poses). Nothing for the web page."""
        loop, udp, addr = self._loop, self._udp, self._udp_addr
        if loop is not None and udp is not None and addr is not None and self._client is None:
            loop.call_soon_threadsafe(udp.sendto, data, addr)

    def mark_motion(self, seq: int, t_cmd_ns: int, t_ns: int, arm: str | None = None, onset: bool = True,
                    onset_any: bool | None = None, step: float | None = None) -> None:
        """An arm backend saw the command made from input `seq` (issued at t_cmd_ns, t3) start moving
        at t_ns (t4). Takes an arm_backend.Motion's fields."""
        with self._state.lock:
            self._state.chain.motion(seq, t_cmd_ns, t_ns, arm, onset, onset_any, step)

    def send_state(self, packet: bytes) -> None:
        """An arm-state packet (headset_scene.pose_packet: b"FCPS", u32 seq, ...) to the headset; its seq
        is the id the headset reports back when it shows it. The native app gets the packet; the web
        page, which draws no cell, gets {"type": "state", "id"} when a latency sample waits on it."""
        loop = self._loop
        if loop is None or len(packet) < 8:
            return
        pkt = int.from_bytes(packet[4:8], "little")
        loop.call_soon_threadsafe(self._send_state, packet, pkt)

    def _send_state(self, packet: bytes, pkt: int) -> None:  # on the loop
        t5 = time.monotonic_ns()
        if self._client is None and self._udp is not None and self._udp_addr is not None:
            self._udp.sendto(packet, self._udp_addr)
        elif self._client is None:
            return
        with self._state.lock:
            waiting = self._state.chain.state_sent(pkt, t5)
        if waiting and self._client is not None and self._send is not None:
            self._send(json.dumps({"type": "state", "id": pkt}))

    # -- server thread -------------------------------------------------------------------------
    def _run(self) -> None:
        try:
            asyncio.run(self._main())
        except BaseException as e:  # surfaced to start()
            self._error = e
            self._ready.set()

    async def _main(self) -> None:
        from websockets.asyncio.server import serve

        self._loop = asyncio.get_running_loop()
        self._stop = asyncio.Event()
        self._rec = open(self.record, "a") if self.record else None
        try:
            async with serve(self._handle, self.host, self.port, ssl=self.ssl_context,
                             process_request=self._http, max_size=1 << 16, compression=None) as server:
                self.port = server.sockets[0].getsockname()[1]
                tasks = [asyncio.create_task(self._ping_loop())]
                if self.udp_port is not None:
                    await self._start_udp()
                    if self.beacon_port:
                        tasks.append(asyncio.create_task(self._beacon_loop()))
                self._ready.set()
                await self._stop.wait()
                for t in tasks:
                    t.cancel()
                if self._udp:
                    self._udp.close()
        finally:
            if self._rec:
                self._rec.close()

    def _http(self, connection, request):
        from websockets.datastructures import Headers
        from websockets.http11 import Response

        if request.path.split("?")[0] == "/ws":
            return None
        if request.path.split("?")[0] in ("/", "/index.html"):
            body = PAGE.read_bytes()
            return Response(200, "OK", Headers({
                "Content-Type": "text/html; charset=utf-8", "Content-Length": str(len(body)),
                "Cache-Control": "no-store"}), body)
        return connection.respond(404, "not found\n")

    async def _safe_send(self, client, msg: str) -> None:
        try:
            await client.send(msg)
        except Exception:
            pass

    def _ping(self) -> None:
        if self._send is not None:
            self._send(json.dumps({"type": "ping", "s": str(time.monotonic_ns())}))

    def _switch_client(self, send) -> None:
        """A different client is talking now: its clock is not the last one's."""
        self._send = send
        self._clock = _Clock()
        with self._state.lock:
            self._state.chain.reset()
        self._ping()

    async def _ping_loop(self) -> None:
        while True:
            await asyncio.sleep(self.ping_s)
            self._ping()

    async def _start_udp(self) -> None:
        server = self

        class Proto(asyncio.DatagramProtocol):
            def datagram_received(self, data, addr):
                now = time.monotonic_ns()
                if addr != server._udp_addr:
                    server._udp_addr = addr
                    server._switch_client(lambda m, a=addr: server._udp.sendto(m.encode(), a))
                server._udp_last_ns = now
                server._on_message(data, now)

        transport, _ = await self._loop.create_datagram_endpoint(
            Proto, local_addr=(self.host, self.udp_port), allow_broadcast=True)
        self._udp = transport
        self.udp_port = transport.get_extra_info("sockname")[1]

    async def _beacon_loop(self) -> None:
        beacon = json.dumps({"type": "beacon", "port": self.udp_port}).encode()
        while True:
            try:
                self._udp.sendto(beacon, ("255.255.255.255", self.beacon_port))
            except OSError as e:  # no network: keep trying
                with self._state.lock:
                    self._state.stats.last_error = f"beacon: {e}"
            await asyncio.sleep(self.beacon_s)

    async def _handle(self, ws) -> None:
        old, self._client = self._client, ws
        if old is not None:
            await old.close(1000, "replaced by a newer connection")
        s = self._state
        self._udp_addr = None
        self._switch_client(lambda m: asyncio.ensure_future(self._safe_send(ws, m)))
        try:
            async for raw in ws:
                self._on_message(raw, time.monotonic_ns())
        except Exception as e:
            with s.lock:
                s.stats.last_error = f"socket: {e}"
        finally:
            if self._client is ws:
                self._client = None
                self._send = None

    def _on_message(self, raw: str | bytes, now_ns: int) -> None:
        s = self._state
        try:
            msg = json.loads(raw)
            kind = msg.get("type") if isinstance(msg, dict) else None
        except (json.JSONDecodeError, UnicodeDecodeError):
            kind, msg = None, None
        if self._rec and msg is not None:
            self._rec.write(json.dumps({"recv_ns": now_ns, "msg": msg}) + "\n")
        if kind == "frame":
            try:
                frame = parse_frame(msg, now_ns)
            except FrameError as e:
                with s.lock:
                    s.stats.bad_frames += 1
                    s.stats.last_error = str(e)
                return
            sent = self._clock.to_server_ns(frame.page_ms)
            with s.lock:
                s.frame = frame
                s.stats.frames += 1
                s.arrivals.append(now_ns)
                if sent is not None:
                    s.latencies.append((now_ns - sent) / 1e6)
                s.chain.received(frame.seq, frame.t0_ms, frame.page_ms, now_ns)
        elif kind == "pong":
            try:
                self._clock.pong(int(msg["s"]), float(msg["t"]), now_ns)
            except (KeyError, TypeError, ValueError):
                pass
        elif kind == "shown":
            try:
                pkt, t6, t7 = int(msg["id"]), float(msg["t6"]), float(msg["t7"])
            except (KeyError, TypeError, ValueError):
                with s.lock:
                    s.stats.bad_frames += 1
                    s.stats.last_error = "shown: id/t6/t7 missing or not numbers"
                return
            with s.lock:
                rows = s.chain.shown(pkt, t6, t7, self._clock.to_server_ns)
            if self._rec:
                for row in rows:
                    self._rec.write(json.dumps({"latency": row}) + "\n")
        elif kind in APP_KINDS:
            with s.lock:
                s.inbox.append({**msg, "recv_ns": now_ns})
        elif kind == "reset":
            with s.lock:
                s.stats.resets += 1
        elif kind == "start":
            with s.lock:
                s.stats.mode = str(msg.get("mode"))
        elif kind == "end":
            with s.lock:
                s.stats.mode = None
        else:
            with s.lock:
                s.stats.bad_frames += 1
                s.stats.last_error = f"unknown message: {str(raw)[:60]}"


# -- certificates and addresses ------------------------------------------------------------------
def lan_ip() -> str | None:
    """The address other machines on the LAN reach this one at (no packet is sent)."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(("192.0.2.1", 9))  # TEST-NET-1: only picks the outgoing interface
            return s.getsockname()[0]
        except OSError:
            return None


def ensure_cert(directory: Path, ips: list[str], names: list[str]) -> tuple[Path, Path]:
    """Self-signed cert covering these IPs and DNS names; reused while it still covers them.

    Reuse matters: the headset browser remembers an accepted certificate, and a new one means
    accepting it again.
    """
    from cryptography import x509
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import ec
    from cryptography.x509.oid import NameOID

    directory.mkdir(parents=True, exist_ok=True)
    cert_path, key_path = directory / "cert.pem", directory / "key.pem"
    want_ips = {ipaddress.ip_address(i) for i in ips}
    want_names = set(names)
    if cert_path.exists() and key_path.exists():
        cert = x509.load_pem_x509_certificate(cert_path.read_bytes())
        san = cert.extensions.get_extension_for_class(x509.SubjectAlternativeName).value
        fresh = cert.not_valid_after_utc > dt.datetime.now(dt.UTC) + dt.timedelta(days=7)
        if (fresh and want_ips <= set(san.get_values_for_type(x509.IPAddress))
                and want_names <= set(san.get_values_for_type(x509.DNSName))):
            return cert_path, key_path

    key = ec.generate_private_key(ec.SECP256R1())
    subject = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, "fold-cell quest teleop")])
    now = dt.datetime.now(dt.UTC)
    cert = (
        x509.CertificateBuilder()
        .subject_name(subject).issuer_name(subject)
        .public_key(key.public_key())
        .serial_number(x509.random_serial_number())
        .not_valid_before(now - dt.timedelta(minutes=5))
        .not_valid_after(now + dt.timedelta(days=825))
        .add_extension(x509.SubjectAlternativeName(
            [x509.DNSName(n) for n in sorted(want_names)] + [x509.IPAddress(i) for i in sorted(want_ips)]),
            critical=False)
        .add_extension(x509.BasicConstraints(ca=False, path_length=None), critical=True)
        .sign(key, hashes.SHA256())
    )
    key_path.write_bytes(key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8,
                                           serialization.NoEncryption()))
    key_path.chmod(0o600)
    cert_path.write_bytes(cert.public_bytes(serialization.Encoding.PEM))
    return cert_path, key_path


def ssl_context(cert: Path, key: Path) -> ssl.SSLContext:
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.load_cert_chain(cert, key)
    return ctx
