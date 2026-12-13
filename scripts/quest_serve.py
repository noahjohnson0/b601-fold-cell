"""Serve the Quest teleop page and the native app's UDP port from this Mac; show what the controllers send.

    uv run python scripts/quest_serve.py             # Wi-Fi: native app finds it by beacon, or open the https URL
    uv run python scripts/quest_serve.py --usb       # USB cable: adb reverse, then http://localhost:8443
    uv run python scripts/quest_serve.py --record .scratch/quest/run.jsonl   # keep every raw message

Wi-Fi needs nothing installed on the headset: accept the self-signed certificate once (Advanced, then
Proceed). The certificate lives in .scratch/quest/ and is reused, so the headset keeps trusting it until
the Mac's address changes. USB needs developer mode and adb (`brew install android-platform-tools`).

The status line shows rate, latency (headset send to Mac receive) and each controller in the operator
frame: x forward, y left, z up, metres. sq = squeeze (grip), tr = trigger.
"""
import argparse
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from foldcell.teleop import quest as Q  # noqa: E402


def hand_text(name: str, h) -> str:
    if h is None:
        return f"{name} --"
    if not h.tracked:
        return f"{name} lost"
    x, y, z = h.pos
    btn = ("A" if h.a else "-") + ("B" if h.b else "-")
    return f"{name} {x:+.2f} {y:+.2f} {z:+.2f} sq{h.squeeze:.1f} tr{h.trigger:.1f} {btn}"


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8443)
    ap.add_argument("--udp-port", type=int, default=8444, help="for the native app (quest_app/)")
    ap.add_argument("--usb", action="store_true", help="plain http over adb reverse instead of https on Wi-Fi")
    ap.add_argument("--record", type=Path, help="append every raw message to this JSONL file")
    ap.add_argument("--buzz", action="store_true", help="buzz a controller each time its grip closes")
    args = ap.parse_args()

    if args.usb:
        adb = shutil.which("adb")
        if not adb:
            sys.exit("adb not found: brew install android-platform-tools")
        subprocess.run([adb, "reverse", f"tcp:{args.port}", f"tcp:{args.port}"], check=True)
        server = Q.QuestServer("127.0.0.1", args.port, None, args.record)
        urls = [f"http://localhost:{args.port}/"]
    else:
        ip = Q.lan_ip()
        host = socket.gethostname().removesuffix(".local") + ".local"
        cert, key = Q.ensure_cert(ROOT / ".scratch" / "quest", [i for i in [ip, "127.0.0.1"] if i],
                                  [host, "localhost"])
        server = Q.QuestServer("0.0.0.0", args.port, Q.ssl_context(cert, key), args.record,
                               udp_port=args.udp_port)
        urls = [f"https://{ip}:{args.port}/"] if ip else []
        urls.append(f"https://{host}:{args.port}/")

    with server:
        if not args.usb:
            print(f"native app: UDP {server.udp_port} (beacon on 8445)")
        print("or open in the Quest browser:", *urls, sep="\n  ")
        print("Ctrl+C to stop\n")
        grip = {"left": False, "right": False}
        try:
            while True:
                time.sleep(0.1)
                st, f = server.stats(), server.latest()
                if args.buzz and f is not None:
                    for side in grip:
                        h = f.hand(side)
                        closed = bool(h and h.squeeze > 0.8)
                        if closed and not grip[side]:
                            server.haptic(side, 0.6, 40)
                        grip[side] = closed
                lat = f"{st.latency_ms_p50:4.1f}/{st.latency_ms_p95:4.1f}ms" if st.latency_ms_p50 else "  -/-  "
                conn = "on " if st.connected else "off"
                mode = (st.mode or "-").removeprefix("immersive-")
                line = (f"{conn} {mode:2s} {st.hz:5.1f}Hz {lat} bad {st.bad_frames} | "
                        f"{hand_text('L', f and f.left)} | {hand_text('R', f and f.right)}")
                print("\r" + line[:150].ljust(150), end="", flush=True)
        except KeyboardInterrupt:
            print()
    if args.usb:
        subprocess.run(["adb", "reverse", "--remove", f"tcp:{args.port}"], check=False)


if __name__ == "__main__":
    main()
