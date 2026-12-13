"""Build, install and run the native Quest teleop app (quest_app/) from the Mac.

    uv run python scripts/quest_app.py build      # ./gradlew assembleDebug -> the APK
    uv run python scripts/quest_app.py install    # build if needed, adb install -r
    uv run python scripts/quest_app.py run        # launch it on the headset
    uv run python scripts/quest_app.py log        # follow the app's log (tag "foldcell")
    uv run python scripts/quest_app.py pin [IP]   # send to this Mac's address instead of following beacons
    uv run python scripts/quest_app.py unpin
    uv run python scripts/quest_app.py wifi       # over USB once: switch adb to Wi-Fi, then unplug
    uv run python scripts/quest_app.py wifi IP    # reconnect over Wi-Fi (still in Wi-Fi mode)

One-time setup: scripts/quest_app_setup.sh (SDK, NDK, licenses). The headset needs developer mode and a
USB cable for install, run and log, or `wifi`: plugged in once, it puts the headset's adb on TCP port
5555 and connects to it over Wi-Fi, and every command after that works unplugged. The headset keeps
listening until it reboots; after a reboot plug in once more. The app itself talks to the Mac over Wi-Fi.
"""
import argparse
import os
import re
import time
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
APP = ROOT / "quest_app"
APK = APP / "app/build/outputs/apk/debug/app-debug.apk"
PKG = "dev.foldcell.quest"
FILES = f"/sdcard/Android/data/{PKG}/files"
JAVA_HOME = "/opt/homebrew/opt/openjdk@17/libexec/openjdk.jdk/Contents/Home"
SDK = "/opt/homebrew/share/android-commandlinetools"

sys.path.insert(0, str(ROOT))


def adb(*args, check=True):
    exe = shutil.which("adb") or sys.exit("adb not found: brew install --cask android-platform-tools")
    return subprocess.run([exe, *args], check=check)


def wifi(ip: str | None):
    """Connect adb to the headset over Wi-Fi; over USB first switch it to TCP. Returns the address."""
    exe = shutil.which("adb") or sys.exit("adb not found")
    if not ip:
        out = subprocess.run([exe, "-d", "shell", "ip", "-f", "inet", "addr", "show", "wlan0"],
                             capture_output=True, text=True)
        m = re.search(r"inet (\d+\.\d+\.\d+\.\d+)", out.stdout)
        if not m:
            sys.exit("no headset on USB (or no Wi-Fi address on it): plug it in, or pass its IP")
        ip = m.group(1)
        subprocess.run([exe, "-d", "tcpip", "5555"], check=True)
        time.sleep(2)
    out = subprocess.run([exe, "connect", f"{ip}:5555"], capture_output=True, text=True, timeout=15)
    target = f"{ip}:5555"
    if "No route to host" in out.stdout + out.stderr:
        # macOS Local Network privacy blocks adb's own LAN socket: go through scripts/adb_relay.py
        log = ROOT / ".scratch" / "adb_relay.log"
        log.parent.mkdir(exist_ok=True)
        subprocess.Popen([sys.executable, str(ROOT / "scripts/adb_relay.py"), ip], stdout=log.open("w"),
                         stderr=subprocess.STDOUT, start_new_session=True)
        time.sleep(1)
        target = "127.0.0.1:5556"
        out = subprocess.run([exe, "connect", target], capture_output=True, text=True, timeout=15)
        for _ in range(10):  # the first handshake through the relay reports offline for a moment
            if f"{target}\tdevice" in subprocess.run([exe, "devices"], capture_output=True, text=True).stdout:
                break
            time.sleep(1)
    print(out.stdout.strip())
    if "connected" not in out.stdout:
        sys.exit(1)
    print(f"adb is on Wi-Fi ({target}): unplug the cable. After a headset reboot, run this over USB again.")
    return ip


def build():
    env = {**os.environ, "JAVA_HOME": os.environ.get("JAVA_HOME", JAVA_HOME),
           "ANDROID_HOME": os.environ.get("ANDROID_HOME", SDK)}
    subprocess.run(["./gradlew", "--quiet", "assembleDebug"], cwd=APP, env=env, check=True)
    print(APK.relative_to(ROOT), f"{APK.stat().st_size / 1e6:.1f} MB")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["build", "install", "run", "log", "pin", "unpin", "wifi"])
    ap.add_argument("ip", nargs="?", help="for pin: defaults to this Mac's LAN address; for wifi: the headset's")
    ap.add_argument("--port", type=int, default=8444)
    args = ap.parse_args()

    if args.cmd == "build":
        build()
    elif args.cmd == "install":
        build()
        adb("install", "-r", str(APK))
    elif args.cmd == "run":
        adb("shell", "am", "start", "-n", f"{PKG}/android.app.NativeActivity")
    elif args.cmd == "log":
        adb("logcat", "-s", "foldcell:V", "OpenXR:V", "AndroidRuntime:E", check=False)
    elif args.cmd == "pin":
        from foldcell.teleop.quest import lan_ip

        ip = args.ip or lan_ip() or sys.exit("no LAN address found; pass one")
        adb("shell", f"mkdir -p {FILES} && echo {ip}:{args.port} > {FILES}/server.txt")
        print(f"pinned {ip}:{args.port}; restart the app to use it")
    elif args.cmd == "unpin":
        adb("shell", f"rm -f {FILES}/server.txt")
    elif args.cmd == "wifi":
        wifi(args.ip)


if __name__ == "__main__":
    main()
