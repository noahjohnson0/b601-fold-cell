"""The in-headset assembly guide's file: export it, look at it, push it to the headset.

    uv run python scripts/xr_assembly.py export     # .scratch/quest/assembly.bin (+ .json summary)
    uv run python scripts/xr_assembly.py preview    # every image in it, to .scratch/assembly/preview/
    uv run python scripts/xr_assembly.py push       # export, then adb push (the app reloads it, no restart)
    uv run python scripts/xr_assembly.py pull       # the headset's log + state -> logs/assembly/headset/, summarised

`pull` is the record of what was measured on the real table (registration residuals, hole probes,
touch-checks): it copies the app's assembly_log.txt and assembly_state.txt with a manifest of the
headset (model, OS build), the assembly.bin on it (sha256) and this repo's commit.

Sources: cad/parts (or $FOLDCELL_CAD_DIR), with the placed meshes built by scripts/setup/build_cad.py --all. See
foldcell/real_cell/build_guide.py (the step model) and foldcell/real_cell/guide_export.py (the format).
"""
import argparse
import json
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from foldcell.real_cell import guide_export as GE  # noqa: E402

OUT = ROOT / ".scratch" / "quest" / "assembly.bin"
FILES = "/sdcard/Android/data/dev.foldcell.quest/files"


def export() -> dict:
    s = GE.export(OUT)
    OUT.with_suffix(".summary.json").write_text(json.dumps(s, indent=1))
    print(f"{OUT.relative_to(ROOT)}: {s['bytes'] / 1e6:.1f} MB, {s['steps']} steps, {s['meshes']} meshes, "
          f"{s['triangles']} triangles, {s['images']} images, sources {s['source_rev'][:7]}, sha256 {s['sha256'][:12]}")
    for g in s["manual_gaps"]:
        print("manual gap:", g)
    return s


def preview():
    d = GE.read(OUT)
    out = ROOT / ".scratch" / "assembly" / "preview"
    shutil.rmtree(out, ignore_errors=True)
    out.mkdir(parents=True)
    for i, b in enumerate(d["images"]):
        (out / f"{i:03d}.{'png' if b[:4] == b'\x89PNG' else 'jpg'}").write_bytes(b)
    print(f"{len(d['images'])} images in {out.relative_to(ROOT)}")


def push():
    export()
    adb = shutil.which("adb") or sys.exit("adb not found")
    devs = subprocess.run([adb, "devices"], capture_output=True, text=True).stdout.split("\n")[1:]
    if not any("\tdevice" in x for x in devs):
        sys.exit("no headset on adb (scripts/quest_app.py wifi)")
    subprocess.run([adb, "push", "-q", str(OUT), f"{FILES}/assembly.bin.part"], check=True)
    subprocess.run([adb, "shell", "mv", f"{FILES}/assembly.bin.part", f"{FILES}/assembly.bin"], check=True)
    print("pushed; the app picks it up within 2 s")


def _adb(*a) -> str:
    adb = shutil.which("adb") or sys.exit("adb not found")
    return subprocess.run([adb, *a], capture_output=True, text=True).stdout.strip()


def summarise(lines: list[dict]) -> dict:
    """Registration residuals, probe errors and touch-checks in one log."""
    import numpy as np
    reg = [e for e in lines if e.get("event") == "register_keep"]
    fits = [e for e in lines if e.get("event") == "register"]
    probes = [e for e in lines if e.get("event") == "probe"]
    checks = [e for e in lines if e.get("event") == "touch_check"]
    caps = [e for e in lines if e.get("event") == "capture"]
    xy = np.array([p["err_xy_mm"] for p in probes]) if probes else np.zeros(0)
    return dict(
        registrations=[dict(n=e["n"], rms_mm=e["rms_mm"], h=e["h"], wall=e["wall"]) for e in reg],
        last_fit=fits[-1] if fits else None,
        probes=dict(n=len(probes), median_xy_mm=float(np.median(xy)) if len(xy) else None,
                    p95_xy_mm=float(np.percentile(xy, 95)) if len(xy) else None, max_xy_mm=float(xy.max()) if len(xy) else None),
        touch_checks=dict(n=len(checks), passed=sum(c["pass"] for c in checks)),
        captures=dict(n=len(caps), failed=sum(1 - c["ok"] for c in caps),
                      pivot_rms_mm_median=float(np.median([c["rms_mm"] for c in caps])) if caps else None),
    )


def pull():
    import datetime
    import hashlib
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    out = ROOT / "logs" / "assembly" / "headset"
    out.mkdir(parents=True, exist_ok=True)
    log, state = out / f"{stamp}_assembly_log.jsonl", out / f"{stamp}_assembly_state.txt"
    if "\tdevice" not in _adb("devices"):
        sys.exit("no headset on adb")
    _adb("pull", f"{FILES}/assembly_log.txt", str(log))
    _adb("pull", f"{FILES}/assembly_state.txt", str(state))
    lines = [json.loads(x) for x in log.read_text().splitlines() if x.strip()] if log.exists() else []
    head = subprocess.run(["git", "-C", str(ROOT), "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    manifest = dict(
        pulled=stamp, repo_commit=head,
        headset=dict(model=_adb("shell", "getprop", "ro.product.model"), build=_adb("shell", "getprop", "ro.build.display.id"),
                     incremental=_adb("shell", "getprop", "ro.build.version.incremental"),
                     app_version=_adb("shell", "dumpsys", "package", "dev.foldcell.quest").split("versionName=")[-1].split()[0]
                     if "versionName=" in _adb("shell", "dumpsys", "package", "dev.foldcell.quest") else None),
        assembly_bin_sha256=(_adb("shell", "sha256sum", f"{FILES}/assembly.bin").split() or [None])[0],
        local_assembly_bin_sha256=hashlib.sha256(OUT.read_bytes()).hexdigest() if OUT.exists() else None,
        summary=summarise(lines))
    (out / f"{stamp}_manifest.json").write_text(json.dumps(manifest, indent=1))
    print(json.dumps(manifest["summary"], indent=1))
    print("records in", out.relative_to(ROOT))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["export", "preview", "push", "pull"])
    a = ap.parse_args()
    {"export": export, "preview": lambda: (export(), preview()), "push": push, "pull": pull}[a.cmd]()
