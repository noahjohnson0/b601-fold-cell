"""Pin the placed meshes of the cell (printed parts, mast, power box, cables, wrist camera parts,
table) into `cad/real_cell_parts/`, for `foldcell.real_cell.fixtures`.

Source: `cad/parts/viewer/models/` and `system.json`, the outputs of `cad/parts/make_*.py`
(gitignored there, so this copy is the only committed one). Every STL is in the spec frame, mm,
already placed (the wrist parts at `layout.PAGE_POSE`), except `plate.stl` (centred). The arm
meshes (`armL_*`, `armR_*`, Seeed's, one frozen pose) are never copied: the scene uses Seeed's
model. Parts derived from Seeed's CAD (`fixtures.SEEED_DERIVED`) are not committed either: only
their reference hashes are, for `build_cad.py` to check its output against.

    python scripts/setup/pin_parts.py check      # verify the pinned copy; exit 1 on a mismatch
    python scripts/setup/pin_parts.py pin        # copy from cad/parts/viewer and rewrite manifest.json

Standard library only.
"""
from __future__ import annotations

import hashlib
import json
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DEST = ROOT / "cad" / "real_cell_parts"
MANIFEST = DEST / "manifest.json"
SRC = ROOT / "cad" / "parts" / "viewer"
SEEED_DERIVED = ("plate", "psu_front_L", "psu_front_R", "psu_rear_L", "psu_rear_R", "psu_slider_L", "psu_slider_R",
                 "wristL_mount", "wristR_mount")      # = foldcell.real_cell.fixtures.SEEED_DERIVED


def _sha(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def pin() -> None:
    old = json.loads(MANIFEST.read_text())
    for f in DEST.glob("*.stl"):
        f.unlink()
    models = sorted(p for p in (SRC / "models").glob("*.stl") if not p.name.startswith("arm"))
    files, derived = [], []
    for p in models + [SRC / "system.json"]:
        e = dict(path=p.name, size=p.stat().st_size, sha256=_sha(p))
        if p.stem in SEEED_DERIVED:
            derived.append(e)
        else:
            shutil.copy2(p, DEST / p.name)
            files.append(e)
    MANIFEST.write_text(json.dumps(dict(old, files=files, seeed_derived=derived), indent=1) + "\n")
    print(f"pinned {len(files)} files from {SRC} ({len(derived)} Seeed-derived hashes recorded, not copied)")


def check() -> int:
    man = json.loads(MANIFEST.read_text())
    bad = [e["path"] for e in man["files"]
           if not (DEST / e["path"]).exists() or _sha(DEST / e["path"]) != e["sha256"]]
    for b in bad:
        print("BAD", b)
    print(f"{len(man['files']) - len(bad)}/{len(man['files'])} files ok")
    return 1 if bad else 0


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "check"
    if cmd == "pin":
        pin()
    else:
        sys.exit(check())
