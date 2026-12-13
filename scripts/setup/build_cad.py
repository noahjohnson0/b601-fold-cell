"""Run the CAD generators in `cad/parts/`, including the parts that are Seeed's CAD with changes:
the base plate on a breadboard grid, the power supply covers, and the wrist camera mount. None of
those is committed here; this script fetches Seeed's STEP files at the pinned revision
(CERN-OHL-W-2.0), runs the generators, and puts the results where the scene and the printer want
them:

- `third_party/seeed_derived/*.stl`: placed meshes for `foldcell.real_cell.fixtures` (checked
  against the reference hashes in `cad/real_cell_parts/manifest.json`; a mismatch is reported,
  usually a different OCCT tessellation, and the part is still used);
- `cad/parts/stl/{base_plate,psu_front,psu_rear,psu_slider,wrist_mount}.{stl,step}`: print files.
  `psu_rear` and `psu_slider` are Seeed's parts unchanged, placed for printing;
- `cad/parts/viewer/models/`: every part placed in the cell (and, with `--all`, Seeed's arm meshes
  posed on the boards), which the CAD viewer, the assembly manual and the assembly guide
  (`foldcell.real_cell.build_guide`) read. Without `--all` only the Seeed-derived parts are built.

Needs the CAD extra and Seeed's description (for the wrist camera's placement on the arm):

    uv sync --extra cad
    uv run python scripts/setup/fetch_b601.py
    uv run python scripts/setup/build_cad.py            # the Seeed-derived parts (about a minute)
    uv run python scripts/setup/build_cad.py --all      # every generator (several minutes)

The outputs are modified versions of Seeed's designs: they are CERN-OHL-W-2.0, like the originals.
"""
from __future__ import annotations

import hashlib
import json
import os
import shutil
import subprocess
import sys
import urllib.request
from pathlib import Path
from urllib.parse import quote

ROOT = Path(__file__).resolve().parents[2]
CAD = ROOT / "cad" / "parts"
OUT = ROOT / "third_party" / "seeed_derived"
B601 = Path(os.environ.get("FOLDCELL_B601_DIR", ROOT / "third_party" / "seeed_b601"))
REPO = "Seeed-Projects/reBot-DevArm"
REV = "afdbca95a088a2510375db7808abb2e0a36ac44b"
UA = "asset-fetch/1.0"
# local name in cad/parts -> (path in Seeed's repository at REV, sha256)
STEP = {
    "01_BASE_Plate_seeed.step": ("hardware/reBot_B601_DM/3D_Printed_Parts/01_BASE_Plate.step",
                                 "09bfbf63f3fa21dcecaede9594331bf68d1f31f92d0c3bb25aa7cd2f758d7980"),
    "power_front_cover_seeed.step": ("hardware/reBot_B601_DM/3D_Printed_Parts/DM-power-Top Cover.stp",
                                     "c02bfcabebf3b179e4160be46c861a5382de0b9ea0bc42ea910c1790d8b00f70"),
    "power_rear_cover_seeed.step": ("hardware/reBot_B601_DM/3D_Printed_Parts/DM-power-Bottom Cover.stp",
                                    "8f153237dd9926b696c29c98178f4e439b89c124d432c44cefcb2629fd064333"),
    "power_slider_seeed.step": ("hardware/reBot_B601_DM/3D_Printed_Parts/DM-power-Top Cover-Sliding Cover.stp",
                                "ff17a2123a00dc21f79dea1e6fbeb1674df08b0f1d2ec952fc68984d69b8d395"),
    "UVC32_mount_seeed.step": ("hardware/camera-mounts/b601-camera-mounts/UVC32_mount.step",
                               "d1df135e36b90db9bd0c0a724b80d72166e42bfc56e510939958d21b5d65b8bf"),
}
GENERATORS = ("make_plate.py", "make_power_box.py", "make_wrist_camera.py", "place_wrist_camera.py")
ALL = ("make_plate.py", "make_fixtures.py", "make_camera_mast.py", "make_power_box.py", "make_system.py",
       "make_wrist_camera.py", "make_viewer.py", "place_wrist_camera.py")


def _sha(b: bytes) -> str:
    return hashlib.sha256(b).hexdigest()


def fetch_step() -> None:
    for name, (path, sha) in STEP.items():
        f = CAD / name
        if f.exists() and _sha(f.read_bytes()) == sha:
            continue
        url = f"https://raw.githubusercontent.com/{REPO}/{REV}/{quote(path)}"
        with urllib.request.urlopen(urllib.request.Request(url, headers={"User-Agent": UA}), timeout=120) as r:
            b = r.read()
        if _sha(b) != sha:
            sys.exit(f"{path}: sha256 {_sha(b)} is not the pinned {sha}")
        f.write_bytes(b)
        print("fetched", path)


def link_description() -> None:
    """make_viewer.py (used by place_wrist_camera.py) reads Seeed's URDF from cad/parts/seeed/."""
    if not (B601 / "urdf").exists():
        sys.exit(f"{B601}: run `uv run python scripts/setup/fetch_b601.py` first")
    d = CAD / "seeed" / "Rebot_Arm_description"
    d.mkdir(parents=True, exist_ok=True)
    link = d / "DM"
    if not link.exists():
        link.symlink_to(B601.resolve(), target_is_directory=True)


def main() -> int:
    fetch_step()
    link_description()
    (CAD / "viewer" / "models").mkdir(parents=True, exist_ok=True)
    (CAD / "stl").mkdir(exist_ok=True)
    for g in ALL if "--all" in sys.argv else GENERATORS:
        print("==", g, flush=True)
        subprocess.run([sys.executable, g], cwd=CAD, check=True)
    if "--all" not in sys.argv:            # make_viewer.py's copy of the plate, so both paths give the same file
        import trimesh
        trimesh.load_mesh(CAD / "plate_breadboard.stl").export(CAD / "viewer" / "models" / "plate.stl")
    man = json.loads((ROOT / "cad" / "real_cell_parts" / "manifest.json").read_text())
    OUT.mkdir(parents=True, exist_ok=True)
    same = 0
    for e in man["seeed_derived"]:
        src = CAD / "viewer" / "models" / e["path"]
        shutil.copy2(src, OUT / e["path"])
        ok = _sha(src.read_bytes()) == e["sha256"]
        same += ok
        print(f"{'same' if ok else 'DIFFERS from reference'}  {e['path']}")
    print(f"{len(man['seeed_derived'])} Seeed-derived parts in {OUT} ({same} byte-identical to the reference build)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
