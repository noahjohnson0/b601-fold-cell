"""Fetch Seeed's official reBot Arm B601-DM description (URDF, MJCF, meshes), pinned to one commit.

Source: https://github.com/Seeed-Projects/reBot-DevArm, directory Rebot_Arm_description/DM, licence
CERN-OHL-W-2.0 (the repository's). Nothing is committed but this script and its manifest
`b601_manifest.json` (path, size, sha256 of every file at REV). The files land in
`third_party/seeed_b601/` (gitignored), laid out as in the repository's DM/ directory, so the
MJCF's `meshdir="../meshes"` and the URDF's `../meshes/...` resolve unchanged.

    python scripts/setup/fetch_b601.py            # download what is missing or wrong, verify all
    python scripts/setup/fetch_b601.py check      # verify only; exit 1 on any mismatch
    python scripts/setup/fetch_b601.py pin        # maintainers: rewrite the manifest at REV

Plain anonymous GETs with a generic User-Agent; standard library only.
"""
from __future__ import annotations

import hashlib
import json
import os
import sys
import urllib.request
from pathlib import Path

REPO = "Seeed-Projects/reBot-DevArm"
REV = "afdbca95a088a2510375db7808abb2e0a36ac44b"          # main, 2026-12-11T15:16:15Z
SUBDIR = "Rebot_Arm_description/DM"
UA = "asset-fetch/1.0"
HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
MANIFEST = HERE / "b601_manifest.json"
DEST = Path(os.environ.get("FOLDCELL_B601_DIR", ROOT / "third_party" / "seeed_b601"))


def _get(url: str) -> bytes:
    req = urllib.request.Request(url, headers={"User-Agent": UA})
    with urllib.request.urlopen(req, timeout=120) as r:
        return r.read()


def _sha(b: bytes) -> str:
    return hashlib.sha256(b).hexdigest()


def pin() -> None:
    tree = json.loads(_get(f"https://api.github.com/repos/{REPO}/git/trees/{REV}?recursive=1"))
    files = [t["path"][len(SUBDIR) + 1:] for t in tree["tree"]
             if t["type"] == "blob" and t["path"].startswith(SUBDIR + "/")]
    out = []
    for p in sorted(files):
        b = _get(f"https://raw.githubusercontent.com/{REPO}/{REV}/{SUBDIR}/{p}")
        out.append(dict(path=p, size=len(b), sha256=_sha(b)))
        f = DEST / p
        f.parent.mkdir(parents=True, exist_ok=True)
        f.write_bytes(b)
    MANIFEST.write_text(json.dumps(dict(repo=REPO, rev=REV, subdir=SUBDIR, licence="CERN-OHL-W-2.0",
                                        files=out), indent=1) + "\n")
    print(f"pinned {len(out)} files at {REV[:10]}")


def check(fetch: bool) -> int:
    man = json.loads(MANIFEST.read_text())
    bad = 0
    for e in man["files"]:
        f = DEST / e["path"]
        ok = f.exists() and f.stat().st_size == e["size"] and _sha(f.read_bytes()) == e["sha256"]
        if not ok and fetch:
            b = _get(f"https://raw.githubusercontent.com/{man['repo']}/{man['rev']}/{man['subdir']}/{e['path']}")
            if _sha(b) == e["sha256"]:
                f.parent.mkdir(parents=True, exist_ok=True)
                f.write_bytes(b)
                ok = True
        if not ok:
            bad += 1
            print("BAD", e["path"])
    print(f"{len(man['files']) - bad}/{len(man['files'])} files ok in {DEST} ({man['repo']} @ {man['rev'][:10]})")
    return 1 if bad else 0


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "fetch"
    if cmd == "pin":
        pin()
    else:
        sys.exit(check(fetch=cmd == "fetch"))
