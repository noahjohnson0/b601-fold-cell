# CAD

`parts/` holds one build123d script per group of parts, in the cell's world frame (mm; x forward
from the line through both arm bases, y left, z = 0 on the breadboard tops, y = 0 on the seam
between the two boards).

| Script | Parts |
|---|---|
| `make_plate.py` | base plate on the breadboard grid (Seeed's plate, modified) |
| `make_fixtures.py` | front seam coupler, four corner stops for the swappable folding panels |
| `make_camera_mast.py` | mast foot (also the back seam coupler), camera sleeve, camera cradle, tube fit test |
| `make_power_box.py` | power supply covers (Seeed's, the front one modified) and the tie to the board |
| `make_system.py` | everything bought or wired, as envelopes: table, clamps, e-stop, trays, cables, hub, lamp, laptop |
| `make_wrist_camera.py`, `place_wrist_camera.py` | wrist camera mount (Seeed's, modified), lid, fit test; placed on both grippers |
| `make_viewer.py` | Seeed's arm meshes posed on the boards, for the viewer and the manual |
| `camera_study.py`, `wrist_study.py`, `check_reach.py`, `check_system.py` | the studies behind the layout: line of sight, reach, clearances, cable lengths |
| `manual_text.py`, `make_manual.py` | the assembly manual's words and pictures |

`parts/stl/` has the print files for the parts we designed, each lying the way it prints, as STL
and STEP. The parts derived from Seeed's CAD are not committed (see `NOTICE.md`).

## Build

```
uv sync --extra cad
uv run python scripts/setup/fetch_b601.py
uv run python scripts/setup/build_cad.py          # only the Seeed-derived parts
uv run python scripts/setup/build_cad.py --all    # every script, in dependency order
```

`--all` writes `parts/viewer/models/` (every part placed in the cell), which the CAD viewer, the
manual and the assembly guide read, and rewrites the print files in `parts/stl/` (the STL files come
out byte-identical; STEP files carry a timestamp, so git shows them as changed). After changing a
script, `uv run python scripts/setup/pin_parts.py pin` copies the placed meshes the sim draws into
`real_cell_parts/` and records their hashes.

The studies and checks need a few more packages than the build (`python-fcl`, `rtree`); each
script's docstring says which. `make_manual.py` redraws the manual's pictures with headless Chrome
and needs `serve.sh` running.

## View

```
cad/parts/serve.sh       # then http://localhost:8642 (the 3D viewer) and /manual/ (the manual)
```

The viewer needs `parts/viewer/models/`, so run `build_cad.py --all` first.

Nothing here has been test-fitted: the manual says so on its first page, and its fit tests (tube
socket, wrist camera board) come before the parts that depend on them.
