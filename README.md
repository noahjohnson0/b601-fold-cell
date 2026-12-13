# b601-fold-cell

A two-arm cell for folding a washcloth, built around two **reBot Arm B601-DM** arms made by
[Seeed Studio](https://www.seeedstudio.com/). This repository holds:

- a MuJoCo model of the whole cell, built from Seeed's own arm description, with a drive model
  for the arm's Damiao motors;
- the printed parts that turn two breadboards into the cell (base plates, camera mast and cradle,
  wrist camera mounts, board trays, corner stops, power supply covers), as build123d scripts with
  STEP and STL outputs, and an illustrated assembly manual;
- Meta Quest 3 teleoperation: a native OpenXR app (C++, no engine) that shows the simulated cell
  over passthrough and streams the controllers to a Mac, which drives the simulated arms (the
  backend for the real arms is a stub);
- an in-headset assembly guide that registers the cell to the real table and walks through the
  manual step by step;
- an end-to-end latency chain for the teleop loop, from the hand's pose sample to the frame that
  shows the arm move.

![The cell model in MuJoCo](media/cell.png)

*The cell as the teleop sim models it: both arms at the CAD viewer's pose, the washcloth flat on
the folding panel, three test cubes, and the fixtures from the CAD (plain MuJoCo render,
`scripts/render_cell.py`).*

> **Unofficial.** This project is not affiliated with, endorsed by, or supported by Seeed Studio.
> "reBot" and "B601" are Seeed's product names, used here only to say which arm this is for.

## Status

Everything here was designed **before the hardware arrived**. Nothing has been measured on the
real cell yet: the layout, reach and camera views are computed from CAD and Seeed's published
model, and the drive model's friction, damping and rotor inertia are estimates. The backend for
the real arms over CAN is a stub (`foldcell/teleop/arm_backend.py`, `TODO_CAN`); the sim backend
is complete. Labels in `docs/real_cell_spec.md` say where each number comes from (vendor file,
design choice, computed, or estimate).

## Setup

macOS on Apple Silicon is what this has been run on. Python 3.12 and [uv](https://docs.astral.sh/uv/).

```
uv sync
uv run python scripts/setup/fetch_b601.py      # Seeed's B601-DM description, pinned, into third_party/
uv run pytest -q
```

`fetch_b601.py` downloads Seeed's URDF, MJCF and meshes from
[Seeed-Projects/reBot-DevArm](https://github.com/Seeed-Projects/reBot-DevArm) at one pinned
commit and checks every file's SHA-256 against `scripts/setup/b601_manifest.json`. Those files are
not stored in this repository (see Licences).

## Run the sim

```
uv run mjpython scripts/quest_sim.py --no-push      # macOS needs mjpython for the MuJoCo viewer
MUJOCO_GL=cgl uv run python scripts/render_cell.py  # the still above, media/cell.png
```

`quest_sim.py` opens the cell in MuJoCo's viewer and waits for a headset; without one the arms
hold their pose. The cubes are in contact with the finger pads; the washcloth is
`foldcell/teleop/cloth_rt.py`, a real-time XPBD cloth made for feel in the headset, not a
validated cloth model.

## Teleop with a Quest 3

One-time setup (Android SDK and NDK through Homebrew, then the app):

```
scripts/quest_app_setup.sh
uv run python scripts/quest_app.py install       # headset in developer mode, on USB
uv run mjpython scripts/quest_sim.py             # exports the scene, pushes it, restarts the app
```

The app finds the Mac by a UDP beacon on the local network. Hold a grip to move that side's arm,
trigger to close the gripper; the left menu button opens an options menu (camera panels, which
cell parts are shown, re-placing the cell). The headset can show the cell's three cameras (mast
and both wrists) as panels, rendered on the headset or streamed from the Mac exactly as
`foldcell/real_cell/cameras.py` renders them. The docstring of `scripts/quest_sim.py` lists every
control. `scripts/quest_serve.py` serves a WebXR page instead of the app: it streams the controllers from
the headset's browser but does not draw the cell.

## Assembly manual and in-headset guide

The manual is `cad/parts/viewer/manual/index.html` (open it in a browser; its pictures are
committed). The CAD scripts, print files and how to rebuild them are in `cad/README.md`.

The in-headset guide needs the placed meshes, which are built locally:

```
uv sync --extra cad
uv run python scripts/setup/build_cad.py --all
uv run python scripts/xr_assembly.py push
```

How registration works and what has been measured: `docs/xr_assembly.md` (nothing yet: it has
not been used on the real table).

## Latency

`foldcell/teleop/latency.py` timestamps each headset input sample through the loop (t0 pose
sample on the headset ... t7 display of the first frame showing the arm move) and reports four
segments under the same names everywhere: `input_to_command`, `command_to_motion`,
`motion_to_photon`, `hand_to_photon`. `quest_sim.py --record <file.jsonl>` writes every sample;
`scripts/xr_lat/` breaks a record down by stage.

Measured so far, with its record:

| Segment | Where | p50 | p95 | Record |
|---|---|---|---|---|
| `command_to_motion`, 2 deg step, J1..J6 | sim drive model, 500 Hz feedback | 10 / 12 / 4 / 4 / 2 / 2 ms | 11.1 / 12 / 4 / 4 / 2 / 2 ms | `results/latency/step_response_sim_20261213T194753Z.json` |

This is the drive model's delay to the first encoder count past the noise threshold, quantised
by the 2 ms feedback period, not a measurement of the real arm. No end-to-end headset record is
published yet; `scripts/b601_step_response.py --backend b601-dm` is the same measurement on the
real arm once the CAN backend exists.

## Layout

```
foldcell/real_cell/   the arm (b601.py), cell layout, MuJoCo scene, fixtures, cameras, assembly guide model
foldcell/teleop/      Quest server, latency chain, arm backends, headset scene export, camera panels, cloth_rt
quest_app/            native Quest 3 app (OpenXR, NativeActivity, C++17)
cad/parts/            CAD scripts, print files (stl/), CAD viewer and assembly manual (viewer/)
cad/real_cell_parts/  the placed meshes the sim draws (pinned outputs of cad/parts, with hashes)
scripts/              sim, teleop, setup, assembly guide, camera view checks, latency tools
docs/                 cell spec, assembly guide
```

## Licences

- This repository's code, CAD scripts, documentation and the parts we designed: MIT (`LICENSE`).
- Seeed's B601-DM description (URDF, MJCF, meshes) and CAD are **CERN-OHL-W-2.0**, Seeed's
  work, and are not stored here: `scripts/setup/fetch_b601.py` and
  `scripts/setup/build_cad.py` fetch them from Seeed's repository at a pinned commit.
- Parts made by modifying Seeed's CAD (the base plate on a breadboard grid, the power supply
  front cover, the wrist camera mount) are built locally by `scripts/setup/build_cad.py` and are
  CERN-OHL-W-2.0 like their originals. See `NOTICE.md`.

The B601-DM arm, its description and its CAD are by Seeed Studio. Thanks to Seeed for publishing
them openly.
