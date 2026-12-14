# In-headset assembly guide (Quest 3, passthrough)

Shows each step of the real cell's assembly manual on the real table: the step's parts as ghosts
at their exact place, a ring and arrow on every board screw hole, the step's text beside the left
hand, warnings in red, the manual's picture, and touch-checks that confirm a part sits where it
should. Runs on the headset alone; the Mac only exports and pushes the file.

## Pieces

| What | Where |
|---|---|
| Step model, generated from the manual, its pictures and the placed meshes | `foldcell/real_cell/build_guide.py`, `tests/test_build_guide.py` |
| The headset's file (`assembly.bin`, format in the module docstring) | `foldcell/real_cell/guide_export.py`, `tests/test_guide_export.py` |
| Export / preview / push / pull the record | `scripts/xr_assembly.py` |
| The guide in the app | `quest_app/app/src/main/cpp/assembly.cpp`, `assembly.h` |
| Pivot solve and rigid fit (tested on the Mac against numpy) | `asm_math.h`, `tests/test_assembly_math.py` |

Sources are read from `cad/parts/` (`$FOLDCELL_CAD_DIR` to override): the manual text and pictures are
committed, the placed meshes are built by `scripts/setup/build_cad.py --all`. When the manual changes,
`scripts/xr_assembly.py push`; the app checks for a new file every 2 s<!--spec:quest_app/app/src/main/cpp/assembly.cpp--> and reloads it.

## Use

```
uv run python scripts/xr_assembly.py push    # export + adb push; no restart needed
```

Turn it on from the options menu (left menu button > Assembly guide), or hold left X + Y for 1 s<!--spec:quest_app/app/src/main/cpp/assembly.cpp-->.

| Control | Does |
|---|---|
| A / B (tap) | next / previous step |
| right stick up/down | step list (A jumps, B closes) |
| right stick left/right | previous / next step |
| right stick click | insertion animation on/off |
| right trigger, held while tilting the controller in a hole | touch-check, or a probe of the nearest board hole |
| left X / left Y | manual picture on/off / pin the panel where it is |
| right B held 1.5 s<!--spec:quest_app/app/src/main/cpp/assembly.cpp--> | register again |

Progress (step, registration, passed checks) is kept in `assembly_state.txt` beside the file.

## Registration

1. Hold right B 1.5 s<!--spec:quest_app/app/src/main/cpp/assembly.cpp--> (or menu > Register to the table). The panel names hole A: a counted hole,
   e.g. "left board, 3rd row from the front edge, 20th hole out from the seam". Holes A-D stay bare
   through every step (`REGISTRATION` in build_guide.py; the test checks 15 mm of clearance).
2. Seat the right controller's handle end in that hole, hold the trigger and slowly tilt the
   controller about 20 degrees each way, then let go. The app solves the point that did not move
   (a pivot) and the controller's own tip offset. Needs 15 degrees of tilt and under 5 mm rms.
3. After two holes the cell snaps to the table (yaw only); from three, full rotation. The residual
   per hole and the rms are shown and logged. A keeps it; a B tap redoes the last hole.
4. The pivot point sits above the board top by an unknown amount (the handle end's radius:
   default 20 mm, an estimate). Push the right stick up/down while registering, or use menu >
   Pivot height, until the virtual board edges and hole dots meet the real ones. Only the cell's
   height depends on it: hole positions and touch-checks compare x and y.
5. The kept registration is saved as a Quest spatial anchor (XR_FB_spatial_entity + storage +
   query) when the runtime has them, and in the state file as stage coordinates either way.

## Measuring the residual (the record)

The in-sample rms flatters: it is fitted to those same holes. The honest number is a probe of holes
the fit never saw. After keeping a registration:

1. Probe 10 or more other bare holes spread over both boards (right trigger in a hole, any step
   whose touch-checks are done, or none). Each logs `err_xy_mm` to the nearest grid hole.
2. Restart the app (anchor restore), probe 5 holes again: the persistence error.
3. `uv run python scripts/xr_assembly.py pull` copies the log and state into
   `logs/assembly/headset/` with a manifest (headset build, assembly.bin sha256, repo commit) and
   prints the summary: registration rms, probe median/p95/max, touch-check passes, pivot quality.

Result so far: **not measured yet** (no headset session).

## Known limits

- Cell height depends on the pivot height setting above; x/y do not.
- The board hole grid assumes the first hole 1 in from each edge (the CAD and the manual's counts).
  If the real boards start at 1/2 in, every probe will show the same ~12.7 mm offset.
- Meshes that hold both sides' pieces (WAGOs, USB-CAN boards, fuses) are split by the sign of y for
  the one-sided wiring steps; `sys_screws` is not drawn (holes are marked instead).
- Steps 1 and 4 are at the bench (print, plate swap): panel and picture only, no ghosts.
