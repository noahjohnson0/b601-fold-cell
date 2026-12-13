# Notices

## Seeed Studio reBot Arm B601-DM

The B601-DM arm is designed and sold by Seeed Studio. Its robot description (URDF, MJCF, meshes)
and its CAD are published by Seeed in
[Seeed-Projects/reBot-DevArm](https://github.com/Seeed-Projects/reBot-DevArm) under the
**CERN Open Hardware Licence Version 2 - Weakly Reciprocal (CERN-OHL-W-2.0)**.

None of those files is stored in this repository. They are downloaded at setup, from commit
`afdbca95a088a2510375db7808abb2e0a36ac44b`, with every file checked against a SHA-256 list:

| Script | What it fetches | Where it goes (gitignored) |
|---|---|---|
| `scripts/setup/fetch_b601.py` | `Rebot_Arm_description/DM/` (URDF, MJCF, meshes, licence files) | `third_party/seeed_b601/` |
| `scripts/setup/build_cad.py` | `hardware/reBot_B601_DM/3D_Printed_Parts/01_BASE_Plate.step`, the three `DM-power-*.stp` covers, `hardware/camera-mounts/b601-camera-mounts/UVC32_mount.step` | `cad/parts/*_seeed.step` |

### Parts built from Seeed's CAD

`scripts/setup/build_cad.py` builds these parts from Seeed's STEP files. They are Seeed's
designs, modified or only re-placed, so they are CERN-OHL-W-2.0, not MIT, and are not committed here.
Their source is Seeed's STEP file plus the script named, both of which are public.

| Part | Script | Change from Seeed's part |
|---|---|---|
| `base_plate` | `cad/parts/make_plate.py` | through-holes and counterbores on a 1 in breadboard grid |
| `psu_front` | `cad/parts/make_power_box.py` | inlet and XT60 openings closed; cable gland, wire holes, zip-tie bridge, mains/24 V wall and label added |
| `psu_rear`, `psu_slider` | `cad/parts/make_power_box.py` | none (placed for printing and for the scene) |
| `wrist_mount` | `cad/parts/make_wrist_camera.py` | wider cable window, rear cheek relieved for the gripper motor, pegs and M3 ears for a printed lid in place of M2 screws |

Everything else in this repository, including the other printed parts in `cad/parts/stl/`, is
under the MIT licence in `LICENSE`.

### Pictures

`media/cell.png` and the assembly manual's pictures (`cad/parts/viewer/manual/img/`) are renders
that show Seeed's arm and the parts above. The designs shown are Seeed's, under CERN-OHL-W-2.0.

This project is unofficial and not affiliated with Seeed Studio.
