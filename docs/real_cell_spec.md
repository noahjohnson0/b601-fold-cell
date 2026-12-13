# Cell spec: two reBot B601-DM arms folding a towel

The real cell's layout, as the MuJoCo scene uses it. Written 2026-12-12, before any hardware arrived: **nothing here has
been measured on the real cell.** Labels: **V** = read from a vendor file or datasheet, **N** = the size of a part already on
hand (the table), **D** = chosen in our design, **C** = computed from the design, **E** = estimate.

## 1. Files, frame, units

The layout lives in `cad/parts/`. The scripts and the print files are committed; `viewer/models/` is built from them by
`scripts/setup/build_cad.py --all` (it needs Seeed's files, which are fetched, not stored). The numbers below are enough to build
the scene without it.

| File | What it defines |
|---|---|
| `viewer/index.html` | the 3D page; boards, panel, towel, board screws and the overhead view are written in its script |
| `viewer/system.json` | part list (file, colour, group), cable lengths, and where each size came from |
| `viewer/params.json` | arm mesh list and colours |
| `viewer/models/*.stl` | every part **already placed in the world frame, in mm**, except `plate.stl` (centred; place at y = +254 and -254) |
| `make_viewer.py` | arm base poses, forward kinematics from the URDF, the pose drawn on the page |
| `make_plate.py`, `make_fixtures.py`, `make_camera_mast.py`, `make_wrist_camera.py`, `make_power_box.py`, `make_system.py` | one script per group of parts |
| `place_wrist_camera.py` | wrist camera position on the gripper |
| `camera_study.py`, `wrist_study.py`, `check_system.py` | 20 calculated fold poses, visibility, clearances |
| `stl/` | the same printed parts in print orientation. **Not** for the scene |

The page is served by `serve.sh` at http://localhost:8642. `armL_*.stl` and `armR_*.stl` are frozen in one pose, grouped by colour
rather than by link; for a moving arm use Seeed's model (section 3).

**World frame:** millimetres in our files; multiply by 0.001 for MuJoCo. Right-handed, x forward from the line through both arm
bases toward the towel and the table's front edge, y left, z up. z = 0 is the top of the breadboards; y = 0 is the seam between them.

Fixed geometry, mm:

| Item | x | y | z | Source |
|---|---|---|---|---|
| Two breadboards, 24 x 24 x 0.98 in | -101.6 to 508 | -609.6 to 609.6 | -24.9 to 0 | V size, D place |
| Table top, 60 x 22 x 1 in | -50.8 to 508 | -762 to 762 | -50.4 to -25 | N size, D place |
| Arm base plate, each | -70 to 70 | base y +-100 | 0 to 14 | V outline |
| Folding panel | 84 to 465 | -254 to 254 | 0 to 19.05 | D |
| Camera pole, 25.4 square | centre -50.8 | centre 0 | 4 to 1223.2 | D |
| Mast foot (tower included) | -95 to 45 | -95 to 95 | 0 to 104 | D |
| Power supply in its covers, each side | 26.5 to 289 | 620 to 741, and -741 to -620 | -25 to 15 | C |
| E-stop module, right arm | 70 to 218 | -555 to -425 | 0 to 70 | E size |
| Lamp bar, 432 wide, on the pole | centre 40 | centre 0 | centre 1090 | E |

Corner stops rise at most 6.5 mm above the panel surface (back pair, a lip over its back corners); the front pair stays below it.
For collision, the panel, boards, pole, mast foot and back stops matter most.

## 2. Arm bases

| Arm | base_link origin, mm | base_link origin, m | Yaw |
|---|---|---|---|
| Left | (0, +254, 0) | (0, 0.254, 0) | 0 |
| Right | (0, -254, 0) | (0, -0.254, 0) | 0 |

- Spacing is 508 mm (20 in), **D**. Both arms face +x and are **not mirrored**: same model, same joint signs.
- Seeed's `base_link` origin is the underside of the base plate, so it sits at z = 0. Seeed's base mesh already includes a 14 mm
  plate with the same 140 x 200 mm outline as ours; do not add ours on top. Only the bolt holes differ.
- The plates can move outward in 25.4 mm steps. 508 mm is the plan: wider spacing makes the sideways fold run out of reach.
- Computed reach, gripper straight down: 500 mm from the base axis at the surface, 450 mm at 80 mm above it. Arm reach 767 mm.
- The joint limits let the arms hit the camera pole from about 70 deg of base turn off zero. The real cell needs a limit there; the
  value is not decided. Put the pole in the scene.

## 3. Arm and gripper

Source: [Seeed-Projects/reBot-DevArm](https://github.com/Seeed-Projects/reBot-DevArm), commit `afdbca95a088a2510375db7808abb2e0a36ac44b`,
folder `Rebot_Arm_description/DM/`. Not stored in this repo: `scripts/setup/fetch_b601.py` fetches the whole `DM/` folder at that
commit (mesh paths are relative) into `third_party/seeed_b601/`. It is CERN-OHL-W-2.0; see its `LICENSE` and `mjcf/SOURCE_LICENSE.txt`.

- URDF: `urdf/ReBot_Arm_DM.urdf`. It loads without ROS.
- **MuJoCo files already exist:** `mjcf/rebotarm_b601_colored.xml` (full meshes, segmented finger collision),
  `rebotarm_b601_kinematic.xml`, `rebotarm_b601_stl.xml`, `simple_rebotarm.xml`. The scene starts from the colored one, strips its demo
  table, cubes, lights and camera, and attaches it twice with a name prefix.

Joints, from the URDF (**V**):

| Joint | Range, rad | Effort | Velocity limit in file |
|---|---|---|---|
| joint1, base turn | -2.8 to 2.8 | 27 N m | 50 |
| joint2, shoulder | -3.14 to 0 | 27 N m | 50 |
| joint3, elbow | -3.14 to 0 | 27 N m | 50 |
| joint4, wrist pitch | -1.87 to 1.57 | 7 N m | 200 |
| joint5, wrist side bend | -1.57 to 1.57 | 7 N m | 200 |
| joint6, wrist roll | -3.14 to 3.14 | 7 N m | 200 |
| finger_left | 0 to 0.05 m | 8 N | 0.08 m/s |
| finger_right | -0.05 to 0 m | 8 N | 0.08 m/s |

- The velocity limits of 50 and 200 rad/s are file placeholders in our judgement (**E**), not speeds to command.
- The MJCF gives every joint damping 0.8 and armature 0.01. These look like defaults, not measurements of this arm (**E**).
- **Gripper:** Seeed's stock parallel jaw. Each finger slides 0 to 50 mm, so 0 to 100 mm between them; `finger_right` mimics
  `finger_left` times -1. Fingers move along the local y of `end_link`.
- **Fingertip point:** the `end_link` origin; local **+x points out of the fingers**. The MJCF site called `tcp` is at
  x = -0.105, back at the palm, so do not use it as the fingertip. At all joints zero, the fingertip is at (260.3, 0, 191.7) mm from the base.
- Seeed's start pose, signs mapped to the URDF: joints (0, -0.8, -0.8, 0.2, 0, 0) rad.
- Pose on the 3D page, fingertips at (424.5, +-150, 49) mm with the fingers 40 mm apart: left (-0.2402, -2.2840, -1.9475, 1.2342, 0, 1.3307), right
  (0.2402, -2.2840, -1.9475, 1.2342, 0, -1.3305). Use it to check your transforms against the page.
- Payload 1.5 kg (**V**). The wrist camera with its mount, screws and cable is about 70 g per arm (**E**).

## 4. Cameras

Three cameras. Poses are in metres, in MuJoCo's convention (camera looks along its -z, +y is up in the picture).

| | Overhead | Wrist, one per arm |
|---|---|---|
| Model | Logitech C920x, on the mast | innomaker U20CAM-1080P (Amazon B0H78CKVPR; match to the U20CAM-1080P-S1 manual not confirmed) |
| Parent body | world | `end_link` |
| `pos` | `0.0449 0 0.8489` | `-0.10407 0 -0.09376` |
| `xyaxes` | `0 -1 0  0.9659 0 0.2588` | `0 1 0  0.5658 0 -0.8246` |
| Looks along | 75 deg below horizontal, forward | `0.8246 0 0.5658` in `end_link`: toward the fingertips |
| Native resolution | 1920 x 1080 | 1920 x 1080 |
| Field of view | 70.42 x 43.3 deg, Logitech's figure for the C920, not the C920x | 106 deg horizontal, 130 deg diagonal (**V** manual; the same manual also says 103); about 60 deg vertical (**E**) |
| Pinhole intrinsics | fx = fy = 1360, centre (960, 540) (**C**, uncalibrated) | none; wide lens with strong distortion |
| MuJoCo `fovy` | 43.3 | 59.6 for the right height, 73.5 for the right width; a flat MuJoCo camera cannot match both |

**Overhead.** The lens point is (44.9, 0, 848.9) mm. The picture covers, on the panel surface (z = 19), x -52 to 662 mm; its width is 1096 mm at the back
and 1356 mm at the front. That includes the whole panel and both arm bases. Over 20 calculated fold poses it saw 78% of the towel on
average and 52% at worst, but only 1% of the left and 9% of the right fingertip surface: the grippers hide their own tips. Those
figures were computed without the wrist mounts. The mount slides along the pole, so height and tilt will change when the real picture
is set up; make them parameters. Estimated shake is about 10 to 13 Hz.

**Wrist.** On Seeed's UVC32 mount with small changes, on the gripper tab facing away from the joint 5 motor. In the pose above the left
lens is at (424.5, 243.8, 153.1) mm looking along (0, -0.566, -0.825), the right is its mirror image. Both fingertips were in frame in all 20
fold poses, with at least 88% of the camera-facing tip surface visible. The study used a lens model where angle grows linearly with
picture radius, 106 deg across 1920 px. For realistic pictures, render wider and warp with that model. Picture orientation (which way up) is
unknown until the camera is mounted.

- The mounts add collision shape: `viewer/models/wristL_*.stl` and `wristR_*.stl`, in world mm at the pose above. Apply the inverse of
  that `end_link` pose to get them in the gripper's frame.
- Wrist roll should stay within +-90 deg, both cameras outward. At joint 6 = 0 the half fold's 180 deg pose touches the arm's own upper link.
- Lighting: one LED bar, clamped to the pole above the overhead camera. Brightness, colour and weight unknown.

## 5. Folding surface

- Panel: 381 mm in x by 508 mm in y (15 x 20 in), x 84 to 465, y -254 to 254. Top at **z = 19.05 mm** above the breadboards (**D**).
- Every panel is built up to the same 3/4 in total, so the height does not change when the surface is swapped. Carpet pile and cloth
  will really compress by an unknown amount.
- Four materials: **wood** (plain plywood), **tile**, **carpet**, **cloth** (plain cloth over plywood). Each is loose in four printed
  corner stops with 0.75 mm of play per side; nothing holds the front down.
- No product is chosen or bought for any of them. Colours and textures on the 3D page are invented. No friction value has been
  measured: randomise friction, and sample all four looks.
- Around the panel the surface is aluminium breadboard with a 1 in hole grid. The bare areas may be covered with black 1/8 in neoprene.

## 6. Towel

- Planned: a square terry cotton washcloth, 300 x 300 mm (**D**), lying flat on the panel, centred at (274.5, 0): x 124.5 to 424.5, y -150 to 150.
- The page draws it 3 mm thick. The headset cloth (`foldcell/teleop/cloth_rt.py`) uses 0.45 kg/m2, so 40.5 g, and 3 mm thickness, both **E**.
- **Not bought.** Real size, weight, thickness, stiffness, colour, hems and friction are all unknown. Weigh and measure one, then update the sim.
- The real gripper holds cloth with a plain two-finger pinch.

## 7. Undecided or estimated

**Undecided**

1. Towel product, and the four surface products.
2. Camera resolution and rate for recording, and how pictures are cropped for the policy.
3. Overhead camera height and tilt, final only once the real picture is seen.
4. Wrist roll during folding (which way the fingers open); it decides self-contact and what the wrist cameras see.
5. Base-turn and speed limits for teleoperation.
6. The fold itself: in half, in quarters, or thirds, and whether one or both arms carry the edge. The 20 poses cover half and quarter folds.

**Estimated or unverified**

1. Both cameras' lens figures, until calibrated. The wrist lens position is estimated to a few mm from a sister board's 3D model.
2. Joint friction, damping, armature, gearbox play, controller gains and delay of the real arms. Nothing in the repo measures them.
3. Arm base heights and the 508 mm spacing, until the plates are printed and bolted down.
4. Table rails and legs, e-stop module, lamp and stop button sizes.
5. Cables on the arms are not modelled beyond the wrist camera lead.
6. Clearances come from 20 static poses, the start and zero poses, and straight joint moves between them, not from whole folds.
