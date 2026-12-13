"""The cell's MuJoCo scene: the world template both arms are attached to, and the static geometry of
the cell (breadboards, table top, folding panel, camera pole and its foot), all in the simulation
frame of `layout` (z = 0 on the folding surface).

Visual geometry only (contype 0): nothing in the cell collides in MuJoCo. Cloth contact belongs to
the cloth model (`foldcell.teleop.cloth_rt`), which reads the arms' boxes from the MuJoCo model.

    spec = mujoco.MjSpec.from_string(SCENE.format(dt=DT, world=scene_xml(), ...))
    for name, base, yaw in zip(L.ARM_NAMES, L.BASES, L.YAWS):
        b601.attach(spec, name + "_", base, yaw)
"""

from __future__ import annotations

from . import layout as L

DT = 2e-4          # s: physics step of the arm world

SCENE = """<mujoco model="b601_fold_cell">
  <compiler angle="degree" autolimits="true"/>
  <size memory="512M"/>
  <option timestep="{dt}" integrator="{integrator}" gravity="0 0 -9.81" cone="{cone}" impratio="{impratio}" {noslip}/>
  <visual><global offwidth="1280" offheight="720"/><quality shadowsize="4096"/></visual>
  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.82 0.83 0.85" rgb2="0.74 0.75 0.78" width="512" height="512"/>
    <material name="grid" texture="grid" texrepeat="8 8" reflectance="0.05"/>
  </asset>
  <worldbody>
    <light pos="0.3 -0.6 1.5" dir="0 0.5 -1" diffuse="0.9 0.9 0.9" castshadow="true"/>
    <light pos="0.3 0.6 1.2" dir="0 -0.5 -1" diffuse="0.4 0.4 0.45" castshadow="false"/>
    <geom name="table" type="plane" size="1 1 0.01" material="grid"/>
    {world}
  </worldbody>
  <equality>{eq}</equality>
</mujoco>
"""


def scene_xml() -> str:
    """Static visual geometry of the cell in the simulation frame (contype 0, group 1)."""
    v = 'contype="0" conaffinity="0" group="1"'
    bx, by, bz = L.BOARDS["x"], L.BOARDS["y"], L.BOARDS["z"]
    z0 = -L.SURFACE_Z
    g = []
    g.append(f'<geom name="boards" type="box" pos="{sum(bx) / 2} 0 {z0 + sum(bz) / 2}" '
             f'size="{(bx[1] - bx[0]) / 2} {(by[1] - by[0]) / 2} {(bz[1] - bz[0]) / 2}" rgba="0.55 0.57 0.6 1" {v}/>')
    tx, ty, tz = L.TABLE_TOP["x"], L.TABLE_TOP["y"], L.TABLE_TOP["z"]
    g.append(f'<geom name="table_top" type="box" pos="{sum(tx) / 2} 0 {z0 + sum(tz) / 2}" '
             f'size="{(tx[1] - tx[0]) / 2} {(ty[1] - ty[0]) / 2} {(tz[1] - tz[0]) / 2}" rgba="0.45 0.36 0.27 1" {v}/>')
    c, h = L.BENCH_CENTRE, L.BENCH_HALF
    g.append(f'<geom name="panel" type="box" pos="{c[0]} {c[1]} {c[2]}" size="{h[0]} {h[1]} {h[2]}" '
             f'rgba="0.62 0.60 0.56 1" {v}/>')
    p = L.POLE
    g.append(f'<geom name="pole" type="box" pos="{p["centre"][0]} {p["centre"][1]} {z0 + sum(p["z"]) / 2}" '
             f'size="{p["half"]} {p["half"]} {(p["z"][1] - p["z"][0]) / 2}" rgba="0.75 0.76 0.78 1" {v}/>')
    f = L.MAST_FOOT
    g.append(f'<geom name="mast_foot" type="box" pos="{sum(f["x"]) / 2} {sum(f["y"]) / 2} {z0 + sum(f["z"]) / 2}" '
             f'size="{(f["x"][1] - f["x"][0]) / 2} {(f["y"][1] - f["y"][0]) / 2} {(f["z"][1] - f["z"][0]) / 2}" '
             f'rgba="0.2 0.2 0.22 1" {v}/>')
    return "".join(g)


def arm_spec(world: str = "", integrator: str = "implicitfast", edit=None):
    """MjSpec of the cell with both B601 arms attached (A left, B right) and the room floor under
    the table. Same body, joint and actuator names as every other model built here. `edit`, when
    given, rewrites the scene XML before it is parsed (assets, visual settings, a flex)."""
    import mujoco

    from . import b601 as B
    xml = SCENE.format(dt=DT, world=world + scene_xml(), eq="", integrator=integrator,
                       noslip="", cone="elliptic", impratio=10.0)
    spec = mujoco.MjSpec.from_string(edit(xml) if edit else xml)
    for name, base, yaw in zip(L.ARM_NAMES, L.BASES, L.YAWS):
        B.attach(spec, name + "_", base, yaw)
    t = spec.geom("table")                     # the template's floor plane: the room floor, under the table
    t.pos = [0.0, 0.0, L.ROOM_FLOOR_Z - L.SURFACE_Z]
    t.size = [3.0, 3.0, 0.01]
    return spec
