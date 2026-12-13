"""Seeed's B601-DM base plate plus through-holes on a 1 inch breadboard grid.
Base centre sits over a breadboard hole. Holes 7.0 mm: clears 1/4-20 (6.35) and M6.
Board is Thorlabs PBG11105: at most 6 mm of screw below its top surface. A 3/4 in screw under a 1/4 in
washer must therefore stand on a 12.25 mm land, so each hole has a counterbore from the top.
Seeed's STEP is drawn upside down: its z max face is the TABLE face (pockets for the M4x75 and M3 heads that hold the
arm column, checked in reBot_B601_DM_v1.1_20260625.step). So the new counterbores go in from z min and the part is turned over on export."""
import math, pathlib
from build123d import import_step, export_step, export_stl, Cylinder, Pos, Box, Rotation
H = pathlib.Path(__file__).parent; IN = 25.4; D = 7.0
SCREW, WASHER, LAND, CB_D = 0.75*IN, 1.6, 12.25, 20.0
src = import_step(str(H/"01_BASE_Plate_seeed.step")); s = src.solids()[0]; b = s.bounding_box()
t = b.size.Z; zc = (b.min.Z+b.max.Z)/2
XY = [(x*IN, y*IN) for x in (-2, 0, 2) for y in (-3, 3)]
p = s
for x, y in XY:
    pad = Pos(x, y, zc)*Cylinder(CB_D/2, t)     # is the whole counterbore footprint solid plate?
    print((round(x,1), round(y,1)), "washer land solid %.3f" % ((s & pad).volume/pad.volume))
    p = p - Pos(x, y, zc)*Cylinder(D/2, t+2)
    p = p - Pos(x, y, b.max.Z-LAND-5)*Cylinder(CB_D/2, 10)
print("outline", [round(v,2) for v in (b.size.X,b.size.Y,t)], "solids", len(p.solids()), "valid", p.is_valid)
print("removed mm3 %.1f expected %.1f" % (s.volume-p.volume, len(XY)*math.pi/4*(D*D*LAND+CB_D**2*(t-LAND))))
for w in (1.3, WASHER, 2.0): print("washer %.1f mm -> screw into board %.2f mm (limit 6)" % (w, SCREW-w-LAND))
print("gap counterbore to 92 mm column: %.1f mm" % (3*IN-CB_D/2-46))
for i, name in ((b.max.Z-.05,"table face"),(b.min.Z+.05,"arm face")):
    sl = s & Pos(0,0,i)*Box(300,300,.02); print(name, "face area cm2 %.1f of 280" % (sl.volume/.02/100))
out = Rotation(180,0,0)*Pos(0,0,-b.max.Z)*p
export_step(out, str(H/"plate_breadboard.step")); export_stl(out, str(H/"plate_breadboard.stl")); export_stl(out, str(H/"viewer/models/plate.stl"))
