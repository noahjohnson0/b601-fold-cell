"""Front seam coupler and corner stops (the back coupler is part of mast_foot, see make_camera_mast.py) for the two PBG11105 boards and the swappable folding panels.
World frame mm: x forward from the base line, y left, z=0 board top, seam at y=0.
ONE screw everywhere: 1/4-20 x 3/4 in + washer on a 12.25 mm land = 4.8-5.5 mm into the board (limit 6)."""
import pathlib, itertools
from build123d import *
H=pathlib.Path(__file__).parent; M=H/"viewer/models"; S=H/"stl"; S.mkdir(exist_ok=True); M.mkdir(parents=True,exist_ok=True)
IN=25.4; T=14.0; LAND=12.25; CB=20.0; D=6.8
PX0,PD,PW,PT=84.0,15*IN,20*IN,0.75*IN      # panel: back edge, depth, width, total thickness
GAP=0.75                                   # panel to stop, each side
def box(x0,x1,y0,y1,z0,z1): return Pos((x0+x1)/2,(y0+y1)/2,(z0+z1)/2)*Box(x1-x0,y1-y0,z1-z0)
def drill(p,x,y,slot=0.):
    for d,z0,z1 in ((D,-1,T+1),(CB,LAND,T+20)):
        c=Cylinder(d/2,z1-z0)
        for s in ((-slot,slot) if slot else (0,)): p-=Pos(x,y+s,(z0+z1)/2)*c
        if slot: p-=Pos(x,y,(z0+z1)/2)*Box(d,2*slot,z1-z0)
    return p
def coupler(x0,x1,rows):                   # right-hand holes are slots: board edges are not exact
    p=box(x0,x1,-95,95,0,T); p=fillet(p.edges().filter_by(Axis.Z),6)
    for x in rows:
        for y in (1,3): p=drill(p,x*IN,y*IN); p=drill(p,x*IN,-y*IN,1.5)
    return p
def stop(x_wall,back):                     # left side (+y); x_wall = panel edge
    s=1 if back else -1; e=x_wall-s*GAP; yi=PW/2+GAP
    xs=sorted((e-s*10,e)); p=box(*xs,225,294,0,PT-.5)
    xl=sorted((e-s*10,e+s*60)); p+=box(*xl,yi,294,0,T)
    if back: p+=box(e-10,e,225,294,0,25.5)+box(e-10,e+9,225,294,22.5,25.5)   # lip the panel hooks under
    for x in ((4,5) if back else (17,18)): p=drill(p,x*IN,11*IN)
    return p
MAKE={"coupler_front":lambda:coupler(469,506,(19,)),
   "stop_back_left":lambda:stop(PX0,True),"stop_back_right":lambda:mirror(stop(PX0,True),Plane.XZ),
   "stop_front_left":lambda:stop(PX0+PD,False),"stop_front_right":lambda:mirror(stop(PX0+PD,False),Plane.XZ)}
P={}
panel=box(PX0,PX0+PD,-PW/2,PW/2,0,PT); src=import_step(str(H/"plate_breadboard.step")).solids()[0]
for k,f in MAKE.items():               # exported one by one: the open viewer shows each as it lands
    p=P[k]=f(); b=p.bounding_box(); print(k,"solids",len(p.solids()),"valid",p.is_valid,[round(v,1) for v in (*b.min,*b.max)])
    export_stl(p,str(M/f"{k}.stl")); export_step(p,str(S/f"{k}.step"))
    q=Pos(-b.min.X,-b.min.Y,-b.min.Z)*p
    if "stop_back" in k: q=Rotation(0,-90,0)*q; c=q.bounding_box(); q=Pos(-c.min.X,-c.min.Y,-c.min.Z)*q   # back wall on the bed, lip points up
    c=q.bounding_box(); print("   print size",[round(v,1) for v in c.size]); export_stl(q,str(S/f"{k}.stl"))
A={**P,"panel":panel,"plate_left":Pos(0,254,0)*src,"plate_right":Pos(0,-254,0)*src}
bad=0
for (a,p),(b,q) in itertools.combinations(A.items(),2):
    i=p&q; v=0 if i is None else sum(s.volume for s in i.solids()) if hasattr(i,"solids") else 0
    if v>1: bad+=1; print("CLASH",a,b,round(v,1))
print("pairs",len(A)*(len(A)-1)//2,"clashes",bad)
