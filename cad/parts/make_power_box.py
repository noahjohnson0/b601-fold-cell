"""Power box: Seeed's own 24 V Mean Well covers (reBot-DevArm, hardware/reBot_B601_DM/3D_Printed_Parts/DM-power-*.stp, CERN-OHL-W-2.0) on an LRS-350-24, one set per supply.
Rear cover and slider are used as published. The front cover changes only where the parts used here differ: the IEC inlet and XT60 openings are closed, and a PG11 cable gland
for the bare 16/3 cord, two 14 AWG holes, a zip-tie bridge, a mains/24 V wall and a label are added. The tie that fixes each supply to the breadboard is ours.
Supply numbers: Mean Well LRS-350-SPEC 2025-09-12, case 207A. Local frame, mm: X along the supply from its terminal end, Y across from the pin 1 side, Z up from its base.
World frame as make_fixtures.py. The covers hold each supply 5 mm above the table top at z=-25."""
import pathlib, itertools, math
from build123d import *
H=pathlib.Path(__file__).parent; M=H/"viewer/models"; S=H/"stl"
L,W,Z=215.,115.,30.; pin=lambda n:10.7+9.5*(n-1)
X0=71.5; TZ=-25.; LIFT=5.; Y0={"L":622.6,"R":-737.6}; TIE=(254.0,584.2); EDGE=609.6   # one supply in the 6 in strip of table at each side; tie screw in the 13th row, outermost column
GY,GZ,GLAND=16.6,15.5,18.8                                      # PG11 gland on the mains side, clamps 5-10 mm cord
DC=((87.,15.),(98.,15.)); WALLY=34.45                           # 24 V holes (-V, +V); wall between pins 3 and 4
def box(x0,x1,y0,y1,z0,z1): return Pos((x0+x1)/2,(y0+y1)/2,(z0+z1)/2)*Box(x1-x0,y1-y0,z1-z0)
def cy(r,x,z,y0,y1): return Pos(x,(y0+y1)/2,z)*Rotation(90,0,0)*Cylinder(r,abs(y1-y0))
def cx(r,y,z,x0,x1): return Pos((x0+x1)/2,y,z)*Rotation(0,90,0)*Cylinder(r,abs(x1-x0))
def cz(r,x,y,z0,z1): return Pos(x,y,(z0+z1)/2)*Cylinder(r,z1-z0)
def put(p,s): return Pos(X0,Y0[s],TZ+LIFT)*p                       # not turned: terminals face the back on both sides. 115/230 V switch faces out on the right, faces the board on the left (set it first)
def seeed(n): return import_step(str(H/n)).solids()[0]
FRONT=Plane(origin=(20,57.5,-2.5),x_dir=(-1,0,0),z_dir=(0,1,0)); REAR=Plane(origin=(195,57.5,-2.5),x_dir=(1,0,0),z_dir=(0,-1,0)); SLIDE=FRONT*Plane(origin=(24,2.5,1.2),x_dir=(0,0,-1),z_dir=(-1,0,0)).location
def front():
    p=FRONT.location*seeed("power_front_cover_seeed.step")       # front wall is local x -45..-42.5, room 2.5 mm taller than the supply
    p+=box(-45,-42.5,.6,114.4,1.1,30.4)
    p+=box(-43,-1,WALLY-1.2,WALLY+1.2,.3,32.6)
    p+=box(-42.6,-33.5,82,84,8,12.6)+box(-42.6,-33.5,101,103,8,12.6)+box(-36.5,-33.5,82,103,8,12.6)  # both 24 V leads lie on this bar and are zip-tied to it
    for a,b,c in ((-3,-.5,1),(115.5,118,-1)):                    # same screw holes, recut: two countersink faces in the published STEP do not mesh
        p+=box(26,39,a,b,6,19); p-=Pos(32.5,a if c>0 else b,12.5)*Rotation(90*c,0,0)*(csk(9)+Pos(0,0,-4)*Cylinder(2.15,10))
    p-=cx(GLAND/2,GY,GZ,-50,-40)
    for y,z in DC: p-=cx(2.3,y,z,-50,-40)
    t=Plane(origin=(-8,57.5,35),x_dir=(-1,0,0),z_dir=(0,0,1))
    for k,(s,f) in enumerate((("115 V ONLY",9),("UNPLUG FIRST",7.5))): p-=extrude(t*Pos(0,9-18*k)*Text(s,font_size=f,font_style=FontStyle.BOLD),-.6)
    return p
def rear(): return REAR.location*seeed("power_rear_cover_seeed.step")
def slider(): return SLIDE*seeed("power_slider_seeed.step")
def tie():                                                       # x = outward from the board edge, y along the edge, z=0 board top. Screw it to the supply first, then to the board
    z=TZ+LIFT+12.5
    p=box(5,10,-11,11,-19,14)+box(-39.6,10,-11,11,0,14)
    p-=cz(3.5,-25.4,0,-2,20); p-=cz(10,-25.4,0,12.25,30); p-=cx(2.2,0,z,2,13)
    return p
def put_tie(t,s): c=1 if s=="L" else -1; return Pos(TIE[0],c*EDGE,0)*Rotation(0,0,90*c)*t
def case():
    p=box(0,L,0,W,0,Z); p-=box(-1,18,1.2,W-1.2,12,Z+1); p-=box(-1,1.5,1.2,W-1.2,1.5,Z+1)
    for y in (0,W):
        for x in (8.3,16.5,61.5,69.5): p-=box(x-1.8,x+1.8,y-1.2,y+1.2,-1,23)
        for x in (32.5,182.5): p-=cy(2.05,x,12.5,y-5,y+5)
    for x,y in itertools.product((32.5,182.5),(32.5,82.5)): p-=cz(2.05,x,y,-1,3)
    c=(L-47.45,W-36.7)
    for r0,r1 in ((24,28),(12,16)):
        for a in (45,135,225,315): p-=Pos(*c,Z)*Rotation(0,0,a)*extrude((Circle(r1)-Circle(r0))&Pos(r1*.72,0)*Rectangle(r1*1.0,r1*1.25),-1)
    for y0,x in itertools.product((15,65),(42,48,54)): p-=box(x-1.5,x+1.5,y0,y0+35,Z-1,Z+1)                # top slots, read off Seeed's photo
    return p-box(129.5,143.7,-1,1.,9.2,18.4)
def terminals():
    p=box(2,17.9,5,93,12,22)
    for n in range(1,10): p-=box(1,18,pin(n)-4,pin(n)+4,17,23); p+=cz(3.2,9.5,pin(n),16,20.5)
    return p
def gland():
    x=-45; hx=lambda a,h:Pos(a,GY,GZ)*Rotation(0,90,0)*extrude(RegularPolygon(12.7,6),h)
    return cx(9.2,GY,GZ,x,x+9)+hx(x-8,8)+cx(10,GY,GZ,x-22,x-8)+(hx(x+2.5,5)-cx(9,GY,GZ,x,x+20))-cx(4.1,GY,GZ,x-30,x+20)
def csk(h):                                                      # M4 countersunk, head flush at z=0, pointing down
    return Pos(0,0,-1.15)*Cone(2,4.15,2.3)+Pos(0,0,-h/2)*Cylinder(1.95,h)
def bolts(s):                                                    # cover screws; the one through the tie is drawn with the tie
    o=[Pos(x,-3,12.5)*Rotation(90,0,0)*csk(6) for x in (32.5,182.5)]+[Pos(32.5,W+3,12.5)*Rotation(-90,0,0)*csk(6)]+[Pos(32.5,y,-2.5)*Rotation(180,0,0)*csk(5) for y in (32.5,82.5)]
    t=W+3+5; o+=[cy(3.8,182.5,12.5,t+.8,t+3.6)+cy(4.5,182.5,12.5,t,t+.8)+cy(1.95,182.5,12.5,t-11.2,t+1)]
    k=Compound(children=[q.solids()[0] for q in o]); return mirror(k,Plane((0,W/2,0),z_dir=(0,1,0))) if s=="L" else k   # left supply: tie on the other side
def parts(): return {"psu_case":case(),"psu_terminals":terminals(),"psu_switch":box(129.9,143.3,.2,1,9.6,18),"psu_front":front(),"psu_slider":slider(),"psu_rear":rear(),"psu_gland":gland(),"psu_bolts":bolts("L")}
def vol(a,b):
    v=0
    for x in a.solids():
        for y in b.solids():
            c=x&y; v+=0 if c is None else sum(w.volume for w in c.solids())
    return v
def save(k,q):
    c=q.bounding_box(); q=Pos(-c.min.X,-c.min.Y,-c.min.Z)*q; export_stl(q,str(S/f"{k}.stl"),tolerance=.02); print("   print",k,[round(v,1) for v in q.bounding_box().size],"cm3 %.1f"%(q.volume/1000),flush=True)
if __name__=="__main__":
    P=parts(); t=tie()
    for k,p in {**P,"psu_tie":t}.items():
        b=p.bounding_box(); print(k,"solids",len(p.solids()),"valid",p.is_valid,[round(v,1) for v in (*b.min,*b.max)],flush=True)
        for s in "LR": export_stl(put_tie(t,s) if k=="psu_tie" else put(bolts(s) if k=="psu_bolts" else p,s),str(M/f"{k}_{s}.stl"),tolerance=.03)
    for k,q in {"psu_front":Rotation(0,-90,0)*P["psu_front"],"psu_rear":Rotation(0,90,0)*P["psu_rear"],"psu_slider":P["psu_slider"],"psu_tie":Rotation(90,0,0)*t}.items():
        export_step(t if k=="psu_tie" else P[k],str(S/f"{k}.step")); save(k,q)
    print("side hole to tie hole, mm:",X0+182.5-TIE[0]); tl=Pos(-X0,-Y0["R"],-TZ-LIFT)*put_tie(t,"R"); P["psu_bolts"]=bolts("R")
    n=0
    for (a,p),(b,q) in itertools.combinations({**P,"psu_tie":tl}.items(),2):
        v=vol(p,q); n+=1
        if v>.5: print("OVERLAP",a,b,"%.1f mm3"%v)
    print("pairs",n)
