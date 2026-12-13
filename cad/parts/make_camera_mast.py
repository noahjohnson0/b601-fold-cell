"""Camera mast at back centre: a plain 1x1 in square aluminum tube, 1/8 in wall, 48 in long and uncut, in a friction-fit foot, with a sliding camera bracket.
camera_sleeve slides anywhere on the pole; camera_cradle tilts in its hinge (a later cantilever fits between the two: same tongue, same fork).
World frame as make_fixtures.py (mm; z=0 board top, seam at y=0). The foot IS the back seam coupler.
Board and camera screws: 1/4-20 x 3/4 in + washer on a 12.25 mm land (4.8-5.5 mm past the print).
M5 x 30 + washer + nut, three in all: foot pinch, sleeve pinch, tilt hinge. The screws pass behind the tube and squeeze the print around it; no screw tip touches it. Why here: camera_study.py."""
import pathlib, itertools, math, sys
from build123d import *
H=pathlib.Path(__file__).parent; M=H/"viewer/models"; S=H/"stl"
IN=25.4; T=14.0; LAND=12.25; CB=20.0; D=7.0; DC=6.8
E=25.4; FIT=25.6                       # nominal tube; socket opening: set FIT from the test ring (corner reliefs take sharp or rounded corners)
LEN=48*IN; WALL=IN/8; RC=.8; PX=-2*IN; ZB=4.0            # pole length, pole centre x, solid floor under it
DEEP=100.0; HF=26.0                    # foot socket depth, half width of the tower
HB=23.0; LS=70.0                        # sleeve half width and length
PV=38.0; RH=12.0                       # tilt hinge: pivot distance from the pole centre, hinge radius
SL=50.0; SC=33.0                       # camera slab length; camera screw position on it
TILT=float(sys.argv[1]) if len(sys.argv)>1 else 75.0   # drawn tilt below horizontal
TOP=ZB+LEN; ZS=float(sys.argv[2]) if len(sys.argv)>2 else 918.4   # ZS = drawn height of the sleeve's top edge
ZP=ZS-RH
def box(x0,x1,y0,y1,z0,z1): return Pos((x0+x1)/2,(y0+y1)/2,(z0+z1)/2)*Box(x1-x0,y1-y0,z1-z0)
def cyl_x(r,x0,x1,y,z): return Pos((x0+x1)/2,y,z)*Rotation(0,90,0)*Cylinder(r,abs(x1-x0))
def prism(pts,x0,x1): return extrude(Plane(origin=(x0,0,0),x_dir=(0,1,0),z_dir=(1,0,0))*make_face(Polyline(*pts,close=True)),x1-x0)
def drill(p,x,y,slot=0.):
    for d,z0,z1 in ((DC,-1,T+1),(CB,LAND,T+40)):
        for s in ((-slot,slot) if slot else (0,)): p-=Pos(x,y+s,(z0+z1)/2)*Cylinder(d/2,z1-z0)
        if slot: p-=Pos(x,y,(z0+z1)/2)*Box(d,2*slot,z1-z0)
    return p
# socket parts are drawn facing -y (front), pinch ears at +y (rear), then turned to face +x
def ears(hw,zm,up): z=lambda a:zm-up*a; return prism([(hw-1,z(0)),(hw+15,z(0)),(hw+15,z(20)),(hw-1,z(36))],-14.5,14.5)
def socket(p,hw,zo,depth,up,slit):            # zo = open end; up=+1 opens upward, -1 downward
    zs=sorted((zo+up,zo-up*depth)); h=FIT/2
    p-=box(-h,h,-h,h,*zs)
    for a in (-1,1):
        for b in (-1,1): p-=Pos(a*(h-.4),b*(h-.4),sum(zs)/2)*Cylinder(1.2,zs[1]-zs[0])
    for k in (.4,.8): p-=box(-h-k,h+k,-h-k,h+k,*sorted((zo+up,zo-up*(1.2-k))))
    p-=box(-1,1,0,hw+16,*sorted((zo+up,zo-up*slit)))
    y,z=hw+7,zo-up*10; p-=cyl_x(2.75,-20,20,y,z)
    p-=Pos(9.5,y,z)*Rotation(0,90,0)*extrude(RegularPolygon(8.25/2/math.cos(math.pi/6),6),8)
    return p
ZF=ZB+DEEP
def foot():
    c=fillet(box(-95,45,-95,95,0,T).edges().filter_by(Axis.Z),6)
    t=box(-HF,HF,-HF,HF,0,ZF)+ears(HF,ZF,1)
    t+=prism([(-HF+1,T-1),(-88,T-1),(-HF+1,ZF-12)],-6,6)                       # front brace
    for s in (-1,1): t+=extrude(Plane(origin=(0,6,0),x_dir=(1,0,0),z_dir=(0,-1,0))*make_face(Polyline((s*(HF-1),T-1),(s*90,T-1),(s*(HF-1),ZF-12),close=True)),12)
    t=socket(t,HF,ZF,DEEP,1,60); p=c+Pos(PX,0,0)*Rotation(0,0,90)*t
    h=FIT/2; p-=box(PX-h,PX+h,-h,h,ZB,T+1)
    for x,ys in ((-3,(2,3)),(1,(1,3))):
        for y in ys: p=drill(p,x*IN,y*IN); p=drill(p,x*IN,-y*IN,1.5)           # right board slotted, as the old coupler
    return p
t_=math.radians(TILT); dv=(-math.cos(t_),-math.sin(t_)); nv=(-math.sin(t_),math.cos(t_))
def at(a,b): return (-PV+(a+15)*dv[0]+(b+RH)*nv[0],ZP+(a+15)*dv[1]+(b+RH)*nv[1])     # slab frame: a along the view, b toward the camera
def sleeve():
    z0=ZS-LS; h=FIT/2; c=RH*math.tan(math.pi/8)
    p=box(-HB,HB,-HB,HB,z0,ZS)+box(-14.5,14.5,HB-1,HB+15,z0,ZS)
    f=prism([(-HB+1,ZS),(-PV-c,ZS),(-PV-RH,ZP+c),(-PV-RH,ZP-c),(-PV-c,ZP-RH),(-HB+1,ZP-RH)],-14.5,14.5)-box(-5.2,5.2,-PV-20,-HB,ZP-20,ZS+1)
    p+=f; p-=box(-h,h,-h,h,z0-1,ZS+1)
    for a in (-1,1):
        for b in (-1,1): p-=Pos(a*(h-.4),b*(h-.4),ZS-LS/2)*Cylinder(1.2,LS+2)
    for k in (.4,.8):
        p-=box(-h-k,h+k,-h-k,h+k,z0-1,z0+1.2-k); p-=box(-h-k,h+k,-h-k,h+k,ZS-1.2+k,ZS+1)
    p-=box(-1,1,0,HB+16,z0-1,ZS+1)
    for y,z in ((HB+7,ZS-LS/2),(-PV,ZP)):
        p-=cyl_x(2.75,-20,20,y,z); p-=Pos(9.5,y,z)*Rotation(0,90,0)*extrude(RegularPolygon(8.25/2/math.cos(math.pi/6),6),8)
    return p
def cradle():
    c=RH*math.tan(math.pi/8); o=lambda a,b:at(a-15,b-RH)
    p=prism([at(0,0),at(SL,0),at(SL,-T),at(0,-T)],-25,25)
    p+=prism([o(16,RH),o(-c,RH),o(-RH,c),o(-RH,-c),o(-c,-RH),o(c,-RH),o(16,-2)],-5,5)
    p-=cyl_x(2.75,-20,20,*at(-15,-RH))
    for r,b0,b1 in ((D/2,5,-T-5),(CB/2,-LAND,-T-12)):
        y,z=at(SC,(b0+b1)/2); p-=Pos(0,y,z)*Rotation(TILT,0,0)*Cylinder(r,b0-b1)
    return p
def camera():                                 # envelope: body 94 x 29 x 24 + fixed clip (Logitech C920 figures)
    c=lambda a,b,da,db,dx:prism([at(SC+a-da/2,b-db/2),at(SC+a+da/2,b-db/2),at(SC+a+da/2,b+db/2),at(SC+a-da/2,b+db/2)],-dx/2,dx/2)
    y,z=at(SC+21,28.8); return fillet(c(8,28.8,24,29,94).edges().filter_by(Axis.X),5)+c(-8,7.2,44,14.3,30)+Pos(0,y,z)*Rotation(90+TILT,0,0)*Cylinder(9,3)
def pole():                                   # corner radius RC is a guess, the tube is unmeasured
    p=fillet(box(-E/2,E/2,-E/2,E/2,ZB,TOP).edges().filter_by(Axis.Z),RC); w=E/2-WALL
    return p-box(-w,w,-w,w,ZB-1,TOP+1)
def hardware():
    out=[]
    for y,z in ((HF+7,ZF-10),(HB+7,ZS-LS/2),(-PV,ZP)):
        out+=[cyl_x(5,-15.5,-14.5,y,z),cyl_x(4.25,-20.5,-15.5,y,z),cyl_x(2.4,-15.5,14.5,y,z),cyl_x(4,9.7,14.2,y,z)]
    for b,r,h in ((-LAND-.8,8,1.6),(-LAND-1.6-3.2,4.75,6.35)): y,z=at(SC,b); out.append(Pos(0,y,z)*Rotation(TILT,0,0)*Cylinder(r,h))
    return Compound(children=[o.solids()[0] for o in out])
def ring():                                   # three sockets to try on the real pole; 1, 2, 3 dots = 25.5, 25.6, 25.7
    p=box(-57,57,-19,19,0,20)
    for i,f in enumerate((25.5,25.6,25.7)):
        x=(i-1)*36; h=f/2; p-=box(x-h,x+h,-h,h,-1,21)
        for a in (-1,1):
            for b in (-1,1): p-=Pos(x+a*(h-.4),b*(h-.4),10)*Cylinder(1.2,22)
        for k in range(i+1): p-=Pos(x+(k-i/2)*5,-16,20)*Cylinder(1.3,2)
    return p
turn=lambda p:Pos(PX,0,0)*Rotation(0,0,90)*p
def save(k,q):
    c=q.bounding_box(); q=Pos(-c.min.X,-c.min.Y,-c.min.Z)*q; export_stl(q,str(S/f"{k}.stl")); print("   print size",k,[round(v,1) for v in q.bounding_box().size])
def main():
    global TILT,dv,nv
    MAKE={"camera_pole":lambda:turn(pole()),"mast_foot":foot,"camera_sleeve":lambda:turn(sleeve()),"camera_cradle":lambda:turn(cradle()),"camera_body":lambda:turn(camera()),"camera_bolts":lambda:turn(hardware())}
    P={}
    for k,f in MAKE.items():
        p=P[k]=f(); b=p.bounding_box(); print(k,"solids",len(p.solids()),"valid",p.is_valid,[round(v,1) for v in (*b.min,*b.max)],flush=True); export_stl(p,str(M/f"{k}.stl"))
        if k in ("mast_foot","camera_sleeve","camera_cradle"): export_step(p,str(S/f"{k}.step")); save(k,Rotation(180,0,0)*p if k=="camera_sleeve" else Rotation(180-TILT,0,0)*Rotation(0,0,-90)*Pos(-PX,0,0)*p if k=="camera_cradle" else p)
    r=ring(); export_step(r,str(S/"mast_fit_test.step")); save("mast_fit_test",r)
    y,z=at(SC+22.5,28.8); lx=PX-y; print("LENS",[round(v,1) for v in (lx,0,z)],"SEE",[round(lx+z/math.tan(t_),1),0,0])
    src=import_step(str(H/"plate_breadboard.step")).solids()[0]
    A={**P,"plate_left":Pos(0,254,0)*src,"plate_right":Pos(0,-254,0)*src,"panel":box(84,465,-254,254,0,19.05),"boards":box(-101.6,508,-609.6,609.6,-25,0)}
    for n in ("coupler_front","stop_back_left","stop_back_right","stop_front_left","stop_front_right"): A[n]=import_step(str(S/f"{n}.step"))
    bad=n=0
    for (a,p),(b,q) in itertools.combinations(A.items(),2):
        n+=1; v=0                             # solid by solid: the bolt set overlaps itself, which breaks a whole-set boolean
        for x in p.solids():
            for y in q.solids():
                g,h=x.bounding_box(),y.bounding_box()
                if all(tuple(g.min)[k]<tuple(h.max)[k]-1e-4 and tuple(h.min)[k]<tuple(g.max)[k]-1e-4 for k in range(3)):
                    c=x&y; v+=0 if c is None else sum(w.volume for w in c.solids())
        if v>1: bad+=1; print("CLASH",a,b,round(v,1))
    print("pairs",n,"clashes",bad)
    for t in (90,75,60,45,30,15):              # the cradle through its whole tilt range against the sleeve
        TILT=t; q=math.radians(t); dv=(-math.cos(q),-math.sin(q)); nv=(-math.sin(q),math.cos(q)); a=sleeve(); v=0
        for b in (cradle(),camera(),hardware().solids()[-1],hardware().solids()[-2]):
            for w in b.solids(): c=a&w; v+=0 if c is None else sum(u.volume for u in c.solids())
        print("tilt",t,"sleeve vs cradle/camera/camera screw overlap mm3",round(v,1))
    # ESTIMATE, beam model: 6063/6061 tube E=68.9 GPa, 2.70 g/cm3; foot = spring from a solid ABS tower (E 2000 MPa); boards taken as rigid
    import numpy as np
    I=(E**4-(E-2*WALL)**4)/12; EI=68900*I; mu=(E*E-(E-2*WALL)**2)*2.7e-6; kt=2000*((2*HF)**4-FIT**4)/12/DEEP; print(f"tube I {I:.0f} mm4, {mu*1000:.2f} kg/m, {mu*LEN:.2f} kg")
    def beam(top,zc,m=.162+.144+.041+.045):     # free length above the foot; camera, sleeve, cradle, hardware at zc
        n=60; z=np.linspace(0,top-ZF,n+1); K=np.zeros((2*n+2,)*2); M=K.copy()
        for i in range(n):
            l=z[i+1]-z[i]; s_=slice(2*i,2*i+4)
            K[s_,s_]+=EI/l**3*np.array([[12,6*l,-12,6*l],[6*l,4*l*l,-6*l,2*l*l],[-12,-6*l,12,-6*l],[6*l,2*l*l,-6*l,4*l*l]])
            M[s_,s_]+=mu*l/420*np.array([[156,22*l,54,-13*l],[22*l,4*l*l,13*l,-3*l*l],[54,13*l,156,-22*l],[-13*l,-3*l*l,-22*l,4*l*l]])
        j=2*int(abs(z-(zc-ZF)).argmin()); M[j,j]+=m; K[1,1]+=kt; K,M=K[1:,1:],M[1:,1:]; w=np.linalg.eigvals(np.linalg.solve(M,K)).real
        return np.linalg.inv(K)[j-1,j-1],math.sqrt(w.min()*1000)/2/math.pi
    for n_,top,zc in (("48 in uncut, sleeve top 918",TOP,883),("48 in uncut, sleeve at the very top",TOP,TOP-35),("48 in uncut, sleeve top 718",TOP,683),("48 in uncut, sleeve top 618",TOP,583),("cut to 36 in, sleeve top 918",ZB+36*IN,883)):
        c,f=beam(top,zc); print(f"{n_}: camera moves {c:.2f} mm per N sideways, {f:.0f} Hz")
    for g in (.1,.2,.3): print(f"foot unpinched with {g} mm play: leans {g/DEEP*1000:.1f} mrad = {g/DEEP*(883-ZF):.1f} mm at the camera, twists up to about {math.degrees(g/E):.1f} deg")
    # ESTIMATE, holding: M5 assumed to clamp only 500 N (about 0.5 Nm), plastic on aluminum or plastic mu 0.2
    print("sleeve holds %.0f N down the pole, load %.1f N; hinge holds %.1f Nm, load %.2f Nm"%(2*.2*500,.45*9.81,2*.2*500*.008,(.162*.065+.06*.035)*9.81))
    for g in (.1,.2,.3): print(f"sleeve loose with {g} mm play rocks {g/LS*1000:.1f} mrad = {g/LS*850:.1f} mm at the towel")
if __name__=="__main__": main()
