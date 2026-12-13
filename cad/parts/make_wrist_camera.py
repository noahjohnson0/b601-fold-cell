"""Wrist camera for the B601-DM: innomaker U20CAM-1080P on Seeed's UVC32 mount, with three small changes: a wider cable window, the rear cheek
relieved to clear the DM gripper motor (57 mm diameter), and the board held without M2 screws (only M3 on hand): pegs through its
four holes locate it, and a printed lid clamps its four corners with two M3 screws into ears on the mount's sides.
Part frame = Seeed's STEP (UVC32_mount_seeed.step, reBot-DevArm commit afdbca9, CERN-OHL-W-2.0). Same part on both arms.
Board size and 2.2 mm holes: innomaker U20CAM-1080P-S1 manual v1.1. Socket place, holder and lens height: innomaker's STEP of the
sister 32x32 board U20CAM-9281 (the product photo of the 1080P shows the same layout); lens head size is an estimate from the photo."""
import pathlib, math, itertools, sys
from build123d import *
H=pathlib.Path(__file__).parent; M=H/"viewer/models"; S=H/"stl"
C=Vector(0,82.1812,-3.0902); N=Vector(0,-.565779,.824557)       # board back centre on the four bosses, and the view direction
PL=Plane(origin=C,x_dir=(1,0,0),z_dir=N)                        # x = board x, y = away from the gripper, z = view
WIN=(-11.3,8.0,-16.4,-9.0)                                      # widened window in board coordinates: the cable socket is off centre
b=lambda x0,x1,y0,y1,z0,z1:PL*(Pos((x0+x1)/2,(y0+y1)/2,(z0+z1)/2)*Box(x1-x0,y1-y0,z1-z0))
MOTOR=28.5
# Camera board, all est until the real one is measured (from the product photo and typical 32 mm boards):
PCB=32.0; HOLE_SP=28.0; HOLE_D=2.2; PCB_T=1.6                   # square board, hole pitch (2 mm from each edge), M2 holes, thickness
H2=HOLE_SP/2; STAND=4.5                                         # the 5-pin socket hangs 4.5 mm under the board (sister board's STEP)
PEG_D=HOLE_D-.4; PEG_H=PCB_T-.3                                 # printed locating pegs, short of the board top so the lid never lands on them
M3_PILOT=2.5; M3_CLEAR=3.4; EAR_D=PCB/2+4.5; EAR_R=3.5          # M3 self-tapping into the ears, EAR_D off the board centre
EAR_AXIS="y"                                                    # board axis the two ears sit on. Not x: board x is print z, and x ears
                                                                # stick 4.8 mm below the flat side the mount prints on (bed 877 -> 10 mm2)
EAR_V=5.0                                                       # ears moved 5 mm along +x, clear of the socket's cable notch (x -11.3..-1.8)
ear_at=lambda s:(s*EAR_D,EAR_V) if EAR_AXIS=="x" else (EAR_V,s*EAR_D)
def bu(u0,u1,v0,v1,z0,z1):                                      # box with u along the ear axis, v across it
    v0,v1=v0+EAR_V,v1+EAR_V
    return b(u0,u1,v0,v1,z0,z1) if EAR_AXIS=="x" else b(v0,v1,u0,u1,z0,z1)
LID_T=2.0; LID_GAP=1.0; LID_LIP=4.0; LID_SQUEEZE=.2; PAD=5.0    # lid floats 1 mm over the board except 5 mm pads on the hole corners
c=lambda r,z0,z1,x=0,y=0:PL*(Pos(x,y,(z0+z1)/2)*Cylinder(r,z1-z0))
def seeed(): return import_step(str(H/"UVC32_mount_seeed.step")).solids()[0]
def mount():
    p=seeed()-b(WIN[0],WIN[1],WIN[2],WIN[3],-12,-3.9)
    for x,y in itertools.product((-H2,H2),repeat=2): p+=c(2.4,-8,0,x,y)+c(PEG_D/2,0,PEG_H,x,y)  # bosses whole, plus a peg into each board hole
    p+=ears(-8)
    o=PCB/2+1.5; z1=PCB_T+LID_GAP+LID_T                          # seat for each lid ear: on -y it is cut into Seeed's solid ramp,
    for sg in (-1,1):                                           # 0.3 mm clear, open above for the screw head and the driver
        p-=c(EAR_R+.3,PCB_T,z1+8,*ear_at(sg))+bu(*sorted((sg*EAR_D,sg*(o-1.3))),-EAR_R-.3,EAR_R+.3,PCB_T,z1+8)
    p-=Pos(0,7.11-30,12)*Cylinder(MOTOR+.4,4.4)                                               # gripper axis is 30 mm below the tab screws
    return p
def ears(z0):                                                   # two M3 ears level with the board's back face... up to its top
    p=None
    for sg in (-1,1):
        e=c(EAR_R,z0,PCB_T,*ear_at(sg))
        e+=bu(*sorted((sg*EAR_D,sg*(PCB/2-.5))),-EAR_R,EAR_R,z0,-.01)   # web back to the shell, under the board line
        e-=c(M3_PILOT/2,PCB_T-8,PCB_T+1,*ear_at(sg))
        p=e if p is None else p+e
    return p
def lid():                                                      # board coordinates; printed top face down
    o=PCB/2+1.5; i=PCB/2-LID_LIP; z0=PCB_T+LID_GAP; z1=z0+LID_T
    p=b(-o,o,-o,o,z0,z1)-b(-i,i,-i,i,z0-1,z1+1)
    for sg in (-1,1):
        p+=c(EAR_R,PCB_T,z1,*ear_at(sg))+bu(*sorted((sg*EAR_D,sg*(o-1))),-EAR_R,EAR_R,PCB_T,z1)
    for x,y in itertools.product((-H2,H2),repeat=2): p+=b(x-PAD/2,x+PAD/2,y-PAD/2,y+PAD/2,PCB_T-LID_SQUEEZE,z0+.01)
    for sg in (-1,1): p-=c(M3_CLEAR/2,PCB_T-1,z1+1,*ear_at(sg))
    return p
def fit_base():                                                 # the fit test: same bosses, pegs and ears on a 2 mm plate, socket window open
    o=PCB/2+1.5; p=b(-o,o,-o,o,-STAND-2,-STAND)+bu(-EAR_D-EAR_R,EAR_D+EAR_R,-EAR_R,EAR_R,-STAND-2,-STAND)
    for x,y in itertools.product((-H2,H2),repeat=2): p+=c(2.4,-STAND,0,x,y)+c(PEG_D/2,0,PEG_H,x,y)
    p+=ears(-STAND-2)
    p-=b(WIN[0],WIN[1],WIN[2],WIN[3],-STAND-3,-STAND+1)        # the mount's window under the socket
    p-=b(WIN[0],-1.8,-o-1,WIN[3],-STAND-3,-STAND+1)             # and open to the edge beside it as the cable notch
    return p
def board():
    p=fillet(b(-PCB/2,PCB/2,-PCB/2,PCB/2,0,PCB_T).edges().filter_by(lambda e:abs(e.tangent_at(0).dot(N))>.99),2)
    for x,y in itertools.product((-H2,H2),repeat=2): p-=c(HOLE_D/2,-1,PCB_T+1,x,y)
    return p
def socket(): return b(-10.7,-2.4,-14.44,-11.14,-4.5,0)
def lens(): return b(-10.95,10.95,-3,3,1.6,5.6)+b(-6.75,6.75,-6.75,6.75,1.6,5.6)+c(6.9,5.6,13.6)+c(6,13.6,16)+c(7.5,16,22.3)-c(5.6,21.8,23)
TOP=22.3; EYE=20.0                                              # lens front and assumed pupil above the bosses, mm (estimate)
# cable: plug behind the socket, wires through the window, then a 4 mm cable held to the back of the arm by two Velcro ties
def path():
    q=lambda x,y,z:PL.from_local_coords(Vector(x,y,z))
    a=[q(-6.5,-12.8,-4.5),q(-6.5,-12.8,-14),q(-5,-20,-17.5)]
    return a+[Vector(-3,60.5,-27.5),Vector(0,44,-13.5),Vector(0,30,1.5),Vector(0,21,3.2)]
def cable():
    p=b(-10.2,-2.9,-14.2,-11.4,-10,-4.5); Q=path()
    for i,(u,v) in enumerate(zip(Q,Q[1:])):
        d=v-u; p+=Plane(origin=u,z_dir=d)*Pos(0,0,d.length/2)*Cylinder(2,d.length); p+=Pos(v)*Sphere(2)
    return p
def screws():                                                   # M3x12 socket heads in the arm's tab, M3x8 through the lid into the ears
    o=[]
    for x in (-11,11): o+=[Pos(x,7.11,37.01+1.5)*Cylinder(2.75,3),Pos(x,7.11,37.01-6)*Cylinder(1.3,12),Pos(x,7.11,12.11-1.5)*Cylinder(2.75,3),Pos(x,7.11,12.11+6)*Cylinder(1.3,12)]
    z1=PCB_T+LID_GAP+LID_T
    for sg in (-1,1): o+=[c(2.75,z1,z1+3,*ear_at(sg)),c(1.5,z1-8,z1,*ear_at(sg))]
    return Compound(children=[s for p in o for s in p.solids()])
vol=lambda r:0 if r is None else sum(s.volume for s in r.solids())
def main():
    P={"wrist_mount":mount(),"wrist_lid":lid(),"wrist_board":board()+socket(),"wrist_lens":lens(),"wrist_cable":cable(),"wrist_screws":screws()}; s0=seeed()
    for k,p in P.items(): x=p.bounding_box(); print(k,"solids",len(p.solids()),"valid",p.is_valid,[round(v,1) for v in (*x.min,*x.max)])
    print("Seeed mount as is: socket runs into the plate by %.1f mm3, plug+cable by %.1f mm3"%(vol(s0&socket()),vol(s0&cable())))
    m=P["wrist_mount"]; print("changed mount: socket %.1f, plug+cable %.1f, board %.1f, lens %.1f mm3 | removed %.0f of %.0f mm3"%(vol(m&socket()),vol(m&cable()),vol(m&board()),vol(m&lens()),s0.volume-m.volume,s0.volume))
    arcs=sorted({round(f.radius,2) for f in s0.faces() if f.geom_type==GeomType.CYLINDER and f.radius>15}); print("Seeed cheek arc radii",arcs); g=Pos(0,7.11-30,4)*Cylinder(MOTOR,20.5); print("gripper motor into the cheek: Seeed %.1f mm3, changed %.1f mm3"%(vol(s0&g),vol(m&g)))
    q=Rotation(0,90,0)*m; x=q.bounding_box(); q=Pos(-x.min.X,-x.min.Y,-x.min.Z)*q; export_stl(q,str(S/"wrist_mount.stl")); print("print size",[round(v,1) for v in q.bounding_box().size])
    print("mount solid ABS %.1f g"%(m.volume*1.04e-3)); export_step(m,str(S/"wrist_mount.step"))
    L=P["wrist_lid"]; F=fit_base(); bd=board()+socket(); E=ears(-8)
    print("ears %.0f mm3: into the gripper motor %.1f, cable %.1f, lens %.1f, Seeed shell already there %.0f mm3"%(vol(E),vol(E&(Pos(0,7.11-30,4)*Cylinder(MOTOR,20.5))),vol(E&cable()),vol(E&lens()),vol(E&s0)))
    print("lid: board squeeze %.1f mm3 (pads only, %.1f expected), lens %.1f, mount %.1f, cable %.1f mm3"%(vol(L&bd),4*PAD*PAD*LID_SQUEEZE,vol(L&lens()),vol(L&m),vol(L&cable())))
    print("pegs vs board %.1f mm3; fit base vs board+socket %.1f mm3; solids mount %d lid %d base %d"%(vol(m&board()),vol(F&bd),len(m.solids()),len(L.solids()),len(F.solids())))
    def flat(q,rot):                                            # board frame -> print frame on the bed
        q=PL.to_local_coords(q); q=rot*q; x=q.bounding_box(); return Pos(-x.min.X,-x.min.Y,-x.min.Z)*q
    for n,q in (("wrist_lid",flat(L,Rotation(180,0,0))),("wrist_fit_base",flat(F,Rotation(0,0,0)))):
        export_stl(q,str(S/f"{n}.stl")); export_step(q,str(S/f"{n}.step")); print(n,"print size",[round(v,1) for v in q.bounding_box().size],"%.1f cm3"%(q.volume/1000))
    for k,p in P.items(): export_stl(p,str(H/f".w_{k}.stl"),tolerance=.02,angular_tolerance=.2)
if __name__=="__main__": main()
