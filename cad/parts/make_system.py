"""Everything around the arms that is bought or wired: table, clamps, e-stop module, boards, joints, fuses, hub, strip, stop button, lamp, laptop and every cable run.
Simple envelopes in the world frame of make_fixtures.py. SIZE says where each number comes from; est = estimate, measure the real part.
Writes viewer/models/sys_*.stl, the prints to stl/, and viewer/system.json (part list for the viewer, cable lengths for check_system.py)."""
import json, pathlib, math, struct, sys, numpy as np
from build123d import *
H=pathlib.Path(__file__).parent; sys.path.insert(0,str(H)); sys.dont_write_bytecode=True
from make_power_box import box,cx,cy,cz,pin,csk,X0,TZ,LIFT,Y0,TIE,GY,GZ,DC
M=H/"viewer/models"; S=H/"stl"
SIZE={"table":"The table, 2026-12-12: 60 x 22 in, 1 in wood top on steel rails, 5 in thick with the board; rail section and leg places est","clamps":"6 in opening, 2-3/4 in throat from the listing; frame est","e-stop module":"est from photo: case 90 x 130 x 45, resistor 50 x 120 x 45",
"separation board":"est from photo 42 x 28","USB-CAN board":"48 x 18 (Damiao CANFD; the CAN version is 39 x 18)","WAGO 221-412":"13.1 x 18.5 x 8.1","fuse holder":"est 18 x 40 x 15","hub":"TP-Link 165 x 65.5 x 17.5","power strip":"274 x 47 x 31 (Staples/Graybar)",
"stop button":"est 60 x 60 x 60","lamp":"17 in bar from the listing, clamp, neck and weight est","laptop":"14 in class 312 x 221, est"}
OUT=[]; CAB=[]
def emit(n,g,c,p,**o): export_stl(p,str(M/f"sys_{n}.stl"),tolerance=.1); OUT.append(dict(file=f"sys_{n}.stl",group=g,color=c,**o)); print(n,flush=True)
def U(*ps): return Compound(children=[s for p in ps for s in p.solids()])
def smooth(P,r):                                                 # polyline with its corners rounded to radius about r
    P=[np.array(p,float) for p in P]; Q=[P[0]]
    for a,b,c in zip(P,P[1:],P[2:]):
        u,v=a-b,c-b; lu,lv=np.linalg.norm(u),np.linalg.norm(v); d=min(r,lu*.48,lv*.48); s,e=b+u/lu*d,b+v/lv*d
        Q+=[(1-t)**2*s+2*t*(1-t)*b+t*t*e for t in np.linspace(0,1,9)]
    return np.array(Q+[P[-1]])
def tube(n,c,P,rad,have=None,kind="",r=25,g="cables",sides=10):
    Q=smooth(P,r); Q=Q[np.r_[True,np.linalg.norm(np.diff(Q,axis=0),axis=1)>1e-3]]; T=np.gradient(Q,axis=0); T/=np.linalg.norm(T,axis=1)[:,None]
    x=np.cross(T[0],[0,0,1] if abs(T[0][2])<.9 else [1,0,0]); R=[]; a=np.linspace(0,2*np.pi,sides,endpoint=False)
    for q,t in zip(Q,T): x=x-t*(x@t); x/=np.linalg.norm(x); y=np.cross(t,x); R.append(q+rad*(np.cos(a)[:,None]*x+np.sin(a)[:,None]*y))
    F=[]
    for A,B in zip(R,R[1:]):
        for i in range(sides): j=(i+1)%sides; F+=[(A[i],A[j],B[j]),(A[i],B[j],B[i])]
    for i in range(sides): j=(i+1)%sides; F+=[(Q[0],R[0][j],R[0][i]),(Q[-1],R[-1][i],R[-1][j])]
    F=np.array(F,"<f4"); D=np.zeros(len(F),[("n","<3f4"),("v","<(3,3)f4"),("a","<u2")]); N=np.cross(F[:,1]-F[:,0],F[:,2]-F[:,0]); D["n"]=N/np.maximum(np.linalg.norm(N,axis=1),1e-9)[:,None]; D["v"]=F
    (M/f"sys_{n}.stl").write_bytes(b"\0"*80+struct.pack("<I",len(F))+D.tobytes()); L=float(np.linalg.norm(np.diff(Q,axis=0),axis=1).sum())
    OUT.append(dict(file=f"sys_{n}.stl",group=g,color=c)); CAB.append(dict(name=n,kind=kind,mm=round(L),have=have,rad=rad)); print("%-18s %5.0f mm"%(n,L),"of",have,flush=True)
# ---- printed tray for the small boards and joints: two board screws, slots for hook-and-loop ties
def tray():                                                      # left arm position; the right one is the same part turned half a turn
    p=box(-78,62,368,445,0,5)
    for x in (-25.4,25.4): p+=cz(13,x,381,0,14)
    for x in (-25.4,25.4): p-=cz(3.5,x,381,-1,20); p-=cz(10,x,381,12.25,30)
    for x in (-60,-17,32):
        for y in (396.5,436): p-=box(x-8,x+8,y-1.75,y+1.75,-1,6)
    p-=box(-9,9,368,377,-1,6)
    return p
RT=Pos(-25.4,-457.2,0)*Rotation(0,0,180)*Pos(0,-381,0)           # where the right tray sits
def wago(x): return box(x-6.55,x+6.55,400,418.5,5.2,13.3)
def usbcan(): return box(14,62,408,426,5.2,13)
w=lambda s,xl,yl,zl:(X0+xl,Y0[s]+yl,TZ+LIFT+zl)
def rt(p): return (-25.4-p[0],-457.2-(p[1]-381),p[2])
if __name__=="__main__":
    TX0,TX1=508-22*25.4,508.; TW=762.; WB=TZ-25.4; RB=TZ-101.6;   # boards flush at the front, 2 in over the back; WB under the wood, RB under the rails
    t=tray(); export_step(t,str(S/"board_tray.step")); q=Pos(78,-368,0)*t; export_stl(q,str(S/"board_tray.stl")); print("tray",[round(v,1) for v in q.bounding_box().size],"cm3 %.1f"%(t.volume/1000),"solids",len(t.solids()),t.is_valid)
    emit("table","table",0xb98a56,box(TX0,TX1,-TW,TW,WB,TZ),roughness=.8)
    emit("frame","table",0x24282c,U(*[box(x,x+25,-747,747,RB,WB) for x in (-35,468)]+[box(-10,468,s*747-(25 if s>0 else 0),s*747+(0 if s>0 else 25),RB,WB) for s in (1,-1)]+[box(x,x+40,y,y+40,RB-500,RB) for x in (-35,453) for y in (-747,707)]))
    emit("stand","table",0xb7bdc3,box(-160,420,800,1060,TZ-20,TZ),roughness=.8)
    def clamp(y):
        a=box(466,530,y-9,y+9,12,26)+box(516,530,y-9,y+9,-185,26)+box(466,530,y-9,y+9,-185,-168); return a+cz(12,478,y,0,12)+cz(7,478,y,-230,-133)+cz(13,478,y,-133,-127)+Pos(478,y,-222)*Rotation(90,0,0)*Cylinder(3.5,80)
    emit("clamps","table",0x3a5f9a,U(*[clamp(y) for y in (-530,-345,345,530)]),metalness=.4)
    emit("board_tray_L","power",0x4f9bd1,t); emit("board_tray_R","power",0x4f9bd1,RT*t)
    sc=lambda x,y:cz(8,x,y,12.25,13.85)+cz(4.75,x,y,13.85,20.2)+cz(3.1,x,y,-5.2,13.85)
    emit("screws","screws",0xd9a441,U(*[sc(*p) for p in ((-25.4,381),(25.4,381),(-50.8,-457.2),(0,-457.2),TIE,(TIE[0],-TIE[1]))]),metalness=.5)
    emit("wago","power",0xe07b2a,U(*[q for x in (-68.5,-51.5) for q in (wago(x),RT*wago(x))]))
    emit("usb_can","power",0x2f7a4d,U(usbcan(),RT*usbcan()))
    emit("split_board","power",0x1c1f24,box(-31,11,400,428,8,9.6)+box(-31,-27,400,428,5.2,8)+box(7,11,400,428,5.2,8)+box(-8,10,396,410,9.6,18)); emit("split_xt30","power",0xe8b21e,box(-29,-17,420,434,9.6,18))
    # e-stop module, right arm: case, then the hot resistor on the side away from the cables
    e=fillet(box(70,160,-555,-425,0,45).edges().filter_by(Axis.Z),4); e-=box(108,124,-436,-424,10,20); e-=box(69,80,-541,-529,10,20)
    emit("estop_case","power",0xe9eaec,e+box(158,218,-552,-428,0,4)); emit("estop_button","power",0xd4252a,cz(11,115,-520,45,58)+cz(20,115,-520,58,70)); emit("estop_xt30","power",0xe8b21e,box(72,80,-540.5,-529.5,10.5,19.5))
    emit("estop_resistor","power",0xb7bcc2,box(163,213,-548,-432,4.2,45)-U(*[box(162,214,-548+8*i,-544+8*i,37,46) for i in range(15)]),metalness=.5)
    emit("estop_clamps","power",0x3a9a55,box(82,94,-431,-424.8,10,20)+box(138,152,-431,-424.8,10,20))
    for i,c in ((1,140),(0,149)): tube(f"resistor_lead_{i}",0xdedede,[(c,-426,15),(c,-402+6*i,20),(180+8*i,-402+6*i,24),(180+8*i,-432,26)],1.6,None,"fitted at the factory",g="power",r=14)
    # mains: strip for the two supplies only, stop button, its piggyback plug in the end of an extension cord
    emit("strip","power",0x22262b,fillet(box(400,447,-250,24,WB-31,WB).edges().filter_by(Axis.Y),4)); emit("strip_switch","power",0xc23a2e,box(417,431,-240,-220,WB-35,WB-31))
    emit("plugs","power",0x2b2f34,U(*[box(408,440,y-14,y+14,WB-56,WB-31) for y in (-160,-110)]+[box(415,451,-640,-568,-232,-198)]))
    emit("stop_box","power",0xe8c21e,fillet(box(435,495,-721,-661,TZ,TZ+40).edges().filter_by(Axis.Z),5)); emit("stop_button","power",0xd4252a,cz(12,465,-691,TZ+40,TZ+48)+cz(20,465,-691,TZ+48,TZ+60))
    emit("fuses","power",0x2257a8,U(*[box(-38,-20,y,y+40,0,15) for y in (555,-595)]))
    # computer side
    emit("hub","computer",0x30353b,fillet(box(-140,25,820,885.5,TZ,TZ+17.5).edges().filter_by(Axis.Z),5))
    emit("laptop","computer",0x8d949b,box(60,372,815,1036,TZ,TZ+16)+Pos(216,1034,TZ+12)*Rotation(-15,0,0)*Pos(0,3,108)*Box(312,6,216),metalness=.4)
    # lamp clamped to the camera pole just above the sleeve (2026-12-12); bar across the table, above and behind the camera
    bar=Pos(40,0,1090)*Rotation(0,15,0)*Box(45,432,14); emit("lamp","computer",0x2c3036,U(box(-37.8,-24,-14,14,985,1025),box(-95,-63.8,-14,14,985,1025),box(-95,-24,14,20,985,1025),cz(9,-31,0,1025,1035),bar))
    tube("lamp_neck",0x2c3036,[(-31,0,1030),(-31,0,1120),(10,0,1135),(38,0,1096)],6,g="computer",r=30)
    # ---- wires. Colours: mains jacket black, 24 V red and black, USB blue-grey
    K,Rd,Bk,Gn,Wt,Us=0x16181b,0xd0312d,0x2a2d31,0x2f9a4a,0xe6e6e6,0x5573a3
    for s in "LR":
        for n,c,i in (("hot",Bk,1),("neutral",Wt,2),("earth",Gn,3)): tube(f"{n}_{s}",c,[w(s,-34,GY+3*(i-2),GZ+(2 if i==2 else -1)),w(s,-22,GY+3*(i-2),GZ+3),w(s,-8,pin(i),20),w(s,9.5,pin(i),21)],1.4,r=8)
    CORD=1829; zt=TZ+4.1; g=lambda s,x:w(s,x,GY,GZ)
    tube("cord_R",K,[g("R",-36),g("R",-72),(-66,-721,-12),(-72,-721,-60),(-66,-700,-150),(0,-640,-160),(380,-230,-160),(424,-160,-150),(424,-160,WB-55)],4,CORD,"16/3 cord, 6 ft",r=30)
    tube("cord_L",K,[g("L",-36),g("L",-72),(-66,639,-12),(-72,639,-60),(-66,610,-150),(0,530,-160),(380,-20,-160),(424,-110,-150),(424,-110,WB-55)],4,CORD,"16/3 cord, 6 ft",r=30)
    z5=TZ+1.9
    # left arm: supply -> fuse -> joints on the tray -> XT30 lead -> separation board -> 2+2 cable -> motor 1
    tube("pos_L1",Rd,[w("L",9.5,pin(8),21),w("L",-8,pin(8),21),w("L",-25,*DC[1]),w("L",-56,*DC[1]),(-14,708,17),(-24,630,18),(-29,610,8),(-29,594,7.5)],1.75,None,"fuse holder lead",r=10)
    tube("pos_L2",Rd,[(-29,556,7.5),(-29,500,13),(-50,468,18),(-54.5,444,18),(-54.5,430,11),(-54.5,419,9.5)],1.75,3048,"14 AWG red",r=12)
    tube("neg_L",Bk,[w("L",9.5,pin(6),21),w("L",-8,pin(6),21),w("L",-25,*DC[0]),w("L",-57,*DC[0]),(-30,690,11),(-58,640,11),(-64,600,9),(-64,500,11),(-71.5,460,13),(-71.5,419,9.5)],1.75,3048,"14 AWG black",r=12)
    tube("xt_pos_L",Rd,[(-48.5,419,9.5),(-47,436,9.5),(-27,448,12),(-25.5,434,13.5)],1.5,100,"XT30 lead",r=8); tube("xt_neg_L",Bk,[(-65.5,419,9.5),(-64,444,10),(-24,453,14),(-20.5,434,13.5)],1.5,100,"XT30 lead",r=8)
    tube("arm_L",K,[(1,397,14),(1,378,17),(0,350,30),(0,318,44),(0,300,42)],4,350,"XT30 2+2, 350 mm",r=18)
    tube("can_L",Rd,[(10,422,10.5),(12.5,422,13),(12.5,417,13),(15,417,10)],1.2,None,"2-pin JST lead, in the kit",r=3)
    # right arm: supply -> fuse -> joints -> XT30 lead -> e-stop module -> 2+2 cable -> motor 1
    tube("pos_R1",Rd,[w("R",9.5,pin(8),21),w("R",-8,pin(8),21),w("R",-25,*DC[1]),w("R",-54,*DC[1]),(-20,-630,-4),(-29,-618,7),(-29,-594,7.5)],1.75,None,"fuse holder lead",r=8)
    tube("pos_R2",Rd,[(-29,-556,7.5),(-29,-540,10),(8,-538,14),(28,-535,16),(28.6,-515,15),(29.1,-496,9.5)],1.75,3048,"14 AWG red",r=12)
    tube("neg_R",Bk,[w("R",9.5,pin(6),21),w("R",-8,pin(6),21),w("R",-25,*DC[0]),w("R",-56,*DC[0]),(-16,-650,12),(-4,-622,14),(6,-604,8),(40,-560,8),(46,-540,10),(46.1,-512,10),(46.1,-496,9.5)],1.75,3048,"14 AWG black",r=10)
    tube("xt_pos_R",Rd,[(23.1,-496,9.5),(23,-506,16),(40,-516,26),(58,-532,20),(71,-532.5,15)],1.5,100,"XT30 lead",r=8); tube("xt_neg_R",Bk,[(40.1,-496,9.5),(41,-508,13),(54,-537,15),(71,-537.5,15)],1.5,100,"XT30 lead",r=8)
    tube("arm_R",K,[(116,-426,15),(116,-400,16),(70,-375,24),(10,-350,32),(0,-318,44),(0,-300,42)],4,350,"XT30 2+2, 350 mm",r=18)
    tube("can_R",Rd,[(88,-426,15),(88,-412,12),(75,-410,6),(60,-424,6),(57,-470,9),(20,-470,10),(-20,-486,10),(-39,-493,10)],1.2,None,"2-pin JST to bare end",r=10)
    # USB: three lanes on the back edge of the boards (over the mast foot), off the back behind the left supply, to the hub on the laptop stand
    def ulane(x,y0,i,z): a=(-10-30*i,820,TZ+9); o=-112-7*i; return [(x,y0,3),(x,-122,3),(x,-104,z),(x,104,z),(x,122,3),(x,325,3),(o,345,3),(o,365,-13),(o,780,-16),(a[0],800,TZ+9),a]
    tube("usb_can_R",Us,[(-87.5,-493,9.5),(-95,-493,9),(-97.5,-480,5)]+ulane(-97.5,-440,2,3),2.2,1800,"USB-A to C, 6 ft",r=10)
    tube("usb_wrist_R",Us,[(-48,-290,60),(-78,-300,40),(-91,-300,14)]+ulane(-91.5,-250,1,17),2.2,1829,"USB extension, 6 ft",r=12)
    tube("usb_overhead",Us,[(6,-30,872),(-30,-30,872),(-69,-32,855),(-69,-32,800),(-69,-19,760),(-69,-19,135),(-100,-12,118),(-106,10,70),(-100,80,32)]+[(-85.5,105,10)]+ulane(-85.5,125,0,24)[5:],2.2,1500,"C920x's own cable; needs the third extension",r=15)
    tube("usb_wrist_L",Us,[(-48,290,60),(-78,300,40),(-96,305,24),(-133,325,20),(-133,360,-8),(-133,780,-16),(-100,800,TZ+9),(-100,820,TZ+9)],2.2,1829,"USB extension, 6 ft",r=12)
    tube("usb_can_L",Us,[(62,417,9.5),(76,417,8),(80,452,3),(-60,452,3),(-95,458,4),(-140,470,4),(-140,500,-12),(-140,780,-16),(-130,800,TZ+9),(-130,820,TZ+9)],2.2,1800,"USB-A to C, 6 ft",r=10)
    tube("usb_laptop",Us,[(25,850,TZ+9),(42,850,TZ+8),(60,850,TZ+8)],2.2,1000,"hub's own cable, 1 m",r=5)
    tube("hub_power",K,[(-140,850,TZ+9),(-156,850,TZ+9),(-172,850,TZ),(-172,850,-250)],2,None,"to another outlet",r=12)
    # mains in: wall, extension cord, button's plug with the strip's plug in it
    tube("strip_cord",K,[(424,-250,WB-15),(424,-290,WB-40),(430,-420,-200),(430,-540,-215),(430,-568,-215)],4,1829,"strip's own cord, 6 ft",r=25)
    tube("stop_lead",K,[(465,-721,TZ+12),(465,-750,zt),(462,-775,-35),(460,-775,-150),(440,-735,-208),(440,-640,-208)],4,914,"stop button lead, 3 ft",r=20)
    tube("mains_in",K,[(424,-640,-222),(424,-690,-222),(400,-705,-300),(400,-705,-600)],4.5,None,"14 AWG extension cord from the wall, not included",r=25)
    for n,g,c in (("psu_case","power",0xb4b9be),("psu_terminals","power",0x1d2024),("psu_switch","power",0xc8372d),("psu_front","power",0xd98a2b),("psu_slider","power",0xb56f1c),("psu_rear","power",0x4f9bd1),("psu_tie","power",0x4f9bd1),("psu_gland","power",0x2a2d31),("psu_bolts","screws",0xd9a441)):
        for s in "LR": OUT.append(dict(file=f"{n}_{s}.stl",group=g,color=c,**({"metalness":.5} if n in("psu_case","psu_bolts") else {})))
    (H/"viewer/system.json").write_text(json.dumps(dict(parts=OUT,cables=CAB,sizes=SIZE),indent=0)); print(len(OUT),"parts")
