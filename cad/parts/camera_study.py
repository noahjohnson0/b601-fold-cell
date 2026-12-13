"""Where should the camera mast go? Back centre on a tall pole vs the old front-left corner. Kinematics + line of sight only (Seeed B601-DM visual meshes).
World mm as in make_viewer.py. FOV 70.42 x 43.3 deg at 16:9 is Logitech's C920 figure, not C920x-specific."""
import pathlib,numpy as np
src=pathlib.Path(__file__).with_name("make_viewer.py").read_text().split("BASE={")[0]; exec(compile(src,"mv","exec"))
BY={"L":254.,"R":-254.}; links={}; TIP={}; GRP=('end_link','finger_left_link','finger_right_link')
for l in root.findall("link"):
    ms=[trimesh.load_mesh((U.parent/v.find("geometry/mesh").get("filename")).resolve()) for v in l.findall("visual")]
    if ms and l.get("name")!="base_link":
        me=trimesh.util.concatenate(ms)
        if 'finger' in l.get('name'): TIP[l.get('name')]=me.vertices[me.vertices[:,0]>me.vertices[:,0].max()-.03]
        links[l.get("name")]=me.simplify_quadric_decimation(face_count=min(len(me.faces),2500))
def ik(p,tilt):
    rng=np.random.default_rng(0); best=None; t=np.radians(tilt); u=np.array([p[0],p[1]])/np.hypot(p[0],p[1]); d=np.r_[u*np.sin(t),-np.cos(t)]
    def e(q): L=fk(q); return np.r_[(L["end_link"][:3,3]-p)*5,L["link6"][:3,2]-d,.02*(q[5]-0)*0]
    for _ in range(14):
        s=least_squares(e,np.r_[rng.uniform(lo[:5],hi[:5]),0],bounds=(lo,hi),max_nfev=100)
        if np.linalg.norm(s.fun)<2e-3:
            z=fk(s.x)["link3"][2,3]
            if best is None or z>best[0]: best=(z,s.x)
    return None if best is None else best[1]
def pose(side,x,y,z):
    for tilt in (0,15,30,45):
        q=ik(np.array([x,y-BY[side],z])/1000,tilt)
        if q is not None: break
    else: return None
    out=[]; TP=[]; BD=[]; QS.append((side,q))
    for dq in (0,np.pi/2):                       # gripper opening either way
        qq=q.copy(); qq[5]=(qq[5]+dq) if qq[5]+dq<hi[5] else qq[5]-dq; L=fk(qq,.02); ms=[]
        for n,me in links.items():
            c=me.copy(); c.apply_transform(L[n]); c.apply_scale(1000); c.apply_translation([0,BY[side],0]); ms.append(c)
        out.append(trimesh.util.concatenate(ms)); tips=[(np.c_[v,np.ones(len(v))]@L[n].T)[:,:3]*1000+[0,BY[side],0] for n,v in TIP.items()]
        TP.append(np.concatenate(tips)[::7])
        BD.append(np.concatenate([c.vertices[::9] for n_,c in zip(links,ms) if n_ in GRP]))
    return tilt,out,TP,BD
P={}; QS=[]
for name,sides,ys,x0,r,ths in (("half fold",("L","R"),150,274.5,150,(0,45,90,135,180)),("quarter, both arms 15 cm apart",("L","R"),75,199.5,75,(0,60,120,180)),("15 cm apart at far edge",("L","R"),75,424.5,0,(0,))):
    for th in ths:
        a=np.radians(th); P[(name,th)]=[pose(s,x0+r*np.cos(a),ys*(1 if s=="L" else -1),24+r*np.sin(a)) for s in sides]
for th in (0,45,90,135,180):                     # quarter fold across: one arm carries its edge over the middle
    a=np.radians(th)
    for x in (150,250): P[(f"quarter across x{x}",th)]=[pose("L",x,150*np.cos(a),24+150*np.sin(a)),pose("R",x,-150*np.cos(a),24+150*np.sin(a))]
for k,v in P.items(): print(k,"tilt",[None if p is None else p[0] for p in v])
print("arm top z over all poses %.0f, x max %.0f"%(max(m.vertices[:,2].max() for v in P.values() for p in v if p for m in p[1]),max(m.vertices[:,0].max() for v in P.values() for p in v if p for m in p[1])))
F=np.radians([70.42,43.3])/2

# arms swung back: Seeed zero pose, its start pose, straight joint moves from every fold pose back to zero, and elbow sweeps
def cloud(side,q):
    L=fk(q,.02); return np.concatenate([(np.c_[me.vertices[::2],np.ones(len(me.vertices[::2]))]@L[n].T)[:,:3]*1000+[0,BY[side],0] for n,me in links.items()])
Z0=np.zeros(6); ST=np.array([0,-.8,-.8,.2,0,0])       # initial_q in Seeed's mit_split.yaml, signs mapped to the URDF (q2,q3 <= 0)
MV={"Seeed zero pose":[cloud(s,Z0) for s in "LR"],"zero to start pose":[cloud(s,Z0+u*ST) for s in "LR" for u in np.linspace(0,1,9)],
    "fold pose back to zero":[cloud(s,q*u) for s,q in QS for u in np.linspace(0,1,9)],
    "start pose to fold pose":[cloud(s,ST+(q-ST)*u) for s,q in QS for u in np.linspace(0,1,9)]}
for a in (30,60,90): MV[f"zero pose, base turned in up to {a} deg"]=[cloud(s,np.array([g*(1 if s=="R" else -1)*w,0,0,0,0,0])) for s in "LR" for w in (1,-1) for g in np.radians(np.arange(0,a+1,5))]
FD=[m.vertices for v in P.values() for p in v if p for m in p[1]]
def clear(cl,mx,my,hx=12.7,hy=12.7,zlo=-1,zhi=9e9):
    r=9e9
    for V in cl:
        W=V[(V[:,2]>zlo)&(V[:,2]<zhi)]
        if len(W): r=min(r,np.hypot(*np.maximum(abs(W[:,:2]-[mx,my])-[hx,hy],0).T).min())
    return r
print("\nPOLE CLEARANCE mm at y=0 (bare 1 in pole, any height)"); xs=(-160,-140,-120,-88.9,-76.2,-50.8,-25.4,0,25.4)
print("%-44s"%"pole x",*["%6.0f"%x for x in xs]); print("%-44s"%"20 fold poses",*["%6.0f"%clear(FD,x,0) for x in xs])
for k,c in MV.items(): print("%-44s"%k,*["%6.0f"%clear(c,x,0) for x in xs])
print("highest arm point: folds %.0f, moves %.0f"%(max(v[:,2].max() for v in FD),max(v[:,2].max() for c in MV.values() for v in c)))
F=np.radians([70.42,43.3])/2; gx,gy=np.meshgrid(np.linspace(130,420,9),np.linspace(-145,145,9)); tow=np.c_[gx.ravel(),gy.ravel(),np.full(gx.size,24.)]
cor=np.array([[x,y,19.] for x in (84,274.5,465) for y in (-254,0,254)])
RM={k:trimesh.util.concatenate([p[1][0] for p in (v[:1] if k[0].startswith("quarter across") else v) if p]) for k,v in P.items()}
def seen(m,cam,q,tol):
    D=q-cam; n=np.linalg.norm(D,axis=1); l,i,_=m.ray.intersects_location(np.repeat(cam[None],len(q),0),D/n[:,None],multiple_hits=False)
    b=np.zeros(len(q),bool); b[i[np.linalg.norm(l-cam,axis=1)<n[i]-tol]]=True; return 1-b.mean()
def view(cam,yaw,tilt=None):
    def ang(t):
        a=np.radians(yaw); h=np.array([np.cos(a),np.sin(a),0]); t=np.radians(t); d=h*np.cos(t)-[0,0,np.sin(t)]; rt=np.array([h[1],-h[0],0]); up=np.cross(rt,d); v=cor-cam; z=v@d
        s=np.degrees([F[0]-np.arctan(v@rt/z).max(),F[0]+np.arctan(v@rt/z).min(),F[1]-np.arctan(v@up/z).max(),F[1]+np.arctan(v@up/z).min()]); px=lambda p:np.array([(p-cam)@rt,(p-cam)@up])/((p-cam)@d)*960/np.tan(F[0])
        return s,np.linalg.norm(px(np.array([274.5,150.,24]))-px(np.array([274.5,-150.,24])))
    t=tilt or max(np.arange(40,91,1),key=lambda t:ang(t)[0].min()); return t,*ang(t)
def report(name,cam,yaw,tilt=None):
    cam=np.array(cam,float); t,s,px=view(cam,yaw,tilt); V={k:seen(m,cam,tow,3) for k,m in RM.items()}; T={"L":[],"R":[]}; B={"L":[],"R":[]}
    for k,v in P.items():
        for sd,p in zip("LR",v):
            if p and not(k[0].startswith("quarter across") and sd=="R"): T[sd].append(seen(RM[k],cam,p[2][0],12)); B[sd].append(seen(RM[k],cam,p[3][0],6))
    f=lambda a:"%3.0f/%3.0f"%(100*np.mean(a),100*min(a))
    print("%-34s tilt %2d | towel %s | tips L %s R %s | gripper L %s R %s | spare L %4.1f R %4.1f top %4.1f bottom %4.1f | towel %3.0f px of 1920"%(name,t,f(list(V.values())),f(T["L"]),f(T["R"]),f(B["L"]),f(B["R"]),*s,px),flush=True)
print("\nVIEW (mean/worst % seen)"); report("OLD corner, 24 in",(392.1,444.2,584.7),-104.83,55)
import sys
if 'lengths' in sys.argv:
    for L in (36,48,60):
        z=4+L*25.4-29
        for mx in (-139.7,-76.2,-25.4): report(f"{L} in, pole x {mx:.0f}, short bracket",(mx+105,0,z),0)
        for reach in (300,400,500): report(f"{L} in, pole x -76, boom lens {reach} out",(-76.2+reach,0,z+10),0)

# HEIGHTS: the sliding bracket as drawn by make_camera_mast.py (run it first with no arguments: tilt 75, sleeve top 918.4)
from scipy.spatial import cKDTree
V_=pathlib.Path(__file__).parent/"viewer/models"; T0,Z0_=75.,918.4; PVX=-12.8
def pts(n,k=9000): return trimesh.sample.sample_surface(trimesh.load_mesh(V_/f"{n}.stl"),k,seed=0)[0]
SLV=pts("camera_sleeve"); CRD=np.r_[pts("camera_cradle"),pts("camera_body")]
def shape(zs,t):                                   # sleeve slid to zs, cradle and camera turned to tilt t about the hinge
    a=np.radians(T0-t); o=np.array([PVX,0,Z0_-12]); d=CRD-o; m=np.c_[d[:,0]*np.cos(a)-d[:,2]*np.sin(a),d[:,1],d[:,0]*np.sin(a)+d[:,2]*np.cos(a)]
    return np.r_[SLV-[0,0,Z0_-zs],m+[PVX,0,zs-12]]
def lens(zs,t): a=np.radians(t); return np.array([PVX+70.5*np.cos(a)+40.8*np.sin(a),0,zs-12-70.5*np.sin(a)+40.8*np.cos(a)])
q=lens(T0*0+Z0_,T0); print("\nlens as drawn",q.round(1))
TW=np.array([[x,y,24.] for x in (124.5,424.5) for y in (-150,150)]); LIFT=np.array([[274.5,y,174.] for y in (-150,150)])
def spare(cam,t,Q):
    t=np.radians(t); d=np.array([np.cos(t),0,-np.sin(t)]); rt=np.array([0,-1.,0]); up=np.cross(rt,d); v=Q-cam; z=v@d
    if z.min()<=0: return np.full(3,-99.)
    return np.degrees([F[0]-np.arctan(abs(v@rt)/z).max(),F[1]-np.arctan(v@up/z).max(),F[1]+np.arctan(v@up/z).min()])
MOV=np.concatenate(MV["zero to start pose"]+MV["fold pose back to zero"]+MV["start pose to fold pose"]+MV["Seeed zero pose"]); FLD=np.concatenate(FD)[::2]
B5=np.concatenate([cloud(s,b+np.r_[np.radians(g),0,0,0,0,0]) for s in "LR" for b in (Z0,ST) for g in range(-150,151,10)])
KT={"folds":cKDTree(FLD),"moves":cKDTree(MOV),"base turned any angle":cKDTree(B5)}
def best(zs,Q): return max(np.arange(30,91,1),key=lambda t:spare(lens(zs,t),t,Q).min())
AL=np.r_[cor,TW,LIFT]
print("sleeve top | tilt | lens x,z | spare deg sides/top/bottom: panel ; towel+lifted edge | nearest arm mm")
for zs in [1223.2,1118.4]+list(np.arange(918.4,500,-50))+[620.]:
    t=best(zs,AL); c=lens(zs,t); S_=shape(zs,t); print("%5.0f | %2d | %4.0f %4.0f | %s ; %s |"%(zs,t,c[0],c[2],spare(c,t,cor).round(1),spare(c,t,np.r_[TW,LIFT]).round(1)),{k:round(k_.query(S_)[0].min()) for k,k_ in KT.items()},flush=True)
print("fixed tilt 75, panel+towel+lifted edge spare by sleeve top:",{int(z):round(float(spare(lens(z,75),75,AL).min()),1) for z in np.arange(1218.4,500,-50)})
for zs in (1223.2,918.4,818.4,718.4,618.4): t=best(zs,AL); report("sleeve top %.0f"%zs,lens(zs,t),0,t)
print("uncut tube and foot, nearest arm mm:"); KP={n:cKDTree(pts(n,60000)) for n in ("camera_pole","mast_foot")}; KP["tube above the sleeve"]=cKDTree(KP["camera_pole"].data[KP["camera_pole"].data[:,2]>918])
for n,A_ in (("folds",FLD),("moves",MOV)): print(n,{k:round(t.query(A_[A_[:,2]>15])[0].min()) for k,t in KP.items()})
for n in ("camera_sleeve","camera_cradle"):
    m=trimesh.load_mesh(V_.parent.parent/"stl"/f"{n}.stl"); nz=m.face_normals[:,2]; c=m.triangles_center[:,2]; o=(nz<-.72)&(c>.3)
    print(n,"watertight",m.is_watertight,"solid ABS g %.0f"%(m.volume*1.04e-3),"size",m.extents.round(1),"steeper than 45 deg, off the bed: %.0f mm2 at z"%m.area_faces[o].sum(),sorted({int(x) for x in c[o]}))
