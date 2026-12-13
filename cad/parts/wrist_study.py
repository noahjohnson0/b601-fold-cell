"""Wrist camera on the B601-DM: what it sees and how close it comes to things. Needs seeed/ and make_wrist_camera.py's .w_*.stl.
Lens model (estimate): angle grows linearly with image radius, 106 deg across 1920 px (innomaker FOV-H), so 59.6 deg top to bottom."""
import pathlib
_s=(pathlib.Path(__file__).with_name("camera_study.py").read_text().split("# arms swung back")[0]); exec(compile(_s,"cs","exec"))
from scipy.spatial import cKDTree
HD=pathlib.Path(__file__).parent; XC=-93.16      # clamp cavity centred on the DM tab (-103.2..-83.1); Seeed's RS placement is -94.06
def toL(v,tab): v=np.atleast_2d(v); o=np.c_[v[:,2]-24.31+XC,v[:,0],v[:,1]-7.11+30.]; return o if tab>0 else o*[1,-1,-1]
W={k:trimesh.load_mesh(HD/f".w_wrist_{k}.stl") for k in ("mount","board","lens","cable","screws")}
def place(m,tab): m=m.copy(); m.vertices=toL(m.vertices,tab); return m
PLC=np.array([0,82.1812,-3.0902]); N=np.array([0,-.565779,.824557]); EYE=PLC+N*20.; UP=np.array([0,.824557,.565779])
full={}                                            # undecimated arm, mm, link frames
for l in root.findall("link"):
    ms=[trimesh.load_mesh((U.parent/v.find("geometry/mesh").get("filename")).resolve()) for v in l.findall("visual")]
    if ms: me=trimesh.util.concatenate(ms); me.apply_scale(1000); full[l.get("name")]=me
smp=lambda m,n:trimesh.sample.sample_surface(m,n,seed=0)[0]
AS={t:{k:smp(place(W[k],t),6000) for k in W} for t in (1,-1)}; ALL={t:np.concatenate(list(AS[t].values())) for t in AS}
BODY={t:np.concatenate([AS[t][k] for k in ("board","lens","cable")]) for t in AS}
# 1 gripper travel, in the gripper frame
G=smp(full["end_link"],120000); FL,FR=smp(full["finger_left_link"],50000),smp(full["finger_right_link"],50000)
print("GRIPPER: nearest mm to the moving fingers, rails and racks over the full 0-50 mm travel of each finger")
for t in (1,):
    r={k:min(cKDTree(v).query(np.r_[FL+[0,g,0],FR-[0,g,0]])[0].min() for g in np.linspace(0,50,11)) for k,v in AS[t].items()}; print("  ",{k:round(v,1) for k,v in r.items()})
    print("   to the fixed gripper body, camera board/lens/cable:",{k:round(cKDTree(G).query(AS[t][k])[0].min(),1) for k in ("board","lens","cable")})
gm=full["end_link"]; l6=full["link6"]
# 2 wrist motion, both tabs: z- is the side away from the joint 5 motor when joint 6 is at 0
def T(L,n): X=L[n].copy(); X[:3,3]*=1000; return X
ap=lambda X,v:v@X[:3,:3].T+X[:3,3]
ARM={n:cKDTree(smp(full[n],60000)) for n in ("link3","link4","link5","link6")}
def rel(q,n,v): L=fk(q); return ap(np.linalg.inv(T(L,n))@T(L,"end_link"),v)
sub={t:ALL[t][::6] for t in ALL}
for t in (1,-1):
    print("WRIST tab","z+" if t>0 else "z-","nearest mm to link6 %.1f, to link5 over a full roll %.1f"%(ARM["link6"].query(rel(np.zeros(6),"link6",np.concatenate([AS[t][k] for k in ("mount","board","lens","cable")])))[0].min(),min(ARM["link5"].query(rel(np.r_[0,0,0,0,0,r],"link5",sub[t]))[0].min() for r in np.radians(np.arange(-180,180,10)))))
    print("  roll: gap to the joint 5 motor and link4 over bend -90..90:",{int(r):int(min(ARM["link4"].query(rel(np.r_[0,0,0,0,b,np.radians(r)],"link4",sub[t]))[0].min() for b in np.radians(np.arange(-90,91,15)))) for r in range(-180,181,15)})
    for rs in ((0,),(-90,),(90,),(-45,),(45,)): print("  roll",rs[0],"gap to forearm link3 by pitch (joint 4), over bend -60..60:",{int(np.degrees(p)):int(min(ARM["link3"].query(rel(np.r_[0,0,0,p,b,np.radians(r)],"link3",sub[t]))[0].min() for b in np.radians((-60,-30,0,30,60)) for r in rs)) for p in np.linspace(B[3,0],B[3,1],9)})
# 3 fold poses
mast=cKDTree(np.r_[tuple(trimesh.sample.sample_surface(trimesh.load_mesh(HD/f"viewer/models/{n}.stl"),40000,seed=0)[0] for n in ("camera_pole","mast_foot","camera_sleeve","camera_cradle","camera_body"))])
stops=cKDTree(np.r_[tuple(smp(trimesh.load_mesh(HD/f"viewer/models/{n}.stl"),9000) for n in ("stop_back_left","stop_back_right","stop_front_left","stop_front_right","coupler_front"))])
it=iter(QS); Q={k:[None if p is None else next(it)[1] for p in v] for k,v in P.items()}
def roll(q,dq): q=q.copy(); q[5]=(q[5]+dq) if q[5]+dq<hi[5] else q[5]-dq; return q
PAN=trimesh.creation.box(extents=(381,508,19.05)); PAN.apply_translation((274.5,0,9.525))
def scene(side,q,grip,tab,mount=True):
    L=fk(q,grip); ms=[]
    for n,me in links.items(): c=me.copy(); c.apply_transform(L[n]); c.apply_scale(1000); ms.append(c)
    if mount:
        for k in ("mount","board"): c=place(W[k],tab); c.apply_transform(T(L,"end_link")); ms.append(c)
    m=trimesh.util.concatenate(ms); m.apply_translation([0,BY[side],0]); return L,m
def see(m,eye,fwd,up,q_,tol):
    D=q_-eye; n=np.linalg.norm(D,axis=1); d=D/n[:,None]; rt=np.cross(fwd,up); th=np.degrees(np.arccos(np.clip(d@fwd,-1,1))); ph=np.arctan2(d@up,d@rt); r=th/53*960
    inn=(abs(r*np.cos(ph))<960)&(abs(r*np.sin(ph))<540); l,i,_=m.ray.intersects_location(np.repeat(eye[None],len(q_),0),d,multiple_hits=False); bl=np.zeros(len(q_),bool); bl[i[np.linalg.norm(l-eye,axis=1)<n[i]-tol]]=True
    return inn,inn&~bl
rng=np.random.default_rng(1); a_=rng.uniform(0,2*np.pi,150); r_=40*np.sqrt(rng.uniform(0,1,150)); DISC=np.c_[r_*np.cos(a_),r_*np.sin(a_)]
TS={}                                              # even surface samples on the last 30 mm of each finger, with normals
for n in ("finger_left_link","finger_right_link"):
    m=full[n]; p,f_=trimesh.sample.sample_surface(m,60000,seed=0); x=p[:,0]>m.vertices[:,0].max()-30; g=np.random.default_rng(0).permutation(np.flatnonzero(x))[:500]; TS[n]=(p[g],m.face_normals[f_[g]])
def run(tab,rolls,name,view=True):                 # rolls: joint 6 for (L,R)
    cl={n:[] for n in ("panel (z 19)","towel top (z 24)","mast","stops, front coupler","other arm","other arm's camera","own arm, links 1-3","own joint 5 motor/link4")}; V={}
    for k,v in P.items():
        both=not k[0].startswith("quarter across"); A={}
        for i,s in enumerate("LR"):
            q=Q[k][i].copy(); q[5]=np.radians(rolls[i]); L=fk(q,.02); pts=ap(T(L,"end_link"),ALL[tab])+[0,BY[s],0]; A[s]=(q,L,pts); t=(k,s)
            cl["panel (z 19)"].append((pts[(abs(pts[:,0]-274.5)<191)&(abs(pts[:,1])<254)][:,2].min(initial=999)-19.05,t)); cl["towel top (z 24)"].append((pts[:,2].min()-24,t)); cl["mast"].append((mast.query(pts[::3])[0].min(),t)); cl["stops, front coupler"].append((stops.query(pts[::3])[0].min(),t))
            for nm,ls in (("own arm, links 1-3",("link1","link2","link3")),("own joint 5 motor/link4",("link4",))): cl[nm].append(min((cKDTree(ap(T(L,n),smp(full[n],9000))+[0,BY[s],0]).query(pts[::3])[0].min(),t,n,np.degrees(q).round().tolist()) for n in ls))
        if both:
            for s,o in ("LR","RL"):
                oth=np.concatenate([ap(T(A[o][1],n),smp(full[n],9000))+[0,BY[o],0] for n in full if n!="base_link"]); cl["other arm"].append((cKDTree(oth).query(A[s][2][::3])[0].min(),(k,s)))
            cl["other arm's camera"].append((cKDTree(A["L"][2][::3]).query(A["R"][2][::3])[0].min(),(k,)))
        if not view: continue
        for grip in (0.,.01,.02,.035,.05):
            S={s:scene(s,A[s][0],grip,tab) for s in A}
            for s in A:
                L=S[s][0]; m=trimesh.util.concatenate([PAN]+([S[o][1] for o in S] if both else [S[s][1]])); E=T(L,"end_link"); of=np.array([0,BY[s],0]); z=toL(PLC,tab)
                eye=ap(E,toL(EYE,tab))[0]+of; fwd=E[:3,:3]@(toL(PLC+N,tab)-z)[0]; up=E[:3,:3]@(toL(PLC+UP,tab)-z)[0]; r=[]
                for n,(p_,n_) in TS.items(): X=T(L,n); p_=ap(X,p_)+of; n_=n_@X[:3,:3].T; w=np.einsum("ij,ij->i",n_,eye-p_)>0; a=see(m,eye,fwd,up,p_[w],1.5); r.append((a[1].mean(),a[0].mean()))
                c=ap(E,np.zeros((1,3)))[0]+of; g=np.c_[DISC+c[:2],np.full(150,24.)]; g=g[(abs(g[:,0]-274.5)<150)&(abs(g[:,1])<150)]; tw=see(m,eye,fwd,up,g,3) if len(g)>20 else ([np.nan],[np.nan])
                V.setdefault(grip,[]).append((r[0][0],r[1][0],min(r[0][1],r[1][1]),np.mean(tw[1]),np.mean(tw[0]),np.linalg.norm(eye-c)))
    print("\nFOLDS",name,"tab","z+" if tab>0 else "z-","roll L,R",rolls,flush=True)
    for n,v in cl.items(): v.sort(key=lambda x:x[0]); print("  %-24s smallest %.0f mm"%(n,v[0][0]),v[0][1:],"| next",[round(x[0]) for x in v[1:5]])
    for g,v in V.items():
        a=np.array(v,float); pr=a[:,:2].min(1); print("  fingers %3.0f mm apart: camera-facing tip surface seen %.0f%% / %.0f%% mean, %.0f%% worst | both tips over half seen in %d of %d | in frame worst %.0f%% | towel within 40 mm seen %.0f%% mean %.0f%% worst, in frame %.0f%% worst"%(g*2000,100*a[:,0].mean(),100*a[:,1].mean(),100*pr.min(),(pr>.5).sum(),len(a),100*a[:,2].min(),100*np.nanmean(a[:,3]),100*np.nanmin(a[:,3]),100*np.nanmin(a[:,4])),flush=True)
import sys
run(-1,(0,0),"fingers one way"); run(-1,(90,-90),"fingers the other way, a"); run(-1,(-90,90),"fingers the other way, b")
run(1,(0,0),"wrong tab",view=False)
