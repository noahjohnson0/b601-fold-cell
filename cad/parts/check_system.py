"""Checks for the full cell: overlaps between every pair of parts, clearance from both arms to everything added, cable lengths.
uv run --no-project --with trimesh --with numpy --with scipy --with python-fcl --with fast-simplification --with rtree python check_system.py
Poses are the ones camera_study.py solves: 20 fold poses, Seeed's start and zero poses, and straight joint moves between them."""
import json, pathlib, sys, itertools, numpy as np, trimesh, fcl
H=pathlib.Path(__file__).parent; M=H/"viewer/models"; SY=json.loads((H/"viewer/system.json").read_text())
def obj(m): 
    b=fcl.BVHModel(); b.beginModel(len(m.vertices),len(m.faces)); b.addSubModel(m.vertices,m.faces); b.endModel(); return fcl.CollisionObject(b,fcl.Transform())
def depth(a,b):
    q=fcl.CollisionRequest(num_max_contacts=400,enable_contact=True); r=fcl.CollisionResult(); n=fcl.collide(a,b,q,r); return (n,max((abs(c.penetration_depth) for c in r.contacts),default=0),r.contacts[0].pos if r.contacts else None)
def dist(a,b): r=fcl.DistanceResult(); return max(0,fcl.distance(a,b,fcl.DistanceRequest(),r))
new=[p["file"] for p in SY["parts"]]; old=[f.name for f in sorted(M.glob("*.stl")) if f.name not in new and not f.name.startswith(("arm","wrist"))]
m={f:trimesh.load_mesh(M/f) for f in new+old}; open_=[f for f in m if not m[f].is_watertight]; print("not watertight:",open_)
pl=m.pop("plate.stl"); old.remove("plate.stl")
for s,y in (("L",254),("R",-254)): c=pl.copy(); c.apply_translation([0,y,0]); m[f"plate_{s}"]=c; old.append(f"plate_{s}")
def bx(n,a,b): m[n]=trimesh.creation.box(bounds=[a,b]); old.append(n)
for s in (1,-1): bx(f"board_{s}",[-101.1,min(s*.5,s*609.1),-24.9],[507.5,max(s*.5,s*609.1),0])
bx("panel",[84,-254,0],[465,254,19.05]); bx("towel",[124.5,-150,19.1],[424.5,150,22.1])
for i in range(7):
    for s in "LR": f=f"arm{s}_{i}.stl"; m[f]=trimesh.load_mesh(M/f); old.append(f)
O={k:obj(v) for k,v in m.items()}; b={k:v.bounds for k,v in m.items()}; n=0; hit=[]
for x,y in itertools.combinations(m,2):
    if x in old and y in old: continue
    n+=1
    if (b[x][0]>b[y][1]).any() or (b[y][0]>b[x][1]).any(): continue
    k,d,p=depth(O[x],O[y])
    if k: hit.append((x,y,k,d,p))
print("pairs checked",n,"touching or overlapping",len(hit))
for x,y,k,d,p in hit: print("  %-22s %-22s contacts %3d depth %5.2f at"%(x[:-4] if x.endswith("stl") else x,y[:-4] if y.endswith("stl") else y,k,d),np.round(p))
print("CABLES"); [print("  %-16s %5d of %s  %s"%(c["name"],c["mm"],c["have"],c["kind"])) for c in SY["cables"] if c["kind"]]
res=O["sys_estop_resistor.stl"]; print("resistor: nearest new or printed parts",sorted((round(dist(res,O[k])),k) for k in m if not k.startswith(("arm","sys_estop","board_")))[:5])
if "--arms" in sys.argv:
    src=(H/"make_viewer.py").read_text().split("BASE={")[0]
    cs=(H/"camera_study.py").read_text(); g={"__file__":str(H/"camera_study.py"),"__name__":"x"}; cs=cs.split('src=pathlib')[0]+"\n"+src+"\n"+cs.split('exec(compile(src,"mv","exec"))')[1].split("F=np.radians([70.42")[0]
    exec(compile(cs,"cs","exec"),g); ST=np.array([0,-.8,-.8,.2,0,0]); Z=np.zeros(6)
    def arm(side,q,grip=.02):
        L=g["fk"](q,grip); out=[]
        for nme,me in g["links"].items(): c=me.copy(); c.apply_transform(L[nme]); c.apply_scale(1000); c.apply_translation([0,g["BY"][side],0]); out.append(c)
        return obj(trimesh.util.concatenate(out))
    sets={"20 fold poses":[obj(mm) for v in g["P"].values() for p in v if p for mm in p[1]],"start pose":[arm(s,ST) for s in "LR"],"zero pose":[arm(s,Z) for s in "LR"],
      "moves between them":[arm(s,q*u) for s,q in g["QS"] for u in (.25,.5,.75)]+[arm(s,ST+(q-ST)*u) for s,q in g["QS"] for u in (.25,.5,.75)]+[arm(s,ST*u) for s in "LR" for u in (.25,.5,.75)]}
    print("fold poses solved",len(g["P"]),"arm poses",{k:len(v) for k,v in sets.items()})
    for k,A in sets.items(): print("%-20s"%k,"nearest (mm):",", ".join("%s %.0f"%(f[:-4].replace("sys_",""),d) for d,f in sorted((min(dist(a,O[f]) for a in A),f) for f in new if f[:-4] not in("sys_arm_L","sys_arm_R"))[:8]),flush=True)
    far=lambda f:min(np.hypot(*(np.clip([0,y],b[f][0][:2],b[f][1][:2])-[0,y])) for y in (254,-254)); print("distance from the nearer arm's base axis, mm (arm reach 767):",{f[4:-4]:round(far(f)) for f in ("sys_stop_button.stl","sys_strip.stl","sys_hub.stl","sys_laptop.stl","sys_estop_button.stl","sys_lamp.stl")})
