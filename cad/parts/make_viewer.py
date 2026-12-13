"""Pose Seeed's B601-DM visual meshes on the two breadboards and export STLs for the viewer.
World frame, mm: x forward from the base line, y left, z=0 is the breadboard top."""
import json, pathlib, numpy as np, trimesh, xml.etree.ElementTree as ET
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as R
H=pathlib.Path(__file__).parent; U=H/"seeed/Rebot_Arm_description/DM/urdf/ReBot_Arm_DM.urdf"; M=H/"viewer/models"
root=ET.parse(U).getroot(); f=lambda s:np.array([float(v) for v in s.split()])
J=[]
for j in root.findall("joint"):
    T=np.eye(4); o=j.find("origin"); T[:3,3]=f(o.get("xyz")); T[:3,:3]=R.from_euler("xyz",f(o.get("rpy"))).as_matrix()
    l=j.find("limit"); J.append(dict(n=j.get("name"),t=j.get("type"),p=j.find("parent").get("link"),c=j.find("child").get("link"),T=T,a=f(j.find("axis").get("xyz")),lim=None if l is None else (float(l.get("lower")),float(l.get("upper")))))
def fk(q,grip=0.):
    q=dict(zip([f"joint{i}" for i in range(1,7)],q)); q.update(finger_left=grip,finger_right=-grip); L={"base_link":np.eye(4)}
    for j in J:
        X=np.eye(4)
        if j["t"]=="revolute": X[:3,:3]=R.from_rotvec(j["a"]*q[j["n"]]).as_matrix()
        if j["t"]=="prismatic": X[:3,3]=j["a"]*q[j["n"]]
        L[j["c"]]=L[j["p"]]@j["T"]@X
    return L
m=np.radians(5); B=np.array([j["lim"] for j in J if j["t"]=="revolute"]); lo,hi=B[:,0]+m,B[:,1]-m
def solve(p):
    rng=np.random.default_rng(0); best=None
    def e(q):
        L=fk(q); E=L["end_link"]; G=L["link6"]
        return np.r_[(E[:3,3]-p)*5,G[:3,2]-[0,0,-1],.3*(E[:3,1]@[0,0,1]),.3*(E[:3,1]@[0,1,0])]   # fingers open front to back
    for _ in range(40):
        s=least_squares(e,rng.uniform(lo,hi),bounds=(lo,hi),max_nfev=150)
        if np.linalg.norm(s.fun)<1e-3:
            z=fk(s.x)["link3"][2,3]
            if best is None or z>best[0]: best=(z,s.x)
    return best[1]
BASE={"L":254.,"R":-254.}; col={x.get("name"):f(x.find("color").get("rgba"))[:3].tolist() for x in root.findall("material")}
X,Z=.4245,.049; out={"parts":[]}; whole={}
for side,by in BASE.items():
    q=solve(np.array([X,np.sign(by)*.15-by/1000,Z])); L=fk(q,.02); g={}; mov=[]
    print(side,"joints deg",np.degrees(q).round(1),"tip",(L["end_link"][:3,3]*1000).round(1))
    for l in root.findall("link"):
        for v in l.findall("visual"):
            fn=(U.parent/v.find("geometry/mesh").get("filename")).resolve(); me=trimesh.load_mesh(fn); mat=v.find("material").get("name")
            if l.get("name")=="base_link" and "matte" in mat:     # drop Seeed's stock plate, ours replaces it
                cs=me.split(only_watertight=False); keep=[c for c in cs if not (c.extents[1]>.19)]; print(side,"base pieces",len(cs),"kept",len(keep)); me=trimesh.util.concatenate(keep)
            me.apply_transform(L[l.get("name")]); me.apply_scale(1000); me.apply_translation([0,by,0])
            if l.get("name")!="base_link": mov.append(me)
            g.setdefault(tuple(col[mat]),[]).append(me)
    A=trimesh.util.concatenate(mov); whole[side]=A; V=A.vertices
    print(side,"moving parts: lowest z %.1f"%V[:,2].min(),"| over plate lowest z %.1f"%V[(abs(V[:,0])<70)&(abs(V[:,1]-by)<100)][:,2].min(),"| x %.0f..%.0f y %.0f..%.0f z max %.0f"%(V[:,0].min(),V[:,0].max(),V[:,1].min(),V[:,1].max(),V[:,2].max()))
    for i,(c,ms) in enumerate(g.items()):
        me=trimesh.util.concatenate(ms); n=len(me.faces)
        if n>8000: me=me.simplify_quadric_decimation(face_count=int(n*.35))
        me.export(M/f"arm{side}_{i}.stl"); out["parts"].append(dict(file=f"arm{side}_{i}.stl",color=c,group="arm"))
from scipy.spatial import cKDTree
print("closest arm-to-arm vertex gap mm %.0f"%cKDTree(whole["L"].vertices).query(whole["R"].vertices)[0].min())
trimesh.load_mesh(H/"plate_breadboard.stl").export(M/"plate.stl")
(H/"viewer/params.json").write_text(json.dumps(out))
