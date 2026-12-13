"""Put the wrist camera pieces on both viewer arms (same joints as make_viewer.py). Needs seeed/ and make_wrist_camera.py's .w_*.stl."""
import pathlib,sys
src=pathlib.Path(__file__).with_name("make_viewer.py").read_text().split("BASE={")[0]; exec(compile(src,"mv","exec"))
XC=-93.16; C=np.array([0,82.1812,-3.0902]); N=np.array([0,-.565779,.824557]); UP=np.array([0,.824557,.565779])
toL=lambda v:(np.c_[np.atleast_2d(v)[:,2]-24.31+XC,np.atleast_2d(v)[:,0],np.atleast_2d(v)[:,1]-7.11+30.])*[1,-1,-1]     # tab z-: away from the joint 5 motor
for side,by in {"L":254.,"R":-254.}.items():
    q=solve(np.array([.4245,np.sign(by)*.15-by/1000,.049])); E=fk(q,.02)["end_link"].copy(); E[:3,3]*=1000; ap=lambda v:v@E[:3,:3].T+E[:3,3]+[0,by,0]
    print(side,"joints",np.degrees(q).round(1),"camera side of the gripper points to",(E[:3,:3]@[0,0,-1]).round(2))
    for k in ("mount","board","lens","cable","screws"):
        m=trimesh.load_mesh(H/f".w_wrist_{k}.stl"); m.vertices=ap(toL(m.vertices)); m.export(M/f"wrist{side}_{k}.stl")
    e=ap(toL(C+N*20))[0]; s=ap(toL(C+N*170))[0]; u=E[:3,:3]@(toL(C+UP)-toL(C))[0]; print("  EYE",e.round(1).tolist(),"SEE",s.round(1).tolist(),"UP",u.round(3).tolist())
