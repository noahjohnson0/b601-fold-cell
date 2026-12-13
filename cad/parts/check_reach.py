"""Tool-down reach and clearances with the 19 mm panel on the boards (Seeed B601-DM URDF, 5 deg off every stop)."""
import re,pathlib,numpy as np
src=pathlib.Path(__file__).with_name("make_viewer.py").read_text().split("BASE={")[0]; exec(compile(src,"mv","exec"))
def hits(r,z,tilt,n=25):
    rng=np.random.default_rng(1); t=np.radians(tilt); d=np.array([np.sin(t),0,-np.cos(t)])
    def e(q): L=fk(q); return np.r_[(L["end_link"][:3,3]-[r,0,z])*5,L["link6"][:3,2]-d]
    for _ in range(n):
        s=least_squares(e,rng.uniform(lo,hi),bounds=(lo,hi),max_nfev=100)
        L=fk(s.x)
        if np.linalg.norm(s.fun)<2e-3 and min(L[k][2,3] for k in ("link3","link4","link5","link6"))>.06: return True
    return False
pt=.01905; corners=[(x,np.hypot(x,.104)) for x in (.1245,.2745,.4245)]
for x,r in corners: print("towel x %.0f mm, %.0f mm from base:"%(x*1e3,r*1e3),{f"{int(h*1e3)}mm up/{t}deg":hits(r,pt+h,t) for h in (0.,.03,.08,.15) for t in (0,30)})
for z in (pt,pt+.03,pt+.08): print("tool-down max reach at z %.0f mm: %.0f mm"%(z*1e3,max([r for r in np.arange(.40,.56,.01) if hits(r,z,0)],default=0)*1e3))
