"""Desktop check of the headset's lens and crop math before it runs on the headset: a numpy
transcription of quest_app views.cpp (setup() and the warp shader), fed by MuJoCo renders of
RealCameras' own render model (saved by the policy worker), against RealCameras' frames for the
same state. Writes results/views/lens_replica.json. It checks the formulas, not the GL plumbing
on the headset (scripts/xr_views/check_views.py does that).

    MUJOCO_GL=cgl uv run python scripts/xr_views/lens_replica.py
"""
import json, math, platform, subprocess, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(ROOT))
import numpy as np, mujoco
from pathlib import Path
from foldcell.teleop import views as VW, cloth_rt as CR
from foldcell.real_cell import layout as L, b601
c = CR.Cloth(centre=L.CLOTH_HOME[:2], yaw=L.CLOTH_HOME[2]); tris = VW.grid_tris(c.nx, c.ny)
ps = VW.PolicyStream(c.x, tris, CR.THICKNESS, raw=True)
MJB = ROOT / '.scratch' / 'rc_lens_replica.mjb'
info = ps.save_model(MJB)
q = {f"{n}_{j}": v for n in L.ARM_NAMES for j, v in zip(b601.JOINTS, L.PAGE_POSE[n])}
ref, _ = ps.render(q, c.x); rc_info = ps.info; ps.close()
m = mujoco.MjModel.from_binary_path(str(MJB)); MJB.unlink(); d = mujoco.MjData(m)
for k,v in q.items(): d.qpos[m.jnt_qposadr[m.joint(k).id]] = v
mujoco.mj_kinematics(m,d); mujoco.mj_camlight(m,d); d.flexvert_xpos[:] = c.x
def setup(equi, fov, crop):
    pw = 224; ph = 224 if crop=='center' else round(224*9/16)
    vis = pw/(pw*16/9) if crop=='center' else 1.0
    if not equi:
        ty = math.tan(math.radians(fov)/2); tx = ty*pw/ph; return pw, ph, (tx,ty), (tx,ty), 0
    hfov = math.radians(fov*vis); k = hfov/pw; hw = hfov/2; corner = hw*math.hypot(pw,ph)/pw; phi = math.atan2(ph,pw)
    ny = max(math.tan(corner)*math.sin(phi), math.tan(hw*ph/pw)); nx = math.tan(corner)*math.cos(phi)
    sty = max(ny, nx*ph/pw)*1.02; stx = sty*pw/ph; return pw, ph, None, (stx,sty), k
out, rows = {}, {}
m.vis.global_.offwidth=1280; m.vis.global_.offheight=720
RS = {(448,448): mujoco.Renderer(m,448,448), (252,448): mujoco.Renderer(m,252,448)}
for cam, equi, fov, crop in (("high", False, L.HIGH['fovy'], 'center'), ("left_wrist", True, L.WRIST['hfov'], 'pad'), ("right_wrist", True, L.WRIST['hfov'], 'pad')):
    pw, ph, tanp, (stx, sty), k = setup(equi, fov, crop)
    sw, sh = 2*pw, 2*ph
    cid = m.camera(cam).id; m.cam_fovy[cid] = math.degrees(2*math.atan(sty))
    m.vis.global_.offwidth = max(m.vis.global_.offwidth, sw); m.vis.global_.offheight = max(m.vis.global_.offheight, sh)
    r = RS[(sh, sw)]; r.update_scene(d, camera=cam); src = r.render().astype(float)  # rows from top
    a = (np.arange(pw)+0.5) - pw/2; b = (np.arange(ph)+0.5) - ph/2; A, B = np.meshgrid(a, b)
    if equi:
        rr = np.hypot(A,B); s = np.where(rr>1e-6, np.tan(rr*k)/np.maximum(rr,1e-12), k); x, y = A*s, B*s
    else:
        x, y = A/(pw/2)*tanp[0], B/(ph/2)*tanp[1]
    u = 0.5+0.5*x/stx; v = 0.5+0.5*y/sty   # v measured from the top (image rows), = 1 - GL t
    col = u*sw-0.5; row = v*sh-0.5
    r0 = np.clip(np.floor(row).astype(int),0,sh-2); c0 = np.clip(np.floor(col).astype(int),0,sw-2)
    fr = np.clip(row-r0,0,1)[...,None]; fc = np.clip(col-c0,0,1)[...,None]
    pic = (src[r0,c0]*(1-fc)+src[r0,c0+1]*fc)*(1-fr) + (src[r0+1,c0]*(1-fc)+src[r0+1,c0+1]*fc)*fr
    fr_ = np.zeros((224,224,3)); top=(224-ph)//2; fr_[top:top+ph] = pic
    out[cam] = fr_.round().astype(np.uint8)
    diff = np.abs(out[cam].astype(float)-ref[cam]).mean()
    rows[cam] = dict(mean_abs=round(float(diff), 3), max_abs=int(np.abs(out[cam].astype(int)-ref[cam]).max()),
                     src=[sw, sh], src_tan=[stx, sty], k_rad_per_px=k)
    print(cam, rows[cam])
rec = dict(script='scripts/xr_views/lens_replica.py', os=platform.platform(),
           mujoco=mujoco.__version__, gl='MUJOCO_GL=' + __import__('os').environ.get('MUJOCO_GL', ''),
           commit=subprocess.run(['git', '-C', str(ROOT), 'rev-parse', 'HEAD'], capture_output=True, text=True).stdout.strip(),
           real_cell=dict(rev=rc_info['rev'], dirty=rc_info['dirty'], src_fovy=info['src_fovy'], src=info['src']),
           state='layout.PAGE_POSE, grippers 0, cloth_rt flat at CLOTH_HOME', cameras=rows,
           note='high: the replica supersamples 2x where RealCameras renders the picture directly, so edges differ; '
                'wrists: same source size, fov and bilinear warp as RealCameras')
(ROOT / 'results' / 'views').mkdir(parents=True, exist_ok=True)
(ROOT / 'results' / 'views' / 'lens_replica.json').write_text(json.dumps(rec, indent=1) + '\n')
