"""The cell's three cameras as a policy would see them: the mast camera and the two wrist cameras,
where the cell spec puts them (`layout.HIGH`, `layout.WRIST`), drawn into square `IMAGE` x `IMAGE`
frames.

A render-only MuJoCo model built by the same code path as every other model of the cell
(`scene.arm_spec`: the scene template and `b601.attach`), so its joints line up one to one with the
world it is given, plus the cloth as a flex whose vertices are overwritten before each render. It
never steps. `world` is anything with `m`, `data`, `cloth.x()`, `cloth.tris` and `p.thickness`.

Each real camera gives a 16:9 picture. A square input is made from it by resize-with-pad
(`crop="pad"`: the whole picture, 224 x 126, black bars above and below) or by a centre square
(`crop="center"`); per camera as `"high=center,wrist=pad"`, the default in `layout.POLICY_CROP`.
It is recorded with every frame set (`spec()`).

Lenses:
- mast: Logitech C920 figures, a pinhole of 70.42 x 43.3 deg (MuJoCo `fovy` 43.3).
- wrist: 106 deg across the picture's width with the angle LINEAR in picture radius (equidistant),
  the lens model the cell spec uses. MuJoCo draws pinholes only, so a wide pinhole is rendered
  at twice the output size and resampled (bilinear) through that model.
"""

from __future__ import annotations

import math
import os

import mujoco
import numpy as np

from . import layout as L
from . import scene as S

CAMERAS = ("high", "left_wrist", "right_wrist")     # A is the left arm seen from the high camera
IMAGE = 224                                          # px: the square frame each camera is drawn into
CLOTH_RGBA = "0.16 0.42 0.78 1"          # a blue towel; the real towel's colour is not fixed
SRC_SCALE = 2                            # wrist source render, x the output size


def _flex_xml(x, tris, radius) -> str:
    v = " ".join(f"{a:.5f}" for a in np.asarray(x, float).ravel())
    e = " ".join(str(int(i)) for i in np.asarray(tris).ravel())
    return (f'<deformable><flex name="cloth" dim="2" radius="{radius:.5f}" material="towel" body="world" '
            f'vertex="{v}" element="{e}"><contact contype="0" conaffinity="0" selfcollide="none"/>'
            f'</flex></deformable>')


def parse_crop(crop: str) -> tuple:
    """(mast crop, wrist crop) from "pad", "center", or per camera "high=center,wrist=pad"."""
    if "=" not in crop:
        return crop, crop
    d = dict(kv.split("=") for kv in crop.split(","))
    return d["high"], d["wrist"]


def picture_size(size: int, crop: str) -> tuple:
    """(width, height) of the camera picture inside a `size` square frame."""
    if crop == "pad":
        return size, int(round(size * 9 / 16))
    if crop == "center":
        return size, size
    raise ValueError(f"crop {crop!r}: 'pad' or 'center'")


def equidistant_map(w: int, h: int, hfov_deg: float, src_w: int, src_h: int, src_fovy_deg: float):
    """For an equidistant picture w x h spanning `hfov_deg` across its width, the (row, col)
    float coordinates in a pinhole source picture (src_w x src_h, vertical fov `src_fovy_deg`)
    of every output pixel."""
    k = math.radians(hfov_deg) / w                        # rad per output pixel
    u = (np.arange(w) + 0.5) - w / 2
    v = (np.arange(h) + 0.5) - h / 2
    U, V = np.meshgrid(u, v)
    r = np.hypot(U, V)
    th = r * k
    s = np.where(r > 0, np.tan(th) / np.maximum(r, 1e-12), k)   # tan(theta) per output pixel radius
    x, y = U * s, V * s                                    # on the image plane at unit focal length
    f = (src_h / 2) / math.tan(math.radians(src_fovy_deg) / 2)
    col = x * f + src_w / 2 - 0.5
    row = y * f + src_h / 2 - 0.5
    return row, col


def _bilinear(img, row, col):
    h, w = img.shape[:2]
    r0 = np.clip(np.floor(row).astype(int), 0, h - 2)
    c0 = np.clip(np.floor(col).astype(int), 0, w - 2)
    fr = np.clip(row - r0, 0, 1)[..., None]
    fc = np.clip(col - c0, 0, 1)[..., None]
    a = img[r0, c0] * (1 - fc) + img[r0, c0 + 1] * fc
    b = img[r0 + 1, c0] * (1 - fc) + img[r0 + 1, c0 + 1] * fc
    return (a * (1 - fr) + b * fr).round().astype(np.uint8)


class RealCameras:
    """`render(world)` -> {"high", "left_wrist", "right_wrist"}: (size, size, 3) uint8 each."""

    def __init__(self, world, size: int = IMAGE, shadows: bool = True, crop: str | None = None):
        crop = crop or os.environ.get("FOLDCELL_CROP", L.POLICY_CROP)
        self.size, self.crop, self.shadows = size, crop, shadows
        crop_high, crop_wrist = parse_crop(crop)
        self.hw, self.hh = picture_size(size, crop_high)      # mast picture in the frame
        self.pw, self.ph = picture_size(size, crop_wrist)     # wrist picture in the frame
        x, tris = np.asarray(world.cloth.x(), float), np.asarray(world.cloth.tris, int)
        hp = np.asarray(L.HIGH["pos"], float) - [0.0, 0.0, L.SURFACE_Z]
        high = (f'<camera name="high" pos="{hp[0]} {hp[1]} {hp[2]}" xyaxes="{" ".join(map(str, L.HIGH["xyaxes"]))}" '
                f'fovy="{L.HIGH["fovy"]}"/>')          # a centre square keeps the full height: same fovy
        flex = _flex_xml(x, tris, 0.5 * float(world.p.thickness))

        def edit(xml: str) -> str:
            xml = xml.replace('<quality shadowsize="4096"/>', '<quality shadowsize="1024"/><headlight ambient="0.3 0.3 0.3" '
                              'diffuse="0.25 0.25 0.25" specular="0 0 0"/>')
            xml = xml.replace("</asset>", f'<material name="towel" rgba="{CLOTH_RGBA}" specular="0" shininess="0"/></asset>')
            assert "headlight" in xml and 'name="towel"' in xml, "scene.SCENE changed: the camera scene edits did not apply"
            return xml.replace("</mujoco>", flex + "</mujoco>")

        spec = S.arm_spec(world=high, edit=edit)
        hfov = L.WRIST["hfov"]
        # wrist source pinhole: wide enough for the equidistant picture's corners
        full_w = self.pw if crop_wrist == "pad" else size * 16 / 9
        half_w = math.radians(hfov * self.pw / full_w) / 2
        corner = half_w * math.hypot(self.pw, self.ph) / self.pw
        phi = math.atan2(self.ph, self.pw)
        need_y = max(math.tan(corner) * math.sin(phi), math.tan(half_w * self.ph / self.pw))
        need_x = math.tan(corner) * math.cos(phi)
        self.src_w, self.src_h = SRC_SCALE * self.pw, SRC_SCALE * self.ph
        self.src_fovy = 2 * math.degrees(math.atan(max(need_y, need_x * self.src_h / self.src_w) * 1.02))
        for arm, cam in zip(L.ARM_NAMES, ("left_wrist", "right_wrist")):
            spec.body(f"{arm}_{L.WRIST['body']}").add_camera(name=cam, pos=list(L.WRIST["pos"]), fovy=self.src_fovy,
                                                             xyaxes=list(L.WRIST["xyaxes"]))
        self.m = spec.compile()
        self.d = mujoco.MjData(self.m)
        wm = world.m
        assert self.m.nq == wm.nq and self.m.njnt == wm.njnt, "render model's joints differ from the world's"
        assert all(self.m.joint(i).name == wm.joint(i).name for i in range(wm.njnt)), "joint order differs"
        assert self.m.nflexvert == len(x), (self.m.nflexvert, len(x))
        self.m.vis.global_.offwidth = max(self.m.vis.global_.offwidth, self.src_w)
        self.m.vis.global_.offheight = max(self.m.vis.global_.offheight, self.src_h)
        self.r_high = mujoco.Renderer(self.m, self.hh, self.hw)
        self.r_src = mujoco.Renderer(self.m, self.src_h, self.src_w)
        for r in (self.r_high, self.r_src):
            if not shadows:
                r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0
        full_w = self.pw if crop_wrist == "pad" else size * 16 / 9     # the whole 16:9 picture, output pixels
        self.hfov_out = hfov * self.pw / full_w
        self.map = equidistant_map(self.pw, self.ph, self.hfov_out, self.src_w, self.src_h, self.src_fovy)
        self._gl = None

    def _frame(self, pic: np.ndarray) -> np.ndarray:
        if pic.shape[0] == self.size:
            return pic
        out = np.zeros((self.size, self.size, 3), np.uint8)
        top = (self.size - pic.shape[0]) // 2
        out[top:top + pic.shape[0]] = pic
        return out

    def render(self, world, x=None) -> dict:
        d = self.d
        d.qpos[:] = world.data.qpos
        mujoco.mj_kinematics(self.m, d)
        mujoco.mj_camlight(self.m, d)
        d.flexvert_xpos[:] = world.cloth.x() if x is None else x
        self.r_high.update_scene(d, camera="high")
        out = {"high": self._frame(self.r_high.render().copy())}
        for cam in ("left_wrist", "right_wrist"):
            self.r_src.update_scene(d, camera=cam)
            src = self.r_src.render()
            out[cam] = self._frame(_bilinear(src.astype(np.float32), *self.map))
        assert set(out) == set(CAMERAS)
        return out

    def gl_info(self) -> dict:
        if self._gl is None:
            info = dict(MUJOCO_GL=os.environ.get("MUJOCO_GL", ""), mujoco=mujoco.__version__, size=self.size,
                        shadows=self.shadows, crop=self.crop)
            try:
                from OpenGL import GL
                self.r_high._gl_context.make_current()
                for k in ("GL_VENDOR", "GL_RENDERER", "GL_VERSION"):
                    v = GL.glGetString(getattr(GL, k))
                    info[k] = v.decode() if isinstance(v, bytes) else str(v)
            except Exception as e:                       # noqa: BLE001
                info["error"] = f"{type(e).__name__}: {e}"
            self._gl = info
        return self._gl

    def spec(self) -> dict:
        return dict(cell="real (b601)", layout=L.SPEC_DOC, crop=self.crop, picture=dict(high=(self.hw, self.hh), wrist=(self.pw, self.ph)),
                    high=dict(L.HIGH, pos_sim=(np.asarray(L.HIGH["pos"]) - [0, 0, L.SURFACE_Z]).tolist()),
                    wrist=dict(L.WRIST, src=(self.src_w, self.src_h), src_fovy=round(self.src_fovy, 3)),
                    cloth_rgba=CLOTH_RGBA)
