"""方案 E 左臂“角落模式”三维动画（运动学演示：姿态、喷距、速度全部取自 校核计算/角落模式.json）

场景：闸门面板左下角，左侧一道竖直的墙（如边柱）、底部一道水平的墙（如底梁），墙高 300 mm。
第一段：竖直角线——车体沿墙上行，左臂摆角 0°，罩下段抬起 60 mm，B 轴 45°/60°/70° 三趟。
第二段：水平角线——车体停在底梁上方 1.0 m，左臂朝下摆（90°±20°），伸缩臂补偿，使 B 轴离墙保持不变，沿角线扫三趟。
射流用 5×5 条射线（角度按高斯分布）与面板、墙面求交，剂量模型与覆盖仿真、角落校核一致；颜色：锈 → 金属灰。
用法：python corner_anim.py [--test]
"""
import json, os, sys, io, math, subprocess, shutil, time
import numpy as np
import mujoco
from PIL import Image, ImageDraw, ImageFont

sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8")
HERE = os.path.dirname(os.path.abspath(__file__))
DIR = os.path.join(HERE, "EK")
P = json.load(open(os.path.join(DIR, "parts.json"), encoding="utf-8"))
CM = json.load(open(os.path.join(HERE, "..", "校核计算", "角落模式.json"), encoding="utf-8"))
TEST = "--test" in sys.argv
DOSE_ONLY = "--dose" in sys.argv          # 只算剂量、不渲染（核对用）
K_SPEED = next((float(a.split("=")[1]) for a in sys.argv if a.startswith("--k=")), 1.0)   # 三维复核后的速度系数
K_H = 0.90                                  # 水平角线：摆臂偏离正下方时射流斜着打墙（≤19°），速度再降 10%
W, H = 1280, 720
FPS = 30
FONT_M = ImageFont.truetype("C:/Windows/Fonts/msyh.ttc", 23)
FONT_S = ImageFont.truetype("C:/Windows/Fonts/msyh.ttc", 20)

HW = 0.300                                   # 墙高
PASSES = CM["角落专喷"]["各趟"]              # 俯仰角、B 轴离墙、喷距、速度
ARM0 = 0.690                                 # 摆动轴到 B 轴（伸出 200 mm 时）
PIV = 0.345
B_X0 = -1.035                                # 车体在原点、摆角 0、伸缩 0 时 B 轴的 X
XW = B_X0 - PASSES[0]["B轴离墙_mm"] / 1000.0  # 左墙面（第 1 趟时伸缩量为 0）
YB = -2.0                                    # 底梁墙面
GX0, GX1, GY0, GY1 = XW, 1.30, YB, 1.00
TEXG, TEXW_W, TEXW_H = 1536, 1536, 160
Q = 1.575 * 450.0 * 6.0 * 1e-6               # 剂量·m²/s（两只喷嘴合计）
SIG_ANG = 35.0 / 250.0
DOSE_NOM = 1.575
NOZ = [(0.0, 0.020, -0.202), (0.0, -0.050, -0.202)]   # 两只喷嘴口（bhead 坐标系，m）
RUST = np.array([128, 74, 42]); CLEAN = np.array([165, 168, 172])


def norm_cdf(x):
    from scipy.special import ndtr
    return ndtr(x)


# ---------------- 模型 ----------------
def build_model():
    body_meshes = {}
    assets, meshes = {}, []
    for k, p in enumerate(P["parts"]):
        assets[p["file"]] = open(os.path.join(DIR, "parts", p["file"]), "rb").read()
        meshes.append(f'<mesh name="p{k}" file="{p["file"]}"/>')
        r, g, b = p["rgb"]
        body_meshes.setdefault(p["body"], []).append(f'<geom type="mesh" mesh="p{k}" rgba="{r} {g} {b} 1"/>')
    O = {k: np.array(v) for k, v in P["origin"].items()}

    def geoms(b):
        return "\n".join(body_meshes.get(b, []))

    fixed = "".join(f'<body name="{b}" pos="{O[b][0]} {O[b][1]} {O[b][2]}">{geoms(b)}</body>'
                    for b in O if b not in ("tool_mov", "tele", "bhead", "sleeve") and b in body_meshes)
    tm, bh = O["tool_mov"], O["bhead"]
    arm = f"""
      <body name="tool_mov" pos="{tm[0]} {tm[1]} {tm[2]}">
        <joint name="swing" type="hinge" axis="0 0 1"/>
        {geoms("tool_mov")}
        <body name="tele" pos="0 0 0">
          <joint name="tele" type="slide" axis="-1 0 0"/>
          {geoms("tele")}
          <body name="bhead" pos="{bh[0] - tm[0]} {bh[1] - tm[1]} {bh[2] - tm[2]}">
            <joint name="btilt" type="hinge" axis="0 1 0"/>
            {geoms("bhead")}
            <body name="sleeve" pos="0 0 0">
              <joint name="lift" type="slide" axis="0 0 1"/>
              {geoms("sleeve")}
            </body>
          </body>
        </body>
      </body>"""
    cx, cy = (GX0 + GX1) / 2, (GY0 + GY1) / 2
    xml = f"""
<mujoco model="corner">
  <compiler angle="degree"/>
  <visual><global offwidth="{W}" offheight="{H}"/><quality shadowsize="4096"/><headlight ambient="0.38 0.38 0.38" diffuse="0.5 0.5 0.5"/></visual>
  <default><geom contype="0" conaffinity="0" group="1"/></default>
  <asset>
    {''.join(meshes)}
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.62 0.64 0.68" rgb2="0.30 0.31 0.33" width="64" height="64"/>
    <texture name="gtex" type="2d" builtin="flat" width="{TEXG}" height="{TEXG}" rgb1="0.5 0.3 0.2"/>
    <texture name="wltex" type="2d" builtin="flat" width="{TEXW_W}" height="{TEXW_H}" rgb1="0.5 0.3 0.2"/>
    <texture name="wbtex" type="2d" builtin="flat" width="{TEXW_W}" height="{TEXW_H}" rgb1="0.5 0.3 0.2"/>
    <material name="gmat" texture="gtex" texrepeat="1 1" texuniform="false" specular="0.2" shininess="0.2"/>
    <material name="wlmat" texture="wltex" texrepeat="1 1" texuniform="false" specular="0.2" shininess="0.2"/>
    <material name="wbmat" texture="wbtex" texrepeat="1 1" texuniform="false" specular="0.2" shininess="0.2"/>
  </asset>
  <worldbody>
    <light name="sun" pos="1.0 0.5 3.0" dir="-0.35 -0.2 -1" diffuse="0.6 0.6 0.6" castshadow="true"/>
    <camera name="cam" pos="2 -2 2" xyaxes="1 0 0 0 1 0"/>
    <geom type="plane" pos="0 0 -0.0005" size="8 8 0.1" rgba="0.42 0.25 0.14 1"/>
    <geom type="plane" pos="{cx} {cy} 0.0004" size="{(GX1 - GX0) / 2} {(GY1 - GY0) / 2} 0.1" material="gmat"/>
    <geom type="box" pos="{XW - 0.03} {(YB + GY1) / 2 - 0.015} {HW / 2}" size="0.03 {(GY1 - YB) / 2 + 0.045} {HW / 2}" rgba="0.45 0.30 0.20 1"/>
    <geom type="box" pos="{(XW + GX1) / 2} {YB - 0.03} {HW / 2}" size="{(GX1 - XW) / 2} 0.03 {HW / 2}" rgba="0.45 0.30 0.20 1"/>
    <geom type="plane" pos="{XW + 0.0005} {(YB + GY1) / 2} {HW / 2}" size="{(GY1 - YB) / 2} {HW / 2} 0.1" xyaxes="0 1 0 0 0 1" material="wlmat"/>
    <geom type="plane" pos="{(XW + GX1) / 2} {YB + 0.0005} {HW / 2}" size="{(GX1 - XW) / 2} {HW / 2} 0.1" xyaxes="-1 0 0 0 0 1" material="wbmat"/>
    <body name="robot" mocap="true" pos="0 0 0">
      {fixed}
      {arm}
    </body>
  </worldbody>
</mujoco>"""
    return mujoco.MjModel.from_xml_string(xml, assets)


# ---------------- 表面剂量与贴图 ----------------
class Surf:
    def __init__(self, m, tex, w, h, u0, u1, v0, v1, seed):
        """u：贴图列方向的物理坐标（列 0 → u0），v：行方向（行 0 → v1，最上面）"""
        self.m, self.tid = m, mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_TEXTURE, tex)
        self.w, self.h, self.u0, self.u1, self.v0, self.v1 = w, h, u0, u1, v0, v1
        from scipy import ndimage
        rng = np.random.default_rng(seed)
        n1 = ndimage.gaussian_filter(rng.standard_normal((h, w)), 24); n1 /= n1.std()
        n2 = ndimage.gaussian_filter(rng.standard_normal((h, w)), 3); n2 /= n2.std()
        self.rust = np.clip(RUST[None, None, :] * (1 + 0.10 * n1[..., None] + 0.06 * n2[..., None]), 0, 255)
        n3 = ndimage.gaussian_filter(rng.standard_normal((h, w)), 1.2); n3 /= n3.std()
        self.clean = np.clip(CLEAN[None, None, :] * (1 + 0.03 * n3[..., None]), 0, 255)
        self.U = u0 + (np.arange(w) + 0.5) / w * (u1 - u0)
        self.V = v1 - (np.arange(h) + 0.5) / h * (v1 - v0)
        self.dose = np.zeros((h, w)); self.dirty = True

    def add(self, u, v, sig, amt):
        """斑点平滑在表面边界处镜像回来（射线落点在表面内，剂量不能因平滑丢到表面外）"""
        us = [u] + ([2 * self.u0 - u] if u - 3 * sig < self.u0 else []) + ([2 * self.u1 - u] if u + 3 * sig > self.u1 else [])
        vs = [v] + ([2 * self.v0 - v] if v - 3 * sig < self.v0 else []) + ([2 * self.v1 - v] if v + 3 * sig > self.v1 else [])
        for uu in us:
            for vv in vs:
                self._add(uu, vv, sig, amt)

    def _add(self, u, v, sig, amt):
        du, dv = (self.u1 - self.u0) / self.w, (self.v1 - self.v0) / self.h
        j0, j1 = int((u - 3 * sig - self.u0) / du), int((u + 3 * sig - self.u0) / du) + 1
        i0, i1 = int((self.v1 - v - 3 * sig) / dv), int((self.v1 - v + 3 * sig) / dv) + 1
        j0, i0, j1, i1 = max(j0, 0), max(i0, 0), min(j1, self.w), min(i1, self.h)
        if j1 <= j0 or i1 <= i0:
            return
        g = np.exp(-((self.U[None, j0:j1] - u) ** 2 + (self.V[i0:i1, None] - v) ** 2) / (2 * sig * sig))
        self.dose[i0:i1, j0:j1] += amt / (2 * np.pi * sig * sig) * g
        self.dirty = True

    def upload(self, ctx):
        if not self.dirty:
            return
        c = (1 - np.exp(-3.0 * self.dose))[..., None]
        img = (self.rust * (1 - c) + self.clean * c).astype(np.uint8)
        adr = self.m.tex_adr[self.tid]
        self.m.tex_data[adr:adr + self.w * self.h * 3] = img.reshape(-1)
        mujoco.mjr_uploadTexture(self.m, ctx, self.tid)
        self.dirty = False

    def min_dose(self, umask=None):
        return float(self.dose.min())


# ---------------- 运动学：姿态 ----------------
def pose_vertical(y, k):
    """竖直角线：车体 (0, y)，摆角 0；第 k 趟的伸缩量让 B 轴离墙 = 该趟 c"""
    c = PASSES[k]["B轴离墙_mm"] / 1000.0
    tele = -(XW + c - B_X0)             # B_x = B_X0 − tele
    return dict(xy=(0.0, y), swing=0.0, tele=tele, b=PASSES[k]["俯仰角"])


D_H = 1.10                                  # 水平角线：车体中心离底梁墙面（B 轴离墙最大 488 时摆角仍 ≤110°）
XR_H = 0.70


def pose_horizontal(xh, k):
    """水平角线：以射流在墙根的落点 xh 为参数。臂偏离正下方 δ 时，B 轴离墙仍为 c，
    落点 x = 摆动中心 x + D·tanδ（与 c 无关），所以摆角上限 ±20° 时一次停车覆盖 ±D·tan20°"""
    c = PASSES[k]["B轴离墙_mm"] / 1000.0
    px = XR_H - PIV
    dl = math.atan((xh - px) / D_H)
    r = (D_H - c) / math.cos(dl)
    return dict(xy=(XR_H, YB + D_H), swing=90.0 + math.degrees(dl), tele=r - ARM0, b=PASSES[k]["俯仰角"])


def lerp(a, b, u):
    u = min(max(u, 0.0), 1.0); u = u * u * (3 - 2 * u)
    return {k: (tuple(np.add(np.multiply(a[k], 1 - u), np.multiply(b[k], u))) if isinstance(a[k], tuple) else a[k] * (1 - u) + b[k] * u) for k in a}


def plan():
    """[(标签, 仿真时长 s, 倍速, 姿态函数 u→pose, lift 函数, 喷砂?, 趟号)]"""
    T = []
    y0, y1 = -0.55, 0.45
    rest_v = dict(xy=(0.0, y0), swing=0.0, tele=0.0, b=0.0)
    T.append(("大面摆扫已喷到离墙约 100 mm（罩边贴墙），墙根和墙面还是锈", 2.5, 1.0, lambda u: rest_v, lambda u: 0.0, False, None))
    p1 = pose_vertical(y0, 0)
    T.append(("切换角落模式：两只笔形气缸把罩下段抬起 60 mm，B 轴俯仰到 45°", 3.0, 1.0,
              lambda u: lerp(rest_v, p1, (u - 0.35) / 0.65), lambda u: 0.06 * min(1.0, u / 0.35), False, None))
    for k in range(3):
        pk = PASSES[k]
        L = y1 - y0
        dur = L / (K_SPEED * pk["速度_mm_s"] / 1000.0)
        T.append((f"竖直角线 第 {k + 1} 趟：B 轴 {pk['俯仰角']}°，喷距 {pk['喷距_mm']} mm，沿角线上行 {K_SPEED * pk['速度_mm_s']:.1f} mm/s",
                  dur, 12.0, (lambda u, k=k: pose_vertical(y0 + (y1 - y0) * u, k)), lambda u: 0.06, True, k))
        if k < 2:
            a, b = pose_vertical(y1, k), pose_vertical(y0, k + 1)
            T.append((f"下行回到起点，B 轴转到 {PASSES[k + 1]['俯仰角']}°、伸缩臂调到 B 轴离墙 {PASSES[k + 1]['B轴离墙_mm']} mm",
                      L / 0.15, 4.0, (lambda u, a=a, b=b: lerp(a, b, u)), lambda u: 0.06, False, None))
    end_v = pose_vertical(y1, 2); rest2 = dict(xy=(0.0, y1), swing=0.0, tele=0.0, b=0.0)
    T.append(("竖直角线完成：B 轴回 0°，罩下段放下", 2.5, 1.0, lambda u: lerp(end_v, rest2, u), lambda u: 0.06 * (1 - min(1.0, max(0.0, (u - 0.5) / 0.5))), False, None))
    # 水平角线
    HX = D_H * math.tan(math.radians(19.0))
    hx0, hx1 = XR_H - PIV - HX, XR_H - PIV + HX
    rest_h = dict(xy=(XR_H, YB + D_H), swing=0.0, tele=0.0, b=0.0)
    down = dict(xy=(XR_H, YB + D_H), swing=90.0, tele=0.0, b=0.0)
    T.append(("水平角线（底梁）：车体停在离底梁 1.1 m 处，左臂朝下摆", 3.0, 1.0, lambda u: lerp(rest_h, down, u), lambda u: 0.0, False, None))
    h1 = pose_horizontal(hx0, 0)
    T.append(("抬罩、B 轴 45°；摆角 90°±20°，伸缩臂随摆角伸缩，让 B 轴离墙保持不变", 3.0, 1.0,
              lambda u: lerp(down, h1, (u - 0.35) / 0.65), lambda u: 0.06 * min(1.0, u / 0.35), False, None))
    for k in range(3):
        pk = PASSES[k]
        a, b = (hx0, hx1) if k % 2 == 0 else (hx1, hx0)
        dur = abs(b - a) / (K_H * K_SPEED * pk["速度_mm_s"] / 1000.0)
        T.append((f"水平角线 第 {k + 1} 趟：B 轴 {pk['俯仰角']}°，落点沿角线 {K_H * K_SPEED * pk['速度_mm_s']:.1f} mm/s（一次停车 {2 * HX * 1000:.0f} mm）",
                  dur, 8.0, (lambda u, a=a, b=b, k=k: pose_horizontal(a + (b - a) * u, k)), lambda u: 0.06, True, k))
        if k < 2:
            e = pose_horizontal(b, k); n = pose_horizontal(b, k + 1)
            T.append((f"B 轴转到 {PASSES[k + 1]['俯仰角']}°，反向扫下一趟", 1.5, 1.0, (lambda u, e=e, n=n: lerp(e, n, u)), lambda u: 0.06, False, None))
    eh = pose_horizontal(hx1 if 2 % 2 == 0 else hx0, 2)
    T.append(("角落完成：摆臂回位、罩下段放下，回到大面喷砂", 3.0, 1.0, lambda u: lerp(eh, rest_h, u), lambda u: 0.06 * (1 - min(1.0, u * 2)), False, None))
    return T


def look(pos, target, up=(0, 1, 0)):
    f = np.subtract(target, pos); f = f / np.linalg.norm(f)
    x = np.cross(f, up); x /= np.linalg.norm(x)
    y = np.cross(x, f)
    R = np.column_stack([x, y, -f])
    q = np.zeros(4); mujoco.mju_mat2Quat(q, R.reshape(-1))
    return np.array(pos), q


def main():
    m = build_model(); d = mujoco.MjData(m)
    jid = {n: m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in ("swing", "tele", "btilt", "lift")}
    bh = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "bhead")
    gate = Surf(m, "gtex", TEXG, TEXG, GX0, GX1, GY0, GY1, 3)
    wl = Surf(m, "wltex", TEXW_W, TEXW_H, YB, GY1, 0.0, HW, 5)          # 左墙：列 → 世界 Y，行 → Z
    wb = Surf(m, "wbtex", TEXW_W, TEXW_H, -GX1, -XW, 0.0, HW, 7)         # 底梁：列 → −X（面朝 +Y），行 → Z
    # 大面摆扫已完成：离两道墙 100 mm 以外剂量充足
    dx = gate.U[None, :] - XW; dy = gate.V[:, None] - YB
    gate.dose[:] = DOSE_NOM * norm_cdf((dx - 0.100) / 0.035) * norm_cdf((dy - 0.100) / 0.035)
    # 射线：5×5 角度网格（±2σ），高斯权重
    g = np.linspace(-2.5, 2.5, 11); wts = np.exp(-0.5 * g ** 2)
    RAYS = [(a * SIG_ANG, b * SIG_ANG, wts[i] * wts[j]) for i, a in enumerate(g) for j, b in enumerate(g)]
    s = sum(r[2] for r in RAYS); RAYS = [(a, b, w / s) for a, b, w in RAYS]

    def hit(p, v):
        best = None
        if v[2] < -1e-6:
            t = -p[2] / v[2]; q = p + t * v
            if GX0 - 0.2 < q[0] and GY0 - 0.2 < q[1]:
                best = (t, "g", q, abs(v[2]))
        if v[0] < -1e-6:
            t = (XW - p[0]) / v[0]; q = p + t * v
            if 0 <= q[2] <= HW and YB <= q[1] <= GY1 and (best is None or t < best[0]):
                best = (t, "l", q, abs(v[0]))
        if v[1] < -1e-6:
            t = (YB - p[1]) / v[1]; q = p + t * v
            if 0 <= q[2] <= HW and XW <= q[0] <= GX1 and (best is None or t < best[0]):
                best = (t, "b", q, abs(v[1]))
        return best

    def spray(dt):
        """逐格精确沉积：剂量率 = 射流角分布 f(ψ) × sinα / ρ² × 去除效率 sinα（ψ 为偏离喷嘴轴线的角度）。
        阴角的两个面从喷嘴看都不被遮挡，不需要遮挡判断。"""
        R = d.xmat[bh].reshape(3, 3); o = d.xpos[bh]
        ax = R @ np.array([0, 0, -1.0]); e1 = R @ np.array([1.0, 0, 0]); e2 = R @ np.array([0, 1.0, 0])
        hits = []
        for nz in NOZ:
            tip = o + R @ np.array(nz)
            for sf, kind in ((gate, "g"), (wl, "l"), (wb, "b")):
                if kind == "g":
                    ju = np.where(np.abs(sf.U - tip[0]) < 0.6)[0]; iv = np.where(np.abs(sf.V - tip[1]) < 0.6)[0]
                    if not len(ju) or not len(iv):
                        continue
                    X = sf.U[ju][None, :]; Y = sf.V[iv][:, None]; Z = 0.0; nrm = (0.0, 0.0, 1.0)
                elif kind == "l":
                    ju = np.where(np.abs(sf.U - tip[1]) < 0.6)[0]; iv = np.arange(sf.h)
                    if not len(ju):
                        continue
                    X = XW; Y = sf.U[ju][None, :]; Z = sf.V[iv][:, None]; nrm = (1.0, 0.0, 0.0)
                else:
                    ju = np.where(np.abs(-sf.U - tip[0]) < 0.6)[0]; iv = np.arange(sf.h)
                    if not len(ju):
                        continue
                    X = -sf.U[ju][None, :]; Y = YB; Z = sf.V[iv][:, None]; nrm = (0.0, 1.0, 0.0)
                rx = X - tip[0]; ry = Y - tip[1]; rz = Z - tip[2]
                rx, ry, rz = np.broadcast_arrays(rx, ry, rz)
                rho2 = rx * rx + ry * ry + rz * rz; rho = np.sqrt(rho2)
                ca = (rx * ax[0] + ry * ax[1] + rz * ax[2]) / rho
                c1 = (rx * e1[0] + ry * e1[1] + rz * e1[2]) / rho
                c2 = (rx * e2[0] + ry * e2[1] + rz * e2[2]) / rho
                sina = -(rx * nrm[0] + ry * nrm[1] + rz * nrm[2]) / rho
                ok = (ca > 0.5) & (sina > 0)
                p1 = np.arctan2(c1, ca); p2 = np.arctan2(c2, ca)
                f = np.exp(-(p1 * p1 + p2 * p2) / (2 * SIG_ANG ** 2)) / (2 * np.pi * SIG_ANG ** 2)
                add = np.where(ok, 0.5 * Q * dt * f * sina * sina / rho2, 0.0)
                sf.dose[np.ix_(iv, ju)] += add
                sf.dirty = True
            h = hit(tip, ax)
            if h is not None:
                hits.append((tip.copy(), h[2].copy()))
        return hits

    def apply(pose, lift):
        d.mocap_pos[0] = [pose["xy"][0], pose["xy"][1], 0.0]
        d.qpos[jid["swing"]] = math.radians(pose["swing"]); d.qpos[jid["tele"]] = pose["tele"]
        d.qpos[jid["btilt"]] = math.radians(pose["b"]); d.qpos[jid["lift"]] = lift
        mujoco.mj_kinematics(m, d); mujoco.mj_camlight(m, d)

    renderer = mujoco.Renderer(m, H, W)
    ctx = renderer._mjr_context
    cam_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "cam")
    out_mp4 = os.path.join(HERE, "三维仿真动画-方案E-角落模式.mp4")
    ff = None if (TEST or DOSE_ONLY) else subprocess.Popen([shutil.which("ffmpeg"), "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
                                            "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", "-preset", "medium",
                                            "-movflags", "+faststart", out_mp4], stdin=subprocess.PIPE)
    T = plan()
    total = sum(t[1] for t in T); tsim = 0.0; nframe = 0; t0 = time.time()
    cam_s = None; snaps = {}
    for si, (label, dur, spd, posef, liftf, blasting, k) in enumerate(T):
        nf = max(1, int(round(dur / spd * FPS)))
        if TEST:
            nf = min(nf, 2)
        dt_f = dur / nf
        for fi in range(nf):
            hits = []
            sub = 4 if blasting else 1
            for ss in range(sub):
                u = (fi + (ss + 1) / sub) / nf
                apply(posef(u), liftf(u))
                if blasting:
                    hits = spray(dt_f / sub) if not TEST else spray(dt_f / sub * (nf * 1.0))
            pose = posef((fi + 1) / nf); lift = liftf((fi + 1) / nf)
            if DOSE_ONLY:
                nframe += 1
                continue
            # 相机：竖直段看左墙，水平段看底梁
            if pose["xy"][0] < 0.3:
                tgt = np.array([XW + 0.42, pose["xy"][1] + 0.10, 0.16]); cp = tgt + np.array([1.05, -1.55, 0.95])
            else:
                tgt = np.array([XR_H - PIV, YB + 0.45, 0.16]); cp = tgt + np.array([1.55, 0.95, 1.05])
            cur = np.concatenate([tgt, cp])
            cam_s = cur if cam_s is None or np.linalg.norm(cur - cam_s) > 1.0 else cam_s + 0.12 * (cur - cam_s)
            pos, q = look(cam_s[3:], cam_s[:3])
            m.cam_pos[cam_id] = pos; m.cam_quat[cam_id] = q
            mujoco.mj_kinematics(m, d); mujoco.mj_camlight(m, d)
            for sf in (gate, wl, wb):
                sf.upload(ctx)
            renderer.update_scene(d, camera="cam")
            scn = renderer.scene
            for (a, b) in (hits if blasting else []):
                if scn.ngeom < scn.maxgeom:
                    gg = scn.geoms[scn.ngeom]
                    mujoco.mjv_initGeom(gg, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).reshape(-1), np.array([1, 0.58, 0.15, 0.85], np.float32))
                    mujoco.mjv_connector(gg, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.016, a, b)
                    scn.ngeom += 1
            img = Image.fromarray(renderer.render())
            overlay(img, label, pose, lift, spd, blasting, k, tsim + dt_f * (fi + 1))
            if ff:
                ff.stdin.write(np.asarray(img).tobytes())
            if blasting and fi == nf // 2 and k == 0:
                snaps.setdefault("v" if pose["xy"][0] < 0.3 else "h", img.copy())
            if TEST:
                img.save(os.path.join(HERE, "EK", f"ctest_{nframe:02d}.png"))
            nframe += 1
        tsim += dur
        print(f"  {label[:30]}：{dur:.0f} s（累计 {tsim:.0f}/{total:.0f} s，{time.time() - t0:.0f} s）", flush=True)
    if ff:
        ff.stdin.close(); ff.wait()
    renderer.close()
    if not TEST and not DOSE_ONLY:
        img_end = img
        for key, im in snaps.items():
            im.save(os.path.join(HERE, f"frame_EK_{key}.png"))
        img_end.save(os.path.join(HERE, "frame_EK_end.png"))
    # 角落处理结果：面板贴墙 150 mm 以内、墙面 0~300 的剂量
    def stats(sf, mask):
        dd = sf.dose[mask]
        return dict(最小=round(float(dd.min()), 2), 达标比例=round(float((dd >= DOSE_NOM * 0.95).mean()), 3))
    # 统计区：去掉每趟起止各 150 mm（实际连续作业时与相邻段搭接）和贴边 6 mm 的格子（斑点平滑的边界效应）
    gy = (gate.V[:, None] > -0.40) & (gate.V[:, None] < 0.30); gxm = (gate.U[None, :] - XW < 0.15) & (gate.U[None, :] - XW > 0.006)
    hx = (np.abs(gate.U[None, :] - (XR_H - PIV)) < 0.25); hy = (gate.V[:, None] - YB < 0.15) & (gate.V[:, None] - YB > 0.006)
    zin = ((wl.V > 0.006) & (wl.V < HW - 0.006))[:, None]
    res = dict(速度系数=K_SPEED, 水平角线速度系数=K_H, 竖直角线_面板贴墙150=stats(gate, gy & gxm), 竖直角线_墙面=stats(wl, (wl.U[None, :] > -0.40) & (wl.U[None, :] < 0.30) & zin),
               水平角线_面板贴墙150=stats(gate, hx & hy), 水平角线_墙面=stats(wb, (np.abs(-wb.U[None, :] - (XR_H - PIV)) < 0.25) & zin),
               视频帧数=nframe, 仿真时长_s=round(tsim))
    print(res)
    np.savez_compressed(os.path.join(HERE, "EK", "corner_dose.npz"), g=gate.dose, gU=gate.U, gV=gate.V, wl=wl.dose, wlU=wl.U, wlV=wl.V, wb=wb.dose, wbU=wb.U, wbV=wb.V)
    if not TEST and not DOSE_ONLY:
        json.dump(res, open(os.path.join(HERE, "角落动画结果.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)


def overlay(img, label, pose, lift, spd, blasting, k, t):
    dr = ImageDraw.Draw(img, "RGBA")
    dr.rectangle([0, 0, W, 50], fill=(15, 25, 40, 185))
    dr.text((18, 11), "方案E 角落模式  " + label, font=FONT_M, fill=(255, 255, 255))
    sp = "实时" if spd == 1 else f"{spd:g} 倍速"
    dr.text((W - 250, 13), f"时间 {t:6.1f} s  {sp}", font=FONT_S, fill=(220, 230, 240))
    lines = [f"左臂摆角 {pose['swing']:5.1f}°（大面 ±70°，角落 ±110°）",
             f"伸缩臂伸出 {200 + pose['tele'] * 1000:4.0f} mm",
             f"B 轴俯仰 {pose['b']:5.1f}°（−60°~+110°）",
             f"罩下段 {'抬起' if lift > 0.03 else '贴面'} {lift * 1000:3.0f} mm",
             f"喷距 {PASSES[k]['喷距_mm']} mm · 喷砂中" if blasting else "喷砂停"]
    dr.rectangle([12, H - 30 * len(lines) - 22, 470, H - 12], fill=(15, 25, 40, 160))
    for i, s in enumerate(lines):
        dr.text((24, H - 30 * len(lines) - 14 + 30 * i), s, font=FONT_S, fill=(235, 240, 245))
    dr.text((W - 560, H - 36), "运动学演示（姿态、喷距、速度按校核计算）· 灰色 = 已喷砂", font=FONT_S, fill=(240, 240, 240))


if __name__ == "__main__":
    main()
