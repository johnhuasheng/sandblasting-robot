"""
三维动画：SolidWorks 真实零件网格 + MuJoCo 物理仿真（磁吸附力来自有限元曲线、电机限扭、蜗轮减速、脐带缆拖拽、喷砂反冲）。
三种喷头方案用同一套工况：吸附在竖直闸门上爬升 → 向下边走边喷砂 → 上行 S 形换道 → 喷第二条带 → 断电保持。
  A 横移往复式：喷头沿 500 mm 横移模组往复摆扫 ±225 mm
  B 旋转罩式  ：双喷嘴转盘 60 r/min，PU 负压回收罩（画面中半透明）
  C 摆臂伸缩式：侧向摆臂 ±70° 摆动，条带两端伸缩臂伸出喷边角
闸门表面贴图随喷嘴经过由锈色变为喷砂后的金属灰。
用法：python animate.py A|B|C [--test|--phys]
"""
import json, os, sys, io, re, subprocess, shutil, time, math
import numpy as np
import mujoco
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "动力学仿真"))
import robot_model as rm

SCHEME = next((a for a in sys.argv[1:] if a in ("A", "B", "C", "E")), "B")
NAME = {"A": "往复导轨式", "B": "旋转罩式", "C": "摆臂伸缩式", "E": "双臂对称式"}[SCHEME]
DIR = os.path.join(HERE, SCHEME)
rm.use_config({"A": "optimized", "B": "rotary", "C": "swing", "E": "dual"}[SCHEME])
P = json.load(open(os.path.join(DIR, "parts.json"), encoding="utf-8"))
W, H = 1280, 720
FONT = ImageFont.truetype("C:/Windows/Fonts/msyh.ttc", 26)
FONT_S = ImageFont.truetype("C:/Windows/Fonts/msyh.ttc", 20)
FONT_M = ImageFont.truetype("C:/Windows/Fonts/msyh.ttc", 23)

# 闸门贴图覆盖的区域（世界坐标 m）
GX0, GX1, GY0, GY1 = -2.4, 3.6, -3.0, 3.0
TEX = 2048
RUST = np.array([128, 74, 42]); CLEAN = np.array([165, 168, 172]); PAINTC = np.array([96, 116, 146])   # 底漆（灰蓝）

V_CLIMB, V_LC = 0.20, 0.10
STRIP = float(os.environ.get("STRIP", 2.40))
LC_LEN, LC_TAIL, LC_PREVIEW = 1.90, 0.50, 0.40
LC_KI, LC_IMAX, LC_DV = 0.15, 1.0, 0.03
if SCHEME == "A":
    V_BLAST, SHIFT = 0.006, 0.40
    OSC_A, V_OSC = 0.225, 0.30
    TIP = np.array(P["nozzle_tips"][0])                              # tool_mov 坐标（初始与世界重合）
    JETS = [("tool_mov", tuple(TIP), (TIP[0], TIP[1], 0.002))]
elif SCHEME == "B":
    V_BLAST, SHIFT = 0.00727, 0.33
    RPM = 60.0
    JETS = [("spin", (0.0, 0.040, 0.2165), (0.0, 0.100, 0.002)), ("spin", (0.0, -0.060, 0.218), (0.0, -0.160, 0.002))]
else:
    V_BLAST, SHIFT = 0.006, 0.40
    if SCHEME == "E":
        V_BLAST, SHIFT = 0.00596, -0.4025                           # E：两臂作业带中心距 805 → 条带间距 402.5，向左推进
    PIV = np.array([0.345, 0.0, 0.0])
    ARM_L, SWING_MAX, V_LAT = 0.685, math.radians(70), 0.30
    TELE_MAX, END_T = 0.20, 25.0                                     # 条带两端：伸缩臂伸出 200 mm、只在上/下扇区摆动 25 s
    JETS = [("tele", (0.690, -0.020, 0.200), (0.690, -0.020, 0.002)), ("tele", (0.690, 0.050, 0.200), (0.690, 0.050, 0.002))]
    if SCHEME == "E":                                                 # 左臂（绕 Z 转了 180°）
        JETS = [("tele", (-0.690, 0.020, 0.200), (-0.690, 0.020, 0.002)), ("tele", (-0.690, -0.050, 0.200), (-0.690, -0.050, 0.002))]
    ph = np.linspace(-SWING_MAX, SWING_MAX, 2001)
    wph = (V_LAT / ARM_L) / np.maximum(np.abs(np.sin(ph)), 0.25)
    tc = np.concatenate([[0.0], np.cumsum(np.diff(ph) / (0.5 * (wph[1:] + wph[:-1])))])
    SW_T = np.concatenate([tc, tc[-1] + (tc[-1] - tc[::-1])[1:]]); SW_P = np.concatenate([ph, ph[::-1][1:]])

    def swing_angle(t, lo=-SWING_MAX, hi=SWING_MAX):
        """横向速度恒定的摆动规律；lo/hi 限定扇区时按同样规律在扇区内来回"""
        if lo == -SWING_MAX and hi == SWING_MAX:
            return float(np.interp(t % SW_T[-1], SW_T, SW_P))
        m = (ph >= lo) & (ph <= hi)
        p2 = ph[m]; t2 = tc[m] - tc[m][0]
        tt = np.concatenate([t2, t2[-1] + (t2[-1] - t2[::-1])[1:]]); pp = np.concatenate([p2, p2[::-1][1:]])
        return float(np.interp(t % tt[-1], tt, pp))


PGUNS = [(x, 0.015) for x in (0.835, 0.935, 1.035, 1.135, 1.235)] if SCHEME == "E" else []   # E 右臂五枪排（tool_fix 坐标）


def build_model():
    xml = rm.build_xml(mu=0.35)
    xml = re.sub(r'<geom (?!name="gate")', '<geom group="3" ', xml)
    xml = xml.replace('<geom name="gate" type="plane" size="3 3 0.1" rgba="0.55 0.35 0.25 1"',
                      '<geom name="gate" type="plane" size="40 40 0.1" rgba="0.47 0.27 0.15 1"')
    body_origin = {"rear": (0, 0, 0), "tool_fix": (0, 0, 0), "tool_mov": (0, 0, 0), "front": (0, 0, 0.080)}
    assets, meshes, by_body = {}, [], {}
    for k, p in enumerate(P["parts"]):
        assets[p["file"]] = open(os.path.join(DIR, "parts", p["file"]), "rb").read()
        meshes.append(f'<mesh name="p{k}" file="{p["file"]}" inertia="shell"/>')
        r, g, b = p["rgb"]
        alpha = 0.42 if (SCHEME == "B" and p["body"] == "tool_fix" and r > 0.9 and g > 0.7 and b < 0.2) else 1.0
        o = np.array(P["origin"][p["body"]]); bo = np.array(body_origin.get(p["body"], o))
        off = o - bo                                                  # C 方案摆臂网格以摆动轴为原点，挂到 tool_mov 时要平移
        by_body.setdefault(p["body"], []).append(
            f'<geom type="mesh" mesh="p{k}" pos="{off[0]} {off[1]} {off[2]}" rgba="{r} {g} {b} {alpha}" contype="0" conaffinity="0" group="1"/>')
    for j, (body, a, b) in enumerate(JETS):
        by_body.setdefault(body, []).append(
            f'<geom name="jet{j}" type="capsule" fromto="{a[0]} {a[1]} {a[2]} {b[0]} {b[1]} {b[2]}" size="0.010" '
            f'rgba="1 0.62 0.2 0.0" contype="0" conaffinity="0" group="1"/>'
            f'<geom name="spot{j}" type="cylinder" pos="{b[0]} {b[1]} 0.0015" size="0.040 0.001" '
            f'rgba="1 0.75 0.35 0.0" contype="0" conaffinity="0" group="1"/>')
    if SCHEME == "B":
        hd = P["origin"]["spin"]
        extra = (f'<body name="spin" pos="{hd[0]} {hd[1]} {hd[2]}"><joint name="aux_j" type="hinge" axis="0 0 1" damping="0.01"/>'
                 '<inertial pos="0 0 0.3" mass="0.05" diaginertia="1e-4 1e-4 1e-4"/></body>')
        m0 = re.search(r'<body name="tool_fix"[^>]*>', xml)
        xml = xml[:m0.end()] + extra + xml[m0.end():]
    for i, (gx, gy) in enumerate(PGUNS):
        by_body.setdefault("tool_fix", []).append(
            f'<geom name="pjet{i}" type="cylinder" fromto="{gx} {gy} 0.178 {gx} {gy} 0.004" size="0.012" rgba="0.38 0.55 0.85 0.0" contype="0" conaffinity="0" group="1"/>')
    if SCHEME in ("C", "E"):
        pv = P["origin"]["tele"]
        ax = "1 0 0" if SCHEME == "C" else "-1 0 0"
        extra = (f'<body name="tele" pos="{pv[0]} {pv[1]} {pv[2]}"><joint name="aux_j" type="slide" axis="{ax}" damping="0.01"/>'
                 '<inertial pos="0.6 0 0.35" mass="0.05" diaginertia="1e-4 1e-4 1e-4"/></body>')
        m0 = re.search(r'<body name="tool_mov"[^>]*>', xml)
        m1 = re.search(r'<joint name="y_slide"[^>]*/>', xml[m0.end():])
        pos = m0.end() + m1.end()
        xml = xml[:pos] + extra + xml[pos:]
    for body, geoms in by_body.items():
        m = re.search(rf'<body name="{body}"[^>]*>', xml)
        xml = xml[:m.end()] + "\n" + "\n".join(geoms) + xml[m.end():]
    cx, cy = (GX0 + GX1) / 2, (GY0 + GY1) / 2
    asset = f"""
  <compiler inertiafromgeom="false"/>
  <visual><global offwidth="{W}" offheight="{H}"/><quality shadowsize="4096"/><headlight ambient="0.35 0.35 0.35" diffuse="0.5 0.5 0.5"/></visual>
  <asset>
    {''.join(meshes)}
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.62 0.64 0.68" rgb2="0.30 0.31 0.33" width="64" height="64"/>
    <texture name="gatetex" type="2d" builtin="flat" width="{TEX}" height="{TEX}" rgb1="0.54 0.32 0.19"/>
    <material name="gatemat" texture="gatetex" texrepeat="1 1" texuniform="false" specular="0.2" shininess="0.2"/>
  </asset>"""
    xml = xml.replace('<mujoco model="sandblast_climber">', '<mujoco model="sandblast_climber">' + asset)
    world_extra = f"""
    <geom name="gatevis" type="plane" pos="{cx} {cy} 0.0004" size="{(GX1 - GX0) / 2} {(GY1 - GY0) / 2} 0.1" material="gatemat" contype="0" conaffinity="0" group="1"/>
    <light name="sun" pos="1.5 -0.5 3.0" dir="-0.3 0.1 -1" diffuse="0.6 0.6 0.6" castshadow="true"/>
    <camera name="cam" pos="2 -2 2" xyaxes="1 0 0 0 1 0"/>"""
    xml = xml.replace('<light pos="0.3 0 3" dir="0 0 -1"/>', world_extra)
    return mujoco.MjModel.from_xml_string(xml, assets)


class Gate:
    """闸门贴图：锈色噪声底 + 喷砂后变金属灰"""

    def __init__(self, model):
        self.m = model
        self.tid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_TEXTURE, "gatetex")
        rng = np.random.default_rng(3)
        from scipy import ndimage
        n1 = ndimage.gaussian_filter(rng.standard_normal((TEX, TEX)), 30); n1 /= n1.std()
        n2 = ndimage.gaussian_filter(rng.standard_normal((TEX, TEX)), 4); n2 /= n2.std()
        self.rust = np.clip(RUST[None, None, :] * (1 + 0.10 * n1[..., None] + 0.06 * n2[..., None]), 0, 255)
        self.rust[..., 2] *= 0.9
        n3 = ndimage.gaussian_filter(rng.standard_normal((TEX, TEX)), 1.2); n3 /= n3.std()
        self.clean = np.clip(CLEAN[None, None, :] * (1 + 0.03 * n3[..., None]), 0, 255)
        self.f = np.zeros((TEX, TEX))
        self.pt = np.zeros((TEX, TEX))                   # 涂装覆盖度 0~1
        u = (np.arange(TEX) + 0.5) / TEX
        self.X = GX0 + u[None, :] * (GX1 - GX0)
        self.Y = GY1 - u[:, None] * (GY1 - GY0)          # 贴图第 0 行在 +Y 端
        self.dirty = True

    def blast(self, x, y, r=0.040, k=0.35):
        j0, j1 = int((x - 2 * r - GX0) / (GX1 - GX0) * TEX), int((x + 2 * r - GX0) / (GX1 - GX0) * TEX) + 1
        i0, i1 = int((GY1 - y - 2 * r) / (GY1 - GY0) * TEX), int((GY1 - y + 2 * r) / (GY1 - GY0) * TEX) + 1
        j0, i0 = max(j0, 0), max(i0, 0); j1, i1 = min(j1, TEX), min(i1, TEX)
        if j1 <= j0 or i1 <= i0:
            return
        d2 = (self.X[:, j0:j1] - x) ** 2 + (self.Y[i0:i1, :] - y) ** 2
        g = np.exp(-d2 / (2 * (r / 2) ** 2))
        self.f[i0:i1, j0:j1] = 1 - (1 - self.f[i0:i1, j0:j1]) * (1 - k * g)
        self.dirty = True

    def paint(self, x, y, w=0.13, k=0.15):
        j0, j1 = int((x - w - GX0) / (GX1 - GX0) * TEX), int((x + w - GX0) / (GX1 - GX0) * TEX) + 1
        i0, i1 = int((GY1 - y - 0.03) / (GY1 - GY0) * TEX), int((GY1 - y + 0.03) / (GY1 - GY0) * TEX) + 1
        j0, i0 = max(j0, 0), max(i0, 0); j1, i1 = min(j1, TEX), min(i1, TEX)
        if j1 <= j0 or i1 <= i0:
            return
        g = np.clip(1 - np.abs(self.X[:, j0:j1] - x) / w, 0, 1) * np.ones((i1 - i0, 1))
        self.pt[i0:i1, j0:j1] = 1 - (1 - self.pt[i0:i1, j0:j1]) * (1 - k * g)
        self.dirty = True

    def preset(self, x_clean, x_paint):
        """E 方案动画开场：车体右边是前几趟已喷完的条带，再往右是已涂装的条带"""
        self.f[:, :] = np.where(self.X >= x_clean, 1.0, 0.0) * np.ones((TEX, 1))
        self.pt[:, :] = np.where(self.X >= x_paint, 1.0, 0.0) * np.ones((TEX, 1))
        self.dirty = True

    def upload(self, ctx):
        if not self.dirty:
            return
        f = np.clip(self.f * 1.25, 0, 1)[..., None]
        pt = np.clip(self.pt * 1.2, 0, 1)[..., None]
        img = ((self.rust * (1 - f) + self.clean * f) * (1 - pt) + PAINTC[None, None, :] * pt).astype(np.uint8)
        adr = self.m.tex_adr[self.tid]
        self.m.tex_data[adr:adr + TEX * TEX * 3] = img.reshape(-1)
        mujoco.mjr_uploadTexture(self.m, ctx, self.tid)
        self.dirty = False


K_LAT, K_PSI = 50.0, 2.0


def steer(s, v, xr, dxdy, dv_max):
    """航向 + 横向位置闭环（与动力学仿真 S3a 换道相同的控制律）：返回左右轮速差"""
    st = s.state()
    sgn = 1.0 if v >= 0 else -1.0
    psi = -np.degrees(np.arctan(sgn * dxdy)) + sgn * K_LAT * (st["x"] - xr)     # 偏航角为正 = 车头偏左；偏右了就往左转
    psi = float(np.clip(psi, -25, 25))
    e = np.radians(psi - st["yaw"])
    return float(np.clip(K_PSI * e * 0.42 / 2, -dv_max, dv_max))


def look(model, data, target, offset):
    cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "cam")
    pos = target + offset
    f = target - pos; f /= np.linalg.norm(f)
    r = np.cross(f, [0, 1, 0]); r /= np.linalg.norm(r)
    u = np.cross(r, f)
    R = np.stack([r, u, -f], axis=1)
    q = np.zeros(4); mujoco.mju_mat2Quat(q, R.reshape(-1))
    model.cam_pos[cid] = pos; model.cam_quat[cid] = q
    mujoco.mj_camlight(model, data)


class Run:
    def __init__(self):
        self.model = build_model()
        sim = rm.Sim.__new__(rm.Sim)
        sim.mu = 0.35; sim.model = self.model; sim.data = mujoco.MjData(self.model)
        sim.g_tab, sim.F_tab = rm.adhesion_curve(); sim.rust = 0.001; sim.scale = 1.0
        m = self.model
        sim.bid = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n) for n in rm.WHEELS + ["rear", "tool_mov", "front"]}
        sim.jid = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n + "_j") for n in rm.WHEELS}
        sim.aid = {n: i for i, n in enumerate(["m_rr", "m_rl", "m_fr", "m_fl", "y_axis"])}
        sim.hose_site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "hose")
        sim.noz_site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "nozzle")
        sim.hose_force = 150.0; sim.nozzle_force = 0.0; sim.motors_on = True
        sim.mag_log = {n: 0.0 for n in rm.WHEELS}
        mujoco.mj_forward(m, sim.data)
        self.sim = sim
        self.jets = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, f"jet{j}") for j in range(len(JETS))]
        self.spots = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, f"spot{j}") for j in range(len(JETS))]
        self.jb = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, b) for (b, _, _) in JETS]
        self.tf_b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "tool_fix")
        jy = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "y_slide"); self.yq = m.jnt_qposadr[jy]
        ja = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "aux_j")
        self.aq, self.av = (m.jnt_qposadr[ja], m.jnt_dofadr[ja]) if ja >= 0 else (None, None)
        self.theta = 0.0; self.tele = 0.0
        self.gate = Gate(m)
        self.plan = []

    # ---------- 喷嘴在闸门上的落点 ----------
    def landings(self, theta=None):
        d = self.sim.data
        out = []
        for j, (body, a, b) in enumerate(JETS):
            if SCHEME == "B":
                R = d.xmat[self.tf_b].reshape(3, 3); o = d.xpos[self.jb[j]]
                c, s_ = np.cos(theta), np.sin(theta)
                Rz = np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])
                out.append(o + R @ Rz @ np.array(b))
            else:
                out.append(d.xpos[self.jb[j]] + d.xmat[self.jb[j]].reshape(3, 3) @ np.array(b))
        return out

    def build_plan(self):
        T = []
        T.append(("磁吸附在竖直闸门上，脐带缆拖拽 150 N", 1.0, lambda s, t, t0: s.set_wheels(0, 0), 1.0, False))

        def climb(s, t, t0):
            tt = t - t0
            v = V_CLIMB * min(1, tt / 0.5) * min(1, max(0, (3.5 - tt) / 0.5))
            s.data.ctrl[s.aid["y_axis"]] = 0.0
            s.set_wheels(v, v)
        T.append(("空走爬升到条带顶端  0.2 m/s", 3.5, climb, 1.0, False))

        xref = {}
        dur = STRIP / V_BLAST

        def blast(s, t, t0):
            tt = t - t0
            if t0 not in xref:
                xref[t0] = getattr(self, "lane_target", None) or s.state()["x"]   # 第二条带按规划条带位置保持，消除换道残差
            v = -V_BLAST * min(1, tt / 0.5)
            s.nozzle_force = rm.CFG.get("F_NOZ", 100.0) if tt > 0.5 else 0.0
            if SCHEME == "A":
                s.data.ctrl[s.aid["y_axis"]] = OSC_A * np.sin(V_OSC / OSC_A * tt) * min(1, tt / 2.0)
            elif SCHEME == "B":
                s.data.ctrl[s.aid["y_axis"]] = 0.0
            else:
                k_end = 1.0 if (tt < END_T or tt > dur + END_T) else 0.0    # 条带两端：车停住，伸缩臂伸出补喷边角
                if k_end:
                    v = 0.0                                          # 端部：车停住，靠伸缩臂补齐边角
                target = TELE_MAX * k_end
                self.tele += float(np.clip(target - self.tele, -0.0004, 0.0004))   # 伸缩速度 ≤ 0.1 m/s（每 4 ms）
                s.data.ctrl[s.aid["y_axis"]] = swing_angle(tt) * min(1, tt / 2.0)
            dv = steer(s, -V_BLAST, xref[t0], 0.0, 0.004)
            s.set_wheels(v - dv, v + dv)
        label = {"A": "喷砂：下行 6 mm/s，喷头沿横移模组往复 ±225 mm",
                 "B": "喷砂：下行 7.3 mm/s，双喷嘴转盘 60 r/min",
                 "C": "喷砂：下行 6 mm/s，摆臂 ±70°；两端伸臂喷边角",
                 "E": "左臂摆扫喷砂（小罩回收）+ 右臂五枪排涂装，同时进行"}[SCHEME]
        T.append((label, dur + (2 * END_T if SCHEME in ("C", "E") else 0), blast, 20.0, True))

        state = {}

        def lane(s, t, t0):
            st = s.state()
            if "y0" not in state:
                state.update(y0=st["y"], x0=st["x"])
                self.lane_target = st["x"] + SHIFT
            s.nozzle_force = 0.0
            s.data.ctrl[s.aid["y_axis"]] = 0.0
            if SCHEME in ("C", "E"):
                self.tele += float(np.clip(-self.tele, -0.0004, 0.0004))
            dy = st["y"] - state["y0"]
            u = np.clip(dy / LC_LEN, 0, 1)
            xr = state["x0"] + SHIFT * (1 - np.cos(np.pi * u)) / 2
            ua = np.clip((dy + LC_PREVIEW) / LC_LEN, 0, 1)
            dxdy = SHIFT * np.pi / (2 * LC_LEN) * np.sin(np.pi * ua)
            # 航向 PI 控制：工具侧重心偏右，重力对车体有恒定偏航力矩，积分项把它抵消掉
            psi = -np.degrees(np.arctan(dxdy)) + K_LAT * (st["x"] - xr)
            e = np.radians(float(np.clip(psi, -25, 25)) - st["yaw"])
            state["ie"] = float(np.clip(state.get("ie", 0.0) + e * 0.004, -LC_IMAX, LC_IMAX))
            dv = float(np.clip(K_PSI * e * 0.21 + LC_KI * state["ie"], -LC_DV, LC_DV))
            k = min(1, (t - t0) / 0.5)
            if dy > LC_LEN:
                k = float(np.clip((LC_LEN + LC_TAIL - dy) / 0.05, 0, 1))
                dv *= max(k, 0.3)
            s.set_wheels(k * V_LC - dv, k * V_LC + dv)
        T.append((f"上行 + S 形换道：{'左' if SHIFT < 0 else '右'}移 {abs(SHIFT) * 1000:.0f} mm（竖直钢板上不原地转向）", (LC_LEN + LC_TAIL) / V_LC + 3.0, lane, 2.0, False))
        T.append(("喷第二条带（与第一条带搭接 50 mm）" if SCHEME != "E" else "下一趟：左臂喷新条带，右臂涂 4 趟前喷好的条带", dur + (2 * END_T if SCHEME in ("C", "E") else 0), blast, 20.0, True))
        T.append(("条带完成，断电后蜗轮自锁 + 磁吸保持静止", 2.0, lambda s, t, t0: s.set_wheels(0, 0), 1.0, False))
        self.plan = T

    def run(self, out_mp4, test=None):
        m, sim = self.model, self.sim
        self.build_plan()
        dt = m.opt.timestep
        fps = 30
        renderer = mujoco.Renderer(m, H, W)
        opt = mujoco.MjvOption(); opt.geomgroup[3] = 0
        ctx = renderer._mjr_context
        ff = None
        if not test:
            ff = subprocess.Popen([shutil.which("ffmpeg"), "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(fps),
                                   "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", "-preset", "medium", "-movflags", "+faststart", out_mp4],
                                  stdin=subprocess.PIPE)
        cam_t = None
        log = []
        nframe = 0
        t_wall = time.time()
        total = sum(p[1] for p in self.plan)
        t_done = 0.0
        tgt_off = {"A": (0.33, 0.0, 0.08), "B": (0.30, 0.0, 0.10), "C": (0.45, 0.0, 0.10), "E": (0.05, 0.0, 0.10)}[SCHEME]
        cam_off = {"A": (0.85, -0.75, 1.65), "B": (0.95, -0.85, 1.85), "C": (1.05, -0.95, 2.15), "E": (0.80, -1.15, 2.55)}[SCHEME]
        if SCHEME == "E":
            self.gate.preset(-0.60, 1.235)
        for (name, dur, ctrl, speed, blasting) in self.plan:
            t0 = sim.data.time
            frame_dt = speed / fps
            n_per_frame = max(1, int(round(frame_dt / dt)))
            sub = max(1, int(round(0.004 / dt)))
            nf = int(round(dur / frame_dt))
            if test == "frames":
                nf = min(nf, 3)
            for k in range(nf):
                done = 0
                while done < n_per_frame:
                    ctrl(sim, sim.data.time, t0)
                    nn = min(sub, n_per_frame - done)
                    if SCHEME == "B":
                        w = 2 * np.pi * RPM / 60 if blasting else 0.0
                        th0 = self.theta
                        sim.data.qpos[self.aq] = th0; sim.data.qvel[self.av] = w
                    if SCHEME in ("C", "E"):
                        sim.data.qpos[self.aq] = self.tele; sim.data.qvel[self.av] = 0.0
                    sim.step(nn); done += nn
                    if SCHEME == "B":
                        self.theta = th0 + w * nn * dt
                    if blasting and sim.data.time - t0 > 0.5:
                        if SCHEME == "B":
                            for th in np.linspace(th0, self.theta, 3)[1:]:
                                for p in self.landings(th):
                                    self.gate.blast(p[0], p[1], r=0.040, k=0.10)
                        else:
                            for p in self.landings():
                                self.gate.blast(p[0], p[1], r=0.040, k=0.12)
                        if PGUNS:                                    # E：右臂五枪排同时涂装（喷在 4 趟前喷好的条带上）
                            Rf = sim.data.xmat[self.tf_b].reshape(3, 3); of = sim.data.xpos[self.tf_b]
                            for (gx, gy) in PGUNS:
                                q = of + Rf @ np.array([gx, gy, 0.0])
                                self.gate.paint(q[0], q[1])
                for i in range(len(PGUNS)):
                    m.geom_rgba[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, f"pjet{i}"), 3] = 0.55 if blasting else 0.0
                for j in range(len(JETS)):
                    m.geom_rgba[self.jets[j], 3] = 0.75 if blasting else 0.0
                    m.geom_rgba[self.spots[j], 3] = 0.7 if blasting else 0.0
                if SCHEME == "B":
                    sim.data.qpos[self.aq] = (nframe * np.radians(40)) if blasting else self.theta
                mujoco.mj_kinematics(m, sim.data)
                st = sim.state()
                rb = sim.bid["rear"]
                tgt = sim.data.xpos[rb] + np.array(tgt_off)
                cam_t = tgt if cam_t is None else cam_t + 0.15 * (tgt - cam_t)
                look(m, sim.data, cam_t, np.array(cam_off))
                self.gate.upload(ctx)
                if test != "phys":
                    renderer.update_scene(sim.data, camera="cam", scene_option=opt)
                    img = Image.fromarray(renderer.render())
                    self.overlay(img, name, st, speed, blasting)
                    if ff:
                        ff.stdin.write(np.asarray(img).tobytes())
                    else:
                        img.save(os.path.join(DIR, f"test_{nframe:02d}.png"))
                nframe += 1
                log.append(dict(t=st["t"], x=st["x"], y=st["y"], z=st["z"], yaw=st["yaw"], pivot=st["pivot"],
                                tool=float(sim.data.qpos[self.yq]), tele=self.tele, tau=st["tau"], mag=st["mag"], phase=name))
            t_done += dur
            print(f"  {name}：仿真 {dur:.1f} s 完成（累计 {t_done:.0f}/{total:.0f} s，用时 {time.time() - t_wall:.0f} s）", flush=True)
        if ff:
            ff.stdin.close(); ff.wait()
        renderer.close()
        return log

    def overlay(self, img, name, st, speed, blasting):
        d = ImageDraw.Draw(img, "RGBA")
        d.rectangle([0, 0, W, 50], fill=(15, 25, 40, 185))
        d.text((18, 11), f"方案{SCHEME}（{NAME}）  " + name, font=FONT_M, fill=(255, 255, 255))
        sp = "实时" if speed == 1 else f"{speed:g} 倍速"
        d.text((W - 250, 13), f"仿真时间 {st['t']:6.1f} s  {sp}", font=FONT_S, fill=(220, 230, 240))
        mag = sum(st["mag"].values())
        tau = max(abs(v) for v in st["tau"].values())
        q = float(self.sim.data.qpos[self.yq])
        tool = {"A": f"横移轴 {q * 1000:5.0f} mm",
                "B": f"转盘 {60 if blasting else 0:3.0f} r/min · 落点圆 Φ200 / Φ320 mm",
                "C": f"摆臂 {math.degrees(q):5.1f}° · 伸缩臂伸出 {200 + self.tele * 1000:3.0f} mm",
                "E": f"左臂 {math.degrees(q):5.1f}° · 伸出 {200 + self.tele * 1000:3.0f} mm · 右臂涂装中"}[SCHEME]
        lines = [f"车体位置  X {st['x'] * 1000:6.0f} mm   Y {st['y'] * 1000:6.0f} mm",
                 f"车体转角 {st['yaw']:5.1f}°   中央铰接 {st['pivot']:4.1f}°",
                 tool,
                 f"4 轮磁吸力合计 {mag:5.0f} N",
                 f"车轮最大扭矩 {tau:4.1f} N·m（额定 15.2）"]
        d.rectangle([12, H - 30 * len(lines) - 22, 480, H - 12], fill=(15, 25, 40, 160))
        for i, s in enumerate(lines):
            d.text((24, H - 30 * len(lines) - 14 + 30 * i), s, font=FONT_S, fill=(235, 240, 245))
        d.text((W - (560 if SCHEME == "E" else 430), H - 36), "闸门 Y 向上（重力向下）  · 灰色 = 已喷砂" + ("  · 蓝灰 = 已涂装" if SCHEME == "E" else ""), font=FONT_S, fill=(240, 240, 240))


if __name__ == "__main__":
    sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8")
    test = "frames" if "--test" in sys.argv else ("phys" if "--phys" in sys.argv else None)
    r = Run()
    out = os.path.join(HERE, f"三维仿真动画-方案{SCHEME}-{NAME}.mp4")
    log = r.run(out, test=test)
    if test != "frames":
        json.dump(log[::5], open(os.path.join(DIR, "动画轨迹记录.json"), "w", encoding="utf-8"), ensure_ascii=False)
        print("视频：", out)
