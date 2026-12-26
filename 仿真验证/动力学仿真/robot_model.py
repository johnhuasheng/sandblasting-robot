"""
爬壁机器人 MuJoCo 动力学模型（参数取自 SolidWorks 模型 PSR-000）
坐标与 CAD 一致：X 向右（工具侧）、Y 沿闸门向上、Z 垂直闸门向外；闸门 = 平面 z=0。
重力沿 -Y（机器人在竖直闸门上）。
"""
import json, os
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
FE_DIR = os.path.join(HERE, "..", "磁路仿真")

# 两套参数：baseline = 第一版模型（极靴 10 mm）；optimized = 优化后（极靴 12 mm、减重）
CONFIGS = {
    "baseline": dict(M_TOTAL_CAD=54.78, M_WHEEL=3.05, M_TOOL_FIX=5.25, WHEEL_X=0.210, POLE_T=0.010,
                     FE_FILE="吸附力扫描结果.json", FE_CASE="气隙"),
    "optimized": dict(M_TOTAL_CAD=53.65, M_WHEEL=3.50, M_TOOL_FIX=3.53, WHEEL_X=0.212, POLE_T=0.012,
                      FE_FILE="吸附力_极靴12.json", FE_CASE="极靴12气隙"),
    # V2.0 旋转喷砂头（PSR-440）：模块 13.09 kg，重心 (498, 2, 346) mm；无横移往复，反冲 94 N 作用在喷头轴线
    "rotary": dict(M_TOTAL_CAD=58.77, M_WHEEL=3.50, M_TOOL_FIX=13.04, M_TOOL_MOV=0.05, WHEEL_X=0.212, POLE_T=0.012,
                   FE_FILE="吸附力_极靴12.json", FE_CASE="极靴12气隙",
                   TOOL_FIX_POS=(0.498, 0.002, 0.346), TOOL_FIX_SIZE=(0.50, 0.50, 0.40),
                   TOOL_MOV_POS=(0.560, 0.0, 0.300), NOZZLE_POS=(0.560, 0.0, 0.217), F_NOZ=94.0, OSC=0.0),
    # V3 侧向摆臂伸缩（PSR-480）：支座 5.83 kg；摆臂（含伸缩臂、腕部、双喷嘴、相机）5.39 kg，绕 (345, 0) 的竖直轴摆动 ±70°
    "swing": dict(M_TOTAL_CAD=56.90, M_WHEEL=3.50, M_TOOL_FIX=5.83, M_TOOL_MOV=5.39, WHEEL_X=0.212, POLE_T=0.012,
                  FE_FILE="吸附力_极靴12.json", FE_CASE="极靴12气隙",
                  TOOL_FIX_POS=(0.312, -0.039, 0.251), TOOL_FIX_SIZE=(0.20, 0.25, 0.20),
                  TOOL_MOV_POS=(0.671, 0.012, 0.379), TOOL_MOV_SIZE=(0.70, 0.10, 0.10), NOZZLE_POS=(1.035, 0.015, 0.200),
                  F_NOZ=100.0, TOOL_JOINT="hinge", PIVOT=(0.345, 0.0, 0.0), OSC_AMP=1.22, OSC_W=0.6, TOOL_FORCE=100.0, TOOL_KP=3000.0, TOOL_KV=40.0),
    # 方案 E 左右对称双臂（PSR-000E，70.70 kg，重心 X 13 mm）：右臂涂装模块 12.96 kg + 左臂支座 5.83 kg 合为 tool_fix；
    # 左臂摆动部分（含小型回收罩）6.23 kg 绕 (−345, 0) 摆动，反冲作用在左臂喷嘴
    "dual": dict(M_TOTAL_CAD=70.70, M_WHEEL=3.50, M_TOOL_FIX=18.79, M_TOOL_MOV=6.23, WHEEL_X=0.212, POLE_T=0.012,
                 FE_FILE="吸附力_极靴12.json", FE_CASE="极靴12气隙",
                 TOOL_FIX_POS=(0.290, 0.007, 0.297), TOOL_FIX_SIZE=(1.60, 0.30, 0.30),
                 TOOL_MOV_POS=(-0.720, -0.012, 0.360), TOOL_MOV_SIZE=(0.70, 0.16, 0.16), NOZZLE_POS=(-1.035, -0.015, 0.200),
                 F_NOZ=100.0, TOOL_JOINT="hinge", PIVOT=(-0.345, 0.0, 0.0), OSC_AMP=1.22, OSC_W=0.6, TOOL_FORCE=100.0, TOOL_KP=3000.0, TOOL_KV=40.0),
    # 同上，伸缩臂伸到最长（伸出 400，喷嘴距摆动轴 885 mm）
    "swing_ext": dict(M_TOTAL_CAD=56.90, M_WHEEL=3.50, M_TOOL_FIX=5.83, M_TOOL_MOV=5.39, WHEEL_X=0.212, POLE_T=0.012,
                      FE_FILE="吸附力_极靴12.json", FE_CASE="极靴12气隙",
                      TOOL_FIX_POS=(0.312, -0.039, 0.251), TOOL_FIX_SIZE=(0.20, 0.25, 0.20),
                      TOOL_MOV_POS=(0.764, 0.012, 0.379), TOOL_MOV_SIZE=(0.90, 0.10, 0.10), NOZZLE_POS=(1.235, 0.015, 0.200),
                      F_NOZ=100.0, TOOL_JOINT="hinge", PIVOT=(0.345, 0.0, 0.0), OSC_AMP=1.22, OSC_W=0.6, TOOL_FORCE=100.0, TOOL_KP=3000.0, TOOL_KV=40.0),
}
CFG = dict(CONFIGS["baseline"])


def use_config(name, **over):
    """切换参数配置（可覆盖个别值，例如由 SolidWorks 导出的整机质量）"""
    global M_TOTAL_CAD, M_WHEEL, M_TOOL_FIX, M_HALF_FRAME, M_TOOL_MOV
    CFG.clear(); CFG.update(CONFIGS[name]); CFG.update(over); CFG["name"] = name
    M_TOTAL_CAD, M_WHEEL, M_TOOL_FIX = CFG["M_TOTAL_CAD"], CFG["M_WHEEL"], CFG["M_TOOL_FIX"]
    M_TOOL_MOV = CFG.get("M_TOOL_MOV", 4.44)
    M_HALF_FRAME = (M_TOTAL_CAD - 4 * M_WHEEL - M_EBOX - M_TOOL_FIX - M_TOOL_MOV - M_SENSOR_F) / 2.0

# ---------------- 质量参数（kg，取自 SolidWorks 质量属性 / BOM） ----------------
M_TOTAL_CAD = 54.78
M_WHEEL = 3.05          # 磁轮组：2×极靴 0.855 + 磁环 0.985 + 轮毂/轴/轴承/压盖/螺钉
M_EBOX = 5.87           # 电控箱，重心 (-1,-179,100)
M_TOOL_FIX = 5.25       # 工具安装座 + 快换盘 + 横移模组 + Y 电机，重心约 (600,-48,160)
M_TOOL_MOV = 4.44       # 滑块 + Z 轴 + 腕部 + 喷嘴 + 相机，重心约 (605,70,280)
M_SENSOR_F = 0.65       # 雷达/深度相机及支架（前车架）
M_HALF_FRAME = (M_TOTAL_CAD - 4 * M_WHEEL - M_EBOX - M_TOOL_FIX - M_TOOL_MOV - M_SENSOR_F) / 2.0

R_WHEEL = 0.060
J_ROTOR = 1.3e-4        # 80ZYT 转子惯量 kg·m²（样本量级）
I_GEAR = 80             # NMRV030 速比
ARMATURE = J_ROTOR * I_GEAR ** 2     # 折算到车轮的转动惯量
TAU_RATED = 15.2        # 输出额定扭矩 N·m（0.38 N·m × 80 × η0.5）
TAU_PEAK = 30.0         # 短时 2 倍
SELF_LOCK = 40.0        # 蜗轮静态自锁等效摩擦扭矩（断电保持）
OMEGA_MAX = 37.5 * 2 * np.pi / 60   # 额定输出转速 rad/s


def adhesion_curve(plate=12.0):
    """从有限元扫描结果读取 单轮吸附力 F(气隙)，返回 (gap_m, F_N)"""
    try:
        data = json.load(open(os.path.join(FE_DIR, CFG["FE_FILE"]), encoding="utf-8"))
        pts = sorted({(d["gap_mm"], d["force_N"]) for d in data if d["case"] == CFG["FE_CASE"]})
        g = np.array([p[0] for p in pts]) / 1000.0
        F = np.array([p[1] for p in pts])
        return g, F
    except Exception:
        return np.array([0.5, 1, 2, 3]) / 1000.0, np.array([1400, 1100, 750, 520.0])


def box_inertia(m, sx, sy, sz):
    return m / 12 * np.array([sy ** 2 + sz ** 2, sx ** 2 + sz ** 2, sx ** 2 + sy ** 2])


def build_xml(mu=0.35, weld_seam=False, front_limit_deg=5.0):
    hf = M_HALF_FRAME
    ihf = box_inertia(hf, 0.36, 0.34, 0.12)
    ie = box_inertia(M_EBOX, 0.17, 0.30, 0.14)
    itf = box_inertia(M_TOOL_FIX, *CFG.get("TOOL_FIX_SIZE", (0.66, 0.06, 0.05)))
    tfp = "%.3f %.3f %.3f" % CFG.get("TOOL_FIX_POS", (0.600, -0.048, 0.160))
    tmp = "%.3f %.3f %.3f" % CFG.get("TOOL_MOV_POS", (0.605, 0.070, 0.280))
    nzp = "%.3f %.3f %.3f" % CFG.get("NOZZLE_POS", (0.605, 0.150, 0.220))
    itm = box_inertia(M_TOOL_MOV, *CFG.get("TOOL_MOV_SIZE", (0.10, 0.25, 0.25)))
    if CFG.get("TOOL_JOINT") == "hinge":
        pv = "%.3f %.3f %.3f" % CFG["PIVOT"]
        tool_joint = f'<joint name="y_slide" type="hinge" axis="0 0 1" pos="{pv}" range="-80 80" damping="5"/>'
    else:
        tool_joint = '<joint name="y_slide" type="slide" axis="1 0 0" range="-0.25 0.25" damping="5"/>'
    tf = CFG.get("TOOL_FORCE", 200.0)
    iw = [M_WHEEL * R_WHEEL ** 2 / 4 + M_WHEEL * 0.04 ** 2 / 12] * 2
    iw = [M_WHEEL * R_WHEEL ** 2 / 2, iw[0], iw[1]]

    def wheel(name, x, y):
        sx = 1 if x > 0 else -1
        po = 0.010 + CFG["POLE_T"] / 2; ph = CFG["POLE_T"] / 2
        return f"""
      <body name="{name}" pos="{x} {y} 0.060">
        <joint name="{name}_j" type="hinge" axis="1 0 0" armature="{ARMATURE:.4f}" damping="0.5" frictionloss="0.2"/>
        <inertial pos="0 0 0" mass="{M_WHEEL}" diaginertia="{iw[0]:.5f} {iw[1]:.5f} {iw[2]:.5f}"/>
        <geom name="{name}_d1" type="cylinder" pos="{po} 0 0" euler="0 90 0" size="0.060 {ph}" rgba="0.35 0.37 0.4 1" friction="{mu} 0.005 0.0002"/>
        <geom name="{name}_d2" type="cylinder" pos="{-po} 0 0" euler="0 90 0" size="0.060 {ph}" rgba="0.35 0.37 0.4 1" friction="{mu} 0.005 0.0002"/>
        <geom type="cylinder" euler="0 90 0" size="0.050 0.010" rgba="0.7 0.7 0.72 1" contype="0" conaffinity="0"/>
      </body>"""

    seam = ""
    if weld_seam:
        # 横向对接焊缝：余高 3 mm、宽 16 mm，位于 Y = 0.45 m
        seam = '<geom name="seam" type="box" pos="0 0.45 0.0015" size="1.5 0.008 0.0015" rgba="0.6 0.4 0.2 1" friction="{0} 0.005 0.0002"/>'.format(mu)
    lim = front_limit_deg                       # MJCF 默认角度单位为“度”
    xml = f"""
<mujoco model="sandblast_climber">
  <option timestep="0.0004" gravity="0 -9.81 0" integrator="implicitfast" cone="elliptic" impratio="10" noslip_iterations="30"/>
  <default>
    <geom solref="0.002 1" solimp="0.95 0.99 0.0005" condim="4"/>
  </default>
  <worldbody>
    <light pos="0.3 0 3" dir="0 0 -1"/>
    <geom name="gate" type="plane" size="3 3 0.1" rgba="0.55 0.35 0.25 1" friction="{mu} 0.005 0.0002"/>
    {seam}
    <body name="rear" pos="0 0 0">
      <freejoint name="root"/>
      <inertial pos="0 -0.175 0.085" mass="{hf:.3f}" diaginertia="{ihf[0]:.4f} {ihf[1]:.4f} {ihf[2]:.4f}"/>
      <geom type="box" pos="0 -0.172 0.085" size="0.183 0.168 0.06" rgba="0.15 0.25 0.5 0.6" contype="0" conaffinity="0"/>
      <body name="ebox" pos="0 0 0">
        <inertial pos="-0.001 -0.179 0.100" mass="{M_EBOX}" diaginertia="{ie[0]:.4f} {ie[1]:.4f} {ie[2]:.4f}"/>
      </body>
      <body name="tool_fix" pos="0 0 0">
        <inertial pos="{tfp}" mass="{M_TOOL_FIX}" diaginertia="{itf[0]:.4f} {itf[1]:.4f} {itf[2]:.4f}"/>
        <geom type="box" pos="0.609 -0.050 0.157" size="0.33 0.030 0.0225" rgba="0.75 0.77 0.8 1" contype="0" conaffinity="0"/>
        <body name="tool_mov" pos="0 0 0">
          {tool_joint}
          <inertial pos="{tmp}" mass="{M_TOOL_MOV}" diaginertia="{itm[0]:.4f} {itm[1]:.4f} {itm[2]:.4f}"/>
          <geom type="cylinder" pos="0.605 0.150 0.26" size="0.020 0.04" rgba="0.9 0.45 0.1 1" contype="0" conaffinity="0"/>
          <site name="nozzle" pos="{nzp}"/>
        </body>
      </body>
      <site name="hose" pos="0 -0.060 0.180"/>
      {wheel("w_rr", CFG["WHEEL_X"], -0.150)}
      {wheel("w_rl", -CFG["WHEEL_X"], -0.150)}
      <body name="front" pos="0 0 0.080">
        <joint name="pivot" type="hinge" axis="0 1 0" range="{-lim} {lim}" limited="true" damping="2" solreflimit="0.01 1"/>
        <inertial pos="0 0.175 0.005" mass="{hf + M_SENSOR_F:.3f}" diaginertia="{ihf[0]:.4f} {ihf[1]:.4f} {ihf[2]:.4f}"/>
        <geom type="box" pos="0 0.172 0.005" size="0.183 0.168 0.06" rgba="0.15 0.25 0.5 0.6" contype="0" conaffinity="0"/>
        <body name="front_w" pos="0 0 -0.080">
          {wheel("w_fr", CFG["WHEEL_X"], 0.150)}
          {wheel("w_fl", -CFG["WHEEL_X"], 0.150)}
        </body>
      </body>
    </body>
  </worldbody>
  <actuator>
    <velocity name="m_rr" joint="w_rr_j" kv="4000" forcerange="{-TAU_PEAK} {TAU_PEAK}" forcelimited="true"/>
    <velocity name="m_rl" joint="w_rl_j" kv="4000" forcerange="{-TAU_PEAK} {TAU_PEAK}" forcelimited="true"/>
    <velocity name="m_fr" joint="w_fr_j" kv="4000" forcerange="{-TAU_PEAK} {TAU_PEAK}" forcelimited="true"/>
    <velocity name="m_fl" joint="w_fl_j" kv="4000" forcerange="{-TAU_PEAK} {TAU_PEAK}" forcelimited="true"/>
    <position name="y_axis" joint="y_slide" kp="{CFG.get('TOOL_KP', 20000)}" kv="{CFG.get('TOOL_KV', 400)}" forcerange="{-tf} {tf}" forcelimited="true"/>
  </actuator>
</mujoco>"""
    return xml


WHEELS = ["w_rr", "w_rl", "w_fr", "w_fl"]


class Sim:
    def __init__(self, mu=0.35, rust_gap_mm=1.0, weld_seam=False, adhesion_scale=1.0):
        self.mu = mu
        self.model = mujoco.MjModel.from_xml_string(build_xml(mu=mu, weld_seam=weld_seam))
        self.data = mujoco.MjData(self.model)
        self.g_tab, self.F_tab = adhesion_curve()
        self.rust = rust_gap_mm / 1000.0
        self.scale = adhesion_scale
        m = self.model
        self.bid = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n) for n in WHEELS + ["rear", "tool_mov", "front"]}
        self.jid = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n + "_j") for n in WHEELS}
        self.aid = {n: i for i, n in enumerate(["m_rr", "m_rl", "m_fr", "m_fl", "y_axis"])}
        self.hose_site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "hose")
        self.noz_site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "nozzle")
        self.hose_force = 150.0
        self.nozzle_force = 0.0
        self.motors_on = True
        # 初始姿态：轮面贴住闸门
        mujoco.mj_forward(m, self.data)
        self.mag_log = {n: 0.0 for n in WHEELS}

    def F_of_gap(self, g):
        g_eff = max(g, 0.0) + self.rust
        F = np.interp(g_eff, self.g_tab, self.F_tab, left=self.F_tab[0], right=None)
        if g_eff > self.g_tab[-1]:   # 超出扫描范围：按最后两点指数外推
            k = np.log(self.F_tab[-1] / self.F_tab[-2]) / (self.g_tab[-1] - self.g_tab[-2])
            F = self.F_tab[-1] * np.exp(k * (g_eff - self.g_tab[-1]))
        return F * self.scale

    def apply_loads(self):
        d, m = self.data, self.model
        d.xfrc_applied[:] = 0
        for n in WHEELS:
            b = self.bid[n]
            c = d.xpos[b]; R = d.xmat[b].reshape(3, 3); ax = R[:, 0]
            tot = 0.0
            po = 0.010 + CFG["POLE_T"] / 2
            for s in (po, -po):
                pc = c + ax * s
                gap = pc[2] - R_WHEEL * np.sqrt(max(1 - ax[2] ** 2, 0))
                F = 0.5 * self.F_of_gap(gap)
                tot += F
                f = np.array([0, 0, -F]); pt = np.array([pc[0], pc[1], pc[2] - R_WHEEL])
                d.xfrc_applied[b, :3] += f
                d.xfrc_applied[b, 3:] += np.cross(pt - d.xipos[b], f)
            self.mag_log[n] = tot
        # 脐带缆残余拖拽（沿闸门向下）
        rb = self.bid["rear"]
        hp = d.site_xpos[self.hose_site]; fh = np.array([0, -self.hose_force, 0])
        d.xfrc_applied[rb, :3] += fh; d.xfrc_applied[rb, 3:] += np.cross(hp - d.xipos[rb], fh)
        # 喷砂反冲力（背离闸门 +Z）
        if self.nozzle_force:
            tb = self.bid["tool_mov"]
            npnt = d.site_xpos[self.noz_site]; fn = np.array([0, 0, self.nozzle_force])
            d.xfrc_applied[tb, :3] += fn; d.xfrc_applied[tb, 3:] += np.cross(npnt - d.xipos[tb], fn)

    def set_wheels(self, v_left, v_right):
        """左右侧车轮线速度 m/s（+ 为向上爬）；车轮绕 +X 轴转动时向 -Y 滚，因此取负号"""
        d = self.data
        if not self.motors_on:
            for a in ("m_rr", "m_rl", "m_fr", "m_fl"):
                d.ctrl[self.aid[a]] = 0.0
            return
        d.ctrl[self.aid["m_rr"]] = -v_right / R_WHEEL
        d.ctrl[self.aid["m_fr"]] = -v_right / R_WHEEL
        d.ctrl[self.aid["m_rl"]] = -v_left / R_WHEEL
        d.ctrl[self.aid["m_fl"]] = -v_left / R_WHEEL

    def contact_normals(self):
        """每个车轮的总法向接触力（N）"""
        return {k: v[0] for k, v in self.contact_forces().items()}

    def contact_forces(self):
        """每个车轮的 (法向力, 切向力) N"""
        d, m = self.data, self.model
        out = {n: [0.0, 0.0] for n in WHEELS}
        f6 = np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            for n in WHEELS:
                b = self.bid[n]
                if m.geom_bodyid[c.geom1] == b or m.geom_bodyid[c.geom2] == b:
                    mujoco.mj_contactForce(m, d, i, f6)
                    out[n][0] += abs(f6[0]); out[n][1] += float(np.hypot(f6[1], f6[2]))
        return out

    def step(self, n=1):
        for _ in range(n):
            self.apply_loads()
            if not self.motors_on:
                # 断电：蜗轮自锁，等效为大静摩擦
                self.model.dof_frictionloss[[self.model.jnt_dofadr[self.jid[w]] for w in WHEELS]] = SELF_LOCK
            mujoco.mj_step(self.model, self.data)

    def state(self):
        d = self.data
        rb = self.bid["rear"]
        R = d.xmat[rb].reshape(3, 3)
        yaw = np.degrees(np.arctan2(R[1, 0], R[0, 0]))       # 车体在闸门平面内的转角
        tau = {w: float(d.actuator_force[self.aid["m_" + w[2:]]]) for w in WHEELS}
        om = {w: float(d.qvel[self.model.jnt_dofadr[self.jid[w]]]) for w in WHEELS}
        return dict(t=float(d.time), x=float(d.xpos[rb][0]), y=float(d.xpos[rb][1]), z=float(d.xpos[rb][2]),
                    yaw=float(yaw), pivot=float(np.degrees(d.qpos[self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, 'pivot')]])),
                    vy=float(d.qvel[1]), tau=tau, omega=om, mag=dict(self.mag_log))


use_config("baseline")
