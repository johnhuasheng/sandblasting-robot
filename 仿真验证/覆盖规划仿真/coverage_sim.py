"""
闸门喷砂—检测—补喷—涂装 全流程覆盖规划仿真
================================================
对应老师要求 4：机器人知道自己在哪、哪里没喷到、喷砂后是否干净、难清除怎么办、人工如何干预。

场景：平面钢闸门迎水面面板 10 m × 8 m（Q235），两侧止水 120 mm、底止水 150 mm 为禁喷区，
      顶部 2 个吊耳为障碍 + 禁喷区，横竖焊缝；锈蚀分布随机生成（普通锈 / 厚锈层 / 点蚀坑 / 极难清除点）。
机器人参数取自 SolidWorks 模型 V1.1 和动力学/工作空间验证结果：
      车体半宽 244、半长 340；接近开关距车体中心 375；喷头横移中位距车体中心 605，摆扫 ±225；
      喷嘴在车体中心前方 150 mm；B 轴俯仰 60° 前伸 381 mm；喷砂车速 7 mm/s，空走 150 mm/s；
      原地转向不可用（动力学仿真结论）→ 条带间用 S 形换道。
作业策略（本仿真的设计结论之一）：
      喷头装在车体【左侧】，喷砂与涂装都自左向右推进——车体始终在已完工区域的右边，车轮不压湿漆；
      每条竖直条带“下行喷砂、上行空走并换道”，检测相机在喷嘴上方（即已喷完的一侧）随喷随检；
      每 5 条带为 1 个分区：喷砂 → 视觉评级 → 自动补喷（≤2 次）→ 换装喷枪 → 涂底漆，保证喷砂到涂装 ≤4 h；
      右侧边带（左装喷头够不到）在最后一个分区换装到右侧喷砂，涂装由人工完成。
定位：两种模式对比
      odo   ：轮式里程计 + IMU（重力航向），只在闸门顶边用接近开关校正 Y
      fused ：里程计 + IMU + Mid-360 激光雷达匹配闸墩/门槽（EKF），绝对误差约 10 mm
用法：python coverage_sim.py [fused|odo|both]
"""
import json, os, sys, time, math
import numpy as np
from scipy import ndimage

HERE = os.path.dirname(os.path.abspath(__file__))

# ======================= 闸门 =======================
GW, GH = 10000.0, 8000.0       # mm
RES = 20.0                      # 物理网格（喷砂剂量、膜厚）
CELL = 50.0                     # 覆盖地图栅格（机器人内部地图）
NX, NY = int(GW / RES), int(GH / RES)
MX, MY = int(GW / CELL), int(GH / CELL)
SEAL_SIDE, SEAL_BOTTOM = 120.0, 150.0
LUGS = [(2500.0, 7625.0, 300.0, 250.0), (7500.0, 7625.0, 300.0, 250.0)]   # 中心 x, y, 宽, 高
LUG_CLEAR = 50.0
WELDS_Y = [2000.0, 4000.0, 6000.0]; WELDS_X = [2500.0, 5000.0, 7500.0]

# ======================= 机器人（来自模型 V1.1） =======================
BODY_HX, BODY_HY = 244.0, 340.0
EDGE_SENSOR_Y, EDGE_MARGIN = 375.0, 30.0
NOZ_DX_MID, OSC_A, NOZ_DY = 605.0, 225.0, 150.0
B_REACH = 381.0
SIGMA = 35.0                    # 喷射斑标准差（喷距 250 mm 时斑径约 80–100 mm）
V_BLAST, V_OSC, V_TRAVEL, V_PAINT = 6.0, 300.0, 150.0, 200.0   # mm/s
LANE_PITCH = 400.0              # 条带间距（带宽 450，搭接 50）
LANES_PER_ZONE = 4             # 每区 4 条带：喷砂+补喷约 2.5 h，留出 4 h 窗口余量
DOSE_NOM = 1.575                # 一遍喷砂给“普通锈”（所需剂量 1.0）的剂量：磨料流量不变、按速度扫描取 6 mm/s 最优（原 7 mm/s → 1.35）
DOSE_RE = 2.0                   # 每次补喷的附加剂量（降速 50% + 缩短喷距 + 交叉角）
MAX_RETRY = 2
END_EFF = 0.8                   # 俯仰斜喷（条带端部）的效率
R_PASS = 0.05                   # 残锈率 ≤5% 判 Sa2.5 合格
CAM_NOISE = 0.012               # 视觉评级残锈率的测量噪声（1σ）
T_SWAP = 600.0                  # 换装工具 10 min
WINDOW = 4 * 3600.0             # 喷砂到涂装的允许间隔
WINDOW_GUARD = 0.5 * 3600.0     # 预计涂装时已超过 (WINDOW − 余量) 的栅格，涂装前先低压扫砂刷新表面
DOSE_BRUSH = 0.3                # 扫砂剂量（只去闪锈，不按除锈质量计）
T_PAINT_LANE_EST = 300.0        # 规划器估算：每条带涂装用时
DFT_NOM = 80.0                  # 底漆名义干膜厚 μm
PAINT_MARK = 0.95               # 地图标“已涂装”的推算膜厚门槛（留出定位误差与栅格分辨率余量）
DFT_TARGET = 1.25 * DFT_NOM     # 喷涂目标膜厚：按 80/20 规则（≤20% 读数低于名义值、无读数低于 80% 名义值）留余量
FAN_FLAT, FAN_RAMP = 150.0, 50.0    # 517 喷嘴扇面：平台 150 + 两侧斜坡 50
PAINT_PASS_PITCH = 100.0       # 每条带 4 遍，正好铺满 400 mm 条带间距

# ======================= 喷头形式：V2.0 旋转喷砂头（默认）/ V1 横移往复（对比） =======================
HEAD_TYPE = os.environ.get("HEAD", "rotary")
ABR_Q = 1.575 * 450.0 * 6.0     # 磨料流量（剂量·mm²/s），两种喷头相同：总喉径面积、耗气量不变
SHROUD_R = 0.0
GUNS = 1
R_EXT = 0.0                     # 喷射落点相对喷头中心的最大外伸（旋转喷头 = 外圈半径）
PAINT_REACH = None
if HEAD_TYPE == "rotary":
    # PSR-440：喷头轴线距车体中心 X 560、Y 0；两喷嘴落点圆半径 100/160，60 r/min；无往复运动
    NOZ_DX_MID, NOZ_DY = 560.0, 0.0
    OSC_A = 207.0               # 单条带半宽（剂量 ≥ 峰值 10%，rotary_design.py）
    ROT_R, RPM = (100.0, 160.0), 60.0
    LANE_PITCH = 330.0          # 叠加后最低剂量为平均值 91%
    V_BLAST = 6.0 * 400.0 / LANE_PITCH   # 磨料总量不变 → 速度 × 间距不变 = 7.27 mm/s
    B_REACH = 380.0             # 条带两端抬罩、B 轴俯仰到 60°：喷嘴落点前伸约 220·tan60° = 380
    END_EFF = 0.6
    LANES_PER_ZONE = 5          # 5 × 330 = 1650 mm，与原 4 × 400 分区宽度相当
    PAINT_PASS_PITCH = 110.0    # 四枪排：4 支喷枪间距 110；两端喷枪用小号喷嘴（流量 50%），与相邻条带的端枪重叠“羽化”接缝
    GUNS = 4
    GUN_W = (0.5, 1.0, 1.0, 0.5)
    T_PAINT_LANE_EST = 120.0
    SHROUD_R = 250.0            # 回收罩半径：顶端不能碰吊耳
    R_EXT = 160.0
    PAINT_REACH = 380.0         # 枪排没有罩，B 轴俯仰到 60°：喷枪落点前伸约 380
if HEAD_TYPE == "swing":
    # PSR-480：摆动轴距车体中心 X 345；摆臂（摆动中心到喷嘴）685 mm（伸出 200），摆动 ±70°，臂平行闸门
    PIV_DX, ARM_L, SWING_MAX = 345.0, 685.0, math.radians(70.0)
    V_LAT = 300.0               # 喷嘴横向（垂直车体行进方向）速度保持恒定 → 横向剂量均匀
    NOZ_DX_MID, NOZ_DY = PIV_DX + ARM_L * (1 + math.cos(SWING_MAX)) / 2, 0.0
    OSC_A = ARM_L * (1 - math.cos(SWING_MAX)) / 2       # 单条带半宽 ≈ 226
    LANE_PITCH = 400.0
    V_BLAST = 6.0
    # 条带两端：车停住，伸缩臂从 685 伸到 885，同时只在上（下）扇区摆动，等效于喷嘴区再向前推进约 211 mm
    ARM_L_MAX = 885.0
    B_REACH = ARM_L_MAX * math.sin(math.acos((NOZ_DX_MID - OSC_A - PIV_DX) / ARM_L_MAX)) - ARM_L * math.sin(SWING_MAX)
    END_EFF = 1.0
    R_EXT = ARM_L * math.sin(SWING_MAX)
    LANES_PER_ZONE = 4
    PAINT_PASS_PITCH = 100.0    # 五枪排：5 支喷枪沿臂向间距 100，端枪 50% 流量羽化接缝
    GUNS = 5
    GUN_W = (0.5, 1.0, 1.0, 1.0, 0.5)
    PAINT_REACH = 400.0         # 涂装时摆臂上下摆，枪排可伸到车体前后约 400 mm
    T_PAINT_LANE_EST = 120.0
if HEAD_TYPE == "dual":
    # 方案 E：左右对称双臂（与 C 方案同一套摆臂伸缩模块，左右各一）。左臂喷砂（臂端 Φ160 小型负压回收罩 + 双喷嘴），
    # 右臂涂装（五枪排），车体从右向左推进、两臂同时作业
    PIV_DX, ARM_L, SWING_MAX = 345.0, 685.0, math.radians(70.0)
    V_LAT = 300.0
    NOZ_DX_MID, NOZ_DY = PIV_DX + ARM_L * (1 + math.cos(SWING_MAX)) / 2, 0.0      # 两臂作业带中心距车体中心 ≈ 761
    OSC_A = ARM_L * (1 - math.cos(SWING_MAX)) / 2                                 # 单条带半宽 ≈ 204
    LANE_PITCH = 2 * NOZ_DX_MID / 4                                                # 左右作业带相距 4 个条带间距 → 喷砂后第 4 趟正好涂到
    V_BLAST = 6.0 * 400.0 / LANE_PITCH                                             # 磨料总量与其他方案相同
    ARM_L_MAX = 885.0
    B_REACH = ARM_L_MAX * math.sin(math.acos((NOZ_DX_MID - OSC_A - PIV_DX) / ARM_L_MAX)) - ARM_L * math.sin(SWING_MAX)
    END_EFF = 1.0
    R_EXT = ARM_L * math.sin(SWING_MAX)
    PAINT_PASS_PITCH = LANE_PITCH / 4                                              # 五枪排：间距 = 条带间距 / 4（≈95），端枪 50% 流量羽化接缝
    GUNS = 5
    GUN_W = (0.5, 1.0, 1.0, 1.0, 0.5)
    PAINT_REACH = 400.0
    T_PAINT_LANE_EST = 120.0
SWINGLIKE = HEAD_TYPE in ("swing", "dual")
SUFFIX = {"rotary": "_旋转罩式", "swing": "_摆臂式", "dual": "_双臂对称式"}.get(HEAD_TYPE, "_往复式")

STATE = dict(未处理=0, 已喷射=1, 合格=2, 待补喷=3, 人工=4, 已涂装=5, 禁喷=9)


class Gate:
    def __init__(self, seed=7):
        rng = np.random.default_rng(seed)
        xs = (np.arange(NX) + 0.5) * RES; ys = (np.arange(NY) + 0.5) * RES
        self.X, self.Y = np.meshgrid(xs, ys)          # 形状 (NY, NX)
        mask = (self.X < SEAL_SIDE) | (self.X > GW - SEAL_SIDE) | (self.Y < SEAL_BOTTOM)
        for (cx, cy, w, h) in LUGS:
            mask |= (np.abs(self.X - cx) < w / 2 + LUG_CLEAR) & (np.abs(self.Y - cy) < h / 2 + LUG_CLEAR)
        self.mask = mask
        # 所需喷砂剂量（=1 为普通锈）：平滑随机场 + 厚锈层斑块 + 点蚀坑簇 + 极难清除点
        base = ndimage.gaussian_filter(rng.standard_normal((NY, NX)), 25)
        base = 0.95 + 0.12 * base / base.std()
        req = np.clip(base, 0.75, 1.15)
        kind = np.zeros((NY, NX), np.int8)
        for _ in range(26):                             # 厚锈层（旧漆鼓包/层状锈）
            cx, cy = rng.uniform(300, GW - 300), rng.uniform(300, GH - 300)
            rx, ry = rng.uniform(150, 450), rng.uniform(100, 350)
            m = ((self.X - cx) / rx) ** 2 + ((self.Y - cy) / ry) ** 2 < 1
            req[m] = np.maximum(req[m], rng.uniform(1.8, 2.6)); kind[m] = 1
        for _ in range(14):                             # 点蚀坑簇
            cx, cy = rng.uniform(300, GW - 300), rng.uniform(300, GH - 300)
            for _ in range(rng.integers(6, 15)):
                px, py = cx + rng.normal(0, 90), cy + rng.normal(0, 90)
                m = (self.X - px) ** 2 + (self.Y - py) ** 2 < rng.uniform(15, 35) ** 2
                req[m] = np.maximum(req[m], rng.uniform(3.2, 4.8)); kind[m] = 2
        for _ in range(5):                              # 极难清除（深坑内锈、焊渣）
            cx, cy = rng.uniform(400, GW - 400), rng.uniform(400, GH - 400)
            m = (self.X - cx) ** 2 + (self.Y - cy) ** 2 < rng.uniform(40, 70) ** 2
            req[m] = rng.uniform(8, 12); kind[m] = 3
        req[mask] = 0
        self.req, self.kind = req, kind
        self.area_total = GW * GH / 1e6
        self.area_mask = mask.sum() * RES ** 2 / 1e6

    def add_mask_rect(self, cx, cy, w, h):
        m = (np.abs(self.X - cx) < w / 2) & (np.abs(self.Y - cy) < h / 2)
        self.mask |= m; self.req[m] = 0
        return m


class Localizer:
    """定位误差 e = 估计位置 − 真实位置（mm）。控制器让“估计位置”跟踪规划路径，于是真实喷嘴位置 = 规划 − e。"""

    def __init__(self, mode, rng):
        self.mode, self.rng = mode, rng
        self.ex, self.ey = 0.0, 0.0
        self.log = []

    def lane_errors(self, n, ds, t0):
        """沿一条下行条带的 n 个时间步（每步走 ds mm）的误差序列"""
        r = self.rng
        if self.mode == "fused":
            # EKF 融合：雷达每 1 s 给 σ≈15 mm 绝对观测 → 误差为平稳过程，σ≈10 mm，相关时间约 5 s
            phi = math.exp(-0.05 / 5.0); s = 10.0 * math.sqrt(1 - phi ** 2)
            ex = np.empty(n); ey = np.empty(n)
            x, y = self.ex, self.ey
            for i in range(n):
                x = phi * x + s * r.standard_normal(); y = phi * y + s * r.standard_normal()
                ex[i] = x; ey[i] = y
            self.ex, self.ey = x, y
        else:
            # 里程计 + IMU：每条带一个航向偏差（重力求航向 σ0.3°）→ 横向漂移随行程线性累积，
            # 行程比例误差 σ0.5%；Y 在顶边接近开关处校正（σ5 mm），X 无绝对参考，误差跨条带累积
            bias = math.radians(r.normal(0, 0.3)); scale = r.normal(0, 0.005)
            s_along = np.arange(n) * ds
            rw = np.cumsum(r.normal(0, 1.0 * math.sqrt(ds / 1000.0), n))
            ex = self.ex + math.sin(bias) * s_along + rw
            ey = r.normal(0, 5) + scale * s_along
            self.ex, self.ey = float(ex[-1]), float(ey[-1])
        self.log.append((t0, float(np.abs(ex).max()), float(np.abs(ey).max())))
        return ex, ey

    def lane_change(self):
        if self.mode == "odo":
            self.ex += self.rng.normal(0, 10.0)      # 换道横移 400 mm 的里程计误差约 2.5%
        # fused：雷达观测使误差保持平稳，无需额外处理

    def now(self):
        if self.mode == "fused":
            return self.rng.normal(0, 10), self.rng.normal(0, 10)
        return self.ex, self.ey


def gauss_kernel(sig, res):
    r = int(math.ceil(3 * sig / res))
    k = np.arange(-r, r + 1) * res
    g = np.exp(-0.5 * (k / sig) ** 2)
    K = np.outer(g, g)
    return K / (K.sum() * res * res)          # 面积积分 = 1（单位 1/mm²）


KERNEL = gauss_kernel(SIGMA, RES)


class Sim:
    def __init__(self, mode="fused", seed=7, events=True):
        self.mode = mode
        self.rng = np.random.default_rng(seed + (0 if mode == "fused" else 100))
        self.g = Gate(seed)
        self.loc = Localizer(mode, self.rng)
        self.dose = np.zeros((NY, NX))
        self.t_blast = np.full((NY, NX), np.nan)
        self.dft = np.zeros((NY, NX))
        self.t_paint = np.full((NY, NX), np.nan)
        self.belief = np.zeros((MY, MX), np.int8)
        self.retry = np.zeros((MY, MX), np.int8)
        self.manual_reason = np.zeros((MY, MX), np.int8)   # 1 难清除 2 够不到 3 右侧边带人工涂装 4 边缘人工补涂
        self.plan_dft = np.zeros((MY, MX))
        self.painted = {}                                   # 各道次中心已涂的流量份额（防止重复涂）                  # 机器人按自己的道次记录（名义位置）推算的膜厚
        self.belief_mask()
        self.t = 0.0
        self.tool = "L"
        self.timeline = []          # (t0, t1, 类别, 说明)
        self.events = []
        self.frames = []
        self.next_frame = 0.0
        self.use_events = events
        self.stats = dict(lanes=0, reblast_patches=0, reblast_area_m2=0.0, operator_events=0, brush_area_m2=0.0)

    # ---------- 工具 ----------
    def belief_mask(self):
        cx = (np.arange(MX) + 0.5) * CELL; cy = (np.arange(MY) + 0.5) * CELL
        CX, CY = np.meshgrid(cx, cy)
        ix = np.clip((CX / RES).astype(int), 0, NX - 1); iy = np.clip((CY / RES).astype(int), 0, NY - 1)
        mm = self.g.mask[iy, ix]
        self.belief[mm] = STATE["禁喷"]
        self.CX, self.CY = CX, CY

    def log(self, t0, t1, cat, note):
        self.timeline.append((t0, t1, cat, note))

    def snap(self, rx, ry, est=None, force=False):
        if force or self.t >= self.next_frame:
            self.frames.append(dict(t=self.t, belief=self.belief.copy(), rx=rx, ry=ry, tool=self.tool,
                                    est=est, err=(self.loc.ex, self.loc.ey)))
            self.next_frame = self.t + 900.0

    def ry_top(self, rx):
        top = GH - EDGE_SENSOR_Y - EDGE_MARGIN
        for (cx, cy, w, h) in LUGS:
            if abs(rx - cx) < BODY_HX + w / 2 + LUG_CLEAR:
                top = min(top, cy - h / 2 - LUG_CLEAR - BODY_HY - 30)
            if SHROUD_R:
                bc = self.band_center(rx)
                if abs(bc - cx) < SHROUD_R + w / 2 + LUG_CLEAR:
                    top = min(top, cy - h / 2 - LUG_CLEAR - SHROUD_R - NOZ_DY - 20)
        return top

    def ry_bot(self):
        return EDGE_SENSOR_Y + EDGE_MARGIN

    def band_center(self, rx, tool=None):
        if getattr(self, "bc_override", None) is not None:
            return self.bc_override
        return rx - NOZ_DX_MID if (tool or self.tool) == "L" else rx + NOZ_DX_MID

    def nozzle_open(self, x, y):
        if x < 0 or x >= GW or y < 0 or y >= GH:
            return False
        return not self.g.mask[int(y / RES), int(x / RES)]

    def deposit(self, xs, ys, amounts):
        """把一串喷射脉冲（真实位置 mm、剂量·mm²）加到剂量场"""
        imp = np.zeros((NY, NX))
        ix = (xs / RES).astype(int); iy = (ys / RES).astype(int)
        ok = (ix >= 0) & (ix < NX) & (iy >= 0) & (iy < NY)
        np.add.at(imp, (iy[ok], ix[ok]), amounts[ok])
        add = ndimage.convolve(imp, KERNEL, mode="constant") * 1.0
        hit = add > 0.05
        self.dose += add
        self.t_blast[hit] = self.t
        return hit

    def r_true(self):
        with np.errstate(divide="ignore", invalid="ignore"):
            ratio = np.where(self.g.req > 0, self.dose / self.g.req, 9.0)
        return np.exp(-math.log(20) * ratio)        # ratio=1 → 5%

    # ---------- 喷砂一条竖直条带（下行） ----------
    def blast_lane(self, rx, a=OSC_A, final=False):
        top, bot = self.ry_top(rx), self.ry_bot()
        bc = self.band_center(rx)
        Q = ABR_Q                                  # 剂量·mm²/s
        dt = 0.02 if (HEAD_TYPE == "rotary" or SWINGLIKE) else 0.05
        L = top - bot
        n = int(L / V_BLAST / dt)
        ds = V_BLAST * dt
        t0 = self.t
        ex, ey = self.loc.lane_errors(n + 1, ds, t0)
        k = np.arange(n + 1)
        tt = k * dt
        ry_plan = top - V_BLAST * tt
        if HEAD_TYPE == "rotary":
            px, py, tx, ty, q_main = self.rot_pattern(bc, ry_plan + NOZ_DY, tt, ex, ey, Q * dt)
        elif SWINGLIKE:
            px, py, tx, ty, q_main = self.swing_pattern(rx, ry_plan, tt, ex, ey, Q * dt)
        else:
            phase = (V_OSC * tt) % (4 * a)
            osc = np.where(phase < 2 * a, -a + phase, 3 * a - phase)
            px = bc + osc; py = ry_plan + NOZ_DY
            tx, ty = px - ex, py - ey                  # 真实喷嘴位置
            q_main = np.full(len(tx), Q * dt)
        # 端部：顶端俯仰前伸、底端俯仰后伸（静止 + 摆扫），斜喷效率 END_EFF
        xs_end, ys_end, q_end = [], [], []
        for (yr, sgn, e0x, e0y) in ((top, 1, ex[0], ey[0]), (bot, -1, ex[-1], ey[-1])):
            ylim = GH if sgn > 0 else SEAL_BOTTOM
            reach = min(B_REACH, abs(ylim - (yr + NOZ_DY)))
            m = int(reach / (ds * END_EFF)) + 1                 # 斜喷效率低 → 扫掠放慢，补足剂量
            tt2 = np.arange(m) * dt
            ycen = yr + NOZ_DY + sgn * ds * END_EFF * np.arange(m)
            if HEAD_TYPE == "rotary":
                xp, yp, xe, ye, qe = self.rot_pattern(bc, ycen, tt2, np.full(m, e0x), np.full(m, e0y), Q * dt * END_EFF)
                xs_end.append(xe); ys_end.append(ye); q_end.append(qe)
            elif SWINGLIKE:
                xp, yp, xe, ye, qe = self.swing_pattern(rx, ycen - NOZ_DY, tt2, np.full(m, e0x), np.full(m, e0y), Q * dt * END_EFF)
                xs_end.append(xe); ys_end.append(ye); q_end.append(qe)
            else:
                ph = (V_OSC * tt2) % (4 * a)
                os2 = np.where(ph < 2 * a, -a + ph, 3 * a - ph)
                xs_end.append(bc + os2 - e0x); ys_end.append(ycen - e0y)
                q_end.append(np.full(m, Q * dt * END_EFF))
        X = np.concatenate([tx] + xs_end); Yv = np.concatenate([ty] + ys_end)
        A = np.concatenate([q_main] + q_end)
        # 喷嘴阀：规划位置落在禁喷区时关闭（机器人按自己的地图判断）
        PX = np.concatenate([px] + [x + (e0x) for x, e0x in zip(xs_end, (ex[0], ex[-1]))])
        PY = np.concatenate([py] + [y + (e0y) for y, e0y in zip(ys_end, (ey[0], ey[-1]))])
        openv = np.array([self.nozzle_open(x, y) for x, y in zip(PX[::5], PY[::5])])
        openv = np.repeat(openv, 5)[:len(PX)]
        A = A * openv
        t_lane = n * dt + (len(xs_end[0]) + len(xs_end[1])) * dt / (2 if (HEAD_TYPE == "rotary" or SWINGLIKE) else 1)
        self.t += t_lane
        self.deposit(X, Yv, A)
        # 机器人内部地图：规划带宽内标“已喷射”，随即由尾随相机评级
        yb0, yb1 = max(SEAL_BOTTOM, bot + NOZ_DY - B_REACH - R_EXT), min(GH, top + NOZ_DY + B_REACH + R_EXT)
        band = (np.abs(self.CX - bc) <= a) & (self.CY >= yb0) & (self.CY <= yb1)
        self.belief[band & (self.belief == STATE["未处理"])] = STATE["已喷射"]
        # 尾随相机评级：本条带内已喷射的栅格；靠近下一条带的搭接区（还会再喷一次）留到下一条带经过时再评
        sgn = -1.0 if self.tool == "L" else 1.0        # 左装喷头向右推进
        nxt = bc + LANE_PITCH * (-sgn) - a - 2 * SIGMA if self.tool == "L" else bc - LANE_PITCH + a + 2 * SIGMA
        defer = (self.CX > nxt) if self.tool == "L" else (self.CX < nxt)
        if getattr(self, "prog_dir", 0) < 0:                 # 方案 E：条带从右往左推进，靠左边下一条带的搭接区推迟评级
            defer = self.CX < bc - LANE_PITCH + a + 2 * SIGMA
        # 评级范围 = 本条带 + 上一条带留下的搭接区（上一条带推迟评级、本条带已喷不到的栅格也在这里一并评掉）
        near = (np.abs(self.CX - bc) <= a + LANE_PITCH) & (self.CY >= yb0) & (self.CY <= yb1)
        sel = near & (self.belief == STATE["已喷射"]) & (final | ~defer)
        # 相机评级：读取真实位置（地图位置 − 当时的定位误差）的残锈率
        ycells = self.CY[sel]; xcells = self.CX[sel]
        idx = np.clip(((top + NOZ_DY - ycells) / ds).astype(int), 0, n)
        if not sel.any():
            self.log(t0, self.t, "喷砂", f"条带 x≈{bc:.0f} mm"); self.stats["lanes"] += 1
            return t_lane
        rt = self.r_true()
        tx_c = xcells - ex[idx]; ty_c = ycells - ey[idx]
        r_meas = self.sample_r(rt, tx_c, ty_c) + self.rng.normal(0, CAM_NOISE, len(tx_c))
        st = np.where(r_meas <= R_PASS, STATE["合格"], STATE["待补喷"])
        self.belief[sel] = st
        self.log(t0, self.t, "喷砂", f"条带 x≈{bc:.0f} mm")
        self.stats["lanes"] += 1
        self.snap(rx, bot, force=False)
        return t_lane

    SW_T = None

    def swing_pattern(self, rx, ry, tt, ex, ey, q):
        """侧向摆臂：喷嘴绕摆动轴画圆弧；角速度按 ω = ω_c / max(|sinφ|, 0.25) 控制，使喷嘴横向速度恒定"""
        if Sim.SW_T is None:
            ph = np.linspace(-SWING_MAX, SWING_MAX, 2001)
            w = (V_LAT / ARM_L) / np.maximum(np.abs(np.sin(ph)), 0.25)
            tc = np.concatenate([[0.0], np.cumsum(np.diff(ph) / (0.5 * (w[1:] + w[:-1])))])
            Sim.SW_T = (np.concatenate([tc, tc[-1] + (tc[-1] - tc[::-1])[1:]]), np.concatenate([ph, ph[::-1][1:]]))
        tcyc, phc = Sim.SW_T
        phi = np.interp(np.mod(tt, tcyc[-1]), tcyc, phc)
        sgn = -1.0 if self.tool == "L" else 1.0
        xs, ys, txs, tys = [], [], [], []
        for off in (-35.0, 35.0):                               # 两只喷嘴沿摆动切向并排，间距 70
            x = rx + sgn * (PIV_DX + ARM_L * np.cos(phi) - off * np.sin(phi))
            y = ry + ARM_L * np.sin(phi) + off * np.cos(phi)
            xs.append(x); ys.append(y); txs.append(x - ex); tys.append(y - ey)
        n = len(tt)
        return np.concatenate(xs), np.concatenate(ys), np.concatenate(txs), np.concatenate(tys), np.full(2 * n, q / 2.0)

    def rot_pattern(self, bcx, ycen, tt, ex, ey, q):
        """旋转喷头：两喷嘴落点绕喷头轴线匀速转动（相位差 180°），每个采样时刻两个落点各得一半磨料"""
        w = 2 * math.pi * RPM / 60.0
        th = w * tt
        xs, ys, txs, tys = [], [], [], []
        for R, ph in zip(ROT_R, (0.0, math.pi)):
            x = bcx + R * np.cos(th + ph); y = ycen + R * np.sin(th + ph)
            xs.append(x); ys.append(y); txs.append(x - ex); tys.append(y - ey)
        n = len(tt)
        return np.concatenate(xs), np.concatenate(ys), np.concatenate(txs), np.concatenate(tys), np.full(2 * n, q / 2.0)

    def sample_r(self, rt, xs, ys):
        """在真实位置取 50×50 mm 窗口内的平均残锈率"""
        out = np.empty(len(xs))
        for i, (x, y) in enumerate(zip(xs, ys)):
            i0, i1 = int((y - 25) / RES), int((y + 25) / RES) + 1
            j0, j1 = int((x - 25) / RES), int((x + 25) / RES) + 1
            i0, j0 = max(i0, 0), max(j0, 0); i1, j1 = min(i1, NY), min(j1, NX)
            w = rt[i0:i1, j0:j1]
            mk = self.g.mask[i0:i1, j0:j1]
            out[i] = w[~mk].mean() if (~mk).any() else 0.0
        return out

    def travel(self, dist, note, change_lane=False):
        t0 = self.t
        self.t += dist / V_TRAVEL
        if change_lane:
            self.loc.lane_change()
        self.log(t0, self.t, "空走/换道", note)

    # ---------- 补喷 ----------
    def reblast(self, zone_x0, zone_x1, rx_ref):
        self.grade_leftover(zone_x0, zone_x1 - 300)
        for rnd in range(MAX_RETRY + 1):
            need = (self.belief == STATE["待补喷"]) & (self.CX >= zone_x0 - 50) & (self.CX <= zone_x1 + 50)
            if not need.any():
                return
            lab, nlab = ndimage.label(need, structure=np.ones((3, 3)))
            t0 = self.t
            for p in range(1, nlab + 1):
                cells = lab == p
                over = cells & (self.retry >= MAX_RETRY)
                if over.any():                              # 已补喷 2 次仍不合格 → 难清除，交人工
                    self.belief[over] = STATE["人工"]; self.manual_reason[over] = 1
                cells &= ~over
                if not cells.any():
                    continue
                # 补喷只覆盖不合格栅格外扩一格（50 mm）。旋转喷头补喷用“定点模式”：转盘停转、
                # 把一个喷嘴转到补喷位置，靠车体慢行 + 转盘小角度来回拨动扫过斑块，只有一个喷嘴有效
                dil = ndimage.binary_dilation(cells, structure=np.ones((3, 3))) & (self.belief != STATE["禁喷"])
                ys, xs = np.nonzero(dil)
                off = np.array([-16.7, 0.0, 16.7])
                GXo, GYo = np.meshgrid(off, off)
                GX = ((xs + 0.5) * CELL)[:, None] + GXo.ravel()[None, :]
                GY = ((ys + 0.5) * CELL)[:, None] + GYo.ravel()[None, :]
                ex, ey = self.loc.now()
                area = dil.sum() * CELL * CELL
                amt = np.full(GX.size, DOSE_RE * CELL * CELL / 9.0)
                openv = np.array([self.nozzle_open(x, y) for x, y in zip(GX.ravel(), GY.ravel())])
                # 小斑块用定点模式（一个喷嘴有效）；宽、高都 ≥ 300 mm 的大斑块转盘照常旋转（两个喷嘴都有效）
                big = (xs.max() - xs.min() + 1) * CELL >= 300 and (ys.max() - ys.min() + 1) * CELL >= 300
                q_eff = ABR_Q / 2.0 if (HEAD_TYPE == "rotary" and not big) else ABR_Q
                self.t += math.hypot(GX.mean() - self.band_center(rx_ref), 2000) / V_TRAVEL \
                    + area * DOSE_RE / q_eff + 20.0
                self.deposit(GX.ravel() - ex, GY.ravel() - ey, amt * openv)
                self.retry[cells] += 1
                self.stats["reblast_patches"] += 1
                self.stats["reblast_area_m2"] += area / 1e6
                # 复检（吹扫 + 拍照）
                rt = self.r_true()
                r_meas = self.sample_r(rt, self.CX[cells] - ex, self.CY[cells] - ey) + self.rng.normal(0, CAM_NOISE, cells.sum())
                self.belief[cells] = np.where(r_meas <= R_PASS, STATE["合格"], STATE["待补喷"])
            self.log(t0, self.t, "补喷", f"第 {rnd + 1} 轮，{nlab} 处")
        left = (self.belief == STATE["待补喷"]) & (self.CX >= zone_x0 - 50) & (self.CX <= zone_x1 + 50)
        self.belief[left] = STATE["人工"]; self.manual_reason[left] = 1          # 三轮后仍未合格 → 难清除，交人工

    def grade_leftover(self, x0, x1):
        """补喷前把本区内仍为“已喷射”（推迟评级后没被下一条带覆盖到）的栅格补拍一次"""
        sel = (self.belief == STATE["已喷射"]) & (self.CX >= x0) & (self.CX <= x1)
        if not sel.any():
            return
        ex, ey = self.loc.now()
        r_meas = self.sample_r(self.r_true(), self.CX[sel] - ex, self.CY[sel] - ey) + self.rng.normal(0, CAM_NOISE, sel.sum())
        self.belief[sel] = np.where(r_meas <= R_PASS, STATE["合格"], STATE["待补喷"])
        self.t += 20.0 + sel.sum() * 0.2

    def refresh(self, x0, x1, n_lanes):
        """涂装窗口管理：机器人记录每个栅格的喷砂时刻，预计涂装时会超过 4 h − 余量的未涂装栅格先低压扫砂"""
        t_eta = self.t + T_SWAP + n_lanes * T_PAINT_LANE_EST
        xs = (np.arange(NX) + 0.5) * RES
        colm = (xs >= x0) & (xs <= x1)
        old = (~np.isnan(self.t_blast)) & np.isnan(self.t_paint) & (t_eta - self.t_blast > WINDOW - WINDOW_GUARD) & colm[None, :] & ~self.g.mask
        if not old.any():
            return
        t0 = self.t
        area = old.sum() * RES * RES
        self.dose[old] += DOSE_BRUSH
        self.t += area / (LANE_PITCH * V_BLAST * 3.0) + 60.0          # 扫砂速度为正常喷砂 3 倍 + 定位
        self.t_blast[old] = self.t
        self.stats["brush_area_m2"] += area / 1e6
        self.log(t0, self.t, "补喷", f"扫砂刷新 {area / 1e6:.2f} m²（防闪锈）")

    # ---------- 涂装（喷枪左装，自左向右） ----------
    FAN = None

    def fan_profile(self):
        x = np.arange(-(FAN_FLAT / 2 + FAN_RAMP), FAN_FLAT / 2 + FAN_RAMP + 1, 2.0)
        p = np.clip((FAN_FLAT / 2 + FAN_RAMP - np.abs(x)) / FAN_RAMP, 0, 1)
        # 归一化：间距 125 mm 叠加后平均膜厚 = 名义值
        return x, p / (p.sum() * 2.0 / PAINT_PASS_PITCH) * DFT_TARGET

    def paint_lane(self, rx, x_limit=None, extra_left=False, extra_right=False):
        fx, fp = self.fan_profile()
        top, bot = self.ry_top(rx), self.ry_bot()
        bc = self.band_center(rx)
        t0 = self.t
        if HEAD_TYPE == "rotary" or SWINGLIKE:
            # 多枪排：一趟同时喷 4 道（间距 110，端枪 50% 流量）；分区第一条带先向左多走一趟，只开上一分区没涂满的喷枪
            offs = [PAINT_PASS_PITCH * (k - (GUNS - 1) / 2) for k in range(GUNS)]
            passes = [[(bc + o, w) for o, w in zip(offs, GUN_W)]]
            if extra_left:
                passes.insert(0, [(bc - LANE_PITCH + o, w) for o, w in zip(offs, GUN_W)])
        else:
            centers = list(bc - 2 * PAINT_PASS_PITCH + PAINT_PASS_PITCH / 2 + PAINT_PASS_PITCH * np.arange(4))
            if extra_left:
                # 补涂上一分区留下的边界带：沿用同一 100 mm 道次网格向左补 2 道，保证全幅道次间距一致
                centers[:0] = [bc - 2 * PAINT_PASS_PITCH + PAINT_PASS_PITCH / 2 - PAINT_PASS_PITCH * k for k in (2, 1)]
            if extra_right:
                # 机器人涂装区右边缘（与人工涂装的右侧边带交接）：沿同一道次网格再向右补 2 道，保证边缘膜厚
                centers += [centers[-1] + PAINT_PASS_PITCH * k for k in (1, 2)]
            passes = [[(c, 1.0)] for c in centers]
        PR = PAINT_REACH or B_REACH
        y0, y1 = max(SEAL_BOTTOM, bot + NOZ_DY - PR), min(GH, top + NOZ_DY + PR)
        if getattr(self, "paint_ytop", None) is not None:
            y0, y1 = SEAL_BOTTOM, self.paint_ytop
        rows = np.arange(int(y0 / RES), int(y1 / RES))
        for ps in passes:
          ps = [(c, w) for c, w in ps if (x_limit is None or c <= x_limit) and self.painted.get(round(c), 0.0) + w <= 1.0001]
          if not ps:
              continue
          n = len(rows)
          ex, ey = self.loc.lane_errors(n, RES, self.t)       # 同一趟的几支喷枪装在同一根枪排上，定位误差相同
          for c, wgun in ps:
            self.painted[round(c)] = self.painted.get(round(c), 0.0) + wgun
            inrow = (self.CY >= y0) & (self.CY <= y1)
            self.plan_dft += wgun * np.interp(self.CX - c, fx, fp, left=0, right=0) * inrow
            for k, iy in enumerate(rows):
                xc = c - ex[k]
                j0, j1 = int((xc + fx[0]) / RES), int((xc + fx[-1]) / RES) + 1
                j0, j1 = max(j0, 0), min(j1, NX)
                if j1 <= j0:
                    continue
                xcells = (np.arange(j0, j1) + 0.5) * RES
                add = wgun * np.interp(xcells - xc, fx, fp, left=0, right=0)
                yrel = (iy + 0.5) * RES
                eff = 1.0                                   # 端部俯仰斜喷时放慢扫掠，膜厚与中段一致
                row_mask = self.g.mask[iy, j0:j1]
                add = add * eff * (~row_mask)
                self.dft[iy, j0:j1] += add
                newly = (add > 1.0) & np.isnan(self.t_paint[iy, j0:j1])
                tp = self.t_paint[iy, j0:j1]; tp[newly] = self.t; self.t_paint[iy, j0:j1] = tp
          self.t += (y1 - y0) / V_PAINT + 2 * PR / V_PAINT * (1 / END_EFF - 1)
        self.t += (y1 - y0) / V_TRAVEL * 0.5 + 30          # 换道
        # 地图只把“推算膜厚 ≥ 0.8 名义值”的合格栅格标为已涂装；边缘过渡带等相邻道次补足，最后仍不足的交人工补涂
        sel = (self.belief == STATE["合格"]) & (self.plan_dft >= PAINT_MARK * DFT_NOM)
        self.belief[sel] = STATE["已涂装"]
        self.log(t0, self.t, "涂装", f"条带 x≈{bc:.0f} mm")
        self.snap(rx, bot)

    def swap(self, to, what):
        t0 = self.t
        self.t += T_SWAP
        self.tool = to
        self.log(t0, self.t, "换装", what)
        self.events.append(dict(t=self.t, 类型="换装", 内容=what))

    # ---------- 人工干预 ----------
    def operator_reblast(self, cx, cy, w, h):
        sel = (np.abs(self.CX - cx) < w / 2) & (np.abs(self.CY - cy) < h / 2) & (self.belief == STATE["合格"])
        self.belief[sel] = STATE["待补喷"]
        self.events.append(dict(t=self.t, 类型="人工干预", 内容=f"操作员在地面站框选 ({cx:.0f}, {cy:.0f}) 处 {w:.0f}×{h:.0f} mm 区域要求重喷（视频中颜色偏暗，相机判了合格）", 栅格=int(sel.sum())))
        self.stats["operator_events"] += 1

    def operator_pick(self, x0, x1):
        rt = self.r_true()
        bad = np.zeros(self.CX.shape)
        jy = np.clip((self.CY / RES).astype(int), 0, NY - 1); jx = np.clip((self.CX / RES).astype(int), 0, NX - 1)
        bad = ((self.belief == STATE["合格"]) & (rt[jy, jx] > R_PASS) & (self.CX >= x0) & (self.CX <= x1)).astype(float)
        sm = ndimage.uniform_filter(bad, size=6)
        i, j = np.unravel_index(np.argmax(sm), sm.shape)
        if sm[i, j] <= 0:
            return 3100.0, 5200.0
        return float(self.CX[i, j]), float(self.CY[i, j])

    def operator_nogo(self, cx, cy, w, h, note):
        m = self.g.add_mask_rect(cx, cy, w, h)
        sel = (np.abs(self.CX - cx) < w / 2) & (np.abs(self.CY - cy) < h / 2)
        self.belief[sel] = STATE["禁喷"]
        self.events.append(dict(t=self.t, 类型="人工干预", 内容=note, 栅格=int(sel.sum())))
        self.stats["operator_events"] += 1

    # ---------- 方案 E：左右对称双臂 ----------
    def run_dual(self):
        rx_min = BODY_HX + EDGE_MARGIN
        D, P, a = NOZ_DX_MID, LANE_PITCH, OSC_A
        self.prog_dir = -1
        rx0 = (GW - SEAL_SIDE + 10 - a) - D                      # 右臂第一条带盖住闸门右边缘
        self.zone_times = []
        self.plan = dict(方案="双臂对称", 条带间距_mm=round(P, 1), 作业带中心距_mm=round(D), 车体起点_mm=round(rx0))
        self.snap(rx0, self.ry_top(rx0), force=True)

        def concurrent(tasks):
            t0 = self.t; ends = []
            for f in tasks:
                self.t = t0; f(); ends.append(self.t)
            self.t = max(ends)

        def blast(rx, side, final=False):
            self.tool = side; self.blast_lane(rx, final=final)

        def paint(rx, side):
            self.tool = side
            c = self.band_center(rx)
            self.grade_leftover(c - a - 60, c + a + 60)
            self.reblast(c - a, c + a + 300, rx)
            self.refresh(c - a - 130, c + a + 130, 1)        # 喷砂后已放置接近 4 h 的格子先低压扫砂去闪锈（范围含端枪扇面外溢 ≈ 100 mm）
            self.tool = side
            self.paint_lane(rx)

        def zone(t0, x0, x1, tb):
            self.zone_times.append(dict(zone=len(self.zone_times) + 1, x0=float(x0), x1=float(x1), t0=t0, t_blast_end=tb, t_end=self.t))

        # A：右边缘起步，两臂都装喷砂头，喷 4 趟
        tz = self.t
        for k in range(4):
            rx = rx0 - k * P
            concurrent([lambda: blast(rx, "R", final=(k == 3)), lambda: blast(rx, "L")])
            self.reblast(rx - D - 100, rx + D + a + 100, rx)        # 左侧搭接区还要被下一条带再喷一次，先不评、不补
            self.travel(self.ry_top(rx) - self.ry_bot(), "上行空走 + S 形换道", change_lane=True)
            if self.use_events and k == 2:
                self.operator_reblast(*self.operator_pick(rx - D - a, rx + D + a), 300, 300)
        zone(tz, rx0 - 3 * P - D - a, GW, self.t)
        # 右臂换装涂装枪排（全程第 1 次换装），退回起点把右臂喷过的 4 条带补涂
        self.swap("R", "右臂换装四枪排（全程第 1 次换装）")
        self.travel(4 * P + 600, "回到起点（压在已喷砂、未涂装的钢板上）")
        tz = self.t
        for k in range(4):
            paint(rx0 - k * P, "R")
        zone(tz, rx0 - 3 * P + D - a, GW, tz)
        # B：稳态——左臂喷新条带，右臂同时涂 4 趟前喷好的条带
        k = 4; left_done = False; tz = self.t; nzone = 0; last_bcR = rx0 - 3 * P + D
        while True:
            rx = rx0 - k * P
            if rx < rx_min:
                break
            cL, cR = rx - D, rx + D
            tasks = []
            if not left_done:
                fin = cL - a <= SEAL_SIDE + 10
                tasks.append(lambda: blast(rx, "L", final=fin))
                left_done = fin
            tasks.append(lambda: paint(rx, "R"))
            if self.use_events and k == 9:
                self.operator_nogo(5400, 3000, 420, 260, "操作员发现面板铭牌，在地面站把 420×260 mm 区域设为禁喷（喷砂前遮蔽）")
            concurrent(tasks)
            self.reblast(cL - 100, cL + a + P + 100, rx)
            last_bcR = cR
            self.travel(self.ry_top(rx) - self.ry_bot(), "上行空走 + S 形换道", change_lane=True)
            nzone += 1
            if nzone % 4 == 0:
                zone(tz, cL - a, cR + a, self.t); tz = self.t
            k += 1
        zone(tz, rx0 - (k - 1) * P - D - a, rx0 - (k - 1) * P + D + a, self.t)
        # C：收尾——左臂也换枪排，两臂向下内收，车从最后一条带底部倒行上去，把车体压过的左边缘带涂完
        self.swap("L", "左臂换装四枪排（全程第 2 次换装）")
        band_r = last_bcR - P / 2
        rx_f = max(rx_min, (SEAL_SIDE + band_r) / 2)
        tz = self.t
        self.refresh(SEAL_SIDE - 50, band_r + 100, 4)
        self.paint_ytop = self.ry_top(rx_f) - BODY_HY - 60    # 车最后停在顶端，车体下面那一块留给人工
        c0 = last_bcR - P
        while c0 + 1.5 * PAINT_PASS_PITCH > SEAL_SIDE:
            self.bc_override = float(c0)
            self.paint_lane(rx_f)
            c0 -= P
        self.bc_override = None; self.paint_ytop = None
        self.plan["收尾倒行涂装带_mm"] = [SEAL_SIDE, round(band_r)]
        zone(tz, SEAL_SIDE, band_r, tz)
        thin = self.belief == STATE["合格"]
        self.belief[thin] = STATE["人工"]; self.manual_reason[thin] = 4
        rest = self.belief == STATE["未处理"]
        self.belief[rest] = STATE["人工"]; self.manual_reason[rest] = 2
        self.snap(rx_f, self.ry_top(rx_f), force=True)
        return self.evaluate()

    # ---------- 全流程 ----------
    def run(self):
        if HEAD_TYPE == "dual":
            return self.run_dual()
        rx_min, rx_max = BODY_HX + EDGE_MARGIN, GW - BODY_HX - EDGE_MARGIN
        a = OSC_A
        # 分区：条带按 400 mm 等间距连续排布（跨分区也搭接 50），每 4 条带为 1 区；
        # 本区涂装停在本区最后一条带右缘左侧 150 mm，留下的边界带随下一区一起涂装——下一区第一条带的搭接喷砂不会打到湿漆
        zones = []
        # 第一条带：往复式带宽边缘剂量足，放在止水座内侧 10 mm；旋转喷头外缘剂量渐降，要让剂量 ≥ 90% 的范围盖到止水座边
        x0 = SEAL_SIDE - 10 if HEAD_TYPE != "rotary" else SEAL_SIDE + 150 - OSC_A
        while True:
            lanes = []
            for j in range(LANES_PER_ZONE):
                bc = x0 + a + LANE_PITCH * j
                if bc + NOZ_DX_MID > rx_max:
                    if lanes and rx_max - lanes[-1] > 100:
                        lanes.append(rx_max)
                    elif not lanes:
                        lanes.append(rx_max)
                    break
                lanes.append(bc + NOZ_DX_MID)
            zones.append(dict(x0=x0, lanes=lanes, x1=lanes[-1] - NOZ_DX_MID + a))
            if lanes[-1] >= rx_max - 1e-6 or len(lanes) < LANES_PER_ZONE:
                break
            x0 = zones[-1]["x1"] - (2 * a - LANE_PITCH)
            if x0 + a + NOZ_DX_MID > rx_max:
                break
        x_done_L = zones[-1]["x1"]
        # 右侧边带：喷头改装右侧，条带中心 = rx + 605（在最后一区涂装前完成，车体压在已喷砂、未涂装的最后一区上）
        lanes_R = []
        bc = x_done_L - 50 + a
        while bc - a < GW - SEAL_SIDE and bc - NOZ_DX_MID <= rx_max:
            lanes_R.append(bc - NOZ_DX_MID); bc += LANE_PITCH
        self.plan = dict(分区数=len(zones), 左装条带=sum(len(z["lanes"]) for z in zones), 右装条带=len(lanes_R),
                         右侧边带_mm=[round(x_done_L), GW - SEAL_SIDE])
        self.snap(zones[0]["lanes"][0], self.ry_top(zones[0]["lanes"][0]), force=True)
        self.zone_times = []
        for zi, z in enumerate(zones):
            zl, z0, z1 = z["lanes"], z["x0"], z["x1"]
            last = (zi == len(zones) - 1)
            # 右侧边带放在倒数第二区喷：最后一区只剩少量左装条带，边界带等待涂装的时间不超过 4 h 窗口
            do_R = bool(lanes_R) and last
            tz0 = self.t
            if self.use_events and zi == 2:
                self.operator_nogo(5400, 3000, 420, 260, "操作员发现面板铭牌，在地面站把 420×260 mm 区域设为禁喷（喷砂前遮蔽）")
            for li, rx in enumerate(zl):
                self.blast_lane(rx, final=(last and li == len(zl) - 1))
                self.travel(self.ry_top(rx) - self.ry_bot(), "上行空走 + S 形换道", change_lane=True)
                self.snap(rx, self.ry_top(rx))
            zr = z1
            if do_R:
                # 此时车体（x≥8670）压在最后一区的未处理钢板上，不碰任何涂层
                self.swap("R", "喷头改装到右侧，喷右侧边带")
                for rx in lanes_R:
                    self.blast_lane(rx, a=a, final=True)
                    self.travel(self.ry_top(rx) - self.ry_bot(), "上行空走 + 换道", change_lane=True)
                zr = GW
                self.swap("L", "喷头改回左侧")
            if self.use_events and zi == 1:
                # 操作员在回传视频里看到一块颜色偏暗、但相机判了合格的区域（仿真中取本区“判合格但真实未达标”最集中的位置）
                self.operator_reblast(*self.operator_pick(z0, zr), 300, 300)
            if last and lanes_R:
                zr = GW
            self.reblast(z0 - 100, zr, zl[-1])
            self.refresh(z0 - 400, zr, len(zl))
            tz_blast = self.t
            self.swap("L", "换装自动无气喷枪（左侧），涂装本分区")
            for li, rx in enumerate(zl):
                lim = None if last else z1 - 150 - (FAN_FLAT / 2 + FAN_RAMP)
                # 每区第一道向左补 2 道（第 1 区为闸门左边缘，过喷落在已遮蔽的止水座上）
                self.paint_lane(rx, x_limit=lim, extra_left=(li == 0),
                                extra_right=(last and li == len(zl) - 1 and bool(lanes_R)))
            if last and lanes_R:
                sel = (self.CX > x_done_L) & (self.belief == STATE["合格"])
                self.belief[sel] = STATE["人工"]; self.manual_reason[sel] = 3
            if last:
                thin = self.belief == STATE["合格"]
                self.belief[thin] = STATE["人工"]; self.manual_reason[thin] = 4
            if not last:
                self.swap("L", "换回喷砂嘴")
            self.zone_times.append(dict(zone=zi + 1, x0=float(z0), x1=float(zr), t0=tz0, t_blast_end=tz_blast, t_end=self.t))
            self.snap(zl[-1], self.ry_top(zl[-1]), force=True)
        # 机器人够不到的区域（吊耳周边、顶端局部）→ 人工
        rest = self.belief == STATE["未处理"]
        self.belief[rest] = STATE["人工"]; self.manual_reason[rest] = 2
        self.snap(zones[-1]["lanes"][-1], self.ry_top(zones[-1]["lanes"][-1]), force=True)
        return self.evaluate()

    # ---------- 结果评估（用真实状态检查机器人地图是否可信） ----------
    def evaluate(self):
        g = self.g
        work = ~g.mask
        rt = self.r_true()
        ok_true = (rt <= R_PASS) & work
        # 把 50 mm 地图状态映射回 20 mm 物理网格
        jx = np.clip(((np.arange(NX) + 0.5) * RES / CELL).astype(int), 0, MX - 1)
        iy = np.clip(((np.arange(NY) + 0.5) * RES / CELL).astype(int), 0, MY - 1)
        B = self.belief[np.ix_(iy, jx)]
        reason = self.manual_reason[np.ix_(iy, jx)]
        robot_ok = np.isin(B, [STATE["合格"], STATE["已涂装"]]) & work
        manual = (B == STATE["人工"]) & work
        blast_ok_robot = (robot_ok | (manual & (reason == 3))) & work        # 机器人喷砂合格（含右侧边带：机器人喷砂、人工涂装）
        a = RES * RES / 1e6
        missed = blast_ok_robot & ~ok_true                    # 机器人以为合格、实际没达标（漏检/漏喷）
        never = work & (self.dose < 0.05) & ~manual           # 完全没喷到且机器人不知道
        painted = (self.dft > 1.0) & work
        win = (self.t_paint - self.t_blast)[painted]
        dft = self.dft[painted & ~manual]
        res = dict(
            模式=self.mode, 总面积_m2=g.area_total, 禁喷区_m2=round(g.area_mask, 2), 作业面积_m2=round(work.sum() * a, 2),
            机器人完成且合格_m2=round((robot_ok & ok_true).sum() * a, 2),
            机器人喷砂合格_m2=round((blast_ok_robot & ok_true).sum() * a, 2),
            喷砂自动化率=round((blast_ok_robot & ok_true).sum() / work.sum(), 4),
            机器人判合格但实际未达标_m2=round(missed.sum() * a, 3),
            完全漏喷且未发现_m2=round(never.sum() * a, 3),
            转人工_m2=round(manual.sum() * a, 2),
            转人工_难清除_m2=round(((reason == 1) & manual).sum() * a, 3),
            转人工_够不到_m2=round(((reason == 2) & manual).sum() * a, 3),
            转人工_右侧边带涂装_m2=round(((reason == 3) & manual).sum() * a, 3),
            转人工_边缘补涂_m2=round(((reason == 4) & manual).sum() * a, 3),
            喷砂加涂装全自动化率=round((robot_ok & ok_true).sum() / work.sum(), 4),
            条带数=self.stats["lanes"], 补喷块数=self.stats["reblast_patches"], 补喷面积_m2=round(self.stats["reblast_area_m2"], 2), 扫砂刷新面积_m2=round(self.stats["brush_area_m2"], 2),
            人工干预次数=self.stats["operator_events"],
            总工时_h=round(self.t / 3600, 2),
            喷砂到涂装最长间隔_h=round(float(np.nanmax(win)) / 3600, 2) if win.size else None,
            超过4h的面积_m2=round(float((win > WINDOW).sum()) * a, 3) if win.size else None,
            干膜厚_平均=round(float(dft.mean()), 1) if dft.size else None,
            干膜厚_最小=round(float(dft.min()), 1) if dft.size else None,
            干膜厚_低于名义值比例=round(float((dft < DFT_NOM).mean()), 4) if dft.size else None,
            干膜厚_低于80pct名义值比例=round(float((dft < 0.8 * DFT_NOM).mean()), 4) if dft.size else None,
            定位误差_最大X_mm=round(max(l[1] for l in self.loc.log), 1),
            定位误差_最大Y_mm=round(max(l[2] for l in self.loc.log), 1),
            规划=self.plan,
        )
        cats = {}
        for t0, t1, c, _ in self.timeline:
            cats[c] = cats.get(c, 0) + (t1 - t0)
        res["工时构成_h"] = {k: round(v / 3600, 2) for k, v in cats.items()}
        names = {v: k for k, v in STATE.items()}
        res["最终地图状态_m2"] = {names[int(v)]: round(float((B == v)[work].sum() * a), 3) for v in np.unique(B[work])}
        low = painted & ~manual & (self.dft < 0.8 * DFT_NOM)
        res["低膜厚位置"] = dict(靠近禁喷区=round(float((low & ndimage.binary_dilation(g.mask, iterations=4)).sum() * a), 3),
                             其他=round(float((low & ~ndimage.binary_dilation(g.mask, iterations=4)).sum() * a), 3))
        res["分区"] = [dict(分区=z["zone"], x范围_mm=[round(z["x0"]), round(z["x1"])], 开始_h=round(z["t0"] / 3600, 2),
                          喷砂结束_h=round(z["t_blast_end"] / 3600, 2), 结束_h=round(z["t_end"] / 3600, 2)) for z in self.zone_times]
        res["事件"] = [{**e, "t": round(e["t"] / 3600, 2)} for e in self.events]
        self.result = res
        self.missed, self.ok_true, self.never = missed, ok_true, never
        return res


def run_mode(mode):
    t0 = time.time()
    s = Sim(mode)
    res = s.run()
    res["计算耗时_s"] = round(time.time() - t0, 1)
    print(json.dumps({k: v for k, v in res.items() if k not in ("分区", "事件", "规划")}, ensure_ascii=False), flush=True)
    np.savez_compressed(os.path.join(HERE, f"result_{mode}{SUFFIX}.npz"), dose=s.dose, req=s.g.req, kind=s.g.kind, mask=s.g.mask,
                        dft=s.dft, t_blast=s.t_blast, t_paint=s.t_paint, belief=s.belief, missed=s.missed, never=s.never,
                        manual_reason=s.manual_reason)
    import pickle
    pickle.dump(dict(frames=s.frames, timeline=s.timeline, events=s.events, loclog=s.loc.log, result=res), open(os.path.join(HERE, f"frames_{mode}{SUFFIX}.pkl"), "wb"))
    json.dump(res, open(os.path.join(HERE, f"覆盖仿真结果_{mode}{SUFFIX}.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=2)
    return s, res


if __name__ == "__main__":
    which = sys.argv[1] if len(sys.argv) > 1 else "both"
    modes = ["fused", "odo"] if which == "both" else [which]
    for m in modes:
        run_mode(m)
