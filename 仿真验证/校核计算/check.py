"""
喷头工作空间、角落可达性、腕部扭矩、关键零件强度校核（解析计算）
几何取自 SolidWorks 模型：腕部中心 W=(605,150,280) 为 Z 轴中位、横移居中时的位置；
横移行程 ±250、Z 行程 ±75（喷嘴口到闸门 145–295 mm）、A/B 轴 ±60°。
"""
import json, os, math
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = {}

# ---------------- 1. 喷头工作空间 ----------------
X_W0, Z_W0 = 605.0, 280.0          # 腕部中心
L_TIP = 60.0                        # 腕部中心到喷嘴口距离（W z=280 → 喷嘴口 z=220）
Y_STROKE, Z_STROKE, ANG = 250.0, 75.0, 60.0
BODY_X = 230.0                      # 车轮外侧面（车身最右）


def tip_and_hit(dx, dz, a_deg):
    """横移 dx、Z 向 dz、A 轴偏摆 a（绕 Y 轴，正值使喷嘴口向 +X 偏）→ 喷嘴口位置与射流落点（闸门 z=0）"""
    a = math.radians(a_deg)
    wx, wz = X_W0 + dx, Z_W0 + dz
    # 喷嘴轴线方向（单位向量，指向闸门）；a>0 射流向 -X 倾斜，a<0 向 +X 倾斜
    dirx, dirz = -math.sin(a), -math.cos(a)
    tx, tz = wx + L_TIP * dirx, wz + L_TIP * dirz
    t = -tz / dirz
    return (tx, tz), (tx + t * dirx, t)


hits = []
for dx in np.linspace(-Y_STROKE, Y_STROKE, 11):
    for dz in (-Z_STROKE, 0, Z_STROKE):
        for a in np.linspace(-ANG, ANG, 13):
            (tx, tz), (hx, dist) = tip_and_hit(dx, dz, a)
            hits.append((dx, dz, a, tx, tz, hx, dist))
hits = np.array(hits)
OUT["射流落点范围_X_mm"] = [float(hits[:, 5].min()), float(hits[:, 5].max())]
OUT["垂直喷射覆盖带_X_mm"] = [X_W0 - Y_STROKE, X_W0 + Y_STROKE]
OUT["喷距范围_mm(0°)"] = [Z_W0 - Z_STROKE - L_TIP, Z_W0 + Z_STROKE - L_TIP]


def corner_reach(web_h=600.0, clearance=20.0):
    """内角：闸门面板(z=0) 与一块竖直梁腹板（x = xw，高度 web_h，向 +z 伸出）相交。
    机器人位于腹板左侧（车身右侧面距腹板 ≥100 mm）。求能否以 ≥30° 入射角打到角线（x=xw, z=0）。"""
    res = []
    for gap_body in (100.0, 200.0, 300.0):
        xw = BODY_X + gap_body
        best = None
        for dx in np.linspace(-Y_STROKE, Y_STROKE, 201):
            for dz in np.linspace(-Z_STROKE, Z_STROKE, 31):
                for a in np.linspace(-ANG, ANG, 121):
                    (tx, tz), (hx, dist) = tip_and_hit(dx, dz, a)
                    if tx > xw - clearance:          # 喷嘴口必须留在腹板左侧
                        continue
                    if abs(hx - xw) > 3.0:          # 落点在角线 ±3 mm
                        continue
                    incid = 90 - abs(a)              # 射流与闸门面夹角
                    if best is None or abs(abs(a) - 45) < abs(abs(best["A_deg"]) - 45):
                        best = dict(body_to_web_mm=gap_body, dx_mm=float(dx), dz_mm=float(dz), A_deg=float(a),
                                    tip_x=float(tx), tip_z=float(tz), standoff_along_jet_mm=float(dist))
        res.append(best or dict(body_to_web_mm=gap_body, reachable=False))
    return res


OUT["侧面内角可达性"] = corner_reach()

# 上/下方横梁形成的内角（B 轴俯仰）：车头接近开关在 Y=+362 处检测到边缘后停车，喷嘴在 Y=150
y_noz, y_stop_margin = 150.0, 362.0
for b in (30, 45, 60):
    reach = y_noz + (Z_W0 - L_TIP) * math.tan(math.radians(b))
    OUT[f"B 轴俯仰 {b}° 射流前伸 mm"] = round(reach - y_noz, 1)
OUT["车头停车点距喷嘴 mm"] = y_stop_margin - y_noz

# ---------------- 2. 腕部扭矩 ----------------
m_wrist = 0.235 + 0.205 + 0.290 + 0.037 + 0.046   # 夹座+喷嘴+喷嘴座+测距+气刀(kg)
r_cg = 0.030                                       # 质心偏离 B 轴（m，取保守值）
F_react = 100.0
hose_moment = 3.0                                  # 1" 喷砂软管弯曲阻力矩（N·m，估计）
T_B = m_wrist * 9.81 * r_cg + F_react * 0.005 + hose_moment   # 反冲力作用线过腕心，偏心取 5 mm
m_A = m_wrist + 0.30 + 0.16                         # A 轴还要带 B 电机和摆臂
T_A = m_A * 9.81 * 0.045 + F_react * 0.005 + hose_moment
OUT["腕部扭矩"] = dict(B轴需求_Nm=round(T_B, 2), A轴需求_Nm=round(T_A, 2), _5840额定_Nm="约 3–5（低转速型号）",
                    结论="满足" if max(T_A, T_B) < 4.0 else "需选更低转速/更大扭矩的 5840 型号或加 1:2 同步带")

# ---------------- 3. 强度校核（原设计 / 优化后对比） ----------------
def strength(F_N, arm_mm, sy_shaft, tauy_shaft, tag):
    F_T = 262.0         # 单轮最大牵引力（转向工况）
    T_W = 30.0          # 电机短时峰值输出扭矩
    s = {}
    M = math.hypot(F_N, F_T) * arm_mm / 1000
    d = 0.020
    sig = M / (math.pi * d ** 3 / 32) / 1e6
    tau = T_W / (math.pi * d ** 3 / 16) / 1e6
    eq = math.sqrt(sig ** 2 + 3 * tau ** 2)
    s["轮轴Φ20(轴承处)"] = dict(弯矩_Nm=round(M, 1), 弯曲应力_MPa=round(sig, 1), 扭转应力_MPa=round(tau, 1),
                             当量应力_MPa=round(eq, 1), 材料屈服_MPa=sy_shaft, 安全系数=round(sy_shaft / eq, 2))
    d2 = 0.014
    tau2 = T_W / (math.pi * d2 ** 3 / 16) / 1e6 * 1.6    # 键槽应力集中 1.6
    s["轮轴Φ14(减速机内,键槽)"] = dict(扭转应力_MPa=round(tau2, 1), 材料剪切屈服_MPa=tauy_shaft, 安全系数=round(tauy_shaft / tau2, 2))
    F_key = 2 * T_W / 0.014
    s["平键5×5×50"] = dict(挤压应力_MPa=round(F_key / (45e-3 * 2.5e-3) / 1e6, 1), 许用_MPa=100)
    s["平键6×6×18(轮毂,铝)"] = dict(挤压应力_MPa=round(2 * T_W / 0.020 / (12e-3 * 3e-3) / 1e6, 1), 许用_MPa="6061-T6 约 120")
    s["6004-2RS 轴承"] = dict(径向载荷_N=round(math.hypot(F_N, F_T) * (arm_mm + 6) / arm_mm), 基本额定静载荷C0_N=5000)
    Mp = 1500 * 0.011
    s["中央铰轴Φ15(40Cr)"] = dict(弯曲应力_MPa=round(Mp / (math.pi * 0.015 ** 3 / 32) / 1e6, 1), 屈服_MPa=785)
    M_seat = math.hypot(100 * 0.60, 95 * 0.40)
    s["工具安装座螺栓4×M6"] = dict(总弯矩_Nm=round(M_seat, 1), 单螺栓拉力_N=round(M_seat / 0.05 / 2), M6_88级保证载荷_N=11600)
    I = 3.0e5 if tag == "原设计" else 2.53e5
    E = 69000.0; L = 660.0
    s["横移模组末端挠度"] = dict(型材惯性矩_mm4=I, 反冲100N_mm=round(100 * L ** 3 / (3 * E * I), 2))
    s["吊环M12"] = dict(冲击载荷_N=round(2.5 * 55 * 9.81), 额定_N=4000)
    return s


OUT["强度校核_原设计"] = strength(1273.0, 33, 170, 100, "原设计")        # 极靴 10 mm，0.5 mm 气隙最大吸力；退火 316L
OUT["强度校核_优化后"] = strength(1563.0, 35, 310, 180, "优化后")        # 极靴 12 mm，最大吸力 1563 N；316 冷拉棒

json.dump(OUT, open(os.path.join(HERE, "校核结果.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=2)

# ---------------- 图：喷头工作空间（XZ 截面） ----------------
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]; plt.rcParams["axes.unicode_minus"] = False
fig, ax = plt.subplots(figsize=(10, 5), dpi=140)
ax.axhline(0, c="#8a5a3c", lw=3); ax.text(-280, -25, "闸门面板", color="#8a5a3c")
ax.add_patch(plt.Rectangle((-230, 0), 460, 147, fc="#24406f", alpha=0.6)); ax.text(-60, 60, "车体", color="w")
def hits_body(tx, tz, hx):
    """射流线是否穿过车体包络（X ≤ 230、Z ≤ 147）"""
    if tz <= 147: return tx <= BODY_X
    if hx >= BODY_X: return False
    z_at = tz * (BODY_X - hx) / (tx - hx) if tx != hx else tz
    return z_at <= 147
for dx, dz, a, tx, tz, hx, dist in hits[::2]:
    if hits_body(tx, tz, hx):
        continue
    ax.plot([tx, hx], [tz, 0], c="#e07b2a", alpha=0.15, lw=0.8)
c = next(r for r in OUT["侧面内角可达性"] if "tip_x" in r)
if "tip_x" in c:
    xw = BODY_X + c["body_to_web_mm"]
    ax.plot([xw, xw], [0, 600], c="k", lw=3); ax.text(xw + 10, 420, f"梁腹板（距车身 {c['body_to_web_mm']:.0f} mm）")
    ax.plot([c["tip_x"], xw], [c["tip_z"], 0], c="r", lw=2, label=f"打内角：A={c['A_deg']:.0f}°")
ax.set_xlim(-300, 1500); ax.set_ylim(-40, 650); ax.set_aspect("equal")
ax.set_xlabel("X / mm（车体右侧为工具侧）"); ax.set_ylabel("Z / mm（离闸门）"); ax.legend(loc="upper right")
ax.set_title("喷头射流可达范围（XZ 截面；橙色为横移/喷距/偏摆组合的射流线）")
fig.tight_layout(); fig.savefig(os.path.join(HERE, "喷头工作空间.png"))
print(json.dumps(OUT, ensure_ascii=False, indent=1))
