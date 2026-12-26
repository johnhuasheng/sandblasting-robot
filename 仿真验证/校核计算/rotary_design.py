"""
旋转喷头设计计算：
  1) 两个喷嘴的落点半径 R1、R2 → 横向剂量分布尽量平坦，求有效带宽与条带间距；
  2) 产能不变条件下的下行速度；
  3) 转速、离心力、反冲力、悬臂弯矩、主轴轴承寿命。
结果写入 旋转喷头设计.json，图 旋转喷头剂量分布.png
"""
import json, os, sys, io
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8")
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]; plt.rcParams["axes.unicode_minus"] = False
HERE = os.path.dirname(os.path.abspath(__file__))

SIGMA = 35.0           # 单喷嘴喷射斑 σ (mm)，与覆盖仿真一致
R2_MAX = 160.0         # 外侧落点半径上限：回收罩内径 ≤ 2×(R2+2σ) ≈ 460 mm，外倾角 ≤ 25°
H = 220.0              # 喷嘴出口到钢板的距离 (mm)
x = np.arange(-400, 401, 1.0)


def profile(R1, R2, w1=0.5):
    """喷头下行时的横向剂量分布：每个喷嘴落点绕圆周匀速转动，沿行进方向积分后只剩横向分布"""
    th = np.linspace(0, 2 * np.pi, 720, endpoint=False)
    out = np.zeros_like(x)
    for R, w in ((R1, w1), (R2, 1 - w1)):
        xs = R * np.cos(th)
        out += w * np.exp(-(x[:, None] - xs[None, :]) ** 2 / (2 * SIGMA ** 2)).mean(1)
    return out / out.sum()          # 每 mm 横向的剂量份额


def lane_sum(p, pitch):
    """相邻条带按 pitch 叠加后的分布（一个周期内）"""
    s = np.zeros_like(p)
    for k in range(-3, 4):
        s += np.interp(x - k * pitch, x, p, left=0, right=0)
    m = np.abs(x) <= pitch / 2
    return s[m]


best = None
for R1 in np.arange(40, 121, 5):
    for R2 in np.arange(R1 + 30, R2_MAX + 1, 5):
        p = profile(R1, R2)
        for pitch in np.arange(240, 400, 10):
            s = lane_sum(p, pitch)
            flat = s.min() / s.mean()
            # 目标：间距越大越好（换道少），但相邻叠加后最低点 ≥ 平均值 90%
            if flat >= 0.90 and (best is None or pitch > best[2] or (pitch == best[2] and flat > best[3])):
                best = (R1, R2, pitch, flat)
R1, R2, PITCH, FLAT = best
p = profile(R1, R2)
s_one = p / p.max()
# 有效带宽：单条带剂量 ≥ 峰值 10% 的宽度
W10 = float(x[s_one >= 0.10].max() - x[s_one >= 0.10].min())

# 产能：原方案 7→6 mm/s × 400 mm 间距；磨料与压缩空气总量不变 → 速度 × 间距不变
V_OLD, PITCH_OLD = 6.0, 400.0
V_NEW = V_OLD * PITCH_OLD / PITCH

# 喷嘴安装：喷嘴在转盘上的半径 r 与外倾角 α，使落点半径 R = r + H·tanα
r1, r2 = 40.0, 60.0
a1 = np.degrees(np.arctan((R1 - r1) / H)); a2 = np.degrees(np.arctan((R2 - r2) / H))

# 转速：每转前进量 ≤ 喷射斑 σ 的 1/4，保证沿行进方向的剂量均匀
RPM_MIN = 60 * V_NEW / (SIGMA / 4)
RPM = max(60.0, np.ceil(RPM_MIN / 10) * 10)
w = RPM * 2 * np.pi / 60
m_noz = 0.35                          # 单个喷嘴 + 座 (kg)
Fc = m_noz * w ** 2 * (r2 / 1000)     # 外侧喷嘴离心力
# 反冲：原方案单喷嘴 100 N；两喷嘴喉径面积之和不变 → 合力仍约 100 N，沿各自轴线
F1 = F2 = 50.0
Fz = F1 * np.cos(np.radians(a1)) + F2 * np.cos(np.radians(a2))
Fr = abs(F1 * np.sin(np.radians(a1)) - F2 * np.sin(np.radians(a2)))     # 两喷嘴对置，径向分量部分抵消，剩余随转盘旋转
# 悬臂：喷头中心距侧板安装面
HEAD_X = 520.0                        # 回收罩外径 500：中心距车体最外侧（车轮外缘 X=244）≥ 250 + 20 间隙
ARM_NEW = (HEAD_X - 183) / 1000.0
M_head = 3.2 * 9.81 * ARM_NEW         # 自重弯矩（竖直闸门上重力沿 -Y，作用在侧板安装面）
M_reac = Fz * ARM_NEW                 # 反冲弯矩（恒定方向，不交变）
M_rot_amp = Fr * 0.06                 # 旋转径向分量造成的小幅交变（作用在主轴上）
# 原方案：横移 ±225 mm 往复，力臂 0.14~0.59 m
M_old = (100 * 0.14, 100 * 0.59)

# 主轴轴承：一对 6006-2RS（C = 13.2 kN）
# 主轴轴承 6006-2RS（C=13.2 kN）：P = X·Fr + Y·Fa，X=0.56、Y=2.0，喷砂振动冲击系数 fd=2
P_brg = 2.0 * (0.56 * (Fr + Fc) + 2.0 * Fz)
L10h = (13200 / P_brg) ** 3 * 1e6 / (60 * RPM)
# 主轴（Φ30，旋转）在残余径向力下的旋转弯曲应力——轴每转一次应力正负交变一次
d_sh = 0.030
sig_sh = 32 * (Fr * 0.06) / (np.pi * d_sh ** 3) / 1e6

res = dict(
    喷嘴落点半径_mm=[float(R1), float(R2)], 喷嘴安装半径_mm=[r1, r2], 喷嘴外倾角_deg=[round(float(a1), 1), round(float(a2), 1)],
    喷距_mm=H, 喷射斑sigma_mm=SIGMA, 单条带有效宽度_mm=W10, 条带间距_mm=float(PITCH), 叠加后最低剂量与平均之比=round(float(FLAT), 3),
    下行速度_mm_s=round(float(V_NEW), 2), 转速_rpm=float(RPM), 外侧喷嘴离心力_N=round(float(Fc), 1),
    反冲合力_N=round(float(Fz), 1), 反冲旋转径向残余_N=round(float(Fr), 1),
    喷头悬臂_m=ARM_NEW, 自重弯矩_Nm=round(float(M_head), 1), 反冲弯矩_Nm=round(float(M_reac), 1), 旋转交变弯矩幅值_Nm=round(float(M_rot_amp), 2),
    原方案反冲弯矩范围_Nm=list(M_old), 主轴轴承当量载荷_N=round(float(P_brg)), 主轴轴承L10寿命_h=round(float(L10h)),
    主轴旋转弯曲应力_MPa=round(float(sig_sh), 2), 喷头中心X_mm=HEAD_X, 回收罩外径_mm=round(float(2 * (R2 + 2 * SIGMA) + 40)),
)
json.dump(res, open(os.path.join(HERE, "旋转喷头设计.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
for k, v in res.items():
    print(k, v)

fig, axs = plt.subplots(1, 2, figsize=(12, 3.8), dpi=140)
axs[0].plot(x, s_one, c="#e07b2a", lw=2, label=f"旋转喷头（R={R1:.0f}/{R2:.0f} mm）")
axs[0].plot(x, profile(R2, R2) / profile(R2, R2).max(), c="#9aa3ad", ls="--", label="单圈（两喷嘴同半径）")
axs[0].set_xlabel("横向位置 mm"); axs[0].set_ylabel("相对剂量"); axs[0].set_title("单条带横向剂量分布"); axs[0].legend(fontsize=8); axs[0].grid(alpha=0.3)
s = np.zeros_like(p)
for k in range(-3, 4):
    s += np.interp(x - k * PITCH, x, p, left=0, right=0)
axs[1].plot(x, s / s[np.abs(x) <= PITCH / 2].mean(), c="#3a7bd5", lw=2)
for k in range(-1, 2):
    axs[1].plot(x, np.interp(x - k * PITCH, x, p, left=0, right=0) / s[np.abs(x) <= PITCH / 2].mean(), c="#bbb", lw=1)
axs[1].axhline(1, c="k", lw=0.6, ls=":"); axs[1].set_ylim(0, 1.5)
axs[1].set_xlabel("横向位置 mm"); axs[1].set_title(f"条带间距 {PITCH:.0f} mm 叠加后（最低 {FLAT:.0%} 平均值）"); axs[1].grid(alpha=0.3)
fig.tight_layout(); fig.savefig(os.path.join(HERE, "旋转喷头剂量分布.png")); plt.close(fig)
