"""方案 E 左臂“角落模式”：阴角（闸门面板 + 垂直面）喷砂的可达性、干涉与剂量计算

截面坐标（摆臂所在竖直平面）：u = 沿臂水平指向垂直面，z = 离闸门面板高度；垂直面在 u = uw。
腕部 B 轴在 (uB, ZB=402)，喷嘴轴线过 B 轴，喷嘴口离 B 轴 202 mm（CAD：WZ 402，喷嘴口 Z 200）。
俯仰角 θ：0 = 垂直喷闸门，90 = 水平喷向垂直面，>90 = 斜向上喷。
"""
import os, json, math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MPoly, Rectangle
from scipy.optimize import linprog
from scipy.stats import norm

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]; plt.rcParams["axes.unicode_minus"] = False
HERE = os.path.dirname(os.path.abspath(__file__))

ZB, LEVER = 402.0, 202.0            # B 轴高度、B 轴到喷嘴口
CUP_R, CUP_TOP, CUP_RIM = 86.0, 136.0, 400.0   # 小罩（含毛刷）半径；罩顶、罩口沿喷嘴轴到 B 轴的距离
SKIRT = 28.0                         # 毛刷长度（可弯）
S_MIN, S_MAX = 150.0, 400.0          # 喷距范围（开放喷砂 Φ5.6 喷嘴）
INC_GOOD, INC_MIN = 45.0, 30.0       # 入射角（射流与被喷表面的夹角）
GAP = 10.0                           # 刚性件与钢板的最小间隙
# 剂量模型（与覆盖仿真一致）：两只喷嘴合计磨料流量 ABR_Q（剂量·mm²/s），喷距 250 时斑点 σ = 35 mm
ABR_Q = 1.575 * 450.0 * 6.0
SIG_ANG = 35.0 / 250.0
DOSE_NOM = 1.575
MAIN_EDGE = CUP_R + 14.0             # 大面摆扫时罩边离垂直面留 14 mm → 喷嘴中心离墙 100 mm


def head_pts(uB, th, lift):
    """随 B 轴转动的零件轮廓采样点：(u, z, 是否毛刷)"""
    d = np.array([math.sin(th), -math.cos(th)]); n = np.array([math.cos(th), math.sin(th)])
    rim = CUP_RIM - lift
    boxes = [(CUP_TOP, rim, -CUP_R, CUP_R),           # 小罩（抬罩时下段套筒上移）
             (102, 130, -20, 20),                     # 喷嘴座块
             (-16, 102, -25, 25)]                     # 摆座竖板
    out = []
    for (a0, a1, l0, l1) in boxes:
        for a in np.linspace(a0, a1, max(2, int((a1 - a0) / 5))):
            for l in (l0, l1):
                p = np.array([uB, ZB]) + a * d + l * n
                out.append((p[0], p[1], a > rim - SKIRT))
        for l in np.linspace(l0, l1, max(2, int((l1 - l0) / 5))):
            for a in (a0, a1):
                p = np.array([uB, ZB]) + a * d + l * n
                out.append((p[0], p[1], a > rim - SKIRT))
    return out


def clear(uB, th, lift, uw, Hw):
    for (u, z, soft) in head_pts(uB, th, lift):
        g = -15.0 if soft else GAP                    # 毛刷允许压弯 15 mm
        if z < g:
            return False
        if u > uw - g and z < Hw + GAP:
            return False
    return uB + 30 < uw - GAP                         # 腕座、B 轴电机（不随 B 转）


def aim(target, th):
    """喷嘴轴线过 B 轴：给定目标点和俯仰角，求 B 轴位置与喷距"""
    ut, zt = target
    c = math.cos(th)
    if abs(c) < 1e-6:
        return None
    s = (ZB - zt) / c
    if s <= 0:
        return None
    return ut - s * math.sin(th), s - LEVER


def reach(Bmax, lift, uw=0.0, Hw=800.0):
    """返回墙面各高度、面板各离墙距离的可行俯仰角范围"""
    res = {"wall": [], "gate": []}
    for kind, pts in (("wall", [(uw, z) for z in np.arange(0, 801, 10)]), ("gate", [(uw - w, 0.0) for w in np.arange(0, 301, 5)])):
        for T in pts:
            ok = []
            for thd in np.arange(0, Bmax + 0.01, 0.25):
                th = math.radians(thd)
                r = aim(T, th)
                if r is None:
                    continue
                uB, so = r
                inc = (thd if thd <= 90 else 180 - thd) if kind == "wall" else 90 - thd
                if not (S_MIN <= so <= S_MAX) or inc < INC_MIN:
                    continue
                if not clear(uB, th, lift, uw, Hw if kind == "wall" else 300.0):
                    continue
                ok.append((thd, so, inc, uw - uB))
            good = [o for o in ok if o[2] >= INC_GOOD]
            res[kind].append(dict(pos=float(T[1] if kind == "wall" else uw - T[0]), n_ok=len(ok), n_good=len(good),
                                  best=min(good, key=lambda o: o[1]) if good else (min(ok, key=lambda o: o[1]) if ok else None)))
    return res


def summarize(r):
    wall_good = [x["pos"] for x in r["wall"] if x["n_good"]]
    wall_any = [x["pos"] for x in r["wall"] if x["n_ok"]]
    gate_good = [x["pos"] for x in r["gate"] if x["n_good"]]
    # 从 0 起连续可喷的最大高度
    def cont(lst, step):
        h = -step
        for v in sorted(lst):
            if abs(v - (h + step)) < 1e-6:
                h = v
            else:
                break
        return h
    return dict(墙面连续可达高度_入射45_mm=cont(wall_good, 10), 墙面连续可达高度_入射30_mm=cont(wall_any, 10),
                面板贴墙可达_mm=min(gate_good) if gate_good else None)


CONFIGS = [("K0 现状：B ±60°，罩不抬", 60, 0.0), ("K1 抬罩 60：B ±60°", 60, 60.0),
           ("K2 B 扩到 ±110°，罩不抬", 110, 0.0), ("K3 B ±110° + 抬罩 60（采用）", 110, 60.0)]
out = {"说明": "方案 E 左臂角落模式校核；墙面高 800 mm 的阴角；喷距 150–400 mm；入射角≥45° 为有效，≥30° 为可喷", "配置": {}}
R = {}
for name, Bm, L in CONFIGS:
    R[name] = reach(Bm, L)
    out["配置"][name] = summarize(R[name])
    print(name, out["配置"][name])


# ---------- 罩口离钢板的最小间隙（毛刷尖）随俯仰角 ----------
def rim_gap(th, lift):
    d = np.array([math.sin(th), -math.cos(th)]); n = np.array([math.cos(th), math.sin(th)])
    rim = CUP_RIM - lift
    return min((np.array([0, ZB]) + rim * d + l * n)[1] for l in (-CUP_R, CUP_R))


gaps = {f"{L:.0f}": [round(rim_gap(math.radians(t), L), 1) for t in range(0, 111, 5)] for L in (0.0, 60.0)}
out["罩口最低点离面板_mm"] = dict(俯仰角=list(range(0, 111, 5)), **{f"抬罩{k}": v for k, v in gaps.items()})

# ---------- 角落专喷：剂量剖面（墙高 Hw=300）与速度优化 ----------
Hw = 300.0
prof = [("gate", w) for w in np.arange(0, 301, 2.0)] + [("wall", z) for z in np.arange(0, Hw + 0.1, 2.0)]


def point_xy(p):
    return (-p[1], 0.0) if p[0] == "gate" else (0.0, p[1])


def pass_dose(th_deg, target):
    """一趟沿角线移动（单位速度 1 mm/s）在剖面上的剂量 = Q · N(ψ) · sinα · η(α) / ρ"""
    th = math.radians(th_deg)
    uB, so = aim(target, th)
    tip = np.array([uB, ZB]) + LEVER * np.array([math.sin(th), -math.cos(th)])
    ax = np.array([math.sin(th), -math.cos(th)])
    dose = []
    for p in prof:
        q = np.array(point_xy(p))
        r = q - tip; rho = np.linalg.norm(r); e = r / rho
        psi = math.atan2(ax[0] * e[1] - ax[1] * e[0], ax @ e)
        nrm = np.array([0.0, 1.0]) if p[0] == "gate" else np.array([-1.0, 0.0])
        sina = max(0.0, -(e @ nrm))
        # 被墙/面板挡住：射向面板的射线若先撞墙（u>0 且 z<Hw）不计
        dose.append(ABR_Q * norm.pdf(psi, 0, SIG_ANG) * sina * sina / rho)
    return np.array(dose), dict(俯仰角=th_deg, 瞄准=[round(float(target[0])), round(float(target[1]))], B轴离墙_mm=round(-uB), 喷距_mm=round(so))


main = np.array([DOSE_NOM * norm.cdf((p[1] - MAIN_EDGE) / 35.0) if p[0] == "gate" else 0.0 for p in prof])
# 候选趟：瞄面板（离墙 w）或墙面（高 z），俯仰角取喷距合格、入射≥45° 且不干涉的；线性规划选总用时最短的组合
CAND = []
for w in (0, 30, 60, 90, 120):
    for th in range(25, 46, 5):
        CAND.append((th, (-float(w), 0.0)))
for z in (0, 40, 80, 120, 160, 200, 240, 280):
    for th in range(45, 111, 5):
        CAND.append((th, (0.0, float(z))))
ok = []
for th, tg in CAND:
    r = aim(tg, math.radians(th))
    if r is None or not (S_MIN <= r[1] <= S_MAX) or not clear(r[0], math.radians(th), 60.0, 0.0, Hw):
        continue
    ok.append((th, tg))
cols = [pass_dose(th, tg)[0] for th, tg in ok]
A0 = np.array(cols).T
need = DOSE_NOM - main
sel = np.array([(p[0] == "gate" and p[1] <= 200) or p[0] == "wall" for p in prof])
lp = linprog(np.ones(len(ok)), A_ub=-A0[sel], b_ub=-need[sel], bounds=[(0, None)] * len(ok))
import itertools
top = [i for i in np.argsort(-lp.x)[:14]]
best = None
for k in (2, 3):
    for sub in itertools.combinations(top, k):
        r = linprog(np.ones(k), A_ub=-A0[sel][:, list(sub)], b_ub=-need[sel], bounds=[(0, None)] * k)
        if r.status == 0 and (best is None or r.fun < best[0] - 1e-9):
            best = (r.fun, sub)
PASSES = [ok[i] for i in best[1]]
PASSES.sort(key=lambda p: (p[1][1], -p[1][0]))
cols, meta = [], []
for th, tg in PASSES:
    d, m = pass_dose(th, tg); cols.append(d); meta.append(m)
A = np.array(cols).T
lp = linprog(np.ones(len(PASSES)), A_ub=-A[sel], b_ub=-need[sel], bounds=[(0, None)] * len(PASSES))
x = lp.x                                                     # 每趟 1/v（s/mm）
out["角落专喷_候选趟数"] = len(ok)
tot = main + A @ x
for m, xi in zip(meta, x):
    m["速度_mm_s"] = round(1.0 / xi, 1) if xi > 1e-9 else None
    m["每米用时_s"] = round(xi * 1000.0, 0)
t_per_m = float(x.sum() * 1000.0)
out["角落专喷"] = dict(墙高_mm=Hw, 各趟=meta, 每米角线用时_s=round(t_per_m), 每米角线用时_min=round(t_per_m / 60, 1),
                     剂量下限_面板=round(float(tot[[p[0] == "gate" for p in prof]].min()), 2),
                     剂量下限_墙面=round(float(tot[[p[0] == "wall" for p in prof]].min()), 2), 剂量要求=DOSE_NOM)
print(out["角落专喷"])

# ---------- 水平角线（底梁、吊耳下沿）：臂朝下（或朝上）摆，伸缩补偿 ----------
# 左臂偏离“正对角线”δ 时伸缩臂长 r = (D − c)/cos δ，B 轴离墙保持 c；射流在墙根的落点 x = D·tan δ（与 c 无关），
# 所以喷嘴沿角线的速度要按落点算（按 B 轴算会快 1.6 倍、剂量只有 60%，三维复核时发现并改正）。
# 回转驱动摆角上限 ±110° → δ ≤ 19°（留 1° 余量）；射流在平面内斜打墙（≤19°），速度再乘 0.9（三维逐格计算复核）。
ARM_MIN, ARM_MAX, DL = 485.0, 885.0, 19.0
cs_ = [m["B轴离墙_mm"] for m in meta]
rows = []
for D in (1000.0, 1100.0, 1200.0):
    rmin, rmax = D - max(cs_), (D - min(cs_)) / math.cos(math.radians(DL))
    rows.append(dict(车体中心离墙_mm=D, 臂长范围_mm=[round(rmin), round(rmax)], 摆角范围_deg=f"90°±{DL:.0f}°（限位 ±110°）",
                     一次停车沿角线覆盖_mm=round(2 * D * math.tan(math.radians(DL))), 臂长够=bool(rmin >= ARM_MIN and rmax <= ARM_MAX)))
out["水平角线"] = rows
out["水平角线速度系数"] = 0.90
print(rows)

# ---------- 罩不抬 / 抬 60 时，水平喷墙（θ=90°）允许的最小喷距 ----------
out["水平喷墙最小喷距_mm"] = {f"抬罩{L:.0f}": round(CUP_RIM - L + GAP - LEVER) for L in (0.0, 60.0)}

json.dump(out, open(os.path.join(HERE, "角落模式.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)

# ---------- 图 1：可达性 ----------
fig, axs = plt.subplots(1, 2, figsize=(11, 4.2))
for name, _, _ in CONFIGS:
    r = R[name]
    hs = [x["pos"] for x in r["wall"]]
    axs[0].plot([x["n_good"] for x in r["wall"]], hs, label=name)
    axs[1].plot([x["pos"] for x in r["gate"]], [x["n_good"] for x in r["gate"]], label=name)
axs[0].set_xlabel("可用俯仰角个数（入射≥45°，0.25° 一档）"); axs[0].set_ylabel("垂直面高度 mm"); axs[0].set_title("垂直面：各高度能用的俯仰角")
axs[1].set_xlabel("面板离墙距离 mm"); axs[1].set_ylabel("可用俯仰角个数"); axs[1].set_title("面板：贴墙区域能用的俯仰角")
for a in axs:
    a.grid(alpha=0.3); a.legend(fontsize=8)
fig.tight_layout(); fig.savefig(os.path.join(HERE, "角落_可达性.png"), dpi=130); plt.close(fig)

# ---------- 图 2：三趟姿态 + 剂量剖面 ----------
fig, axs = plt.subplots(1, 2, figsize=(11.5, 4.6), gridspec_kw=dict(width_ratios=[1.15, 1]))
ax = axs[0]
ax.add_patch(Rectangle((-900, -40), 1000, 40, color="#8a8f96")); ax.add_patch(Rectangle((0, -40), 40, Hw + 40, color="#8a8f96"))
colors = ["#d9480f", "#1971c2", "#2b8a3e", "#ae3ec9", "#e67700", "#0c8599"][:len(PASSES)]
for (th, tg), m, ccol in zip(PASSES, meta, colors):
    t = math.radians(th); uB = -m["B轴离墙_mm"]
    d = np.array([math.sin(t), -math.cos(t)]); n = np.array([math.cos(t), math.sin(t)]); P0 = np.array([uB, ZB])
    rim = CUP_RIM - 60
    poly = [P0 + a * d + l * n for (a, l) in ((CUP_TOP, -CUP_R), (rim, -CUP_R), (rim, CUP_R), (CUP_TOP, CUP_R))]
    ax.add_patch(MPoly(poly, closed=True, fc=ccol, alpha=0.18, ec=ccol))
    tip = P0 + LEVER * d; T = np.array(tg)
    ax.plot([P0[0], T[0]], [P0[1], T[1]], color=ccol, lw=1.2, ls="--")
    ax.plot(*P0, "o", color=ccol); ax.plot(*tip, "v", color=ccol)
    ax.text(tip[0] + 8, tip[1] + 8, f"{th}°", color=ccol, fontsize=9)
ax.plot([-900, -max(m["B轴离墙_mm"] for m in meta) - 30], [ZB, ZB], color="#555", lw=6, alpha=0.4)
ax.text(-880, ZB + 30, "伸缩臂（B 轴高 402）", fontsize=8, color="#444")
ax.set_xlim(-900, 150); ax.set_ylim(-60, 560); ax.set_aspect("equal"); ax.grid(alpha=0.2)
ax.set_xlabel("离垂直面 mm"); ax.set_ylabel("离面板 mm"); ax.set_title(f"角落专喷 {len(PASSES)} 趟姿态（罩下段抬起 60）")
ax = axs[1]
g = [p[0] == "gate" for p in prof]; wl = [not v for v in g]
xg = np.array([-p[1] for p in prof if p[0] == "gate"]); xw = np.array([p[1] for p in prof if p[0] == "wall"])
ax.plot(xg, tot[g], color="k", label="合计")
ax.plot(xg, main[g], color="#868e96", ls=":", label="大面摆扫（罩边离墙 14）")
for j, ccol in enumerate(colors):
    ax.plot(xg, A[g, j] * x[j], color=ccol, lw=0.9)
    ax.plot(xw, A[wl, j] * x[j], color=ccol, lw=0.9, label=f"第 {j + 1} 趟 {PASSES[j][0]}°")
ax.plot(xw, tot[wl], color="k")
ax.axhline(DOSE_NOM, color="r", ls="--", lw=0.8, label="一遍喷砂剂量")
ax.axvline(0, color="#999", lw=0.8)
ax.set_xlabel("← 面板离墙距离 mm  |  垂直面高度 mm →"); ax.set_ylabel("剂量"); ax.set_title(f"剂量剖面：每米角线 {t_per_m / 60:.1f} min")
ax.legend(fontsize=7.5); ax.grid(alpha=0.3); ax.set_xlim(-300, Hw)
fig.tight_layout(); fig.savefig(os.path.join(HERE, "角落_姿态与剂量.png"), dpi=130); plt.close(fig)
print("done")
