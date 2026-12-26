"""磁路仿真结果作图：吸附力-气隙曲线（极靴 10/12 mm 对比）+ 接触截面磁密分布"""
import json, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.tri as mtri

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]; plt.rcParams["axes.unicode_minus"] = False
HERE = os.path.dirname(os.path.abspath(__file__))
base = json.load(open(os.path.join(HERE, "吸附力扫描结果.json"), encoding="utf-8"))
opt = json.load(open(os.path.join(HERE, "吸附力_极靴12.json"), encoding="utf-8"))
g10 = sorted([(d["gap_mm"], d["force_N"]) for d in base + opt if d["case"] == "气隙"])
g12 = sorted([(d["gap_mm"], d["force_N"]) for d in opt if d["case"] == "极靴12气隙"])


def need(mass, S=2.0, mu=0.35, Fh=150, Fr=100):
    return (S * (mass * 9.81 + Fh) / mu + Fr) / 4


fig, ax = plt.subplots(figsize=(8, 4.8), dpi=150)
ax.plot(*zip(*g10), "o-", label="原设计：极靴 10 mm")
ax.plot(*zip(*g12), "s-", label="优化后：极靴 12 mm")
ax.axhline(need(54.78), c="#c8443b", ls="--", lw=1)
ax.text(3.05, need(54.78) + 15, f"防滑安全系数 2 所需单轮吸力 ≈{need(54.78):.0f} N", color="#c8443b", fontsize=8)
ax.axvspan(0.3, 1.0, color="#3e9b5c", alpha=0.08); ax.text(0.35, 450, "喷砂后钢面\n(滚花+浮尘)", fontsize=8, color="#3e9b5c")
ax.axvspan(1.0, 2.5, color="#e07b2a", alpha=0.08); ax.text(1.6, 450, "旧漆/锈层", fontsize=8, color="#e07b2a")
ax.set_xlabel("等效气隙 / mm"); ax.set_ylabel("单轮吸附力 / N"); ax.set_ylim(400, 1700); ax.grid(alpha=0.3); ax.legend()
ax.set_title("永磁吸附轮 三维非线性有限元结果（12 mm Q235 钢板）")
fig.tight_layout(); fig.savefig(os.path.join(HERE, "吸附力曲线.png")); plt.close(fig)

# 截面磁密：取 y≈0 附近单元，按 (x, z) 作散点三角剖分
f = np.load(os.path.join(HERE, "field_g1.0.npz"))
p, t, B, mat = f["p"], f["t"], f["B"], f["mat"]
c = p[t].mean(axis=1)
sel = (c[:, 1] < 0.0025) & (c[:, 2] > -0.090) & (c[:, 2] < -0.020) & (c[:, 0] < 0.060)
x, z = c[sel, 0] * 1000, c[sel, 2] * 1000
Bm = np.linalg.norm(B[sel], axis=1)
tri = mtri.Triangulation(np.concatenate([x, -x]), np.concatenate([z, z]))
fig, ax = plt.subplots(figsize=(8, 4.6), dpi=150)
cs = ax.tricontourf(tri, np.concatenate([Bm, Bm]), levels=np.linspace(0, 2.4, 25), cmap="inferno", extend="max")
fig.colorbar(cs, label="|B| / T")
ax.set_aspect("equal"); ax.set_xlabel("沿轮轴 x / mm"); ax.set_ylabel("z / mm（钢板在下方）")
ax.set_title("接触截面磁密分布（极靴 12 mm，气隙 1 mm；极靴外缘饱和 ≈2.4 T）")
fig.tight_layout(); fig.savefig(os.path.join(HERE, "磁密分布.png")); plt.close(fig)
print("need baseline", round(need(54.78)), "optimized", round(need(53.7)))
