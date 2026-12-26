"""蒙特卡洛：10 扇随机锈蚀闸门 × 两种定位方式，统计覆盖、漏检、膜厚、工时的分布。"""
import json, os, sys, io
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import coverage_sim as cs
sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8")
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]; plt.rcParams["axes.unicode_minus"] = False
HERE = os.path.dirname(os.path.abspath(__file__))
KEYS = ["机器人判合格但实际未达标_m2", "完全漏喷且未发现_m2", "转人工_m2", "转人工_难清除_m2", "补喷面积_m2", "总工时_h",
        "喷砂到涂装最长间隔_h", "超过4h的面积_m2", "干膜厚_平均", "干膜厚_低于名义值比例", "干膜厚_低于80pct名义值比例",
        "定位误差_最大X_mm", "喷砂自动化率", "喷砂加涂装全自动化率"]
SEEDS = list(range(1, 11))
out = {}
for mode in ("fused", "odo"):
    rows = []
    for sd in SEEDS:
        r = cs.Sim(mode, seed=sd).run()
        rows.append({k: float(r[k]) for k in KEYS})
        print(mode, sd, rows[-1]["机器人判合格但实际未达标_m2"], rows[-1]["总工时_h"], flush=True)
    stat = {k: dict(均值=round(float(np.mean([x[k] for x in rows])), 4), 最小=round(float(np.min([x[k] for x in rows])), 4),
                    最大=round(float(np.max([x[k] for x in rows])), 4)) for k in KEYS}
    out[mode] = dict(每次=rows, 统计=stat)
json.dump(out, open(os.path.join(HERE, f"蒙特卡洛结果{cs.SUFFIX}.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)

show = [("机器人判合格但实际未达标_m2", "判合格但实际未达标 m²"), ("干膜厚_低于80pct名义值比例", "膜厚 <80% 名义的测点比例"),
        ("补喷面积_m2", "补喷面积 m²"), ("总工时_h", "总工时 h")]
fig, axs = plt.subplots(1, 4, figsize=(13, 3.4), dpi=140)
for ax, (k, t) in zip(axs, show):
    data = [[x[k] for x in out[m]["每次"]] for m in ("fused", "odo")]
    ax.boxplot(data, widths=0.5)
    for i, d in enumerate(data):
        ax.scatter(np.full(len(d), i + 1) + np.linspace(-0.12, 0.12, len(d)), d, s=10, c=["#3a9a5b", "#c8443b"][i], zorder=3)
    ax.set_xticks([1, 2]); ax.set_xticklabels(["雷达融合", "仅里程计+IMU"]); ax.set_title(t, fontsize=10); ax.grid(alpha=0.3)
fig.suptitle("10 扇随机锈蚀闸门的蒙特卡洛统计", fontsize=11)
fig.tight_layout(); fig.savefig(os.path.join(HERE, f"6_蒙特卡洛统计{cs.SUFFIX}.png")); plt.close(fig)
