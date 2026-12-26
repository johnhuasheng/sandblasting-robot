"""覆盖规划仿真作图：锈蚀分布、最终地图、真实结果核对、膜厚、定位误差、工时甘特图、过程动画"""
import json, os, sys, pickle
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap, BoundaryNorm
from matplotlib.patches import Rectangle, Patch

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]; plt.rcParams["axes.unicode_minus"] = False
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import coverage_sim as cs

EXT = [0, cs.GW / 1000, 0, cs.GH / 1000]
STATE_COLORS = {0: "#9c5a33", 1: "#c9cdd2", 2: "#3e9b5c", 3: "#f2c14e", 4: "#c8443b", 5: "#4f7fc0", 9: "#222222"}
STATE_NAMES = {0: "未处理（锈蚀）", 1: "已喷射待检", 2: "喷砂合格", 3: "待补喷", 4: "转人工", 5: "已涂装", 9: "禁喷/障碍"}
codes = [0, 1, 2, 3, 4, 5, 9]
CMAP = ListedColormap([STATE_COLORS[c] for c in codes])
NORM = BoundaryNorm([-0.5, 0.5, 1.5, 2.5, 3.5, 4.5, 7, 10], CMAP.N)


def gate_deco(ax):
    for (cx, cy, w, h) in cs.LUGS:
        ax.add_patch(Rectangle(((cx - w / 2) / 1000, (cy - h / 2) / 1000), w / 1000, h / 1000, fc="#555", ec="k", lw=0.5))
    for y in cs.WELDS_Y:
        ax.axhline(y / 1000, c="w", lw=0.4, alpha=0.5)
    for x in cs.WELDS_X:
        ax.axvline(x / 1000, c="w", lw=0.4, alpha=0.5)
    ax.set_xlabel("X / m"); ax.set_ylabel("Y / m（向上）"); ax.set_aspect("equal")


def legend_states(ax, which=codes):
    ax.legend(handles=[Patch(fc=STATE_COLORS[c], label=STATE_NAMES[c]) for c in which], loc="upper left", bbox_to_anchor=(1.01, 1), fontsize=8, frameon=False)


def robot_patch(ax, rx, ry, tool, color="w", ls="-"):
    ax.add_patch(Rectangle(((rx - cs.BODY_HX) / 1000, (ry - cs.BODY_HY) / 1000), 2 * cs.BODY_HX / 1000, 2 * cs.BODY_HY / 1000, fc="none", ec=color, lw=1.2, ls=ls))
    bc = rx - cs.NOZ_DX_MID if tool == "L" else rx + cs.NOZ_DX_MID
    ax.plot([rx / 1000, bc / 1000], [(ry + cs.NOZ_DY) / 1000] * 2, c="#ffb000", lw=1.5)
    ax.plot([(bc - cs.OSC_A) / 1000, (bc + cs.OSC_A) / 1000], [(ry + cs.NOZ_DY) / 1000] * 2, c="#ffb000", lw=3)


def main(mode):
    r = np.load(os.path.join(HERE, f"result_{mode}{cs.SUFFIX}.npz"))
    meta = pickle.load(open(os.path.join(HERE, f"frames_{mode}{cs.SUFFIX}.pkl"), "rb"))
    res = meta["result"]
    tag = "雷达融合定位" if mode == "fused" else "仅里程计+IMU"

    # 1 锈蚀分布（所需剂量）
    if mode == "fused":
        fig, ax = plt.subplots(figsize=(9, 6), dpi=140)
        req = np.ma.masked_where(r["mask"], r["req"])
        im = ax.imshow(req, origin="lower", extent=EXT, cmap="YlOrBr", vmin=0.7, vmax=5)
        cb = fig.colorbar(im, ax=ax, shrink=0.8); cb.set_label("达到 Sa2.5 所需喷砂剂量（普通锈 = 1）")
        ys, xs = np.nonzero(r["kind"] == 3)
        ax.scatter((xs + 0.5) * cs.RES / 1000, (ys + 0.5) * cs.RES / 1000, s=1, c="#c8443b", label="极难清除点（深坑内锈/焊渣）")
        gate_deco(ax); ax.legend(loc="lower right", fontsize=8)
        ax.set_title("仿真用闸门面板锈蚀分布（普通锈 / 厚锈层 / 点蚀坑 / 极难清除点）")
        fig.tight_layout(); fig.savefig(os.path.join(HERE, "1_锈蚀分布.png")); plt.close(fig)

    # 2 最终地图 + 真实核对
    fig, axs = plt.subplots(1, 2, figsize=(15, 5.6), dpi=140)
    axs[0].imshow(r["belief"], origin="lower", extent=EXT, cmap=CMAP, norm=NORM, interpolation="nearest")
    gate_deco(axs[0]); legend_states(axs[0])
    axs[0].set_title(f"机器人内部覆盖地图（作业结束，{tag}）")
    rt = np.exp(-np.log(20) * np.where(r["req"] > 0, r["dose"] / np.where(r["req"] > 0, r["req"], 1), 9))
    truth = np.where(r["mask"], 2, np.where(rt <= cs.R_PASS, 1, 0))
    tc = ListedColormap(["#c8443b", "#3e9b5c", "#222222"])
    axs[1].imshow(truth, origin="lower", extent=EXT, cmap=tc, vmin=-0.5, vmax=2.5, interpolation="nearest")
    ys, xs = np.nonzero(r["missed"] | r["never"])
    axs[1].scatter((xs + 0.5) * cs.RES / 1000, (ys + 0.5) * cs.RES / 1000, s=2, c="#ffd400", label="机器人以为合格、实际未达标")
    gate_deco(axs[1])
    axs[1].legend(handles=[Patch(fc="#3e9b5c", label="真实已达 Sa2.5"), Patch(fc="#c8443b", label="真实未达标（多为转人工区）"),
                           Patch(fc="#222", label="禁喷/障碍"), Patch(fc="#ffd400", label="地图与真实不符")], loc="upper left", bbox_to_anchor=(1.01, 1), fontsize=8, frameon=False)
    axs[1].set_title("仿真“上帝视角”：真实除锈结果核对")
    fig.tight_layout(); fig.savefig(os.path.join(HERE, f"2_最终地图_{mode}{cs.SUFFIX}.png")); plt.close(fig)

    # 3 膜厚
    fig, axs = plt.subplots(1, 2, figsize=(14, 5), dpi=140, gridspec_kw=dict(width_ratios=[1.6, 1]))
    jx = np.clip(((np.arange(cs.NX) + 0.5) * cs.RES / cs.CELL).astype(int), 0, cs.MX - 1)
    iy = np.clip(((np.arange(cs.NY) + 0.5) * cs.RES / cs.CELL).astype(int), 0, cs.MY - 1)
    man = r["belief"][np.ix_(iy, jx)] == 4
    d = np.ma.masked_where(r["mask"] | (r["dft"] < 1) | man, r["dft"])
    im = axs[0].imshow(d, origin="lower", extent=EXT, cmap="viridis", vmin=40, vmax=140)
    fig.colorbar(im, ax=axs[0], shrink=0.8, label="干膜厚 μm")
    gate_deco(axs[0]); axs[0].set_title("机器人涂装区底漆干膜厚（转人工区域未计入）")
    vals = r["dft"][(~r["mask"]) & (r["dft"] > 1) & ~man]
    axs[1].hist(vals, bins=60, color="#4f7fc0")
    axs[1].axvline(cs.DFT_NOM, c="k", ls="--"); axs[1].axvline(0.8 * cs.DFT_NOM, c="#c8443b", ls="--")
    axs[1].text(cs.DFT_NOM + 2, axs[1].get_ylim()[1] * 0.9, "名义 80 μm"); axs[1].text(0.8 * cs.DFT_NOM + 2, axs[1].get_ylim()[1] * 0.8, "80% 名义", color="#c8443b")
    axs[1].set_xlabel("干膜厚 μm"); axs[1].set_ylabel("网格数"); axs[1].set_title("膜厚分布（80/20 规则）")
    fig.tight_layout(); fig.savefig(os.path.join(HERE, f"3_膜厚_{mode}{cs.SUFFIX}.png")); plt.close(fig)
    return res, meta


def compare_and_timeline():
    out = {}
    fig, ax = plt.subplots(figsize=(9, 3.8), dpi=140)
    for mode, c in (("fused", "#3e9b5c"), ("odo", "#c8443b")):
        p = os.path.join(HERE, f"frames_{mode}{cs.SUFFIX}.pkl")
        if not os.path.exists(p):
            continue
        meta = pickle.load(open(p, "rb"))
        L = np.array(meta["loclog"])
        ax.plot(L[:, 0] / 3600, L[:, 1], "o-", ms=3, c=c, label=("雷达融合" if mode == "fused" else "仅里程计+IMU") + "：横向 X 最大误差")
        ax.plot(L[:, 0] / 3600, L[:, 2], "s--", ms=2, c=c, alpha=0.5, label=("雷达融合" if mode == "fused" else "仅里程计+IMU") + "：竖向 Y 最大误差")
        out[mode] = meta
    ax.axhline(25, c="k", lw=0.8, ls=":"); ax.text(19.0, 32, "相邻条带搭接宽度的一半（25 mm）", ha="right", fontsize=8)
    ax.set_xlabel("作业时间 h"); ax.set_ylabel("每条带内最大定位误差 mm"); ax.legend(fontsize=8); ax.grid(alpha=0.3)
    ax.set_title("定位误差：为什么要加激光雷达")
    fig.tight_layout(); fig.savefig(os.path.join(HERE, f"4_定位误差对比{cs.SUFFIX}.png")); plt.close(fig)

    meta = out.get("fused")
    if meta:
        cols = {"喷砂": "#e07b2a", "补喷": "#f2c14e", "空走/换道": "#9aa3ad", "换装": "#7b5ea7", "涂装": "#4f7fc0"}
        fig, ax = plt.subplots(figsize=(11, 2.6), dpi=140)
        for t0, t1, c, note in meta["timeline"]:
            ax.barh(0, (t1 - t0) / 3600, left=t0 / 3600, color=cols.get(c, "#ccc"), edgecolor="none")
        for z in meta["result"]["分区"]:
            ax.axvline(z["开始_h"], c="k", lw=0.5); ax.text(z["开始_h"] + 0.05, 0.45, f"区{z['分区']}", fontsize=8)
        ax.set_yticks([]); ax.set_xlabel("作业时间 h"); ax.set_ylim(-0.5, 0.6)
        ax.set_xlim(0, meta["result"]["总工时_h"] * 1.01)
        ax.set_title("一扇闸门迎水面的作业时间线（雷达融合定位）")
        fig.legend(handles=[Patch(fc=v, label=k) for k, v in cols.items()], ncol=5, loc="lower center", fontsize=8, frameon=False)
        fig.tight_layout(rect=(0, 0.12, 1, 1)); fig.savefig(os.path.join(HERE, f"5_作业时间线{cs.SUFFIX}.png")); plt.close(fig)


def animate(mode, max_frames=140):
    from matplotlib.animation import FuncAnimation, PillowWriter
    meta = pickle.load(open(os.path.join(HERE, f"frames_{mode}{cs.SUFFIX}.pkl"), "rb"))
    frames = meta["frames"]
    if len(frames) > max_frames:
        idx = np.linspace(0, len(frames) - 1, max_frames).astype(int); frames = [frames[i] for i in idx]
    fig, ax = plt.subplots(figsize=(8.5, 6), dpi=90)
    im = ax.imshow(frames[0]["belief"], origin="lower", extent=EXT, cmap=CMAP, norm=NORM, interpolation="nearest")
    gate_deco(ax); legend_states(ax)
    title = ax.set_title("作业时间 00.00 h    喷头装在左侧")
    arts = []

    def upd(k):
        f = frames[k]
        im.set_data(f["belief"])
        for a in arts:
            a.remove()
        arts.clear()
        n0 = len(ax.patches); l0 = len(ax.lines)
        robot_patch(ax, f["rx"], f["ry"], f["tool"])
        arts.extend(ax.patches[n0:]); arts.extend(ax.lines[l0:])
        title.set_text(f"作业时间 {f['t'] / 3600:5.2f} h    喷头装在{'左' if f['tool'] == 'L' else '右'}侧")
        return [im, title] + arts

    fig.tight_layout()
    anim = FuncAnimation(fig, upd, frames=len(frames), blit=False)
    anim.save(os.path.join(HERE, f"作业过程动画_{mode}{cs.SUFFIX}.gif"), writer=PillowWriter(fps=8))
    plt.close(fig)


if __name__ == "__main__":
    for m in ("fused", "odo"):
        if os.path.exists(os.path.join(HERE, f"result_{m}{cs.SUFFIX}.npz")):
            main(m)
    compare_and_timeline()
    if "--gif" in sys.argv:
        animate("fused")
