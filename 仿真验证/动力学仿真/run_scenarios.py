"""
动力学仿真工况：
  S1 断电静止保持（蜗轮自锁 + 磁吸），含软管拖拽 150 N、喷砂反冲 100 N
  S2 竖直爬升 0.2 m/s → 喷砂作业（7 mm/s + 横移摆扫 ±150 mm@0.3 m/s + 反冲 100 N）→ 下行 0.2 m/s
  S3 竖直闸门上原地差速转向 90°
  S4 越过 3 mm 横向焊缝（检验中央铰接四轮贴合）
  S5 极限工况扫描：摩擦系数 μ、锈层气隙
输出：结果.json + 曲线图 PNG
"""
import json, os, sys
import numpy as np
import mujoco
import robot_model as rm

HERE = os.path.dirname(os.path.abspath(__file__))
dt_log = 0.01


def motors_off(sim):
    m = sim.model
    for a in ("m_rr", "m_rl", "m_fr", "m_fl"):
        i = sim.aid[a]
        m.actuator_gainprm[i, 0] = 0.0
        m.actuator_biasprm[i, 2] = 0.0
    sim.motors_on = False


def settle(sim, t=1.0):
    sim.set_wheels(0, 0)
    sim.step(int(t / sim.model.opt.timestep))


def record(sim, T, ctrl, logs):
    n = int(round(dt_log / sim.model.opt.timestep))
    steps = int(T / dt_log)
    for _ in range(steps):
        ctrl(sim, sim.data.time)
        sim.step(n)
        s = sim.state()
        cf = sim.contact_forces()
        s["N"] = {w: cf[w][0] for w in cf}
        tot_n = sum(v[0] for v in cf.values()); tot_t = sum(v[1] for v in cf.values())
        s["fric_util"] = tot_t / (sim.mu * tot_n) if tot_n > 1 else 1.0
        logs.append(s)


SMOOTH = 10   # 0.1 s 滑动平均（10 个记录点）：去掉接触求解器的数值抖动，与驱动器电流环/掉轮检测的响应时间相当


def smooth(a, n=SMOOTH):
    a = np.asarray(a, float)
    if len(a) < n:
        return a
    k = np.ones(n) / n
    pad = np.pad(a, ((n // 2, n - 1 - n // 2),) + ((0, 0),) * (a.ndim - 1), mode="edge")
    if a.ndim == 1:
        return np.convolve(pad, k, mode="valid")
    return np.stack([np.convolve(pad[:, j], k, mode="valid") for j in range(a.shape[1])], axis=1)


def summarize(logs, t0, t1, v_cmd=None):
    L = [s for s in logs if t0 <= s["t"] <= t1]
    tau = np.abs(smooth(np.array([[s["tau"][w] for w in rm.WHEELS] for s in L])))
    N = smooth(np.array([[s["N"][w] for w in rm.WHEELS] for s in L]))
    om = np.array([[s["omega"][w] for w in rm.WHEELS] for s in L])
    vy = np.array([s["vy"] for s in L])
    out = dict(t0=t0, t1=t1, tau_max=float(tau.max()), tau_rms=float(np.sqrt((tau ** 2).mean())),
               tau_mean_per_wheel=[float(x) for x in tau.mean(axis=0)],
               N_min=float(N.min()), N_mean_per_wheel=[float(x) for x in N.mean(axis=0)],
               y_travel=float(L[-1]["y"] - L[0]["y"]), yaw_change=float(L[-1]["yaw"] - L[0]["yaw"]),
               x_drift=float(L[-1]["x"] - L[0]["x"]), z_max=float(max(s["z"] for s in L)),
               pivot_range=[float(min(s["pivot"] for s in L)), float(max(s["pivot"] for s in L))],
               fric_util_max=float(smooth([s["fric_util"] for s in L]).max()), fric_util_mean=float(np.mean([s["fric_util"] for s in L])),
               tau_rms_per_wheel=[float(x) for x in np.sqrt((tau ** 2).mean(axis=0))])
    if v_cmd:
        v_wheel = -om.mean(axis=1) * rm.R_WHEEL
        out["slip_ratio_mean"] = float(np.mean(np.abs(v_wheel - vy)) / abs(v_cmd))
        out["v_actual_mean"] = float(vy.mean())
    return out


def S1():
    sim = rm.Sim(mu=0.35, rust_gap_mm=1.0)
    settle(sim, 0.5)
    motors_off(sim)
    sim.nozzle_force = rm.CFG.get("F_NOZ", 100.0)
    logs = []
    y0 = sim.state()["y"]
    record(sim, 5.0, lambda s, t: s.set_wheels(0, 0), logs)
    return dict(name="S1 断电静止保持", slip_mm=1000 * (logs[-1]["y"] - y0), **summarize(logs, logs[0]["t"], logs[-1]["t"])), logs


def S2():
    sim = rm.Sim(mu=0.35, rust_gap_mm=1.0)
    settle(sim, 0.5)
    logs = []
    t_start = sim.data.time
    phases = {}

    def ramp(tt, t0, t1, v0, v1):          # 速度切换按 0.5 s 线性斜坡（实际控制器的加减速）
        u = np.clip((tt - t0) / (t1 - t0), 0, 1)
        return v0 + (v1 - v0) * u

    def ctrl(s, t):
        tt = t - t_start
        if tt < 4.0:                       # 空走爬升 0.2 m/s
            v = ramp(tt, 0.0, 0.5, 0.0, 0.2); s.nozzle_force = 0.0
            s.data.ctrl[s.aid["y_axis"]] = 0.0
        elif tt < 14.0:                    # 喷砂作业：7 mm/s + 横移摆扫 + 反冲 100 N
            v = ramp(tt, 4.0, 4.5, 0.2, 0.007); s.nozzle_force = rm.CFG.get("F_NOZ", 100.0) if tt > 4.5 else 0.0
            s.data.ctrl[s.aid["y_axis"]] = rm.CFG.get("OSC", 1.0) * rm.CFG.get("OSC_AMP", 0.15) * np.sin(rm.CFG.get("OSC_W", 2.0) * (tt - 4.5)) if tt > 4.5 else 0.0
        elif tt < 18.0:                    # 下行
            v = ramp(tt, 14.0, 14.5, 0.007, -0.2); s.nozzle_force = 0.0
            s.data.ctrl[s.aid["y_axis"]] = 0.0
        else:
            v = ramp(tt, 18.0, 18.5, -0.2, 0.0)
        s.set_wheels(v, v)

    record(sim, 19.0, ctrl, logs)
    up = summarize(logs, t_start + 1.0, t_start + 4.0, 0.2)
    work = summarize(logs, t_start + 5.0, t_start + 14.0, 0.007)
    down = summarize(logs, t_start + 15.0, t_start + 18.0, -0.2)
    return dict(name="S2 爬升-作业-下行", climb=up, blasting=work, descend=down), logs


def lane_change(mu=0.35, shift=0.40, v=0.10, length=2.4, rust=1.0, name="S3a 换道（S 形，横移 400 mm）"):
    """沿竖直方向以 v 前进，同时用航向闭环完成横向 shift 的平滑换道（条带作业换道的真实动作）"""
    sim = rm.Sim(mu=mu, rust_gap_mm=rust)
    settle(sim, 0.5)
    logs = []
    t0 = sim.data.time
    st0 = sim.state()

    sgn = 1.0 if v > 0 else -1.0

    def x_ref(y):                       # 余弦平滑过渡（沿行驶方向的路程 u）
        u = np.clip(sgn * (y - st0["y"]) / length, 0, 1)
        return st0["x"] + shift * (1 - np.cos(np.pi * u)) / 2, sgn * shift * np.pi / (2 * length) * np.sin(np.pi * u)

    def ctrl(s, t):
        st = s.state()
        xr, dxdy = x_ref(st["y"])
        psi_cmd = -np.degrees(np.arctan(dxdy)) + sgn * 15.0 * (st["x"] - xr)   # 航向 + 横向误差修正（度）；偏航为正 = 车头偏左
        e = np.radians(psi_cmd - st["yaw"])
        dv = np.clip(1.5 * e * 0.42 / 2, -0.012, 0.012)
        k = min(1, (t - t0) / 0.5)
        s.set_wheels(k * v - dv, k * v + dv)
    record(sim, length / abs(v) + 2.0, ctrl, logs)
    r = summarize(logs, t0 + 0.5, logs[-1]["t"], v)
    r["x_shift_achieved_mm"] = 1000 * (logs[-1]["x"] - st0["x"])
    r["yaw_max_deg"] = float(max(abs(s["yaw"]) for s in logs))
    return dict(name=name, mu=mu, **r), logs


def S3a():
    return lane_change()


def S3b():
    return lane_change(mu=0.35, v=-0.10, name="S3b 换道（下行时横移 400 mm）")


def S3c():
    return spin(mu=0.5, name="S3c 原地转向（滚花轮缘 μ=0.5）")


def spin(mu=0.35, name="S3 原地转向（μ=0.35）"):
    sim = rm.Sim(mu=mu, rust_gap_mm=1.0)
    settle(sim, 0.5)
    logs = []
    t0 = sim.data.time
    v = 0.05

    def ctrl(s, t):
        tt = t - t0
        k = min(1.0, tt / 0.5)
        s.set_wheels(-v * k, v * k)
    record(sim, 9.0, ctrl, logs)
    return dict(name=name, mu=mu, **summarize(logs, t0 + 0.5, t0 + 9.0)), logs


def S3():
    return spin()


def S4():
    sim = rm.Sim(mu=0.35, rust_gap_mm=1.0, weld_seam=True)
    settle(sim, 0.5)
    logs = []
    t0 = sim.data.time
    record(sim, 7.5, lambda s, t: s.set_wheels(0.1 * min(1, (t - t0) / 0.5), 0.1 * min(1, (t - t0) / 0.5)), logs)
    r = summarize(logs, t0 + 0.5, t0 + 7.5, 0.1)
    return dict(name="S4 越过 3 mm 焊缝", **r), logs


def S5():
    rows = []
    for mu in (0.35, 0.30, 0.25, 0.20, 0.15):
        for rust in (1.0, 2.0, 3.0):
            sim = rm.Sim(mu=mu, rust_gap_mm=rust)
            settle(sim, 0.5)
            logs = []
            t0 = sim.data.time

            def ctrl(s, t):
                s.nozzle_force = 100.0
                s.set_wheels(0.2 * min(1, (t - t0) / 0.5), 0.2 * min(1, (t - t0) / 0.5))
            record(sim, 3.0, ctrl, logs)
            r = summarize(logs, t0 + 1.0, t0 + 3.0, 0.2)
            ok = r["slip_ratio_mean"] < 0.05 and r["z_max"] < 0.003 and r["v_actual_mean"] > 0.18
            rows.append(dict(mu=mu, rust_gap_mm=rust, v_actual=r["v_actual_mean"], slip_ratio=r["slip_ratio_mean"],
                             tau_max=r["tau_max"], z_lift_max_mm=1000 * r["z_max"], N_min=r["N_min"], ok=bool(ok)))
            print(json.dumps(rows[-1], ensure_ascii=False), flush=True)
    return dict(name="S5 极限工况扫描", table=rows)


def plot(all_logs):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]; plt.rcParams["axes.unicode_minus"] = False
    for key, logs in all_logs.items():
        t = np.array([s["t"] for s in logs]); t -= t[0]
        fig, ax = plt.subplots(4, 1, figsize=(9, 9), sharex=True, dpi=130)
        ax[0].plot(t, [1000 * s["y"] for s in logs]); ax[0].set_ylabel("Y 位移 mm")
        for w, lab in zip(rm.WHEELS, ["右后", "左后", "右前", "左前"]):
            ax[1].plot(t, smooth([s["tau"][w] for s in logs]), label=lab)
            ax[2].plot(t, smooth([s["N"][w] for s in logs]), label=lab)
        ax[1].axhline(rm.TAU_RATED, ls="--", c="k", lw=0.8); ax[1].axhline(-rm.TAU_RATED, ls="--", c="k", lw=0.8)
        ax[1].set_ylabel("车轮扭矩 N·m\n(0.1 s 平均)"); ax[1].legend(ncol=4, fontsize=8)
        ax[2].set_ylabel("法向接触力 N\n(0.1 s 平均)")
        ax[3].plot(t, [s["yaw"] for s in logs], label="车体转角°"); ax[3].plot(t, [s["pivot"] for s in logs], label="中央铰摆角°")
        ax[3].plot(t, [1000 * s["z"] for s in logs], label="车体离墙 mm"); ax[3].legend(fontsize=8); ax[3].set_xlabel("时间 s")
        fig.suptitle(key + "（" + rm.CFG["name"] + "）"); fig.tight_layout()
        fig.savefig(os.path.join(HERE, rm.CFG["name"] + "_" + key.split()[0] + ".png")); plt.close(fig)


if __name__ == "__main__":
    args = sys.argv[1:]
    cfg = "baseline"
    if args and args[0] in rm.CONFIGS:
        cfg = args.pop(0)
    over = {}
    if args and args[0].startswith("mass="):
        over["M_TOTAL_CAD"] = float(args.pop(0)[5:])
    rm.use_config(cfg, **over)
    print("配置:", cfg, "整机", rm.M_TOTAL_CAD, "kg  半车架", round(rm.M_HALF_FRAME, 2), "kg", flush=True)
    which = args or ["S1", "S2", "S3", "S3a", "S3b", "S3c", "S4", "S5"]
    results, all_logs = {}, {}
    for k in which:
        out = globals()[k]()
        if isinstance(out, tuple):
            res, logs = out; all_logs[res["name"]] = logs
        else:
            res = out
        results[k] = res
        print(k, json.dumps({kk: vv for kk, vv in res.items() if kk != "table"}, ensure_ascii=False)[:600], flush=True)
    out_json = os.path.join(HERE, f"动力学结果_{cfg}.json")
    old = json.load(open(out_json, encoding="utf-8")) if os.path.exists(out_json) else {}
    old.update(results)                      # 只更新本次运行的工况，保留其他工况结果
    json.dump(old, open(out_json, "w", encoding="utf-8"), ensure_ascii=False, indent=2)
    plot(all_logs)
