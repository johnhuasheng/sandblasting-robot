"""
把 SolidWorks 导出的零件网格（mesh/*.stl + instances.json）按运动部件分组，挂到 MuJoCo 动力学模型的各个刚体上。
分组：rear 后半车（含电控箱、中央铰轴）、front 前半车（含雷达/深度相机）、4 个磁轮、tool_fix 横移模组、tool_mov 横移滑块以后的喷头部分。
输出：parts/<刚体>_<颜色>.stl（刚体坐标系）+ parts.json
"""
import json, os, sys, io
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "动力学仿真"))
import robot_model as rm

# 方案：A 横移往复式、B 旋转罩式、C 侧向摆臂伸缩式（命令行参数，默认 B）
SCHEME = sys.argv[1] if len(sys.argv) > 1 else "B"
DIR = os.path.join(HERE, SCHEME)
rm.use_config({"A": "optimized", "B": "rotary", "C": "swing", "E": "dual", "EK": "dual"}[SCHEME])
WX = rm.CFG["WHEEL_X"]
WHEEL_POS = {"w_rr": (WX, -0.150), "w_rl": (-WX, -0.150), "w_fr": (WX, 0.150), "w_fl": (-WX, 0.150)}
# 刚体坐标系原点（初始时刻，世界坐标）
HEAD = (0.560, 0.0, 0.0)                              # B：旋转喷头轴线
PIVOT = (0.345, 0.0, 0.0)                             # C：摆动轴线
ORIGIN = {"rear": (0, 0, 0), "tool_fix": (0, 0, 0), "front": (0, 0, 0.080)}
ORIGIN.update({k: (x, y, 0.060) for k, (x, y) in WHEEL_POS.items()})
MODULE = {"A": "PSR-40", "B": "PSR-44", "C": "PSR-48", "E": "PSR-490", "EK": "PSR-490"}[SCHEME]
FIXMOD = "PSR-480C" if SCHEME in ("E", "EK") else None              # E：右臂涂装模块整体随车体（视频中不摆动）
if SCHEME == "A":
    MOV = {"tool_mov": {"407", "409", "410", "411", "412", "413", "414", "415", "416", "417", "418", "419", "420", "421", "422", "423", "424"}}
    ORIGIN["tool_mov"] = (0, 0, 0)
elif SCHEME == "B":
    MOV = {"spin": {"449", "450", "451", "454"}}      # 随转盘旋转：主轴、转盘、喷嘴、主轴带轮
    ORIGIN["spin"] = HEAD
elif SCHEME == "EK":
    # 角落模式动画：摆臂 → 伸缩臂 → B 轴俯仰头 → 罩下段套筒（抬罩）
    MOV = {"tool_mov": {"484", "485", "487", "444"},
           "tele": {"486", "488", "491", "414", "463", "464"},
           "bhead": {"489", "451", "490", "493", "497", "498"},
           "sleeve": {"494", "495", "496", "499"}}
    ORIGIN["tool_mov"] = (-PIVOT[0], 0.0, 0.0); ORIGIN["tele"] = (-PIVOT[0], 0.0, 0.0)
    ORIGIN["bhead"] = (-1.035, 0.0, 0.402); ORIGIN["sleeve"] = (-1.035, 0.0, 0.402)
elif SCHEME == "E":
    MOV = {"tool_mov": {"484", "485", "487", "444"},
           "tele": {"486", "488", "489", "490", "491", "414", "451", "463", "464", "493", "494"}}
    ORIGIN["tool_mov"] = (-PIVOT[0], 0.0, 0.0); ORIGIN["tele"] = (-PIVOT[0], 0.0, 0.0)
else:
    MOV = {"tool_mov": {"484", "485", "487", "444"},  # 随摆臂摆动：输出法兰、外臂、丝杆、伸缩电机
           "tele": {"486", "488", "489", "490", "491", "414", "451", "463", "464"}}   # 随伸缩臂伸出：内臂、腕部、喷嘴、相机
    ORIGIN["tool_mov"] = PIVOT; ORIGIN["tele"] = PIVOT


def read_stl(path):
    d = open(path, "rb").read()
    n = int(np.frombuffer(d[80:84], np.uint32)[0])
    a = np.frombuffer(d[84:84 + n * 50], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return a["v"].astype(float)          # (n, 3, 3)


def write_stl(path, tri):
    tri = np.asarray(tri, np.float32)
    n = len(tri)
    rec = np.zeros(n, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    e1 = tri[:, 1] - tri[:, 0]; e2 = tri[:, 2] - tri[:, 0]
    nr = np.cross(e1, e2); ln = np.linalg.norm(nr, axis=1, keepdims=True); ln[ln == 0] = 1
    rec["n"] = nr / ln; rec["v"] = tri
    with open(path, "wb") as f:
        f.write(b"\0" * 80); f.write(np.uint32(n).tobytes()); f.write(rec.tobytes())


def code_of(fname):
    # "PSR-417_碳化硼文丘里喷嘴.SLDPRT" → "417"
    if fname.startswith("PSR-"):
        return fname[4:7]
    return None


def is_std(fname):
    return not fname.startswith("PSR-")


def main():
    inst = json.load(open(os.path.join(DIR, "instances.json"), encoding="utf-8"))
    cache = {}
    for it in inst:
        if it["mesh"] not in cache:
            cache[it["mesh"]] = read_stl(os.path.join(DIR, "mesh", it["mesh"]))
        T = np.array(it["T"]); R = T[:9].reshape(3, 3); t = T[9:12]
        v = cache[it["mesh"]]
        it["W"] = (v.reshape(-1, 3) @ R + t).reshape(-1, 3, 3) if len(v) else np.zeros((0, 3, 3))
        it["c"] = it["W"].reshape(-1, 3).mean(0) if len(v) else t
    # 1) 先给非标准件分组
    halves = {}
    for it in inst:
        nm, top = it["name"], it["name"].split("/")[0]
        code = code_of(it["file"])
        if "PSR-200_磁轮组" in nm:
            key = nm.split("PSR-200_磁轮组")[0] + "PSR-200_磁轮组" + nm.split("PSR-200_磁轮组")[1].split("/")[0]
            it["grp"] = ("wheel", key)
        elif FIXMOD and top.startswith(FIXMOD):
            it["grp"] = ("tool_fix", None)
        elif top.startswith(MODULE):
            body = next((b for b, codes in MOV.items() if code in codes), "tool_fix")
            it["grp"] = (body, None) if not is_std(it["file"]) else None
        elif "PSR-110_半车总成" in nm:
            key = nm.split("/")[0] + "/" + nm.split("/")[1]
            halves.setdefault(key, []).append(it); it["grp"] = ("half", key)
        elif top.startswith("PSR-500") or top.startswith("PSR-120"):
            it["grp"] = ("rear", None)
        elif top.startswith("PSR-60"):
            it["grp"] = ("front" if it["c"][1] > 0 else "rear", None)
        else:
            it["grp"] = None                                   # 顶层散装螺钉
    # 磁轮组 → 最近的车轮
    wkeys = {}
    for it in inst:
        if it["grp"] and it["grp"][0] == "wheel":
            wkeys.setdefault(it["grp"][1], []).append(it)
    for key, its in wkeys.items():
        c = np.mean([i["c"] for i in its], axis=0)
        w = min(WHEEL_POS, key=lambda k: np.hypot(c[0] - WHEEL_POS[k][0], c[1] - WHEEL_POS[k][1]))
        for i in its:
            i["body"] = w
        print(key, "→", w, np.round(c, 3))
    for key, its in halves.items():
        c = np.mean([i["c"] for i in its], axis=0)
        b = "front" if c[1] > 0 else "rear"
        for i in its:
            i["body"] = b
        print(key, "→", b, np.round(c, 3))
    for it in inst:
        if it.get("body") is None and it["grp"] and it["grp"][0] in ("rear", "front", "tool_fix", "spin", "tool_mov", "tele", "bhead", "sleeve"):
            it["body"] = it["grp"][0]
    # 2) 未分组的标准件：归到包围盒距离最近的已分组零件
    done = [i for i in inst if i.get("body")]
    lo = np.array([i["W"].reshape(-1, 3).min(0) for i in done]); hi = np.array([i["W"].reshape(-1, 3).max(0) for i in done])
    for it in inst:
        if it.get("body"):
            continue
        p = it["c"]
        d = np.linalg.norm(np.maximum(0, np.maximum(lo - p, p - hi)), axis=1)
        it["body"] = done[int(np.argmin(d))]["body"]
    # 3) 合并：刚体 × 颜色
    groups = {}
    for it in inst:
        if not len(it["W"]):
            continue
        rgb = tuple(np.round(np.clip(it["rgb"], 0, 1), 2))
        groups.setdefault((it["body"], rgb), []).append(it["W"] - np.array(ORIGIN[it["body"]]))
    os.makedirs(os.path.join(DIR, "parts"), exist_ok=True)
    out = []
    for k, ((body, rgb), tris) in enumerate(sorted(groups.items())):
        fn = f"{body}_{k:02d}.stl"
        tri = np.concatenate(tris)
        write_stl(os.path.join(DIR, "parts", fn), tri)
        out.append(dict(body=body, file=fn, rgb=list(rgb), ntri=len(tri)))
    # 两个喷嘴出口：PSR-451 网格中 Z 最低的点（世界坐标）
    tips = []
    for noz in [i for i in inst if code_of(i["file"]) == ("417" if SCHEME == "A" else "451") and (SCHEME not in ("E", "EK") or i["name"].startswith("PSR-490"))]:
        v = noz["W"].reshape(-1, 3)
        tips.append(v[np.argmin(v[:, 2])].tolist())
    tip = np.array(tips)
    cnt = {b: sum(1 for i in inst if i["body"] == b) for b in ORIGIN}
    json.dump(dict(parts=out, nozzle_tips=tip.tolist(), head=HEAD, origin=ORIGIN, count=cnt), open(os.path.join(DIR, "parts.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("零件实例分组：", cnt)
    print("喷嘴出口（世界坐标 m）：", np.round(tip, 4))
    print("合并网格：", len(out), "个")


if __name__ == "__main__":
    sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8")
    main()
