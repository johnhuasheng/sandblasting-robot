"""把 SolidWorks 导出的零件网格（MeshExport：mesh/*.stl + instances.json）烘焙成网页用的数据 assets/psr_data.js

- 底盘：取方案 A 总装导出，去掉 PSR-400 喷头模块
- 工具头：各模块单独导出（模块坐标 = 整机坐标）；方案 E 左臂 PSR-490 取 EK 总装导出（已绕 Z 转 180° 装在左侧）
- 网格按零件文件去重；顶点去重后按 30° 折角算法向（圆柱面光滑、棱边保持锐利）；坐标量化为 Int16，法向 Int8
- 零件属性（规格、材料、质量、备注）从各明细表 BOM 读取
坐标：X 向右（工具侧）、Y 沿闸门向上、Z 垂直闸门向外，单位 m —— 与 three.js 的 Y 向上一致，不需要换算。
"""
import json, os, glob, csv, base64, io, sys
import numpy as np

sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
ANIM = os.path.join(ROOT, "仿真验证", "三维动画")
OUT = os.path.join(HERE, "..", "assets", "psr_data.js")
CREASE = np.cos(np.radians(30.0))

# ---------------- 工具头定义 ----------------
# nodes：运动层级（从模块根往下），codes = 跟着这一层动的零件图号（3 位），其余零件固定在模块根上
MODULES = [
    dict(key="400", src=("build", "400", None), name="往复导轨喷砂头", scheme="A", kind="blast", side="R",
         desc="同步带直线导轨带喷嘴往复横移 ±250 mm，单喷嘴 Φ8；结构简单，导轨在砂尘中易磨损。",
         nodes=[dict(id="slide", type="slide", axis=[1, 0, 0], pivot=[0, 0, 0], codes=["407"] + [str(c) for c in range(409, 425)])]),
    dict(key="400C", src=("build", "400C", None), name="往复导轨涂装头", scheme="A", kind="paint", side="R",
         desc="同一导轨换装自动无气喷枪，往复横移涂装。",
         nodes=[dict(id="slide", type="slide", axis=[1, 0, 0], pivot=[0, 0, 0], codes=["407", "430", "431", "432", "433"] + [str(c) for c in range(409, 425)])]),
    dict(key="440", src=("build", "440", None), name="旋转罩式喷砂头", scheme="B", kind="blast", side="R",
         desc="转盘带两只 B4C 喷嘴 60 r/min 旋转，Φ500 PU 负压回收罩，粉尘最少；罩子大，进不了角落。",
         nodes=[dict(id="spin", type="spin", axis=[0, 0, 1], pivot=[0.560, 0, 0], codes=["449", "450", "451", "454"])]),
    dict(key="440C", src=("build", "440C", None), name="四枪排涂装头", scheme="B", kind="paint", side="R",
         desc="快换盘上换装四枪排，一趟涂一条带，端枪小号喷嘴羽化接缝。", nodes=[]),
    dict(key="480", src=("build", "480", None), name="摆臂伸缩喷砂头", scheme="C", kind="blast", side="R",
         desc="回转驱动摆臂 ±70°，两节伸缩臂 485~885 mm，B 轴俯仰，双 B4C 喷嘴；能伸进角落，开放喷砂。",
         nodes=[dict(id="swing", type="swing", axis=[0, 0, 1], pivot=[0.345, 0, 0], codes=["484", "485", "487", "444"]),
                dict(id="tele", type="slide", axis=[1, 0, 0], pivot=[0.345, 0, 0], codes=["486", "488", "489", "490", "491", "414", "451", "463", "464"])]),
    dict(key="480C", src=("build", "480C", None), name="摆臂五枪排涂装头", scheme="C/E", kind="paint", side="R",
         desc="摆臂端换装五枪排（间距 100），臂停在 0°，一趟涂 400 mm 条带；方案 E 的右臂。",
         nodes=[dict(id="swing", type="swing", axis=[0, 0, 1], pivot=[0.345, 0, 0], codes=["484", "485", "487", "444"]),
                dict(id="tele", type="slide", axis=[1, 0, 0], pivot=[0.345, 0, 0], codes=["486", "488", "491", "414", "463", "464", "492", "471"])]),
    dict(key="490", src=("anim", "EK", "PSR-490_"), name="小罩回收喷砂臂", scheme="E", kind="blast", side="L",
         desc="装在车体左侧：摆臂 ±70°（角落 ±110°）+ 伸缩臂，臂端 Φ160 负压回收罩；角落模式罩下段抬起 60 mm、B 轴 −60°~+110°。",
         nodes=[dict(id="swing", type="swing", axis=[0, 0, 1], pivot=[-0.345, 0, 0], codes=["484", "485", "487", "444"]),
                dict(id="tele", type="slide", axis=[-1, 0, 0], pivot=[-0.345, 0, 0], codes=["486", "488", "491", "414", "463", "464"]),
                dict(id="bhead", type="tilt", axis=[0, 1, 0], pivot=[-1.035, 0, 0.402], codes=["489", "451", "490", "493", "497", "498"]),
                dict(id="sleeve", type="slide", axis=[0, 0, 1], pivot=[-1.035, 0, 0.402], codes=["494", "495", "496", "499"])]),
]


def code3(fname):
    return fname[4:7] if fname.startswith("PSR-") else None


def load_export(d):
    return json.load(open(os.path.join(d, "instances.json"), encoding="utf-8")), os.path.join(d, "mesh")


def read_stl(p):
    b = open(p, "rb").read()
    n = int(np.frombuffer(b[80:84], np.uint32)[0])
    a = np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return a["v"].astype(np.float64)


# ---------------- BOM ----------------
bom = {}
for f in glob.glob(os.path.join(ROOT, "模型", "**", "*.csv"), recursive=True):
    try:
        rows = list(csv.DictReader(open(f, encoding="utf-8-sig")))
    except Exception:
        continue
    for r in rows:
        k = (r.get("代号") or "") + "_" + (r.get("名称") or "")
        if k not in bom and r.get("单件质量(kg)"):
            bom[k] = dict(spec=r.get("规格/型号", ""), mat=r.get("材料", ""), mass=float(r["单件质量(kg)"]), grp=r.get("所属分组", ""), note=r.get("备注", ""))
# 明细表里没有的零件（涂装枪等），从建模日志“零件 代号 名称  质量 x kg”补质量
import re
for f in glob.glob(os.path.join(ROOT, "模型", "建模脚本", "*.txt")):
    for m in re.finditer(r"零件 (\S+) (\S+)\s+质量 ([\d.]+) kg", open(f, encoding="utf-8", errors="ignore").read()):
        bom.setdefault(m.group(1) + "_" + m.group(2), dict(spec="", mat="", mass=float(m.group(3)), grp="", note="质量取自建模日志"))
print("BOM 条目", len(bom))

# ---------------- 网格 ----------------
meshes, mesh_of = [], {}


def mesh_id(file_key, path):
    if file_key in mesh_of:
        return mesh_of[file_key]
    v = read_stl(path)
    mesh_of[file_key] = len(meshes)
    meshes.append(dict(key=file_key, tri=v))
    return mesh_of[file_key]


def pack_mesh(tri):
    """顶点去重 + 折角法向，返回 (pos float, nrm float, idx)"""
    if len(tri) == 0:
        return np.zeros((0, 3)), np.zeros((0, 3)), np.zeros(0, np.uint32)
    P = tri.reshape(-1, 3)
    q = np.round(P / 2e-6).astype(np.int64)
    _, vid = np.unique(q, axis=0, return_inverse=True)
    vid = vid.reshape(-1, 3)
    fn = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    area = np.linalg.norm(fn, axis=1, keepdims=True)
    ok = area[:, 0] > 1e-14
    tri, vid, fn, area = tri[ok], vid[ok], fn[ok], area[ok]
    fu = fn / area
    nf = len(tri)
    # 每个顶点相邻的面
    corner_v = vid.reshape(-1)
    corner_f = np.repeat(np.arange(nf), 3)
    order = np.argsort(corner_v, kind="stable")
    cv, cf = corner_v[order], corner_f[order]
    starts = np.searchsorted(cv, np.arange(vid.max() + 1))
    ends = np.searchsorted(cv, np.arange(vid.max() + 1), side="right")
    cn = np.zeros((nf * 3, 3))
    for c in range(nf * 3):
        f, v = c // 3, vid[c // 3, c % 3]
        adj = cf[starts[v]:ends[v]]
        good = adj[(fu[adj] @ fu[f]) > CREASE]
        s = (fn[good]).sum(0)
        cn[c] = s / (np.linalg.norm(s) + 1e-30)
    pos = tri.reshape(-1, 3)
    key = np.concatenate([np.round(pos / 2e-6), np.round(cn * 100)], 1).astype(np.int64)
    uk, inv = np.unique(key, axis=0, return_inverse=True)
    first = np.zeros(len(uk), np.int64); first[inv[::-1]] = np.arange(len(inv))[::-1]
    return pos[first], cn[first], inv.astype(np.uint32)


# ---------------- 实例 ----------------
def make_inst(it, mdir, src_tag):
    f = it["file"]
    base = f.rsplit(".", 1)[0]
    mid = mesh_id(it.get("dir", "") + "/" + f, os.path.join(mdir, it["mesh"]))
    code, name = (base.split("_", 1) + [""])[:2]
    b = bom.get(code + "_" + name, {})
    T = it["T"]
    return dict(path=it["name"], file=base, code=code, name=name, c3=code3(f), mesh=mid,
                R=[round(x, 6) for x in T[:9]], t=[round(x, 6) for x in T[9:12]],
                rgb=[round(x, 3) for x in it["rgb"]], spec=b.get("spec", ""), mat=b.get("mat", ""), mass=b.get("mass"), note=b.get("note", ""))


def world_pts(inst):
    v = meshes[inst["mesh"]]["tri"].reshape(-1, 3)
    if not len(v):
        return np.array(inst["t"])[None, :]
    R = np.array(inst["R"]).reshape(3, 3)
    return v @ R + np.array(inst["t"])


chassis = []
I, md = load_export(os.path.join(ANIM, "A"))
for it in I:
    if it["name"].startswith("PSR-400"):
        continue
    chassis.append(make_inst(it, md, "A"))
# 底盘分组（爆炸视图、零件树）
GROUPS = []


def chassis_group(p):
    s = p.split("/")
    if s[0].startswith("PSR-120"):
        if len(s) > 2 and "PSR-110" in s[1]:
            sub = s[2] if len(s) > 3 else s[-1]
            return s[1], sub
        return s[1] if len(s) > 2 else "PSR-120_底盘总成", s[1] if len(s) > 2 else s[-1]
    if s[0].startswith("PSR-500"):
        return "PSR-500_电控箱", s[0]
    return "传感器", s[0]


for c in chassis:
    g, sub = chassis_group(c["path"])
    c["grp"] = g; c["sub"] = sub

mods = []
for M in MODULES:
    kind, a, b = M["src"]
    d = os.path.join(HERE, a) if kind == "build" else os.path.join(ANIM, a)
    I, mdir = load_export(d)
    insts = [make_inst(it, mdir, M["key"]) for it in I if (b is None or it["name"].startswith(b))]
    # 运动层级：非标准件按图号；标准件挂到包围盒最近的非标准件所在层
    for x in insts:
        x["node"] = -1
        for ni, n in enumerate(M["nodes"]):
            if x["c3"] in n["codes"]:
                x["node"] = ni
    known = [x for x in insts if x["code"].startswith("PSR")]
    lo = np.array([world_pts(x).min(0) for x in known]); hi = np.array([world_pts(x).max(0) for x in known])
    for x in insts:
        if x["code"].startswith("PSR"):
            continue
        p = world_pts(x).mean(0)
        dd = np.linalg.norm(np.maximum(0, np.maximum(lo - p, p - hi)), axis=1)
        x["node"] = known[int(np.argmin(dd))]["node"]
    # 喷嘴 / 喷枪出口：名称含“喷嘴”或“喷枪”的零件网格最靠近闸门（Z 最小）的点
    tips = []
    for x in insts:
        if ("喷嘴" in x["name"] and "座" not in x["name"] and "转盘" not in x["name"]) or "喷枪" in x["name"]:
            w = world_pts(x)
            p = w[np.argmin(w[:, 2])]
            if all(np.hypot(p[0] - t["p"][0], p[1] - t["p"][1]) > 0.03 for t in tips):
                tips.append(dict(p=[round(v, 4) for v in p], node=x["node"], kind=M["kind"], part=x["name"]))
    mass = sum((x["mass"] or 0) for x in insts)
    allp = np.concatenate([world_pts(x) for x in insts])
    mods.append(dict({k: M[k] for k in ("key", "name", "scheme", "kind", "side", "desc", "nodes")}, inst=insts, tips=tips, mass=round(mass, 2),
                     bbox=[[round(v, 3) for v in allp.min(0)], [round(v, 3) for v in allp.max(0)]]))
    print(M["key"], M["name"], len(insts), "件", round(mass, 2), "kg", "喷嘴/喷枪", len(tips), "运动层零件数", [sum(1 for x in insts if x["node"] == i) for i in range(len(M["nodes"]))])

cm = sum((x["mass"] or 0) for x in chassis)
print("底盘", len(chassis), "件", round(cm, 2), "kg；缺质量的零件：", sorted({x["file"] for x in chassis + [y for m in mods for y in m["inst"]] if x["mass"] is None})[:12])

# ---------------- 打包二进制 ----------------
buf = io.BytesIO(); minfo = []
ntri = 0
for m in meshes:
    pos, nrm, idx = pack_mesh(m["tri"])
    if len(pos):
        lo, hi = pos.min(0), pos.max(0)
        sc = np.maximum(hi - lo, 1e-9) / 65534.0
        qp = np.round((pos - lo) / sc - 32767).astype(np.int16)
    else:
        lo = np.zeros(3); sc = np.ones(3); qp = np.zeros((0, 3), np.int16)
    qn = np.round(nrm * 127).astype(np.int8)
    big = len(pos) > 65535
    ent = dict(nv=len(pos), ni=len(idx), lo=[float(v) for v in lo], sc=[float(v) for v in sc], i32=big)
    ent["op"] = buf.tell(); buf.write(qp.tobytes())
    while buf.tell() % 4: buf.write(b"\0")
    ent["on"] = buf.tell(); buf.write(qn.tobytes())
    while buf.tell() % 4: buf.write(b"\0")
    ent["oi"] = buf.tell(); buf.write(idx.astype(np.uint32 if big else np.uint16).tobytes())
    while buf.tell() % 4: buf.write(b"\0")
    ntri += len(idx) // 3
    minfo.append(ent)
raw = buf.getvalue()
print("网格", len(meshes), "种，", ntri, "三角形，二进制", round(len(raw) / 1e6, 2), "MB")

slim = lambda x: {k: v for k, v in x.items() if k not in ("path",) and v not in ("", None)} | {"path": x["path"]}
data = dict(meta=dict(source="SolidWorks 2025 总装 PSR-000A/B/C/E 及各工具头模块（MeshExport 导出）", generated="2026-11-13",
                      chassis_mass=round(cm, 2)),
            meshes=minfo, chassis=[slim(x) for x in chassis],
            modules=[dict({k: v for k, v in m.items() if k != "inst"}, inst=[slim(x) for x in m["inst"]]) for m in mods])
os.makedirs(os.path.dirname(OUT), exist_ok=True)
with open(OUT, "w", encoding="utf-8") as f:
    f.write("window.PSR_DATA=" + json.dumps(data, ensure_ascii=False, separators=(",", ":")) + ";\n")
    f.write("window.PSR_BIN='" + base64.b64encode(raw).decode() + "';\n")
print("写出", OUT, round(os.path.getsize(OUT) / 1e6, 2), "MB")
