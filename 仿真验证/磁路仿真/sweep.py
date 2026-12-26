"""吸附力参数扫描：气隙、钢板厚度、极靴/磁环厚度（网格缩放 0.7，已做收敛性检查）"""
import json
import magfem

magfem.MESH_SCALE = 0.7
BASE = dict(T_PLATE=12.0, T_POLE=10.0, T_MAG=20.0, BR=1.43)


def run(tag, gap, **kw):
    for k, v in {**BASE, **kw}.items():
        setattr(magfem, k, v)
    r = magfem.solve_gap(gap, verbose=False)
    r.update({"case": tag, **{**BASE, **kw}})
    # 估算单轮质量（磁环 + 两片极靴）
    import math
    m_mag = math.pi / 4 * (100 ** 2 - 40.4 ** 2) * r["T_MAG"] * 7.5e-6
    m_pole = 2 * math.pi / 4 * (120 ** 2 - 20.5 ** 2) * r["T_POLE"] * 7.87e-6
    r["wheel_iron_magnet_kg"] = round(m_mag + m_pole, 3)
    print(json.dumps({k: r[k] for k in ("case", "gap_mm", "force_N", "B_pole_p95_T", "B_plate_p95_T", "wheel_iron_magnet_kg")}, ensure_ascii=False), flush=True)
    return r


out = []
for g in (0.5, 1.0, 1.5, 2.0, 3.0):
    out.append(run("气隙", g))
for tp in (8.0, 10.0, 16.0, 20.0):
    out.append(run("钢板厚度", 1.0, T_PLATE=tp))
for tpole in (8.0, 12.0):
    out.append(run("极靴厚度", 1.0, T_POLE=tpole))
for tm in (15.0, 25.0):
    out.append(run("磁环厚度", 1.0, T_MAG=tm))
out.append(run("剩磁下限(高温/老化)", 1.0, BR=1.36))
json.dump(out, open("吸附力扫描结果.json", "w", encoding="utf-8"), ensure_ascii=False, indent=2)
