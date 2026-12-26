"""优化方案：极靴 12 mm 的吸附力-气隙曲线"""
import json, math
import magfem
magfem.MESH_SCALE = 0.7
magfem.T_POLE = 12.0
out = []
for g in (0.5, 1.0, 1.5, 2.0, 3.0, 4.0):
    r = magfem.solve_gap(g, verbose=False); r["case"] = "极靴12气隙"; r["T_POLE"] = 12.0
    print(json.dumps({k: r[k] for k in ("gap_mm", "force_N", "B_pole_p95_T", "B_plate_p95_T")}, ensure_ascii=False), flush=True)
    out.append(r)
magfem.T_POLE = 10.0
r = magfem.solve_gap(4.0, verbose=False); r["case"] = "气隙"; r["T_POLE"] = 10.0
print(json.dumps({k: r[k] for k in ("gap_mm", "force_N")}, ensure_ascii=False), flush=True)
out.append(r)
json.dump(out, open("吸附力_极靴12.json", "w", encoding="utf-8"), ensure_ascii=False, indent=2)
