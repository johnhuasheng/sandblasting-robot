import json, magfem
out=[]
for S in (1.0, 0.7, 0.5):
    magfem.MESH_SCALE = S
    r = magfem.solve_gap(1.0, verbose=False)
    print(json.dumps({k: r[k] for k in ("mesh_scale","force_N","force_N_plane_1/4","force_N_plane_3/4","B_pole_p95_T","elements","seconds")}, ensure_ascii=False), flush=True)
    out.append(r)
json.dump(out, open("网格收敛性.json","w",encoding="utf-8"), ensure_ascii=False, indent=2)
