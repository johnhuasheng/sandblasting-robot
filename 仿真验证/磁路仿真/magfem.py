"""
永磁吸附轮 三维静磁场有限元（标量磁位法，非线性 B-H）
-----------------------------------------------------------------
几何（与 SolidWorks 模型 PSR-200 一致，单位 mm）：
  磁环 N52：Φ100/Φ40.4 × 20，轴向充磁
  极靴盘 DT4C：Φ120 × 10，两片夹住磁环
  闸门面板：Q235 钢板，厚 12（可改）
  气隙 g0：极靴外缘最低点与钢板之间的等效气隙（锈层/旧漆/滚花不平），0.5–3 mm
坐标：轮轴 = x 轴，轮心在原点，钢板在 z < -(R + g0)。
利用两个对称面只算 1/4 模型：
  x = 0（磁环中面）：φ = 0（磁场垂直于该面）
  y = 0（过接触线的竖直面）：B·n = 0（自然边界）
方程：B = -μ(H)∇φ + Br，∇·B = 0，一阶四面体单元，Newton-Raphson（微分磁导率张量）+ 线搜索
吸附力：在气隙中面 z = -(R + g0/2) 上积分 Maxwell 应力 Tzz = (Bz² - Bx² - By²) / 2μ0，乘 4。
用法：python magfem.py [气隙列表 mm]   例：python magfem.py 0.5 1 2 3
"""
import sys, os, json, time
import numpy as np
import gmsh
import scipy.sparse as sp
import pyamg

MU0 = 4e-7 * np.pi
OUT = os.path.dirname(os.path.abspath(__file__))

# ---------------- 参数 ----------------
R_POLE = 60.0       # 极靴半径
T_POLE = 10.0       # 极靴厚
R_MAG_O, R_MAG_I, T_MAG = 50.0, 20.2, 20.0
R_BORE = 10.25      # 极靴内孔（不锈钢轴/铝轮毂按空气处理）
T_PLATE = 12.0      # 闸门面板厚度
BR = 1.43           # N52 剩磁 T（取样本下限附近）
MUR_MAG = 1.05
MESH_SCALE = 1.0   # 网格尺寸整体缩放（收敛性检查用）

# B-H 曲线（H: A/m, B: T），饱和后按 μ0 斜率外推
BH_DT4 = (np.array([0, 40, 80, 160, 300, 600, 1200, 2500, 5000, 1e4, 2e4, 5e4, 1e5, 2e5]),
          np.array([0, 0.40, 0.90, 1.25, 1.42, 1.55, 1.65, 1.76, 1.87, 1.98, 2.07, 2.17, 2.25, 2.37]))
BH_Q235 = (np.array([0, 100, 200, 400, 800, 1600, 3000, 6000, 1.2e4, 2.5e4, 5e4, 1e5, 2e5]),
           np.array([0, 0.25, 0.60, 1.00, 1.30, 1.48, 1.58, 1.68, 1.78, 1.90, 2.02, 2.12, 2.25]))


def mu_of_H(Hmag, curve):
    Hc, Bc = curve
    H = np.maximum(Hmag, 1.0)
    B = np.where(H <= Hc[-1], np.interp(H, Hc, Bc), Bc[-1] + MU0 * (H - Hc[-1]))
    return B / H


def build_mesh(g0, h_fine, path):
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add("wheel")
    occ = gmsh.model.occ
    zc = -(R_POLE + g0)                      # 钢板上表面
    X, Y, Ztop, Zbot = 140.0, 160.0, 140.0, zc - T_PLATE - 60.0
    air = occ.addBox(0, 0, Zbot, X, Y, Ztop - Zbot)
    plate = occ.addBox(0, 0, zc - T_PLATE, X, Y, T_PLATE)
    # 磁环（x 0..10，半个厚度）与极靴（x 10..20），先做整圆再与 1/4 域求交
    mag_o = occ.addCylinder(0, 0, 0, T_MAG / 2, 0, 0, R_MAG_O)
    mag_i = occ.addCylinder(0, 0, 0, T_MAG / 2, 0, 0, R_MAG_I)
    mag, _ = occ.cut([(3, mag_o)], [(3, mag_i)])
    pol_o = occ.addCylinder(T_MAG / 2, 0, 0, T_POLE, 0, 0, R_POLE)
    pol_i = occ.addCylinder(T_MAG / 2, 0, 0, T_POLE, 0, 0, R_BORE)
    pol, _ = occ.cut([(3, pol_o)], [(3, pol_i)])
    quarter = occ.addBox(0, 0, -200, 200, 200, 400)
    mag, _ = occ.intersect(mag, [(3, quarter)], removeTool=False)
    pol, _ = occ.intersect(pol, [(3, quarter)])
    occ.synchronize()
    out, mp = occ.fragment([(3, air)], [(3, plate)] + mag + pol)
    occ.synchronize()
    # 按体心判断材料
    vols = gmsh.model.getEntities(3)
    tags = {"air": [], "plate": [], "mag": [], "pole": []}
    for d, t in vols:
        cx, cy, cz = occ.getCenterOfMass(d, t)
        r = np.hypot(cy, cz)
        if cz < zc and cz > zc - T_PLATE:
            tags["plate"].append(t)
        elif cx < T_MAG / 2 and R_MAG_I < r < R_MAG_O:
            tags["mag"].append(t)
        elif T_MAG / 2 < cx < T_MAG / 2 + T_POLE and R_BORE < r < R_POLE:
            tags["pole"].append(t)
        else:
            tags["air"].append(t)
    for i, (k, v) in enumerate(tags.items()):
        gmsh.model.addPhysicalGroup(3, v, i + 1, name=k)
    # 网格尺寸：接触区加密
    f = gmsh.model.mesh.field
    b1 = f.add("Box")
    S = MESH_SCALE
    f.setNumber(b1, "VIn", h_fine * S); f.setNumber(b1, "VOut", 20.0 * S)
    f.setNumber(b1, "XMin", T_MAG / 2 - 3); f.setNumber(b1, "XMax", T_MAG / 2 + T_POLE + 3)
    f.setNumber(b1, "YMin", 0); f.setNumber(b1, "YMax", 16)
    f.setNumber(b1, "ZMin", zc - 2.5); f.setNumber(b1, "ZMax", -R_POLE + 2.5)
    f.setNumber(b1, "Thickness", 10)
    b2 = f.add("Box")
    f.setNumber(b2, "VIn", 3.0 * S); f.setNumber(b2, "VOut", 20.0 * S)
    f.setNumber(b2, "XMin", 0); f.setNumber(b2, "XMax", 34)
    f.setNumber(b2, "YMin", 0); f.setNumber(b2, "YMax", 66)
    f.setNumber(b2, "ZMin", zc - T_PLATE - 4); f.setNumber(b2, "ZMax", 66)
    f.setNumber(b2, "Thickness", 30)
    b3 = f.add("Box")   # 钢板内通量扩散区
    f.setNumber(b3, "VIn", 5.0 * S); f.setNumber(b3, "VOut", 20.0 * S)
    f.setNumber(b3, "XMin", 0); f.setNumber(b3, "XMax", 90)
    f.setNumber(b3, "YMin", 0); f.setNumber(b3, "YMax", 90)
    f.setNumber(b3, "ZMin", zc - T_PLATE); f.setNumber(b3, "ZMax", zc)
    f.setNumber(b3, "Thickness", 20)
    mn = f.add("Min"); f.setNumbers(mn, "FieldsList", [b1, b2, b3])
    f.setAsBackgroundMesh(mn)
    gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary", 0)
    gmsh.option.setNumber("Mesh.MeshSizeFromPoints", 0)
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 0)
    gmsh.option.setNumber("Mesh.Algorithm3D", 10)   # HXT
    gmsh.model.mesh.generate(3)
    # 导出节点与单元
    nt, nc, _ = gmsh.model.mesh.getNodes()
    coords = nc.reshape(-1, 3)
    idx = {t: i for i, t in enumerate(nt)}
    elems, mats = [], []
    for k_i, k in enumerate(["air", "plate", "mag", "pole"]):
        for t in tags[k]:
            ets, etags, enodes = gmsh.model.mesh.getElements(3, t)
            for et, en in zip(ets, enodes):
                if et != 4:
                    continue
                conn = np.vectorize(idx.get)(en).reshape(-1, 4)
                elems.append(conn); mats.append(np.full(len(conn), k_i))
    gmsh.finalize()
    elems = np.vstack(elems); mats = np.concatenate(mats)
    used = np.unique(elems)
    remap = -np.ones(len(coords), int); remap[used] = np.arange(len(used))
    return coords[used] / 1000.0, remap[elems], mats, zc / 1000.0   # 转为 m


def dB_dH(Hmag, curve):
    """B-H 曲线的微分磁导率 dB/dH（分段线性，饱和后为 μ0）"""
    Hc, Bc = curve
    H = np.maximum(Hmag, 1.0)
    slopes = np.diff(Bc) / np.diff(Hc)
    k = np.clip(np.searchsorted(Hc, H) - 1, 0, len(slopes) - 1)
    return np.where(H <= Hc[-1], slopes[k], MU0)


def element_geometry(p, t):
    P = p[t]                                                    # nel x 4 x 3
    Jm = np.stack([P[:, 1] - P[:, 0], P[:, 2] - P[:, 0], P[:, 3] - P[:, 0]], axis=1)
    det = np.linalg.det(Jm)
    Jinv = np.linalg.inv(Jm)
    ref = np.array([[-1, 1, 0, 0], [-1, 0, 1, 0], [-1, 0, 0, 1]], float)
    G = np.einsum("eij,jk->eik", Jinv, ref).transpose(0, 2, 1)  # nel x 4 x 3：∇λ_k
    return G, np.abs(det) / 6.0


def plane_force(p, t, B, zs):
    """Maxwell 应力在平面 z=zs 上的积分（P0 磁场下逐单元精确求截面面积）"""
    s = p[t][:, :, 2] - zs
    cut = (s.min(axis=1) < 0) & (s.max(axis=1) > 0)
    F = 0.0
    edges = [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)]
    for e in np.nonzero(cut)[0]:
        V = p[t[e]]; se = s[e]
        pts = []
        for i, j in edges:
            if se[i] * se[j] < 0:
                pts.append(V[i] + (V[j] - V[i]) * se[i] / (se[i] - se[j]))
        q = np.array(pts)[:, :2]
        c = q.mean(axis=0)
        q = q[np.argsort(np.arctan2(q[:, 1] - c[1], q[:, 0] - c[0]))]
        area = 0.5 * abs(np.dot(q[:, 0], np.roll(q[:, 1], -1)) - np.dot(q[:, 1], np.roll(q[:, 0], -1)))
        b = B[e]
        F += (b[2] ** 2 - b[0] ** 2 - b[1] ** 2) / (2 * MU0) * area
    return 4.0 * F


def solve_gap(g0, h_fine=None, verbose=True):
    if h_fine is None:
        h_fine = min(0.6, max(0.25, g0 / 2))
    t0 = time.time()
    p, t, mat, zc = build_mesh(g0, h_fine, None)
    nel, nn = len(t), len(p)
    G, vol = element_geometry(p, t)
    is_mag, is_pole, is_plate = mat == 2, mat == 3, mat == 1
    iron = is_pole | is_plate
    Br = np.zeros((nel, 3)); Br[is_mag, 0] = BR
    free = p[:, 0] > 1e-9                                         # x=0 面 φ=0
    rows = np.repeat(t, 4, axis=1).ravel(); cols = np.tile(t, (1, 4)).ravel()

    def fields(phi):
        H = -np.einsum("ekj,ek->ej", G, phi[t])
        Hm = np.linalg.norm(H, axis=1)
        mu = np.full(nel, MU0); mu[is_mag] = MU0 * MUR_MAG
        mud = mu.copy()
        mu[is_pole] = mu_of_H(Hm[is_pole], BH_DT4); mud[is_pole] = dB_dH(Hm[is_pole], BH_DT4)
        mu[is_plate] = mu_of_H(Hm[is_plate], BH_Q235); mud[is_plate] = dB_dH(Hm[is_plate], BH_Q235)
        B = mu[:, None] * H + Br
        return H, Hm, mu, mud, B

    def residual(B):
        r = -np.einsum("e,ekj,ej->ek", vol, G, B)
        R = np.zeros(nn); np.add.at(R, t, r)
        return R

    def jacobian(H, Hm, mu, mud, linear=False):
        n = H / np.maximum(Hm, 1e-12)[:, None]
        Kt = mu[:, None, None] * np.eye(3)[None]
        if not linear:
            dm = np.where(iron & (Hm > 1.0), mud - mu, 0.0)
            Kt = Kt + dm[:, None, None] * np.einsum("ei,ej->eij", n, n)
        Ke = np.einsum("e,eki,eij,elj->ekl", vol, G, Kt, G)
        K = sp.coo_matrix((Ke.ravel(), (rows, cols)), shape=(nn, nn)).tocsr()
        return K[free][:, free]

    # 初值：铁按 μr=2000 线性求解
    phi = np.zeros(nn)
    H, Hm, mu, mud, B = fields(phi)
    mu0lin = np.full(nel, MU0); mu0lin[is_mag] = MU0 * MUR_MAG; mu0lin[iron] = 2000 * MU0
    R = residual(Br)
    K = jacobian(H, Hm, mu0lin, mu0lin, linear=True)
    ml = pyamg.smoothed_aggregation_solver(K)
    phi[free] = ml.solve(-R[free], tol=1e-10, accel="cg", maxiter=500)

    H, Hm, mu, mud, B = fields(phi)
    R = residual(B); r0 = np.linalg.norm(R[free])
    for it in range(30):
        K = jacobian(H, Hm, mu, mud)
        ml = pyamg.smoothed_aggregation_solver(K)
        d = np.zeros(nn)
        d[free] = ml.solve(-R[free], tol=1e-10, accel="gmres", maxiter=500)
        best = None
        for a in (1.0, 0.5, 0.25, 0.125):
            f = fields(phi + a * d)
            rn = np.linalg.norm(residual(f[4])[free])
            if best is None or rn < best[0]:
                best = (rn, a, f)
            if rn < np.linalg.norm(R[free]):
                break
        rn, a, (H, Hm, mu, mud, B) = best
        phi = phi + a * d
        R = residual(B)
        if verbose:
            print(f"  g0={g0} Newton {it}: 相对残差 {rn / r0:.2e}  步长 {a}")
        if rn / r0 < 1e-6:
            break
    zs = zc + g0 / 2000.0
    F = plane_force(p, t, B, zs)
    F_lo = plane_force(p, t, B, zc + g0 / 4000.0)
    F_hi = plane_force(p, t, B, zc + 3 * g0 / 4000.0)
    Bm = np.linalg.norm(B, axis=1)
    res = {
        "gap_mm": g0, "mesh_scale": MESH_SCALE, "force_N": float(F), "force_N_plane_1/4": float(F_lo), "force_N_plane_3/4": float(F_hi), "force_kgf": float(F / 9.81),
        "B_pole_max_T": float(Bm[is_pole].max()), "B_pole_p95_T": float(np.percentile(Bm[is_pole], 95)),
        "B_plate_max_T": float(Bm[is_plate].max()), "B_plate_p95_T": float(np.percentile(Bm[is_plate], 95)),
        "B_mag_mean_T": float(Bm[is_mag].mean()), "B_mag_min_T": float(Bm[is_mag].min()),
        "elements": int(nel), "nodes": int(nn), "newton_iters": it + 1, "seconds": round(time.time() - t0, 1),
    }
    np.savez_compressed(os.path.join(OUT, f"field_g{g0}.npz"), p=p, t=t, B=B, mat=mat)
    return res


if __name__ == "__main__":
    gaps = [float(a) for a in sys.argv[1:]] or [0.5, 1.0, 2.0, 3.0]
    results = []
    for g in gaps:
        r = solve_gap(g)
        print(json.dumps(r, ensure_ascii=False))
        results.append(r)
    with open(os.path.join(OUT, "吸附力结果.json"), "w", encoding="utf-8") as f:
        json.dump(results, f, ensure_ascii=False, indent=2)
