"""喷砂行进速度优化扫描：磨料流量不变，剂量 ∝ 1/速度。比较总工时、补喷量、漏检。"""
import json, os, sys, io
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import coverage_sim as cs
sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8")
HERE = os.path.dirname(os.path.abspath(__file__))
Q0 = cs.DOSE_NOM * cs.V_BLAST          # 磨料流量不变（6 mm/s ↔ 1.575）
rows = []
for v in (4.5, 5.0, 5.5, 6.0, 6.5, 7.0, 8.0):
    cs.V_BLAST = v; cs.DOSE_NOM = Q0 / v
    s = cs.Sim("fused"); r = s.run()
    row = dict(喷砂速度_mm_s=v, 单遍剂量=round(cs.DOSE_NOM, 3), 总工时_h=r["总工时_h"], 喷砂_h=r["工时构成_h"]["喷砂"],
               补喷_h=r["工时构成_h"]["补喷"], 补喷面积_m2=r["补喷面积_m2"], 难清除转人工_m2=r["转人工_难清除_m2"],
               判合格实际未达标_m2=r["机器人判合格但实际未达标_m2"], 最长间隔_h=r["喷砂到涂装最长间隔_h"], 超4h_m2=r["超过4h的面积_m2"])
    rows.append(row); print(row, flush=True)
json.dump(rows, open(os.path.join(HERE, "速度优化扫描.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=2)
