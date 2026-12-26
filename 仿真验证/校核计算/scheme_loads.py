"""
三种喷头方案的结构受力与疲劳对比（喷砂反冲 + 自重 + 惯性），结果写入 方案受力对比.json
A 横移往复：反冲作用点随滑块在 0.14~0.59 m 间往复 → 导轨型材根部弯矩交变
B 旋转罩  ：悬臂梁弯矩恒定；主轴受旋转弯曲（残余径向力很小）
C 侧向摆臂：反冲弯矩在臂自身坐标系内恒定；平面内自重弯矩随摆角变化但不反向；端部换向有惯性力矩
"""
import json, os, math

HERE = os.path.dirname(os.path.abspath(__file__))
F = 100.0                     # 喷砂反冲（两种双喷嘴方案按 100 N 计，保守）
g = 9.81


def W_rect_tube(b, h, t):
    """矩形管抗弯截面系数（弯曲方向沿 h），mm³"""
    I = (b * h ** 3 - (b - 2 * t) * (h - 2 * t) ** 3) / 12.0
    return I / (h / 2)


res = {}
# ---- A ----
WA = W_rect_tube(60, 45, 4)
MA = (F * 0.14, F * 0.59)
sA = [m * 1e3 / WA for m in MA]
period_A = 2 * 450 / 300.0
res["A"] = dict(方案="横移往复式", 关键截面="横移型材 60×45×4（根部）", 弯矩范围_Nm=[round(MA[0], 1), round(MA[1], 1)],
               应力范围_MPa=[round(sA[0], 2), round(sA[1], 2)], 应力幅_MPa=round((sA[1] - sA[0]) / 2, 2),
               每扇闸门循环次数=round(9.16 * 3600 / period_A), 疲劳极限_MPa=70, 运动副="同步带直线模组（导轨、同步带暴露在砂尘中）")
# ---- B ----
WB = W_rect_tube(60, 80, 5)
MB = 31.6 * (0.377 / 0.337) + 10.6 * (0.377 / 0.337)    # rotary_design.py 按 0.337 m 算，实际喷头中心 X 560 → 0.377 m
sB = MB * 1e3 / WB
res["B"] = dict(方案="旋转罩式", 关键截面="悬臂梁 60×80×5（根部）", 弯矩范围_Nm=[round(MB, 1), round(MB, 1)],
               应力范围_MPa=[round(sB, 2), round(sB, 2)], 应力幅_MPa=round(0.45e3 / WB, 3),
               主轴旋转弯曲应力幅_MPa=0.17, 每扇闸门循环次数=round(9.27 * 3600 * 1.0), 疲劳极限_MPa=95,
               运动副="主轴两盘 6006 轴承 + 磨料旋转接头（密封环易损）")
# ---- C ----
WC = W_rect_tube(60, 60, 4)
m_arm, r_cg = 5.39, 0.671 - 0.345
MC_react = (F * 0.690, F * 0.890)                        # 伸出 200 / 400
sC_react = [m * 1e3 / WC for m in MC_react]
M_grav = (m_arm * g * r_cg * math.cos(math.radians(70)), m_arm * g * r_cg)
I_arm = m_arm * r_cg ** 2 + 2.5 * 0.35 ** 2              # 伸缩段集中在臂端附近，粗算
w_end = (0.30 / 0.685) / math.sin(math.radians(70))
M_inert = I_arm * w_end / 0.3
amp = ((M_grav[1] - M_grav[0]) / 2 + M_inert) * 1e3 / WC
res["C"] = dict(方案="摆臂伸缩式", 关键截面="外伸缩臂 60×60×4（根部）", 反冲弯矩_Nm=[round(MC_react[0], 1), round(MC_react[1], 1)],
               反冲应力_MPa=[round(sC_react[0], 2), round(sC_react[1], 2)], 平面内自重弯矩范围_Nm=[round(M_grav[0], 1), round(M_grav[1], 1)],
               换向惯性力矩_Nm=round(M_inert, 1), 应力幅_MPa=round(amp, 2), 每扇闸门循环次数=round(8.69 * 3600 / 6.0),
               回转驱动倾覆力矩_Nm=round(MC_react[1] + 5.39 * g * 0.2, 1), 疲劳极限_MPa=70,
               运动副="回转驱动（自带密封）+ 伸缩臂 UHMW 滑块、梯形丝杆（需加防尘波纹套）")
json.dump(res, open(os.path.join(HERE, "方案受力对比.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
for k, v in res.items():
    print(k, v)
