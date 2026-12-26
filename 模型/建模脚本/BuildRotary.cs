// PSR-440 旋转喷砂头模块装配（喷砂状态 PSR-440 / 涂装状态 PSR-440C）
// 悬臂梁以后的零件按建模坐标插入后整体平移 DX（喷头轴线 X 520 → 560）
using System;

public static partial class BuildMain
{
    static string BuildRotary()
    {
        SW.Log("== 旋转喷头模块零件 ==");
        string m3x6 = Std.CapScrew(3, 6), m3x25 = Std.CapScrew(3, 25), m4x10 = Std.CapScrew(4, 10), m4x16 = Std.CapScrew(4, 16);
        string m5x8 = Std.CapScrew(5, 8), m5x10 = Std.CapScrew(5, 10), m5x12 = Std.CapScrew(5, 12), m5x16 = Std.CapScrew(5, 16), m5x20 = Std.CapScrew(5, 20);
        string m6x16 = Std.CapScrew(6, 16), m6x30 = Std.CapScrew(6, 30), m5x25 = Std.CapScrew(5, 25), m5x50 = Std.CapScrew(5, 50);
        string k6x20 = Std.CskScrew(6, 20);
        string b6006 = Std.Bearing("6006", 30, 55, 13);
        string dowel = Tool.Dowel(), knob = Tool.Knob();
        string seat = Tool.Seat(), qf = Tool.QcFemale(), qm = Tool.QcMale();
        string worm = Tool.WormMotor();
        string riser = Rotary.Riser(), arm = Rotary.Arm(), zb = Rotary.ZBody(), zm = Rotary.ZMotor(), zs = Rotary.ZSlider(), bseat = Rotary.BMotorSeat();
        string yoke = Rotary.Yoke(), plate = Rotary.HeadPlate(), hous = Rotary.Housing(), spin = Rotary.Spindle(), disc = Rotary.Disc();
        string noz = Rotary.Nozzle(), uni = Rotary.Union(), smot = Rotary.SpinMotor(), pBig = Rotary.Pulley(true), pSmall = Rotary.Pulley(false);
        string belt = Rotary.Belt(), post = Rotary.Post(), shroud = Rotary.Shroud(), skirt = Rotary.Skirt(), vac = Rotary.VacFitting();
        string laser = Rotary.Laser(), camBr = Rotary.CamBracket(), cam = Rotary.Camera(), ring = Rotary.RingLight(), knife = Rotary.AirKnife();
        string gbar = Rotary.GunBar(), gun = Rotary.Gun();
        double D = Rotary.DX, cx = Rotary.CX + D, cy = Rotary.CY;

        string f = null;
        foreach (bool paint in new bool[] { false, true })
        {
            var a = paint ? new Asm("PSR-440C", "旋转喷头模块-涂装状态") : new Asm("PSR-440", "旋转喷头模块");
            // —— 与车体的接口（沿用 PSR-401~403 快换座）——
            a.Add(seat, 0, 0, 0); a.Add(qf, 0, 0, 0); a.Add(qm, 0, 0, 0);
            foreach (double y in new double[] { -25, -70 }) foreach (double z in new double[] { 60, 110 }) a.AddScrew(m6x16, 188.5, y, z, -1, 0, 0);
            foreach (double y in new double[] { -80, -22 }) foreach (double z in new double[] { 140, 180 }) a.AddScrew(k6x20, 267, y, z, -1, 0, 0);
            foreach (double y in new double[] { -70, -25 }) a.Add(dowel, 259, y, 157.5);
            foreach (double y in new double[] { -97, 2 }) a.AddScrew(knob, 279, y, 157.5, -1, 0, 0);
            // —— 立柱、悬臂梁（不平移）——
            a.Add(riser, 0, 0, 0);
            foreach (double y in new double[] { -70, -25 }) foreach (double z in new double[] { 142, 173 }) a.AddScrew(m5x20, 291, y, z, -1, 0, 0);
            a.Add(arm, 0, 0, 0);
            foreach (double y in new double[] { -18, 18 }) foreach (double z in new double[] { 515, 565 }) a.AddScrew(m6x30, 279, y, z, 1, 0, 0);
            // —— Z 轴（以下全部平移 D）——
            a.Add(zb, D, 0, 0);
            foreach (double y in new double[] { -21, 21 }) foreach (double z in new double[] { 515, 565 }) a.AddScrew(m5x50, 650 + D, y, z, -1, 0, 0);
            a.Add(zm, 630 + D, 0, 600);
            a.Add(zs, D, 0, 0);
            // —— B 轴（俯仰）：5840 电机输出轴沿 -X，轴线 (Y0, Z450)，电机尾部朝 -Y ——
            a.Add(bseat, D, 0, 0);
            foreach (double y in new double[] { -22, 22 }) a.AddScrew(m4x10, 604 + D, y, 496, 0, 0, -1);
            a.AddB(worm, 568 + D, 0, Rotary.ZB, Z, NX);
            foreach (double y in new double[] { -18, 18 }) foreach (double z in new double[] { 435, 465 }) a.AddScrew(m4x16, 560 + D, y, z, 1, 0, 0);
            a.Add(yoke, D, 0, 0);
            if (!paint)
            {
                foreach (double y in new double[] { -40, 40 }) a.AddScrew(m5x16, 552 + D, y, 418, 0, 0, -1);
                // —— 旋转喷头 ——
                a.Add(plate, D, 0, 0);
                a.Add(hous, D, 0, 0);
                foreach (double ang in new double[] { 0, 120, 240 })
                {
                    double px = cx + 52 * Math.Cos(SW.R(ang)), py = cy + 52 * Math.Sin(SW.R(ang));
                    a.Add(post, px, py, 378);
                    a.AddScrew(m5x16, px, py, 410, 0, 0, -1);
                    a.AddScrew(m5x12, px, py, 372, 0, 0, 1);
                }
                foreach (double z in new double[] { 330, 362 }) a.AddB(b6006, cx, cy, z, X, Z);
                a.Add(spin, D, 0, 0); a.Add(disc, D, 0, 0);
                foreach (double x in new double[] { -17.5, 17.5 }) a.AddScrew(m5x20, cx + x, cy, 290, 0, 0, 1);
                double s1 = Math.Sin(SW.R(Rotary.A1)), c1 = Math.Cos(SW.R(Rotary.A1)), s2 = Math.Sin(SW.R(Rotary.A2)), c2 = Math.Cos(SW.R(Rotary.A2));
                a.AddB(noz, cx, cy + Rotary.R1, Rotary.Z1, X, new double[] { 0, c1, s1 });
                a.AddB(noz, cx, cy - Rotary.R2, Rotary.Z2, X, new double[] { 0, c2, -s2 });
                a.Add(uni, D, 0, 0);
                a.Add(smot, 390 + D, 0, 378);
                foreach (double dx in new double[] { -18, 18 }) foreach (double dy in new double[] { -18, 18 })
                {
                    a.Add(post, 390 + D + dx, dy, 378);
                    a.AddScrew(m5x16, 390 + D + dx, dy, 410, 0, 0, -1);
                }
                a.Add(pBig, cx, cy, 390.5); a.Add(pSmall, 390 + D, 0, 390.5); a.Add(belt, D, 0, 0);
                a.Add(shroud, D, 0, 0); a.Add(skirt, D, 0, 0); a.Add(vac, D, 0, 0);
                for (int k = 0; k < 6; k++) a.AddScrew(m5x10, cx + 62 * Math.Cos(SW.R(60 * k + 30)), cy + 62 * Math.Sin(SW.R(60 * k + 30)), 318, 0, 0, -1);
                a.Add(laser, D, 0, 0);
                foreach (double y in new double[] { -6, 6 }) a.AddScrew(m3x25, 794 + D, y, 170, -1, 0, 0);
            }
            else
            {
                foreach (double y in new double[] { -20, 20 }) a.AddScrew(m5x16, 552 + D, y, 418, 0, 0, -1);
                a.Add(gbar, D, 0, 0);
                foreach (double x in Rotary.GunX) a.Add(gun, x + D, 0, 208);
            }
            // —— 检测相机（固定在 Z 模组上，位于喷头后方）——
            a.Add(camBr, D, 0, 0);
            foreach (double z in new double[] { 380, 420 }) a.AddScrew(m4x10, 630 + D, 31, z, 0, -1, 0);
            a.Add(cam, 625 + D, 330, 352); a.Add(ring, 625 + D, 330, 340);
            foreach (double dx in new double[] { -8, 8 }) a.AddScrew(m3x6, 625 + D + dx, 330, 440, 0, 0, -1);
            if (!paint) a.Add(knife, D, 0, 0);
            string fa = a.Save(Rotary.SUB, paint ? "涂装状态：B 轴吊架下换装四枪排（4 支自动无气喷枪，间距 110，端枪小号喷嘴羽化接缝），一趟涂 330 mm 条带"
                                                 : "旋转喷砂头 V2.0：双喷嘴转盘 60 r/min + PU 负压回收罩；Z 轴喷距 + B 轴俯仰 ±30°；无往复运动");
            Report(a, paint ? "旋转喷头模块-涂装状态" : "旋转喷头模块");
            a.Close();
            if (!paint) f = fa;
        }
        return f;
    }
}
