// PSR-480 侧向摆臂伸缩喷头模块装配（喷砂状态 PSR-480 / 涂装状态 PSR-480C）
using System;

public static partial class BuildMain
{
    // —— 腕部 B 轴组件的放置：绕 B 轴（沿 Y，过 (WX, *, WZ)）转 th 度，+ 为喷嘴朝 +X（臂外伸方向）——
    static double[] RB(double[] v, double th)
    {
        double b = -SW.R(th), cb = Math.Cos(b), sb = Math.Sin(b);
        return new double[] { cb * v[0] + sb * v[2], v[1], -sb * v[0] + cb * v[2] };
    }
    static double[] PB(double x, double y, double z, double th)
    {
        double[] r = RB(new double[] { x - Swing.WX, 0, z - Swing.WZ }, th);
        return new double[] { r[0] + Swing.WX, y, r[2] + Swing.WZ };
    }
    static void BAdd(Asm a, string f, double x, double y, double z, double th)
    {
        double[] o = PB(x, y, z, th);
        a.AddB(f, o[0], o[1], o[2], RB(X, th), RB(Y, th));
    }
    static void BAddB(Asm a, string f, double x, double y, double z, double[] ax, double[] ay, double th)
    {
        double[] o = PB(x, y, z, th);
        a.AddB(f, o[0], o[1], o[2], RB(ax, th), RB(ay, th));
    }
    static void BScrew(Asm a, string f, double x, double y, double z, double dx, double dy, double dz, double th)
    {
        double[] o = PB(x, y, z, th), d = RB(new double[] { dx, dy, dz }, th);
        a.AddScrew(f, o[0], o[1], o[2], d[0], d[1], d[2]);
    }

    static string BuildSwing()
    {
        SW.Log("== 摆臂伸缩喷头模块零件 ==");
        string m3x6 = Std.CapScrew(3, 6), m3x25 = Std.CapScrew(3, 25), m4x10 = Std.CapScrew(4, 10), m4x16 = Std.CapScrew(4, 16);
        string m5x12 = Std.CapScrew(5, 12), m5x20 = Std.CapScrew(5, 20), m6x12 = Std.CapScrew(6, 12), m6x16 = Std.CapScrew(6, 16), m6x20 = Std.CapScrew(6, 20);
        string k6x20 = Std.CskScrew(6, 20);
        string dowel = Tool.Dowel(), knob = Tool.Knob();
        string seat = Tool.Seat(), qf = Tool.QcFemale(), qm = Tool.QcMale();
        string worm = Tool.WormMotor(), zm = Rotary.ZMotor(), smot = Rotary.SpinMotor(), noz = Rotary.Nozzle();
        string cam = Rotary.Camera(), ring = Rotary.RingLight(), gun = Rotary.Gun();
        string bas = Swing.Base(), hous = Swing.SlewHousing(), flg = Swing.SlewFlange(), outer = Swing.OuterTube(), inner = Swing.InnerTube();
        string scr = Swing.Screw(), wrist = Swing.WristSeat(), nseat = Swing.NozzleSeat(), laser = Swing.Laser(), camBr = Swing.CamBracket(), gbar = Swing.GunBar();
        double px = Swing.PX, py = Swing.PY;

        string cup = Swing.CupShroud(), skirt = Swing.CupSkirt(), sleeve = Swing.CupSleeve(), sring = Swing.SleeveRing();
        string cbr = Swing.CylBracket(), pcyl = Swing.PenCylinder(), prod = Swing.PistonRod();
        string m4x25 = Std.CapScrew(4, 25), m3x8 = Std.CapScrew(3, 8);
        string f = null;
        foreach (int mode in new int[] { 0, 1, 2, 3 })
        {
            bool paint = mode == 1, shroud = mode >= 2, corner = mode == 3;
            double th = corner ? 45.0 : 0.0, lift = corner ? 60.0 : 0.0;          // 角落模式显示姿态：B 轴 45°、罩下段抬起 60
            var a = paint ? new Asm("PSR-480C", "摆臂伸缩喷头模块-涂装状态")
                  : corner ? new Asm("PSR-490K", "小罩回收喷砂臂模块-角落模式")
                  : shroud ? new Asm("PSR-490", "小罩回收喷砂臂模块") : new Asm("PSR-480", "摆臂伸缩喷头模块");
            // —— 与车体的接口（沿用 PSR-401~403 快换座）——
            a.Add(seat, 0, 0, 0); a.Add(qf, 0, 0, 0); a.Add(qm, 0, 0, 0);
            foreach (double y in new double[] { -25, -70 }) foreach (double z in new double[] { 60, 110 }) a.AddScrew(m6x16, 188.5, y, z, -1, 0, 0);
            foreach (double y in new double[] { -80, -22 }) foreach (double z in new double[] { 140, 180 }) a.AddScrew(k6x20, 267, y, z, -1, 0, 0);
            foreach (double y in new double[] { -70, -25 }) a.Add(dowel, 259, y, 157.5);
            foreach (double y in new double[] { -97, 2 }) a.AddScrew(knob, 279, y, 157.5, -1, 0, 0);
            // —— 支座与回转驱动 ——
            a.Add(bas, 0, 0, 0);
            foreach (double y in new double[] { -70, -25 }) foreach (double z in new double[] { 142, 173 }) a.AddScrew(m5x20, 291, y, z, -1, 0, 0);
            a.Add(hous, 0, 0, 0);
            foreach (double ang in new double[] { 45, 135, 225, 315 })
                a.AddScrew(m6x20, px + 85 * Math.Cos(SW.R(ang)), py + 85 * Math.Sin(SW.R(ang)), 320, 0, 0, -1);
            a.AddB(smot, px, -100, 340, X, NZ);                         // 回转驱动的蜗杆电机（沿 -Y 伸出）
            a.Add(flg, 0, 0, 0);
            // —— 伸缩臂 ——
            a.Add(outer, 0, 0, 0);
            foreach (double dx in new double[] { -40, 40 }) foreach (double dy in new double[] { -20, 20 }) a.AddScrew(m6x12, px + dx, py + dy, 376, 0, 0, -1);
            a.AddB(zm, 205, 0, 402, Y, Z);                              // 伸缩电机（轴线 +X，接丝杆）
            a.Add(scr, 0, 0, 0);
            a.Add(inner, 0, 0, 0);
            // —— 腕部（B 轴俯仰，轴线沿 Y）——
            a.Add(wrist, 0, 0, 0);
            foreach (double y in new double[] { -12, 12 }) foreach (double z in new double[] { 379, 425 }) a.AddScrew(m5x20, 1007, y, z, -1, 0, 0);
            a.AddB(worm, Swing.WX, 0, Swing.WZ, X, Y);
            foreach (double dx in new double[] { -15, 15 }) foreach (double dz in new double[] { -18, 18 }) a.AddScrew(m4x10, Swing.WX + dx, 8, Swing.WZ + dz, 0, -1, 0);
            if (!paint)
            {
                // 随 B 轴转动的组件（th = 0 时与原位置相同）
                BAdd(a, nseat, 0, 0, 0, th);
                foreach (double y in Swing.NozY) BAdd(a, noz, Swing.WX, y, 200, th);
                BAddB(a, laser, 1055, 17, 286, X, Y, th);
                foreach (double y in new double[] { 11, 23 }) BScrew(a, m3x25, 1077, y, 286, -1, 0, 0, th);
                if (shroud)
                {
                    BAdd(a, cbr, 0, 0, 0, th); BAdd(a, cup, 0, 0, 0, th);
                    foreach (double dx in new double[] { -13, 13 }) BScrew(a, m4x25, Swing.WX + dx, 15, 256, 0, 0, 1, th);
                    BAdd(a, sleeve, 0, 0, lift, th); BAdd(a, sring, 0, 0, lift, th); BAdd(a, skirt, 0, 0, lift, th);
                    foreach (double y in new double[] { 120, -90 })
                    {
                        BAdd(a, pcyl, Swing.WX, y, 272, th);
                        foreach (double dx in new double[] { -11, 11 }) BScrew(a, m3x8, Swing.WX + dx, y, 276, 0, 0, -1, th);
                        BAdd(a, prod, Swing.WX, y, 140 + lift, th);
                    }
                }
            }
            else
            {
                a.Add(gbar, 0, 0, 0);
                foreach (double x in Swing.GunX) a.Add(gun, x, 15, 178);
            }
            // —— 臂端检测相机（偏在摆动切向 +Y 200）——
            a.Add(camBr, 0, 0, 0);
            foreach (double y in new double[] { 0, 30 }) a.AddScrew(m4x16, 1001, y, 438, 0, 0, -1);
            a.Add(cam, 980, 200, 350); a.Add(ring, 980, 200, 338);
            foreach (double dx in new double[] { -8, 8 }) a.AddScrew(m3x6, 980 + dx, 200, 438, 0, 0, -1);
            string fa = corner ? a.Save(Swing.SUB, "方案 E 左臂角落模式姿态：罩下段套筒由两只笔形气缸抬起 60 mm，B 轴俯仰 45° 对准阴角线（另有 60°、70° 两趟喷垂直面）；回转驱动摆角放宽到 ±110°")
                      : shroud ? a.Save(Swing.SUB, "方案 E 左臂：摆臂伸缩模块 + Φ160 小型负压回收罩（罩住双喷嘴，下段可抬起 60 mm），装在车体左侧（装配时绕 Z 轴转 180°）") : a.Save(Swing.SUB, paint ? "涂装状态：B 轴上换装五枪排（5 支自动无气喷枪沿臂向间距 100，端枪小号喷嘴），臂转到 0°，一趟涂 400 mm 条带"
                                                : "侧向摆臂伸缩喷头 V3：回转驱动摆动 ±70°（摆臂平行闸门），两节伸缩臂 485~885 mm，B 轴俯仰 ±60°，双 B4C 喷嘴；显示：0°、伸出 200");
            Report(a, paint ? "摆臂伸缩喷头模块-涂装状态" : corner ? "小罩回收喷砂臂模块-角落模式" : shroud ? "小罩回收喷砂臂模块" : "摆臂伸缩喷头模块");
            a.Close();
            if (mode == 0) f = fa;
        }
        return f;
    }
}
