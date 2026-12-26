// 喷头模块、电控箱、总装三个阶段（BuildMain 的分部）
using System;
using System.Collections.Generic;

public static partial class BuildMain
{
    // ======================= PSR-400 喷头模块 =======================
    static string BuildTool()
    {
        SW.Log("== 喷头模块零件 ==");
        string m3x8 = Std.CapScrew(3, 8), m3x30 = Std.CapScrew(3, 25), m3x6 = Std.CapScrew(3, 6), m4x10 = Std.CapScrew(4, 10);
        string m5x12 = Std.CapScrew(5, 12), m5x16 = Std.CapScrew(5, 16), m5x20 = Std.CapScrew(5, 20), m5x40 = Std.CapScrew(5, 40);
        string m6x16 = Std.CapScrew(6, 16);
        string k6x20 = Std.CskScrew(6, 20), k5x20 = Std.CskScrew(5, 20);
        string dowel = Tool.Dowel(), knob = Tool.Knob();
        string seat = Tool.Seat(), qf = Tool.QcFemale(), qm = Tool.QcMale();
        string body = Tool.ModuleBody(), endIn = Tool.ModuleEnd(true), endOut = Tool.ModuleEnd(false), car = Tool.Carriage(), ymot = Tool.YMotor();
        string zad = Tool.ZAdapter(), zb = Tool.ZBody(), zm = Tool.ZMotor(), zs = Tool.ZSlider();
        string aseat = Tool.ASeat(), worm = Tool.WormMotor(), aarm = Tool.AArm(), clamp = Tool.Clamp();
        string noz = Tool.Nozzle(), hold = Tool.NozzleHolder(), laser = Tool.Laser();
        string camBr = Tool.CamBracket(), cam = Tool.Camera(), ring = Tool.RingLight(), knife = Tool.AirKnife(), clip = Tool.AirKnifeClip();

        string gad = Gun.Adapter(), gbody = Gun.GunBody(), gbar = Gun.Barrel(), gtip = Gun.Tip();
        string f = null;
        foreach (bool paint in new bool[] { false, true })
        {
        var a = paint ? new Asm("PSR-400C", "喷头模块-涂装状态") : new Asm("PSR-400", "喷头模块");
        a.Add(seat, 0, 0, 0); a.Add(qf, 0, 0, 0); a.Add(qm, 0, 0, 0);
        foreach (double y in new double[] { -25, -70 }) foreach (double z in new double[] { 60, 110 }) a.AddScrew(m6x16, 188.5, y, z, -1, 0, 0);
        foreach (double y in new double[] { -80, -22 }) foreach (double z in new double[] { 140, 180 }) a.AddScrew(k6x20, 267, y, z, -1, 0, 0);
        foreach (double y in new double[] { -70, -25 }) foreach (double z in new double[] { 142, 173 }) a.AddScrew(k5x20, 267, y, z, 1, 0, 0);
        foreach (double y in new double[] { -70, -25 }) a.Add(dowel, 259, y, 157.5);
        foreach (double y in new double[] { -97, 2 }) a.AddScrew(knob, 279, y, 157.5, -1, 0, 0);
        a.Add(body, 0, 0, 0); a.Add(endIn, 0, 0, 0); a.Add(endOut, 0, 0, 0); a.Add(car, 0, 0, 0); a.Add(ymot, 0, 0, 0);
        foreach (double dx in new double[] { -17, 17 }) foreach (double dy in new double[] { -17, 17 }) a.AddScrew(m3x8, 929 + dx, -50 + dy, 188, 0, 0, -1);
        a.Add(zad, 0, 0, 0);
        foreach (double x in new double[] { 575, 635 }) foreach (double z in new double[] { 140, 175 }) a.AddScrew(m5x16, x, 2, z, 0, -1, 0);
        a.Add(zb, 0, 0, 0); a.Add(zm, 0, 0, 0); a.Add(zs, 0, 0, 0);
        foreach (double x in new double[] { 590, 620 }) foreach (double z in new double[] { 200, 280 }) a.AddScrew(m5x20, x, -8, z, 0, 1, 0);
        a.Add(aseat, 0, 0, 0);
        foreach (double[] q in new double[][] { new double[] { 590, 236 }, new double[] { 620, 236 }, new double[] { 583, 329 }, new double[] { 627, 329 } }) a.AddScrew(m5x12, q[0], 60, q[1], 0, -1, 0);
        a.Add(worm, Tool.WX, 90, Tool.WZ);                                          // A 轴电机
        foreach (double x in new double[] { 590, 620 }) foreach (double z in new double[] { 262, 298 }) a.AddScrew(m4x10, x, 96, z, 0, -1, 0);
        a.Add(aarm, 0, 0, 0);
        a.AddB(worm, 653, Tool.WY, Tool.WZ, Y, NX);                                 // B 轴电机
        foreach (double y in new double[] { 135, 165 }) foreach (double z in new double[] { 262, 298 }) a.AddScrew(m4x10, 645, y, z, 1, 0, 0);
        a.Add(clamp, 0, 0, 0);
        if (paint) { a.Add(gad, 0, 0, 0); a.Add(gbody, 0, 0, 0); a.Add(gbar, 0, 0, 0); a.Add(gtip, 0, 0, 0); }
        else { a.Add(noz, 0, 0, 0); a.Add(hold, 0, 0, 0); }
        a.AddScrew(m5x40, 580, 125, 280, 1, 0, 0);
        a.Add(laser, 0, 0, 0);
        foreach (double y in new double[] { 142, 158 }) a.AddScrew(m3x30, 558, y, 284, 1, 0, 0);
        a.Add(camBr, 0, 0, 0); a.Add(cam, 0, 0, 0); a.Add(ring, 0, 0, 0);
        foreach (double y in new double[] { 68, 82 }) a.AddScrew(m3x8, 646, y, 300, -1, 0, 0);
        foreach (double x in new double[] { 598, 612 }) a.AddScrew(m3x6, x, 230, 386, 0, 0, -1);
        if (!paint) { a.Add(knife, 0, 0, 0); a.Add(clip, 0, 0, 0); }
        string fa = a.Save("PSR-400 喷头模块", paint ? "涂装状态：B 轴夹座中换装自动无气喷枪（PSR-430~433），拆下喷砂嘴、喷嘴座和气刀"
                                                   : "侧置 4 轴柔性喷头：Y 横移 500 / Z 喷距 150 / A 偏摆 ±60° / B 俯仰 ±60°（显示姿态：中位、0°）");
        Report(a, paint ? "喷头模块-涂装状态" : "喷头模块");
        a.Close();
        if (!paint) f = fa;
        }

        // 涂装工具单独装配（快换件清单）
        var g = new Asm("PSR-400P", "涂装工具");
        g.Add(gad, 0, 0, 0); g.Add(gbody, 0, 0, 0); g.Add(gbar, 0, 0, 0); g.Add(gtip, 0, 0, 0);
        g.Save("PSR-400 喷头模块", "快换涂装工具：插入 B 轴夹座 Φ40 孔，替代喷砂嘴与喷嘴座");
        g.Close();
        return f;
    }

    // ======================= PSR-500 电控箱 =======================
    static string BuildElec()
    {
        SW.Log("== 电控箱零件 ==");
        string m4x10 = Std.CapScrew(4, 10), m5x10 = Std.CskScrew(5, 10);
        string box = Elec.Box(), lid = Elec.Lid(), post = Elec.Post(), tray = Elec.Tray(), mb = Elec.MainBoard();
        string bat = Elec.BoxPart("PSR-506", "后备电池24V6Ah", -70, -306, 38, 68, 140, 70, Col.Black, "24V 6Ah 磷酸铁锂（8S），带 BMS", "断电后维持控制与通信 ≥10 min；充电截止电压 ≤27.6V", "#电池组(等效)");
        string dcdc = Elec.BoxPart("PSR-507", "DC-DC降压模块48V转24V", 0, -306, 38, 70, 105, 40, Col.AluDark, "48V→24V 25A 600W 降压模块（带散热器）", "");
        string bts = Elec.BoxPart("PSR-508", "BTS7960驱动模块", 0, 0, 0, 50, 50, 25, Col.Red, "BTS7960（IBT-2）43A H 桥", "行走电机驱动 ×4");
        string jet = Elec.BoxPart("PSR-509", "Jetson Orin Nano", -68, -115, 114, 100, 79, 30, Col.Black, "NVIDIA Jetson Orin Nano 8GB 开发套件（含散热器）", "上位机：ROS2、定位融合、覆盖规划、视觉检测");
        string sw5 = Elec.BoxPart("PSR-510", "千兆交换机", 0, -305, 114, 40, 60, 22, Col.White, "5 口千兆工业交换机 24V", "连接雷达、相机、Jetson 与脐带网线");
        string imu = Elec.BoxPart("PSR-511", "IMU WT901C", 35, -230, 114, 36, 51, 15, Col.Blue, "维特智能 WT901C-485 九轴姿态传感器", "安装于整机中部，重力方向求航向");
        string term = Elec.BoxPart("PSR-512", "端子排与保险", 30, -150, 114, 50, 20, 20, Col.Green, "导轨端子排 + 保险丝座", "");
        string valve = Elec.BoxPart("PSR-513", "电磁阀组", 110, -90, Dim.TopZ + 2, 60, 40, 50, Col.Black, "SMC SY3120 ×3 + 汇流板 24V", "控制砂阀远控气路 / 气刀 / 喷枪开关气");
        string estop = Sensors.EStop(-50, -280, Elec.Z1 + 3), beacon = Sensors.Beacon(50, -280, Elec.Z1 + 3);
        string gx = Sensors.Gx20(), gland = Sensors.Gland();

        var a = new Asm("PSR-500", "电控箱");
        a.Add(box, 0, 0, 0); a.Add(lid, 0, 0, 0); a.Add(tray, 0, 0, 0);
        foreach (double x in new double[] { Elec.X0 + 8, Elec.X1 - 8 }) foreach (double y in new double[] { Elec.Y0 + 8, (Elec.Y0 + Elec.Y1) / 2, Elec.Y1 - 8 })
        {
            a.Add(post, x, y, 38);
            a.AddScrew(m4x10, x, y, Elec.Z1 + 3, 0, 0, -1);
        }
        foreach (double x in new double[] { -75, 75 }) foreach (double y in new double[] { -40, -300 }) a.AddScrew(m5x10, x, y, 38, 0, 0, -1);
        a.Add(bat, 0, 0, 0); a.Add(dcdc, 0, 0, 0);
        foreach (double[] q in new double[][] { new double[] { 20, -195 }, new double[] { 20, -140 }, new double[] { -68, -160 }, new double[] { -68, -105 } }) a.Add(bts, q[0], q[1], 38);
        a.Add(jet, 0, 0, 0); a.Add(mb, 0, 0, 0); a.Add(sw5, 40, 0, 0); a.Add(imu, 0, 0, 0); a.Add(term, 0, 0, 0);
        a.Add(valve, 0, 0, 0);
        a.Add(estop, 0, 0, 0); a.Add(beacon, 0, 0, 0);
        foreach (double x in new double[] { -45, 0, 45 }) a.AddB(gx, x, -60, Elec.Z1 + 6, X, Z);
        foreach (int sg in new int[] { 1, -1 }) foreach (double y in new double[] { -85, -50 }) a.AddB(gland, sg * Elec.X1, y, 120, Z, new double[] { sg, 0, 0 });
        string f = a.Save("PSR-500 电控箱", "IP65 电控箱：上层控制器，下层电源/电池/驱动");
        Report(a, "电控箱");
        a.Close();
        return f;
    }

    // ======================= PSR-000 总装 =======================
    static string BuildTop()
    {
        SW.Log("== 总装 ==");
        string m4x10 = Std.CapScrew(4, 10), m5x12 = Std.CapScrew(5, 12);
        string n4 = Std.Nut(4, 7, 3.2, false, null), n5 = Std.Nut(5, 8, 4.7, false, null);
        double mz = Dim.TopZ + 2;
        string mast = Sensors.LidarMast(0, 230, mz, 75), lidar = Sensors.Mid360(0, 230, mz + 83);
        string dbr = Sensors.D435Bracket(300, 185), d435 = Sensors.D435(300, 172.5);

        string f = null;
        // 三种喷头方案各出一套总装：A 横移往复式（PSR-400）、B 旋转罩式（PSR-440）、C 侧向摆臂伸缩式（PSR-480）
        var schemes = new string[][] {
            new string[] { "A", "往复导轨式", "PSR-400 喷头模块", "PSR-400", "喷头模块", "PSR-400C", "喷头模块-涂装状态", "方案 A：侧置 4 轴横移往复喷头（V1）" },
            new string[] { "B", "旋转罩式", Rotary.SUB, "PSR-440", "旋转喷头模块", "PSR-440C", "旋转喷头模块-涂装状态", "方案 B：旋转喷砂头 + 负压回收罩（V2）" },
            new string[] { "C", "摆臂伸缩式", Swing.SUB, "PSR-480", "摆臂伸缩喷头模块", "PSR-480C", "摆臂伸缩喷头模块-涂装状态", "方案 C：侧向摆臂 + 伸缩臂 + 双喷嘴（V3）" } };
        foreach (string[] sc in schemes)
        foreach (bool paint in new bool[] { false, true })
        {
        var t = new Asm("PSR-000" + sc[0] + (paint ? "P" : ""), "喷砂机器人总装-" + sc[1] + (paint ? "-涂装状态" : ""));
        t.Add(AsmPath("PSR-100 底盘", "PSR-120", "底盘总成"), 0, 0, 0);
        t.Add(paint ? AsmPath(sc[2], sc[5], sc[6]) : AsmPath(sc[2], sc[3], sc[4]), 0, 0, 0);
        t.Add(AsmPath("PSR-500 电控箱", "PSR-500", "电控箱"), 0, 0, 0);
        t.Add(mast, 0, 0, 0); t.Add(lidar, 0, 0, 0);
        foreach (double a in new double[] { -30, 30 }) foreach (double b in new double[] { 200, 260 })
        {
            t.AddScrew(m5x12, a, b, mz + 4, 0, 0, -1);
            t.AddB(n5, a, b, Dim.TopZ - 4.7, X, Z);
        }
        t.Add(dbr, 0, 0, 0); t.Add(d435, 0, 0, 0);
        foreach (double a in new double[] { -20, 20 })
        {
            t.AddScrew(m4x10, a, 300, mz + 4, 0, 0, -1);
            t.AddB(n4, a, 300, Dim.TopZ - 3.2, X, Z);
        }
        string ft = t.Save("", sc[7] + (paint ? "（涂装状态）" : ""));
        Report(t, "总装" + sc[0] + (paint ? "-涂装" : ""));
        t.Close();
        if (!paint && sc[0] == "C") f = ft;
        }
        // 方案 E：左右对称双臂——右臂涂装（PSR-480C），左臂小罩回收喷砂（PSR-490，绕 Z 轴转 180° 装到左侧板）
        {
        var t = new Asm("PSR-000E", "喷砂机器人总装-双臂对称式");
        t.Add(AsmPath("PSR-100 底盘", "PSR-120", "底盘总成"), 0, 0, 0);
        t.Add(AsmPath(Swing.SUB, "PSR-480C", "摆臂伸缩喷头模块-涂装状态"), 0, 0, 0);
        t.Add(AsmPath(Swing.SUB, "PSR-490", "小罩回收喷砂臂模块"), 0, 0, 0, 0, 0, 180);
        t.Add(AsmPath("PSR-500 电控箱", "PSR-500", "电控箱"), 0, 0, 0);
        t.Add(mast, 0, 0, 0); t.Add(lidar, 0, 0, 0);
        foreach (double a in new double[] { -30, 30 }) foreach (double b in new double[] { 200, 260 })
        {
            t.AddScrew(m5x12, a, b, mz + 4, 0, 0, -1);
            t.AddB(n5, a, b, Dim.TopZ - 4.7, X, Z);
        }
        t.Add(dbr, 0, 0, 0); t.Add(d435, 0, 0, 0);
        foreach (double a in new double[] { -20, 20 })
        {
            t.AddScrew(m4x10, a, 300, mz + 4, 0, 0, -1);
            t.AddB(n4, a, 300, Dim.TopZ - 3.2, X, Z);
        }
        t.Save("", "方案 E：左右对称双臂，左臂小罩回收喷砂、右臂五枪排涂装，同时作业");
        Report(t, "总装E");
        t.Close();
        }
        return f;
    }
}
