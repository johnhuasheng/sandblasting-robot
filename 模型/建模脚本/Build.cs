// 主程序：生成零件 → 子装配 → 总装
// 用法：build.exe <模型根目录> [force]
using System;
using System.Collections.Generic;

public static partial class BuildMain
{
    static readonly double[] X = { 1, 0, 0 }, Y = { 0, 1, 0 }, Z = { 0, 0, 1 }, NX = { -1, 0, 0 }, NY = { 0, -1, 0 }, NZ = { 0, 0, -1 };

    public static int Main(string[] args)
    {
        Console.OutputEncoding = System.Text.Encoding.UTF8;
        SW.Root = args[0];
        var stages = new List<string>();
        for (int k = 1; k < args.Length; k++) { if (args[k] == "force") Std.Force = true; else if (args[k] == "reuse") SW.Reuse = true; else stages.Add(args[k]); }
        if (stages.Count == 0) stages.AddRange(new string[] { "chassis", "rotary", "elec", "top" });
        SW.Connect();
        SW.App.CloseAllDocuments(true);
        try
        {
            if (stages.Contains("chassis")) BuildChassis();
            if (stages.Contains("tool")) BuildTool();
            if (stages.Contains("rotary")) BuildRotary();
            if (stages.Contains("swing")) BuildSwing();
            if (stages.Contains("elec")) BuildElec();
            if (stages.Contains("top")) BuildTop();
            SW.Log("完成");
            return 0;
        }
        catch (Exception ex)
        {
            Console.WriteLine("错误: " + ex.Message);
            Console.WriteLine(ex.StackTrace);
            return 1;
        }
    }

    static string AsmPath(string sub, string code, string name) { return SW.PathOf(sub, code + "_" + name + ".SLDASM"); }

    static void Report(Asm a, string what)
    {
        SW.Log("干涉检查（" + what + "）:");
        int n = a.Interference();
        SW.Log("  干涉对数 = " + n);
        int st = 0;
        double[] mp = (double[])a.Doc.Extension.GetMassProperties(1, ref st);
        if (mp != null) SW.Log(string.Format("  {0} 质量 {1:F2} kg，重心 ({2:F0},{3:F0},{4:F0}) mm", what, mp[5], mp[0] * 1000, mp[1] * 1000, mp[2] * 1000));
    }

    static string BuildChassis()
    {
        SW.Log("== 标准件 ==");
        string m3x8 = Std.CapScrew(3, 8), m4x10 = Std.CapScrew(4, 10), m4x16 = Std.CapScrew(4, 16);
        string m5x10 = Std.CapScrew(5, 10), m5x12 = Std.CapScrew(5, 12), m5x16 = Std.CapScrew(5, 16), m5x20 = Std.CapScrew(5, 20);
        string m6x12 = Std.CapScrew(6, 12), m6x25 = Std.CapScrew(6, 25), m6x35 = Std.CapScrew(6, 35);
        string k4x20 = Std.CskScrew(4, 20), k4x10 = Std.CskScrew(4, 10);
        string nut12 = Std.Nut(12, 18, 10.8, false, null), nut12t = Std.Nut(12, 18, 6, true, null), nut18 = Std.Nut(18, 24, 4, false, "x1");
        string w12 = Std.Washer(12);
        string b6004 = Std.Bearing("6004", 20, 42, 12), b6202 = Std.Bearing("6202", 15, 35, 11);
        string key6 = Std.Key(6, 6, 18), key5 = Std.Key(5, 5, 50);
        string eye = Std.EyeBolt();

        SW.Log("== 自制件 / 外购件 ==");
        string basePl = Chassis.BasePlate(), wall = Chassis.SideWall(), endPl = Chassis.EndPlate(), cross = Chassis.CrossPlate();
        string pivot = Chassis.PivotShaft(), pivSp = Chassis.PivotSpacer(), covF = Chassis.CoverFront(), covR = Chassis.CoverRear();
        string stop = Chassis.StopPlate(), stopSp = Chassis.StopSpacer(), bump = Chassis.Bumper();
        string brBr = Chassis.BrushBracket(), brush = Chassis.Brush(), hall = Chassis.HallSeat(), hallPcb = Chassis.HallPcb();
        string proxBr = Chassis.ProxBracket(), prox = Chassis.ProxSensor();
        string disc = WheelParts.PoleDisc(), mag = WheelParts.Magnet(), hub = WheelParts.Hub(), shaft = WheelParts.Shaft();
        string cover = WheelParts.BearingCover(), inW = WheelParts.InnerWasher(), outP = WheelParts.OuterPlate();
        string gear = DriveParts.Gearbox(), motor = DriveParts.Motor(), spacer = DriveParts.Spacer();

        // ---------- PSR-200 磁轮组（局部：轮轴 Y 向外，键槽朝 +x） ----------
        SW.Log("== 装配 ==");
        var w = new Asm("PSR-200", "磁轮组");
        w.Add(shaft, 0, 0, 0);
        w.Add(hub, 0, 0, 0);
        w.Add(mag, 0, 0, 0);
        double wq = Dim.MagT / 2 + Dim.PoleT / 2, X0w = Dim.WheelX, hw = Dim.HalfW;
        w.Add(disc, 0, wq, 0);
        double c45 = Math.Sqrt(0.5);
        w.AddB(disc, 0, -wq, 0, new double[] { c45, 0, c45 }, NY);
        foreach (double[] q in new double[][] { new double[] { 15, 0 }, new double[] { 0, -15 }, new double[] { -15, 0 }, new double[] { 0, 15 } })
            w.AddScrew(k4x20, q[0], hw, q[1], 0, -1, 0);
        foreach (double sx in new double[] { -1, 1 }) foreach (double sz in new double[] { -1, 1 })
            w.AddScrew(k4x20, sx * 15 * c45, -hw, sz * 15 * c45, 0, 1, 0);
        w.Add(key6, 6.5, 0, 0);
        w.Add(key5, 4, 135 - X0w, 0);
        w.Add(b6004, 0, 177 - X0w, 0);
        w.Add(cover, 0, 183 - X0w, 0);
        foreach (double[] q in new double[][] { new double[] { 26, 0 }, new double[] { 0, -26 }, new double[] { -26, 0 }, new double[] { 0, 26 } })
            w.AddScrew(k4x10, q[0], 187 - X0w, q[1], 0, -1, 0);
        w.Add(outP, 0, hw, 0);
        w.AddScrew(m6x12, 0, hw + 4, 0, 0, -1, 0);
        w.Add(inW, 0, 95 - X0w, 0);
        w.AddScrew(m5x10, 0, 95 - X0w, 0, 0, 1, 0);
        string wheelAsm = w.Save("PSR-200 磁轮", "永磁吸附轮组；左右通用（左侧反向安装）");
        w.Close();

        // ---------- PSR-300 驱动单元（局部 = 减速机坐标） ----------
        string[] du = new string[2];
        for (int side = 0; side < 2; side++)
        {
            bool right = side == 0;
            var d = new Asm(right ? "PSR-300R" : "PSR-300L", right ? "驱动单元-右" : "驱动单元-左");
            d.Add(gear, 0, 0, 0);
            d.Add(motor, 56, 30, 0);
            d.Add(spacer, 0, 0, right ? 28 : -41);
            foreach (double a in new double[] { -32, 32 }) foreach (double b in new double[] { -20, 20 })
                d.AddScrew(m6x35, a, b, right ? 53 : -53, 0, 0, right ? -1 : 1);
            foreach (double a in new double[] { -23, 23 }) foreach (double b in new double[] { -23, 23 })
                d.AddScrew(m5x16, 48, 30 + a, b, 1, 0, 0);
            du[side] = d.Save("PSR-300 驱动单元", "80ZYT 有刷电机 + NMRV030 i=80 蜗轮减速机");
            d.Close();
        }

        // ---------- PSR-100A 车架单元（前半车架坐标） ----------
        var f = new Asm("PSR-100A", "车架单元");
        f.Add(basePl, 0, 0, Dim.BaseZ0);
        f.AddB(wall, Dim.FrameX, 0, 0, Y, Z);
        f.AddB(wall, -Dim.FrameX - Dim.WallT, 0, 0, Y, Z);
        f.AddB(endPl, 0, 340, 0, X, Z);
        f.AddB(cross, 0, Dim.Y0, 0, NX, Z);
        foreach (int s in new int[] { 1, -1 })
        {
            foreach (double y in new double[] { 30, 80, 220, 300 }) f.AddScrew(m5x20, s * 183, y, 30, -s, 0, 0);
            foreach (double z in new double[] { 50, 100 }) f.AddScrew(m5x20, s * 183, 335, z, -s, 0, 0);
            foreach (double z in new double[] { 60, 105 }) f.AddScrew(m5x20, s * 183, 11, z, -s, 0, 0);
        }
        foreach (double x in new double[] { -120, -60, 60, 120 }) f.AddScrew(m5x16, x, 340, 30, 0, -1, 0);
        foreach (double x in new double[] { -120, -40, 40, 120 }) f.AddScrew(m5x16, x, 11, 30.5, 0, 0, 1);
        string frameAsm = f.Save("PSR-100 底盘", "前后半车架通用的框架单元");
        f.Close();

        // ---------- PSR-110 半车总成 ----------
        var h = new Asm("PSR-110", "半车总成");
        h.Add(frameAsm, 0, 0, 0);
        h.AddB(wheelAsm, Dim.WheelX, Dim.WheelY, Dim.WheelZ, Z, X);
        h.AddB(wheelAsm, -Dim.WheelX, Dim.WheelY, Dim.WheelZ, Z, NX);
        h.AddB(du[0], Dim.GearX, Dim.WheelY, Dim.WheelZ, Y, Z);
        h.AddB(du[1], -Dim.GearX, Dim.WheelY, Dim.WheelZ, Y, Z);
        h.Add(brBr, 0, 0, 0); h.Add(brBr, 0, 460, 0, 0, 0, 180);
        h.Add(brush, 0, 0, 0); h.Add(brush, 0, 460, 0, 0, 0, 180);
        h.Add(hall, 0, 0, 0); h.Add(hall, 0, 300, 0, 0, 0, 180);
        h.Add(hallPcb, 0, 0, 0); h.Add(hallPcb, 0, 300, 0, 0, 0, 180);
        h.Add(proxBr, 0, 0, 0); h.Add(proxBr, -320, 0, 0);
        foreach (int s in new int[] { 1, -1 })
        {
            foreach (double z in new double[] { 80, 100 }) h.AddScrew(m5x12, s * 188, 230, z, -s, 0, 0);
            foreach (double x in new double[] { 200, 220 }) h.AddScrew(m4x16, s * x, 230, 65, 0, 0, -1);
            foreach (double y in new double[] { 140, 160 }) h.AddScrew(m3x8, s * 184.8, y, 112, -s, 0, 0);
            h.AddB(prox, s * 160, 362, 4, X, Z);
            h.AddB(nut18, s * 160, 362, 62, X, Z);
            h.AddB(nut18, s * 160, 362, 71, X, Z);
            foreach (double z in new double[] { 40, 60 }) h.AddScrew(m5x12, s * 160, 345, z, 0, -1, 0);
        }
        string half = h.Save("PSR-100 底盘", "半车：车架单元 + 2 磁轮组 + 2 驱动单元 + 刷架/传感器；前后各 1 套");
        h.Close();

        // ---------- PSR-120 底盘总成 ----------
        var t = new Asm("PSR-120", "底盘总成");
        t.Add(half, 0, 0, 0);
        t.Add(half, 0, 0, 0, 0, 0, 180);
        t.Add(pivot, 0, 0, Dim.PivotZ);
        t.Add(pivSp, 0, -5, Dim.PivotZ);
        t.Add(b6202, 0, -10.5, Dim.PivotZ); t.Add(b6202, 0, 10.5, Dim.PivotZ);
        t.Add(w12, 0, 16, Dim.PivotZ);
        t.Add(nut12, 0, 18.5, Dim.PivotZ);
        foreach (int s in new int[] { 1, -1 })
        {
            t.Add(stopSp, s * 80, -11, Dim.TopZ);
            t.Add(bump, s * 60, 11, Dim.TopZ + 5);
            foreach (double x in new double[] { 72, 88 }) t.AddScrew(m6x25, s * x, -11, Dim.TopZ + 15.5, 0, 0, -1);
        }
        t.Add(stop, 0, 0, Dim.TopZ + 12);
        t.AddB(eye, 0, -11, Dim.TopZ + 22, X, Z);
        t.AddB(nut12t, 0, -11, Dim.TopZ + 6, X, Z);
        t.Add(covF, 0, 0, Dim.TopZ);
        t.Add(covR, 0, 0, Dim.TopZ);
        foreach (int sy in new int[] { 1, -1 })
        {
            foreach (int s in new int[] { 1, -1 }) foreach (double y in new double[] { 40, 120, 190, 260, 320 }) t.AddScrew(m4x10, s * 177, sy * y, Dim.TopZ + 2, 0, 0, -1);
            foreach (int s in new int[] { 1, -1 }) t.AddScrew(m4x10, s * 100, sy * 335, Dim.TopZ + 2, 0, 0, -1);
        }
        string chassis = t.Save("PSR-100 底盘", "底盘总成（中央铰接，前车架可绕纵轴摆动 ±5°）");
        Report(t, "底盘总成");
        t.Close();
        return chassis;
    }
}
