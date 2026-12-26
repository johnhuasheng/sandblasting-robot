// 底盘（PSR-100）、磁轮（PSR-200）、驱动（PSR-300）自制件与外购件简化模型
// 整机坐标：X 向右（工具侧），Y 沿行走方向向上，Z 垂直闸门向外；闸门表面 Z=0。
// 前、后半车架完全相同，后半车架 = 前半车架绕 Z 轴转 180°。以下坐标均按前半车架（Y>0）给出。
using System;

public static class Dim
{
    // 车架
    public const double FrameX = 171;     // 侧板内侧面 X
    public const double WallT = 12;       // 侧板厚
    public const double BaseZ0 = 25, BaseT = 10;   // 底板 Z 25..35
    public const double TopZ = 145;       // 侧板/横板/端板顶面
    public const double Y0 = 5;           // 前车架起点（与后车架间隙 10）
    public const double BaseY1 = 330;     // 底板前端
    public const double EndT = 10;        // 端板 330..340
    public const double CrossT = 12;      // 中横板 5..17
    // 车轮
    // 优化后：极靴 12 mm（磁路仿真：1 mm 气隙吸力 1105→1359 N），轮宽 44，轮心外移 2 mm 保持与侧板/螺钉间隙
    public const double PoleT = 12, MagT = 20, HalfW = MagT / 2 + PoleT;
    public const double WheelY = 150, WheelZ = 60, WheelX = 190 + HalfW, WheelR = 60, WheelW = 2 * HalfW;
    // 驱动
    public const double GearX = 130;      // NMRV030 中心 X
    public const double PivotZ = 80;      // 中央铰轴高度
}

public static class Chassis
{
    const string SUB = "PSR-100 底盘";

    // PSR-101 底板（局部坐标 = 前半车架整机坐标，z 0..10，装配时 Z+25）
    public static string BasePlate()
    {
        var p = new Part("PSR-101", "底板");
        double X = Dim.FrameX, y0 = Dim.Y0, y1 = Dim.BaseY1;
        p.Sketch(p.Front);
        p.Poly(-X, y0, X, y0, X, 105, 98, 105, 98, 195, X, 195, X, y1, -X, y1, -X, 195, -98, 195, -98, 105, -X, 105);
        p.EndSketch(); p.Extrude(Dim.BaseT);
        // 减重窗、电控箱安装孔(M5)、中横板沉孔螺钉过孔
        p.Sketch(p.Front);
        p.RoundRect(-37.5, 165, 55, 250, 8); p.RoundRect(37.5, 165, 55, 250, 8);
        foreach (int s in new int[] { -1, 1 }) { p.RoundRect(s * 131, 262, 50, 100, 8); p.RoundRect(s * 131, 55, 50, 70, 8); }
        foreach (double x in new double[] { -75, 75 }) foreach (double y in new double[] { 40, 300 }) p.Circle(x, y, 5);
        foreach (double x in new double[] { -120, -40, 40, 120 }) p.Circle(x, 11, 5.5);
        p.EndSketch(); p.Cut(0, true);
        p.Sketch(p.Front);
        foreach (double x in new double[] { -120, -40, 40, 120 }) p.Circle(x, 11, 9.5);
        p.EndSketch(); p.Cut(5.5, false, true);
        // 侧边螺纹孔 M5（侧板螺钉）
        foreach (int s in new int[] { 1, -1 })
        {
            var pl = p.OffsetPlane(p.Right, s * X);
            p.Sketch(pl);
            foreach (double y in new double[] { 30, 80, 220, 300 }) p.Circle(-5, y, 5);
            p.EndSketch(); p.Cut(14, false, s < 0);
        }
        // 前端边 M5（端板螺钉）
        var pe = p.OffsetPlane(p.Top, y1);
        p.Sketch(pe);
        foreach (double x in new double[] { -120, -60, 60, 120 }) p.Circle(x, -5, 5);
        p.EndSketch(); p.Cut(14);
        p.Material("6061-T6 (SS)"); p.Color(Col.Alu);
        return p.Save(SUB, "342×325×10", "6061-T6 铝合金", "硬质阳极氧化；四角缺口让位 NMRV030 减速机");
    }

    // PSR-102 侧板（局部 x=整机Y，y=整机Z，z=厚度→整机X）
    public static string SideWall()
    {
        var p = new Part("PSR-102", "侧板");
        p.Sketch(p.Front); p.Rect(Dim.Y0, Dim.BaseZ0, 340, Dim.TopZ); p.EndSketch(); p.Extrude(Dim.WallT);
        p.Sketch(p.Front);
        p.Circle(Dim.WheelY, Dim.WheelZ, 42);                         // 6004 轴承孔
        for (int i = 0; i < 4; i++) { double a = SW.R(90 * i); p.Circle(Dim.WheelY + 26 * Math.Cos(a), Dim.WheelZ + 26 * Math.Sin(a), 4); } // 压盖 M4
        foreach (double dx in new double[] { -32, 32 }) foreach (double dz in new double[] { -20, 20 }) p.Circle(Dim.WheelY + dx, Dim.WheelZ + dz, 6.6); // 减速机 M6 过孔
        foreach (double y in new double[] { 30, 80, 220, 300 }) p.Circle(y, 30, 5.5);   // 底板螺钉
        foreach (double z in new double[] { 50, 100 }) p.Circle(335, z, 5.5);           // 端板螺钉
        foreach (double z in new double[] { 60, 105 }) p.Circle(11, z, 5.5);            // 中横板螺钉
        foreach (double z in new double[] { 80, 100 }) p.Circle(230, z, 5);           // 刷架 M5
        foreach (double y in new double[] { 25, 70 }) foreach (double z in new double[] { 60, 110 }) p.Circle(y, z, 6); // 工具座 M6
        foreach (double y in new double[] { 140, 160 }) p.Circle(y, 112, 3);          // 霍尔座 M3
        p.RoundRect(290, 80, 60, 60, 8);                                                // 减重窗
        p.RoundRect(95, 85, 30, 40, 6); p.RoundRect(203, 86, 26, 52, 6);              // 优化：增加减重窗
        p.EndSketch(); p.Cut(0, true);
        // 顶边 M4（盖板）
        var pt = p.OffsetPlane(p.Top, Dim.TopZ);
        p.Sketch(pt);
        foreach (double x in new double[] { 40, 120, 190, 260, 320 }) p.Circle(x, -Dim.WallT / 2, 4);
        p.EndSketch(); p.Cut(10);
        p.Material("6061-T6 (SS)"); p.Color(Col.Alu);
        return p.Save(SUB, "335×100×12", "6061-T6 铝合金", "左右、前后共 4 件通用；螺纹孔均为通孔攻丝，正反可装");
    }

    // PSR-103 端板（局部 x=整机X，y=整机Z，z→整机 -Y；装于 Y=340）
    public static string EndPlate()
    {
        var p = new Part("PSR-103", "端板");
        double X = Dim.FrameX;
        p.Sketch(p.Front); p.Rect(-X, Dim.BaseZ0, X, Dim.TopZ); p.EndSketch(); p.Extrude(Dim.EndT);
        p.Sketch(p.Front);
        p.Circle(-130, 90, 46); p.Circle(130, 90, 46);                  // 电机编码器让位
        p.RoundRect(0, 75, 180, 70, 8);
        foreach (double x in new double[] { -120, -60, 60, 120 }) p.Circle(x, 30, 5.5);
        foreach (double x in new double[] { -160, 160 }) foreach (double z in new double[] { 40, 60 }) p.Circle(x, z, 5); // 接近开关支架 M5
        p.EndSketch(); p.Cut(0, true);
        foreach (int s in new int[] { 1, -1 })
        {
            var pl = p.OffsetPlane(p.Right, s * X);
            p.Sketch(pl); p.Circle(-Dim.EndT / 2, 50, 5); p.Circle(-Dim.EndT / 2, 100, 5); p.EndSketch(); p.Cut(12, false, s < 0);
        }
        var pt = p.OffsetPlane(p.Top, Dim.TopZ);
        p.Sketch(pt); p.Circle(-100, -Dim.EndT / 2, 4); p.Circle(100, -Dim.EndT / 2, 4); p.EndSketch(); p.Cut(10);
        p.Material("6061-T6 (SS)"); p.Color(Col.Alu);
        return p.Save(SUB, "342×100×10", "6061-T6 铝合金", "前后各 1 件");
    }

    // PSR-104 中横板（局部 x=整机X(反向)，y=整机Z，z→整机 +Y；装于 Y=5）
    public static string CrossPlate()
    {
        var p = new Part("PSR-104", "中横板");
        double X = Dim.FrameX;
        p.Sketch(p.Front); p.Rect(-X, 35, X, Dim.TopZ); p.EndSketch(); p.Extrude(Dim.CrossT);
        p.Sketch(p.Front);
        p.Circle(0, Dim.PivotZ, 30);
        p.RoundRect(-92, 85, 100, 75, 8); p.RoundRect(92, 85, 100, 75, 8);
        p.EndSketch(); p.Cut(0, true);
        p.Sketch(p.Front); p.Circle(0, Dim.PivotZ, 35); p.EndSketch(); p.Cut(11, false, true);  // 6202 轴承座，留 1mm 挡边
        foreach (int s in new int[] { 1, -1 })
        {
            var pl = p.OffsetPlane(p.Right, s * X);
            p.Sketch(pl); p.Circle(-Dim.CrossT / 2, 60, 5); p.Circle(-Dim.CrossT / 2, 105, 5); p.EndSketch(); p.Cut(12, false, s < 0);
        }
        var pb = p.OffsetPlane(p.Top, 35);
        p.Sketch(pb); foreach (double x in new double[] { -120, -40, 40, 120 }) p.Circle(x, -Dim.CrossT / 2, 5); p.EndSketch(); p.Cut(12, false, true);
        var pt = p.OffsetPlane(p.Top, Dim.TopZ);
        p.Sketch(pt); foreach (double x in new double[] { -88, -72, 72, 88 }) p.Circle(x, -Dim.CrossT / 2, 6); p.EndSketch(); p.Cut(12);
        p.Material("6061-T6 (SS)"); p.Color(Col.Alu);
        return p.Save(SUB, "342×90×12", "6061-T6 铝合金", "前后各 1 件；中央 6202 轴承座构成中央铰接");
    }

    // PSR-105 铰轴（轴线 Y，装于 (0,0,80)）
    public static string PivotShaft()
    {
        var p = new Part("PSR-105", "中央铰轴");
        p.Sketch(p.Front);
        p.CLine(0, -30, 0, 40);
        p.Poly(0, -21, 11.5, -21, 12, -20.5, 12, -16, 7.5, -16, 7.5, 16, 6, 16, 6, 31, 5, 32, 0, 32);
        p.EndSketch(); p.Revolve();
        var ph = p.OffsetPlane(p.Top, -21);
        p.Sketch(ph); p.Polygon(0, 0, 10, 6, 0); p.EndSketch(); p.Cut(6, false, true);
        p.Material("合金钢"); p.Color(Col.Steel);
        return p.Save(SUB, "Φ15×32，M12 螺纹端", "40Cr 调质", "前后车架绕此轴相对摆动 ±5°");
    }

    public static string PivotSpacer()
    {
        var p = new Part("PSR-106", "铰轴隔套");
        p.Sketch(p.Top); p.Circle(0, 0, 20); p.Circle(0, 0, 15.2); p.EndSketch(); p.Extrude(10);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "Φ20/Φ15.2×10", "6061-T6", "两轴承内圈之间");
    }

    // PSR-107 前盖板（整机坐标，z 0..3，装配时 Z+125）
    public static string CoverFront()
    {
        var p = new Part("PSR-107", "前盖板");
        p.Sketch(p.Front); p.Rect(-183, 20, 183, 340); p.EndSketch(); p.Extrude(2);
        p.Sketch(p.Front);
        foreach (int s in new int[] { -1, 1 }) foreach (double y in new double[] { 40, 120, 190, 260, 320 }) p.Circle(s * 177, y, 4.5);
        p.Circle(-100, 335, 4.5); p.Circle(100, 335, 4.5);
        foreach (double x in new double[] { -30, 30 }) foreach (double y in new double[] { 200, 260 }) p.Circle(x, y, 5.5); // 雷达支架
        p.Circle(0, 230, 25);
        foreach (double x in new double[] { -20, 20 }) p.Circle(x, 300, 4.5);   // 深度相机支架
        p.EndSketch(); p.Cut(0, true);
        p.Material("6061-T6 (SS)"); p.Color(Col.Blue);
        return p.Save(SUB, "366×320×2", "6061-T6 铝合金", "喷塑蓝色");
    }

    public static string CoverRear()
    {
        var p = new Part("PSR-108", "后盖板");
        p.Sketch(p.Front);
        p.Poly(-183, -20, -88, -20, -88, -325, 88, -325, 88, -20, 183, -20, 183, -340, -183, -340);
        p.EndSketch(); p.Extrude(2);
        p.Sketch(p.Front);
        foreach (int s in new int[] { -1, 1 }) foreach (double y in new double[] { -40, -120, -190, -260, -320 }) p.Circle(s * 177, y, 4.5);
        p.Circle(-100, -335, 4.5); p.Circle(100, -335, 4.5);
        p.EndSketch(); p.Cut(0, true);
        p.Material("6061-T6 (SS)"); p.Color(Col.Blue);
        return p.Save(SUB, "366×320×2，中部让位电控箱", "6061-T6 铝合金", "喷塑蓝色");
    }

    // PSR-109 限位板（整机坐标，z 0..10，装于 Z=137）
    public static string StopPlate()
    {
        var p = new Part("PSR-109", "限位吊点板");
        p.Sketch(p.Front); p.RoundRect(0, 7, 200, 46, 6); p.EndSketch(); p.Extrude(10);
        p.Sketch(p.Front);
        foreach (double x in new double[] { -88, -72, 72, 88 }) p.Circle(x, -11, 6.6);
        p.Circle(0, -11, 13);
        p.EndSketch(); p.Cut(0, true);
        var pt = p.OffsetPlane(p.Front, 10);
        p.Sketch(pt); foreach (double x in new double[] { -88, -72, 72, 88 }) p.Circle(x, -11, 11); p.EndSketch(); p.Cut(6.5);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "200×46×10", "6061-T6 铝合金", "装在后中横板顶部；兼作吊环螺钉安装板，下方粘 PU 限位块限制前车架摆角 ±5°");
    }

    public static string StopSpacer()
    {
        var p = new Part("PSR-110", "限位垫块");
        p.Sketch(p.Front); p.RectC(0, 0, 30, 10); p.Circle(-8, 0, 6.6); p.Circle(8, 0, 6.6); p.EndSketch(); p.Extrude(12);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "30×10×12", "6061-T6", "2 件");
    }

    public static string Bumper()
    {
        var p = new Part("PSR-111", "PU缓冲块");
        p.Sketch(p.Front); p.RectC(0, 0, 20, 10); p.EndSketch(); p.Extrude(7);
        p.Material("#聚氨酯 PU (邵氏A90)"); p.Color(Col.PU);
        return p.Save(SUB, "20×10×7", "聚氨酯 A90", "粘接于限位板下方，与前中横板顶面间隙 5 mm");
    }

    // PSR-208 刷架（整机坐标，右前；Y 215..245）
    public static string BrushBracket()
    {
        var p = new Part("PSR-208", "刮砂刷架");
        var py = p.OffsetPlane(p.Top, 215);
        p.Sketch(py);
        // Top 面草图：sx=X, sy=-Z
        p.Poly(183, -40, 188, -40, 188, -60, 232, -60, 232, -65, 188, -65, 188, -110, 183, -110);
        p.EndSketch(); p.Extrude(30);
        var px = p.OffsetPlane(p.Right, 188);
        p.Sketch(px); p.Circle(-80, 230, 5.5); p.Circle(-100, 230, 5.5); p.EndSketch(); p.Cut(5);
        var pz = p.OffsetPlane(p.Front, 65);
        p.Sketch(pz); p.Circle(200, 230, 4.5); p.Circle(220, 230, 4.5); p.EndSketch(); p.Cut(5);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save("PSR-200 磁轮", "T 形 5 mm 板", "6061-T6", "每轮 1 件，位于车轮外端前方");
    }

    public static string Brush()
    {
        var p = new Part("PSR-209", "刮砂毛刷");
        var pz = p.OffsetPlane(p.Front, 38);
        p.Sketch(pz); p.Rect(192, 224, 228, 236); p.EndSketch(); p.Extrude(22);
        p.Sketch(p.Front); p.Rect(193, 226, 227, 234); p.EndSketch(); p.Extrude(38);
        var pt = p.OffsetPlane(p.Front, 60);
        p.Sketch(pt); p.Circle(200, 230, 4); p.Circle(220, 230, 4); p.EndSketch(); p.Cut(12);
        p.Material("#PA66 尼龙"); p.Color(Col.Black);
        return p.Save("PSR-200 磁轮", "36×12 刷座 + 刷毛高 38", "PA66 尼龙", "刷毛轻触闸门面，清扫砂粒与浮锈");
    }

    public static string HallSeat()
    {
        var p = new Part("PSR-210", "霍尔传感器座");
        var px = p.OffsetPlane(p.Right, 183);
        // Right 面草图：sx=-Z, sy=Y
        p.Sketch(px); p.Rect(-124, 138, -102, 162); p.EndSketch(); p.Extrude(5);
        var px2 = p.OffsetPlane(p.Right, 188);
        p.Sketch(px2); p.Circle(-112, 140, 3.4); p.Circle(-112, 160, 3.4); p.EndSketch(); p.Cut(5);
        p.Sketch(px2); p.Circle(-112, 140, 5.6); p.Circle(-112, 160, 5.6); p.EndSketch(); p.Cut(3.2);   // 沉孔，螺钉头不露出
        p.Sketch(px2); p.Rect(-120, 143, -106, 157); p.EndSketch(); p.Cut(1.8);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save("PSR-200 磁轮", "24×22×5", "6061-T6", "监测磁轮漏磁，判断吸附状态");
    }

    public static string HallPcb()
    {
        var p = new Part("PSR-211", "霍尔传感器板");
        var px = p.OffsetPlane(p.Right, 186.2);
        p.Sketch(px); p.Rect(-120, 143, -106, 157); p.EndSketch(); p.Extrude(1.6);
        var px2 = p.OffsetPlane(p.Right, 187.8);
        p.Sketch(px2); p.RectC(-113, 150, 3, 3); p.EndSketch(); p.Extrude(1);
        p.Material("#FR-4 电路板"); p.Color(Col.PCB);
        return p.Save("PSR-200 磁轮", "14×14×1.6，DRV5053 线性霍尔", "FR-4", "外购芯片 + 自制小板");
    }

    // PSR-605 接近开关支架（整机坐标，右前；X 145..175）
    public static string ProxBracket()
    {
        var p = new Part("PSR-605", "接近开关支架");
        var px = p.OffsetPlane(p.Right, 145);
        p.Sketch(px);
        p.Poly(-30, 340, -30, 345, -66, 345, -66, 375, -71, 375, -71, 340);
        p.EndSketch(); p.Extrude(30);
        var py = p.OffsetPlane(p.Top, 345);
        p.Sketch(py); p.Circle(160, -40, 5.5); p.Circle(160, -60, 5.5); p.EndSketch(); p.Cut(5);
        var pz = p.OffsetPlane(p.Front, 71);
        p.Sketch(pz); p.Circle(160, 362, 18.5); p.EndSketch(); p.Cut(5);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save("PSR-600 传感器", "L 形 5 mm 板", "6061-T6", "四角各 1 件");
    }

    // PSR-606 电感式接近开关 LJ18A3-8-Z/BX（局部轴线 Y，感应面在原点）
    public static string ProxSensor()
    {
        var p = new Part("PSR-606", "接近开关LJ18A3");
        p.Sketch(p.Front);
        p.CLine(0, -5, 0, 120);
        p.Poly(0, 0, 8.5, 0, 9, 0.5, 9, 76, 8, 76, 8, 86, 4, 86, 4, 96, 2.5, 96, 2.5, 110, 0, 110);
        p.EndSketch(); p.Revolve();
        p.Material("#电子设备(等效)"); p.Color(Col.Brass);
        return p.Save("PSR-600 传感器", "LJ18A3-8-Z/BX，M18×1，检测距离 8 mm，NPN 常开", "镀镍黄铜外壳", "外购件（简化外形）；感应面距闸门 4 mm");
    }
}

public static class WheelParts
{
    const string SUB = "PSR-200 磁轮";

    // 局部：轮轴为 Y，向外为 +Y，原点在车轮中心
    public static string PoleDisc()
    {
        var p = new Part("PSR-201", "极靴盘");
        p.Sketch(p.Front);
        p.CLine(0, -10, 0, 10);
        double h = Dim.PoleT / 2;
        p.Poly(10.25, -h, 59, -h, 60, -h + 1, 60, h - 1, 59, h, 10.25, h);
        p.EndSketch(); p.Revolve();
        // 4 个 M4 沉头孔（外侧面 y=+5），PCD30，0/90/180/270°
        p.Sketch(p.Top);
        p.CircleArray(0, 0, 30, 4.5, 4, 0);
        p.EndSketch(); p.Cut(0, true);
        foreach (bool front in new bool[] { true, false })
            foreach (int sg in new int[] { 1, -1 })
            {
                p.Sketch(front ? p.Front : p.Right);
                p.CLine(sg * 15, -10, sg * 15, 10);
                p.Poly(sg * 15, h + 0.01, sg * 19.5, h + 0.01, sg * 15, h - 4.5);
                p.EndSketch(); p.Revolve(360, true);
            }
        p.Material("#DT4C 电工纯铁"); p.Color(Col.Iron);
        return p.Save(SUB, "Φ120×" + Dim.PoleT, "DT4C 电工纯铁", "外缘滚花 m0.5 + 镀硬铬 20μm；每轮 2 件；厚度按磁路仿真由 10 优化为 12");
    }

    public static string Magnet()
    {
        var p = new Part("PSR-202", "钕铁硼磁环");
        p.Sketch(p.Front);
        p.CLine(0, -15, 0, 15);
        p.Poly(20.7, -10, 49.5, -10, 50, -9.5, 50, 9.5, 49.5, 10, 20.7, 10, 20.2, 9.5, 20.2, -9.5);
        p.EndSketch(); p.Revolve();
        p.Material("#N52 钕铁硼"); p.Color(Col.Magnet);
        return p.Save(SUB, "Φ100/Φ40.4×20，轴向充磁", "N52 烧结钕铁硼，镀镍铜镍", "外购定制；单轮吸力目标 ≥1000 N@1 mm");
    }

    public static string Hub()
    {
        var p = new Part("PSR-203", "隔磁轮毂");
        p.Sketch(p.Top);
        p.Circle(0, 0, 40);
        p.EndSketch(); p.Extrude(20, true);
        p.Sketch(p.Top);
        p.Circle(0, 0, 20);
        for (int i = 0; i < 8; i++) { double a = SW.R(45 * i); p.Circle(15 * Math.Cos(a), 15 * Math.Sin(a), 4); }
        p.EndSketch(); p.Cut(0, true);
        p.Sketch(p.Top); p.Rect(9, -3, 12.8, 3); p.EndSketch(); p.Cut(0, true);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "Φ40×20，孔 Φ20H7 键槽 6", "6061-T6 铝合金", "不导磁，传递扭矩");
    }

    public static string Shaft()
    {
        var p = new Part("PSR-204", "轮轴");
        p.Sketch(p.Front);
        p.CLine(0, -120, 0, 30);
        double X = Dim.WheelX, a = 99 - X, b = 171 - X, c = 183 - X, d = -Dim.HalfW, e = Dim.HalfW;
        p.Poly(0, a, 6.5, a, 7, a + 0.5, 7, b, 10, b, 10, c, 12, c, 12, d, 10, d, 10, e - 0.5, 9.5, e, 0, e);
        p.EndSketch(); p.Revolve();
        p.Sketch(p.Front); p.Rect(6.5, -10, 11, 10); p.EndSketch(); p.Cut(6, false, false, true);
        p.Sketch(p.Front); p.Rect(4, 105 - X, 8, 165 - X); p.EndSketch(); p.Cut(5, false, false, true);
        var po = p.OffsetPlane(p.Top, e);
        p.Sketch(po); p.Circle(0, 0, 6); p.EndSketch(); p.Cut(12);
        var pi = p.OffsetPlane(p.Top, a);
        p.Sketch(pi); p.Circle(0, 0, 5); p.EndSketch(); p.Cut(10, false, true);
        p.Material("AISI 类型 316L 不锈钢"); p.Color(Col.Steel);
        return p.Save(SUB, "Φ14/Φ20/Φ24 阶梯轴 L" + (e - a), "316 冷拉棒（σs≥310 MPa，不导磁）", "强度校核：退火 316L 在 Φ14 键槽处安全系数仅 1.1，改用冷拉棒后约 2.0；两端螺纹孔 M6/M5");
    }

    public static string BearingCover()
    {
        var p = new Part("PSR-205", "轴承压盖");
        p.Sketch(p.Top); p.Circle(0, 0, 60); p.Circle(0, 0, 30); p.EndSketch(); p.Extrude(4);
        p.Sketch(p.Top); p.CircleArray(0, 0, 52, 4.5, 4, 0); p.EndSketch(); p.Cut(0, true);
        // M4 沉头（外侧面 y=4）
        foreach (bool right in new bool[] { true, false })
            foreach (int sg in new int[] { 1, -1 })
            {
                p.Sketch(right ? p.Front : p.Right);
                p.CLine(sg * 26, -5, sg * 26, 10);
                p.Poly(sg * 26, 4.01, sg * 30.5, 4.01, sg * 26, -0.5);
                p.EndSketch(); p.Revolve(360, true);
            }
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "Φ60/Φ30×4", "6061-T6", "压住 6004 外圈");
    }

    public static string InnerWasher()
    {
        var p = new Part("PSR-206", "轴端压板-内");
        p.Sketch(p.Top); p.Circle(0, 0, 24); p.Circle(0, 0, 5.5); p.EndSketch(); p.Extrude(3);
        p.Material("AISI 304"); p.Color(Col.Steel);
        return p.Save(SUB, "Φ24×3", "304 不锈钢", "顶住减速机空心轴端面，轴向定位");
    }

    public static string OuterPlate()
    {
        var p = new Part("PSR-207", "轴端挡板-外");
        p.Sketch(p.Top); p.Circle(0, 0, 32); p.Circle(0, 0, 6.6); p.EndSketch(); p.Extrude(4);
        p.Material("AISI 304"); p.Color(Col.Steel);
        return p.Save(SUB, "Φ32×4", "304 不锈钢", "压紧车轮");
    }
}

public static class DriveParts
{
    const string SUB = "PSR-300 驱动单元";

    // NMRV030 蜗轮蜗杆减速机（简化外形）
    // 局部：输出轴为 z，蜗杆轴沿 x 位于 y=30，电机法兰面 x=56
    public static string Gearbox()
    {
        var p = new Part("PSR-302", "NMRV030减速机");
        p.Sketch(p.Front); p.RoundRect(0, 2.5, 80, 85, 6); p.EndSketch(); p.Extrude(56, true);
        var pz1 = p.OffsetPlane(p.Front, 28);
        p.Sketch(pz1); p.Circle(0, 0, 30); p.EndSketch(); p.Extrude(4);
        var pz2 = p.OffsetPlane(p.Front, -28);
        p.Sketch(pz2); p.Circle(0, 0, 30); p.EndSketch(); p.Extrude(4, false, true);
        p.Sketch(p.Right); p.Circle(0, 30, 44); p.EndSketch(); p.Extrude(96, true);
        var px1 = p.OffsetPlane(p.Right, 48);
        p.Sketch(px1); p.RoundRect(0, 30, 70, 70, 6); p.EndSketch(); p.Extrude(8);
        var px2 = p.OffsetPlane(p.Right, -48);
        p.Sketch(px2); p.Circle(0, 30, 40); p.EndSketch(); p.Extrude(4, false, true);
        // 输出空心孔 Φ14 + 键槽 5
        p.Sketch(p.Front); p.Circle(0, 0, 14); p.EndSketch(); p.Cut(0, true);
        p.Sketch(p.Front); p.Rect(-2.5, 6, 2.5, 9.3); p.EndSketch(); p.Cut(0, true);
        // 电机止口与输入孔
        var px3 = p.OffsetPlane(p.Right, 56);
        p.Sketch(px3); p.Circle(0, 30, 50); p.EndSketch(); p.Cut(3);
        p.Sketch(px3); p.Circle(0, 30, 12); p.EndSketch(); p.Cut(33);
        p.Sketch(px3);
        foreach (double a in new double[] { -23, 23 }) foreach (double b in new double[] { -23, 23 }) p.Circle(a, 30 + b, 5.5);
        p.EndSketch(); p.Cut(8);
        // 输出端面 4×M6
        p.Sketch(pz1); foreach (double a in new double[] { -32, 32 }) foreach (double b in new double[] { -20, 20 }) p.Circle(a, b, 6); p.EndSketch(); p.Cut(12);
        p.Sketch(pz2); foreach (double a in new double[] { -32, 32 }) foreach (double b in new double[] { -20, 20 }) p.Circle(a, b, 6); p.EndSketch(); p.Cut(12, false, true);
        p.Material("6061 合金"); p.Color(Col.Blue);
        return p.Save(SUB, "NMRV030 i=80，空心输出 Φ14", "铸铝壳体（等效）", "外购件简化外形；安装尺寸需按实物样本核对");
    }

    // 80ZYT 有刷直流电机 + 编码器（简化外形），局部轴线 x，安装面 x=0
    public static string Motor()
    {
        var p = new Part("PSR-301", "80ZYT有刷电机");
        p.Sketch(p.Front);
        p.CLine(-40, 0, 160, 0);
        p.Poly(-30, 0, -30, 5.5, -3, 5.5, -3, 25, 0, 25, 0, 39, 10, 39, 10, 40, 110, 40, 110, 38, 118, 38, 118, 20, 143, 20, 143, 0);
        p.EndSketch(); p.Revolve();
        p.Sketch(p.Right); foreach (double a in new double[] { -23, 23 }) foreach (double b in new double[] { -23, 23 }) p.Circle(a, b, 5); p.EndSketch(); p.Cut(10, false, true);
        p.Material("#电机组件(等效)"); p.Color(Col.Black);
        return p.Save(SUB, "80ZYT 24V 120W 3000r/min 0.38N·m，尾部 500 线 AB 编码器", "外购", "外购件简化外形；电机引线从后端盖引出");
    }

    // 连接垫板：局部 x=整机Y，y=整机Z（相对车轮中心），z 0..13；减速机输出轴套嵌入中心孔
    public static string Spacer()
    {
        var p = new Part("PSR-303", "减速机连接垫板");
        p.Sketch(p.Front); p.RectC(0, 0, 90, 70); p.EndSketch(); p.Extrude(13);
        p.Sketch(p.Front); p.Circle(0, 0, 32); foreach (double a in new double[] { -32, 32 }) foreach (double b in new double[] { -20, 20 }) p.Circle(a, b, 6.6); p.EndSketch(); p.Cut(0, true);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "90×70×13", "6061-T6", "兼作 6004 轴承外圈内侧挡边");
    }
}
