// PSR-500 电控箱（装于后半车架底板中部）与 PSR-600 感知传感器（前盖板）
// 整机坐标建模
using System;

public static class Elec
{
    const string SUB = "PSR-500 电控箱";
    // 箱体外形
    public const double X0 = -85, X1 = 85, Y0 = -322, Y1 = -26, Z0 = 35, Z1 = 175;

    // 501 箱体（3 mm 铝板焊接，上口敞开）
    public static string Box()
    {
        var p = new Part("PSR-501", "电控箱体");
        var pz = p.OffsetPlane(p.Front, Z0);
        p.Sketch(pz); p.Rect(X0, Y0, X1, Y1); p.EndSketch(); p.Extrude(Z1 - Z0);
        var pz2 = p.OffsetPlane(p.Front, Z1);
        p.Sketch(pz2); p.Rect(X0 + 3, Y0 + 3, X1 - 3, Y1 - 3); p.EndSketch(); p.Cut(Z1 - Z0 - 3);
        // 底板固定孔（对应底板 M5 螺纹孔）
        p.Sketch(pz); foreach (double x in new double[] { -75, 75 }) foreach (double y in new double[] { -40, -300 }) p.Circle(x, y, 5.5); p.EndSketch(); p.Cut(3, false, true);
        // M5 沉头（头部沉入 3 mm 箱底，避开角柱）
        foreach (double x in new double[] { -75, 75 })
        {
            var pxs = p.OffsetPlane(p.Right, x);
            foreach (double y in new double[] { -40, -300 })
            {
                p.Sketch(pxs);
                p.CLine(-(Z0 + 10), y, -(Z0 - 10), y);
                p.Poly(-(Z0 + 3.01), y, -(Z0 + 3.01), y + 5.6, -(Z0 + 3 - 5.6), y);
                p.EndSketch(); p.Revolve(360, true);
            }
        }
        // 左右壁：PG9 格兰头孔各 2 个（电机、编码器、传感器、工具模块电缆），位于减速机与中横板之间的空档
        foreach (int s in new int[] { 1, -1 })
        {
            var px = p.OffsetPlane(p.Right, s * X1);
            p.Sketch(px); foreach (double y in new double[] { -85, -50 }) p.Circle(-120, y, 15.5); p.EndSketch(); p.Cut(3, false, s < 0);
        }
        p.Material("6061-T6 (SS)"); p.Color(Col.Blue);
        return p.Save(SUB, "170×296×140，壁厚 3", "6061-T6 铝板焊接", "IP65；通入经过滤的压缩空气保持微正压防尘");
    }

    // 502 箱盖
    public static string Lid()
    {
        var p = new Part("PSR-502", "电控箱盖");
        var pz = p.OffsetPlane(p.Front, Z1);
        p.Sketch(pz); p.Rect(X0, Y0, X1, Y1); p.EndSketch(); p.Extrude(3);
        var pz2 = p.OffsetPlane(p.Front, Z1 + 3);
        p.Sketch(pz2);
        foreach (double x in new double[] { X0 + 8, X1 - 8 }) foreach (double y in new double[] { Y0 + 8, (Y0 + Y1) / 2, Y1 - 8 }) p.Circle(x, y, 4.5);
        p.Circle(-50, -280, 22.5); p.Circle(50, -280, 22.5);
        foreach (double x in new double[] { -45, 0, 45 }) p.Circle(x, -60, 20);   // GX20：48V 电源 / 千兆网 / 急停
        p.EndSketch(); p.Cut(3);
        p.Material("6061-T6 (SS)"); p.Color(Col.Blue);
        return p.Save(SUB, "170×296×3", "6061-T6", "密封条压紧；装急停按钮、三色灯和 3 个 GX20 航插（脐带缆接入）");
    }

    // 503 角柱（M4 螺纹顶孔），局部轴 Z，z 0..137
    public static string Post()
    {
        var p = new Part("PSR-503", "箱盖角柱");
        p.Sketch(p.Front); p.RectC(0, 0, 10, 10); p.EndSketch(); p.Extrude(137);
        var pz = p.OffsetPlane(p.Front, 137);
        p.Sketch(pz); p.Circle(0, 0, 4); p.EndSketch(); p.Cut(12);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "10×10×137", "6061-T6", "焊于箱体内角，共 6 件");
    }

    // 504 电气安装板（中层隔板）
    public static string Tray()
    {
        var p = new Part("PSR-504", "电气安装板");
        var pz = p.OffsetPlane(p.Front, 110);
        p.Sketch(pz); p.Rect(X0 + 4, Y0 + 4, X1 - 4, Y1 - 4); p.EndSketch(); p.Extrude(2);
        p.Sketch(pz);
        p.Rect(X0 + 4, Y0 + 4, X0 + 14, Y0 + 14); p.Rect(X1 - 14, Y0 + 4, X1 - 4, Y0 + 14);
        p.Rect(X0 + 4, Y1 - 14, X0 + 14, Y1 - 4); p.Rect(X1 - 14, Y1 - 14, X1 - 4, Y1 - 4);
        p.Rect(X0 + 4, (Y0 + Y1) / 2 - 5, X0 + 14, (Y0 + Y1) / 2 + 5); p.Rect(X1 - 14, (Y0 + Y1) / 2 - 5, X1 - 4, (Y0 + Y1) / 2 + 5);
        p.RoundRect(0, -172, 60, 30, 5);  // 走线孔
        p.EndSketch(); p.Cut(2, false, true);
        p.Material("6061-T6 (SS)"); p.Color(Col.Alu);
        return p.Save(SUB, "162×288×2", "6061-T6", "上层装控制器，下层装电源与电池");
    }

    // 通用：盒形外购件（含名称与外形尺寸）
    public static string BoxPart(string code, string name, double x0, double y0, double z0, double dx, double dy, double dz, Col c, string spec, string note, string mat = "#电子设备(等效)")
    {
        var p = new Part(code, name);
        var pz = p.OffsetPlane(p.Front, z0);
        p.Sketch(pz); p.Rect(x0, y0, x0 + dx, y0 + dy); p.EndSketch(); p.Extrude(dz);
        p.Material(mat); p.Color(c);
        return p.Save(SUB, spec, "外购", note);
    }

    // 505 自制主控板（STM32F407VGT6），带主要元件外形
    public static string MainBoard()
    {
        var p = new Part("PSR-505", "主控板STM32F407");
        double x0 = -68, y0 = -240, z0 = 120;
        var pz = p.OffsetPlane(p.Front, z0);
        p.Sketch(pz); p.Rect(x0, y0, x0 + 100, y0 + 80); p.Circle(x0 + 4, y0 + 4, 3.2); p.Circle(x0 + 96, y0 + 4, 3.2); p.Circle(x0 + 4, y0 + 76, 3.2); p.Circle(x0 + 96, y0 + 76, 3.2); p.EndSketch(); p.Extrude(1.6);
        var pz2 = p.OffsetPlane(p.Front, z0 + 1.6);
        p.Sketch(pz2);
        p.RectC(x0 + 50, y0 + 40, 14, 14);                     // MCU LQFP100
        p.Rect(x0 + 6, y0 + 66, x0 + 46, y0 + 74);             // 编码器/电机接口排针
        p.Rect(x0 + 54, y0 + 66, x0 + 94, y0 + 74);
        p.Rect(x0 + 6, y0 + 6, x0 + 30, y0 + 16);              // 24V 电源端子
        p.Rect(x0 + 36, y0 + 6, x0 + 60, y0 + 16);             // CAN/RS485 端子
        p.Rect(x0 + 80, y0 + 20, x0 + 94, y0 + 44);            // DC-DC 模块
        p.Rect(x0 + 66, y0 + 6, x0 + 78, y0 + 14);             // SWD
        p.EndSketch(); p.Extrude(4);
        p.Material("#FR-4 电路板"); p.Color(Col.PCB);
        return p.Save(SUB, "100×80 四层板，STM32F407VGT6", "FR-4", "自制：4 路电机 PWM/编码器、CAN、RS485×2、ADC、光耦输入、MOS 输出、看门狗；嘉立创 EDA 绘制");
    }
}

public static class Sensors
{
    const string SUB = "PSR-600 传感器";

    // 601 Livox Mid-360（简化外形），底面 z0
    public static string Mid360(double cx, double cy, double z0)
    {
        var p = new Part("PSR-601", "Livox Mid-360激光雷达");
        var pz = p.OffsetPlane(p.Front, z0);
        p.Sketch(pz); p.RoundRect(cx, cy, 65, 65, 8); p.EndSketch(); p.Extrude(36);
        var pz2 = p.OffsetPlane(p.Front, z0 + 36);
        p.Sketch(pz2); p.Circle(cx, cy, 60); p.EndSketch(); p.Extrude(18);
        var pz3 = p.OffsetPlane(p.Front, z0 + 54);
        p.Sketch(pz3); p.Circle(cx, cy, 52); p.EndSketch(); p.Extrude(6);
        p.Material("#电子设备(等效)"); p.Color(Col.Black);
        return p.Save(SUB, "Livox Mid-360，360°×59°，65×65×60，265 g", "外购", "现场建模 + 匹配闸墩/门槽定位；简化外形");
    }

    // 602 雷达支架：底板 80×80×4 + 方管立柱 40×40 + 顶板 70×70×4
    public static string LidarMast(double cx, double cy, double z0, double h)
    {
        var p = new Part("PSR-602", "雷达支架");
        var pz = p.OffsetPlane(p.Front, z0);
        p.Sketch(pz); p.RectC(cx, cy, 80, 80); p.EndSketch(); p.Extrude(4);
        var pz2 = p.OffsetPlane(p.Front, z0 + 4);
        p.Sketch(pz2); p.RectC(cx, cy, 40, 40); p.RectC(cx, cy, 36, 36); p.EndSketch(); p.Extrude(h);
        var pz3 = p.OffsetPlane(p.Front, z0 + 4 + h);
        p.Sketch(pz3); p.RectC(cx, cy, 70, 70); p.EndSketch(); p.Extrude(4);
        p.Sketch(pz); foreach (double a in new double[] { -30, 30 }) foreach (double b in new double[] { -30, 30 }) p.Circle(cx + a, cy + b, 5.5); p.EndSketch(); p.Cut(4, false, true);
        var pz4 = p.OffsetPlane(p.Front, z0 + 8 + h);
        p.Sketch(pz4); foreach (double a in new double[] { -14, 14 }) foreach (double b in new double[] { -14, 14 }) p.Circle(cx + a, cy + b, 3.4); p.Circle(cx, cy, 12); p.EndSketch(); p.Cut(4);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "高 " + (h + 8) + " mm", "6061-T6", "抬高雷达，越过电控箱与喷头模块遮挡");
    }

    // 603 RealSense D435i（朝 +Y），604 支架
    public static string D435(double cy, double z0)
    {
        var p = new Part("PSR-603", "RealSense D435i深度相机");
        var py = p.OffsetPlane(p.Top, cy);
        p.Sketch(py); p.RoundRect(0, -(z0 + 12.5), 90, 25, 10); p.EndSketch(); p.Extrude(25);
        var py2 = p.OffsetPlane(p.Top, cy + 25);
        p.Sketch(py2); foreach (double x in new double[] { -32, -15, 15, 32 }) p.Circle(x, -(z0 + 12.5), 9); p.EndSketch(); p.Cut(1);
        p.Material("#电子设备(等效)"); p.Color(Col.Black);
        return p.Save(SUB, "Intel RealSense D435i 90×25×25", "外购", "近距深度感知：识别梁腹板/内角/边缘；外加防护罩");
    }

    public static string D435Bracket(double cy, double zc)
    {
        var p = new Part("PSR-604", "深度相机支架");
        var pz = p.OffsetPlane(p.Front, Dim.TopZ + 2);
        p.Sketch(pz); p.Rect(-30, cy - 15, 30, cy + 15); p.EndSketch(); p.Extrude(4);
        var pz2 = p.OffsetPlane(p.Front, Dim.TopZ + 6);
        p.Sketch(pz2); p.Rect(-10, cy - 5, 10, cy + 5); p.EndSketch(); p.Extrude(zc - 12.5 - Dim.TopZ - 6);
        p.Sketch(pz); p.Circle(-20, cy, 4.5); p.Circle(20, cy, 4.5); p.EndSketch(); p.Cut(4, false, true);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "底板 60×30×4 + 立柱 20×10", "6061-T6", "");
    }

    // 607 急停按钮（施耐德 XB2-BS542）
    public static string EStop(double cx, double cy, double z0)
    {
        var p = new Part("PSR-607", "急停按钮XB2");
        var pz = p.OffsetPlane(p.Front, z0);
        p.Sketch(pz); p.Circle(cx, cy, 30); p.EndSketch(); p.Extrude(10);
        var pz2 = p.OffsetPlane(p.Front, z0 + 10);
        p.Sketch(pz2); p.Circle(cx, cy, 40); p.EndSketch(); p.Extrude(14);
        p.Sketch(pz); p.Circle(cx, cy, 22); p.EndSketch(); p.Extrude(40, false, true);
        p.Material("ABS"); p.Color(Col.Red);
        return p.Save(SUB, "施耐德 XB2-BS542 Φ40 蘑菇头急停", "外购", "硬件急停：切断电机电源，砂阀失电关闭");
    }

    // 608 三色指示灯
    public static string Beacon(double cx, double cy, double z0)
    {
        var p = new Part("PSR-608", "三色指示灯");
        var pz = p.OffsetPlane(p.Front, z0);
        p.Sketch(pz); p.Circle(cx, cy, 34); p.EndSketch(); p.Extrude(10);
        foreach (int i in new int[] { 0, 1, 2 })
        {
            var pzi = p.OffsetPlane(p.Front, z0 + 10 + 18 * i);
            p.Sketch(pzi); p.Circle(cx, cy, 30); p.EndSketch(); p.Extrude(18);
        }
        p.Sketch(pz); p.Circle(cx, cy, 22); p.EndSketch(); p.Extrude(20, false, true);
        p.Material("ABS"); p.Color(Col.Yellow);
        return p.Save(SUB, "Φ30 三色 LED 灯柱 24V（红/黄/绿）", "外购", "运行状态指示");
    }

    // 609 GX20 航空插座（轴线 Y，装于箱体后壁外侧）
    public static string Gx20()
    {
        var p = new Part("PSR-609", "GX20航空插座");
        p.Sketch(p.Front); p.CLine(0, -30, 0, 30);
        p.Poly(0, -22, 9.5, -22, 9.5, -3, 13, -3, 13, 0, 11, 0, 11, 16, 0, 16);
        p.EndSketch(); p.Revolve();
        p.Material("黄铜"); p.Color(Col.Steel);
        return p.Save(SUB, "GX20 4 芯/8 芯 航空插座", "外购", "原点在法兰外侧面，向 +Y 为插头方向");
    }

    // 610 PG9 格兰头（轴线 Y）
    public static string Gland()
    {
        var p = new Part("PSR-610", "PG9防水格兰头");
        p.Sketch(p.Front); p.CLine(0, -20, 0, 30);
        p.Poly(0, -10, 7.6, -10, 7.6, 0, 11, 0, 11, 4, 10, 18, 4, 22, 0, 22);
        p.EndSketch(); p.Revolve();
        p.Material("PA 类型 6"); p.Color(Col.Black);
        return p.Save(SUB, "PG9 尼龙防水格兰头 IP68", "外购", "");
    }
}
