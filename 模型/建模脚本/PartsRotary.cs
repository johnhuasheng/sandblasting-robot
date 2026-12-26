// PSR-440 旋转喷砂头模块（V2.0，替代 PSR-400 横移往复式喷头）
// 坐标与整机一致：X 向右（工具侧）、Y 沿闸门向上、Z 垂直闸门向外；闸门面 Z=0。
// 零件按“建模坐标”建模：喷头轴线在 X=520；装配时悬臂梁以后的零件整体平移 DX=+40，实际喷头轴线 X=560
// （回收罩外径 500，左缘 X=310，让开快换座与立柱）。两个喷嘴落点圆半径 100 / 160 mm（rotary_design.py）。
// 切除方向约定：Cut 默认朝基准面法向的反方向；在“实体起始面”上开孔用 reverse=true。
using System;
using System.Collections.Generic;

public static class Rotary
{
    public const string SUB = "PSR-440 旋转喷头模块";
    public const double CX = 520, CY = 0;          // 建模坐标下的喷头轴线
    public const double DX = 40;                   // 装配平移量 → 实际轴线 X = 560
    public const double ZB = 450;                  // B 轴高度（轴线沿 X，过 Y=0）
    public const double A1 = 15.3, A2 = 24.4;      // 喷嘴外倾角
    public const double R1 = 40, R2 = 60;          // 喷嘴出口所在转盘半径
    public const double Z1 = 216.5, Z2 = 218.0;    // 喷嘴出口高度（≈ 喷距 217）
    public static readonly double[] GunX = { 355, 465, 575, 685 };   // 涂装四枪排喷枪位置（建模坐标）

    static void RevAxis(Part p, params double[] zr)
    {
        p.Sketch(p.OffsetPlane(p.Right, CX));
        p.CLine(-100, CY, -800, CY);
        var pts = new double[zr.Length];
        for (int i = 0; i < zr.Length; i += 2) { pts[i] = -zr[i]; pts[i + 1] = CY + zr[i + 1]; }
        p.Poly(pts);
        p.EndSketch(); p.Revolve();
    }

    static void HolesZ(Part p, double z, double depth, bool reverse, double d, params double[] xy)
    {
        p.Sketch(p.OffsetPlane(p.Front, z));
        for (int i = 0; i < xy.Length; i += 2) p.Circle(xy[i], xy[i + 1], d);
        p.EndSketch(); p.Cut(depth, false, reverse);
    }

    static double[] Ring(double r, double start, int n)
    {
        var a = new List<double>();
        for (int k = 0; k < n; k++) { double t = SW.R(start + 360.0 * k / n); a.Add(CX + r * Math.Cos(t)); a.Add(CY + r * Math.Sin(t)); }
        return a.ToArray();
    }

    // 441 立柱（贴快换盘-公，X 279..299；下部让开两只星形把手）
    public static string Riser()
    {
        var p = new Part("PSR-441", "喷头立柱");
        var px = p.OffsetPlane(p.Right, 279);
        p.Sketch(px); p.Poly(-120, -82, -120, -14, -200, -14, -200, 30, -580, 30, -580, -82); p.EndSketch(); p.Extrude(12);
        p.Sketch(px); p.RoundRect(-420, -38, 160, 60, 10); p.RoundRect(-270, -48, 70, 50, 8); p.EndSketch(); p.Cut(12, false, true);
        p.Sketch(px); foreach (double y in new double[] { -70, -25 }) foreach (double z in new double[] { 142, 173 }) p.Circle(-z, y, 5.5); p.EndSketch(); p.Cut(12, false, true);
        p.Sketch(px); foreach (double y in new double[] { -18, 18 }) foreach (double z in new double[] { 515, 565 }) p.Circle(-z, y, 6.6); p.EndSketch(); p.Cut(12, false, true);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "12 mm 板，460×112，两处减重窗", "6061-T6", "下端 4×M5 接快换盘-公（避开星形把手），上端 4×M6 接悬臂梁");
    }

    // 442 悬臂梁（矩形管 60×80×5，X 299..650）
    public static string Arm()
    {
        var p = new Part("PSR-442", "悬臂梁");
        var px = p.OffsetPlane(p.Right, 291);
        p.Sketch(px); p.Rect(-580, -30, -500, 30); p.EndSketch(); p.Extrude(359);
        p.Sketch(px); p.Rect(-575, -25, -505, 25); p.EndSketch(); p.Cut(359, false, true);
        p.Material("6061-T6 (SS)"); p.Color(Col.Alu);
        return p.Save(SUB, "矩形管 60×80×5，L359", "6061-T6", "两端焊端板（简化为通孔管）；喷砂反冲弯矩恒定约 35 N·m，不交变");
    }

    // 443 Z 轴丝杆模组（建模 X 610..650，Z 350..600）
    public static string ZBody()
    {
        var p = new Part("PSR-443", "Z轴丝杆模组");
        var px = p.OffsetPlane(p.Right, 610);
        p.Sketch(px); p.Rect(-600, -25, -350, 25); p.EndSketch(); p.Extrude(40);
        p.Sketch(px); p.Rect(-595, -17, -355, 17); p.EndSketch(); p.Cut(12, false, true);
        p.Sketch(px); foreach (double y in new double[] { -21, 21 }) foreach (double z in new double[] { 515, 565 }) p.Circle(-z, y, 5); p.EndSketch(); p.Cut(40, false, true);
        var py = p.OffsetPlane(p.Top, 25);
        p.Sketch(py); foreach (double z in new double[] { 380, 420 }) p.Circle(630, -z, 4); p.EndSketch(); p.Cut(10);
        p.Material("6061-T6 (SS)"); p.Color(Col.Alu);
        return p.Save(SUB, "SFU1204 丝杆滑台 50×40×250，行程 120", "铝型材 + 滚珠丝杆", "外购件简化；喷距调整、喷条带两端时抬罩");
    }

    // 444 Z 轴电机（局部：安装面中心为原点，轴线 +Z）
    public static string ZMotor()
    {
        var p = new Part("PSR-444", "Z轴JGB37有刷电机");
        p.Sketch(p.Front); p.Circle(0, 0, 37); p.EndSketch(); p.Extrude(26);
        var pz = p.OffsetPlane(p.Front, 26);
        p.Sketch(pz); p.Circle(0, 0, 35); p.EndSketch(); p.Extrude(42);
        var pz2 = p.OffsetPlane(p.Front, 68);
        p.Sketch(pz2); p.Circle(0, 0, 28); p.EndSketch(); p.Extrude(12);
        p.Material("#电机组件(等效)"); p.Color(Col.Black);
        return p.Save(SUB, "JGB37-3530 24V 有刷减速电机，带霍尔编码器", "外购", "Z 轴驱动；简化外形");
    }

    // 445 Z 轴滑块（建模 X 598..610，显示中位 Z 400..490）
    public static string ZSlider()
    {
        var p = new Part("PSR-445", "Z轴滑块");
        var px = p.OffsetPlane(p.Right, 598);
        p.Sketch(px); p.Rect(-490, -35, -400, 35); p.EndSketch(); p.Extrude(12);
        HolesZ(p, 490, 10, false, 4, 604, -22, 604, 22);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "70×90×12", "6061-T6", "背面接丝杆螺母，顶面 2×M4 接 B 轴电机座");
    }

    // 466 B 轴电机座（L 形：竖板贴电机输出端面 X 560..568，顶板压在滑块顶面 Z 490..498）
    public static string BMotorSeat()
    {
        var p = new Part("PSR-466", "B轴电机座");
        var px = p.OffsetPlane(p.Right, 560);
        p.Sketch(px); p.Rect(-496, -35, -418, 35); p.EndSketch(); p.Extrude(8);
        p.Sketch(px); p.Circle(-ZB, 0, 24); foreach (double y in new double[] { -18, 18 }) foreach (double z in new double[] { 435, 465 }) p.Circle(-z, y, 4.5); p.EndSketch(); p.Cut(8, false, true);
        var pz = p.OffsetPlane(p.Front, 490);
        p.Sketch(pz); p.Rect(568, -35, 610, 35); p.EndSketch(); p.Extrude(6);
        HolesZ(p, 490, 6, true, 4.5, 604, -22, 604, 22);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "L 形 8 mm 板", "6061-T6", "竖板 4×M4 接 5840 电机输出端面，顶板 2×M4 接 Z 轴滑块");
    }

    // 446 B 轴吊架（随 B 轴俯仰；竖板 X 545..557 + 底法兰压在喷头安装板上）
    public static string Yoke()
    {
        var p = new Part("PSR-446", "B轴吊架");
        var px = p.OffsetPlane(p.Right, 545);
        p.Sketch(px); p.Poly(-412, -14, -470, -14, -485, -8, -485, 8, -470, 14, -412, 14); p.EndSketch(); p.Extrude(12);
        p.Sketch(px); p.Circle(-ZB, 0, 8); p.EndSketch(); p.Cut(12, false, true);
        var pz = p.OffsetPlane(p.Front, 410);
        p.Sketch(pz); p.Rect(545, -50, 560, 50); p.EndSketch(); p.Extrude(8);
        HolesZ(p, 410, 8, true, 5.5, 552, -40, 552, 40, 552, -20, 552, 20);
        p.Material("6061-T6 (SS)"); p.Color(Col.Orange);
        return p.Save(SUB, "28×12 竖杆 + 8 mm 法兰", "6061-T6", "B 轴输出轴 Φ8 平键连接；法兰 2×M5 固定喷头安装板（涂装时固定三枪排）");
    }

    // 447 喷头安装板（Z 400..410）
    public static string HeadPlate()
    {
        var p = new Part("PSR-447", "喷头安装板");
        var pz = p.OffsetPlane(p.Front, 400);
        p.Sketch(pz); p.RoundRect(460, 0, 200, 100, 12); p.EndSketch(); p.Extrude(10);
        p.Sketch(pz);
        p.Circle(CX, CY, 34);
        var r = Ring(52, 0, 3); for (int i = 0; i < r.Length; i += 2) p.Circle(r[i], r[i + 1], 5.5);
        foreach (double dx in new double[] { -18, 18 }) foreach (double dy in new double[] { -18, 18 }) p.Circle(390 + dx, dy, 5.5);
        foreach (double y in new double[] { -40, 40 }) p.Circle(552, y, 5);
        p.EndSketch(); p.Cut(10, false, true);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "200×100×10", "6061-T6", "上面接 B 轴吊架与旋转接头，下面经支柱吊主轴箱和倒装电机");
    }

    // 448 主轴箱（不转；Z 312..378，下法兰接回收罩，上法兰接 3 根支柱）
    public static string Housing()
    {
        var p = new Part("PSR-448", "主轴箱");
        RevAxis(p, 312, 27.5, 312, 70, 318, 70, 318, 45, 372, 45, 372, 60, 378, 60, 378, 27.5);
        HolesZ(p, 312, 6, true, 5.5, Ring(62, 30, 6));
        HolesZ(p, 372, 6, true, 5.5, Ring(52, 0, 3));
        p.Material("6061-T6 (SS)"); p.Color(Col.Alu);
        return p.Save(SUB, "Φ90×66，下法兰 Φ140，上法兰 Φ120", "6061-T6", "内装两盘 6006-2RS；下法兰 6×M5 接回收罩");
    }

    // 449 主轴（空心，旋转；Z 305..470，下端法兰与转盘连接）
    public static string Spindle()
    {
        var p = new Part("PSR-449", "空心主轴");
        RevAxis(p, 305, 7, 305, 23, 311, 23, 311, 15, 470, 15, 470, 7);
        HolesZ(p, 305, 6, true, 5, CX - 17.5, CY, CX + 17.5, CY);
        p.Material("AISI 304"); p.Color(Col.Steel);
        return p.Save(SUB, "Φ30 空心轴，内孔 Φ14", "304 不锈钢（内衬聚氨酯耐磨管）", "磨料气流从中心孔进入转盘");
    }

    // 450 转盘（旋转；Z 290..305，Φ150）
    public static string Disc()
    {
        var p = new Part("PSR-450", "喷嘴转盘");
        RevAxis(p, 290, 0, 290, 75, 300, 75, 305, 60, 305, 15, 300, 15, 300, 0);
        HolesZ(p, 290, 15, true, 5.5, CX - 17.5, CY, CX + 17.5, CY);
        p.Material("6061-T6 (SS)"); p.Color(Col.Orange);
        return p.Save(SUB, "Φ150×15", "6061-T6", "内部分流道把磨料分到两个喷嘴（喷嘴螺纹旋入转盘底面）");
    }

    // 451 碳化硼小喷嘴（局部：出口在原点，轴线 +Z，长 72）
    public static string Nozzle()
    {
        var p = new Part("PSR-451", "碳化硼小喷嘴");
        p.Sketch(p.Right);
        p.CLine(10, 0, -90, 0);
        p.Poly(0, 3.5, 0, 11, -45, 11, -45, 15, -72, 15, -72, 6, -40, 2.8, -8, 3.5);
        p.EndSketch(); p.Revolve();
        p.Material("#碳化硼 B4C"); p.Color(Col.Black);
        return p.Save(SUB, "B4C 文丘里喷嘴，喉径 Φ5.6，长 72", "碳化硼 / 铝外套", "两只喉部面积之和与原 Φ8 喷嘴相同，耗气量不变；寿命约 750 h");
    }

    // 452 磨料旋转接头（Z 410..470，侧向进砂口朝 -X）
    public static string Union()
    {
        var p = new Part("PSR-452", "磨料旋转接头");
        RevAxis(p, 410, 16, 410, 20, 470, 20, 470, 16);
        var px = p.OffsetPlane(p.Right, 425);
        p.Sketch(px); p.Circle(-448, 0, 34); p.EndSketch(); p.Extrude(80);
        p.Sketch(px); p.Circle(-448, 0, 22); p.EndSketch(); p.Cut(80, false, true);
        p.Material("AISI 304"); p.Color(Col.Steel);
        return p.Save(SUB, "Φ40 旋转接头 + 1\" 进砂口", "304 不锈钢 / 碳化钨密封环", "易损件：密封环约 500 h 更换");
    }

    // 453 旋转电机（倒装有刷减速电机，局部：法兰面在原点，机身向 -Z，输出轴 +Z）
    public static string SpinMotor()
    {
        var p = new Part("PSR-453", "旋转有刷减速电机");
        var pz = p.OffsetPlane(p.Front, -80);
        p.Sketch(pz); p.Circle(0, 0, 52); p.EndSketch(); p.Extrude(80);
        p.Sketch(p.Front); p.Circle(0, 0, 10); p.EndSketch(); p.Extrude(18);
        p.Material("#电机组件(等效)"); p.Color(Col.Black);
        return p.Save(SUB, "52ZYT 24V 有刷电机 + 行星减速 i=50，60 r/min，额定 6 N·m", "外购", "带霍尔编码器，监测转速（卡死报警）");
    }

    // 454/455 同步带轮（局部：轮宽中心在原点，轴线 Z）
    public static string Pulley(bool big)
    {
        var p = new Part(big ? "PSR-454" : "PSR-455", big ? "主轴同步带轮" : "电机同步带轮");
        double d = big ? 56 : 40, b = 15;
        var pz = p.OffsetPlane(p.Front, -b / 2);
        p.Sketch(pz); p.Circle(0, 0, d); p.Circle(0, 0, big ? 30 : 10); p.EndSketch(); p.Extrude(b);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, big ? "HTD5M 36 齿" : "HTD5M 25 齿", "6061-T6", "");
    }

    // 456 同步带（简化为两段直线带）
    public static string Belt()
    {
        var p = new Part("PSR-456", "同步带HTD5M");
        var pz = p.OffsetPlane(p.Front, 383);
        p.Sketch(pz); p.Poly(390, 21, 520, 29, 520, 31, 390, 23); p.EndSketch(); p.Extrude(15);
        p.Sketch(pz); p.Poly(390, -21, 520, -29, 520, -31, 390, -23); p.EndSketch(); p.Extrude(15);
        p.Material("#聚氨酯 PU (邵氏A90)"); p.Color(Col.Black);
        return p.Save(SUB, "HTD5M-15，节长约 360", "氯丁橡胶 + 玻纤", "简化为两段直线带");
    }

    // 457 支柱（局部：轴线 Z，长 22，两端 M5 内螺纹）
    public static string Post()
    {
        var p = new Part("PSR-457", "吊装支柱");
        p.Sketch(p.Front); p.Polygon(0, 0, 8, 6, 0); p.Circle(0, 0, 5); p.EndSketch(); p.Extrude(22);
        p.Material("AISI 304"); p.Color(Col.Steel);
        return p.Save(SUB, "M5 六角隔离柱 对边 8×22", "304 不锈钢", "主轴箱 3 根、电机 4 根");
    }

    // 458 回收罩（不转；PU 薄壳：圆筒 Z 30..232 + 锥顶到 Z 309，顶部方形法兰 Z 309..312）
    public static string Shroud()
    {
        var p = new Part("PSR-458", "回收罩");
        RevAxis(p, 30, 248, 30, 250, 232, 250, 309, 70, 309, 56, 307, 56, 307, 68, 230, 248);
        var pz = p.OffsetPlane(p.Front, 262);
        p.Sketch(pz); p.Circle(CX, 165, 76); p.Circle(CX, 165, 68); p.EndSketch(); p.Extrude(118);
        var pr = p.OffsetPlane(p.Front, 309);
        p.Sketch(pr); p.Rect(CX - 72, CY - 72, CX + 72, CY + 72); p.Circle(CX, CY, 112); p.EndSketch(); p.Extrude(3);
        HolesZ(p, 312, 6, false, 5.5, Ring(62, 30, 6));
        var px = p.OffsetPlane(p.Right, 760);
        p.Sketch(px); foreach (double y in new double[] { -6, 6 }) p.Circle(-170, y, 3); p.EndSketch(); p.Cut(15, false, true);
        p.Material("#聚氨酯 PU (邵氏A90)"); p.Color(Col.Yellow);
        return p.Save(SUB, "Φ500 PU 罩，壁厚 2，高 282", "聚氨酯（邵氏 A90，耐磨）", "罩内负压约 −2 kPa，吸走砂和锈渣；+Y 侧 Φ76 回收口；顶部方形法兰 6×M5 接主轴箱");
    }

    // 459 毛刷裙边（尼龙丝，Z 2..30）
    public static string Skirt()
    {
        var p = new Part("PSR-459", "毛刷裙边");
        RevAxis(p, 2, 245, 2, 252, 30, 252, 30, 245);
        p.Material("#PA66 尼龙"); p.Color(Col.Black);
        return p.Save(SUB, "Φ504/Φ490 条刷，刷毛长 28", "PA66 尼龙丝", "贴住闸门密封，越过 3 mm 焊缝时刷毛弯曲");
    }

    // 460 回收管接头（Φ76 软管接头，竖直向上）
    public static string VacFitting()
    {
        var p = new Part("PSR-460", "回收管接头");
        var pz = p.OffsetPlane(p.Front, 380);
        p.Sketch(pz); p.Circle(CX, 165, 82); p.Circle(CX, 165, 76); p.EndSketch(); p.Extrude(40);
        p.Material("6061-T6 (SS)"); p.Color(Col.Steel);
        return p.Save(SUB, "Φ76 软管快接", "6061-T6", "接回收软管（随脐带缆回到地面的旋风分离器）");
    }

    // 461 罩外激光测距（+X 侧）
    public static string Laser()
    {
        var p = new Part("PSR-461", "罩外激光测距");
        var px = p.OffsetPlane(p.Right, 772);
        p.Sketch(px); p.Rect(-190, -12, -150, 12); p.EndSketch(); p.Extrude(22);
        p.Sketch(px); foreach (double y in new double[] { -6, 6 }) p.Circle(-170, y, 3.4); p.EndSketch(); p.Cut(22, false, true);
        p.Material("#电子设备(等效)"); p.Color(Col.Black);
        return p.Save(SUB, "松下 HG-C1200（200±80 mm）", "外购", "测罩到闸门的距离，控制 Z 轴喷距；2×M3 固定在罩壁");
    }

    // 462 相机支架（固定在 Z 模组 +Y 面，伸到喷头后方 Y≈330）
    public static string CamBracket()
    {
        var p = new Part("PSR-462", "检测相机支架");
        var py = p.OffsetPlane(p.Top, 25);
        p.Sketch(py); p.Rect(615, -440, 645, -360); p.EndSketch(); p.Extrude(6);
        p.Sketch(py); foreach (double z in new double[] { 380, 420 }) p.Circle(630, -z, 4.5); p.EndSketch(); p.Cut(6, false, true);
        var pz = p.OffsetPlane(p.Front, 434);
        p.Sketch(pz); p.Rect(612, 25, 650, 350); p.EndSketch(); p.Extrude(6);
        p.Sketch(pz); p.RoundRect(631, 190, 22, 200, 8); foreach (double dx in new double[] { -8, 8 }) p.Circle(625 + dx, 330, 3.4); p.EndSketch(); p.Cut(6, false, true);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "6 mm 板焊接件", "6061-T6", "相机在喷头后方（已喷区域上方），不随 B 轴俯仰");
    }

    // 463 检测相机（局部：镜头端面中心在原点，光轴 -Z）
    public static string Camera()
    {
        var p = new Part("PSR-463", "海康MV-CS050检测相机");
        var pz = p.OffsetPlane(p.Front, 40);
        p.Sketch(pz); p.RectC(0, 0, 29, 29); p.EndSketch(); p.Extrude(42);
        p.Sketch(pz); p.Circle(0, 0, 30); p.EndSketch(); p.Extrude(40, false, true);
        HolesZ(p, 82, 5, false, 3, -8, 0, 8, 0);
        p.Material("#电子设备(等效)"); p.Color(Col.Black);
        return p.Save(SUB, "海康 MV-CS050-10GC 500 万彩色 GigE + 8 mm 镜头", "外购", "除锈质量检测；简化外形；顶面 2×M3");
    }

    // 464 环形光源（局部：轴线 Z）
    public static string RingLight()
    {
        var p = new Part("PSR-464", "环形LED光源");
        p.Sketch(p.Front); p.Circle(0, 0, 76); p.Circle(0, 0, 32); p.EndSketch(); p.Extrude(12);
        p.Material("#电子设备(等效)"); p.Color(Col.White);
        return p.Save(SUB, "Φ76/Φ32 白光环形光源 24V", "外购", "套在镜头上");
    }

    // 465 气刀（相机前方吹掉浮尘）
    public static string AirKnife()
    {
        var p = new Part("PSR-465", "气刀吹嘴");
        var pz = p.OffsetPlane(p.Front, 300);
        p.Sketch(pz); p.Circle(625, 280, 10); p.Circle(625, 280, 6); p.EndSketch(); p.Extrude(134);
        p.Material("黄铜"); p.Color(Col.Brass);
        return p.Save(SUB, "Φ10 铜管 + 扁口", "黄铜", "钎焊在相机支架上；喷砂后吹扫浮尘，为视觉检测做准备");
    }

    // ---------- 涂装状态：三枪排（替换旋转喷头，挂在 B 轴吊架法兰下） ----------
    public static string GunBar()
    {
        var p = new Part("PSR-470", "三枪排安装板");
        var pz = p.OffsetPlane(p.Front, 330);
        p.Sketch(pz); p.RoundRect(520, 0, 390, 60, 8); p.EndSketch(); p.Extrude(12);
        p.Sketch(pz); foreach (double x in GunX) p.Circle(x, 0, 16); p.EndSketch(); p.Cut(12, false, true);
        var pz2 = p.OffsetPlane(p.Front, 342);
        p.Sketch(pz2); p.Rect(545, -30, 560, 30); p.EndSketch(); p.Extrude(68);
        HolesZ(p, 410, 12, false, 5, 552, -20, 552, 20);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "390×60×12 + 立板", "6061-T6", "四支喷枪间距 110 mm，扇面沿 X；两端喷枪装小号 515 喷嘴（流量约 50%），与相邻条带端枪重叠羽化接缝，一趟涂 330 mm 条带");
    }

    // 471 自动无气喷枪（局部：喷嘴出口在原点，枪体向 +Z，高 122）
    public static string Gun()
    {
        var p = new Part("PSR-471", "自动无气喷枪");
        p.Sketch(p.Front); p.RoundRect(0, 0, 40, 12, 5); p.EndSketch(); p.Extrude(10);
        var pz = p.OffsetPlane(p.Front, 10);
        p.Sketch(pz); p.Circle(0, 0, 15); p.EndSketch(); p.Extrude(40);
        var pz2 = p.OffsetPlane(p.Front, 50);
        p.Sketch(pz2); p.RoundRect(0, 0, 44, 36, 5); p.EndSketch(); p.Extrude(50);
        var pz3 = p.OffsetPlane(p.Front, 100);
        p.Sketch(pz3); p.Circle(0, 0, 30); p.EndSketch(); p.Extrude(22);
        p.Material("6061-T6 (SS)"); p.Color(Col.Black);
        return p.Save(SUB, "自动无气喷枪 25 MPa，气控开关 + 517 喷嘴（扇幅约 250 mm）", "外购", "简化外形；喷距约 210 mm");
    }
}
