// PSR-400 侧置柔性喷头模块（装于后半车架右侧板，可换装到左侧）
// 全部按整机坐标建模（显示姿态：滑块居中，Z 轴中位，A/B 轴 0°）
// 腕部中心 W = (605, 150, 280)；A 轴沿 Y 过 (X605,Z280)，B 轴沿 X 过 (Y150,Z280)
using System;

public static class Tool
{
    const string SUB = "PSR-400 喷头模块";
    public const double WX = 605, WY = 150, WZ = 280;

    // 401 工具安装座（L 形，贴侧板外侧面 X=183）
    public static string Seat()
    {
        var p = new Part("PSR-401", "工具安装座");
        var py = p.OffsetPlane(p.Top, -88);
        p.Sketch(py);
        p.Poly(183, -45, 195, -45, 195, -135, 255, -135, 255, -185, 183, -185);
        p.EndSketch(); p.Extrude(72);
        var px = p.OffsetPlane(p.Right, 195);
        p.Sketch(px); foreach (double y in new double[] { -25, -70 }) foreach (double z in new double[] { 60, 110 }) p.Circle(-z, y, 6.6); p.EndSketch(); p.Cut(12);
        p.Sketch(px); foreach (double y in new double[] { -25, -70 }) foreach (double z in new double[] { 60, 110 }) p.Circle(-z, y, 11); p.EndSketch(); p.Cut(6.5);
        var pe = p.OffsetPlane(p.Right, 255);
        p.Sketch(pe); foreach (double y in new double[] { -80, -22 }) foreach (double z in new double[] { 140, 180 }) p.Circle(-z, y, 6); p.EndSketch(); p.Cut(15);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "L 形座 72×75×140", "6061-T6", "4×M6 固定于侧板工具安装孔；左右侧板均预留安装孔");
    }

    // 402/403 快换盘（YZ 平面板，120×75）
    static string QcPlate(bool female)
    {
        var p = new Part(female ? "PSR-402" : "PSR-403", female ? "快换盘-母" : "快换盘-公");
        double x0 = female ? 255 : 267;
        var px = p.OffsetPlane(p.Right, x0);
        p.Sketch(px); p.Rect(-195, -107.5, -120, 12.5); p.EndSketch(); p.Extrude(12);
        var px2 = p.OffsetPlane(p.Right, x0 + 12);
        p.Sketch(px2);
        p.Circle(-157.5, -47.5, 16);                         // GX16 航插
        p.Circle(-157.5, -70, 8); p.Circle(-157.5, -25, 8); // 定位销孔
        p.Circle(-157.5, -97, female ? 6 : 6.6); p.Circle(-157.5, 2, female ? 6 : 6.6);  // 把手螺钉
        if (female) foreach (double y in new double[] { -80, -22 }) foreach (double z in new double[] { 140, 180 }) p.Circle(-z, y, 6.6);
        else foreach (double y in new double[] { -70, -25 }) foreach (double z in new double[] { 142, 173 }) p.Circle(-z, y, 5.5);
        p.EndSketch(); p.Cut(12);
        // 沉头（朝向对接面 X=267）：母盘为 M6，公盘为 M5
        double face = 267, rr = female ? 6.7 : 5.6;
        double[] ys = female ? new double[] { -80, -22 } : new double[] { -70, -25 };
        double[] zs = female ? new double[] { 140, 180 } : new double[] { 142, 173 };
        foreach (double z in zs)
            foreach (double y in ys)
            {
                var pz = p.OffsetPlane(p.Front, z);
                p.Sketch(pz);
                p.CLine(face - 20, y, face + 20, y);
                double dir = female ? 1 : -1;   // 母盘沉头在 +X 面(267)，公盘沉头在 -X 面(267)
                p.Poly(face + 0.01 * dir, y, face + 0.01 * dir, y + rr, face - rr * dir, y);
                p.EndSketch(); p.Revolve(360, true);
            }
        p.Material("6061-T6 (SS)"); p.Color(female ? Col.Orange : Col.Yellow);
        return p.Save(SUB, "120×75×12", "6061-T6 硬质阳极", female ? "车体侧；2 个 Φ8 定位销孔 + 2 个 M6 把手螺纹孔 + GX16 航插" : "模块侧；压装 2 个 Φ8 定位销");
    }
    public static string QcFemale() { return QcPlate(true); }
    public static string QcMale() { return QcPlate(false); }

    // 定位销 GB/T 119.1 Φ8×20（轴线 X）
    public static string Dowel()
    {
        var p = new Part("GBT119.1", "8x20");
        p.Sketch(p.Front); p.CLine(-5, 0, 30, 0); p.Poly(0, 0, 0, 3.5, 0.5, 4, 19.5, 4, 20, 3.5, 20, 0); p.EndSketch(); p.Revolve();
        p.Material("合金钢"); p.Color(Col.Steel);
        return p.Save("标准件", "GB/T 119.1 Φ8m6×20", "淬硬钢", "圆柱销");
    }

    // 星形把手螺钉 M6×25（局部 -Y 旋入，原点在支承面）
    public static string Knob()
    {
        var p = new Part("JBT7271.3", "M6x25");
        p.Sketch(p.Top); p.Circle(0, 0, 25); p.EndSketch(); p.Extrude(16);
        p.Sketch(p.Top);
        for (int i = 0; i < 5; i++) { double a = SW.R(72 * i + 36); p.Circle(14 * Math.Cos(a), 14 * Math.Sin(a), 8); }
        p.EndSketch(); p.Cut(0, true);
        p.Sketch(p.Front); p.CLine(0, -30, 0, 5); p.Poly(0, 0, 3, 0, 3, -24.5, 2.5, -25, 0, -25); p.EndSketch(); p.Revolve();
        p.Material("ABS"); p.Color(Col.Black);
        return p.Save("标准件", "星形把手 M6×25（JB/T 7271.3 型）", "PA 把手 + 钢螺杆", "快换盘手动锁紧");
    }

    // 404 直线模组型材（60×45，X 299..919）
    public static string ModuleBody()
    {
        var p = new Part("PSR-404", "同步带模组型材");
        var px = p.OffsetPlane(p.Right, 299);
        p.Sketch(px);
        // Right 面草图：sx=-Z, sy=Y；外形 Y -80..-20，Z 135..180，+Y 面开 30 宽导轨槽
        p.Poly(-135, -80, -135, -20, -142.5, -20, -142.5, -24, -172.5, -24, -172.5, -20, -180, -20, -180, -80);
        p.EndSketch(); p.Extrude(620);
        p.Sketch(px); p.RoundRect(-157.5, -52, 37, 48, 4); p.EndSketch(); p.Cut(620, false, true);   // 优化：按真实型材壁厚 4 mm 掏空
        p.Material("6063-T6"); p.Color(Col.Alu);
        return p.Save(SUB, "60×45 铝型材 L620，有效行程 500", "6063-T6", "外购同步带直线模组的简化型材，内含 HTD3M-15 同步带");
    }

    public static string ModuleEnd(bool drive)
    {
        var p = new Part(drive ? "PSR-405" : "PSR-406", drive ? "模组端座-内端" : "模组端座-外端(驱动)");
        double x0 = drive ? 279 : 919;
        var px = p.OffsetPlane(p.Right, x0);
        p.Sketch(px); p.Rect(-180, -80, -135, -20); p.EndSketch(); p.Extrude(20);
        if (drive)
        {
            var pr = p.OffsetPlane(p.Right, x0);
            p.Sketch(pr); foreach (double y in new double[] { -70, -25 }) foreach (double z in new double[] { 142, 173 }) p.Circle(-z, y, 5); p.EndSketch(); p.Cut(12, false, true);
        }
        p.Material("6061-T6 (SS)"); p.Color(Col.Black);
        return p.Save(SUB, "60×45×20", "6061-T6 黑色阳极", drive ? "内装从动带轮与张紧；端面 4×M5 接快换盘-公" : "内装主动带轮，顶部立装驱动电机");
    }

    // 407 模组滑块（位于型材 +Y 面）
    public static string Carriage()
    {
        var p = new Part("PSR-407", "模组滑块");
        var py = p.OffsetPlane(p.Top, -24);
        p.Sketch(py); p.Rect(560, -172.5, 650, -142.5); p.EndSketch(); p.Extrude(4);   // 嵌入导轨槽的凸台
        var py1 = p.OffsetPlane(p.Top, -20);
        p.Sketch(py1); p.Rect(560, -183, 650, -132); p.EndSketch(); p.Extrude(12);
        var py2 = p.OffsetPlane(p.Top, -8);
        p.Sketch(py2); foreach (double x in new double[] { 575, 635 }) foreach (double z in new double[] { 140, 175 }) p.Circle(x, -z, 5); p.EndSketch(); p.Cut(10);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "90×51", "6061-T6", "显示位置：行程中点");
    }

    // 408 GP42 行星减速有刷电机（立式装于驱动端座顶部，轴线 Z）
    public static string YMotor()
    {
        var p = new Part("PSR-408", "GP42行星有刷电机");
        p.Sketch(p.Front); p.RectC(929, -50, 42, 42); p.EndSketch(); p.ExtrudeFrom(180, 8);
        var pz = p.OffsetPlane(p.Front, 188);
        p.Sketch(pz); p.Circle(929, -50, 42); p.EndSketch(); p.Extrude(45);
        var pz2 = p.OffsetPlane(p.Front, 233);
        p.Sketch(pz2); p.Circle(929, -50, 36); p.EndSketch(); p.Extrude(60);
        var pz3 = p.OffsetPlane(p.Front, 293);
        p.Sketch(pz3); p.Circle(929, -50, 30); p.EndSketch(); p.Extrude(18);
        p.Sketch(pz); foreach (double dx in new double[] { -17, 17 }) foreach (double dy in new double[] { -17, 17 }) p.Circle(929 + dx, -50 + dy, 3.4); p.EndSketch(); p.Cut(8);
        p.Material("#电机组件(等效)"); p.Color(Col.Black);
        return p.Save(SUB, "GP42 行星减速 + 36 有刷电机 24V 40W，i=5，带霍尔编码器", "外购", "Y 轴横移/摆扫驱动，立装于模组外端；简化外形");
    }

    // 409 Z 轴连接板（XZ 平面，Y -8..2）
    public static string ZAdapter()
    {
        var p = new Part("PSR-409", "Z轴连接板");
        var py = p.OffsetPlane(p.Top, -8);
        p.Sketch(py); p.Rect(555, -300, 655, -130); p.EndSketch(); p.Extrude(10);
        var py2 = p.OffsetPlane(p.Top, 2);
        p.Sketch(py2);
        foreach (double x in new double[] { 575, 635 }) foreach (double z in new double[] { 140, 175 }) p.Circle(x, -z, 5.5);
        foreach (double x in new double[] { 590, 620 }) foreach (double z in new double[] { 200, 280 }) p.Circle(x, -z, 5.5);
        p.RoundRect(605, -240, 40, 40, 5);
        p.EndSketch(); p.Cut(10);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "100×170×10", "6061-T6", "滑块与 Z 轴丝杆模组之间的转接板");
    }

    // 410 Z 轴丝杆模组（SFU1204，行程 150，简化）
    public static string ZBody()
    {
        var p = new Part("PSR-410", "Z轴丝杆模组");
        var py = p.OffsetPlane(p.Top, 2);
        p.Sketch(py); p.Rect(580, -410, 630, -150); p.EndSketch(); p.Extrude(40);
        var py2 = p.OffsetPlane(p.Top, 42);
        p.Sketch(py2); p.Rect(588, -405, 622, -155); p.EndSketch(); p.Cut(14);
        p.Sketch(py2); foreach (double x in new double[] { 590, 620 }) foreach (double z in new double[] { 200, 280 }) p.Circle(x, -z, 5); p.EndSketch(); p.Cut(40);
        p.Material("6061-T6 (SS)"); p.Color(Col.Alu);
        return p.Save(SUB, "SFU1204 丝杆滑台 50×40×260，行程 150", "铝型材 + 滚珠丝杆", "外购件简化；喷距调整 150–300 mm");
    }

    // 411 Z 轴电机 JGB37（顶置，轴线 Z）
    public static string ZMotor()
    {
        var p = new Part("PSR-411", "JGB37有刷电机");
        var pz = p.OffsetPlane(p.Front, 410);
        p.Sketch(pz); p.Circle(605, 22, 37); p.EndSketch(); p.Extrude(26);
        var pz2 = p.OffsetPlane(p.Front, 436);
        p.Sketch(pz2); p.Circle(605, 22, 35); p.EndSketch(); p.Extrude(42);
        var pz3 = p.OffsetPlane(p.Front, 478);
        p.Sketch(pz3); p.Circle(605, 22, 28); p.EndSketch(); p.Extrude(12);
        p.Material("#电机组件(等效)"); p.Color(Col.Black);
        return p.Save(SUB, "JGB37-3530 24V 有刷减速电机，带霍尔编码器", "外购", "Z 轴喷距驱动；简化外形");
    }

    // 412 Z 轴滑块（随丝杆上下，显示在中位）
    public static string ZSlider()
    {
        var p = new Part("PSR-412", "Z轴滑块");
        var py = p.OffsetPlane(p.Top, 30);
        p.Sketch(py); p.Rect(590, -335, 620, -230); p.EndSketch(); p.Extrude(12);
        var py2 = p.OffsetPlane(p.Top, 42);
        p.Sketch(py2); p.Rect(580, -335, 630, -230); p.EndSketch(); p.Extrude(12);
        var py3 = p.OffsetPlane(p.Top, 54);
        p.Sketch(py3); p.Circle(590, -236, 5); p.Circle(620, -236, 5); p.Circle(583, -329, 5); p.Circle(627, -329, 5); p.EndSketch(); p.Cut(10);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "50×105×12", "6061-T6", "显示位置：行程中位");
    }

    // 413 A 轴电机座（U 形框：背板贴 Z 滑块，前板固定电机输出端面）
    public static string ASeat()
    {
        var p = new Part("PSR-413", "A轴电机座");
        var py = p.OffsetPlane(p.Top, 54);
        p.Sketch(py); p.Rect(570, -335, 640, -230); p.EndSketch(); p.Extrude(6);
        var py1 = p.OffsetPlane(p.Top, 60);
        p.Sketch(py1); p.Rect(570, -320, 578, -240); p.Rect(632, -320, 640, -240); p.EndSketch(); p.Extrude(30);
        var py2 = p.OffsetPlane(p.Top, 90);
        p.Sketch(py2); p.Rect(570, -320, 640, -240); p.EndSketch(); p.Extrude(6);
        p.Sketch(py); p.Circle(590, -236, 5.5); p.Circle(620, -236, 5.5); p.Circle(583, -329, 5.5); p.Circle(627, -329, 5.5); p.EndSketch(); p.Cut(6, false, true);
        var py3 = p.OffsetPlane(p.Top, 96);
        p.Sketch(py3); p.Circle(WX, -WZ, 23); foreach (double x in new double[] { 590, 620 }) foreach (double z in new double[] { 262, 298 }) p.Circle(x, -z, 4.5); p.EndSketch(); p.Cut(6);
        var ps = p.OffsetPlane(p.Right, 640);
        p.Sketch(ps); p.Circle(-300, 68, 3); p.Circle(-300, 82, 3); p.EndSketch(); p.Cut(8);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "U 形框 70×105×42", "6061-T6", "背板 4×M5 固定于 Z 滑块；前板 4×M4 固定 A 轴电机输出端面；+X 侧板 2×M3 装相机支架");
    }

    // 414 5840-31ZY 蜗轮蜗杆有刷电机（局部：箱体 x40×y30×z58，输出轴沿 +Y，原点在输出轴根部中心）
    public static string WormMotor()
    {
        var p = new Part("PSR-414", "5840蜗轮蜗杆电机");
        var py = p.OffsetPlane(p.Top, -30);
        p.Sketch(py); p.RectC(0, 0, 40, 58); p.EndSketch(); p.Extrude(30);
        var pz = p.OffsetPlane(p.Front, 29);
        p.Sketch(pz); p.Circle(0, -15, 29); p.EndSketch(); p.Extrude(55);
        p.Sketch(p.Top); p.Circle(0, 0, 8); p.EndSketch(); p.Extrude(28);
        p.Sketch(p.Top); p.Circle(0, 0, 22); p.EndSketch(); p.Extrude(2);
        p.Sketch(p.Top); foreach (double x in new double[] { -15, 15 }) foreach (double z in new double[] { -18, 18 }) p.Circle(x, z, 4); p.EndSketch(); p.Cut(8);
        p.Material("#电机组件(等效)"); p.Color(Col.Black);
        return p.Save(SUB, "5840-31ZY 24V 有刷蜗轮蜗杆减速电机，≤10 r/min 低速型，额定扭矩 ≥5 N·m，输出轴 Φ8，自锁", "外购", "A/B 腕部各 1 台；校核需求扭矩 3.7–4.1 N·m；输出端加装 AS5048A 绝对编码器");
    }

    // 415 A 轴摆臂（L 形：背板 + 侧板）
    public static string AArm()
    {
        var p = new Part("PSR-415", "A轴摆臂");
        var py = p.OffsetPlane(p.Top, 110);
        p.Sketch(py); p.Rect(565, -305, 653, -255); p.EndSketch(); p.Extrude(8);
        var px = p.OffsetPlane(p.Right, 645);
        p.Sketch(px); p.Rect(-305, 118, -255, 190); p.EndSketch(); p.Extrude(8);
        var py2 = p.OffsetPlane(p.Top, 118);
        p.Sketch(py2); p.Circle(WX, -WZ, 8); p.EndSketch(); p.Cut(8);
        var px2 = p.OffsetPlane(p.Right, 653);
        p.Sketch(px2); p.Circle(-WZ, WY, 23); foreach (double y in new double[] { 135, 165 }) foreach (double z in new double[] { 262, 298 }) p.Circle(-z, y, 4.5); p.EndSketch(); p.Cut(8);
        p.Material("6061-T6 (SS)"); p.Color(Col.Orange);
        return p.Save(SUB, "L 形 8 mm 板", "6061-T6", "A 轴（偏摆）±60°，侧板上装 B 轴电机");
    }

    // 416 喷嘴夹座（B 轴输出）
    public static string Clamp()
    {
        var p = new Part("PSR-416", "喷嘴夹座");
        var pz = p.OffsetPlane(p.Front, 260);
        p.Sketch(pz); p.Rect(580, 120, 639, 180); p.Circle(WX, WY, 40.4); p.EndSketch(); p.Extrude(40);
        p.Sketch(pz); p.Rect(WX - 1.5, 110, WX + 1.5, WY - 15); p.EndSketch(); p.Cut(40, false, true);   // 夹紧开口
        var px2 = p.OffsetPlane(p.Right, 580);
        p.Sketch(px2); p.Circle(-280, 125, 5.5); p.EndSketch(); p.Cut(59, false, true);                    // 夹紧螺钉
        var px = p.OffsetPlane(p.Right, 639);
        p.Sketch(px); p.Circle(-WZ, WY, 8); p.EndSketch(); p.Cut(20);                                       // B 轴输出轴孔
        p.Sketch(px2); foreach (double y in new double[] { 142, 158 }) p.Circle(-284, y, 3); p.EndSketch(); p.Cut(8, false, true);
        p.Material("6061-T6 (SS)"); p.Color(Col.Orange);
        return p.Save(SUB, "59×60×40，夹持孔 Φ40", "6061-T6", "B 轴（俯仰）±60°；M5 螺钉夹紧喷嘴；-X 侧面装 HG-C1200 测距");
    }

    // 417 碳化硼文丘里短喷嘴（轴线 Z，出口向 -Z）
    public static string Nozzle()
    {
        var p = new Part("PSR-417", "碳化硼文丘里喷嘴");
        p.Sketch(p.OffsetPlane(p.Right, WX));
        // Right 面：sx=-Z, sy=Y；中心线沿 Z（sy=WY 水平线）
        p.CLine(-200, WY, -320, WY);
        double y = WY;
        p.Poly(-220, y + 6, -220, y + 18, -298, y + 20, -300, y + 20, -300, y + 9.5, -250, y + 4, -244, y + 4, -224, y + 6);
        p.EndSketch(); p.Revolve();
        p.Material("#碳化硼 B4C"); p.Color(Col.Black);
        return p.Save(SUB, "B4C 衬套 + 铝外套，喉径 Φ8，长 80，50mm 粗牙", "碳化硼 / 铝", "入口 Φ19 → 喉部 Φ8 → 出口 Φ12；寿命约 750 h");
    }

    // 418 喷嘴座（管接头，轴线 Z）
    public static string NozzleHolder()
    {
        var p = new Part("PSR-418", "喷嘴座管接头");
        p.Sketch(p.OffsetPlane(p.Right, WX));
        double y = WY;
        p.CLine(-290, y, -400, y);
        p.Poly(-300, y + 9.5, -300, y + 27.5, -345, y + 27.5, -345, y + 17, -380, y + 17, -380, y + 12.5, -345, y + 12.5, -330, y + 9.5);
        p.EndSketch(); p.Revolve();
        p.Material("6061-T6 (SS)"); p.Color(Col.Black);
        return p.Save(SUB, "Φ55，接 1\" 轻型喷砂管", "铝合金", "下端内螺纹接喷嘴，上端插管+卡箍");
    }

    // 419 HG-C1200 激光测距
    public static string Laser()
    {
        var p = new Part("PSR-419", "HG-C1200激光测距");
        var px = p.OffsetPlane(p.Right, 558);
        p.Sketch(px); p.Rect(-298, 138, -258, 162); p.EndSketch(); p.Extrude(22);
        var pxh = p.OffsetPlane(p.Right, 580);
        p.Sketch(pxh); p.Circle(-284, 142, 3.4); p.Circle(-284, 158, 3.4); p.EndSketch(); p.Cut(22);
        var pz = p.OffsetPlane(p.Front, 258);
        p.Sketch(pz); p.Circle(569, 145, 6); p.Circle(569, 155, 6); p.EndSketch(); p.Cut(1, false, true);
        p.Material("#电子设备(等效)"); p.Color(Col.Black);
        return p.Save(SUB, "松下 HG-C1200（200±80 mm）", "外购", "随喷嘴一起摆动，测量喷距");
    }

    // 420 相机支架（立板贴 A 轴电机座 +X 侧板，横臂伸到喷嘴前方 Y=230）
    public static string CamBracket()
    {
        var p = new Part("PSR-420", "检测相机支架");
        var px = p.OffsetPlane(p.Right, 640);
        p.Sketch(px); p.Rect(-386, 62, -290, 88); p.EndSketch(); p.Extrude(6);
        var pz = p.OffsetPlane(p.Front, 380);
        p.Sketch(pz); p.Poly(590, 200, 590, 250, 620, 250, 620, 200, 646, 140, 646, 62, 640, 62, 640, 140); p.EndSketch(); p.Extrude(6);
        var px2 = p.OffsetPlane(p.Right, 646);
        p.Sketch(px2); p.Circle(-300, 68, 3.4); p.Circle(-300, 82, 3.4); p.EndSketch(); p.Cut(6);
        var pz3 = p.OffsetPlane(p.Front, 386);
        p.Sketch(pz3); foreach (double x in new double[] { 598, 612 }) p.Circle(x, 230, 3.4); p.EndSketch(); p.Cut(6);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "6 mm 板焊接件", "6061-T6", "相机不随 A/B 轴摆动，始终垂直闸门拍摄");
    }

    // 421 检测工业相机 MV-CS050-10GC（镜头向 -Z，光轴 X605 Y230）
    public static string Camera()
    {
        var p = new Part("PSR-421", "海康MV-CS050相机");
        var pz = p.OffsetPlane(p.Front, 338);
        p.Sketch(pz); p.RectC(WX, 230, 29, 29); p.EndSketch(); p.Extrude(42);
        var pz2 = p.OffsetPlane(p.Front, 338);
        p.Sketch(pz2); p.Circle(WX, 230, 30); p.EndSketch(); p.Extrude(40, false, true);
        var pz3 = p.OffsetPlane(p.Front, 298);
        p.Sketch(pz3); p.Circle(WX, 230, 22); p.EndSketch(); p.Cut(2, false, true);
        p.Material("#电子设备(等效)"); p.Color(Col.Black);
        return p.Save(SUB, "海康 MV-CS050-10GC 500 万彩色 GigE + 8 mm 镜头", "外购", "除锈质量检测；简化外形");
    }

    // 422 环形 LED 光源（套在镜头外）
    public static string RingLight()
    {
        var p = new Part("PSR-422", "环形LED光源");
        var pz = p.OffsetPlane(p.Front, 288);
        p.Sketch(pz); p.Circle(WX, 230, 76); p.Circle(WX, 230, 32); p.EndSketch(); p.Extrude(12);
        p.Material("#电子设备(等效)"); p.Color(Col.White);
        return p.Save(SUB, "Φ76/Φ32 白光环形光源 24V", "外购", "恒定照明，消除日光影响");
    }

    // 423 气刀吹嘴（铜管，装于夹座 +Y 侧）
    public static string AirKnife()
    {
        var p = new Part("PSR-423", "气刀吹嘴");
        var pz = p.OffsetPlane(p.Front, 236);
        p.Sketch(pz); p.Circle(630, 188, 10); p.Circle(630, 188, 6); p.EndSketch(); p.Extrude(84);
        p.Sketch(pz); p.RectC(630, 188, 16, 4); p.EndSketch(); p.Extrude(6, false, true);
        p.Material("黄铜"); p.Color(Col.Brass);
        return p.Save(SUB, "Φ10 铜管 + 扁口", "黄铜", "关砂阀后吹扫浮尘，为视觉检测做准备");
    }

    public static string AirKnifeClip()
    {
        var p = new Part("PSR-424", "气刀管夹");
        var pz = p.OffsetPlane(p.Front, 270);
        p.Sketch(pz); p.Rect(620, 180, 638, 196); p.Circle(630, 188, 10.2); p.EndSketch(); p.Extrude(12);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "20×15×12", "6061-T6", "");
    }
}
