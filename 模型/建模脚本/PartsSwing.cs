// PSR-480 侧向摆臂伸缩喷头模块（V3：参考“喷嘴机器人3”视频的摆臂式，改为在车体侧面摆动）
// 坐标与整机一致：X 向右（工具侧）、Y 沿闸门向上、Z 垂直闸门向外；闸门面 Z=0。
// 摆动轴线垂直闸门，位于 (X345, Y0)；摆臂在平行闸门的平面内摆动：大面 ±70°，角落模式 ±110°（显示姿态 0°，臂指向 +X）。
// 两节伸缩臂：伸出量 0~400（显示 200），摆动中心到喷嘴 485~885 mm；臂端 B 轴俯仰 −60°~+110°（+ 为喷嘴朝臂外伸方向），双 B4C 喷嘴并排。
// 切除方向约定：Cut 默认朝基准面法向的反方向；在“实体起始面”上开孔用 reverse=true。
using System;
using System.Collections.Generic;

public static class Swing
{
    public const string SUB = "PSR-480 摆臂伸缩喷头模块";
    public const double PX = 345, PY = 0;           // 摆动轴线
    public const double WX = 1035, WZ = 402;        // 腕部 B 轴（沿 Y）位置，伸出量 200 时
    public static readonly double[] NozY = { -20, 50 };                // 两个喷嘴（并排，沿摆动切向）
    public static readonly double[] GunX = { 835, 935, 1035, 1135, 1235 };  // 涂装五枪排（沿臂向，间距 100）

    static void HolesZ(Part p, double z, double depth, bool reverse, double d, params double[] xy)
    {
        p.Sketch(p.OffsetPlane(p.Front, z));
        for (int i = 0; i < xy.Length; i += 2) p.Circle(xy[i], xy[i + 1], d);
        p.EndSketch(); p.Cut(depth, false, reverse);
    }

    static double[] B85()
    {
        var a = new List<double>();
        foreach (double ang in new double[] { 45, 135, 225, 315 }) { a.Add(PX + 85 * Math.Cos(ang * Math.PI / 180)); a.Add(PY + 85 * Math.Sin(ang * Math.PI / 180)); }
        return a.ToArray();
    }

    static void RevZ(Part p, double cx, double cy, params double[] zr)
    {
        p.Sketch(p.OffsetPlane(p.Right, cx));
        p.CLine(-100, cy, -800, cy);
        var pts = new double[zr.Length];
        for (int i = 0; i < zr.Length; i += 2) { pts[i] = -zr[i]; pts[i + 1] = cy + zr[i + 1]; }
        p.Poly(pts);
        p.EndSketch(); p.Revolve();
    }

    // 481 摆臂支座（立板贴快换盘-公 X 279..291 + 顶板 Z 300..312）
    public static string Base()
    {
        var p = new Part("PSR-481", "摆臂支座");
        var px = p.OffsetPlane(p.Right, 279);
        p.Sketch(px); p.Poly(-120, -82, -120, -14, -200, -14, -200, 30, -312, 30, -312, -82); p.EndSketch(); p.Extrude(12);
        p.Sketch(px); foreach (double y in new double[] { -70, -25 }) foreach (double z in new double[] { 142, 173 }) p.Circle(-z, y, 5.5); p.EndSketch(); p.Cut(12, false, true);
        var pz = p.OffsetPlane(p.Front, 300);
        p.Sketch(pz); p.Poly(279, -82, 279, 30, 300, 85, 430, 85, 430, -85, 300, -85); p.EndSketch(); p.Extrude(12);
        HolesZ(p, 300, 12, true, 6.6, B85());
        // 三角筋（YZ 面，Y=-60 处）
        var py = p.OffsetPlane(p.Top, -66);
        p.Sketch(py); p.Poly(291, -300, 291, -210, 370, -300); p.EndSketch(); p.Extrude(10);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "立板 12 + 顶板 12 + 筋板 10 焊接", "6061-T6", "下端 4×M5 接快换盘-公，顶板 4×M6 接回转减速机");
    }

    // 483 回转减速机（壳体不转；Φ150，Z 312..362，底法兰 Φ170）
    public static string SlewHousing()
    {
        var p = new Part("PSR-483", "回转减速机壳体");
        RevZ(p, PX, PY, 312, 32, 312, 95, 320, 95, 320, 75, 362, 75, 362, 32);
        HolesZ(p, 320, 8, false, 6.6, B85());
        // 蜗杆电机接口凸台（-Y 侧）
        var py = p.OffsetPlane(p.Top, -70);
        p.Sketch(py); p.Circle(PX, -340, 44); p.EndSketch(); p.Extrude(30, false, true);
        p.Sketch(p.OffsetPlane(p.Top, -100)); p.Circle(PX, -340, 12); p.EndSketch(); p.Cut(35, false, true);
        p.Material("6061-T6 (SS)"); p.Color(Col.Black);
        return p.Save(SUB, "3 寸轻型回转驱动（铝壳体，蜗轮蜗杆自锁），额定输出 100 N·m", "外购（铝合金壳体）", "内含交叉滚子轴承与蜗轮副；大面摆动 ±70°，角落模式 ±110°（软件限位），承受喷砂反冲的倾覆力矩");
    }

    // 484 回转输出法兰（随摆臂转；Z 362..372）
    public static string SlewFlange()
    {
        var p = new Part("PSR-484", "回转输出法兰");
        RevZ(p, PX, PY, 362, 0, 362, 60, 372, 60, 372, 0);
        HolesZ(p, 372, 10, false, 6, PX + 40, PY + 20, PX + 40, PY - 20, PX - 40, PY + 20, PX - 40, PY - 20);
        p.Material("合金钢"); p.Color(Col.Steel);
        return p.Save(SUB, "Φ120×10", "45 钢调质", "4×M6 接外伸缩臂");
    }

    // 485 外伸缩臂（方管 60×60×4，X 285..795，Z 372..432，后端封板）
    public static string OuterTube()
    {
        var p = new Part("PSR-485", "外伸缩臂");
        var px = p.OffsetPlane(p.Right, 285);
        p.Sketch(px); p.Rect(-432, -30, -372, 30); p.EndSketch(); p.Extrude(510);
        p.Sketch(p.OffsetPlane(p.Right, 291)); p.Rect(-428, -26, -376, 26); p.EndSketch(); p.Cut(504, false, true);
        HolesZ(p, 376, 4, false, 6.6, PX + 40, PY + 20, PX + 40, PY - 20, PX - 40, PY + 20, PX - 40, PY - 20);
        p.Sketch(px); p.Circle(-402, 0, 12); p.EndSketch(); p.Cut(6, false, true);
        p.Material("6063-T6"); p.Color(Col.Alu);
        return p.Save(SUB, "方管 60×60×4，L510", "6063-T6", "内装 UHMW 滑块与 T12 丝杆；后端装伸缩电机");
    }

    // 486 内伸缩臂（方管 50×50×4，建模 X 495..995 = 伸出 200）
    public static string InnerTube()
    {
        var p = new Part("PSR-486", "内伸缩臂");
        var px = p.OffsetPlane(p.Right, 495);
        p.Sketch(px); p.Rect(-427, -25, -377, 25); p.EndSketch(); p.Extrude(500);
        p.Sketch(px); p.Rect(-423, -21, -381, 21); p.EndSketch(); p.Cut(500, false, true);
        var pe = p.OffsetPlane(p.Right, 995);
        p.Sketch(pe); foreach (double y in new double[] { -12, 12 }) foreach (double z in new double[] { 379, 425 }) p.Circle(-z, y, 5); p.EndSketch(); p.Cut(12);
        p.Material("6063-T6"); p.Color(Col.AluDark);
        return p.Save(SUB, "方管 50×50×4，L500，伸缩行程 400", "6063-T6", "末端 4×M5 接腕座；显示伸出 200 mm");
    }

    // 487 伸缩丝杆（T12，隐藏在臂内）
    public static string Screw()
    {
        var p = new Part("PSR-487", "伸缩丝杆T12");
        var px = p.OffsetPlane(p.Right, 291);
        p.Sketch(px); p.Circle(-402, 0, 12); p.EndSketch(); p.Extrude(600);
        p.Material("AISI 304"); p.Color(Col.Steel);
        return p.Save(SUB, "T12×3 梯形丝杆 L600 + 铜螺母（螺母固定在内臂根部）", "304 不锈钢", "电机经联轴器直连；梯形丝杆自锁，断电不回缩");
    }

    // 488 腕座（L 形：板 A 贴内臂端面 X 995..1007；板 B 在 Y 0..8 装 B 轴电机）
    public static string WristSeat()
    {
        var p = new Part("PSR-488", "腕座");
        var px = p.OffsetPlane(p.Right, 995);
        p.Sketch(px); p.Rect(-432, -40, -372, 40); p.EndSketch(); p.Extrude(12);
        p.Sketch(px); foreach (double y in new double[] { -12, 12 }) foreach (double z in new double[] { 379, 425 }) p.Circle(-z, y, 5.5); p.EndSketch(); p.Cut(12, false, true);
        var py = p.OffsetPlane(p.Top, 0);
        p.Sketch(py); p.Rect(1007, -432, 1065, -372); p.EndSketch(); p.Extrude(8);
        p.Sketch(py); p.Circle(WX, -WZ, 24); foreach (double dx in new double[] { -15, 15 }) foreach (double dz in new double[] { -18, 18 }) p.Circle(WX + dx, -(WZ + dz), 4.5); p.EndSketch(); p.Cut(8, false, true);
        HolesZ(p, 432, 12, false, 4, 1001, 0, 1001, 30);
        p.Material("6061-T6 (SS)"); p.Color(Col.Orange);
        return p.Save(SUB, "L 形 12/8 mm 板", "6061-T6", "板 A 4×M5 接内臂端面；板 B 4×M4 接 B 轴 5840 电机；顶面 2×M4 装相机支架");
    }

    // 489 双喷嘴摆座（随 B 轴俯仰：竖板 Y 10..20 + 喷嘴座块 Z 272..300）
    public static string NozzleSeat()
    {
        var p = new Part("PSR-489", "双喷嘴摆座");
        var py = p.OffsetPlane(p.Top, 14);
        p.Sketch(py); p.Poly(1013, -300, 1060, -300, 1060, -390, 1047, -418, 1023, -418, 1013, -390); p.EndSketch(); p.Extrude(10);
        p.Sketch(py); p.Circle(WX, -WZ, 8); p.EndSketch(); p.Cut(10, false, true);
        var pz = p.OffsetPlane(p.Front, 272);
        p.Sketch(pz); p.Rect(1015, -45, 1055, 75); p.EndSketch(); p.Extrude(28);
        p.Sketch(pz); foreach (double y in NozY) p.Circle(WX, y, 22); p.EndSketch(); p.Cut(28, false, true);
        HolesZ(p, 272, 14, true, 4, WX - 13, 15, WX + 13, 15);         // 方案 E 小型回收罩 + 气缸支架的 2×M4 螺孔
        var pxs = p.OffsetPlane(p.Right, 1055);
        p.Sketch(pxs); foreach (double y in new double[] { 11, 23 }) p.Circle(-286, y, 3); p.EndSketch(); p.Cut(8);
        p.Material("6061-T6 (SS)"); p.Color(Col.Orange);
        return p.Save(SUB, "竖板 10 + 喷嘴座块 40×120×28", "6061-T6", "两只 B4C 喷嘴（喉径 Φ5.6）并排间距 70，B 轴俯仰 −60°~+110°（角落模式 45°/60°/70° 三趟）；两根 1\" 喷砂管沿臂走");
    }

    // 490 喷距激光测距（局部：安装面中心为原点，+X 伸出 22）
    public static string Laser()
    {
        var p = new Part("PSR-490", "臂端激光测距");
        var px = p.OffsetPlane(p.Right, 0);
        p.Sketch(px); p.Rect(-14, -12, 14, 12); p.EndSketch(); p.Extrude(22);
        p.Sketch(px); foreach (double y in new double[] { -6, 6 }) p.Circle(0, y, 3.4); p.EndSketch(); p.Cut(22, false, true);
        p.Material("#电子设备(等效)"); p.Color(Col.Black);
        return p.Save(SUB, "松下 HG-C1200（200±80 mm）", "外购", "测喷距；2×M3 固定在喷嘴座块侧面");
    }

    // 491 相机支架（压在腕座板 A 顶面，伸到 +Y 200）
    public static string CamBracket()
    {
        var p = new Part("PSR-491", "臂端相机支架");
        var pz = p.OffsetPlane(p.Front, 432);
        p.Sketch(pz); p.Rect(960, -10, 1007, 230); p.EndSketch(); p.Extrude(6);
        HolesZ(p, 432, 6, true, 4.5, 1001, 0, 1001, 30);
        HolesZ(p, 432, 6, true, 3.4, 972, 200, 988, 200);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "6 mm 板", "6061-T6", "相机偏在喷嘴切向 200 mm，摆臂扫过时拍刚喷完的区域");
    }

    // 493 小型负压回收罩上段（固定在气缸支架下面；PU 薄壳 Φ160，Z 120..266，顶盖 Z 256..266，吸尘口移到 Z 240）
    public static string CupShroud()
    {
        var p = new Part("PSR-493", "小型负压回收罩");
        RevZ(p, WX, 15, 120, 77, 120, 80, 266, 80, 266, 0, 256, 0, 256, 77);
        HolesZ(p, 266, 10, false, 32, WX, NozY[0], WX, NozY[1]);
        HolesZ(p, 266, 10, false, 4.5, WX - 13, 15, WX + 13, 15);
        var px = p.OffsetPlane(p.Right, 1105);
        p.Sketch(px); p.Circle(-240, 15, 50); p.Circle(-240, 15, 42); p.EndSketch(); p.Extrude(70);
        p.Material("#聚氨酯 PU (邵氏A90)"); p.Color(Col.Yellow);
        return p.Save(SUB, "Φ160 PU 罩上段，壁厚 3，高 146，侧面 Φ50 吸尘口", "聚氨酯（邵氏 A90）",
                      "罩住两只喷嘴，罩内负压吸走砂和锈渣；下段套筒可抬起 60 mm（角落模式）；2×M4×25 穿过气缸支架固定在喷嘴座块底面");
    }

    // 494 罩口毛刷（尼龙丝，Z 2..30，装在下段套筒口）
    public static string CupSkirt()
    {
        var p = new Part("PSR-494", "小罩毛刷裙边");
        RevZ(p, WX, 15, 2, 76, 2, 88, 30, 88, 30, 76);
        p.Material("#PA66 尼龙"); p.Color(Col.Black);
        return p.Save(SUB, "Φ176/Φ152 条刷，刷毛长 28", "PA66 尼龙丝", "卡在下段套筒口；贴住闸门密封，越过焊缝时刷毛弯曲；角落模式随套筒抬起 60 mm");
    }

    // 495 罩下段套筒（PU，套在上段外面滑动；工作位 Z 30..140，抬起位 Z 90..200）
    public static string CupSleeve()
    {
        var p = new Part("PSR-495", "小罩下段套筒");
        RevZ(p, WX, 15, 30, 81, 30, 84, 140, 84, 140, 81);
        p.Material("#聚氨酯 PU (邵氏A90)"); p.Color(Col.Yellow);
        return p.Save(SUB, "Φ168/Φ162 PU 套筒，高 110，与上段搭接 20（抬起后搭接 80）", "聚氨酯（邵氏 A90）",
                      "顶端硫化粘接 PSR-496 铝环；两只笔形气缸拉动，角落模式抬起 60 mm，B 轴俯仰时罩口不刮钢板");
    }

    // 496 套筒顶环（铝，Z 140..146，两耳在 Y 15±105 接气缸活塞杆）
    public static string SleeveRing()
    {
        var p = new Part("PSR-496", "套筒顶环");
        RevZ(p, WX, 15, 140, 81, 140, 90, 146, 90, 146, 81);
        var pz = p.OffsetPlane(p.Front, 140);
        p.Sketch(pz); p.Rect(WX - 12, 100, WX + 12, 132); p.Rect(WX - 12, -102, WX + 12, -70); p.EndSketch(); p.Extrude(6);
        HolesZ(p, 146, 6, false, 4, WX, 120, WX, -90);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "Φ180/Φ162×6 环 + 两耳", "6061-T6", "粘接在套筒顶端；两耳 M4 螺纹孔拧入气缸活塞杆");
    }

    // 497 气缸支架（铝板 Z 266..272，夹在罩顶盖和喷嘴座块之间，两耳装笔形气缸）
    public static string CylBracket()
    {
        var p = new Part("PSR-497", "抬罩气缸支架");
        RevZ(p, WX, 15, 266, 0, 266, 80, 272, 80, 272, 0);
        var pz = p.OffsetPlane(p.Front, 266);
        p.Sketch(pz); p.Rect(WX - 17, 90, WX + 17, 132); p.Rect(WX - 17, -102, WX + 17, -60); p.EndSketch(); p.Extrude(6);
        HolesZ(p, 272, 6, false, 32, WX, NozY[0], WX, NozY[1]);
        HolesZ(p, 272, 6, false, 4.5, WX - 13, 15, WX + 13, 15);
        HolesZ(p, 272, 6, false, 6, WX, 120, WX, -90);
        HolesZ(p, 272, 6, false, 2.5, WX - 11, 120, WX + 11, 120, WX - 11, -90, WX + 11, -90);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "Φ160×6 圆板 + 两耳", "6061-T6", "与罩顶盖一起用 2×M4×25 固定在喷嘴座块底面；两耳各 2×M3 螺孔装气缸，Φ6 孔过活塞杆");
    }

    // 498 笔形气缸（局部：安装面为原点，缸体沿 +Z；方法兰 30×20×4，缸体 Φ16 长 108，中心通孔 Φ5 让活塞杆）
    public static string PenCylinder()
    {
        var p = new Part("PSR-498", "笔形气缸CJ2B10-60");
        p.Sketch(p.Front); p.Rect(-15, -10, 15, 10); p.Circle(0, 0, 5); p.EndSketch(); p.Extrude(4);
        p.Sketch(p.Front); p.Circle(-11, 0, 3.4); p.Circle(11, 0, 3.4); p.EndSketch(); p.Cut(4, false, true);
        p.Sketch(p.OffsetPlane(p.Front, 4)); p.Circle(0, 0, 16); p.Circle(0, 0, 5); p.EndSketch(); p.Extrude(108);
        p.Material("#电机组件(等效)"); p.Color(Col.Steel);
        return p.Save(SUB, "SMC CJ2B10-60 等效：缸径 Φ10，行程 60，0.5 MPa 推力 39 N", "外购",
                      "两只并联，二位五通电磁阀控制，气源取喷砂压缩空气经减压阀；缩回 = 罩抬起（角落模式），伸出 = 罩贴面（大面喷砂）");
    }

    // 499 活塞杆（局部：杆端为原点，沿 +Z 长 180，Φ4）
    public static string PistonRod()
    {
        var p = new Part("PSR-499", "气缸活塞杆");
        p.Sketch(p.Front); p.Circle(0, 0, 4); p.EndSketch(); p.Extrude(180);
        p.Material("AISI 304"); p.Color(Col.Steel);
        return p.Save(SUB, "Φ4×180，端部 M4", "304 不锈钢", "随气缸，单独建模以表示伸出/缩回两种状态");
    }

    // 492 五枪排（涂装状态，随 B 轴俯仰）
    public static string GunBar()
    {
        var p = new Part("PSR-492", "五枪排安装板");
        var py = p.OffsetPlane(p.Top, 14);
        p.Sketch(py); p.Poly(1013, -312, 1060, -312, 1060, -390, 1047, -418, 1023, -418, 1013, -390); p.EndSketch(); p.Extrude(10);
        p.Sketch(py); p.Circle(WX, -WZ, 8); p.EndSketch(); p.Cut(10, false, true);
        var pz = p.OffsetPlane(p.Front, 300);
        p.Sketch(pz); p.RoundRect(1035, 15, 450, 60, 8); p.EndSketch(); p.Extrude(12);
        p.Sketch(pz); foreach (double x in GunX) p.Circle(x, 15, 16); p.EndSketch(); p.Cut(12, false, true);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "450×60×12 + 竖板", "6061-T6", "五支喷枪沿臂向间距 100；两端喷枪装小号 515 喷嘴（流量约 50%）羽化接缝，一趟涂 400 mm 条带");
    }
}
