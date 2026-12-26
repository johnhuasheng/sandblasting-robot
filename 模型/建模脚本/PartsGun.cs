// PSR-430 涂装工具（快换到 B 轴夹座上，替代喷砂嘴）
// 坐标与喷头模块一致：喷枪轴线过 (X605, Y150)，喷嘴朝 -Z
using System;

public static class Gun
{
    const string SUB = "PSR-400 喷头模块";
    const double CX = Tool.WX, CY = Tool.WY;

    // 430 喷枪转接套：下段 Φ40 插入夹座，上段法兰托住枪体
    public static string Adapter()
    {
        var p = new Part("PSR-430", "喷枪转接套");
        var pz = p.OffsetPlane(p.Front, 255);
        p.Sketch(pz); p.Circle(CX, CY, 40); p.Circle(CX, CY, 16); p.EndSketch(); p.Extrude(45);
        var pz2 = p.OffsetPlane(p.Front, 300);
        p.Sketch(pz2); p.RectC(CX, CY, 56, 46); p.Circle(CX, CY, 16); p.EndSketch(); p.Extrude(8);
        var pz3 = p.OffsetPlane(p.Front, 308);
        p.Sketch(pz3); foreach (double a in new double[] { -20, 20 }) foreach (double b in new double[] { -15, 15 }) p.Circle(CX + a, CY + b, 4); p.EndSketch(); p.Cut(8);
        p.Material("6061-T6 (SS)"); p.Color(Col.AluDark);
        return p.Save(SUB, "Φ40 插入段 + 56×46 法兰", "6061-T6", "与喷砂嘴共用 B 轴夹座，松开 M5 夹紧螺钉即可更换");
    }

    // 431 自动无气喷枪（气控开关，简化外形）
    public static string GunBody()
    {
        var p = new Part("PSR-431", "自动无气喷枪");
        var pz = p.OffsetPlane(p.Front, 308);
        p.Sketch(pz); p.RoundRect(CX, CY, 50, 40, 5); p.EndSketch(); p.Extrude(62);
        var pz2 = p.OffsetPlane(p.Front, 370);
        p.Sketch(pz2); p.Circle(CX, CY, 34); p.EndSketch(); p.Extrude(32);
        var pz3 = p.OffsetPlane(p.Front, 402);
        p.Sketch(pz3); p.Circle(CX, CY, 12); p.EndSketch(); p.Extrude(8);
        // 涂料进口（-Y 侧）与控制气口（-X 侧）
        var py = p.OffsetPlane(p.Top, CY - 20);
        p.Sketch(py); p.Circle(CX, -330, 14); p.EndSketch(); p.Extrude(22, false, true);
        var px = p.OffsetPlane(p.Right, CX - 25);
        p.Sketch(px); p.Circle(-340, CY, 8); p.EndSketch(); p.Extrude(14, false, true);   // 开关气口朝 -X，避开相机支架
        p.Material("6061-T6 (SS)"); p.Color(Col.Black);
        return p.Save(SUB, "自动无气喷枪 最高 25 MPa，气控开关", "外购", "简化外形；涂料管 1/4\" 高压管从 -Y 侧接入，开关气 Φ6 从 -X 侧接入");
    }

    // 432 枪管与喷嘴座（下伸穿过转接套中心孔）
    public static string Barrel()
    {
        var p = new Part("PSR-432", "枪管与喷嘴座");
        var pr = p.OffsetPlane(p.Right, CX);
        p.Sketch(pr);
        p.CLine(-200, CY, -320, CY);
        p.Poly(-308, CY, -308, CY + 7.5, -248, CY + 7.5, -248, CY + 11, -228, CY + 11, -228, CY);
        p.EndSketch(); p.Revolve();
        p.Material("AISI 304"); p.Color(Col.Steel);
        return p.Save(SUB, "Φ15 枪管 + Φ22 喷嘴座", "304 不锈钢", "");
    }

    // 433 反转式喷嘴 517 + 护罩
    public static string Tip()
    {
        var p = new Part("PSR-433", "喷嘴517及护罩");
        var pz = p.OffsetPlane(p.Front, 214);
        p.Sketch(pz); p.RoundRect(CX, CY, 40, 12, 5); p.EndSketch(); p.Extrude(14);
        p.Sketch(pz); p.Circle(CX, CY, 4); p.EndSketch(); p.Cut(14, false, true);
        var pz2 = p.OffsetPlane(p.Front, 222);
        p.Sketch(pz2); p.Circle(CX, CY, 16); p.EndSketch(); p.Extrude(6);
        p.Material("ABS"); p.Color(Col.Orange);
        return p.Save(SUB, "517 反转式硬质合金喷嘴（扇幅约 250 mm @300 mm）+ 护罩", "硬质合金 / ABS", "扇面沿 X 方向（与车体竖向行走方向垂直）");
    }
}
