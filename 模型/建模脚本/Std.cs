// 标准件参数化生成（GB/T）。螺纹按行业惯例简化为光杆（不建螺旋线），规格与尺寸按标准取值。
// 局部坐标约定：轴线为局部 Y；螺钉原点在支承面（沉头螺钉在头部顶面），旋入方向为 -Y。
using System;
using System.Collections.Generic;
using System.IO;

public static class Std
{
    const string DIR = "标准件";
    public static bool Force = false;
    static Dictionary<string, string> cache = new Dictionary<string, string>();

    static string Existing(string code, string name)
    {
        string f = Path.Combine(Path.Combine(SW.Root, DIR), code + "_" + name + ".SLDPRT");
        if (!Force && File.Exists(f)) return f;
        return null;
    }

    // ---------- GB/T 70.1 内六角圆柱头螺钉 ----------
    // d: dk, k, s, t
    static Dictionary<int, double[]> cap = new Dictionary<int, double[]> {
        {3, new double[]{5.5, 3, 2.5, 1.3}}, {4, new double[]{7, 4, 3, 2}}, {5, new double[]{8.5, 5, 4, 2.5}},
        {6, new double[]{10, 6, 5, 3}}, {8, new double[]{13, 8, 6, 4}}, {12, new double[]{18, 12, 10, 6}} };

    public static string CapScrew(int d, int L)
    {
        string code = "GBT70.1", name = string.Format("M{0}x{1}", d, L);
        string key = code + name; if (cache.ContainsKey(key)) return cache[key];
        string f = Existing(code, name);
        if (f == null)
        {
            double[] p = cap[d]; double dk = p[0], k = p[1], s = p[2], t = p[3];
            var q = new Part(code, name);
            double c = 0.1 * k, c2 = 0.1 * d + 0.2;
            q.Sketch(q.Front);
            q.CLine(0, -L - 5, 0, k + 5);
            q.Poly(0, k, dk / 2 - c, k, dk / 2, k - c, dk / 2, 0, d / 2, 0, d / 2, -L + c2, d / 2 - c2, -L, 0, -L);
            q.EndSketch(); q.Revolve();
            var top = q.OffsetPlane(q.Top, k);
            q.Sketch(top); q.Polygon(0, 0, s, 6, 0); q.EndSketch(); q.Cut(t);
            q.Material("AISI 304"); q.Color(Col.Steel);
            f = q.Save(DIR, string.Format("GB/T 70.1 M{0}×{1}", d, L), "A2-70 不锈钢", "内六角圆柱头螺钉；螺纹简化");
        }
        cache[key] = f; return f;
    }

    // ---------- GB/T 70.3 内六角沉头螺钉 ----------
    public static string CskScrew(int d, int L)
    {
        string code = "GBT70.3", name = string.Format("M{0}x{1}", d, L);
        string key = code + name; if (cache.ContainsKey(key)) return cache[key];
        string f = Existing(code, name);
        if (f == null)
        {
            double dk = d == 4 ? 8.96 : d == 5 ? 11.2 : 13.4;
            double s = d == 4 ? 2.5 : d == 5 ? 3 : 4;
            double k = (dk - d) / 2; // 90° 锥
            var q = new Part(code, name);
            q.Sketch(q.Front);
            q.CLine(0, -L - 5, 0, 5);
            q.Poly(0, 0, dk / 2, 0, d / 2, -k, d / 2, -L + 0.5, d / 2 - 0.5, -L, 0, -L);
            q.EndSketch(); q.Revolve();
            q.Sketch(q.Top); q.Polygon(0, 0, s, 6, 0); q.EndSketch(); q.Cut(s * 0.9);
            q.Material("AISI 304"); q.Color(Col.Steel);
            f = q.Save(DIR, string.Format("GB/T 70.3 M{0}×{1}", d, L), "A2-70 不锈钢", "内六角沉头螺钉；螺纹简化");
        }
        cache[key] = f; return f;
    }

    // ---------- 六角螺母 ----------
    // thin=true: GB/T 6172.1 薄螺母；否则 GB/T 6170。pitchNote 用于细牙
    public static string Nut(double d, double s, double m, bool thin, string pitchNote)
    {
        string code = thin ? "GBT6172.1" : "GBT6170";
        if (pitchNote != null) code = "NUT";
        string name = "M" + d + (pitchNote ?? "");
        string key = code + name; if (cache.ContainsKey(key)) return cache[key];
        string f = Existing(code, name);
        if (f == null)
        {
            var q = new Part(code, name);
            q.Sketch(q.Top); q.Polygon(0, 0, s, 6, 0); q.Circle(0, 0, d); q.EndSketch(); q.Extrude(m);
            double e = s / System.Math.Cos(System.Math.PI / 6);
            double hc = (e - 0.95 * s) / 2 * System.Math.Tan(System.Math.PI / 6);
            q.Sketch(q.Front);
            q.CLine(0, -5, 0, m + 5);
            q.Poly(0.95 * s / 2, -0.01, e / 2 + 0.5, -0.01, e / 2 + 0.5, hc + 0.5 * 0.577);
            q.EndSketch(); q.Revolve(360, true);
            q.Sketch(q.Front);
            q.CLine(0, -5, 0, m + 5);
            q.Poly(0.95 * s / 2, m + 0.01, e / 2 + 0.5, m + 0.01, e / 2 + 0.5, m - hc - 0.5 * 0.577);
            q.EndSketch(); q.Revolve(360, true);
            q.Material("AISI 304"); q.Color(Col.Steel);
            string spec = pitchNote != null ? "M" + d + pitchNote + " 薄螺母（随传感器）" : (thin ? "GB/T 6172.1 M" : "GB/T 6170 M") + d;
            f = q.Save(DIR, spec, "A2-70 不锈钢", "螺纹简化");
        }
        cache[key] = f; return f;
    }

    // ---------- GB/T 97.1 平垫圈 ----------
    public static string Washer(int d)
    {
        double[] p = d == 4 ? new double[] { 4.3, 9, 0.8 } : d == 5 ? new double[] { 5.3, 10, 1 } : d == 6 ? new double[] { 6.4, 12, 1.6 } : d == 8 ? new double[] { 8.4, 16, 1.6 } : new double[] { 13, 24, 2.5 };
        string code = "GBT97.1", name = "D" + d;
        string key = code + name; if (cache.ContainsKey(key)) return cache[key];
        string f = Existing(code, name);
        if (f == null)
        {
            var q = new Part(code, name);
            q.Sketch(q.Top); q.Circle(0, 0, p[1]); q.Circle(0, 0, p[0]); q.EndSketch(); q.Extrude(p[2]);
            q.Material("AISI 304"); q.Color(Col.Steel);
            f = q.Save(DIR, "GB/T 97.1 " + d, "A2 不锈钢", "平垫圈 厚 " + p[2]);
        }
        cache[key] = f; return f;
    }

    // ---------- GB/T 276 深沟球轴承（2RS 双面密封）----------
    // 原点在轴承宽度中心，轴线为 Y
    public static string Bearing(string model, double d, double D, double B)
    {
        string code = "GBT276", name = model + "-2RS";
        string key = code + name; if (cache.ContainsKey(key)) return cache[key];
        string f = Existing(code, name);
        if (f == null)
        {
            var q = new Part(code, name);
            double ri = d / 2 + (D - d) * 0.16, ro = D / 2 - (D - d) * 0.16, h = B / 2, rc = 0.5, sr = 0.5;
            q.Sketch(q.Front);
            q.CLine(0, -B, 0, B);
            q.Poly(d / 2 + rc, -h, ri, -h, ri, -h + sr, ro, -h + sr, ro, -h, D / 2 - rc, -h, D / 2, -h + rc,
                   D / 2, h - rc, D / 2 - rc, h, ro, h, ro, h - sr, ri, h - sr, ri, h, d / 2 + rc, h, d / 2, h - rc, d / 2, -h + rc);
            q.EndSketch(); q.Revolve();
            q.Material("合金钢"); q.Color(Col.Steel);
            f = q.Save(DIR, string.Format("GB/T 276 {0}-2RS  {1}×{2}×{3}", model, d, D, B), "GCr15 轴承钢", "深沟球轴承，双面橡胶密封；内部滚珠简化");
        }
        cache[key] = f; return f;
    }

    // ---------- GB/T 1096 普通平键 A 型 ----------
    // 局部：长度沿 Y（居中），宽度沿 Z（居中），高度沿 X（0..h）
    public static string Key(double b, double h, double L)
    {
        string code = "GBT1096", name = string.Format("{0}x{1}x{2}", b, h, L);
        string key = code + name; if (cache.ContainsKey(key)) return cache[key];
        string f = Existing(code, name);
        if (f == null)
        {
            var q = new Part(code, name);
            q.Sketch(q.Right); q.Slot(0, 0, b, L); q.EndSketch(); q.Extrude(h);
            q.Material("普通碳钢"); q.Color(Col.Iron);
            f = q.Save(DIR, string.Format("GB/T 1096 键 {0}×{1}×{2}", b, h, L), "45 钢", "A 型普通平键");
        }
        cache[key] = f; return f;
    }

    // ---------- GB/T 825 吊环螺钉 M12 ----------
    // 原点在支承面，杆部向 -Y，吊环在 +Y，环面位于 XY 平面
    public static string EyeBolt()
    {
        string code = "GBT825", name = "M12";
        string key = code + name; if (cache.ContainsKey(key)) return cache[key];
        string f = Existing(code, name);
        if (f == null)
        {
            var q = new Part(code, name);
            q.Sketch(q.Front);
            q.CLine(0, -30, 0, 30);
            q.Poly(0, -20, 5.5, -20, 6, -19.5, 6, 0, 13.5, 0, 13.5, 6, 7, 10, 7, 12, 0, 12);
            q.EndSketch(); q.Revolve();
            q.Sketch(q.Right);
            q.CLine(-30, 28, 30, 28);
            q.Circle(0, 28 + 15, 10);
            q.EndSketch(); q.Revolve();
            q.Material("普通碳钢"); q.Color(Col.Yellow);
            f = q.Save(DIR, "GB/T 825 M12（杆长按 20 订制）", "20 钢 镀锌", "吊环螺钉；安全绳挂点");
        }
        cache[key] = f; return f;
    }
}
