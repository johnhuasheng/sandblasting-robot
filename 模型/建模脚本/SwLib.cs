// SolidWorks API 建模辅助库（C# 5 / .NET Framework 4，csc 编译）
// 约定：所有对外接口单位为 mm / 度，内部转换为 SolidWorks 的 m / rad。
using System;
using System.Collections.Generic;
using System.IO;
using System.Runtime.InteropServices;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

public static class SW
{
    public static SldWorks App;
    public static MathUtility Math;
    public static string PartTpl, AsmTpl;
    public static string Root; // 模型根目录
    public static bool Reuse = false; // true：已存在的零件文件直接沿用，不再重建

    public static void Connect()
    {
        App = (SldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        App.Visible = true;
        Math = (MathUtility)App.GetMathUtility();
        PartTpl = App.GetUserPreferenceStringValue((int)swUserPreferenceStringValue_e.swDefaultTemplatePart);
        AsmTpl = App.GetUserPreferenceStringValue((int)swUserPreferenceStringValue_e.swDefaultTemplateAssembly);
    }

    // 把项目材料库文件夹加入 SolidWorks“材料数据库”搜索路径（只加一次）
    static bool matLibOk = false;
    public static void EnsureMaterialLib()
    {
        if (matLibOk) return;
        int key = (int)swUserPreferenceStringValue_e.swFileLocationsMaterialDatabases;
        string cur = App.GetUserPreferenceStringValue(key) ?? "";
        string dir = System.IO.Path.Combine(Root, "材料库");
        if (cur.IndexOf(dir, StringComparison.OrdinalIgnoreCase) < 0)
        {
            App.SetUserPreferenceStringValue(key, cur.TrimEnd(';') + ";" + dir);
            Log("已把材料库加入 SolidWorks 材料数据库路径: " + dir);
        }
        matLibOk = true;
    }

    public static double M(double mm) { return mm / 1000.0; }
    public static double R(double deg) { return deg * System.Math.PI / 180.0; }

    public static void Log(string s) { Console.WriteLine(s); }

    public static string PathOf(string sub, string file)
    {
        string d = System.IO.Path.Combine(Root, sub);
        Directory.CreateDirectory(d);
        return System.IO.Path.Combine(d, file);
    }
}

// 外观颜色（RGB 0-1）
public struct Col
{
    public double R, G, B;
    public Col(double r, double g, double b) { R = r; G = g; B = b; }
    public static Col Alu = new Col(0.78, 0.80, 0.83);
    public static Col AluDark = new Col(0.45, 0.48, 0.52);
    public static Col Steel = new Col(0.62, 0.64, 0.66);
    public static Col Black = new Col(0.12, 0.12, 0.13);
    public static Col Iron = new Col(0.35, 0.37, 0.40);
    public static Col Magnet = new Col(0.70, 0.70, 0.72);
    public static Col Blue = new Col(0.16, 0.33, 0.62);
    public static Col Orange = new Col(0.90, 0.45, 0.12);
    public static Col Yellow = new Col(0.95, 0.75, 0.10);
    public static Col Red = new Col(0.80, 0.15, 0.12);
    public static Col Green = new Col(0.15, 0.55, 0.25);
    public static Col PU = new Col(0.92, 0.62, 0.15);
    public static Col Brass = new Col(0.80, 0.62, 0.25);
    public static Col White = new Col(0.92, 0.92, 0.92);
    public static Col PCB = new Col(0.05, 0.35, 0.15);
}

public class Part
{
    public ModelDoc2 Doc;
    public PartDoc P;
    public SketchManager SM;
    public FeatureManager FM;
    public Feature Front, Top, Right; // 前视(XY) 上视(XZ) 右视(YZ)
    public string Code, Name;
    int planeCount = 0;
    public bool Skip = false;
    string SkipPath;

    // code: 图号，如 PSR-201；name: 中文名
    public Part(string code, string name)
    {
        Code = code; Name = name;
        if (SW.Reuse)
        {
            string[] hit = System.IO.Directory.GetFiles(SW.Root, code + "_" + name + ".SLDPRT", System.IO.SearchOption.AllDirectories);
            if (hit.Length > 0) { Skip = true; SkipPath = hit[0]; return; }
        }
        Doc = (ModelDoc2)SW.App.NewDocument(SW.PartTpl, 0, 0, 0);
        if (Doc == null) throw new Exception("NewDocument 失败");
        P = (PartDoc)Doc;
        SM = Doc.SketchManager;
        FM = Doc.FeatureManager;
        var planes = new List<Feature>();
        Feature f = (Feature)Doc.FirstFeature();
        while (f != null && planes.Count < 3)
        {
            if (f.GetTypeName2() == "RefPlane") planes.Add(f);
            f = (Feature)f.GetNextFeature();
        }
        Front = planes[0]; Top = planes[1]; Right = planes[2];
        Doc.SketchManager.DisplayWhenAdded = false;
        SM.AddToDB = true;
    }

    // ---------- 基准面 ----------
    public Feature OffsetPlane(Feature basePlane, double mm)
    {
        if (Skip) return null;
        Doc.ClearSelection2(true);
        basePlane.Select2(false, 0);
        int opt = (int)swRefPlaneReferenceConstraints_e.swRefPlaneReferenceConstraint_Distance;
        if (mm < 0) opt |= (int)swRefPlaneReferenceConstraints_e.swRefPlaneReferenceConstraint_OptionFlip;
        Feature pl = (Feature)FM.InsertRefPlane(opt, SW.M(System.Math.Abs(mm)), 0, 0, 0, 0);
        if (pl == null) throw new Exception("基准面创建失败 " + mm);
        pl.Name = "基准面" + (++planeCount);
        Doc.ClearSelection2(true);
        return pl;
    }

    // 过某基准轴的角度基准面：baseplane 绕其与另一基准面的交线旋转（简化：用于斜面）
    public Feature AnglePlane(Feature basePlane, Feature axisPlane, double deg)
    {
        if (Skip) return null;
        // 先做交线轴
        Doc.ClearSelection2(true);
        basePlane.Select2(false, 0);
        axisPlane.Select2(true, 0);
        Doc.InsertAxis2(true);
        Feature ax = (Feature)Doc.FeatureByPositionReverse(0);
        Doc.ClearSelection2(true);
        ax.Select2(false, 0);
        basePlane.Select2(true, 1);
        Feature pl = (Feature)FM.InsertRefPlane(
            (int)swRefPlaneReferenceConstraints_e.swRefPlaneReferenceConstraint_Coincident, 0,
            (int)swRefPlaneReferenceConstraints_e.swRefPlaneReferenceConstraint_Angle, SW.R(deg), 0, 0);
        if (pl == null) throw new Exception("角度基准面失败");
        pl.Name = "基准面" + (++planeCount);
        Doc.ClearSelection2(true);
        return pl;
    }

    // ---------- 草图 ----------
    public void Sketch(Feature plane)
    {
        if (Skip) return;
        Doc.ClearSelection2(true);
        plane.Select2(false, 0);
        SM.InsertSketch(true);
    }

    public Feature EndSketch()
    {
        if (Skip) return null;
        SM.InsertSketch(true);
        return (Feature)Doc.FeatureByPositionReverse(0);
    }

    public void Line(double x1, double y1, double x2, double y2)
    {
        if (Skip) return;
        SM.CreateLine(SW.M(x1), SW.M(y1), 0, SW.M(x2), SW.M(y2), 0);
    }
    public void CLine(double x1, double y1, double x2, double y2)
    {
        if (Skip) return;
        SM.CreateCenterLine(SW.M(x1), SW.M(y1), 0, SW.M(x2), SW.M(y2), 0);
    }
    public void Circle(double cx, double cy, double d)
    {
        if (Skip) return;
        SM.CreateCircleByRadius(SW.M(cx), SW.M(cy), 0, SW.M(d / 2));
    }
    public void Rect(double x1, double y1, double x2, double y2)
    {
        if (Skip) return;
        SM.CreateCornerRectangle(SW.M(x1), SW.M(y1), 0, SW.M(x2), SW.M(y2), 0);
    }
    public void RectC(double cx, double cy, double w, double h)
    {
        if (Skip) return;
        Rect(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2);
    }
    // 圆角矩形（四段直线 + 四段圆弧）
    public void RoundRect(double cx, double cy, double w, double h, double r)
    {
        if (Skip) return;
        double x1 = cx - w / 2, x2 = cx + w / 2, y1 = cy - h / 2, y2 = cy + h / 2;
        Line(x1 + r, y1, x2 - r, y1); Line(x2, y1 + r, x2, y2 - r);
        Line(x2 - r, y2, x1 + r, y2); Line(x1, y2 - r, x1, y1 + r);
        Arc(x2 - r, y1 + r, x2 - r, y1, x2, y1 + r);
        Arc(x2 - r, y2 - r, x2, y2 - r, x2 - r, y2);
        Arc(x1 + r, y2 - r, x1 + r, y2, x1, y2 - r);
        Arc(x1 + r, y1 + r, x1, y1 + r, x1 + r, y1);
    }
    // 逆时针圆弧：圆心、起点、终点
    public void Arc(double cx, double cy, double x1, double y1, double x2, double y2)
    {
        if (Skip) return;
        SM.CreateArc(SW.M(cx), SW.M(cy), 0, SW.M(x1), SW.M(y1), 0, SW.M(x2), SW.M(y2), 0, 1);
    }
    public void Polygon(double cx, double cy, double acrossFlats, int n, double rotDeg)
    {
        if (Skip) return;
        double rIn = acrossFlats / 2;
        double rOut = rIn / System.Math.Cos(System.Math.PI / n);
        double a = SW.R(rotDeg);
        SM.CreatePolygon(SW.M(cx), SW.M(cy), 0, SW.M(cx + rOut * System.Math.Cos(a)), SW.M(cy + rOut * System.Math.Sin(a)), 0, n, true);
    }
    // 折线（闭合）
    public void Poly(params double[] xy)
    {
        if (Skip) return;
        int n = xy.Length / 2;
        for (int i = 0; i < n; i++)
        {
            int j = (i + 1) % n;
            Line(xy[2 * i], xy[2 * i + 1], xy[2 * j], xy[2 * j + 1]);
        }
    }
    // 长圆（键槽形）：沿草图 y 方向长 L，宽 w
    public void Slot(double cx, double cy, double w, double L)
    {
        if (Skip) return;
        double r = w / 2, h = L / 2 - r;
        Line(cx - r, cy - h, cx - r, cy + h);
        Line(cx + r, cy + h, cx + r, cy - h);
        Arc(cx, cy + h, cx + r, cy + h, cx - r, cy + h);
        Arc(cx, cy - h, cx - r, cy - h, cx + r, cy - h);
    }
    // 圆周均布孔
    public void CircleArray(double cx, double cy, double pcd, double d, int n, double startDeg)
    {
        if (Skip) return;
        for (int i = 0; i < n; i++)
        {
            double a = SW.R(startDeg + 360.0 * i / n);
            Circle(cx + pcd / 2 * System.Math.Cos(a), cy + pcd / 2 * System.Math.Sin(a), d);
        }
    }

    // ---------- 特征 ----------
    // 拉伸：默认沿草图平面法向 +n；reverse=true 沿 -n；mid=true 两侧对称
    // 切除：默认沿 -n（即从面向材料内部切）；reverse=true 沿 +n
    public Feature Extrude(double depth, bool mid = false, bool reverse = false)
    {
        if (Skip) return null;
        int t = mid ? (int)swEndConditions_e.swEndCondMidPlane : (int)swEndConditions_e.swEndCondBlind;
        Feature f = FM.FeatureExtrusion3(true, false, reverse, t, 0, SW.M(depth), 0,
            false, false, false, false, 0, 0, false, false, false, false, true, true, true, 0, 0, false);
        if (f == null) throw new Exception(Code + " 拉伸失败");
        return f;
    }
    // 从草图平面偏移 start 起拉伸 depth
    public Feature ExtrudeFrom(double start, double depth, bool reverse = false)
    {
        if (Skip) return null;
        Feature f = FM.FeatureExtrusion3(true, false, reverse, (int)swEndConditions_e.swEndCondBlind, 0, SW.M(depth), 0,
            false, false, false, false, 0, 0, false, false, false, false, true, true, true,
            (int)swStartConditions_e.swStartOffset, SW.M(start), false);
        if (f == null) throw new Exception(Code + " 偏移拉伸失败");
        return f;
    }
    // 切除：through=true 双向完全贯穿；否则按 depth
    public Feature Cut(double depth, bool through = false, bool reverse = false, bool mid = false)
    {
        if (Skip) return null;
        int t = through ? (int)swEndConditions_e.swEndCondThroughAllBoth
              : mid ? (int)swEndConditions_e.swEndCondMidPlane : (int)swEndConditions_e.swEndCondBlind;
        int t2 = through ? (int)swEndConditions_e.swEndCondThroughAll : 0;
        Feature f = FM.FeatureCut4(!through, false, reverse, t, t2, SW.M(depth), SW.M(depth),
            false, false, false, false, 0, 0, false, false, false, false, false, true, true, true, true, false,
            0, 0, false, false);
        if (f == null) throw new Exception(Code + " 切除失败");
        return f;
    }
    public Feature CutFrom(double start, double depth, bool reverse = false)
    {
        if (Skip) return null;
        Feature f = FM.FeatureCut4(true, false, reverse, (int)swEndConditions_e.swEndCondBlind, 0, SW.M(depth), 0,
            false, false, false, false, 0, 0, false, false, false, false, false, true, true, true, true, false,
            (int)swStartConditions_e.swStartOffset, SW.M(start), false, false);
        if (f == null) throw new Exception(Code + " 偏移切除失败");
        return f;
    }
    // 旋转（草图中须有唯一一条中心线作为旋转轴）
    public Feature Revolve(double deg = 360, bool cut = false)
    {
        if (Skip) return null;
        Feature f = FM.FeatureRevolve2(true, true, false, cut, false, false,
            (int)swEndConditions_e.swEndCondBlind, 0, SW.R(deg), 0, false, false, 0, 0, 0, 0, 0, true, true, true);
        if (f == null) throw new Exception(Code + " 旋转失败");
        return f;
    }

    // ---------- 属性 ----------
    // 名称以 "#" 开头表示使用项目自定义材料库（模型/材料库/喷砂机器人材料.sldmat）
    public void Material(string name)
    {
        if (Skip) return;
        if (name.StartsWith("#"))
        {
            SW.EnsureMaterialLib();
            P.SetMaterialPropertyName2("", "喷砂机器人材料", name.Substring(1));
        }
        else P.SetMaterialPropertyName2("", "SOLIDWORKS Materials", name);
        if (MaterialName() != (name.StartsWith("#") ? name.Substring(1) : name))
            SW.Log("  !! 材料未设置成功: " + name + " (" + Code + ")");
    }
    public string MaterialName()
    {
        if (Skip) return "";
        string db;
        return P.GetMaterialPropertyName2("", out db);
    }
    public void Color(Col c)
    {
        if (Skip) return;
        Doc.MaterialPropertyValues = new double[] { c.R, c.G, c.B, 0.5, 0.8, 0.5, 0.4, 0.0, 0.0 };
    }
    public void Prop(string key, string val)
    {
        if (Skip) return;
        CustomPropertyManager cpm = Doc.Extension.get_CustomPropertyManager("");
        cpm.Add3(key, (int)swCustomInfoType_e.swCustomInfoText, val, (int)swCustomPropertyAddOption_e.swCustomPropertyReplaceValue);
    }
    public double MassKg()
    {
        if (Skip) return 0;
        int st = 0;
        double[] mp = (double[])Doc.Extension.GetMassProperties(1, ref st);
        return mp == null ? -1 : mp[5];
    }

    // 保存并关闭；返回完整路径
    public string Save(string sub, string spec, string material, string note)
    {
        if (Skip) { SW.Log("  沿用已有零件 " + Code + " " + Name); return SkipPath; }
        Prop("代号", Code);
        Prop("名称", Name);
        Prop("规格", spec ?? "");
        Prop("材料", material ?? "");
        Prop("备注", note ?? "");
        Doc.EditRebuild3();
        Doc.ShowNamedView2("*等轴测", 7);
        Doc.ViewZoomtofit2();
        string file = SW.PathOf(sub, Code + "_" + Name + ".SLDPRT");
        int e = 0, w = 0;
        bool ok = Doc.Extension.SaveAs(file, 0, 1, null, ref e, ref w);
        if (!ok) throw new Exception("保存失败 " + file + " err=" + e);
        SW.Log(string.Format("  零件 {0} {1}  质量 {2:F3} kg", Code, Name, MassKg()));
        SW.App.CloseDoc(Doc.GetTitle());
        return file;
    }
}

public class Asm
{
    public ModelDoc2 Doc;
    public AssemblyDoc A;
    public string Code, Name;

    public Asm(string code, string name)
    {
        Code = code; Name = name;
        Doc = (ModelDoc2)SW.App.NewDocument(SW.AsmTpl, 0, 0, 0);
        A = (AssemblyDoc)Doc;
    }

    // 旋转矩阵（3x3 行优先，列为局部坐标轴在装配体中的方向）
    public static double[] Rot(double rx, double ry, double rz)
    {
        // 依次绕 X、Y、Z 旋转（度）
        double a = SW.R(rx), b = SW.R(ry), c = SW.R(rz);
        double ca = System.Math.Cos(a), sa = System.Math.Sin(a), cb = System.Math.Cos(b), sb = System.Math.Sin(b), cc = System.Math.Cos(c), sc = System.Math.Sin(c);
        double[,] Rx = { { 1, 0, 0 }, { 0, ca, -sa }, { 0, sa, ca } };
        double[,] Ry = { { cb, 0, sb }, { 0, 1, 0 }, { -sb, 0, cb } };
        double[,] Rz = { { cc, -sc, 0 }, { sc, cc, 0 }, { 0, 0, 1 } };
        double[,] m = Mul(Rz, Mul(Ry, Rx));
        return new double[] { m[0, 0], m[0, 1], m[0, 2], m[1, 0], m[1, 1], m[1, 2], m[2, 0], m[2, 1], m[2, 2] };
    }
    static double[,] Mul(double[,] p, double[,] q)
    {
        var r = new double[3, 3];
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) for (int k = 0; k < 3; k++) r[i, j] += p[i, k] * q[k, j];
        return r;
    }

    // 插入零部件：位置 mm，旋转为欧拉角（度）；fix=true 固定
    public Component2 Add(string file, double x, double y, double z, double rx = 0, double ry = 0, double rz = 0, bool fix = true)
    {
        double[] r = Rot(rx, ry, rz);
        return Place(file, x, y, z, new double[] { r[0], r[3], r[6] }, new double[] { r[1], r[4], r[7] }, new double[] { r[2], r[5], r[8] }, fix);
    }

    // 按局部坐标轴方向插入：ax = 零件 X 轴在装配体中的方向，ay = 零件 Y 轴方向（Z 轴 = ax × ay）
    public Component2 AddB(string file, double x, double y, double z, double[] ax, double[] ay, bool fix = true)
    {
        double[] az = { ax[1] * ay[2] - ax[2] * ay[1], ax[2] * ay[0] - ax[0] * ay[2], ax[0] * ay[1] - ax[1] * ay[0] };
        return Place(file, x, y, z, ax, ay, az, fix);
    }

    // 螺钉类：零件局部 -Y 为旋入方向，原点为支承面（沉头为顶面）；(x,y,z) 为支承面中心，(dx,dy,dz) 为旋入方向
    public Component2 AddScrew(string file, double x, double y, double z, double dx, double dy, double dz)
    {
        double[] ay = { -dx, -dy, -dz };
        double[] hint = System.Math.Abs(dx) < 0.9 ? new double[] { 1, 0, 0 } : new double[] { 0, 1, 0 };
        double d = hint[0] * ay[0] + hint[1] * ay[1] + hint[2] * ay[2];
        double[] ax = { hint[0] - d * ay[0], hint[1] - d * ay[1], hint[2] - d * ay[2] };
        double n = System.Math.Sqrt(ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]);
        ax[0] /= n; ax[1] /= n; ax[2] /= n;
        return AddB(file, x, y, z, ax, ay);
    }

    Component2 Place(string file, double x, double y, double z, double[] ax, double[] ay, double[] az, bool fix)
    {
        int e = 0, w = 0;
        bool isAsm = file.EndsWith(".SLDASM", StringComparison.OrdinalIgnoreCase);
        ModelDoc2 d = SW.App.OpenDoc6(file, isAsm ? 2 : 1, 1 | 2, "", ref e, ref w); // silent + readonly-safe
        Component2 c = A.AddComponent5(file, 0, "", false, "", 0, 0, 0);
        if (c == null) throw new Exception("插入失败 " + file);
        // SolidWorks 变换数组：依次为局部 X、Y、Z 轴方向，10-12 平移(m)，13 缩放
        double[] t = new double[16];
        t[0] = ax[0]; t[1] = ax[1]; t[2] = ax[2];
        t[3] = ay[0]; t[4] = ay[1]; t[5] = ay[2];
        t[6] = az[0]; t[7] = az[1]; t[8] = az[2];
        t[9] = SW.M(x); t[10] = SW.M(y); t[11] = SW.M(z); t[12] = 1;
        c.Transform2 = (MathTransform)SW.Math.CreateTransform(t);
        if (fix)
        {
            Doc.ClearSelection2(true);
            c.Select4(false, null, false);
            A.FixComponent();
        }
        Doc.ClearSelection2(true);
        return c;
    }

    public string Save(string sub, string note)
    {
        CustomPropertyManager cpm = Doc.Extension.get_CustomPropertyManager("");
        cpm.Add3("代号", 30, Code, 1);
        cpm.Add3("名称", 30, Name, 1);
        cpm.Add3("备注", 30, note ?? "", 1);
        Doc.EditRebuild3();
        Doc.ShowNamedView2("*等轴测", 7);
        Doc.ViewZoomtofit2();
        string file = SW.PathOf(sub, Code + "_" + Name + ".SLDASM");
        int e = 0, w = 0;
        bool ok = Doc.Extension.SaveAs(file, 0, 1, null, ref e, ref w);
        if (!ok) throw new Exception("装配保存失败 " + file + " err=" + e);
        SW.Log("  装配 " + Code + " " + Name);
        return file;
    }

    public void Close()
    {
        SW.App.CloseAllDocuments(true);
    }

    // 干涉检查：返回干涉对数
    public int Interference()
    {
        InterferenceDetectionMgr m = A.InterferenceDetectionManager;
        m.TreatCoincidenceAsInterference = false;
        m.IncludeMultibodyPartInterferences = false;
        object[] res = (object[])m.GetInterferences();
        int n = res == null ? 0 : res.Length;
        if (res != null)
        {
            foreach (object o in res)
            {
                IInterference itf = (IInterference)o;
                object[] comps = (object[])itf.Components;
                string s = "";
                foreach (object c in comps) s += ((Component2)c).Name2 + " | ";
                SW.Log(string.Format("    干涉 {0:F2} cm3: {1}", itf.Volume * 1e6, s));
            }
        }
        m.Done();
        return n;
    }
}
