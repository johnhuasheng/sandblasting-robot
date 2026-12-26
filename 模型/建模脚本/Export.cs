// 导出：明细表 BOM（CSV，Excel 可直接打开）+ 各装配体等轴测预览图
// 用法：export.exe <模型根目录>
using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

public static class ExportMain
{
    class Row { public string Path, Code, Name, Spec, Mat, Note, Asm; public int Qty; public double Mass; }

    static string Prop(ModelDoc2 d, string k)
    {
        CustomPropertyManager m = d.Extension.get_CustomPropertyManager("");
        string val, res; bool wasResolved;
        m.Get5(k, false, out val, out res, out wasResolved);
        return res ?? "";
    }

    public static int Main(string[] args)
    {
        Console.OutputEncoding = Encoding.UTF8;
        SW.Root = args[0];
        SW.Connect();
        SW.App.CloseAllDocuments(true);
        string topName = args.Length > 1 ? args[1] : "PSR-000_喷砂机器人总装.SLDASM";
        string bomName = args.Length > 2 ? args[2] : "PSR-000_明细表BOM.csv";
        bool subViews = args.Length <= 3 || args[3] != "nosub";
        string top = Path.Combine(SW.Root, topName);
        int e = 0, w = 0;
        ModelDoc2 doc = SW.App.OpenDoc6(top, 2, 1, "", ref e, ref w);
        if (doc == null) { Console.WriteLine("打开总装失败 " + e); return 1; }
        AssemblyDoc ad = (AssemblyDoc)doc;
        ad.ResolveAllLightWeightComponents(false);
        double[] box = (double[])ad.GetBox((int)swBoundingBoxOptions_e.swBoundingBoxIncludeRefPlanes * 0);
        if (box != null)
            SW.Log(string.Format("总装包络：X {0:F0}..{1:F0}，Y {2:F0}..{3:F0}，Z {4:F0}..{5:F0} mm", box[0] * 1000, box[3] * 1000, box[1] * 1000, box[4] * 1000, box[2] * 1000, box[5] * 1000));

        var rows = new Dictionary<string, Row>();
        object[] comps = (object[])ad.GetComponents(false);
        foreach (object o in comps)
        {
            Component2 c = (Component2)o;
            if (c.IsSuppressed()) continue;
            ModelDoc2 md = (ModelDoc2)c.GetModelDoc2();
            if (md == null || md.GetType() != (int)swDocumentTypes_e.swDocPART) continue;
            string p = c.GetPathName();
            Row r;
            if (!rows.TryGetValue(p, out r))
            {
                r = new Row { Path = p, Code = Prop(md, "代号"), Name = Prop(md, "名称"), Spec = Prop(md, "规格"), Mat = Prop(md, "材料"), Note = Prop(md, "备注") };
                int st = 0;
                double[] mp = (double[])md.Extension.GetMassProperties(1, ref st);
                r.Mass = mp == null ? 0 : mp[5];
                r.Asm = Path.GetFileName(Path.GetDirectoryName(p));
                rows[p] = r;
            }
            r.Qty++;
        }
        var list = new List<Row>(rows.Values);
        list.Sort((a, b) =>
        {
            bool sa = a.Asm == "标准件", sb = b.Asm == "标准件";
            if (sa != sb) return sa ? 1 : -1;
            int k = string.Compare(a.Code, b.Code, StringComparison.Ordinal);
            return k != 0 ? k : string.Compare(a.Name, b.Name, StringComparison.Ordinal);
        });
        var sbuf = new StringBuilder();
        sbuf.AppendLine("序号,代号,名称,规格/型号,材料,数量,单件质量(kg),小计(kg),所属分组,备注");
        int i = 0; double tot = 0; int nParts = 0;
        foreach (Row r in list)
        {
            i++; tot += r.Mass * r.Qty; nParts += r.Qty;
            sbuf.AppendLine(string.Join(",", new string[] { i.ToString(), Q(r.Code), Q(r.Name), Q(r.Spec), Q(r.Mat), r.Qty.ToString(), r.Mass.ToString("F3"), (r.Mass * r.Qty).ToString("F3"), Q(r.Asm), Q(r.Note) }));
        }
        sbuf.AppendLine(string.Format(",,合计,,,{0},,{1:F2},,", nParts, tot));
        string csv = Path.Combine(SW.Root, bomName);
        File.WriteAllText(csv, sbuf.ToString(), new UTF8Encoding(true));
        SW.Log(string.Format("BOM：{0} 种零件，{1} 个零件实例，合计 {2:F2} kg → {3}", list.Count, nParts, tot, csv));

        // 预览图
        string imgDir = Path.Combine(SW.Root, "预览图");
        Directory.CreateDirectory(imgDir);
        SaveViews(doc, imgDir, Path.GetFileNameWithoutExtension(topName));
        SW.App.CloseAllDocuments(true);
        if (!subViews) return 0;
        foreach (string[] a in new string[][] {
            new string[] { "PSR-100 底盘", "PSR-120_底盘总成.SLDASM" }, new string[] { "PSR-200 磁轮", "PSR-200_磁轮组.SLDASM" },
            new string[] { "PSR-300 驱动单元", "PSR-300R_驱动单元-右.SLDASM" }, new string[] { "PSR-440 旋转喷头模块", "PSR-440_旋转喷头模块.SLDASM" }, new string[] { "PSR-440 旋转喷头模块", "PSR-440C_旋转喷头模块-涂装状态.SLDASM" }, new string[] { "PSR-480 摆臂伸缩喷头模块", "PSR-480_摆臂伸缩喷头模块.SLDASM" }, new string[] { "PSR-480 摆臂伸缩喷头模块", "PSR-480C_摆臂伸缩喷头模块-涂装状态.SLDASM" }, new string[] { "PSR-400 喷头模块", "PSR-400_喷头模块.SLDASM" },
            new string[] { "PSR-500 电控箱", "PSR-500_电控箱.SLDASM" } })
        {
            string f = Path.Combine(Path.Combine(SW.Root, a[0]), a[1]);
            ModelDoc2 d = SW.App.OpenDoc6(f, 2, 1, "", ref e, ref w);
            if (d == null) continue;
            SaveViews(d, imgDir, Path.GetFileNameWithoutExtension(a[1]));
            SW.App.CloseAllDocuments(true);
        }
        return 0;
    }

    static void SaveViews(ModelDoc2 d, string dir, string name)
    {
        foreach (string[] v in new string[][] { new string[] { "*等轴测", "等轴测" }, new string[] { "*前视", "正视" }, new string[] { "*上视", "俯视" } })
        {
            d.ShowNamedView2(v[0], -1);
            d.ViewZoomtofit2();
            d.GraphicsRedraw2();
            int e = 0, w = 0;
            string f = Path.Combine(dir, name + "_" + v[1] + ".png");
            d.Extension.SaveAs(f, 0, 1, null, ref e, ref w);
        }
        SW.Log("  预览图 " + name);
    }

    static string Q(string s)
    {
        s = s ?? "";
        if (s.IndexOfAny(new char[] { ',', '"', '\n' }) >= 0) return "\"" + s.Replace("\"", "\"\"") + "\"";
        return s;
    }
}
