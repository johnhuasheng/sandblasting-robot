// 导出三维动画用的网格：每种零件一个二进制 STL（零件坐标，单位 m）+ 每个零件实例在总装中的位姿与所属子装配
// 用法：meshexport.exe <模型根目录> <输出目录> [总装文件名]
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

public static class MeshExportMain
{
    static string F(double v) { return v.ToString("R", CultureInfo.InvariantCulture); }
    static string J(string s) { return "\"" + (s ?? "").Replace("\\", "\\\\").Replace("\"", "\\\"") + "\""; }

    public static int Main(string[] args)
    {
        Console.OutputEncoding = Encoding.UTF8;
        SW.Root = args[0];
        string outDir = args[1];
        string topName = args.Length > 2 ? args[2] : "PSR-000_喷砂机器人总装.SLDASM";
        Directory.CreateDirectory(Path.Combine(outDir, "mesh"));
        SW.Connect();
        SW.App.CloseAllDocuments(true);
        int e = 0, w = 0;
        ModelDoc2 doc = SW.App.OpenDoc6(Path.Combine(SW.Root, topName), 2, 1, "", ref e, ref w);
        if (doc == null) { Console.WriteLine("打开总装失败 " + e); return 1; }
        AssemblyDoc ad = (AssemblyDoc)doc;
        ad.ResolveAllLightWeightComponents(false);
        doc.GraphicsRedraw2();

        var meshOf = new Dictionary<string, string>();
        var sb = new StringBuilder();
        sb.Append("[\n");
        bool first = true;
        int nInst = 0, nTri = 0;
        object[] comps = (object[])ad.GetComponents(false);
        foreach (object o in comps)
        {
            Component2 c = (Component2)o;
            if (c.IsSuppressed()) continue;
            ModelDoc2 md = (ModelDoc2)c.GetModelDoc2();
            if (md == null || md.GetType() != (int)swDocumentTypes_e.swDocPART) continue;
            string p = c.GetPathName();
            string mesh;
            if (!meshOf.TryGetValue(p, out mesh))
            {
                mesh = "m" + meshOf.Count.ToString("D3") + ".stl";
                float[] tri = (float[])((PartDoc)md).GetTessTriangles(true);
                int n = tri == null ? 0 : tri.Length / 9;
                using (var bw = new BinaryWriter(File.Create(Path.Combine(Path.Combine(outDir, "mesh"), mesh))))
                {
                    bw.Write(new byte[80]);
                    bw.Write((uint)n);
                    for (int k = 0; k < n; k++)
                    {
                        bw.Write(0f); bw.Write(0f); bw.Write(0f);
                        for (int q = 0; q < 9; q++) bw.Write(tri[k * 9 + q]);
                        bw.Write((ushort)0);
                    }
                }
                nTri += n;
                meshOf[p] = mesh;
            }
            double[] col = (double[])md.MaterialPropertyValues;
            double[] cc = (double[])c.MaterialPropertyValues;
            if (cc != null && cc.Length >= 3 && cc[0] >= 0) col = cc;
            MathTransform t = c.Transform2;
            double[] a = (double[])t.ArrayData;
            if (!first) sb.Append(",\n");
            first = false;
            sb.Append("{\"name\":").Append(J(c.Name2)).Append(",\"file\":").Append(J(Path.GetFileName(p)))
              .Append(",\"dir\":").Append(J(Path.GetFileName(Path.GetDirectoryName(p))))
              .Append(",\"mesh\":").Append(J(mesh)).Append(",\"T\":[");
            for (int k = 0; k < 13; k++) { if (k > 0) sb.Append(","); sb.Append(F(a[k])); }
            sb.Append("],\"rgb\":[");
            if (col != null && col.Length >= 3) sb.Append(F(col[0])).Append(",").Append(F(col[1])).Append(",").Append(F(col[2]));
            else sb.Append("0.7,0.7,0.7");
            sb.Append("]}");
            nInst++;
        }
        sb.Append("\n]\n");
        File.WriteAllText(Path.Combine(outDir, "instances.json"), sb.ToString(), new UTF8Encoding(false));
        double[] box = (double[])ad.GetBox(0);
        if (box != null)
            SW.Log(string.Format("总装包络 m：X {0:F4}..{1:F4} Y {2:F4}..{3:F4} Z {4:F4}..{5:F4}", box[0], box[3], box[1], box[4], box[2], box[5]));
        SW.Log(string.Format("导出 {0} 种零件网格、{1} 个实例、{2} 个三角形 → {3}", meshOf.Count, nInst, nTri, outDir));
        SW.App.CloseAllDocuments(true);
        return 0;
    }
}
