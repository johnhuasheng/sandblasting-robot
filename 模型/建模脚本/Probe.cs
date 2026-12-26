// 检查：哪些零部件的实体包络低于闸门面（Z<0）或超出预期宽度
using System;
using SolidWorks.Interop.sldworks;

public static class ProbeMain
{
    public static void Main(string[] args)
    {
        Console.OutputEncoding = System.Text.Encoding.UTF8;
        SW.Root = args[0];
        SW.Connect();
        int e = 0, w = 0;
        ModelDoc2 doc = SW.App.OpenDoc6(System.IO.Path.Combine(SW.Root, "PSR-000_喷砂机器人总装.SLDASM"), 2, 1, "", ref e, ref w);
        AssemblyDoc ad = (AssemblyDoc)doc;
        ad.ResolveAllLightWeightComponents(false);
        object[] comps = (object[])ad.GetComponents(false);
        double zmin = 1e9, xmin = 1e9;
        foreach (object o in comps)
        {
            Component2 c = (Component2)o;
            if (c.IsSuppressed()) continue;
            object bi;
            object[] bodies = (object[])c.GetBodies3(0, out bi);
            if (bodies == null) continue;
            foreach (object bo in bodies)
            {
                double[] bb = (double[])((Body2)bo).GetBodyBox();
                // 实体包络在零件坐标系，需要变换到总装坐标
                MathTransform t = c.Transform2;
                double lo = 1e9, lx = 1e9;
                for (int i = 0; i < 8; i++)
                {
                    double[] pt = { (i & 1) == 0 ? bb[0] : bb[3], (i & 2) == 0 ? bb[1] : bb[4], (i & 4) == 0 ? bb[2] : bb[5] };
                    MathPoint mp = (MathPoint)SW.Math.CreatePoint(pt);
                    double[] q = (double[])((MathPoint)mp.MultiplyTransform(t)).ArrayData;
                    lo = Math.Min(lo, q[2]); lx = Math.Min(lx, q[0]);
                }
                if (lo < -0.0005) Console.WriteLine(string.Format("Z<0: {0}  zmin={1:F1} mm", c.Name2, lo * 1000));
                if (lx < -0.236) Console.WriteLine(string.Format("X<-236: {0}  xmin={1:F1} mm", c.Name2, lx * 1000));
                zmin = Math.Min(zmin, lo); xmin = Math.Min(xmin, lx);
            }
        }
        Console.WriteLine(string.Format("实体最低点 Z={0:F1} mm，最左 X={1:F1} mm", zmin * 1000, xmin * 1000));
        SW.App.CloseAllDocuments(true);
    }
}
