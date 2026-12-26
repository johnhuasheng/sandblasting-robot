using System;
public static class TestMain
{
    public static void Main(string[] args)
    {
        Console.OutputEncoding = System.Text.Encoding.UTF8;
        SW.Root = args[0];
        SW.Connect();
        var steps = new Func<string>[] {
            Tool.Clamp, Tool.Nozzle, Tool.NozzleHolder, Tool.Laser, Tool.CamBracket, Tool.Camera, Tool.RingLight, Tool.AirKnife, Tool.AirKnifeClip,
            Gun.Adapter, Gun.GunBody, Gun.Barrel, Gun.Tip,
            Elec.Box, Elec.Lid, Elec.Post, Elec.Tray, Elec.MainBoard,
            () => Sensors.EStop(-50, -280, Elec.Z1 + 3), () => Sensors.Beacon(50, -280, Elec.Z1 + 3), Sensors.Gx20, Sensors.Gland,
            () => Sensors.LidarMast(0, 230, Dim.TopZ + 2, 75), () => Sensors.Mid360(0, 230, Dim.TopZ + 85),
            () => Sensors.D435Bracket(300, 185), () => Sensors.D435(300, 172.5) };
        int i = 0;
        foreach (var f in steps)
        {
            i++;
            try { f(); } catch (Exception e) { Console.WriteLine("错误 #" + i + ": " + e.Message); SW.App.CloseAllDocuments(true); }
        }
        Console.WriteLine("测试结束");
    }
}
