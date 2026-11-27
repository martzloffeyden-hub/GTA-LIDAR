// LiDAR V - figure data generator.
// Runs the shipped sensor model (src/LidarRules.cs) outside the game and dumps CSV used by tools/figures/render_figures.py:
//   patterns.csv  : firing directions of every sensor profile (scan pattern atlas)
//   detection.csv : detection probability vs range (link budget) for the VLP-16 under several conditions
// Build: csc /nologo /optimize+ /out:FigureData.exe src\LidarRules.cs tools\figures\FigureData.cs
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using LidarV;

internal static class FigureData
{
    private static int Main(string[] args)
    {
        string dir = args.Length > 0 ? args[0] : ".";
        CultureInfo ic = CultureInfo.InvariantCulture;
        Rng rng = new Rng(12345);

        using (StreamWriter w = new StreamWriter(Path.Combine(dir, "patterns.csv")))
        {
            w.WriteLine("sensor,az_deg,el_deg,t_s");
            foreach (SensorProfile p in Profiles.All)
            {
                List<Firing> fl = new List<Firing>();
                if (p.Pattern == PatternKind.Rosette)
                {
                    for (int i = 0; i < 20000; i++)   // 0.2 s of the non-repetitive rosette
                    {
                        double t = i / p.PointsPerSecond; float az, el;
                        ScanPattern.RosetteDir(p, t, out az, out el);
                        w.WriteLine(p.Id + "," + az.ToString("0.###", ic) + "," + el.ToString("0.###", ic) + "," + t.ToString("0.######", ic));
                    }
                    continue;
                }
                ScanPattern sp = new ScanPattern(p);
                if (p.Pattern == PatternKind.Dome) { sp.SetDomeResolution(1.5f); while (sp.DomeIndex < sp.DomeTotal) sp.Generate(0, 1, 5000, rng, fl); }
                else sp.Generate(0.0, 1.0 / p.RotHz, 24000, rng, fl);   // one revolution / frame, stratified to 24k firings
                foreach (Firing f in fl)
                {
                    double az = f.Az * 180 / Math.PI, el = f.El * 180 / Math.PI;
                    az = ((az + 180) % 360 + 360) % 360 - 180;
                    w.WriteLine(p.Id + "," + az.ToString("0.###", ic) + "," + el.ToString("0.###", ic) + "," + f.T.ToString("0.######", ic));
                }
            }
        }

        using (StreamWriter w = new StreamWriter(Path.Combine(dir, "detection.csv")))
        {
            w.WriteLine("condition,rho,range_m,pd");
            SensorProfile v = Profiles.Vlp16();
            string[] names = { "datasheet", "sun100klx", "fog200m" };
            for (int c = 0; c < names.Length; c++)
            {
                Physics ph = new Physics(v, 1);
                Weather wx = Physics.Clear();
                wx.VisibilityKm = c == 2 ? 0.2f : 1000f;
                ph.SetWeather(wx);
                float thr = ph.Threshold((c == 1 ? 100f : v.AmbientRefKlx) * 0.1f);   // background = ambient klx x 10 % target
                foreach (float rho in new[] { 0.1f, 0.5f, 0.8f })
                    for (float m = 1f; m <= 200f; m += 1f)
                        w.WriteLine(names[c] + "," + rho.ToString("0.0", ic) + "," + m.ToString("0", ic) + "," +
                            Physics.Pd(ph.Kc * rho * ph.Transmission2(m) / (m * m), thr).ToString("0.0000", ic));
            }
        }
        Console.WriteLine("FIGURE_DATA_OK");
        return 0;
    }
}
