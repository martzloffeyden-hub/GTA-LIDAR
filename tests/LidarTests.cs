// Banc d'essai hors jeu de LiDAR V : verifie le modele physique contre les lois et les fiches techniques.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using LidarV;

internal static class LidarTests
{
    private static int fails, checks;

    private static void Check(bool ok, string what, string detail)
    {
        checks++;
        if (!ok) fails++;
        Console.WriteLine((ok ? "OK   " : "ECHEC ") + what + (detail == null ? "" : "  [" + detail + "]"));
    }

    private static float Near(float a, float b) { return Math.Abs(a - b) / Math.Max(1e-6f, Math.Abs(b)); }

    // tir simple sur une liste de surfaces ; retourne les points
    private static List<LidarPoint> Fire(Physics ph, Surface[] hits, int n, ReturnMode mode, Rng rng, Stats st, RingEdge edge, float az, V3 dir)
    {
        ShotCtx c = new ShotCtx();
        c.Origin = new V3(0, 0, 0); c.Dir = dir; c.MaxRange = ph.P.MaxRange; c.Gain = 1f; c.Bias = 0f; c.Az = az;
        LidarPoint[] o = new LidarPoint[16];
        int k = ph.Shot(ref c, hits, n, null, 0, mode, edge, rng, o, 16, st);
        List<LidarPoint> l = new List<LidarPoint>();
        for (int i = 0; i < k; i++) l.Add(o[i]);
        return l;
    }

    private static float DetectRate(Physics ph, float range, float cosI, byte cls, float rhoOverride, int n, Rng rng)
    {
        Stats st = new Stats();
        Surface[] h = { Surface.Make(range, cosI, cls) };
        h[0].Rho = rhoOverride;
        int hit = 0;
        for (int i = 0; i < n; i++) if (Fire(ph, h, 1, ReturnMode.Strongest, rng, st, null, 0f, new V3(0, 1, 0)).Count > 0) hit++;
        return hit / (float)n;
    }

    private static Physics Night(SensorProfile p)
    {
        Physics ph = new Physics(p, 7);
        ph.EdgeEffects = false;
        Weather w = Physics.Clear(); w.VisibilityKm = 1000f;   // air parfaitement clair pour comparer a la loi 1/R^2
        ph.SetWeather(w);
        return ph;
    }

    private static int Main()
    {
        Rng rng = new Rng(12345);
        Console.WriteLine("=== Bilan de liaison vs fiches techniques ===");
        foreach (SensorProfile p in Profiles.All)
        {
            Physics ph = new Physics(p, 1);
            float thr = ph.Threshold(p.AmbientRefKlx * 0.1f);
            float s = ph.Kc * 0.1f / (p.R10 * p.R10);
            float pd = Physics.Pd(s, thr);
            Check(Math.Abs(pd - 0.9f) < 0.01f, p.Id + " : cible 10 % a " + p.R10 + " m -> 90 % de detection", "Pd=" + pd.ToString("0.000"));
        }
        {
            Physics ph = Night(Profiles.Mid40());
            // la fiche Livox est donnee sous 100 klx : on reproduit cette condition (seuil de reference)
            float thr = ph.Threshold(100f * 0.1f);
            Func<float, float> r90 = rho => { float lo = 1, hi = 600; for (int i = 0; i < 50; i++) { float m = (lo + hi) / 2; if (Physics.Pd(ph.Kc * rho * ph.Transmission2(m) / (m * m), thr) > 0.9f) lo = m; else hi = m; } return lo; };
            float r20 = r90(0.2f), r80 = r90(0.8f);
            Check(Near(r20, 130f) < 0.05f, "Livox Mid-40 : 20 % -> 130 m (fiche)", r20.ToString("0.0") + " m");
            Check(Near(r80, 260f) < 0.05f, "Livox Mid-40 : 80 % -> 260 m (fiche)", r80.ToString("0.0") + " m");
            Physics h64 = Night(Profiles.Hdl64());
            float r80h = h64.RangeFor(0.8f);
            Check(r80h >= 119f, "HDL-64E : voitures/feuillage 80 % -> 120 m (borne fiche)", r80h.ToString("0.0") + " m");
        }

        Console.WriteLine("=== Detection Monte-Carlo (chaine complete) ===");
        {
            Physics ph = Night(Profiles.Vlp16());
            ph.SunEffects = false;
            float a = DetectRate(ph, 55f, 1f, Optics.Generic, 0.1f, 20000, rng);
            float b = DetectRate(ph, 80f, 1f, Optics.Generic, 0.1f, 20000, rng);
            float c = DetectRate(ph, 30f, 1f, Optics.Generic, 0.1f, 20000, rng);
            Check(Math.Abs(a - 0.9f) < 0.02f, "VLP-16 : 10 % a 55 m", a.ToString("0.000"));
            Check(b < 0.25f, "VLP-16 : 10 % a 80 m presque invisible", b.ToString("0.000"));
            Check(c > 0.999f, "VLP-16 : 10 % a 30 m toujours vu", c.ToString("0.0000"));
            float r1 = DetectRate(ph, 27.5f, 1f, Optics.Generic, 0.025f, 20000, rng);
            Check(Math.Abs(r1 - 0.9f) < 0.02f, "Loi 1/R^2 : 4x moins reflechissant -> 2x moins loin (2,5 % a 27,5 m)", r1.ToString("0.000"));
        }

        Console.WriteLine("=== Incidence, intensite, bruit de distance ===");
        {
            Physics ph = Night(Profiles.Vlp16());
            ph.SunEffects = false; ph.Blooming = false;
            Stats st = new Stats();
            double i0 = 0, i60 = 0; int n0 = 0, n60 = 0;
            double sum = 0, sum2 = 0; int nr = 0; bool quant = true;
            for (int i = 0; i < 5000; i++)
            {
                Surface[] h = { Surface.Make(10f, 1f, Optics.Generic) }; h[0].Rho = 0.5f;
                foreach (LidarPoint p in Fire(ph, h, 1, ReturnMode.Strongest, rng, st, null, 0f, new V3(0, 1, 0))) { i0 += p.Intensity; n0++; sum += p.Range; sum2 += p.Range * p.Range; nr++; if (Math.Abs(p.Range / 0.002 - Math.Round(p.Range / 0.002)) > 1e-3) quant = false; }
                h[0].CosI = 0.5f;
                foreach (LidarPoint p in Fire(ph, h, 1, ReturnMode.Strongest, rng, st, null, 0f, new V3(0, 1, 0))) { i60 += p.Intensity; n60++; }
            }
            double m0 = i0 / n0, m60 = i60 / n60;
            Check(Math.Abs(m0 - 50) < 2.5, "Intensite calibree : cible 50 % -> ~50", m0.ToString("0.0"));
            Check(Math.Abs(m60 / m0 - 0.5) < 0.05, "Loi de Lambert : 60 deg -> intensite / 2", (m60 / m0).ToString("0.000"));
            double mean = sum / nr, sd = Math.Sqrt(Math.Max(0, sum2 / nr - mean * mean));
            Check(Math.Abs(sd - 0.015) < 0.003, "Bruit de distance VLP-16 ~1,5 cm (1 sigma)", (sd * 100).ToString("0.00") + " cm");
            Check(Math.Abs(mean - 10.0) < 0.01, "Biais moyen < 1 cm a fort signal", ((mean - 10) * 100).ToString("0.00") + " cm");
            Check(quant, "Quantification 2 mm", null);
            Surface[] w = { Surface.Make(10f, 1f, Optics.Generic) }; w[0].Rho = 0.1f;
            double s10 = 0; int k10 = 0;
            for (int i = 0; i < 3000; i++) foreach (LidarPoint p in Fire(ph, w, 1, ReturnMode.Strongest, rng, st, null, 0f, new V3(0, 1, 0))) { s10 += p.Intensity; k10++; }
            Check(Math.Abs(s10 / k10 - 10) < 1.5, "Cible 10 % -> intensite ~10", (s10 / k10).ToString("0.0"));
            Surface[] sign = { Surface.Make(20f, 0.9f, Optics.Sign) };
            byte ir = 0; foreach (LidarPoint p in Fire(ph, sign, 1, ReturnMode.Strongest, rng, st, null, 0f, new V3(0, 1, 0))) if (p.Kind != Kind.Bloom) ir = p.Intensity;
            Check(ir > 100, "Panneau retroreflechissant -> intensite > 100", ir.ToString());
            Surface[] close = { Surface.Make(1.5f, 1f, Optics.Sign) };
            byte ic = 0; foreach (LidarPoint p in Fire(ph, close, 1, ReturnMode.Strongest, rng, st, null, 0f, new V3(0, 1, 0))) if (p.Kind != Kind.Bloom) ic = p.Intensity;
            Check(ic == 255, "Retroreflecteur a 1,5 m : saturation 255", ic.ToString());
            ph.Blooming = true;
            Stats sb = new Stats();
            for (int i = 0; i < 200; i++) Fire(ph, sign, 1, ReturnMode.Strongest, rng, sb, null, 0f, new V3(0, 1, 0));
            Check(sb.Blooms > 200, "Halo (blooming) autour des retroreflecteurs", sb.Blooms + " points de halo / 200 tirs");
        }

        Console.WriteLine("=== Materiaux et meteo ===");
        {
            Physics ph = Night(Profiles.Vlp16()); ph.SunEffects = false;
            float dry = DetectRate(ph, 25f, (float)Math.Cos(80 * Math.PI / 180), Optics.Asphalt, -1f, 20000, rng);
            Weather w = ph.WeatherNow; w.Wetness = 1f; ph.SetWeather(w);
            float wet = DetectRate(ph, 25f, (float)Math.Cos(80 * Math.PI / 180), Optics.Asphalt, -1f, 20000, rng);
            Check(wet < dry - 0.3f, "Chaussee mouillee a 25 m (incidence rasante) : trous dans le nuage", "sec " + dry.ToString("0.00") + " / mouille " + wet.ToString("0.00"));
            w.Wetness = 0f; ph.SetWeather(w);
            float spec;
            float black = Optics.PaintRho(0, out spec), white = Optics.PaintRho(111, out spec);
            float b60 = DetectRate(ph, 40f, 0.5f, Optics.CarPaint, black, 20000, rng);
            float w60 = DetectRate(ph, 40f, 0.5f, Optics.CarPaint, white, 20000, rng);
            float b0 = DetectRate(ph, 40f, 1f, Optics.CarPaint, black, 20000, rng);
            Check(b60 < 0.5f && w60 > 0.99f, "Voiture noire a 40 m, 60 deg : quasi invisible (blanche : vue)", "noire " + b60.ToString("0.00") + " / blanche " + w60.ToString("0.00"));
            Check(b0 > 0.99f, "Voiture noire de face : reflet speculaire du vernis", b0.ToString("0.00"));

            Stats st = new Stats();
            int atWall = 0, total = 0;
            for (int i = 0; i < 4000; i++)
            {
                Surface[] h = { Surface.Make(5f, (float)Math.Cos(30 * Math.PI / 180), Optics.Glass), Surface.Make(12f, 0.9f, Optics.Concrete) };
                foreach (LidarPoint p in Fire(ph, h, 2, ReturnMode.Strongest, rng, st, null, 0f, new V3(0, 1, 0))) { total++; if (Math.Abs(p.Range - 12f) < 0.2f) atWall++; }
            }
            Check(atWall > 0.97f * total, "Vitre a 30 deg : le faisceau la traverse (mur derriere)", atWall + "/" + total);
            Physics phd = Night(Profiles.Vlp16()); phd.SunEffects = false;
            int dualBoth = 0;
            for (int i = 0; i < 1000; i++)
            {
                Surface[] h = { Surface.Make(5f, 1f, Optics.Glass), Surface.Make(12f, 0.9f, Optics.Concrete) };
                List<LidarPoint> l = Fire(phd, h, 2, ReturnMode.Dual, rng, st, null, 0f, new V3(0, 1, 0));
                if (l.Count >= 2 && Math.Abs(l[0].Range - 5f) < 0.2f && Math.Abs(l[1].Range - 12f) < 0.2f) dualBoth++;
            }
            Check(dualBoth > 950, "Double retour : reflet de la vitre (le plus fort) + mur (le dernier)", dualBoth + "/1000");

            float a25 = Physics.Alpha(1000f, 905f, 25f, 0f) * 1000f;
            Check(Math.Abs(a25 - 0.365f * (float)Math.Pow(25, 0.63)) < 0.05f, "Extinction pluie 25 mm/h ~2,8 /km", a25.ToString("0.00") + " /km");
            Physics fog = new Physics(Profiles.Vlp16(), 3); fog.SunEffects = false;
            Weather fw = Physics.Clear();
            float[] vis = { 0.03f, 0.2f, 1.0f };
            float[] pf = new float[3];
            for (int k = 0; k < 3; k++)
            {
                fw.VisibilityKm = vis[k]; fog.SetWeather(fw);
                Stats fs = new Stats();
                for (int i = 0; i < 5000; i++) Fire(fog, new Surface[0], 0, ReturnMode.Strongest, rng, fs, null, 0f, new V3(0, 0.6f, 0.8f));   // visee du ciel
                pf[k] = fs.ByKind[Kind.Fog] / 5000f;
            }
            Check(pf[0] > 0.6f && pf[1] > 0.02f && pf[1] < 0.6f && pf[2] < 0.01f, "Brouillard (visee du ciel) : 'mur' de points pres du capteur, dense seulement par brouillard epais",
                "V=30 m " + pf[0].ToString("0.00") + " / 200 m " + pf[1].ToString("0.00") + " / 1 km " + pf[2].ToString("0.000"));
            fw.VisibilityKm = 0.05f; fog.SetWeather(fw);
            float rf = fog.RangeFor(0.1f);
            Check(rf < 25f, "Brouillard 50 m : portee sur cible 10 % effondree", rf.ToString("0.0") + " m");
            Physics rain = Night(Profiles.Vlp16()); rain.SunEffects = false;
            Weather rw = rain.WeatherNow; rw.RainMmH = 25f; rain.SetWeather(rw);
            Stats rs = new Stats();
            for (int i = 0; i < 20000; i++) { Surface[] h = { Surface.Make(30f, 0.8f, Optics.Concrete) }; Fire(rain, h, 1, ReturnMode.Strongest, rng, rs, null, 0f, new V3(0, 1, 0)); }
            float pr = rs.ByKind[Kind.Rain] / 20000f;
            Check(pr > 0.02f && pr < 0.06f, "Pluie forte : gouttes detectees pres du capteur (2-6 % des tirs)", (pr * 100).ToString("0.0") + " %");
            rw.Covered = true; rain.SetWeather(rw); rs.Clear();
            for (int i = 0; i < 5000; i++) { Surface[] h = { Surface.Make(30f, 0.8f, Optics.Concrete) }; Fire(rain, h, 1, ReturnMode.Strongest, rng, rs, null, 0f, new V3(0, 1, 0)); }
            Check(rs.ByKind[Kind.Rain] == 0, "Sous abri : aucune goutte", null);
            Physics n905 = Night(Profiles.Vlp16()), n1550 = Night(Profiles.Tls());
            n905.SunEffects = n1550.SunEffects = false; n905.Blooming = n1550.Blooming = false;
            double sn9 = 0, sn15 = 0; int c9 = 0, c15 = 0; Stats ss = new Stats();
            for (int i = 0; i < 2000; i++)
            {
                Surface[] h = { Surface.Make(10f, 1f, Optics.Snow) };
                foreach (LidarPoint p in Fire(n905, h, 1, ReturnMode.Strongest, rng, ss, null, 0f, new V3(0, 1, 0))) { sn9 += p.Intensity; c9++; }
                foreach (LidarPoint p in Fire(n1550, h, 1, ReturnMode.Strongest, rng, ss, null, 0f, new V3(0, 1, 0))) { sn15 += p.Intensity; c15++; }
            }
            Check(c15 > 0 && sn15 / c15 < 0.25 * (sn9 / c9), "Neige : brillante a 905 nm, sombre a 1550 nm (absorption de la glace)", (sn9 / c9).ToString("0") + " vs " + (sn15 / Math.Max(1, c15)).ToString("0"));
        }

        Console.WriteLine("=== Pixels mixtes, soleil, Doppler ===");
        {
            Physics ph = Night(Profiles.Vlp16()); ph.SunEffects = false; ph.EdgeEffects = true;
            RingEdge edge = new RingEdge();
            Stats st = new Stats();
            int between = 0, total = 0;
            float step = 0.0035f;   // 0,2 deg : pas azimutal reel du VLP-16 a 10 Hz
            for (int i = 0; i < 20000; i++)
            {
                float r = (i / 3) % 2 == 0 ? 10f : 10.6f;   // marche de 60 cm : echos confondus (< largeur d'impulsion)
                Surface[] h = { Surface.Make(r, 0.95f, Optics.Concrete) };
                V3 d = new V3((float)Math.Sin(i * step), (float)Math.Cos(i * step), 0f);
                foreach (LidarPoint p in Fire(ph, h, 1, ReturnMode.Strongest, rng, st, edge, i * step, d)) { total++; if (p.Range > 10.1f && p.Range < 10.5f) between++; }
            }
            Check(between > 0.03f * total && between < 0.35f * total, "Bords : points 'fantomes' entre avant-plan et fond", (100f * between / total).ToString("0.0") + " % des points");

            Physics sun = new Physics(Profiles.Vlp16(), 5);
            Weather w = Physics.Clear();
            w.SunDir = new V3(0, 1, 0.02f).Normalized(); w.SunKlx = 100f; w.SkyKlx = 15f;
            sun.SetWeather(w);
            Stats ss = new Stats();
            for (int i = 0; i < 2000; i++) { Surface[] h = { Surface.Make(30f, 1f, Optics.Concrete) }; Fire(sun, h, 1, ReturnMode.Strongest, rng, ss, null, 0f, w.SunDir); }
            Check(ss.ByKind[Kind.Sun] > 600, "Visee du soleil : detecteur ebloui (faux points)", ss.ByKind[Kind.Sun] + "/2000");
            Physics fm = new Physics(Profiles.Fmcw(), 5); fm.SetWeather(w);
            Stats sf = new Stats();
            for (int i = 0; i < 2000; i++) { Surface[] h = { Surface.Make(30f, 1f, Optics.Concrete) }; Fire(fm, h, 1, ReturnMode.Strongest, rng, sf, null, 0f, w.SunDir); }
            Check(sf.ByKind[Kind.Sun] == 0, "FMCW (detection coherente) : insensible au soleil", null);
            Physics day = new Physics(Profiles.Os1(), 5); Physics night = Night(Profiles.Os1());
            Weather dw = Physics.Clear(); dw.SunDir = new V3(0, -0.5f, 0.85f).Normalized(); dw.SunKlx = 100f; dw.SkyKlx = 15f; day.SetWeather(dw);
            float pDay = DetectRate(day, 120f, 1f, Optics.Generic, 0.1f, 10000, rng), pNight = DetectRate(night, 120f, 1f, Optics.Generic, 0.1f, 10000, rng);
            Check(pNight > pDay + 0.3f, "OS1 : portee plus grande la nuit qu'en plein soleil (cible 10 % a 120 m)", "jour " + pDay.ToString("0.00") + " / nuit " + pNight.ToString("0.00"));

            Physics f = Night(Profiles.Fmcw());
            Stats sv = new Stats();
            double vs = 0; int vn = 0;
            for (int i = 0; i < 2000; i++)
            {
                Surface[] h = { Surface.Make(50f, 1f, Optics.CarPaint) }; h[0].Rho = 0.5f; h[0].Vel = new V3(0, 10f, 0);
                foreach (LidarPoint p in Fire(f, h, 1, ReturnMode.Strongest, rng, sv, null, 0f, new V3(0, 1, 0))) { vs += p.Vel; vn++; }
            }
            Check(Math.Abs(vs / vn - 10.0) < 0.05, "FMCW : vitesse radiale d'une voiture a 10 m/s", (vs / vn).ToString("0.000") + " m/s");
        }

        Console.WriteLine("=== Motifs de balayage ===");
        {
            SensorProfile v = Profiles.Vlp16();
            ScanPattern sp = new ScanPattern(v);
            List<Firing> fl = new List<Firing>();
            sp.Generate(0.0, 0.1, int.MaxValue, rng, fl);
            Check(Math.Abs(fl.Count - 28935) <= 16, "VLP-16 : 289 350 tirs/s (16 lasers, cycle 55,296 us)", fl.Count + " tirs / 100 ms");
            float dAz = (float)((fl[16].Az - fl[0].Az) * 180 / Math.PI);
            Check(Math.Abs(dAz - 0.199f) < 0.002f, "Resolution azimutale 0,2 deg a 10 Hz", dAz.ToString("0.0000") + " deg");
            Check(sp.Ring[0] == 0 && sp.Ring[15] == 15 && sp.Ring[1] == 8, "Anneaux tries par elevation (champ ring ROS)", null);
            fl.Clear();
            int[] sectors = new int[36]; int[] rings = new int[16];
            for (int f = 0; f < 10; f++) sp.Generate(f * 0.1, (f + 1) * 0.1, 1000, rng, fl);
            foreach (Firing x in fl) { double a = x.Az % (2 * Math.PI); if (a < 0) a += 2 * Math.PI; sectors[(int)(a / (2 * Math.PI) * 36) % 36]++; rings[sp.Ring[x.Channel]]++; }
            int smin = int.MaxValue, smax = 0; foreach (int s in sectors) { smin = Math.Min(smin, s); smax = Math.Max(smax, s); }
            int rmin = int.MaxValue; foreach (int r in rings) rmin = Math.Min(rmin, r);
            Check(smin > 0.8 * 10000 / 36 && smax < 1.2 * 10000 / 36 && rmin > 0.8 * 10000 / 16, "Sous-echantillonnage stratifie : couverture uniforme (azimut et anneaux)", "secteurs " + smin + "-" + smax + ", anneau min " + rmin);

            SensorProfile l = Profiles.Mid40();
            float[] cov = new float[3]; double[] T = { 0.1, 0.5, 1.0 };
            for (int k = 0; k < 3; k++)
            {
                double cell = 0.25, R = l.RosetteFov / 2.0; int n = (int)Math.Ceiling(2 * R / cell);
                bool[] g = new bool[n * n];
                long pts = (long)(T[k] * l.PointsPerSecond);
                for (long i = 0; i < pts; i++)
                {
                    float az, el; ScanPattern.RosetteDir(l, i / l.PointsPerSecond, out az, out el);
                    int ix = Math.Min(n - 1, (int)((az + R) / cell)), iy = Math.Min(n - 1, (int)((el + R) / cell));
                    g[ix * n + iy] = true;
                }
                int inDisk = 0, hit = 0;
                for (int ix = 0; ix < n; ix++) for (int iy = 0; iy < n; iy++)
                {
                    double cx = (ix + 0.5) * cell - R, cy = (iy + 0.5) * cell - R;
                    if (cx * cx + cy * cy > R * R) continue;
                    inDisk++; if (g[ix * n + iy]) hit++;
                }
                cov[k] = hit / (float)inDisk;
            }
            Check(Math.Abs(cov[0] - 0.20f) < 0.04f && Math.Abs(cov[1] - 0.68f) < 0.04f && Math.Abs(cov[2] - 0.93f) < 0.04f,
                "Livox rosace : couverture 20/68/93 % a 0,1/0,5/1 s (fiche)", (cov[0] * 100).ToString("0") + "/" + (cov[1] * 100).ToString("0") + "/" + (cov[2] * 100).ToString("0") + " %");
            ScanPattern dome = new ScanPattern(Profiles.Tls());
            dome.SetDomeResolution(2f);
            List<Firing> df = new List<Firing>();
            while (dome.DomeIndex < dome.DomeTotal) dome.Generate(0, 1, 5000, rng, df);
            float elMin = float.MaxValue, elMax = float.MinValue; foreach (Firing x in df) { elMin = Math.Min(elMin, x.El); elMax = Math.Max(elMax, x.El); }
            Check(df.Count == dome.DomeTotal && dome.DomeCols == 180 && Math.Abs(elMin * 180 / Math.PI + 55) < 0.01 && Math.Abs(elMax * 180 / Math.PI - 90) < 0.01,
                "Scanner terrestre : dome complet 360 deg x -55..+90 deg", df.Count + " tirs, " + dome.DomeCols + " x " + dome.DomeRows);
        }

        Console.WriteLine("=== Geometrie, soleil, utilitaires ===");
        {
            V3 jun = Physics.SunDirection(5, 21, 12f, 34.05f), dec = Physics.SunDirection(11, 21, 12f, 34.05f);
            float ej = (float)(Math.Asin(jun.Z) * 180 / Math.PI), ed = (float)(Math.Asin(dec.Z) * 180 / Math.PI);
            Check(Math.Abs(ej - 79.4f) < 1f && Math.Abs(ed - 32.5f) < 1f, "Soleil a midi a Los Santos : 79 deg en juin, 32 deg en decembre", ej.ToString("0.0") + " / " + ed.ToString("0.0"));
            V3 morning = Physics.SunDirection(2, 20, 7f, 34.05f);
            Check(morning.X > 0.5f, "Le soleil se leve a l'est", morning.ToString());
            Pose a = new Pose(); a.O = new V3(0, 0, 0); a.R = new V3(1, 0, 0); a.F = new V3(0, 1, 0); a.U = new V3(0, 0, 1);
            Pose b = a; b.O = new V3(0, 2f, 0);   // 20 m/s pendant un tour de 0,1 s
            V3 wall = new V3(5, 10, 0);
            V3 raw = b.ToWorld(a.ToSensor(wall));
            Check(Math.Abs((raw - wall).Length() - 2f) < 1e-4f, "Distorsion de mouvement sans compensation = deplacement pendant le tour", (raw - wall).Length().ToString("0.000") + " m");
            Volume vol = new Volume(); vol.C = new V3(0, 5, 0); vol.Ax = new V3(1, 0, 0); vol.Ay = new V3(0, 1, 0); vol.Az = new V3(0, 0, 1);
            float t0, t1; bool ok = Physics.RayEllipsoid(new V3(0, 0, 0), new V3(0, 1, 0), vol, out t0, out t1);
            Check(ok && Math.Abs(t0 - 4f) < 1e-4f && Math.Abs(t1 - 6f) < 1e-4f, "Intersection rayon / nuage ellipsoidal", t0 + " .. " + t1);
            Check(Physics.Half(1f) == 0x3C00 && Physics.Half(-2f) == 0xC000, "Conversion demi-flottant (GPU)", null);
            Check(Physics.Joaat("adder") == 0xB779A091u, "Hash joaat (modeles GTA)", Physics.Joaat("adder").ToString("X8"));
            Check(Optics.FromMaterialName("TarmacPainted") == Optics.LanePaint && Optics.FromMaterialName("CarGlassWeak") == Optics.CarGlass
                && Optics.FromMaterialName("Leaves") == Optics.Foliage && Optics.FromMaterialName("MetalChainLinkLarge") == Optics.ChainLink
                && Optics.FromMaterialName("Head") == Optics.Body && Optics.FromMaterialName("Temp05") == Optics.Generic, "Correspondance materiaux GTA -> optique", null);
        }

        Console.WriteLine("=== Performance ===");
        {
            Physics ph = new Physics(Profiles.Os1(), 9);
            Weather w = Physics.Clear(); w.RainMmH = 5f; w.Wetness = 0.6f; w.SunDir = new V3(0.3f, 0.2f, 0.9f).Normalized(); w.SunKlx = 80; w.SkyKlx = 15;
            ph.SetWeather(w);
            RingEdge edge = new RingEdge(); Stats st = new Stats();
            LidarPoint[] o = new LidarPoint[16];
            Surface[] h = { Surface.Make(3f, 0.7f, Optics.Glass), Surface.Make(20f, 0.8f, Optics.Concrete) };
            Stopwatch sw = Stopwatch.StartNew();
            int N = 200000;
            for (int i = 0; i < N; i++)
            {
                ShotCtx c = new ShotCtx(); c.Dir = new V3(0, 1, 0); c.MaxRange = 200; c.Gain = 1; c.Az = i * 0.001f;
                ph.Shot(ref c, h, 2, null, 0, ReturnMode.Dual, edge, rng, o, 16, st);
            }
            double us = sw.Elapsed.TotalMilliseconds * 1000.0 / N;
            Check(us < 10.0, "Cout du modele par tir negligeable devant une sonde GTA (30-80 us mesures en jeu)", us.ToString("0.00") + " us");
        }

        Console.WriteLine();
        Console.WriteLine(fails == 0 ? ("TOUS LES TESTS PASSENT (" + checks + ")") : (fails + " ECHEC(S) sur " + checks));
        return fails == 0 ? 0 : 1;
    }
}
