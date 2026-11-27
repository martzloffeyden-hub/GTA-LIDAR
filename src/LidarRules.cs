// LiDAR V : modele physique du capteur, independant du jeu (teste hors jeu par tests\LidarTests.exe).
// Bilan de liaison (1/R^2, reflectivite NIR par materiau, incidence, BRDF speculaire, retroreflexion), seuil de
// detection bruite (lumiere solaire), attenuation atmospherique (Kim/Koschmieder, pluie, neige), retrodiffusion du
// brouillard, gouttes/flocons, pixels mixtes de bord (empreinte du faisceau), fusion d'echos, modes de retour,
// bruit/marche/quantification de distance, intensite calibree 8 bits, Doppler FMCW, motifs de balayage reels.
using System;
using System.Collections.Generic;

namespace LidarV
{
    public struct V3
    {
        public float X, Y, Z;
        public V3(float x, float y, float z) { X = x; Y = y; Z = z; }
        public static V3 operator +(V3 a, V3 b) { return new V3(a.X + b.X, a.Y + b.Y, a.Z + b.Z); }
        public static V3 operator -(V3 a, V3 b) { return new V3(a.X - b.X, a.Y - b.Y, a.Z - b.Z); }
        public static V3 operator *(V3 a, float s) { return new V3(a.X * s, a.Y * s, a.Z * s); }
        public static V3 operator -(V3 a) { return new V3(-a.X, -a.Y, -a.Z); }
        public static float Dot(V3 a, V3 b) { return a.X * b.X + a.Y * b.Y + a.Z * b.Z; }
        public static V3 Cross(V3 a, V3 b) { return new V3(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X); }
        public float Length() { return (float)Math.Sqrt(X * X + Y * Y + Z * Z); }
        public V3 Normalized() { float l = Length(); return l > 1e-9f ? this * (1f / l) : new V3(0f, 0f, 1f); }
        public static V3 Lerp(V3 a, V3 b, float t) { return a + (b - a) * t; }
        public override string ToString() { return string.Format("({0:0.###}, {1:0.###}, {2:0.###})", X, Y, Z); }
    }

    /// <summary>Repere du capteur : R = droite, F = avant, U = haut, O = origine (monde).</summary>
    public struct Pose
    {
        public V3 O, R, F, U;
        public V3 ToWorld(V3 s) { return O + R * s.X + F * s.Y + U * s.Z; }
        public V3 DirToWorld(V3 s) { return R * s.X + F * s.Y + U * s.Z; }
        public V3 ToSensor(V3 w) { V3 d = w - O; return new V3(V3.Dot(d, R), V3.Dot(d, F), V3.Dot(d, U)); }
        public static Pose Lerp(Pose a, Pose b, float t)
        {
            Pose p;
            p.O = V3.Lerp(a.O, b.O, t);
            p.F = V3.Lerp(a.F, b.F, t).Normalized();
            V3 u = V3.Lerp(a.U, b.U, t);
            p.R = V3.Cross(p.F, u).Normalized();
            p.U = V3.Cross(p.R, p.F).Normalized();
            return p;
        }
    }

    /// <summary>xorshift128+ : rapide, sans allocation, reproductible (graine).</summary>
    public sealed class Rng
    {
        private ulong s0, s1;
        private bool haveSpare; private float spare;
        public Rng(ulong seed) { s0 = seed ^ 0x9E3779B97F4A7C15UL; s1 = (seed * 0xBF58476D1CE4E5B9UL) ^ 0x94D049BB133111EBUL; if (s0 == 0 && s1 == 0) s1 = 1; for (int i = 0; i < 8; i++) Next(); }
        public ulong Next() { ulong x = s0, y = s1; s0 = y; x ^= x << 23; s1 = x ^ y ^ (x >> 17) ^ (y >> 26); return s1 + y; }
        public float Float() { return (Next() >> 40) * (1f / 16777216f); }
        public float Range(float a, float b) { return a + (b - a) * Float(); }
        public float Gauss()
        {
            if (haveSpare) { haveSpare = false; return spare; }
            float u, v, s;
            do { u = Float() * 2f - 1f; v = Float() * 2f - 1f; s = u * u + v * v; } while (s >= 1f || s == 0f);
            float m = (float)Math.Sqrt(-2.0 * Math.Log(s) / s);
            spare = v * m; haveSpare = true;
            return u * m;
        }
    }

    public enum PatternKind { Spinning, Rosette, Raster, Dome }
    public enum ReturnMode { Strongest, Last, First, Dual }

    public static class Kind
    {
        public const byte Surface = 0, Glass = 1, Foliage = 2, Water = 3, Rain = 4, Fog = 5, Snow = 6, Spray = 7, Dust = 8,
            Sun = 9, Bloom = 10, Mixed = 11, Ego = 12, Noise = 13, Smoke = 14, Retro = 15;
        public static readonly string[] Names = { "surface", "vitre", "feuillage", "eau", "pluie", "brouillard", "neige", "projections",
            "poussiere", "soleil", "halo retro", "pixel mixte", "porteur", "fausse alarme", "fumee", "retroreflecteur" };
    }

    public sealed class SensorProfile
    {
        public string Id, Name, Note;
        public PatternKind Pattern;
        public float[] Elev;            // degres, par canal (ordre des identifiants laser)
        public float[] AzOff;           // decalage azimutal par canal (degres)
        public float[] FireUs;          // instant de tir dans la colonne (microsecondes)
        public float RotHz = 10f;
        public double ColumnPeriod;     // secondes entre deux colonnes (spinning)
        public float WavelengthNm = 905f;
        public float R10 = 100f;        // portee a 90 % de detection sur cible lambertienne 10 %
        public float AmbientRefKlx;     // eclairement solaire de la mesure de la fiche (0 = nuit/interieur)
        public float MinRange = 0.5f, MaxRange = 100f;
        public float Sigma0 = 0.015f, SigmaK;  // bruit de distance 1 sigma = Sigma0 + SigmaK * R
        public float Quantum = 0.002f;
        public float DivH = 0.003f, DivV = 0.0015f;  // divergence (rad)
        public float MergeDist = 0.9f;  // separation minimale de deux echos (largeur d'impulsion * c / 2)
        public bool Dual;
        public bool Fmcw;
        public float SigmaVel = 0.05f;
        public float SunSens = 1f;
        public double PointsPerSecond;
        public float GainSpread = 0.04f, BiasSpread = 0.008f;
        public float RosetteFov = 38.4f, RosetteF1 = 123.70f, RosetteF2 = 96.11f;
        public float RasterH = 120f, RasterV = 30f; public int RasterRows = 64, RasterCols = 768;
        public float DomeElevMin = -55f, DomeElevMax = 90f, DomeRes = 0.36f;
        public float PuckHeight = 0.08f;
        public int Channels { get { return Elev == null ? 1 : Elev.Length; } }
    }

    public static class Profiles
    {
        public static readonly SensorProfile[] All = { Vlp16(), Hdl32(), Hdl64(), Os1(), Mid40(), Fmcw(), Tls() };

        public static SensorProfile ById(string id)
        {
            foreach (SensorProfile p in All) if (string.Equals(p.Id, id, StringComparison.OrdinalIgnoreCase)) return p;
            return All[0];
        }

        private static float[] Fill(int n, Func<int, float> f) { float[] a = new float[n]; for (int i = 0; i < n; i++) a[i] = f(i); return a; }

        public static SensorProfile Vlp16()
        {
            SensorProfile p = new SensorProfile();
            p.Id = "VLP16"; p.Name = "Velodyne VLP-16 (Puck)"; p.Note = "16 canaux +-15 deg, 903 nm, 18,08 kHz, double retour";
            p.Pattern = PatternKind.Spinning;
            p.Elev = new float[] { -15, 1, -13, 3, -11, 5, -9, 7, -7, 9, -5, 11, -3, 13, -1, 15 };
            p.AzOff = new float[16];
            p.FireUs = Fill(16, i => i * 2.304f);
            p.RotHz = 10f; p.ColumnPeriod = 55.296e-6;
            p.WavelengthNm = 903f; p.R10 = 55f; p.AmbientRefKlx = 0f; p.MinRange = 0.4f; p.MaxRange = 100f;
            p.Sigma0 = 0.015f; p.Quantum = 0.002f; p.DivH = 0.003f; p.DivV = 0.0015f; p.MergeDist = 0.9f; p.Dual = true;
            p.PointsPerSecond = 16 / 55.296e-6;
            return p;
        }

        public static SensorProfile Hdl32()
        {
            SensorProfile p = new SensorProfile();
            p.Id = "HDL32"; p.Name = "Velodyne HDL-32E"; p.Note = "32 canaux -30,67/+10,67 deg, 903 nm, double retour";
            p.Pattern = PatternKind.Spinning;
            p.Elev = new float[] { -30.67f, -9.33f, -29.33f, -8.00f, -28.00f, -6.67f, -26.67f, -5.33f, -25.33f, -4.00f, -24.00f, -2.67f, -22.67f, -1.33f, -21.33f, 0.00f,
                -20.00f, 1.33f, -18.67f, 2.67f, -17.33f, 4.00f, -16.00f, 5.33f, -14.67f, 6.67f, -13.33f, 8.00f, -12.00f, 9.33f, -10.67f, 10.67f };
            p.AzOff = new float[32];
            p.FireUs = Fill(32, i => i * 1.152f);
            p.RotHz = 10f; p.ColumnPeriod = 46.08e-6;
            p.WavelengthNm = 903f; p.R10 = 45f; p.MinRange = 1.0f; p.MaxRange = 100f;
            p.Sigma0 = 0.01f; p.Quantum = 0.002f; p.DivH = 0.0028f; p.DivV = 0.0028f; p.MergeDist = 0.9f; p.Dual = true;
            p.PointsPerSecond = 32 / 46.08e-6;
            return p;
        }

        public static SensorProfile Hdl64()
        {
            SensorProfile p = new SensorProfile();
            p.Id = "HDL64"; p.Name = "Velodyne HDL-64E S2 (type KITTI)"; p.Note = "64 canaux +2/-24,8 deg, deux blocs, corrections azimutales par laser";
            p.Pattern = PatternKind.Spinning;
            p.Elev = Fill(64, i => i < 32 ? 2.0f - i * (10.333f / 31f) : -8.83f - (i - 32) * (15.5f / 31f));
            // corrections de rotation simulees (les vrais fichiers d'etalonnage donnent ~+-8 deg par groupe de lasers)
            p.AzOff = Fill(64, i => ((i % 4) - 1.5f) * 2.6f + ((i / 4) % 2 == 0 ? 0.4f : -0.4f));
            p.FireUs = Fill(64, i => (i % 32) * 1.5f);
            p.RotHz = 10f; p.ColumnPeriod = 1.0 / (10.0 * 2083.0);
            p.WavelengthNm = 905f; p.R10 = 50f; p.MinRange = 0.9f; p.MaxRange = 120f;
            p.Sigma0 = 0.015f; p.Quantum = 0.002f; p.DivH = 0.002f; p.DivV = 0.002f; p.MergeDist = 0.9f; p.Dual = false;
            p.PointsPerSecond = 64 * 10.0 * 2083.0;
            return p;
        }

        public static SensorProfile Os1()
        {
            SensorProfile p = new SensorProfile();
            p.Id = "OS1"; p.Name = "Ouster OS1-128 (Rev 7)"; p.Note = "128 canaux +-22,5 deg, 865 nm, colonnes decalees, 90 m @10 % sous 100 klx";
            p.Pattern = PatternKind.Spinning;
            p.Elev = Fill(128, i => 22.5f - i * (45f / 127f));
            float[] stag = { 4.2f, 1.4f, -1.4f, -4.2f };
            p.AzOff = Fill(128, i => stag[i % 4]);
            p.FireUs = new float[128];
            p.RotHz = 10f; p.ColumnPeriod = 1.0 / (10.0 * 1024.0);
            p.WavelengthNm = 865f; p.R10 = 90f; p.AmbientRefKlx = 100f; p.MinRange = 0.5f; p.MaxRange = 200f;
            p.Sigma0 = 0.007f; p.SigmaK = 0.0008f; p.Quantum = 0.001f; p.DivH = 0.00314f; p.DivV = 0.00314f; p.MergeDist = 0.6f; p.Dual = true;
            p.SunSens = 0.8f;
            p.PointsPerSecond = 128 * 1024 * 10.0;
            return p;
        }

        public static SensorProfile Mid40()
        {
            SensorProfile p = new SensorProfile();
            p.Id = "MID40"; p.Name = "Livox Mid-40 (rosace non repetitive)"; p.Note = "disque 38,4 deg, prismes de Risley, 100 000 pts/s, 90 m @10 % sous 100 klx";
            p.Pattern = PatternKind.Rosette;
            p.Elev = new float[] { 0f }; p.AzOff = new float[1]; p.FireUs = new float[1];
            p.WavelengthNm = 905f; p.R10 = 90f; p.AmbientRefKlx = 100f; p.MinRange = 1.0f; p.MaxRange = 260f;
            p.Sigma0 = 0.02f; p.Quantum = 0.001f; p.DivH = 0.00052f; p.DivV = 0.0049f; p.MergeDist = 1.0f; p.Dual = false;
            p.PointsPerSecond = 100000;
            return p;
        }

        public static SensorProfile Fmcw()
        {
            SensorProfile p = new SensorProfile();
            p.Id = "FMCW"; p.Name = "LiDAR 4D FMCW 1550 nm (type Aeries)"; p.Note = "detection coherente : vitesse radiale par point, insensible au soleil";
            p.Pattern = PatternKind.Raster;
            p.Elev = new float[] { 0f }; p.AzOff = new float[1]; p.FireUs = new float[1];
            p.RasterH = 120f; p.RasterV = 30f; p.RasterRows = 64; p.RasterCols = 768; p.RotHz = 10f;
            p.WavelengthNm = 1550f; p.R10 = 200f; p.MinRange = 0.5f; p.MaxRange = 500f;
            p.Sigma0 = 0.02f; p.Quantum = 0.002f; p.DivH = 0.0007f; p.DivV = 0.0007f; p.MergeDist = 0.15f; p.Dual = false;
            p.Fmcw = true; p.SigmaVel = 0.03f; p.SunSens = 0f;
            p.PointsPerSecond = 64 * 768 * 10.0;
            return p;
        }

        public static SensorProfile Tls()
        {
            SensorProfile p = new SensorProfile();
            p.Id = "TLS"; p.Name = "Scanner terrestre sur trepied (type RTC360)"; p.Note = "dome 360 x 300 deg, 1550 nm, 2 M pts/s, precision millimetrique";
            p.Pattern = PatternKind.Dome;
            p.Elev = new float[] { 0f }; p.AzOff = new float[1]; p.FireUs = new float[1];
            p.WavelengthNm = 1550f; p.R10 = 70f; p.MinRange = 0.5f; p.MaxRange = 130f;
            p.Sigma0 = 0.0007f; p.SigmaK = 0.00004f; p.Quantum = 0.0001f; p.DivH = 0.0005f; p.DivV = 0.0005f; p.MergeDist = 0.25f; p.Dual = false;
            p.SunSens = 0.25f; p.GainSpread = 0.01f; p.BiasSpread = 0.0003f;
            p.PointsPerSecond = 2000000;
            return p;
        }
    }

    // ================================================================== motifs de balayage
    public struct Firing { public double T; public int Channel; public float Az, El; }

    public sealed class ScanPattern
    {
        private readonly SensorProfile p;
        public readonly int[] Ring;          // rang trie par elevation croissante (0 = plus bas), comme le champ "ring" ROS
        public long DomeIndex;                // progression du scanner terrestre
        public long DomeTotal;
        public int DomeCols, DomeRows;
        public ScanPattern(SensorProfile profile)
        {
            p = profile;
            int n = p.Channels;
            Ring = new int[n];
            for (int i = 0; i < n; i++) { int r = 0; for (int j = 0; j < n; j++) if (p.Elev[j] < p.Elev[i] || (p.Elev[j] == p.Elev[i] && j < i)) r++; Ring[i] = r; }
            if (p.Pattern == PatternKind.Dome) SetDomeResolution(p.DomeRes);
        }

        public void SetDomeResolution(float resDeg)
        {
            DomeCols = (int)Math.Round(360.0 / resDeg);
            DomeRows = (int)Math.Round((p.DomeElevMax - p.DomeElevMin) / resDeg) + 1;
            DomeTotal = (long)DomeCols * DomeRows;
            DomeIndex = 0;
        }

        /// <summary>Tirs reels compris dans [t0, t1). Si leur nombre depasse le budget, echantillonnage stratifie
        /// de la vraie grille de tir (memes azimuts/canaux que le capteur, densite reduite, couverture complete dans le temps).</summary>
        public void Generate(double t0, double t1, int budget, Rng rng, List<Firing> outList)
        {
            if (t1 <= t0 || budget <= 0) return;
            switch (p.Pattern)
            {
                case PatternKind.Spinning: Spinning(t0, t1, budget, rng, outList); break;
                case PatternKind.Rosette: Rosette(t0, t1, budget, rng, outList); break;
                case PatternKind.Raster: Raster(t0, t1, budget, rng, outList); break;
                default: Dome(budget, outList); break;
            }
        }

        private void Spinning(double t0, double t1, int budget, Rng rng, List<Firing> o)
        {
            int ch = p.Channels;
            double colT = p.ColumnPeriod;
            long k0 = (long)Math.Ceiling(t0 / colT), k1 = (long)Math.Ceiling(t1 / colT);
            long cols = k1 - k0;
            if (cols <= 0) return;
            long total = cols * ch;
            if (total <= budget)
            {
                for (long k = k0; k < k1; k++) for (int c = 0; c < ch; c++) o.Add(Spin(k, c, colT));
                return;
            }
            double phase = rng.Float();
            for (int i = 0; i < budget; i++)
            {
                double u = (i + rng.Float()) / budget;
                long k = k0 + Math.Min(cols - 1, (long)(u * cols));
                int c = (int)(((i * 0.6180339887498949) + phase) % 1.0 * ch);
                if (c >= ch) c = ch - 1;
                o.Add(Spin(k, c, colT));
            }
        }

        private Firing Spin(long k, int c, double colT)
        {
            Firing f;
            f.T = k * colT + p.FireUs[c] * 1e-6;
            double rev = f.T * p.RotHz;
            f.Az = (float)((rev - Math.Floor(rev)) * 2.0 * Math.PI + p.AzOff[c] * Math.PI / 180.0);   // sens horaire vu de dessus
            f.El = (float)(p.Elev[c] * Math.PI / 180.0);
            f.Channel = c;
            return f;
        }

        /// <summary>Rosace de deux prismes de Risley contrarotatifs (frequences non commensurables : jamais deux fois le meme trajet).</summary>
        public static void RosetteDir(SensorProfile p, double t, out float azDeg, out float elDeg)
        {
            double r = p.RosetteFov / 4.0;
            double a = 2.0 * Math.PI * p.RosetteF1 * t, b = 2.0 * Math.PI * p.RosetteF2 * t;
            azDeg = (float)(r * (Math.Cos(a) + Math.Cos(b)));
            elDeg = (float)(r * (Math.Sin(a) - Math.Sin(b)));
        }

        private void Rosette(double t0, double t1, int budget, Rng rng, List<Firing> o)
        {
            double dtp = 1.0 / p.PointsPerSecond;
            long n0 = (long)Math.Ceiling(t0 / dtp), n1 = (long)Math.Ceiling(t1 / dtp);
            long n = n1 - n0;
            if (n <= 0) return;
            int count = (int)Math.Min(n, budget);
            for (int i = 0; i < count; i++)
            {
                long idx = n <= budget ? n0 + i : n0 + Math.Min(n - 1, (long)((i + rng.Float()) / count * n));
                Firing f; f.T = idx * dtp; f.Channel = 0;
                float az, el; RosetteDir(p, f.T, out az, out el);
                f.Az = az * (float)(Math.PI / 180.0); f.El = el * (float)(Math.PI / 180.0);
                o.Add(f);
            }
        }

        private void Raster(double t0, double t1, int budget, Rng rng, List<Firing> o)
        {
            int rows = p.RasterRows, cols = p.RasterCols;
            double dtp = 1.0 / (rows * cols * p.RotHz);
            long n0 = (long)Math.Ceiling(t0 / dtp), n1 = (long)Math.Ceiling(t1 / dtp);
            long n = n1 - n0;
            if (n <= 0) return;
            int count = (int)Math.Min(n, budget);
            for (int i = 0; i < count; i++)
            {
                long idx = n <= budget ? n0 + i : n0 + Math.Min(n - 1, (long)((i + rng.Float()) / count * n));
                long inFrame = idx % ((long)rows * cols);
                int row = (int)(inFrame / cols), col = (int)(inFrame % cols);
                if ((row & 1) == 1) col = cols - 1 - col;                     // balayage en aller-retour
                Firing f; f.T = idx * dtp; f.Channel = row;
                f.Az = (float)(((col + 0.5) / cols - 0.5) * p.RasterH * Math.PI / 180.0);
                f.El = (float)((0.5 - (row + 0.5) / rows) * p.RasterV * Math.PI / 180.0);
                o.Add(f);
            }
        }

        private void Dome(int budget, List<Firing> o)
        {
            for (int i = 0; i < budget && DomeIndex < DomeTotal; i++, DomeIndex++)
            {
                int col = (int)(DomeIndex / DomeRows), row = (int)(DomeIndex % DomeRows);
                if ((col & 1) == 1) row = DomeRows - 1 - row;                   // miroir tournant : aller-retour vertical
                Firing f; f.T = DomeIndex / p.PointsPerSecond; f.Channel = row;
                f.Az = (float)(col * 2.0 * Math.PI / DomeCols);
                f.El = (float)((p.DomeElevMin + row * (p.DomeElevMax - p.DomeElevMin) / (DomeRows - 1)) * Math.PI / 180.0);
                o.Add(f);
            }
        }

        /// <summary>Direction du tir dans le repere capteur (X droite, Y avant, Z haut ; azimut horaire depuis l'avant).</summary>
        public static V3 Dir(float az, float el)
        {
            float ce = (float)Math.Cos(el);
            return new V3((float)Math.Sin(az) * ce, (float)Math.Cos(az) * ce, (float)Math.Sin(el));
        }

        /// <summary>Rosace/raster : az/el sont des angles de visee (pas un azimut sur 360 deg).</summary>
        public static V3 DirFlat(float az, float el)
        {
            V3 d = new V3((float)Math.Tan(az), 1f, (float)Math.Tan(el));
            return d.Normalized();
        }
    }

    // ================================================================== materiaux (reflectivite NIR)
    public struct Optic
    {
        public string Name;
        public float Rho905, Rho1550;   // reflectivite lambertienne a incidence normale
        public float SpecGain, SpecWidth; // lobe speculaire (equivalent lambertien a incidence nulle, largeur en degres)
        public float Transmit;          // fraction transmise (vitres) : le rayon continue
        public float Porosity;          // fraction du faisceau qui passe a travers (feuillage, grillage)
        public float Retro;             // retroreflexion (equivalent lambertien), 0 = aucune
        public bool Wettable;           // s'assombrit et devient speculaire sous la pluie
        public byte Kind;
        public Optic(string n, float r9, float r15, float sg, float sw, float tr, float po, float re, bool wet, byte kind)
        { Name = n; Rho905 = r9; Rho1550 = r15; SpecGain = sg; SpecWidth = sw; Transmit = tr; Porosity = po; Retro = re; Wettable = wet; Kind = kind; }
    }

    public static class Optics
    {
        public const byte Generic = 0, Asphalt = 1, LanePaint = 2, Concrete = 3, Stone = 4, Brick = 5, SandDry = 6, SandWet = 7, Soil = 8, Mud = 9,
            Gravel = 10, Snow = 11, Ice = 12, Grass = 13, Foliage = 14, Bark = 15, Metal = 16, ChainLink = 17, Wood = 18, RoofDark = 19, Tile = 20,
            Plastic = 21, Rubber = 22, Fabric = 23, Plaster = 24, Paper = 25, Glass = 26, GlassOpaque = 27, CarPaint = 28, CarPlastic = 29,
            CarGlass = 30, Water = 31, Oil = 32, Body = 33, Screen = 34, Emissive = 35, SoftTop = 36, Hay = 37, Sign = 38, Count = 39;

        // valeurs typiques a 905 nm / 1550 nm (litterature teledetection et essais LiDAR automobiles)
        public static readonly Optic[] Table =
        {
            new Optic("generique", 0.25f, 0.25f, 0f, 0f, 0f, 0f, 0f, true, Kind.Surface),
            new Optic("enrobe", 0.10f, 0.09f, 0f, 0f, 0f, 0f, 0f, true, Kind.Surface),
            new Optic("marquage", 0.55f, 0.50f, 0f, 0f, 0f, 0f, 3f, true, Kind.Surface),
            new Optic("beton", 0.32f, 0.30f, 0f, 0f, 0f, 0f, 0f, true, Kind.Surface),
            new Optic("pierre", 0.30f, 0.32f, 0f, 0f, 0f, 0f, 0f, true, Kind.Surface),
            new Optic("brique", 0.38f, 0.42f, 0f, 0f, 0f, 0f, 0f, true, Kind.Surface),
            new Optic("sable sec", 0.45f, 0.50f, 0f, 0f, 0f, 0f, 0f, false, Kind.Surface),
            new Optic("sable mouille", 0.20f, 0.08f, 2f, 5f, 0f, 0f, 0f, false, Kind.Surface),
            new Optic("terre", 0.25f, 0.30f, 0f, 0f, 0f, 0f, 0f, true, Kind.Surface),
            new Optic("boue", 0.12f, 0.05f, 2f, 5f, 0f, 0f, 0f, false, Kind.Surface),
            new Optic("gravier", 0.28f, 0.30f, 0f, 0f, 0f, 0f, 0f, true, Kind.Surface),
            new Optic("neige", 0.85f, 0.12f, 0f, 0f, 0f, 0f, 0f, false, Kind.Surface),
            new Optic("glace", 0.35f, 0.05f, 6f, 3f, 0f, 0f, 0f, false, Kind.Surface),
            new Optic("herbe", 0.45f, 0.28f, 0f, 0f, 0f, 0.15f, 0f, false, Kind.Foliage),
            new Optic("feuillage", 0.50f, 0.30f, 0f, 0f, 0f, 0.55f, 0f, false, Kind.Foliage),
            new Optic("ecorce", 0.30f, 0.32f, 0f, 0f, 0f, 0f, 0f, true, Kind.Surface),
            new Optic("metal", 0.25f, 0.25f, 3f, 8f, 0f, 0f, 0f, true, Kind.Surface),
            new Optic("grillage", 0.30f, 0.30f, 1f, 8f, 0f, 0.80f, 0f, false, Kind.Surface),
            new Optic("bois", 0.45f, 0.50f, 0f, 0f, 0f, 0f, 0f, true, Kind.Surface),
            new Optic("toiture sombre", 0.08f, 0.08f, 0f, 0f, 0f, 0f, 0f, true, Kind.Surface),
            new Optic("tuile/ceramique", 0.35f, 0.40f, 1f, 5f, 0f, 0f, 0f, true, Kind.Surface),
            new Optic("plastique", 0.35f, 0.30f, 1f, 6f, 0f, 0f, 0f, true, Kind.Surface),
            new Optic("caoutchouc", 0.03f, 0.03f, 0f, 0f, 0f, 0f, 0f, false, Kind.Surface),
            new Optic("textile", 0.30f, 0.28f, 0f, 0f, 0f, 0f, 0f, false, Kind.Surface),
            new Optic("platre", 0.75f, 0.70f, 0f, 0f, 0f, 0f, 0f, false, Kind.Surface),
            new Optic("papier/carton", 0.65f, 0.60f, 0f, 0f, 0f, 0f, 0f, false, Kind.Surface),
            new Optic("vitre", 0.01f, 0.01f, 50f, 0.7f, 0.85f, 0f, 0f, false, Kind.Glass),
            new Optic("vitre opaque", 0.06f, 0.05f, 30f, 1f, 0f, 0f, 0f, false, Kind.Glass),
            new Optic("peinture auto", 0.40f, 0.35f, 8f, 2.5f, 0f, 0f, 0f, true, Kind.Surface),
            new Optic("plastique auto", 0.08f, 0.07f, 1.5f, 5f, 0f, 0f, 0f, true, Kind.Surface),
            new Optic("vitre auto", 0.01f, 0.01f, 40f, 1f, 0.65f, 0f, 0f, false, Kind.Glass),
            new Optic("eau", 0.02f, 0.005f, 30f, 4f, 0f, 0f, 0f, false, Kind.Water),
            new Optic("huile/carburant", 0.03f, 0.03f, 20f, 3f, 0f, 0f, 0f, false, Kind.Surface),
            new Optic("corps/vetements", 0.38f, 0.25f, 0f, 0f, 0f, 0f, 0f, false, Kind.Surface),
            new Optic("ecran", 0.03f, 0.03f, 20f, 1f, 0f, 0f, 0f, false, Kind.Surface),
            new Optic("feu/optique", 0.10f, 0.10f, 20f, 1.5f, 0f, 0f, 0f, false, Kind.Surface),
            new Optic("capote", 0.07f, 0.07f, 0f, 0f, 0f, 0f, 0f, false, Kind.Surface),
            new Optic("foin", 0.50f, 0.45f, 0f, 0f, 0f, 0.3f, 0f, false, Kind.Foliage),
            new Optic("panneau retro", 0.60f, 0.55f, 0f, 0f, 0f, 0f, 60f, false, Kind.Retro),
        };

        /// <summary>Classe optique d'un materiau GTA (nom du membre GTA.MaterialHash).</summary>
        public static byte FromMaterialName(string n)
        {
            if (string.IsNullOrEmpty(n)) return Generic;
            if (n == "TarmacPainted") return LanePaint;
            if (n == "IceTarmac" || n == "Ice") return Ice;
            if (n.StartsWith("Snow")) return Snow;
            if (n.StartsWith("Tarmac") || n == "RumbleStrip" || n == "MetalSolidRoadSurface" || n == "StuntRampSurface") return Asphalt;
            if (n.StartsWith("Concrete") || n == "PavingSlab" || n == "BreezeBlock") return Concrete;
            if (n.StartsWith("Rock") || n == "Stone" || n == "Cobblestone" || n == "Marble" || n.StartsWith("Sandstone")) return Stone;
            if (n.StartsWith("Brick")) return Brick;
            if (n == "SandWet" || n == "SandWetDeep" || n == "SandUnderwater") return SandWet;
            if (n.StartsWith("Sand")) return SandDry;
            if (n == "DirtTrack" || n == "Soil" || n.StartsWith("Clay") || n == "MudHard") return Soil;
            if (n.StartsWith("Mud") || n.StartsWith("Marsh")) return Mud;
            if (n.StartsWith("Gravel")) return Gravel;
            if (n.StartsWith("Grass")) return Grass;
            if (n == "Hay") return Hay;
            if (n.StartsWith("Bushes") || n == "Twigs" || n == "Leaves") return Foliage;
            if (n == "TreeBark" || n == "Woodchips") return Bark;
            if (n.StartsWith("MetalChainLink") || n == "MetalGrille" || n == "PhysElectricFence" || n == "PhysBarbedWire") return ChainLink;
            if (n.StartsWith("Metal") || n.StartsWith("VfxMetal") || n == "PhysElectricMetal") return Metal;
            if (n.StartsWith("Wood") || n == "VfxWoodBeerBarrel") return Wood;
            if (n == "RoofFelt") return RoofDark;
            if (n == "RoofTile" || n == "Ceramic") return Tile;
            if (n.StartsWith("PlasticClear") || n.StartsWith("PlasticHollowClear") || n.StartsWith("PlasticHighDensityClear") || n == "Perspex") return Glass;
            if (n.StartsWith("Plastic") || n.StartsWith("Fiberglass") || n == "Tarpaulin" || n == "Linoleum" || n == "Laminate" || n == "Polystyrene" || n == "Foam" || n == "SlattedBlinds") return Plastic;
            if (n.StartsWith("Rubber")) return Rubber;
            if (n.StartsWith("Carpet") || n == "Cloth" || n == "Leather" || n == "FeatherPillow") return Fabric;
            if (n.StartsWith("Plaster")) return Plaster;
            if (n.StartsWith("Cardboard") || n == "Paper") return Paper;
            if (n == "TvScreen") return Screen;
            if (n == "GlassShootThrough" || n == "GlassBulletproof") return Glass;
            if (n == "GlassOpaque" || n == "CarGlassOpaque") return GlassOpaque;
            if (n.StartsWith("Emissive")) return Emissive;
            if (n == "CarMetal") return CarPaint;
            if (n == "CarPlastic" || n == "CarEngine") return CarPlastic;
            if (n == "CarSoftTop") return SoftTop;
            if (n == "CarSoftTopClear" || n.StartsWith("CarGlass")) return CarGlass;
            if (n == "Water" || n == "Puddle") return Water;
            if (n == "Blood" || n == "Oil" || n == "Petrol") return Oil;
            if (n == "Buttocks" || n.StartsWith("Thigh") || n.StartsWith("Shin") || n.StartsWith("Foot") || n.StartsWith("Spine") || n.StartsWith("Clavicle")
                || n.StartsWith("UpperArm") || n.StartsWith("LowerArm") || n.StartsWith("Hand") || n == "Neck" || n == "Head" || n == "AnimalDefault"
                || n == "FreshMeat" || n == "DriedMeat" || n == "PhysPedCapsule") return Body;
            return Generic;
        }

        /// <summary>Reflectivite NIR (905 nm) d'une teinte de carrosserie GTA (index de couleur 0-160) et presence d'un vernis.</summary>
        public static float PaintRho(int c, out float specMul)
        {
            specMul = 1f;
            int[] matte = { 12, 13, 14, 39, 40, 41, 42, 55, 82, 83, 84, 128, 129, 131, 148, 149, 151, 152, 153, 154, 155 };
            foreach (int m in matte) if (m == c) { specMul = 0.05f; break; }
            if (c >= 21 && c <= 26 || c == 46 || c == 47 || c == 48 || c == 58 || c == 59 || c == 60 || c == 85 || c == 86 || c == 87 || c >= 113 && c <= 116 || c == 121 || c == 123 || c == 124 || c == 126 || c == 130 || c == 132 || c == 133)
                specMul = Math.Min(specMul, 0.3f);                                                  // peintures usees : vernis terni
            if (c == 120) { specMul = 7f; return 0.60f; }                                           // chrome : miroir
            if (c == 117 || c == 119 || c == 159 || c == 158) { specMul = Math.Max(specMul, 2f); return 0.55f; } // metal brosse / or
            if (c <= 2 || c == 12 || c == 15 || c == 16 || c == 21 || c == 22 || c == 118 || c >= 141 && c <= 143 || c == 147) return 0.05f;  // noirs
            if (c == 3 || c == 6 || c == 7 || c == 9 || c == 10 || c == 11 || c == 17 || c == 19 || c == 20 || c == 23 || c == 26) return 0.18f; // gris fonces
            if (c == 4 || c == 5 || c == 8 || c == 13 || c == 14 || c == 18 || c == 24 || c == 25 || c == 156) return 0.45f;  // argents
            if (c >= 27 && c <= 35 || c == 39 || c == 40 || c >= 43 && c <= 48 || c == 150) return 0.55f;                     // rouges (pigments clairs en proche IR)
            if (c == 36 || c == 37 || c == 38 || c == 41 || c == 42 || c >= 88 && c <= 92 || c == 104 || c == 123 || c == 124 || c == 126 || c == 130 || c == 138) return 0.60f;
            if (c == 55 || c == 92) return 0.45f;
            if (c >= 49 && c <= 60 || c == 125 || c == 128 || c == 133 || c == 139 || c == 144 || c == 151 || c == 152 || c == 155) return 0.25f;
            if (c == 61 || c == 62 || c == 82 || c == 84 || c == 85 || c == 146) return 0.12f;                                // bleus nuit
            if (c >= 63 && c <= 87 || c == 127 || c == 140 || c == 157) return 0.22f;
            if (c == 93 || c == 94 || c == 95 || c == 99 || c == 105 || c == 106 || c == 107) return 0.55f;                    // beiges
            if (c >= 96 && c <= 110 || c >= 113 && c <= 116 || c == 129 || c == 153 || c == 154) return 0.35f;              // bruns
            if (c == 111 || c == 112 || c == 121 || c == 122 || c == 131 || c == 132 || c == 134) return 0.75f;               // blancs
            if (c == 135 || c == 136 || c == 137 || c == 145 || c == 148 || c == 149) return 0.45f;
            return 0.40f;
        }
    }

    // ================================================================== environnement
    public struct Weather
    {
        public float VisibilityKm;   // aerosols/brouillard seuls (hors precipitations)
        public float RainMmH, SnowMmH;
        public float Wetness;        // 0..1 surfaces exterieures mouillees
        public bool Covered;         // capteur sous un toit/tunnel : pas de gouttes ni flocons
        public V3 SunDir;            // vers le soleil (monde : x est, y nord, z haut)
        public float SunKlx, SkyKlx; // eclairement direct et diffus
        public bool SnowGround;
    }

    public struct Volume   // nuage de projections d'eau / poussiere (ellipsoide aligne sur le vehicule)
    {
        public V3 C, Ax, Ay, Az; // centre, demi-axes (vecteurs)
        public float Kappa;     // coefficient d'interception par metre
        public float Rho;       // reflectivite equivalente d'un echo
        public byte Kind;
    }

    public struct Surface  // un impact de rayon fourni par le moteur du jeu (dans l'ordre de propagation)
    {
        public float Range;      // depuis l'origine du tir
        public float CosI;       // cos de l'incidence (faisceau / normale)
        public byte Cls;         // classe optique
        public float Rho;        // < 0 : valeur de la table
        public float SpecMul;    // multiplicateur du lobe speculaire (vernis)
        public float Retro;      // retroreflexion supplementaire (plaques, livrees)
        public byte KindOverride;// 255 = selon le materiau
        public V3 Vel;           // vitesse de la cible (FMCW)
        public bool Outdoor;     // exposee a la pluie

        public static Surface Make(float range, float cosI, byte cls)
        {
            Surface s = new Surface();
            s.Range = range; s.CosI = cosI; s.Cls = cls; s.Rho = -1f; s.SpecMul = 1f; s.KindOverride = 255; s.Outdoor = true;
            return s;
        }
    }

    public struct Echo
    {
        public float Range, S, Intercept, Rho, CosI;
        public byte Kind, Cls; public V3 Vel; public bool Retro;
    }

    public struct LidarPoint
    {
        public V3 World;
        public float Range, Vel, T;
        public byte Intensity, Ring, Kind, Ret, Cls;
        public V3 Dir;
    }

    public sealed class RingEdge { public bool Valid; public float Range, Rho, CosI; public V3 Dir; public double T; public byte Cls; }

    public sealed class Stats
    {
        public long Shots, Points, Dropped, Saturated, Mixed, Blooms;
        public readonly long[] ByKind = new long[16];
        public void Clear() { Shots = Points = Dropped = Saturated = Mixed = Blooms = 0; Array.Clear(ByKind, 0, 16); }
    }

    public struct ShotCtx
    {
        public V3 Origin, Dir, SensorVel;
        public double T;
        public int Ring, Channel;
        public float Az;
        public float MaxRange;
        public float Gain, Bias;   // etalonnage du canal (gain d'intensite, biais de distance)
    }

    // ================================================================== physique
    public sealed class Physics
    {
        public readonly SensorProfile P;
        public readonly float Kc;            // constante du bilan de liaison (S = Kc * rho * T^2 * A / R^2)
        public const float S90Factor = 1.4655f; // S/seuil pour 90 % de detection
        public float FogEta = 0.0032f;         // retrodiffusion du brouillard (calee par les tests)
        public float RainCoef = 7.2e-4f, SnowCoef = 2.4e-3f;
        public bool EdgeEffects = true, Blooming = true, SunEffects = true, WeatherEffects = true;
        public float[] ChGain, ChBias;
        private readonly bool is1550;
        private float alpha, fogPeakS, fogPeakR;
        private Weather w;

        public Physics(SensorProfile p, ulong serial)
        {
            P = p;
            is1550 = p.WavelengthNm > 1200f;
            float thrRef = Threshold(p.AmbientRefKlx * 0.1f);   // cible 10 % eclairee de face
            Kc = S90Factor * thrRef * p.R10 * p.R10 / 0.1f;
            Rng r = new Rng(serial);
            ChGain = new float[p.Channels]; ChBias = new float[p.Channels];
            for (int i = 0; i < p.Channels; i++) { ChGain[i] = 1f + p.GainSpread * r.Gauss(); ChBias[i] = p.BiasSpread * r.Gauss(); }
            SetWeather(Clear());
        }

        public static Weather Clear()
        {
            Weather w = new Weather();
            w.VisibilityKm = 30f; w.SunDir = new V3(0f, 0f, -1f);
            return w;
        }

        /// <summary>Seuil de detection relatif : 1 de nuit, augmente avec la lumiere de fond (bruit de grenaille ~ racine).</summary>
        public float Threshold(float backgroundKlxRho)
        {
            if (backgroundKlxRho <= 0f) return 1f;
            return 1f + P.SunSens * 0.25f * (float)Math.Sqrt(backgroundKlxRho);
        }

        /// <summary>Extinction atmospherique (1/m) : modele de Kim (aerosols, dependance spectrale) + pluie + neige.</summary>
        public static float Alpha(float visKm, float lambdaNm, float rainMmH, float snowMmH)
        {
            float v = Math.Max(0.02f, visKm);
            float q = v > 50f ? 1.6f : v > 6f ? 1.3f : v > 1f ? 0.16f * v + 0.34f : v > 0.5f ? v - 0.5f : 0f;
            double aer = 3.912 / v * Math.Pow(lambdaNm / 550.0, -q);                    // 1/km
            double rain = rainMmH > 0f ? 0.365 * Math.Pow(rainMmH, 0.63) : 0.0;          // Atlas / Wojtanowski
            double snow = snowMmH > 0f ? 1.8 * Math.Pow(snowMmH, 0.7) : 0.0;
            return (float)((aer + rain + snow) / 1000.0);
        }

        public float AlphaNow { get { return alpha; } }
        public Weather WeatherNow { get { return w; } }

        public void SetWeather(Weather nw)
        {
            w = nw;
            alpha = WeatherEffects ? Alpha(w.VisibilityKm, P.WavelengthNm, w.RainMmH, w.SnowMmH) : Alpha(30f, P.WavelengthNm, 0f, 0f);
            // pic de retrodiffusion du brouillard (aerosols seuls)
            float aer = Alpha(w.VisibilityKm, P.WavelengthNm, 0f, 0f);
            fogPeakS = 0f; fogPeakR = 0f;
            float rov = FogOverlap();
            for (float r = 0.2f; r < 40f; r *= 1.06f)
            {
                float s = FogS(r, aer, rov);
                if (s > fogPeakS) { fogPeakS = s; fogPeakR = r; }
            }
        }

        private float FogOverlap() { return Math.Max(1.2f, 2.5f * P.MinRange); }
        private float FogS(float r, float aer, float rov)
        {
            float a = 1f - (float)Math.Exp(-(r / rov) * (r / rov));
            return Kc * FogEta * aer * a * a * (float)Math.Exp(-2f * alpha * r) / (r * r);
        }

        public float FogPeakS { get { return WeatherEffects ? fogPeakS : 0f; } }

        /// <summary>Seuil courant pour une visee moyenne (fond ambiant de la scene) : sert a l'affichage de la portee.</summary>
        public float ThresholdNow()
        {
            if (!SunEffects || w.Covered || P.SunSens <= 0f) return 1f;
            return Threshold((w.SunKlx * 0.6f + w.SkyKlx * 0.5f) * 0.1f);
        }

        /// <summary>Portee (90 % de detection, incidence normale) dans l'air et la lumiere actuels.</summary>
        public float RangeNow(float rho)
        {
            float thr = ThresholdNow(), lo = 0.1f, hi = P.MaxRange * 3f;
            for (int i = 0; i < 40; i++)
            {
                float m = 0.5f * (lo + hi);
                if (Kc * rho * Transmission2(m) * Overlap(m) / (m * m) > S90Factor * thr) lo = m; else hi = m;
            }
            return Math.Min(lo, P.MaxRange);
        }

        public float Overlap(float r)
        {
            float rov = 0.6f * P.MinRange;
            return 1f - (float)Math.Exp(-(r / rov) * (r / rov));
        }

        public float Transmission2(float r) { return (float)Math.Exp(-2f * alpha * r); }

        /// <summary>Portee a laquelle une cible lambertienne rho a 90 % de chances d'etre vue (air actuel, de face, nuit).</summary>
        public float RangeFor(float rho)
        {
            float lo = 0.1f, hi = P.MaxRange * 3f;
            for (int i = 0; i < 40; i++)
            {
                float m = 0.5f * (lo + hi);
                float s = Kc * rho * Transmission2(m) * Overlap(m) / (m * m);
                if (s > S90Factor) lo = m; else hi = m;
            }
            return Math.Min(lo, P.MaxRange);
        }

        public static float Pd(float s, float thr)
        {
            if (s <= 0f) return 0f;
            double z = (s - thr) / (0.3 * Math.Sqrt(s * thr));
            return (float)NormalCdf(z);
        }

        public static double NormalCdf(double z)
        {
            double t = 1.0 / (1.0 + 0.2316419 * Math.Abs(z));
            double d = 0.3989422804014327 * Math.Exp(-z * z / 2.0);
            double p = d * t * (0.319381530 + t * (-0.356563782 + t * (1.781477937 + t * (-1.821255978 + t * 1.330274429))));
            return z >= 0 ? 1.0 - p : p;
        }

        /// <summary>Reflectivite effective vue par le capteur (diffuse * cos + lobe speculaire + retroreflexion).</summary>
        public float RhoEff(Surface s, out float rhoDiffuse, out bool retro)
        {
            Optic o = Optics.Table[s.Cls < Optics.Count ? s.Cls : 0];
            float rd = s.Rho >= 0f ? s.Rho : (is1550 ? o.Rho1550 : o.Rho905);
            if (is1550 && s.Rho >= 0f && o.Rho905 > 0f) rd *= o.Rho1550 / o.Rho905;
            float cosI = Math.Max(0f, Math.Min(1f, s.CosI));
            float thetaDeg = (float)(Math.Acos(cosI) * 180.0 / Math.PI);
            float sg = o.SpecGain * (s.SpecMul > 0f ? s.SpecMul : 1f), sw = o.SpecWidth;
            if (WeatherEffects && o.Wettable && s.Outdoor && w.Wetness > 0f)
            {
                rd *= 1f - 0.45f * w.Wetness;                                     // film d'eau : surface plus sombre
                float wg = 4f * w.Wetness;                                        // et miroir (chaussee mouillee)
                if (wg > sg) { sg = wg; sw = Math.Max(sw, 7f); }
            }
            if (s.Cls == Optics.Snow && !is1550 && w.Wetness > 0.5f) rd *= 0.85f;
            rhoDiffuse = rd;
            float spec = sg > 0f && sw > 0f ? sg * (float)Math.Exp(-(thetaDeg / sw) * (thetaDeg / sw)) : 0f;
            float re = o.Retro + s.Retro;
            retro = re > 0.5f && cosI > 0.35f;
            float retroTerm = re > 0f ? re * cosI * cosI : 0f;                   // performance des billes/microprismes vs angle d'entree
            return rd * cosI + spec + retroTerm;
        }

        // ---------------------------------------------------------------- traitement d'un tir
        private readonly Echo[] echoes = new Echo[24];
        private int ne;

        /// <summary>Assemble les echos d'un tir (surfaces + milieu), applique la propagation, la fusion, la detection
        /// et le mode de retour. Ecrit 0..2 points (+ halos) dans outPts. Retourne le nombre de points.</summary>
        public int Shot(ref ShotCtx c, Surface[] hits, int nh, Volume[] vols, int nv, ReturnMode mode, RingEdge edge, Rng rng, LidarPoint[] outPts, int outCap, Stats st)
        {
            st.Shots++;
            ne = 0;
            float surfRange = c.MaxRange;
            bool blocked = false;
            float rhoFirstSurface = 0f, cosFirstSurface = 1f; byte clsFirst = 0;
            for (int i = 0; i < nh && ne < echoes.Length - 8; i++)
            {
                Surface s = hits[i];
                if (s.Range < 0.01f || s.Range > c.MaxRange) continue;
                float rdiff; bool retro;
                Optic o = Optics.Table[s.Cls < Optics.Count ? s.Cls : 0];
                float rho = RhoEff(s, out rdiff, out retro);
                Echo e = new Echo();
                e.Range = s.Range; e.Rho = rho; e.CosI = s.CosI; e.Cls = s.Cls; e.Vel = s.Vel; e.Retro = retro;
                e.Kind = s.KindOverride != 255 ? s.KindOverride : (retro && o.Kind == Kind.Surface ? Kind.Retro : o.Kind);
                float porous = o.Porosity;
                if (o.Kind == Kind.Foliage && porous > 0f)
                {
                    // le feuillage n'intercepte qu'une partie de l'empreinte, a une profondeur aleatoire dans la couronne
                    float frac = (1f - porous) * rng.Range(0.4f, 1.6f);
                    e.Rho = rho * Math.Min(1f, frac);
                    e.Range += rng.Range(0f, 0.6f);
                    e.Intercept = Math.Min(0.95f, frac);
                }
                else if (porous > 0f) { e.Rho = rho * (1f - porous); e.Intercept = 1f - porous; }
                else if (o.Transmit > 0f) e.Intercept = 1f - o.Transmit;
                else { e.Intercept = 1f; }
                e.S = Kc * e.Rho * Overlap(e.Range) / (e.Range * e.Range) * c.Gain;
                echoes[ne++] = e;
                if (!blocked && e.Intercept >= 0.999f) { blocked = true; surfRange = e.Range; rhoFirstSurface = rdiff; cosFirstSurface = s.CosI; clsFirst = s.Cls; }
            }

            // pixel mixte : l'empreinte du faisceau chevauche le bord vu au tir precedent du meme canal
            if (EdgeEffects && edge != null && blocked)
            {
                float dAz = (float)Math.Acos(Math.Max(-1f, Math.Min(1f, V3.Dot(c.Dir, edge.Dir))));   // separation angulaire des deux tirs
                if (edge.Valid && dAz > 1e-5f && dAz < 0.35f && Math.Abs(surfRange - edge.Range) > 0.15f && ne < echoes.Length - 6)
                {
                    float pEdge = Math.Min(0.5f, P.DivH / dAz);
                    if (rng.Float() < pEdge)
                    {
                        float f = rng.Range(0.1f, 0.6f);
                        for (int i = 0; i < ne; i++) if (echoes[i].Intercept >= 0.999f) { echoes[i].S *= 1f - f; break; }
                        Echo e = new Echo();
                        e.Range = edge.Range; e.Rho = edge.Rho * Math.Max(0.05f, edge.CosI) * f; e.CosI = edge.CosI; e.Cls = edge.Cls;
                        e.Kind = Kind.Mixed; e.Intercept = edge.Range < surfRange ? f : 0f;
                        e.S = Kc * e.Rho * Overlap(e.Range) / (e.Range * e.Range) * c.Gain;
                        echoes[ne++] = e;
                        st.Mixed++;
                    }
                }
                edge.Valid = true; edge.Range = surfRange; edge.Rho = rhoFirstSurface; edge.CosI = cosFirstSurface; edge.Dir = c.Dir; edge.T = c.T; edge.Cls = clsFirst;
            }
            else if (edge != null && !blocked) edge.Valid = false;

            if (WeatherEffects) AddMedium(ref c, surfRange, vols, nv, rng);
            bool sunHit = false;
            if (SunEffects && P.SunSens > 0f && w.SunKlx > 20f && w.SunDir.Z > 0f && !w.Covered)
            {
                float cs = V3.Dot(c.Dir, w.SunDir);
                if (cs > 0.99985f && rng.Float() < 0.8f)   // < 1 deg du disque solaire : detecteur ebloui
                {
                    sunHit = true;
                    AddEcho(rng.Range(P.MinRange, P.MaxRange * 0.6f), 0f, Kind.Sun, 0f, 50f * S90Factor);
                }
            }
            if (SunEffects && P.SunSens > 0f && !w.Covered)
            {
                float pfa = 2e-5f * P.SunSens * (w.SunKlx + w.SkyKlx) / 100f;
                if (rng.Float() < pfa) AddEcho(rng.Range(P.MinRange, P.MaxRange), 0f, Kind.Noise, 0f, rng.Range(1.2f, 3f));
            }

            // propagation : chaque echo recoit l'energie non interceptee par les precedents, puis l'attenuation aller-retour
            SortEchoes();
            float trans = 1f;
            for (int i = 0; i < ne; i++)
            {
                if (echoes[i].Kind == Kind.Sun || echoes[i].Kind == Kind.Noise) continue;   // bruit interne : pas de propagation
                echoes[i].S *= trans * Transmission2(echoes[i].Range);
                trans *= 1f - Math.Min(1f, echoes[i].Intercept);
            }
            if (sunHit && rng.Float() < 0.5f) for (int i = 0; i < ne; i++) if (echoes[i].Kind != Kind.Sun) echoes[i].S = 0f;
            MergeEchoes();

            // detection bruitee
            float bg = 0f;
            if (SunEffects && !w.Covered && P.SunSens > 0f)
            {
                float lit = Math.Max(0f, w.SunDir.Z) > 0f ? Math.Max(0.15f, -V3.Dot(c.Dir, w.SunDir) * 0.5f + 0.5f) : 0f;
                // fond ambiant de la scene (reflectivite moyenne 10 %) : c'est ce qui reproduit les fiches (loi en racine de rho conservee sous 100 klx)
                bg = (w.SunKlx * lit + w.SkyKlx * 0.5f) * 0.1f;
            }
            float thr = Threshold(bg);
            int best = -1, last = -1, first = -1, second = -1;
            for (int i = 0; i < ne; i++)
            {
                Echo e = echoes[i];
                if (e.S <= 0f || e.Range < P.MinRange || e.Range > P.MaxRange) continue;
                double z = (e.S - thr) / (0.3 * Math.Sqrt(e.S * thr));
                if (rng.Gauss() >= z) continue;
                if (first < 0) first = i;
                last = i;
                if (best < 0 || e.S > echoes[best].S) { second = best; best = i; }
                else if (second < 0 || e.S > echoes[second].S) second = i;
            }
            if (best < 0) { st.Dropped++; return 0; }
            int n = 0;
            int primary = mode == ReturnMode.Last ? last : mode == ReturnMode.First ? first : best;
            n += Emit(ref c, primary, 0, thr, rng, outPts, n, outCap, st);
            if (mode == ReturnMode.Dual && P.Dual)
            {
                int other = last != best ? last : second;
                if (other >= 0 && other != primary) n += Emit(ref c, other, 1, thr, rng, outPts, n, outCap, st);
            }
            return n;
        }

        private void AddEcho(float range, float rho, byte kind, float intercept, float sOverride)
        {
            if (ne >= echoes.Length) return;
            Echo e = new Echo();
            e.Range = range; e.Rho = rho; e.Kind = kind; e.Intercept = intercept; e.CosI = 1f;
            e.S = sOverride > 0f ? sOverride : Kc * rho * Overlap(range) / (range * range);
            echoes[ne++] = e;
        }

        private void AddMedium(ref ShotCtx c, float surfRange, Volume[] vols, int nv, Rng rng)
        {
            float sens = (float)Math.Sqrt(P.R10 / 55f);
            if (!w.Covered && w.RainMmH > 0.05f)
            {
                float dmax = 8f * sens;
                float lam = RainCoef * (float)Math.Pow(w.RainMmH, 0.6) * Math.Min(surfRange, dmax);
                if (rng.Float() < 1f - (float)Math.Exp(-lam))
                {
                    float r = P.MinRange + Expo(rng, 2.5f);
                    if (r < Math.Min(surfRange, dmax)) AddEcho(r, 0.02f * rng.Range(0.3f, 1.5f), Kind.Rain, 0.03f, 0f);
                }
            }
            if (!w.Covered && w.SnowMmH > 0.02f)
            {
                float dmax = 15f * sens;
                float lam = SnowCoef * (float)Math.Pow(w.SnowMmH * 10f, 0.7) * Math.Min(surfRange, dmax);
                if (rng.Float() < 1f - (float)Math.Exp(-lam))
                {
                    float r = P.MinRange + Expo(rng, 4f);
                    if (r < Math.Min(surfRange, dmax)) AddEcho(r, (is1550 ? 0.012f : 0.08f) * rng.Range(0.3f, 1.5f), Kind.Snow, 0.1f, 0f);
                }
            }
            if (fogPeakS > 0.05f)
            {
                // retrodiffusion : echo diffus, tire autour du pic de la courbe de retour
                float r = fogPeakR * rng.Range(0.75f, 1.6f);
                if (r < surfRange)
                {
                    float aer = Alpha(w.VisibilityKm, P.WavelengthNm, 0f, 0f);
                    float s = FogS(r, aer, FogOverlap()) * rng.Range(0.6f, 1.4f) / Transmission2(r);  // FogS inclut deja l'aller-retour
                    AddEcho(r, 0f, Kind.Fog, 0f, s);
                }
            }
            for (int i = 0; i < nv; i++)
            {
                float tin, tout;
                if (!RayEllipsoid(c.Origin, c.Dir, vols[i], out tin, out tout)) continue;
                if (tin >= surfRange) continue;
                tout = Math.Min(tout, surfRange);
                float L = tout - Math.Max(0f, tin);
                if (L <= 0f) continue;
                float ph = 1f - (float)Math.Exp(-vols[i].Kappa * L);
                if (rng.Float() < ph)
                {
                    float r = Math.Max(0f, tin) + L * rng.Float() * 0.7f;
                    AddEcho(Math.Max(r, P.MinRange), vols[i].Rho * rng.Range(0.4f, 1.6f), vols[i].Kind, Math.Min(0.8f, ph), 0f);
                }
            }
        }

        private static float Expo(Rng rng, float mean) { return -mean * (float)Math.Log(Math.Max(1e-6f, 1f - rng.Float())); }

        public static bool RayEllipsoid(V3 o, V3 d, Volume v, out float tin, out float tout)
        {
            tin = tout = 0f;
            V3 rel = o - v.C;
            float ax2 = V3.Dot(v.Ax, v.Ax), ay2 = V3.Dot(v.Ay, v.Ay), az2 = V3.Dot(v.Az, v.Az);
            if (ax2 < 1e-6f || ay2 < 1e-6f || az2 < 1e-6f) return false;
            // coordonnees normalisees sur les demi-axes (axes orthogonaux)
            float ox = V3.Dot(rel, v.Ax) / ax2, oy = V3.Dot(rel, v.Ay) / ay2, oz = V3.Dot(rel, v.Az) / az2;
            float dx = V3.Dot(d, v.Ax) / ax2, dy = V3.Dot(d, v.Ay) / ay2, dz = V3.Dot(d, v.Az) / az2;
            float a = dx * dx + dy * dy + dz * dz, b = 2f * (ox * dx + oy * dy + oz * dz), cc = ox * ox + oy * oy + oz * oz - 1f;
            float disc = b * b - 4f * a * cc;
            if (disc <= 0f || a < 1e-9f) return false;
            float sq = (float)Math.Sqrt(disc);
            tin = (-b - sq) / (2f * a); tout = (-b + sq) / (2f * a);
            return tout > 0f;
        }

        private void SortEchoes()
        {
            for (int i = 1; i < ne; i++)
            {
                Echo k = echoes[i]; int j = i - 1;
                while (j >= 0 && echoes[j].Range > k.Range) { echoes[j + 1] = echoes[j]; j--; }
                echoes[j + 1] = k;
            }
        }

        /// <summary>Deux echos plus proches que la largeur d'impulsion se confondent : distance ponderee par l'energie (pixel mixte).</summary>
        private void MergeEchoes()
        {
            int o = 0;
            for (int i = 0; i < ne; i++)
            {
                if (o > 0 && echoes[i].Range - echoes[o - 1].Range < P.MergeDist && echoes[i].S > 0f && echoes[o - 1].S > 0f)
                {
                    Echo a = echoes[o - 1], b = echoes[i];
                    float s = a.S + b.S;
                    Echo m = a.S >= b.S ? a : b;
                    m.Range = (a.Range * a.S + b.Range * b.S) / s;
                    m.S = s;
                    if (Math.Abs(a.Range - b.Range) > 0.1f * P.MergeDist && Math.Min(a.S, b.S) > 0.15f * s) m.Kind = Kind.Mixed;
                    m.Intercept = Math.Max(a.Intercept, b.Intercept);
                    echoes[o - 1] = m;
                }
                else echoes[o++] = echoes[i];
            }
            ne = o;
        }

        private int Emit(ref ShotCtx c, int idx, int ret, float thr, Rng rng, LidarPoint[] outPts, int at, int cap, Stats st)
        {
            if (at >= cap) return 0;
            Echo e = echoes[idx];
            float snr = e.S / thr;
            bool sat = snr > 3000f;
            float r = MeasureRange(e.Range, snr, c.Bias, rng);
            LidarPoint p = new LidarPoint();
            p.Range = r;
            p.Dir = c.Dir;
            p.World = c.Origin + c.Dir * r;
            p.T = (float)c.T;
            p.Ring = (byte)c.Ring;
            p.Kind = e.Kind; p.Ret = (byte)ret; p.Cls = e.Cls;
            float rhoEst = e.S * e.Range * e.Range / Kc / Math.Max(0.05f, Overlap(e.Range));
            p.Intensity = Intensity(rhoEst, sat, rng);
            p.Vel = P.Fmcw ? V3.Dot(e.Vel - c.SensorVel, c.Dir) + P.SigmaVel * rng.Gauss() : 0f;
            outPts[at] = p;
            int n = 1;
            st.Points++; st.ByKind[e.Kind]++;
            if (sat) st.Saturated++;
            if (Blooming && e.Retro && snr > 50f && !P.Fmcw)
            {
                // halo autour des retroreflecteurs : lumiere parasite captee par les canaux/azimuts voisins
                int halo = Math.Min(6, (int)(Math.Log10(snr) * 1.5f + rng.Float()));
                V3 u = Math.Abs(c.Dir.Z) < 0.9f ? new V3(0f, 0f, 1f) : new V3(1f, 0f, 0f);
                V3 a1 = V3.Cross(c.Dir, u).Normalized(), a2 = V3.Cross(a1, c.Dir);
                for (int h = 0; h < halo && at + n < cap; h++)
                {
                    float ang = rng.Range(0.3f, 1.5f) * (float)(Math.PI / 180.0), phi = rng.Float() * 6.2831853f;
                    V3 d = (c.Dir + a1 * (float)(Math.Cos(phi) * ang) + a2 * (float)(Math.Sin(phi) * ang)).Normalized();
                    LidarPoint b = p;
                    b.Dir = d; b.Range = r + 0.05f * rng.Gauss();
                    b.World = c.Origin + d * b.Range;
                    b.Kind = Kind.Bloom; b.Intensity = (byte)rng.Range(20f, 80f); b.Ret = (byte)ret;
                    outPts[at + n] = b; n++;
                    st.Blooms++; st.ByKind[Kind.Bloom]++;
                }
            }
            return n;
        }

        /// <summary>Distance mesuree : biais du canal, marche (echo faible detecte en retard), saturation (echo ecrete en avance),
        /// bruit gaussien qui croit quand le rapport signal/seuil baisse, puis quantification.</summary>
        public float MeasureRange(float r, float snr, float bias, Rng rng)
        {
            float sigma = (P.Sigma0 + P.SigmaK * r) * (float)Math.Sqrt(1.0 + 4.0 / Math.Max(1e-3, snr * snr));
            float walk = 0.025f * (float)Math.Exp(-(Math.Max(1f, snr) - 1f));
            if (snr > 3000f) walk -= 0.03f * Math.Min(1f, (float)Math.Log10(snr / 3000f));
            if (P.Quantum < 0.001f) walk *= 0.1f;   // instruments de mesure : marche compensee
            float m = r + bias + walk + sigma * rng.Gauss();
            m = (float)Math.Round(m / P.Quantum) * P.Quantum;
            return Math.Max(0f, m);
        }

        /// <summary>Intensite calibree 8 bits facon Velodyne : 0-100 diffus (% de reflectivite), 101-255 retroreflecteurs.</summary>
        public static byte Intensity(float rhoEst, bool saturated, Rng rng)
        {
            if (saturated) return 255;
            float v;
            if (rhoEst <= 1f) v = rhoEst * 100f * (1f + 0.04f * rng.Gauss()) + 1.2f * rng.Gauss();
            else v = 101f + 154f * Math.Min(1f, (float)Math.Log10(rhoEst) / 3f);
            if (v < 0f) v = 0f; if (v > 255f) v = 255f;
            if (rhoEst <= 1f && v > 100f) v = 100f;
            return (byte)Math.Round(v);
        }

        // ---------------------------------------------------------------- soleil
        /// <summary>Direction du soleil (x est, y nord, z haut) a Los Santos (34,05 N) pour une date/heure du jeu.</summary>
        public static V3 SunDirection(int month, int day, float hour, float latDeg)
        {
            int[] cum = { 0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334 };
            int n = cum[Math.Max(0, Math.Min(11, month))] + Math.Max(1, day);
            double decl = -23.44 * Math.Cos(2.0 * Math.PI / 365.0 * (n + 10)) * Math.PI / 180.0;
            double h = (hour - 12.0) * 15.0 * Math.PI / 180.0;
            double lat = latDeg * Math.PI / 180.0;
            double sinEl = Math.Sin(lat) * Math.Sin(decl) + Math.Cos(lat) * Math.Cos(decl) * Math.Cos(h);
            double el = Math.Asin(Math.Max(-1.0, Math.Min(1.0, sinEl)));
            double az = Math.Atan2(-Math.Sin(h) * Math.Cos(decl), Math.Cos(lat) * Math.Sin(decl) - Math.Sin(lat) * Math.Cos(decl) * Math.Cos(h));
            return new V3((float)(Math.Sin(az) * Math.Cos(el)), (float)(Math.Cos(az) * Math.Cos(el)), (float)Math.Sin(el));
        }

        public static void Illuminance(V3 sun, float clearSky, out float direct, out float sky)
        {
            float s = Math.Max(0f, sun.Z);
            direct = 110f * (float)Math.Pow(s, 1.2) * clearSky;
            sky = s > 0f ? 22f * (float)Math.Sqrt(s) * (0.35f + 0.65f * (1f - clearSky) * 0.8f + 0.2f) : (sun.Z > -0.1f ? 0.5f : 0f);
        }

        // ---------------------------------------------------------------- outils
        public static ushort Half(float f)
        {
            uint x = BitConverter.ToUInt32(BitConverter.GetBytes(f), 0);
            uint sign = (x >> 16) & 0x8000u;
            int exp = (int)((x >> 23) & 0xFF) - 127 + 15;
            uint man = x & 0x7FFFFFu;
            if (exp <= 0) return (ushort)sign;
            if (exp >= 31) return (ushort)(sign | 0x7BFFu);
            return (ushort)(sign | ((uint)exp << 10) | (man >> 13));
        }

        public static uint Joaat(string s)
        {
            uint h = 0;
            foreach (char ch in s.ToLowerInvariant()) { h += ch; h += h << 10; h ^= h >> 6; }
            h += h << 3; h ^= h >> 11; h += h << 15;
            return h;
        }
    }
}
