// Banc d'essai du rendu GPU hors jeu : meme chemin que dans GTA (etat D3D isole, anneau, remanence), pixels relus.
using System;
using System.IO;
using LidarV;

internal static unsafe class RenderTest
{
    private static int fails, checks;
    private static void Check(bool ok, string what, string detail)
    {
        checks++; if (!ok) fails++;
        Console.WriteLine((ok ? "OK   " : "ECHEC ") + what + (detail == null ? "" : "  [" + detail + "]"));
    }

    private static NPoint P(float x, float y, float z, float t, byte kind, byte inten)
    {
        LidarPoint p = new LidarPoint();
        p.World = new V3(x, y, z); p.T = t; p.Kind = kind; p.Intensity = inten; p.Range = new V3(x, y, z).Length();
        return Core.Pack(p);
    }

    private static int Main(string[] args)
    {
        string dll = Path.GetFullPath(args.Length > 0 ? args[0] : "LidarCore.dll");
        Core core = new Core(dll);
        Check(core.Version() >= 3, "LidarCore.dll chargee, exports resolus", "version " + core.Version());
        const int W = 640, H = 360;
        NView v = new NView();
        v.CamX = 0; v.CamY = 0; v.CamZ = 0; v.Now = 10f;
        v.FX = 0; v.FY = 1; v.FZ = 0; v.Decay = 1f;
        v.RX = 1; v.RY = 0; v.RZ = 0; v.PointPx = 6f;   // diametre en pixels
        v.UX = 0; v.UY = 0; v.UZ = 1; v.TanHalfY = (float)Math.Tan(30 * Math.PI / 180);
        v.Aspect = 0f; v.NearZ = 0.1f; v.FarZ = 2000f; v.ColorMode = 4;
        v.RangeMax = 100; v.ZLo = -2; v.ZHi = 8; v.AlphaBase = 1f; v.Flags = 0; v.Dim = 0.5f; v.VelMax = 20; v.IntensityGain = 1;
        NPoint[] pts =
        {
            P(0, 10, 0, 9.9f, Kind.Foliage, 50),   // centre : vert
            P(2, 10, 0, 9.9f, Kind.Glass, 50),     // a droite : cyan
            P(0, -10, 0, 9.9f, Kind.Mixed, 50),    // derriere la camera : invisible
            P(-2, 10, 0, 5.0f, Kind.Mixed, 50),    // trop vieux (remanence 1 s) : invisible
        };
        uint[] px = new uint[W * H];
        string bmp = Path.Combine(Path.GetTempPath(), "lidarv_capture_test.bmp");
        if (File.Exists(bmp)) File.Delete(bmp);
        core.Capture(bmp);
        int r;
        fixed (NPoint* pp = pts) fixed (uint* o = px) r = core.TestRender(W, H, pp, pts.Length, ref v, o, 0x203040);
        Check(r >= 0, "Peripherique D3D11, etat isole, shaders compiles", r < 0 ? ("code " + r + " " + core.LastError()) : null);
        if (r < 0) { Console.WriteLine("ECHEC"); return 1; }
        Check(r >= 1000000, "Etat D3D du 'jeu' intact apres notre rendu (SwapDeviceContextState)", null);
        Func<int, int, string> rgb = (x, y) => { uint c = px[y * W + x]; return ((c >> 16) & 255) + "," + ((c >> 8) & 255) + "," + (c & 255); };
        Func<int, int, int> G = (x, y) => (int)((px[y * W + x] >> 8) & 255);
        Func<int, int, int> R = (x, y) => (int)((px[y * W + x] >> 16) & 255);
        Func<int, int, int> B = (x, y) => (int)(px[y * W + x] & 255);
        // centre : feuillage (0.2, 0.9, 0.25)
        Check(G(320, 180) > 200 && R(320, 180) < 90, "Point au centre de l'ecran, couleur 'feuillage'", rgb(320, 180));
        float sx = 1f / ((float)Math.Tan(30 * Math.PI / 180) * W / H);
        int xr = (int)Math.Round((2f * sx / 10f + 1f) / 2f * W);
        Check(B(xr, 180) > 200 && G(xr, 180) > 200 && R(xr, 180) < 60, "Projection exacte (x=2 m a 10 m -> pixel " + xr + "), couleur 'vitre'", rgb(xr, 180));
        int xl = (int)Math.Round((-2f * sx / 10f + 1f) / 2f * W);
        Check(R(xl, 180) < 60, "Point plus vieux que la remanence : efface", rgb(xl, 180));
        // fond assombri (vue capteur) : 0x203040 * 0.5 + teinte
        Check(R(5, 5) < 0x20 && B(5, 5) < 0x40 && B(5, 5) > 0x15, "Voile 'vue capteur' sur l'image du jeu", rgb(5, 5));
        // taille : diametre 6 px
        Check(G(320 + 2, 180) > 200 && G(320 + 5, 180) < 120, "Taille de point en pixels constante", rgb(322, 180) + " / " + rgb(325, 180));
        long expect = 54 + ((W * 3 + 3) & ~3) * H;
        Check(File.Exists(bmp) && new FileInfo(bmp).Length == expect, "Capture d'ecran GPU (BMP) pour le banc en jeu", File.Exists(bmp) ? new FileInfo(bmp).Length + " octets" : "absente");
        if (File.Exists(bmp))
        {
            byte[] b = File.ReadAllBytes(bmp);
            int row = (W * 3 + 3) & ~3, yb = H - 1 - 180, o = 54 + yb * row + 320 * 3;
            Check(b[o + 1] > 200 && b[o + 2] < 90, "Capture fidele (pixel central vert)", b[o + 2] + "," + b[o + 1] + "," + b[o]);
        }
        Console.WriteLine(fails == 0 ? ("TOUS LES TESTS DE RENDU PASSENT (" + checks + ")") : (fails + " ECHEC(S) sur " + checks));
        return fails == 0 ? 0 : 1;
    }
}
