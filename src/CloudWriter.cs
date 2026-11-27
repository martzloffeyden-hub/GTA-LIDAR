// LiDAR V : formats de sortie standard, lisibles par PCL/ROS, CloudCompare, Open3D, KISS-ICP et la visionneuse three.js.
//  - PCD binaire par balayage, dans le repere CAPTEUR au moment du tir (comme un pilote reel : x y z intensity ring time)
//  - trajectoire TUM (t x y z qx qy qz qw) : pose de fin de balayage, pour recaler/compenser le mouvement en post-traitement
//  - PLY binaire en repere MONDE (carte cumulee, capture instantanee)
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;

namespace LidarV
{
    public struct SensorSample
    {
        public float X, Y, Z;   // repere capteur
        public float Time;      // secondes depuis le debut du balayage
        public byte Intensity, Ret, Kind; public ushort Ring;
    }

    public static class CloudWriter
    {
        private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

        public static void WritePcd(string path, List<SensorSample> pts)
        {
            using (FileStream fs = new FileStream(path, FileMode.Create, FileAccess.Write, FileShare.Read, 1 << 16))
            using (BinaryWriter bw = new BinaryWriter(fs))
            {
                string h = "# .PCD v0.7 - LiDAR V (GTA V)\nVERSION 0.7\nFIELDS x y z intensity ring time return kind\nSIZE 4 4 4 4 2 4 1 1\nTYPE F F F F U F U U\nCOUNT 1 1 1 1 1 1 1 1\n" +
                           "WIDTH " + pts.Count + "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " + pts.Count + "\nDATA binary\n";
                bw.Write(Encoding.ASCII.GetBytes(h));
                foreach (SensorSample p in pts)
                {
                    bw.Write(p.X); bw.Write(p.Y); bw.Write(p.Z); bw.Write((float)p.Intensity);
                    bw.Write(p.Ring); bw.Write(p.Time); bw.Write(p.Ret); bw.Write(p.Kind);
                }
            }
        }

        /// <summary>Quaternion (x, y, z, w) de la base capteur (colonnes R, F, U dans le monde).</summary>
        public static void Quaternion(Pose p, out float qx, out float qy, out float qz, out float qw)
        {
            float m00 = p.R.X, m01 = p.F.X, m02 = p.U.X;
            float m10 = p.R.Y, m11 = p.F.Y, m12 = p.U.Y;
            float m20 = p.R.Z, m21 = p.F.Z, m22 = p.U.Z;
            float tr = m00 + m11 + m22;
            if (tr > 0f)
            {
                float s = (float)Math.Sqrt(tr + 1f) * 2f;
                qw = 0.25f * s; qx = (m21 - m12) / s; qy = (m02 - m20) / s; qz = (m10 - m01) / s;
            }
            else if (m00 > m11 && m00 > m22)
            {
                float s = (float)Math.Sqrt(1f + m00 - m11 - m22) * 2f;
                qw = (m21 - m12) / s; qx = 0.25f * s; qy = (m01 + m10) / s; qz = (m02 + m20) / s;
            }
            else if (m11 > m22)
            {
                float s = (float)Math.Sqrt(1f + m11 - m00 - m22) * 2f;
                qw = (m02 - m20) / s; qx = (m01 + m10) / s; qy = 0.25f * s; qz = (m12 + m21) / s;
            }
            else
            {
                float s = (float)Math.Sqrt(1f + m22 - m00 - m11) * 2f;
                qw = (m10 - m01) / s; qx = (m02 + m20) / s; qy = (m12 + m21) / s; qz = 0.25f * s;
            }
        }

        public static string TumLine(double t, Pose p)
        {
            float qx, qy, qz, qw; Quaternion(p, out qx, out qy, out qz, out qw);
            return string.Format(Inv, "{0:0.000000} {1:0.0000} {2:0.0000} {3:0.0000} {4:0.000000} {5:0.000000} {6:0.000000} {7:0.000000}", t, p.O.X, p.O.Y, p.O.Z, qx, qy, qz, qw);
        }

        public const int PlyStride = 28;
        public static string PlyHeader(long n, string comment)
        {
            return "ply\nformat binary_little_endian 1.0\ncomment LiDAR V (GTA V) " + comment + "\nelement vertex " + n +
                   "\nproperty float x\nproperty float y\nproperty float z\nproperty uchar intensity\nproperty uchar ring\nproperty uchar kind\nproperty uchar cls\n" +
                   "property float range\nproperty float velocity\nproperty float time\nend_header\n";
        }

        public static void PlyRecord(BinaryWriter bw, float x, float y, float z, byte inten, byte ring, byte kind, byte cls, float range, float vel, float t)
        {
            bw.Write(x); bw.Write(y); bw.Write(z); bw.Write(inten); bw.Write(ring); bw.Write(kind); bw.Write(cls); bw.Write(range); bw.Write(vel); bw.Write(t);
        }

        /// <summary>Ecrit un PLY a partir de points GPU (anneau), en ne gardant que ceux affiches depuis minT ;
        /// origine soustraite pour garder la precision en flottant.</summary>
        public static int WritePly(string path, NPoint[] ring, long total, int capacity, V3 origin, string comment, float minT)
        {
            long start = Math.Max(0, total - capacity);
            long n = 0;
            for (long i = start; i < total; i++) if (ring[(int)(i % capacity)].T >= minT) n++;
            using (FileStream fs = new FileStream(path, FileMode.Create, FileAccess.Write, FileShare.Read, 1 << 16))
            using (BinaryWriter bw = new BinaryWriter(fs))
            {
                bw.Write(Encoding.ASCII.GetBytes(PlyHeader(n, comment + string.Format(Inv, " origine {0:0.###} {1:0.###} {2:0.###}", origin.X, origin.Y, origin.Z))));
                for (long i = start; i < total; i++)
                {
                    NPoint p = ring[(int)(i % capacity)];
                    if (p.T < minT) continue;
                    PlyRecord(bw, p.X - origin.X, p.Y - origin.Y, p.Z - origin.Z, (byte)(p.A & 255), (byte)((p.A >> 8) & 255), (byte)((p.A >> 16) & 15), (byte)(p.A >> 24),
                        HalfToFloat((ushort)(p.B & 0xFFFF)), HalfToFloat((ushort)(p.B >> 16)), p.T);
                }
            }
            return (int)n;
        }

        public static float HalfToFloat(ushort h)
        {
            int s = (h >> 15) & 1, e = (h >> 10) & 31, m = h & 1023;
            float v = e == 0 ? m / 1024f * (float)Math.Pow(2, -14) : (1f + m / 1024f) * (float)Math.Pow(2, e - 15);
            return s == 1 ? -v : v;
        }
    }

    /// <summary>Carte PLY ecrite au fil de l'eau : corps dans un fichier temporaire, en-tete (nombre de points) ajoute a la fermeture.</summary>
    public sealed class PlyStream : IDisposable
    {
        private readonly string path, tmp;
        private BinaryWriter bw;
        private readonly V3 origin;
        public long Count;
        public PlyStream(string path, V3 origin)
        {
            this.path = path; tmp = path + ".part"; this.origin = origin;
            bw = new BinaryWriter(new FileStream(tmp, FileMode.Create, FileAccess.Write, FileShare.Read, 1 << 16));
        }
        public void Add(LidarPoint p)
        {
            CloudWriter.PlyRecord(bw, p.World.X - origin.X, p.World.Y - origin.Y, p.World.Z - origin.Z, p.Intensity, p.Ring, p.Kind, p.Cls, p.Range, p.Vel, p.T);
            Count++;
        }
        public void Dispose()
        {
            if (bw == null) return;
            bw.Close(); bw = null;
            using (FileStream o = new FileStream(path, FileMode.Create, FileAccess.Write))
            {
                byte[] h = Encoding.ASCII.GetBytes(CloudWriter.PlyHeader(Count, string.Format(CultureInfo.InvariantCulture, "carte origine {0:0.###} {1:0.###} {2:0.###}", origin.X, origin.Y, origin.Z)));
                o.Write(h, 0, h.Length);
                using (FileStream i = new FileStream(tmp, FileMode.Open, FileAccess.Read)) i.CopyTo(o);
            }
            File.Delete(tmp);
        }
    }
}
