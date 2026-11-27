// LiDAR V : panneau de mesures dessine avec System.Drawing puis envoye au GPU (texture RGBA affichee par LidarCore).
// Plus fiable que le texte natif de GTA (constate en jeu : texte trop long non affiche) et present dans les captures.
using System;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.Drawing.Text;
using System.Runtime.InteropServices;

namespace LidarV
{
    internal sealed class HudTexture : IDisposable
    {
        private const int Pad = 10, LineH = 19;
        public readonly int Width = 720;
        public int Height { get; private set; }
        public bool Ready { get; private set; }
        private readonly Font mono = new Font("Consolas", 13.5f, FontStyle.Regular, GraphicsUnit.Pixel);
        private readonly Font title = new Font("Segoe UI Semibold", 15f, FontStyle.Regular, GraphicsUnit.Pixel);
        private readonly SolidBrush normal = new SolidBrush(Color.FromArgb(238, 222, 230, 240));
        private readonly SolidBrush muted = new SolidBrush(Color.FromArgb(230, 140, 158, 182));
        private readonly SolidBrush alert = new SolidBrush(Color.FromArgb(255, 242, 184, 75));
        private readonly SolidBrush accent = new SolidBrush(Color.FromArgb(255, 79, 209, 197));
        private readonly SolidBrush back = new SolidBrush(Color.FromArgb(232, 8, 12, 20));
        private readonly Pen edge = new Pen(Color.FromArgb(200, 35, 48, 66), 1f);
        private uint[] pixels = new uint[0];

        public uint[] Render(string text)
        {
            string[] lines = text.Split('\n');
            Height = Pad * 2 + LineH * lines.Length + 4;
            using (Bitmap bmp = new Bitmap(Width, Height, PixelFormat.Format32bppArgb))
            {
                using (Graphics g = Graphics.FromImage(bmp))
                {
                    g.Clear(Color.Transparent);
                    g.SmoothingMode = SmoothingMode.AntiAlias;
                    g.TextRenderingHint = TextRenderingHint.AntiAliasGridFit;
                    g.FillRectangle(back, 0, 0, Width, Height);
                    g.DrawRectangle(edge, 0, 0, Width - 1, Height - 1);
                    g.FillRectangle(accent, 0, 0, 3, Height);
                    for (int i = 0; i < lines.Length; i++)
                    {
                        string l = lines[i];
                        if (l.Length == 0) continue;
                        char k = l[0];
                        string body = k == '#' || k == '>' || k == '!' || k == ' ' ? l.Substring(1) : l;
                        Brush br = k == '#' ? accent : k == '>' ? muted : k == '!' ? alert : normal;
                        g.DrawString(body, k == '#' ? title : mono, br, Pad + 2, Pad + i * LineH + (k == '#' ? -2 : 0));
                    }
                }
                BitmapData d = bmp.LockBits(new Rectangle(0, 0, Width, Height), ImageLockMode.ReadOnly, PixelFormat.Format32bppArgb);
                int n = Width * Height;
                if (pixels.Length != n) pixels = new uint[n];
                int[] raw = new int[n];
                for (int y = 0; y < Height; y++) Marshal.Copy(d.Scan0 + y * d.Stride, raw, y * Width, Width);
                bmp.UnlockBits(d);
                for (int i = 0; i < n; i++)
                {
                    uint c = (uint)raw[i];   // memoire BGRA -> texture RGBA
                    pixels[i] = (c & 0xFF00FF00u) | ((c >> 16) & 0xFFu) | ((c & 0xFFu) << 16);
                }
            }
            Ready = true;
            return pixels;
        }

        public void Dispose() { mono.Dispose(); title.Dispose(); normal.Dispose(); muted.Dispose(); alert.Dispose(); accent.Dispose(); back.Dispose(); edge.Dispose(); }
    }
}
