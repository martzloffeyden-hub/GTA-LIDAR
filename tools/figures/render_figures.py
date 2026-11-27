"""LiDAR V - README figure renderer.

Every image in docs/media is rendered by this script from data the mod really produced:
  * a world map exported by the mod (carte_monde.ply, 14,147,740 points, 77 min VLP-16 drive),
  * its TUM trajectory (trajectoire_tum.txt),
  * the sample clouds shipped with the viewer (docs/viewer/*.ply),
  * CSV dumped by FigureData.exe, which runs the shipped sensor model (src/LidarRules.cs).
No point is invented, moved or retouched: the renderer only projects, colours and shades.

Usage:
  python tools/figures/render_figures.py --session <Captures/<date>_VLP16 folder> --csv <dir with patterns.csv, detection.csv>
Requires numpy and Pillow. Fonts: Bahnschrift / Consolas (Windows), falls back to Pillow's default.
"""
import argparse
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
OUT = os.path.join(ROOT, "docs", "media")
BG = np.array((6, 9, 16), np.float32)
INK, DIM, CYAN, MINT, AMBER, VIOLET = "#E8F1FF", "#7D8BA6", "#00D2E6", "#7CFFB2", "#FFC24D", "#B48CFF"

PAL = [(0, (10, 24, 60)), (0.25, (20, 90, 190)), (0.5, (0, 210, 230)), (0.72, (120, 255, 170)), (0.88, (255, 210, 80)), (1, (255, 250, 235))]


def cmap(v, lo, hi):
    t = np.clip((np.asarray(v, np.float64) - lo) / (hi - lo + 1e-9), 0, 1)
    xs = [a for a, _ in PAL]
    return np.stack([np.interp(t, xs, [c[i] for _, c in PAL]) for i in range(3)], -1)


def font(size, mono=False, bold=False):
    names = ["consola.ttf", "DejaVuSansMono.ttf"] if mono else (["bahnschrift.ttf", "segoeuib.ttf" if bold else "segoeui.ttf", "DejaVuSans.ttf"])
    for n in names:
        for d in ("C:/Windows/Fonts", "/usr/share/fonts/truetype/dejavu"):
            p = os.path.join(d, n)
            if os.path.exists(p):
                f = ImageFont.truetype(p, size)
                if n == "bahnschrift.ttf":
                    try:
                        f.set_variation_by_name("Bold" if bold else "Regular")
                    except Exception:
                        pass
                return f
    return ImageFont.load_default()


def read_ply(path):
    types = {"float": "<f4", "uchar": "u1", "int": "<i4", "uint": "<u4", "double": "<f8"}
    with open(path, "rb") as f:
        hdr = b""
        while not hdr.endswith(b"end_header\n"):
            line = f.readline()
            if not line:
                raise ValueError("not a binary PLY: " + path)
            hdr += line
        props, n = [], 0
        for l in hdr.decode("ascii", "replace").splitlines():
            t = l.split()
            if t[:2] == ["element", "vertex"]:
                n = int(t[2])
            elif t and t[0] == "property":
                props.append((t[2], types[t[1]]))
        return np.fromfile(f, dtype=np.dtype(props), count=n)


# ------------------------------------------------------------------ rendering
def look(eye, tgt, up=(0, 0, 1)):
    eye = np.asarray(eye, float)
    f = np.asarray(tgt, float) - eye
    f /= np.linalg.norm(f)
    r = np.cross(f, up)
    r /= np.linalg.norm(r)
    return eye, r, np.cross(r, f), f


def persp(P, C, cam, W, H, fov=50, splat=2, edl=2.0, near=0.5):
    """Painter's splatting + Eye-Dome Lighting (Boucheny 2009), the shading used by CloudCompare/Potree."""
    eye, r, u, f = cam
    d = P - eye
    z = d @ f
    m = z > near
    d, z, C = d[m], z[m], C[m]
    k = 0.5 * W / np.tan(np.radians(fov) / 2)
    px = (W / 2 + (d @ r) * k / z).astype(np.int32)
    py = (H / 2 - (d @ u) * k / z).astype(np.int32)
    o = np.argsort(-z)
    px, py, z, C = px[o], py[o], z[o], C[o]
    img = np.zeros((H, W, 3), np.float32)
    dep = np.full((H, W), np.inf, np.float32)
    for a in range(splat):
        for b in range(splat):
            x, y = px + a, py + b
            ok = (x >= 0) & (x < W) & (y >= 0) & (y < H)
            img[y[ok], x[ok]] = C[ok]          # far-to-near order: the nearest point is written last
            dep[y[ok], x[ok]] = z[ok]
    has = np.isfinite(dep)
    ld = np.where(has, np.log2(np.where(has, dep, 1)), 0)
    s = np.zeros((H, W), np.float32)
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, -1), (1, -1), (-1, 1)):
        for rr in (1, 2):
            n = np.roll(np.roll(ld, dy * rr, 0), dx * rr, 1)
            nh = np.roll(np.roll(has, dy * rr, 0), dx * rr, 1)
            s += np.where(nh, np.maximum(0, ld - n), np.where(has, 1.0, 0)) / rr
    out = img * np.exp(-edl * s / 8)[..., None]
    g = np.linspace(0, 1, H)[:, None, None]
    out = np.where(has[..., None], out, BG * (1.5 - 0.7 * g))
    return Image.fromarray(np.clip(out, 0, 255).astype(np.uint8))


def topdown(x, y, z, bbox, res, zlo, zhi):
    """Bird's-eye view: highest return per cell, coloured by height, hill-shaded like an airborne DSM."""
    x0, y0, x1, y1 = bbox
    m = (x >= x0) & (x < x1) & (y >= y0) & (y < y1)
    x, y, z = x[m], y[m], z[m]
    W, H = int((x1 - x0) / res), int((y1 - y0) / res)
    k = (H - 1 - ((y - y0) / res).astype(int)).clip(0, H - 1) * W + ((x - x0) / res).astype(int).clip(0, W - 1)
    zmax = np.full(W * H, -np.inf)
    np.maximum.at(zmax, k, z)
    zz = zmax.reshape(H, W)
    has = np.isfinite(zz)
    zf = np.where(has, zz, np.nanmin(np.where(has, zz, np.nan)))
    gy, gx = np.gradient(zf, res)
    slope, asp = np.arctan(np.hypot(gx, gy)), np.arctan2(-gx, gy)
    az, alt = np.radians(315), np.radians(40)
    hs = np.clip(np.sin(alt) * np.cos(slope) + np.cos(alt) * np.sin(slope) * np.cos(az - asp), 0, 1)
    out = cmap(zf, zlo, zhi) * (0.35 + 0.85 * hs[..., None])
    out = np.where(has[..., None], out, BG)
    return Image.fromarray(np.clip(out, 0, 255).astype(np.uint8))


def label(d, xy, text, size=15, fill=DIM, mono=True, bold=False, anchor="la"):
    d.text(xy, text, font=font(size, mono, bold), fill=fill, anchor=anchor)


def save(img, name, **kw):
    p = os.path.join(OUT, name)
    img.save(p, **kw)
    print("%-22s %4dx%-4d %7.0f KB" % (name, img.width, img.height, os.path.getsize(p) / 1024))


# ------------------------------------------------------------------ figures
def city_cloud(a):
    m = (a["x"] > -1520) & (a["x"] < -1120) & (a["y"] > -2370) & (a["y"] < -1980)
    b = a[m]
    P = np.stack([b["x"], b["y"], b["z"]], 1).astype(np.float64)
    z0 = float(np.percentile(b["z"], 2))
    I = b["intensity"].astype(np.float64)
    C = cmap(b["z"], z0, z0 + 32) * (0.55 + 0.45 * np.clip(np.sqrt(np.minimum(I, 100)) / 9, 0, 1))[:, None]
    return P, C, z0, len(b)


def hero(P, C, z0, n_city, n_total):
    cx, cy = -1330, -2175
    W, H = 1600, 800
    img = persp(P, C, look((cx - 175, cy - 215, z0 + 118), (cx + 10, cy + 25, z0 - 6)), W, H, fov=52)
    # left vignette for the title block
    a = np.asarray(img).astype(np.float32)
    ramp = np.clip(1.15 - np.linspace(0, 1.6, W), 0, 1)[None, :, None] ** 1.6
    a = a * (1 - 0.82 * ramp) + BG * 0.82 * ramp
    img = Image.fromarray(a.astype(np.uint8))
    d = ImageDraw.Draw(img)
    label(d, (64, 92), "PHYSICALLY-BASED LIDAR SIMULATION  /  GTA V  /  RAGE ENGINE", 17, CYAN)
    label(d, (58, 120), "LiDAR V", 132, INK, mono=False, bold=True)
    for i, t in enumerate(["Seven industrial LiDAR sensors, simulated shot by shot", "inside a AAA open world - and exported as real sensor data."]):
        label(d, (64, 290 + 34 * i), t, 27, "#C9D6EA", mono=False)
    img2 = img
    x = 64
    for k, v in (("7", "sensor models"), ("63", "automated tests"), ("14.1 M", "points mapped")):
        label(d, (x, 400), k, 46, INK, mono=False, bold=True)
        label(d, (x + 2, 456), v.upper(), 14, DIM)
        x += 170
    d.line([(64, 520), (300, 520)], fill=CYAN, width=2)
    label(d, (64, 536), "VLP-16  HDL-32E  HDL-64E  OS1-128  Mid-40  FMCW-4D  TLS", 16, "#9FB0CC")
    label(d, (W - 28, H - 46), "REAL EXPORT  carte_monde.ply  -  %s of %s points  -  colour = height, EDL shading" % (f"{n_city:,}", f"{n_total:,}"), 13, DIM, anchor="ra")
    label(d, (W - 28, H - 26), "rendered offline from the mod's own output, no retouching", 13, "#56627A", anchor="ra")
    save(img2, "hero.jpg", quality=90, optimize=True, progressive=True)


def orbit(P, C, z0, frames=60):
    cx, cy = -1330, -2175
    rng = np.random.default_rng(1)
    s = rng.random(len(P)) < 0.45
    P, C = P[s], C[s]
    ims = []
    for i in range(frames):
        th = np.radians(225 + 360 * i / frames)
        eye = (cx + 290 * np.cos(th), cy + 290 * np.sin(th), z0 + 135)
        ims.append(persp(P, C, look(eye, (cx, cy, z0 - 4)), 800, 400, fov=50, splat=1, edl=1.6))
    pal = ims[len(ims) // 4].quantize(colors=128, method=Image.Quantize.MEDIANCUT)
    q = [im.quantize(palette=pal, dither=Image.Dither.NONE) for im in ims]
    p = os.path.join(OUT, "orbit.gif")
    q[0].save(p, save_all=True, append_images=q[1:], duration=70, loop=0, optimize=True)
    print("%-22s %4dx%-4d %7.0f KB" % ("orbit.gif", 800, 400, os.path.getsize(p) / 1024))


def route(a, tum):
    """Whole session, rotated so the 9.8 km north-south extent runs left to right (north = right)."""
    s = np.random.default_rng(2).random(len(a)) < 0.5
    x, y, z = a["x"][s], a["y"][s], a["z"][s]
    res = 6.0
    u, v = y, -x                       # rotate 90 deg: north to the right
    u0, v0 = u.min() - 60, v.min() - 60
    W, H = int((u.max() + 60 - u0) / res), int((v.max() + 60 - v0) / res)
    k = (((v - v0) / res).astype(int).clip(0, H - 1)) * W + ((u - u0) / res).astype(int).clip(0, W - 1)
    cnt = np.bincount(k, minlength=W * H).reshape(H, W)
    zs = np.bincount(k, weights=z, minlength=W * H).reshape(H, W) / np.maximum(cnt, 1)
    lum = np.clip(np.log1p(cnt) / np.log(60), 0, 1)[..., None]
    out = BG + (cmap(zs, -25, 85) - BG) * lum
    pad = 90
    img = Image.new("RGB", (W, H + pad), tuple(int(c) for c in BG))
    img.paste(Image.fromarray(np.clip(out, 0, 255).astype(np.uint8)), (0, pad))
    d = ImageDraw.Draw(img)
    ox, oy = 338.822, -727.337         # map origin written in the PLY header
    tx, ty = tum[:, 1] - ox, tum[:, 2] - oy

    def to_px(px, py):
        return ((py - u0) / res, (-px - v0) / res + pad)

    for (px, py), name in (((tx[0], ty[0]), "START  t = 0"), ((tx[-1], ty[-1]), "END  t = 77 min")):
        X, Y = to_px(px, py)
        d.ellipse([X - 6, Y - 6, X + 6, Y + 6], outline=AMBER, width=2)
        label(d, (X + 12, Y - 8), name, 14, AMBER)
    label(d, (24, 18), "ONE CONTINUOUS VLP-16 SESSION", 15, CYAN)
    label(d, (24, 42), "26.9 km driven  /  77 min  /  46,389 scans (PCD)  /  14,147,740 points fused in world frame  /  north is right", 17, INK, mono=False)
    X = W - 40
    d.line([(X - 1000 / res, H + pad - 26), (X, H + pad - 26)], fill=INK, width=2)
    label(d, (X, H + pad - 50), "1 km", 14, INK, anchor="ra")
    save(img, "route.png", optimize=True)


def bev(a):
    img = topdown(a["x"], a["y"], a["z"], (-1510, -2365, -1150, -2005), 0.4, -18, 14)
    d = ImageDraw.Draw(img)
    label(d, (18, 16), "BIRD'S-EYE VIEW  0.4 m/px  highest return per cell, hill-shaded", 14, CYAN)
    d.line([(img.width - 18 - 50 / 0.4, img.height - 22), (img.width - 18, img.height - 22)], fill=INK, width=2)
    label(d, (img.width - 18, img.height - 46), "50 m", 14, INK, anchor="ra")
    save(img, "bev.jpg", quality=90, optimize=True)


def station():
    b = read_ply(os.path.join(ROOT, "docs", "data", "station_tls.ply"))
    P = np.stack([b["x"], b["y"], b["z"]], 1).astype(np.float64)
    I = b["intensity"].astype(np.float64)
    C = cmap(np.sqrt(np.minimum(I, 100)), 1, 9.5)
    z0 = float(np.percentile(b["z"], 3))
    img = persp(P, C, look((-30, -38, z0 + 26), (4, 6, z0 + 1)), 800, 500, fov=62, splat=3, edl=1.4)
    d = ImageDraw.Draw(img)
    label(d, (16, 14), "TERRESTRIAL SCANNER STATION  %s pts  colour = calibrated intensity" % f"{len(b):,}", 13, CYAN)
    save(img, "station.jpg", quality=90, optimize=True)


def atlas(csv):
    rows = np.genfromtxt(csv, delimiter=",", names=True, dtype=None, encoding="ascii")
    meta = [("VLP16", "Velodyne VLP-16", "16 ch  /  +-15 deg  /  903 nm"),
            ("HDL32", "Velodyne HDL-32E", "32 ch  /  -30.67..+10.67 deg"),
            ("HDL64", "Velodyne HDL-64E S2", "64 ch, 2 blocks  /  +2..-24.8 deg"),
            ("OS1", "Ouster OS1-128 Rev 7", "128 ch  /  +-22.5 deg  /  865 nm"),
            ("MID40", "Livox Mid-40", "Risley-prism rosette  /  38.4 deg"),
            ("FMCW", "FMCW 4D (1550 nm)", "raster  /  radial velocity per point"),
            ("TLS", "Terrestrial laser scanner", "dome 360 x (-55..+90) deg")]
    pw, ph, gap = 460, 250, 18
    W, H = 4 * pw + 5 * gap, 2 * ph + 3 * gap + 70
    img = Image.new("RGB", (W, H), tuple(int(c) for c in BG))
    d = ImageDraw.Draw(img)
    label(d, (gap, 18), "SCAN PATTERN ATLAS", 16, CYAN)
    label(d, (gap, 42), "Firing directions generated by the shipped model (azimuth x elevation). Colour = firing time within the frame.", 16, INK, mono=False)
    for i, (sid, name, spec) in enumerate(meta):
        r = rows[rows["sensor"] == sid]
        X0, Y0 = gap + (i % 4) * (pw + gap), 70 + gap + (i // 4) * (ph + gap)
        d.rectangle([X0, Y0, X0 + pw, Y0 + ph], fill=(11, 16, 28), outline=(28, 38, 58))
        label(d, (X0 + 12, Y0 + 10), name, 16, INK, mono=False, bold=True)
        label(d, (X0 + 12, Y0 + 32), spec, 12, DIM)
        az, el, t = r["az_deg"], r["el_deg"], r["t_s"]
        if sid == "MID40":
            ax0, ax1, el0, el1 = -21, 21, -21, 21
        elif sid == "FMCW":
            ax0, ax1, el0, el1 = -62, 62, -17, 17
        else:                                    # 0..360 so firing time runs left to right
            az, ax0, ax1 = az % 360, 0, 360
            el0, el1 = el.min() - 3, el.max() + 3
        bx0, by0, bw, bh = X0 + 12, Y0 + 56, pw - 24, ph - 68
        if sid == "MID40":                       # keep the rosette circular
            bw = bh
            bx0 = X0 + (pw - bw) // 2
        px = (bx0 + (az - ax0) / (ax1 - ax0) * bw).astype(int)
        py = (by0 + bh - (el - el0) / (el1 - el0) * bh).astype(int)
        col = cmap((t - t.min()) / max(t.max() - t.min(), 1e-9), -0.1, 1.0).astype(np.uint8)
        a = np.asarray(img).copy()
        ok = (px >= X0) & (px < X0 + pw) & (py >= Y0) & (py < Y0 + ph)
        a[py[ok], px[ok]] = col[ok]
        img = Image.fromarray(a)
        d = ImageDraw.Draw(img)
    X0, Y0 = gap + 3 * (pw + gap), 70 + gap + ph + gap
    for j, t in enumerate(["7 profiles,", "one physics model.", "", "Spinning, solid-state,", "coherent and survey", "sensors share the same", "link budget, noise and", "weather chain."]):
        label(d, (X0 + 14, Y0 + 14 + 26 * j), t, 19, INK if j < 2 else DIM, mono=False, bold=j < 2)
    save(img, "scan_patterns.png", optimize=True)


def detection_svg(csv):
    rows = np.genfromtxt(csv, delimiter=",", names=True, dtype=None, encoding="ascii")
    W, H, L, R, T, B = 860, 430, 70, 190, 64, 56
    pw, ph = W - L - R, H - T - B
    X = lambda m: L + m / 200 * pw
    Y = lambda p: T + (1 - p) * ph
    series = [("datasheet", 0.8, MINT, "80 % target, clear", "6 4"),
              ("datasheet", 0.1, CYAN, "10 % target, clear", ""),
              ("sun100klx", 0.1, AMBER, "10 %, 100 klx sun", ""),
              ("fog200m", 0.1, VIOLET, "10 %, fog V = 200 m", "")]
    s = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" font-family="Segoe UI, Helvetica, Arial, sans-serif">',
         f'<rect width="{W}" height="{H}" rx="10" fill="#060910"/>',
         f'<text x="{L}" y="28" fill="{CYAN}" font-family="Consolas, Menlo, monospace" font-size="13" letter-spacing="1">LINK BUDGET  /  VELODYNE VLP-16 PROFILE</text>',
         f'<text x="{L}" y="50" fill="{INK}" font-size="16">Probability of detection vs range, computed by the shipped model (Physics.Pd)</text>']
    for p in (0, 0.25, 0.5, 0.75, 1):
        s.append(f'<line x1="{L}" x2="{L+pw}" y1="{Y(p):.1f}" y2="{Y(p):.1f}" stroke="#1C2638" stroke-width="1"/>')
        s.append(f'<text x="{L-10}" y="{Y(p)+4:.1f}" fill="{DIM}" font-size="12" text-anchor="end">{p:.2f}</text>')
    for m in range(0, 201, 25):
        s.append(f'<text x="{X(m):.1f}" y="{T+ph+20}" fill="{DIM}" font-size="12" text-anchor="middle">{m}</text>')
    s.append(f'<text x="{L+pw/2}" y="{H-12}" fill="{DIM}" font-size="12" text-anchor="middle">range (m)</text>')
    s.append(f'<text x="18" y="{T+ph/2}" fill="{DIM}" font-size="12" text-anchor="middle" transform="rotate(-90 18 {T+ph/2})">P(detect)</text>')
    for cond, rho, col, name, dash in series:
        r = rows[(rows["condition"] == cond) & (np.isclose(rows["rho"], rho))]
        pts = " ".join(f"{X(m):.1f},{Y(p):.1f}" for m, p in zip(r["range_m"], r["pd"]))
        s.append(f'<polyline points="{pts}" fill="none" stroke="{col}" stroke-width="2.4"' + (f' stroke-dasharray="{dash}"' if dash else "") + "/>")
        # direct label at the 50 % crossing
        i = int(np.argmin(np.abs(r["pd"] - 0.5)))
        s.append(f'<circle cx="{X(r["range_m"][i]):.1f}" cy="{Y(0.5):.1f}" r="3.5" fill="{col}"/>')
        s.append(f'<text x="{L+pw+14}" y="{Y(0.5)-60+series.index((cond,rho,col,name,dash))*30+4:.1f}" fill="{col}" font-size="13">{name}</text>')
        s.append(f'<text x="{L+pw+14}" y="{Y(0.5)-60+series.index((cond,rho,col,name,dash))*30+18:.1f}" fill="{DIM}" font-size="11">R50 = {r["range_m"][i]:.0f} m</text>')
    s.append(f'<line x1="{X(100):.1f}" x2="{X(100):.1f}" y1="{T}" y2="{T+ph}" stroke="{DIM}" stroke-width="1" stroke-dasharray="3 4"/>')
    s.append(f'<text x="{X(100)+6:.1f}" y="{T+ph-8}" fill="{DIM}" font-size="11">VLP-16 max range 100 m: farther returns are discarded</text>')
    s.append(f'<circle cx="{X(55):.1f}" cy="{Y(0.9):.1f}" r="6" fill="none" stroke="{INK}" stroke-width="1.5"/>')
    s.append(f'<text x="{X(55)+10:.1f}" y="{Y(0.9)-10:.1f}" fill="{INK}" font-size="12">calibration: 10 % target, Pd = 0.90 at 55 m</text>')
    s.append("</svg>")
    p = os.path.join(OUT, "detection.svg")
    with open(p, "w", encoding="utf-8") as f:
        f.write("\n".join(s))
    print("%-22s %7.0f KB" % ("detection.svg", os.path.getsize(p) / 1024))


def ingame(src_dir):
    picks = ["17_station_terrestre.jpg", "03_superposition_alignement.jpg", "07_livox_rosace.jpg", "10_brouillard.jpg"]
    caps = ["Terrestrial scanner station", "Overlay mode: points on the game image", "Livox Mid-40 rosette, handheld", "Dense fog: range collapse and fog wall"]
    tw, th = 800, 450
    img = Image.new("RGB", (2 * tw + 12, 2 * th + 12), tuple(int(c) for c in BG))
    d = ImageDraw.Draw(img)
    for i, (f, c) in enumerate(zip(picks, caps)):
        im = Image.open(os.path.join(src_dir, f)).convert("RGB").resize((tw, th), Image.LANCZOS)
        x, y = (i % 2) * (tw + 12), (i // 2) * (th + 12)
        img.paste(im, (x, y))
        d.rectangle([x, y + th - 34, x + tw, y + th], fill=(6, 9, 16))
        label(d, (x + 14, y + th - 26), c, 16, INK, mono=False)
    save(img, "ingame.jpg", quality=86, optimize=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--session", required=True, help="Captures/<date>_VLP16 folder (carte_monde.ply + trajectoire_tum.txt)")
    ap.add_argument("--csv", required=True, help="folder holding patterns.csv and detection.csv from FigureData.exe")
    ap.add_argument("--ingame", default=None, help="folder with the in-game BMP/JPG captures (optional)")
    ap.add_argument("--no-gif", action="store_true")
    o = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    a = read_ply(os.path.join(o.session, "carte_monde.ply"))
    tum = np.loadtxt(os.path.join(o.session, "trajectoire_tum.txt"), comments="#")
    P, C, z0, n = city_cloud(a)
    hero(P, C, z0, n, len(a))
    if not o.no_gif:
        orbit(P, C, z0)
    route(a, tum)
    bev(a)
    station()
    atlas(os.path.join(o.csv, "patterns.csv"))
    detection_svg(os.path.join(o.csv, "detection.csv"))
    if o.ingame:
        ingame(o.ingame)


if __name__ == "__main__":
    main()
