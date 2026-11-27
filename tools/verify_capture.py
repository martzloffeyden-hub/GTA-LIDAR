"""Verifie un dossier d'enregistrement LiDAR V : en-tetes PCD v0.7, taille des donnees binaires,
trajectoire TUM (quaternions unitaires, temps croissants) et carte PLY. Usage : python verify_capture.py <dossier>"""
import math, os, struct, sys

d = sys.argv[1]
pcds = sorted(f for f in os.listdir(os.path.join(d, 'balayages')) if f.endswith('.pcd'))
bad, total, rings, inten_max = 0, 0, set(), 0
for f in pcds:
    raw = open(os.path.join(d, 'balayages', f), 'rb').read()
    end = raw.index(b'DATA binary\n') + len(b'DATA binary\n')
    hdr = raw[:end].decode('ascii')
    fields = dict(l.split(' ', 1) for l in hdr.splitlines() if l and not l.startswith('#'))
    sizes = [int(x) for x in fields['SIZE'].split()]
    n = int(fields['POINTS'])
    stride = sum(sizes)
    if len(raw) - end != n * stride or fields['FIELDS'].split() != ['x', 'y', 'z', 'intensity', 'ring', 'time', 'return', 'kind']:
        bad += 1
        continue
    for i in range(n):
        x, y, z, it, ring, t, ret, kind = struct.unpack_from('<ffffHfBB', raw, end + i * stride)
        rings.add(ring); inten_max = max(inten_max, it)
        if not (0 <= t < 0.2) or math.isnan(x):
            bad += 1
            break
    total += n
poses = [l.split() for l in open(os.path.join(d, 'trajectoire_tum.txt')) if not l.startswith('#')]
qbad = sum(1 for p in poses if abs(math.sqrt(sum(float(v) ** 2 for v in p[4:8])) - 1) > 1e-3)
tmono = all(float(poses[i][0]) < float(poses[i + 1][0]) for i in range(len(poses) - 1))
ply = open(os.path.join(d, 'carte_monde.ply'), 'rb').read()
pend = ply.index(b'end_header\n') + len(b'end_header\n')
pn = int([l for l in ply[:pend].decode().splitlines() if l.startswith('element vertex')][0].split()[2])
print('balayages PCD : %d (invalides %d), points %d, anneaux %s, intensite max %d' % (len(pcds), bad, total, sorted(rings)[:3] + ['...'] + sorted(rings)[-2:], inten_max))
print('trajectoire TUM : %d poses, quaternions non unitaires %d, temps croissants %s' % (len(poses), qbad, tmono))
print('carte PLY : %d points, taille coherente %s' % (pn, len(ply) - pend == pn * 28))
print('CONFORME' if bad == 0 and qbad == 0 and tmono and len(ply) - pend == pn * 28 and len(poses) == len(pcds) else 'NON CONFORME')
