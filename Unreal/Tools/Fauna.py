"""Build the pigeon's spread wing for Source/Meatbash/FaunaWing.inl.

The scanned pigeon (Content/Anatomy/bird.mesh) stands with its wings folded.
In flight the game adds one spread wing per side, built here from feathers:
a covert surface over the arm and hand, ten secondaries along the arm and
ten primaries fanned from the wrist, each a cambered, tapered strip drawn
on both faces. UVs sample the scan's own atlas (Saved/Bake/bird.png): the
two black bars lie across the inner wing, the primaries use the dark
flight-feather island. One left wing is written; the game mirrors it.

Units are the scan's: height 1, X forward, Y left, Z up, origin at the
shoulder. Each vertex also carries the share that turns with the hand.

usage: uv run --with numpy --with pillow python Tools/Fauna.py [preview.png]
"""
import sys, pathlib
import numpy as np

ATLAS = 512.

def uv(px, py):
    return (px / ATLAS, py / ATLAS)

verts = []   # (p, n, uv, hand)
tris = []

def add_strip(rows, cols_uv, hand_of, lift=0.0):
    """rows: list of (left_point, right_point) pairs from root to tip.
    cols_uv: function(i_row, j_col) -> uv. Each row is split in 3 columns."""
    base = len(verts)
    R = len(rows)
    C = 3
    for i, (a, b) in enumerate(rows):
        for j in range(C):
            t = j / (C - 1)
            p = a * (1 - t) + b * t
            p = p + np.array([0, 0, lift])
            verts.append([p, None, cols_uv(i / (R - 1), t), hand_of(p)])
    for i in range(R - 1):
        for j in range(C - 1):
            k = base + i * C + j
            tris.append((k, k + C, k + 1))
            tris.append((k + 1, k + C, k + C + 1))
    return base, R * C

def feather(root, direction, length, width, camber, uvx, uvy, hand_of, lift, taper_tip=0.18):
    """A flight feather: tapered, rounded tip, curved down at the trailing vane."""
    d = direction / np.linalg.norm(direction)
    side = np.cross(np.array([0, 0, 1.]), d)
    side /= np.linalg.norm(side)
    rows = []
    n = 6
    for i in range(n):
        s = i / (n - 1)
        w = width * (0.75 + 0.35 * np.sin(np.pi * min(1, s * 1.15))) * (1 - (max(0., s - 0.75) / 0.25) ** 1.6 * (1 - taper_tip))
        c = root + d * (length * s)
        sag = -camber * length * s * s
        a = c - side * (w * 0.35) + np.array([0, 0, sag])
        b = c + side * (w * 0.65) + np.array([0, 0, sag - 0.25 * camber * w])
        rows.append((a, b))
    return add_strip(rows, lambda u, t: uv(uvx[0] + (uvx[1] - uvx[0]) * u, uvy[0] + (uvy[1] - uvy[0]) * t), hand_of, lift)

WRIST = np.array([0.02, 0.36, 0.0])   # forward of the arm's trailing edge, at the elbow-hand joint
TIP = np.array([-0.20, 0.84, 0.0])

def hand_share(p):
    # Smoothly from the inner arm (0) to beyond the wrist (1).
    return float(np.clip((p[1] - 0.26) / 0.16, 0, 1))

SPAN = 0.84      # shoulder to wing tip, scan heights (pigeon: about 30 cm)
WRIST_U = 0.48   # share of the span at the wrist

def planform(u):
    """Leading and trailing edge X at span share u (0 shoulder, 1 tip)."""
    if u <= WRIST_U:
        w = u / WRIST_U
        le = 0.03 + 0.06 * np.sin(0.5 * np.pi * w)
        te = -0.27 - 0.04 * w
    else:
        w = (u - WRIST_U) / (1 - WRIST_U)
        le = 0.09 - 0.30 * w ** 1.35
        # Primary tips: a convex outline that closes to a pointed tip.
        te = -0.31 - 0.03 * np.sin(np.pi * min(1., w * 1.6)) + 0.10 * w ** 3.2
        te = min(te, le - 0.004)
    return le, te

def scallop(u, v):
    """Each flight feather ends in a shallow round; the outer primaries separate."""
    feathers = 10 if u <= WRIST_U else 9
    if u <= WRIST_U:
        f = (u / WRIST_U) * feathers
    else:
        f = ((u - WRIST_U) / (1 - WRIST_U)) * feathers
    notch = abs(np.sin(np.pi * f))
    depth = 0.010 if u <= WRIST_U else 0.018 + 0.03 * max(0., (u - 0.75) / 0.25)
    return -depth * (1 - notch) * v ** 6

def patch(u0, u1, nu, nv, uv_of, lift=0.0):
    base = len(verts)
    for i in range(nu + 1):
        u = u0 + (u1 - u0) * i / nu
        le, te = planform(u)
        for j in range(nv + 1):
            v = j / nv
            x = le + (te - le) * v + scallop(u, v)
            y = SPAN * u
            chord = le - te
            z = 0.09 * chord * np.sin(np.pi * min(1., v * 1.1)) * (1 - 0.6 * u) + lift
            verts.append([np.array([x, y, z]), None, uv_of(u, v), 0.0])
    for i in range(nu):
        for j in range(nv):
            k = base + i * (nv + 1) + j
            tris.append((k, k + nv + 1, k + 1))
            tris.append((k + 1, k + nv + 1, k + nv + 2))

def build():
    verts.clear(); tris.clear()
    # Inner wing: grey coverts with the two black bars across the
    # secondaries, as the atlas island (30..200, 105..190) lays them out.
    patch(0.0, WRIST_U, 12, 10, lambda u, v: uv(54 + 146 * v, 112 + 72 * (u / WRIST_U)))
    # Hand: the dark flight-feather island, shafts running along the span.
    patch(WRIST_U, 1.0, 14, 10, lambda u, v: uv(186 + 150 * ((u - WRIST_U) / (1 - WRIST_U)), 30 + 30 * v))
    return finish()

def build_feathers():
    verts.clear(); tris.clear()
    # Secondaries: along the arm trailing edge, pointing back and slightly out.
    for k in range(10):
        s = 0.03 + k * 0.034
        root = np.array([-0.08 - 0.02 * (s / 0.36), s, 0.0])
        length = 0.25 - 0.03 * (k / 9)
        direction = np.array([-1.0, 0.10 + 0.08 * (k / 9), 0.0])
        feather(root, direction, length, 0.058, 0.10, (232, 300), (112 + 4 * (k % 3), 126 + 4 * (k % 3)), hand_share, -0.004 - 0.0004 * k)
    # Primaries: fanned from the wrist, the outermost longest and most swept.
    for k in range(10):
        f = k / 9
        ang = np.radians(-18 - 62 * f)          # from outward-back to mostly back
        direction = np.array([np.sin(ang) * 1.0, np.cos(ang) * 1.0, 0.0])
        direction = np.array([-np.sin(np.radians(12 + 58 * f)), np.cos(np.radians(12 + 58 * f)), 0.0])
        root = WRIST + np.array([-0.05 - 0.07 * f, -0.02 - 0.05 * f, 0.0])
        length = 0.50 - 0.20 * f
        feather(root, direction, length, 0.064, 0.07, (236, 372), (44 + 5 * (k % 4), 62 + 5 * (k % 4)), hand_share, -0.002 - 0.0005 * k, taper_tip=0.1)
    # Coverts over the arm: leading edge to the middle of the secondaries.
    rows = []
    for i in range(7):
        s = 0.0 + 0.38 * i / 6
        le = np.array([0.03 + 0.03 * np.sin(np.pi * s / 0.38), s, 0.012])
        te = np.array([-0.20 - 0.02 * (s / 0.38), s, -0.006])
        rows.append((le, te))
    add_strip(rows, lambda u, t: uv(62 + 150 * t, 120 + 72 * u), hand_share, 0.002)
    # Hand coverts: from the wrist's leading edge back over the primary bases.
    rows = []
    for i in range(6):
        u = i / 5
        s = 0.36 + 0.24 * u
        le = np.array([0.06 - 0.16 * u * u, s, 0.010 - 0.01 * u])
        te = np.array([-0.16 - 0.03 * u, s - 0.02 * u, -0.004])
        rows.append((le, te))
    add_strip(rows, lambda u, t: uv(236 + 60 * t, 30 + 40 * u), hand_share, 0.004)
    return finish()

def finish():
    P = np.array([v[0] for v in verts], np.float64)
    T = np.array(tris, np.int64)
    UV = np.array([v[2] for v in verts], np.float64)
    H = np.clip((P[:, 1] / SPAN - (WRIST_U - 0.08)) / 0.14, 0, 1)
    # Both faces: the underside is a copy with reversed winding.
    n = len(P)
    N = np.zeros_like(P)
    for a, b, c in T:
        fn = np.cross(P[b] - P[a], P[c] - P[a])
        N[a] += fn; N[b] += fn; N[c] += fn
    N /= np.linalg.norm(N, axis=1, keepdims=True) + 1e-12
    N[N[:, 2] < 0] *= -1
    P2 = P - N * 0.003
    P = np.vstack([P, P2]); UV = np.vstack([UV, UV]); H = np.concatenate([H, H]); N = np.vstack([N, -N])
    T = np.vstack([T, T[:, [0, 2, 1]] + n])
    return P, N, UV, H, T

def write_inl(P, N, UV, H, T, path):
    out = ['// Generated by Tools/Fauna.py. One spread left wing of the scanned pigeon.',
           '// Position, normal (scan units, shoulder origin), atlas UV, hand share.',
           f'static constexpr int32 WingVertexCount={len(P)};',
           f'static constexpr int32 WingIndexCount={T.size};',
           'static const float WingVertices[]={']
    for p, n, u, h in zip(P, N, UV, H):
        out.append('    ' + ','.join(f'{x:.4f}f' for x in (*p, *n, *u, h)) + ',')
    out.append('};')
    out.append('static const int32 WingIndices[]={')
    flat = T.reshape(-1)
    for i in range(0, len(flat), 24):
        out.append('    ' + ','.join(str(int(x)) for x in flat[i:i + 24]) + ',')
    out.append('};')
    pathlib.Path(path).write_text('\n'.join(out) + '\n', newline='\n')

if __name__ == '__main__':
    root = pathlib.Path(__file__).resolve().parent.parent
    P, N, UV, H, T = build()
    write_inl(P, N, UV, H, T, root / 'Source' / 'Meatbash' / 'FaunaWing.inl')
    print('wing', len(P), 'vertices', len(T), 'triangles')
    if len(sys.argv) > 1:
        sys.path.insert(0, str(pathlib.Path(sys.argv[2]) if len(sys.argv) > 2 else '.'))
        from meshview import render
        from PIL import Image
        tex = Image.open(root / 'Saved' / 'Bake' / 'bird.png') if (root / 'Saved' / 'Bake' / 'bird.png').exists() else None
        views = []
        for yaw, pitch in ((0, 89), (0, -89), (90, 20)):
            views.append(render(P[:, [0, 1, 2]], N, UV, T, tex, yaw, pitch))
        W = Image.new('RGB', (512 * len(views), 512))
        for k, im in enumerate(views): W.paste(im, (512 * k, 0))
        W.save(sys.argv[1])
