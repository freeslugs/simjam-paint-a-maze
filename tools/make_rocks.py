# Run with trimesh, numpy and manifold3d: python tools/make_rocks.py assets
"""Rock walls for the maze: a jagged base that fills the 0.5 m cell up to 0.2 m (the LIDAR sweeps
at 0.16 m, so the maze logic still sees a full wall), with two or three lumps of different sizes
fused on top. Everything stays inside the cell's footprint. Origin 0.15 m above the base, where
the module places walls. CC0."""
import sys
import numpy as np
import trimesh

HALF = 0.245


def hull(pts):
    m = trimesh.convex.convex_hull(np.array(pts))
    m.vertices[:, :2] = np.clip(m.vertices[:, :2], -HALF, HALF)
    return m


def base(rng):
    pts = []
    for z, inset in ((0.0, 0.0), (0.12, 0.004), (0.2, 0.01)):
        for a in np.linspace(0, 2 * np.pi, 24, endpoint=False):
            c, s = np.cos(a), np.sin(a)
            r = 1 / max(abs(c), abs(s)) ** 0.8
            hw = rng.uniform(0.234, 0.249) - inset
            pts.append([c * r * hw, s * r * hw, z + rng.uniform(-0.008, 0.008) * (z > 0)])
    for _ in range(10):  # a ragged shoulder above the LIDAR band
        u, v = rng.uniform(-0.2, 0.2, 2)
        pts.append([u, v, rng.uniform(0.2, 0.23)])
    return hull(pts)


def lump(rng, cx, cy, w, h):
    pts = [[cx + rng.uniform(-w, w), cy + rng.uniform(-w, w), 0.15 + rng.uniform(0, 0.05)] for _ in range(10)]
    pts += [[cx + rng.uniform(-w, w) * (1 - 0.6 * t), cy + rng.uniform(-w, w) * (1 - 0.6 * t), 0.2 + h * t]
            for t in rng.uniform(0.1, 1.0, 16)]
    return hull(pts)


out = sys.argv[1]
for k in range(6):
    rng = np.random.default_rng(300 + k)
    parts = [base(rng)]
    for _ in range(rng.integers(3, 5)):
        w = rng.uniform(0.11, 0.18)
        cx, cy = rng.uniform(-HALF + w, HALF - w, 2)
        parts.append(lump(rng, cx, cy, w, rng.uniform(0.05, 0.2)))
    m = trimesh.boolean.union(parts, engine="manifold")
    m.apply_translation([0, 0, -0.15])
    m.export(f"{out}/boulder_{k}.stl")
    print(k, "top %.2f m" % (m.bounds[1][2] + 0.15), "faces", len(m.faces), "watertight", m.is_watertight,
          "xy", m.bounds[:, :2].round(3).tolist())
