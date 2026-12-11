# Run with trimesh and numpy: python tools/make_rocks.py assets
"""Rock walls: convex hulls of jittered points. The footprint stays inside the 0.5 m cell and the
sides stay near-vertical up to 0.2 m (the LIDAR sweeps at 0.16 m), so the maze logic still sees a
full wall; above that the rock narrows to a lumpy top. Origin at the base's centre, Z up."""
import sys, numpy as np, trimesh
out = sys.argv[1]
for k in range(6):
    rng = np.random.default_rng(100 + k)
    h = rng.uniform(0.26, 0.42)
    pts = []
    # base ring and a ring at 0.2 m: a rounded square, half-width 0.23-0.245
    for z, inset in ((0.0, 0.0), (0.2, 0.012)):
        for a in np.linspace(0, 2 * np.pi, 20, endpoint=False):
            c, s = np.cos(a), np.sin(a)
            r = 1 / max(abs(c), abs(s)) ** 0.85  # squircle-ish
            hw = rng.uniform(0.238, 0.249) - inset
            pts.append([c * r * hw, s * r * hw, z])
    # lumpy top: random points over a shrinking footprint
    for _ in range(26):
        u, v = rng.uniform(-1, 1, 2)
        t = rng.uniform(0, 1)
        z = 0.2 + (h - 0.2) * t ** 0.7
        w = 0.21 * (1 - 0.55 * t)
        pts.append([u * w, v * w, z])
    m = trimesh.convex.convex_hull(np.array(pts))
    m.vertices[:, :2] = np.clip(m.vertices[:, :2], -0.245, 0.245)
    m.apply_translation([0, 0, -0.15])  # the module places walls by their centre, 0.15 m up
    m.export(f"{out}/rock_{k}.stl")
    print(k, "height %.2f" % h, "faces", len(m.faces), "bounds", m.bounds.round(3).tolist())
