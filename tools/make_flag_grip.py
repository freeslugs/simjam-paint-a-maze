#!/usr/bin/env python3
"""Make assets/flag_goal_grip.stl: the goal flag with a pole thick enough for the Lite6 gripper.

The original pole is about 9 mm across; the Lite6's jaws close to a 22 mm gap and open to 39 mm,
so they can't touch it. This scales everything within 10.5 mm of the pole's axis, above the base
post (z > 0.19 m), out from the axis by 2.9x: the pole becomes about 26 mm across.

    python3 tools/make_flag_grip.py
"""
import math
import struct
from pathlib import Path

ASSETS = Path(__file__).resolve().parent.parent / "assets"
AXIS = (-0.05, 0.0)  # the pole's axis in the flag's frame (assets/README.md)
NEAR_M, MIN_Z, SCALE = 0.0105, 0.19, 2.9

data = (ASSETS / "flag_goal_base.stl").read_bytes()
n = struct.unpack_from("<I", data, 80)[0]


def thicken(v):
    x, y, z = v
    dx, dy = x - AXIS[0], y - AXIS[1]
    if z > MIN_Z and math.hypot(dx, dy) < NEAR_M:
        return (AXIS[0] + dx * SCALE, AXIS[1] + dy * SCALE, z)
    return v


def normal(a, b, c):
    u = [b[i] - a[i] for i in range(3)]
    w = [c[i] - a[i] for i in range(3)]
    nx, ny, nz = u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]
    m = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
    return (nx / m, ny / m, nz / m)


out = bytearray(data[:80]) + struct.pack("<I", n)
for i in range(n):
    f = struct.unpack_from("<12f", data, 84 + 50 * i)
    a, b, c = (thicken(tuple(f[k:k + 3])) for k in (3, 6, 9))
    out += struct.pack("<12fH", *normal(a, b, c), *a, *b, *c, 0)
(ASSETS / "flag_goal_grip.stl").write_bytes(bytes(out))
print(f"wrote assets/flag_goal_grip.stl: {n} triangles")
