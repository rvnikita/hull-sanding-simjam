#!/usr/bin/env python3
"""Generate the hull-section meshes in assets/hulls/ (binary STL, metres).

Each is a patch of a boat's bottom, upside down with the keel up, the way a hull sits
in the mould or on stands while it is sanded: the top surface is

    z(u, v) = H - deadrise * |v| - flare * v^2 - rocker * u^2

over u in [-L/2, L/2] (along the keel) and v in [-W/2, W/2] (across), closed underneath.
The top is a concave function, so the solid is convex: MuJoCo collides it exactly.
The parameters of each variant are in HULLS, which src/sanding/hull.py reads too.
"""
import struct
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
from sanding.hull import HULLS, surface_z  # noqa: E402

OUT = Path(__file__).resolve().parent.parent / "assets" / "hulls"
N = 48


def write_stl(path, tris):
    with open(path, "wb") as f:
        f.write(b"hull".ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        for a, b, c in tris:
            n = np.cross(b - a, c - a)
            n = n / (np.linalg.norm(n) or 1)
            f.write(struct.pack("<12fH", *n, *a, *b, *c, 0))


def hull_tris(h):
    us = np.linspace(-h["length"] / 2, h["length"] / 2, N)
    vs = np.linspace(-h["width"] / 2, h["width"] / 2, N)
    top = np.array([[[u, v, surface_z(h, u, v)] for v in vs] for u in us])
    bot = top.copy(); bot[:, :, 2] = 0.0
    tris = []
    for i in range(N - 1):
        for j in range(N - 1):
            a, b, c, d = top[i, j], top[i + 1, j], top[i + 1, j + 1], top[i, j + 1]
            tris += [(a, b, c), (a, c, d)]
            a, b, c, d = bot[i, j], bot[i + 1, j], bot[i + 1, j + 1], bot[i, j + 1]
            tris += [(a, c, b), (a, d, c)]
    for edge in (top[0, :], top[-1, :], top[:, 0], top[:, -1]):  # the four sides
        for k in range(N - 1):
            p, q = edge[k], edge[k + 1]
            pb, qb = p * [1, 1, 0], q * [1, 1, 0]
            tris += [(p, q, qb), (p, qb, pb)]
    return tris


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    for name, h in HULLS.items():
        write_stl(OUT / f"{name}.stl", hull_tris(h))
        print("wrote", OUT / f"{name}.stl")
