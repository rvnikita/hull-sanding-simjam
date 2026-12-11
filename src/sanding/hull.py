"""Hull-section shapes: the 'drawing' the sanding controller plans from.

Units are metres, in the hull's own frame (origin under the keel's middle, x along the keel).
"""
import numpy as np

# Five hull variants: deep-V, shallow-V, round-bilge, rockered, and a wide flat one.
HULLS = {
    "hull_deep_v":  {"length": 0.40, "width": 0.36, "height": 0.20, "deadrise": 0.35, "flare": 0.6, "rocker": 0.3},
    "hull_shallow": {"length": 0.40, "width": 0.36, "height": 0.16, "deadrise": 0.12, "flare": 0.4, "rocker": 0.2},
    "hull_round":   {"length": 0.40, "width": 0.36, "height": 0.20, "deadrise": 0.02, "flare": 1.8, "rocker": 0.4},
    "hull_rocker":  {"length": 0.40, "width": 0.36, "height": 0.20, "deadrise": 0.20, "flare": 0.5, "rocker": 1.2},
    "hull_flat":    {"length": 0.40, "width": 0.36, "height": 0.14, "deadrise": 0.05, "flare": 0.2, "rocker": 0.1},
}


def surface_z(h, u, v):
    return h["height"] - h["deadrise"] * abs(v) - h["flare"] * v * v - h["rocker"] * u * u


def normal(h, u, v):
    """Outward (upward) unit normal of the top surface at (u, v)."""
    dzdu = -2 * h["rocker"] * u
    dzdv = -h["deadrise"] * np.sign(v) - 2 * h["flare"] * v
    n = np.array([-dzdu, -dzdv, 1.0])
    return n / np.linalg.norm(n)
