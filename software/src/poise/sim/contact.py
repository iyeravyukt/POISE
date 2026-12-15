"""Soft gel phantom contact: Hunt-Crossley normal force plus friction."""

from __future__ import annotations

import math

import numpy as np

from poise.sim.params import ContactParams


class GelPhantom:
    def __init__(self, params: ContactParams):
        self.p = params

    def surface(self, x: float) -> tuple[float, float]:
        """Surface height and slope dz/dx at x."""
        p = self.p
        w = 2 * math.pi / p.wavelength
        arg = w * (x - p.x0)
        return p.surface_z + p.amplitude * math.sin(arg), p.amplitude * w * math.cos(arg)

    def force(self, tip, tip_vel) -> tuple[np.ndarray, float, float]:
        """Force the phantom applies to the probe tip.

        Returns (force_xz, normal_force, depth). Depth is measured along the
        surface normal, using the local slope (good for gentle curvature).
        """
        p = self.p
        x, z = tip
        zs, slope = self.surface(x)
        inv = 1.0 / math.sqrt(1.0 + slope * slope)
        n = np.array([-slope * inv, inv])  # outward normal
        t = np.array([inv, slope * inv])  # tangent, +x direction
        depth = (zs - z) * inv
        if depth <= 0.0:
            return np.zeros(2), 0.0, depth
        vn = -(tip_vel @ n)  # penetration rate
        fn = p.stiffness * depth**p.exponent * (1.0 + p.hunt_crossley_damping * vn)
        fn = max(fn, 0.0)
        vt = tip_vel @ t
        ft = -p.friction_coefficient * fn * math.tanh(vt / p.friction_smoothing_speed)
        return fn * n + ft * t, fn, depth
