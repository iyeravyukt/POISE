"""Rigid-body dynamics of the planar J1-J2-J3 chain.

Each body is a set of point masses with their own rotational inertia, so the
mass matrix and the velocity terms have a short closed form:

    M(q) qdd + c(q, qd) + g(q) = tau

For a mass element at position p = sum_i L_i u_i + d u_b (u_i = unit vector
of body i, at cumulative angle phi_i), the velocity-product acceleration is
pure centripetal: Jdot qd = -sum_i L_i phid_i^2 u_i - d phid_b^2 u_b.
"""

from __future__ import annotations

import math

import numpy as np

from poise.sim.params import ArmParams


class PlanarArm:
    def __init__(self, params: ArmParams, mass_scale: float = 1.0):
        self.params = params
        self.lengths = np.asarray(params.link_lengths, dtype=float)
        self.g = params.gravity
        self._elements = [
            (e.body, e.distance, e.mass * mass_scale, e.inertia * mass_scale) for e in params.masses
        ]
        self._setup_arrays()

    # ------------------------------------------------------------- kinematics
    @staticmethod
    def _cumulative(q) -> tuple[float, float, float]:
        return (q[0], q[0] + q[1], q[0] + q[1] + q[2])

    def tip(self, q) -> np.ndarray:
        """Tool tip position (x, z) in the plane frame."""
        phi = self._cumulative(q)
        x = sum(L * math.cos(p) for L, p in zip(self.lengths, phi, strict=True))
        z = sum(L * math.sin(p) for L, p in zip(self.lengths, phi, strict=True))
        return np.array([x, z])

    def pose(self, q) -> np.ndarray:
        """(x, z, pitch) of the tool tip."""
        x, z = self.tip(q)
        return np.array([x, z, q[0] + q[1] + q[2]])

    def jacobian(self, q) -> np.ndarray:
        """3x3 Jacobian of (x, z, pitch) with respect to (q1, q2, q3)."""
        phi = self._cumulative(q)
        jac = np.zeros((3, 3))
        for j in range(3):
            for i in range(j, 3):
                jac[0, j] -= self.lengths[i] * math.sin(phi[i])
                jac[1, j] += self.lengths[i] * math.cos(phi[i])
            jac[2, j] = 1.0
        return jac

    def tool_axis(self, q) -> np.ndarray:
        """Unit vector from the wrist toward the tip."""
        p = q[0] + q[1] + q[2]
        return np.array([math.cos(p), math.sin(p)])

    def inverse(self, x: float, z: float, pitch: float, elbow_up: bool = True) -> np.ndarray:
        """Planar inverse kinematics for the tip at (x, z) with tool pitch."""
        L1, L2, Lt = self.lengths
        wx, wz = x - Lt * math.cos(pitch), z - Lt * math.sin(pitch)
        c2 = (wx * wx + wz * wz - L1 * L1 - L2 * L2) / (2 * L1 * L2)
        if not -1.0 <= c2 <= 1.0:
            raise ValueError("target out of reach")
        q2 = math.acos(c2)
        if elbow_up:
            q2 = -q2
        q1 = math.atan2(wz, wx) - math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))
        return np.array([q1, q2, pitch - q1 - q2])

    # --------------------------------------------------------------- dynamics
    def _setup_arrays(self) -> None:
        n = len(self._elements)
        self._r = np.zeros((n, 3))  # lever of element e along body i
        self._m = np.zeros(n)
        jw = np.zeros((n, 3))
        inertia = np.zeros(n)
        for e, (body, d, m, i_cm) in enumerate(self._elements):
            self._r[e, :body] = self.lengths[:body]
            self._r[e, body] = d
            self._m[e] = m
            jw[e, : body + 1] = 1.0
            inertia[e] = i_cm
        self._m_rot = (jw * inertia[:, None]).T @ jw  # constant rotational part

    def _jv(self, q):
        if not hasattr(self, "_r"):
            self._setup_arrays()
        phi = np.cumsum(q)
        c, s = np.cos(phi), np.sin(phi)
        # Column j sums bodies i >= j: reversed cumulative sum.
        jvx = np.cumsum((-self._r * s)[:, ::-1], axis=1)[:, ::-1]
        jvz = np.cumsum((self._r * c)[:, ::-1], axis=1)[:, ::-1]
        return c, s, jvx, jvz

    def mass_matrix(self, q) -> np.ndarray:
        _, _, jvx, jvz = self._jv(q)
        m = self._m[:, None]
        return (jvx * m).T @ jvx + (jvz * m).T @ jvz + self._m_rot

    def gravity(self, q) -> np.ndarray:
        """Joint torques needed to hold the arm still against gravity."""
        _, _, _, jvz = self._jv(q)
        return self.g * (self._m @ jvz)

    def terms(self, q, qd) -> tuple[np.ndarray, np.ndarray]:
        """(M, c + g) in one pass, for the integrator."""
        c, s, jvx, jvz = self._jv(q)
        m = self._m[:, None]
        mm = (jvx * m).T @ jvx + (jvz * m).T @ jvz + self._m_rot
        w2 = np.cumsum(qd) ** 2
        ax = -(self._r * (w2 * c)).sum(axis=1)
        az = -(self._r * (w2 * s)).sum(axis=1)
        bias = jvx.T @ (self._m * ax) + jvz.T @ (self._m * (az + self.g))
        return mm, bias

    def kinetic_energy(self, q, qd) -> float:
        qd = np.asarray(qd, dtype=float)
        return 0.5 * qd @ self.mass_matrix(q) @ qd

    def potential_energy(self, q) -> float:
        phi = self._cumulative(q)
        total = 0.0
        for body, d, m, _ in self._elements:
            z = sum(self.lengths[i] * math.sin(phi[i]) for i in range(body)) + d * math.sin(
                phi[body]
            )
            total += m * self.g * z
        return total
