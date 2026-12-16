"""Arm plant with flexible, backlashed transmissions.

State: joint angles q and rates (true link angles, what the output encoders
read) plus gearbox output angles alpha and rates (what the motor encoders read,
divided by the gear ratio).

Each joint is driven through a spring-damper with a dead band:

    phi   = C alpha                     belt coupling (poise.coupling, planar part)
    delta = phi - q                     transmission deflection, joint side
    tau_t = K * deadband(delta, b) + D * d(delta)/dt

    M(q) qdd + c + g = tau_t + J^T f_contact
    Ja alphadd       = tau_motor - C^T tau_t - friction(alphad)

Each driver runs a moteus-style loop at the integration rate:

    tau_motor = kp (alpha_target - alpha) + kd (alphad_target - alphad) + tau_ff

clipped to the torque limit. Rotor gyroscopic coupling with link motion is
ignored (the usual flexible-joint simplification).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from poise.sim.contact import GelPhantom
from poise.sim.dynamics import PlanarArm
from poise.sim.params import SimParams, TransmissionParams


def coupling_matrix(tr: TransmissionParams) -> np.ndarray:
    """C such that joint angles = C @ gearbox output angles (J1, J2, J3)."""
    k2, k3 = tr.belt_ratio
    c = np.eye(3)
    c[1, 0], c[1, 1] = -k2, k2
    if tr.wrist_drive_on_link1:
        c[2, :] = -k3 * c[1, :]
    c[2, 2] = k3
    return c


def deadband(x: np.ndarray, width: np.ndarray) -> np.ndarray:
    half = 0.5 * width
    return np.where(x > half, x - half, np.where(x < -half, x + half, 0.0))


@dataclass
class DriveCommand:
    """What the Teensy sends each driver, in gearbox-output units."""

    position: np.ndarray = field(default_factory=lambda: np.zeros(3))
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))
    kp: np.ndarray = field(default_factory=lambda: np.zeros(3))
    kd: np.ndarray = field(default_factory=lambda: np.zeros(3))
    torque: np.ndarray = field(default_factory=lambda: np.zeros(3))


class Plant:
    def __init__(self, params: SimParams, q0, settle_on_gravity: bool = True):
        self.params = params
        tr = params.transmission
        self.arm = PlanarArm(params.arm)
        self.phantom = GelPhantom(params.contact)
        self.C = coupling_matrix(tr)
        self.CT = self.C.T.copy()
        self.K = np.array(tr.joint_stiffness())
        self.backlash = np.array(tr.joint_backlash())
        self.Ja = np.array(tr.reflected_inertia())
        self.coulomb = np.array(tr.coulomb_friction)
        self.viscous = np.array(tr.viscous_friction)
        self.tau_limit = np.array(tr.torque_limit)
        m0 = np.diag(self.arm.mass_matrix(q0))
        self.D = 2 * tr.damping_ratio * np.sqrt(self.K * m0)
        self.q = np.array(q0, dtype=float)
        self.qd = np.zeros(3)
        # Start with the transmission wound up against gravity so t=0 is at rest.
        tau_g = self.arm.gravity(self.q) if settle_on_gravity else np.zeros(3)
        wind = tau_g / self.K + np.sign(tau_g) * 0.5 * self.backlash
        self.alpha = np.linalg.solve(self.C, self.q + wind)
        self.alphad = np.zeros(3)
        self.t = 0.0
        self.contact_force = np.zeros(2)
        self.normal_force = 0.0
        self.depth = 0.0
        self.tau_motor = np.zeros(3)
        self.tau_trans = np.zeros(3)

    def step(self, cmd: DriveCommand, dt: float) -> None:
        arm = self.arm
        q, qd, alpha, alphad = self.q, self.qd, self.alpha, self.alphad

        tau_m = cmd.kp * (cmd.position - alpha) + cmd.kd * (cmd.velocity - alphad) + cmd.torque
        tau_m = np.clip(tau_m, -self.tau_limit, self.tau_limit)

        delta = self.C @ alpha - q
        deltad = self.C @ alphad - qd
        tau_t = self.K * deadband(delta, self.backlash) + self.D * deltad

        jac = arm.jacobian(q)
        tip = arm.tip(q)
        tip_vel = jac[:2] @ qd
        f, fn, depth = self.phantom.force(tip, tip_vel)

        mm, bias = arm.terms(q, qd)
        qdd = np.linalg.solve(mm, tau_t + jac[:2].T @ f - bias)
        fric = self.coulomb * np.tanh(alphad / 0.02) + self.viscous * alphad
        alphadd = (tau_m - self.CT @ tau_t - fric) / self.Ja

        # Semi-implicit Euler: update rates first, then angles with new rates.
        self.qd = qd + qdd * dt
        self.alphad = alphad + alphadd * dt
        self.q = q + self.qd * dt
        self.alpha = alpha + self.alphad * dt
        self.t += dt

        self.contact_force, self.normal_force, self.depth = f, fn, depth
        self.tau_motor, self.tau_trans = tau_m, tau_t

    def load_cell_true(self) -> float:
        """Compression along the tool axis (what a single-axis cell sees), N."""
        return float(-(self.contact_force @ self.arm.tool_axis(self.q)))


def quantize(angle: np.ndarray, counts: int) -> np.ndarray:
    step = 2 * math.pi / counts
    return np.round(angle / step) * step
