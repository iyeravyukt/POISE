"""Force controllers for holding the probe on the phantom while it slides.

All three run on the Teensy at the control rate and send moteus-style
commands (position, velocity, kp, kd, feedforward torque) to each driver.
They share the same structure along the sweep direction (x) and for tool
pitch: a Cartesian spring-damper. They differ only along the surface normal:

* ImpedanceController: no force feedback. The normal axis is a spring whose
  rest point is placed below the expected surface so that, on a flat phantom
  of the expected stiffness, it pushes with the target force.
* ForcePIController: explicit force control. Commanded normal force =
  feedforward + PI on the load-cell error, plus damping on normal velocity.
  Torque mode (kp = kd = 0 on the drivers).
* AdmittanceController: position-based. The load-cell error drives a virtual
  mass-damper that moves the normal position setpoint; inverse kinematics turn
  it into joint targets for stiff position loops on the drivers.

Every controller uses its own model of the arm (with mass error) and never
sees the true surface shape.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from poise.sim.dynamics import PlanarArm
from poise.sim.params import SimParams
from poise.sim.plant import DriveCommand, coupling_matrix


@dataclass
class Measurement:
    q: np.ndarray  # output encoders (quantised)
    qd: np.ndarray  # filtered finite-difference rate
    alpha: np.ndarray  # gearbox output angle from the motor encoder
    alphad: np.ndarray
    force: float  # filtered load cell, N, positive = pressing


@dataclass
class Reference:
    x: float
    xd: float
    pitch: float
    z: float  # approach-phase normal position setpoint
    zd: float
    force: float  # target normal force, N (used in the force phase)
    in_contact_phase: bool
    contact_z: float  # tip height when contact was detected


@dataclass
class CartesianGains:
    kx: float = 1500.0  # N/m along the sweep
    # Sweep-direction damping from the OUTPUT encoders. Off by default: through
    # the belts this feedback is non-collocated and the study found it
    # destabilising (docs/force-control-design.md). Damping comes from
    # motor_damping instead.
    dx: float = 0.0  # N s/m
    kz_approach: float = 1500.0  # N/m, normal axis before contact
    dz_approach: float = 60.0
    kpitch: float = 30.0  # N m/rad
    dpitch: float = 0.6
    # Damping run by each driver on its own motor encoder (collocated with the
    # motor torque), N m s/rad at the gearbox output. All zeros = off.
    motor_damping: tuple[float, float, float] = (2.0, 2.0, 0.4)


class _TorqueModeBase:
    """Shared Cartesian PD in torque mode, with gravity feedforward."""

    name = "base"

    def __init__(self, params: SimParams, gains: CartesianGains | None = None):
        self.params = params
        self.model = PlanarArm(params.arm, mass_scale=1.0 + params.model_mass_error)
        self.C = coupling_matrix(params.transmission)
        self.gains = gains or CartesianGains()
        self.dt = 1.0 / params.sensors.control_rate

    def reset(self) -> None:
        pass

    def _command(
        self, meas: Measurement, fx: float, fz: float, mpitch: float, xd_ref: float = 0.0
    ) -> DriveCommand:
        jac = self.model.jacobian(meas.q)
        tau_joint = self.model.gravity(meas.q) + jac.T @ np.array([fx, fz, mpitch])
        cmd = DriveCommand(torque=self.C.T @ tau_joint)
        kd = np.asarray(self.gains.motor_damping, dtype=float)
        if kd.any():
            # Damp motor motion relative to the planned sweep velocity only.
            qd_ref = np.linalg.solve(jac, np.array([xd_ref, 0.0, 0.0]))
            cmd.velocity = np.linalg.solve(self.C, qd_ref)
            cmd.kd = kd
        return cmd

    def _tangential(self, meas: Measurement, ref: Reference) -> tuple[float, float, np.ndarray]:
        g = self.gains
        pose = self.model.pose(meas.q)
        vel = self.model.jacobian(meas.q) @ meas.qd
        fx = g.kx * (ref.x - pose[0]) + g.dx * (ref.xd - vel[0])
        m = g.kpitch * (ref.pitch - pose[2]) - g.dpitch * vel[2]
        return fx, m, np.concatenate([pose, vel])

    def _approach(self, meas: Measurement, ref: Reference) -> DriveCommand:
        g = self.gains
        fx, m, s = self._tangential(meas, ref)
        fz = g.kz_approach * (ref.z - s[1]) + g.dz_approach * (ref.zd - s[4])
        return self._command(meas, fx, fz, m, ref.xd)


class ImpedanceController(_TorqueModeBase):
    name = "impedance"

    def __init__(
        self,
        params: SimParams,
        kz: float = 800.0,
        dz: float = 50.0,
        expected_phantom=None,
        gains: CartesianGains | None = None,
    ):
        super().__init__(params, gains)
        self.kz, self.dz = kz, dz
        # The controller's belief about the phantom (from a bench test).
        self.phantom_model = expected_phantom or params.contact

    def update(self, t: float, meas: Measurement, ref: Reference) -> DriveCommand:
        if not ref.in_contact_phase:
            return self._approach(meas, ref)
        fx, m, s = self._tangential(meas, ref)
        depth = self.phantom_model.depth_for_force(ref.force)
        z_rest = ref.contact_z - depth - ref.force / self.kz
        fz = self.kz * (z_rest - s[1]) - self.dz * s[4]
        return self._command(meas, fx, fz, m, ref.xd)


class ForcePIController(_TorqueModeBase):
    name = "force_pi"

    def __init__(
        self,
        params: SimParams,
        kp: float = 1.0,
        ki: float = 15.0,
        dz: float = 60.0,
        integral_limit: float = 10.0,
        gains: CartesianGains | None = None,
    ):
        super().__init__(params, gains)
        self.kp, self.ki, self.dz = kp, ki, dz
        self.integral_limit = integral_limit
        self.integral = 0.0

    def reset(self) -> None:
        self.integral = 0.0

    def update(self, t: float, meas: Measurement, ref: Reference) -> DriveCommand:
        if not ref.in_contact_phase:
            self.integral = 0.0
            return self._approach(meas, ref)
        fx, m, s = self._tangential(meas, ref)
        err = ref.force - meas.force
        self.integral = float(
            np.clip(
                self.integral + self.ki * err * self.dt, -self.integral_limit, self.integral_limit
            )
        )
        f_normal = ref.force + self.kp * err + self.integral
        fz = -f_normal - self.dz * s[4]  # press down = negative z force on the arm's tip
        return self._command(meas, fx, fz, m, ref.xd)


class AdmittanceController:
    name = "admittance"

    def __init__(
        self,
        params: SimParams,
        mass: float = 1.0,
        damping: float = 100.0,
        joint_kp: tuple[float, float, float] = (600.0, 600.0, 150.0),
        joint_kd: tuple[float, float, float] = (6.0, 6.0, 1.5),
        max_speed: float = 0.05,
    ):
        self.params = params
        self.model = PlanarArm(params.arm, mass_scale=1.0 + params.model_mass_error)
        self.C = coupling_matrix(params.transmission)
        self.Cinv = np.linalg.inv(self.C)
        self.mass, self.damping = mass, damping
        self.kp = np.array(joint_kp)
        self.kd = np.array(joint_kd)
        self.max_speed = max_speed
        self.dt = 1.0 / params.sensors.control_rate
        self.z = None
        self.zd = 0.0

    def reset(self) -> None:
        self.z = None
        self.zd = 0.0

    def update(self, t: float, meas: Measurement, ref: Reference) -> DriveCommand:
        if not ref.in_contact_phase:
            self.z, self.zd = None, 0.0
            z, zd = ref.z, ref.zd
        else:
            if self.z is None:
                self.z, self.zd = ref.z, ref.zd
            # Virtual mass-damper: too little force -> move down.
            zdd = ((meas.force - ref.force) - self.damping * self.zd) / self.mass
            self.zd = float(np.clip(self.zd + zdd * self.dt, -self.max_speed, self.max_speed))
            self.z += self.zd * self.dt
            z, zd = self.z, self.zd
        q_ref = self.model.inverse(ref.x, z, ref.pitch)
        jac = self.model.jacobian(q_ref)
        qd_ref = np.linalg.solve(jac, np.array([ref.xd, zd, 0.0]))
        alpha_ref = self.Cinv @ q_ref
        alphad_ref = self.Cinv @ qd_ref
        tau_ff = self.C.T @ self.model.gravity(meas.q)
        return DriveCommand(alpha_ref, alphad_ref, self.kp, self.kd, tau_ff)
