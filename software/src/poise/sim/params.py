"""Simulation parameters for the planar force-control model.

EVERY NUMBER IN `assumed_parameters()` IS AN ASSUMPTION, NOT A MEASUREMENT.
They come from the early torque-sizing estimates (analysis/sizing/), datasheet
ballparks and round guesses. Replace them with CAD masses, datasheet values and
test-stand measurements (belt stiffness, gearbox stiffness, backlash,
friction) as they become available, then rerun the study.

The model is the vertical plane that J1 (shoulder), J2 (elbow) and J3 (wrist)
move in. Rail and turret are held still, which is how the ultrasound sweep is
planned: slide along one line on the phantom with the turret fixed.

Plane coordinates: origin on the J1 axis, x horizontal pointing away from the
wall, z up. Joint angles follow poise.geometry: q1 is link 1 above
horizontal, q2 and q3 are relative, tool pitch = q1 + q2 + q3.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

ARCMIN = math.pi / (180 * 60)


@dataclass(frozen=True)
class MassElement:
    """A mass on one moving body.

    body: 0 = link 1 (from J1 toward J2), 1 = link 2 (from J2 toward J3),
    2 = tool (from J3 toward the tip). distance is along the body's line.
    inertia is the element's own rotational inertia about its centre of mass
    (kg m^2), e.g. m L^2 / 12 for a uniform rod.
    """

    name: str
    body: int
    distance: float
    mass: float
    inertia: float = 0.0


@dataclass(frozen=True)
class ArmParams:
    link_lengths: tuple[float, float, float]  # L1, L2, tool (J3 to probe tip)
    masses: tuple[MassElement, ...]
    gravity: float = 9.80665


@dataclass(frozen=True)
class TransmissionParams:
    """Actuator side and joint flexibility, one entry per joint (J1, J2, J3).

    The joint-space transmission stiffness is the gearbox and the belt in
    series. Gearbox stiffness and backlash are at the gearbox output. Belt
    stiffness is computed from the belt's axial stiffness, both strands
    working (belt preloaded), times the driven pulley radius squared.
    """

    belt_ratio: tuple[float, float]  # k2, k3 (drive teeth / driven teeth)
    rotor_inertia: tuple[float, float, float]  # kg m^2, motor side
    gear_ratio: tuple[float, float, float]  # cycloidal reduction
    gearbox_stiffness: tuple[float, float, float]  # N m / rad at gearbox output
    gearbox_backlash: tuple[float, float, float]  # rad, total play at gearbox output
    belt_ea_per_mm: float  # belt axial stiffness EA per mm of width [N]
    belt_width_mm: tuple[float, float]
    belt_span: tuple[float, float]  # m (centre distance)
    driven_pulley_radius: tuple[float, float]  # m (pitch radius)
    belt_stiffness_scale: float = 1.0  # multiplier for sweeps
    damping_ratio: float = 0.05  # structural damping, fraction of critical
    coulomb_friction: tuple[float, float, float] = (0.0, 0.0, 0.0)  # N m at gearbox output
    viscous_friction: tuple[float, float, float] = (0.0, 0.0, 0.0)  # N m s / rad
    torque_limit: tuple[float, float, float] = (math.inf, math.inf, math.inf)  # N m output
    wrist_drive_on_link1: bool = True

    def belt_joint_stiffness(self) -> tuple[float, float]:
        """Belt stiffness seen at the driven joint, N m / rad."""
        out = []
        for i in range(2):
            k_strand = self.belt_ea_per_mm * self.belt_width_mm[i] / self.belt_span[i]
            out.append(2 * k_strand * self.driven_pulley_radius[i] ** 2 * self.belt_stiffness_scale)
        return tuple(out)

    def joint_stiffness(self) -> tuple[float, float, float]:
        """Total transmission stiffness at each joint (gearbox + belt in series), N m / rad."""
        kb = self.belt_joint_stiffness()
        k1 = self.gearbox_stiffness[0]
        out = [k1]
        for i in (1, 2):
            ratio = self.belt_ratio[i - 1]
            # Gearbox output stiffness seen at the joint through the belt ratio.
            k_gb = self.gearbox_stiffness[i] / ratio**2
            out.append(1.0 / (1.0 / k_gb + 1.0 / kb[i - 1]))
        return tuple(out)

    def joint_backlash(self) -> tuple[float, float, float]:
        """Gearbox play seen at each joint, rad."""
        k2, k3 = self.belt_ratio
        b = self.gearbox_backlash
        return (b[0], b[1] * k2, b[2] * k3)

    def reflected_inertia(self) -> tuple[float, float, float]:
        """Rotor inertia seen at each gearbox output, kg m^2."""
        return tuple(j * n**2 for j, n in zip(self.rotor_inertia, self.gear_ratio, strict=True))


@dataclass(frozen=True)
class ContactParams:
    """Gel phantom: Hunt-Crossley normal force plus smoothed Coulomb friction.

    F_n = k * d^n * (1 + c * d_dot), d = penetration depth, clipped at zero.
    The surface is z = surface_z + amplitude * sin(2 pi (x - x0) / wavelength),
    so it is not flat and the controller does not know its exact shape.
    """

    stiffness: float  # k, N / m^n
    exponent: float  # n
    hunt_crossley_damping: float  # c, s / m
    friction_coefficient: float  # probe on gel with coupling gel
    friction_smoothing_speed: float  # m/s, tanh width for Coulomb friction
    surface_z: float  # m, nominal surface height in the plane frame
    amplitude: float = 0.0  # m
    wavelength: float = 0.1  # m
    x0: float = 0.0  # m

    def force_at_depth(self, depth: float) -> float:
        return self.stiffness * max(depth, 0.0) ** self.exponent

    def depth_for_force(self, force: float) -> float:
        return (force / self.stiffness) ** (1.0 / self.exponent)


@dataclass(frozen=True)
class SensorParams:
    load_cell_rate: float  # Hz, ADC output data rate
    load_cell_noise: float  # N, 1 sigma per sample
    load_cell_filter_hz: float  # first-order low-pass on the controller side
    encoder_counts: int  # output encoder counts per revolution
    control_rate: float  # Hz, Teensy force loop


@dataclass(frozen=True)
class SimParams:
    arm: ArmParams
    transmission: TransmissionParams
    contact: ContactParams
    sensors: SensorParams
    model_mass_error: float = 0.1  # controller's gravity model is this fraction off
    dt: float = 2e-4  # s, integration step (1e-4 gives the same metrics to <0.01 N)
    notes: dict = field(default_factory=dict)

    def with_belt_scale(self, scale: float) -> SimParams:
        return replace(self, transmission=replace(self.transmission, belt_stiffness_scale=scale))


def _rod(name: str, body: int, length: float, mass: float) -> MassElement:
    return MassElement(name, body, length / 2, mass, mass * length**2 / 12)


def assumed_parameters() -> SimParams:
    """Baseline ASSUMED parameters. See docs/force-control-design.md, table 1."""
    l1, l2, lt = 0.38, 0.30, 0.12  # analysis/sizing/output/params_used.json
    arm = ArmParams(
        link_lengths=(l1, l2, lt),
        masses=(
            # Same estimates as the torque sizing (params_used.json), not CAD.
            _rod("link1_structure_and_belt1", 0, l1, 0.5),
            MassElement("j3_drive_actuator_at_elbow", 0, l1, 0.7, 4e-4),
            MassElement("elbow_pulleys_bearings_encoder", 0, l1, 0.3, 1e-4),
            _rod("link2_structure_and_belt2", 1, l2, 0.35),
            MassElement("wrist_pulley_bearings_encoder", 1, l2, 0.2, 5e-5),
            MassElement("tool_loadcell_holder_wand", 2, 0.07, 1.0, 2e-3),
        ),
    )
    htd5m_pitch = 5e-3
    r_driven = 40 * htd5m_pitch / (2 * math.pi)  # 40T driven pulleys (torque sizing)
    transmission = TransmissionParams(
        belt_ratio=(0.5, 0.5),  # 20T -> 40T on both belts
        rotor_inertia=(1e-4, 1e-4, 5e-5),  # M8325s ~1e-4 (sizing estimate); GL80 guessed
        gear_ratio=(15.0, 15.0, 10.0),
        # Torsional stiffness of a hobby-built cycloidal is unknown until tested.
        # Guess: a few thousand N m/rad, about 1/10 of a commercial unit this size.
        gearbox_stiffness=(3000.0, 3000.0, 1500.0),
        gearbox_backlash=(5 * ARCMIN, 5 * ARCMIN, 8 * ARCMIN),
        # Rubber HTD belt with glass cord: EA guessed at 8 kN per mm width.
        belt_ea_per_mm=8000.0,
        belt_width_mm=(25.0, 9.0),
        belt_span=(l1, l2),
        driven_pulley_radius=(r_driven, r_driven),
        coulomb_friction=(0.4, 0.4, 0.2),
        viscous_friction=(0.05, 0.05, 0.02),
        torque_limit=(40.0, 40.0, 12.0),
    )
    contact = ContactParams(
        # Soft gel phantom with a ~5 cm wide probe face: 8 N at ~5 mm depth.
        stiffness=8.0 / 0.005**1.5,
        exponent=1.5,
        hunt_crossley_damping=2.0,
        friction_coefficient=0.15,
        friction_smoothing_speed=2e-3,
        surface_z=-0.25,
        amplitude=0.004,  # +/-4 mm unknown curvature along the sweep
        wavelength=0.15,
        x0=0.40,
    )
    sensors = SensorParams(
        load_cell_rate=320.0,  # NAU7802 max output data rate
        load_cell_noise=0.03,
        load_cell_filter_hz=40.0,
        encoder_counts=2**14,
        control_rate=1000.0,
    )
    return SimParams(arm, transmission, contact, sensors)
