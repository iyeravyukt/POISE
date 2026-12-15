"""Static joint loads from gravity and a tip force.

Used for gravity compensation in the controller and to cross-check the
torque sizing in analysis/sizing/ against the kinematic model. Every mass and
distance comes from the CAD or a datasheet; nothing here has defaults.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from poise.geometry import ArmGeometry
from poise.kinematics import JointState, frames

GRAVITY = 9.80665  # m/s^2

BODIES = ("link1", "link2", "tool")


@dataclass(frozen=True)
class PointMass:
    """A mass carried by one moving body.

    body: "link1" (measured from the J1 axis toward J2), "link2" (from J2 toward
    J3) or "tool" (from J3 toward the tip). distance is along that body's line.
    Example: the J3 actuator mounted at the elbow is PointMass("link1", link1, m).
    Actuators that sit on the turret (J1 and J2 drives) don't load J1-J3.
    """

    name: str
    body: str
    distance: float
    mass: float

    def __post_init__(self) -> None:
        if self.body not in BODIES:
            raise ValueError(f"body must be one of {BODIES}, got {self.body!r}")
        if self.mass < 0:
            raise ValueError("mass must be non-negative")


def _point_on_body(geom: ArmGeometry, q: JointState, pm: PointMass) -> np.ndarray:
    f = frames(geom, q)
    start, end, length = {
        "link1": (f.shoulder, f.elbow, geom.link1),
        "link2": (f.elbow, f.wrist, geom.link2),
        "tool": (f.wrist, f.tip, geom.tool),
    }[pm.body]
    return start + (end - start) * (pm.distance / length)


def _joint_index_of_body(body: str) -> int:
    # Last joint upstream of each body (indices into rail..wrist).
    return {"link1": 2, "link2": 3, "tool": 4}[body]


def joint_torques(
    geom: ArmGeometry,
    q: JointState,
    masses: list[PointMass],
    tip_force=(0.0, 0.0, 0.0),
    g: float = GRAVITY,
) -> np.ndarray:
    """Torques (forces for the rail) each joint must supply to hold the pose.

    tip_force is the force the ENVIRONMENT applies to the tool tip, in the
    world frame (pressing down on a surface with 20 N means the surface pushes
    up: tip_force = (0, 0, +20)). Returned order: rail [N], turret, shoulder,
    elbow, wrist [N*m]. Sign convention: positive torque drives the joint in
    its positive direction.
    """
    f = frames(geom, q)
    axes_origins = {
        1: (np.array([0.0, 0.0, 1.0]), f.turret_origin),
        2: (f.pitch_axis, f.shoulder),
        3: (f.pitch_axis, f.elbow),
        4: (f.pitch_axis, f.wrist),
    }
    tau = np.zeros(5)

    def apply(force: np.ndarray, point: np.ndarray, last_joint: int) -> None:
        # Holding torque = -(torque of the external load about each joint axis).
        tau[0] -= force[0]
        for j in range(1, last_joint + 1):
            axis, origin = axes_origins[j]
            tau[j] -= axis @ np.cross(point - origin, force)

    for pm in masses:
        apply(
            np.array([0.0, 0.0, -pm.mass * g]),
            _point_on_body(geom, q, pm),
            _joint_index_of_body(pm.body),
        )
    apply(np.asarray(tip_force, dtype=float), f.tip, 4)
    return tau
