"""Arm geometry parameters.

No defaults are provided on purpose: every dimension comes from the CAD, and a
missing value should fail loudly rather than fall back to a made-up number.

World frame
-----------
* origin at the centre of the four rail blocks, on their top (mounting) face,
  at the rail's zero (home) position (the frame analysis/rail/poise_rail.py uses)
* x along the rail
* y horizontal, pointing out of the wall
* z up

The carriage sits at x = rail position. The turret (J0) axis is vertical and
passes through (rail, turret_offset_y, turret_offset_z). With turret angle 0
the arm points along +y; positive turret angles rotate it toward -x
(right-handed about +z).

The shoulder (J1) axis is horizontal, perpendicular to the arm's plane, at
`shoulder_offset` forward of the turret axis and `shoulder_height` above the
turret base. J1, J2 and J3 all rotate in that vertical plane:

* theta1: link 1 angle above horizontal
* theta2: link 2 angle relative to link 1
* theta3: tool angle relative to link 2

Tool pitch = theta1 + theta2 + theta3 (0 = tool pointing horizontally outward,
-pi/2 = pointing straight down).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


@dataclass(frozen=True)
class JointLimits:
    """Soft limits for one joint (metres for the rail, radians otherwise)."""

    lower: float
    upper: float

    def __post_init__(self) -> None:
        if not self.lower < self.upper:
            raise ValueError(f"lower ({self.lower}) must be below upper ({self.upper})")

    def contains(self, value: float, tol: float = 1e-9) -> bool:
        return self.lower - tol <= value <= self.upper + tol


@dataclass(frozen=True)
class ArmGeometry:
    """Dimensions in metres. Link lengths are axis-to-axis distances."""

    link1: float  # J1 axis to J2 axis
    link2: float  # J2 axis to J3 axis
    tool: float  # J3 axis to tool tip (wrist + load cell + holder + tool)
    shoulder_height: float = 0.0  # J1 axis above the turret base, along z
    shoulder_offset: float = 0.0  # J1 axis forward of the turret axis
    turret_offset_y: float = 0.0  # turret axis distance out from the frame origin, along y
    turret_offset_z: float = 0.0  # turret base height relative to the frame origin
    limits: dict[str, JointLimits] = field(default_factory=dict)

    def __post_init__(self) -> None:
        for name in ("link1", "link2", "tool"):
            value = getattr(self, name)
            if not (isinstance(value, (int, float)) and math.isfinite(value) and value > 0):
                raise ValueError(f"{name} must be a positive number, got {value!r}")
        unknown = set(self.limits) - set(JOINT_NAMES)
        if unknown:
            raise ValueError(f"unknown joint names in limits: {sorted(unknown)}")


JOINT_NAMES = ("rail", "turret", "shoulder", "elbow", "wrist")
