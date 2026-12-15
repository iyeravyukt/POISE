"""POISE laptop-side software: kinematics, belt coupling, statics and joint sizing.

Units are SI throughout: metres, radians, newtons, newton-metres, kilograms.
"""

from poise.coupling import BeltCoupling
from poise.geometry import ArmGeometry, JointLimits
from poise.kinematics import (
    JointState,
    ToolPose,
    UnreachableError,
    forward_kinematics,
    inverse_kinematics,
)

__all__ = [
    "ArmGeometry",
    "BeltCoupling",
    "JointLimits",
    "JointState",
    "ToolPose",
    "UnreachableError",
    "forward_kinematics",
    "inverse_kinematics",
]
__version__ = "0.1.0"
