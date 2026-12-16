"""Forward and inverse kinematics for rail + turret + shoulder + elbow + wrist.

Joint angles here are the true joint angles (what the output encoders read).
For the angles the J2/J3 belt drives must be commanded to, see coupling.py.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from poise.geometry import JOINT_NAMES, ArmGeometry


class UnreachableError(ValueError):
    """Raised when a requested tool pose is outside the workspace or limits."""


@dataclass(frozen=True)
class JointState:
    rail: float  # metres
    turret: float  # radians
    shoulder: float
    elbow: float
    wrist: float

    def as_array(self) -> np.ndarray:
        return np.array([self.rail, self.turret, self.shoulder, self.elbow, self.wrist])

    @classmethod
    def from_array(cls, q) -> JointState:
        q = np.asarray(q, dtype=float)
        if q.shape != (5,):
            raise ValueError(f"expected 5 joint values, got shape {q.shape}")
        return cls(*map(float, q))


@dataclass(frozen=True)
class ToolPose:
    position: np.ndarray  # tool tip, world frame, metres
    yaw: float  # heading of the arm plane (equals the turret angle)
    pitch: float  # tool angle above horizontal within the arm plane


@dataclass(frozen=True)
class Frames:
    """Points and joint axes in the world frame for one configuration."""

    turret_origin: np.ndarray
    shoulder: np.ndarray
    elbow: np.ndarray
    wrist: np.ndarray
    tip: np.ndarray
    plane_dir: np.ndarray  # unit horizontal vector along the arm plane
    pitch_axis: np.ndarray  # unit axis of J1/J2/J3 (positive = lift)


def _plane_dir(turret: float) -> np.ndarray:
    return np.array([-math.sin(turret), math.cos(turret), 0.0])


def frames(geom: ArmGeometry, q: JointState) -> Frames:
    u = _plane_dir(q.turret)
    z = np.array([0.0, 0.0, 1.0])
    # A positive rotation about u x z turns u toward +z, so positive joint
    # angles lift the links.
    pitch_axis = np.cross(u, z)

    def in_plane(r: float, h: float) -> np.ndarray:
        return r * u + h * z

    base = np.array([q.rail, geom.turret_offset_y, geom.turret_offset_z])
    shoulder = base + in_plane(geom.shoulder_offset, geom.shoulder_height)
    a1 = q.shoulder
    a2 = a1 + q.elbow
    a3 = a2 + q.wrist
    elbow = shoulder + geom.link1 * in_plane(math.cos(a1), math.sin(a1))
    wrist = elbow + geom.link2 * in_plane(math.cos(a2), math.sin(a2))
    tip = wrist + geom.tool * in_plane(math.cos(a3), math.sin(a3))
    return Frames(base, shoulder, elbow, wrist, tip, u, pitch_axis)


def forward_kinematics(geom: ArmGeometry, q: JointState) -> ToolPose:
    f = frames(geom, q)
    return ToolPose(position=f.tip, yaw=q.turret, pitch=q.shoulder + q.elbow + q.wrist)


def check_limits(geom: ArmGeometry, q: JointState) -> list[str]:
    """Names of joints outside their configured limits (empty if all fine)."""
    values = dict(zip(JOINT_NAMES, q.as_array(), strict=True))
    return [n for n, lim in geom.limits.items() if not lim.contains(values[n])]


def _wrap(angle: float) -> float:
    return (angle + math.pi) % (2 * math.pi) - math.pi


def inverse_kinematics(
    geom: ArmGeometry,
    position,
    pitch: float,
    rail: float | None = None,
    elbow_up: bool = True,
    turret_hint: float = 0.0,
    enforce_limits: bool = True,
) -> JointState:
    """Joint angles that put the tool tip at `position` with tool `pitch`.

    The rail adds a redundant degree of freedom. If `rail` is None the carriage
    is placed so the arm plane points straight out from the wall (turret = 0),
    which is the simplest choice; pass a rail position to override.

    `elbow_up` picks between the two elbow solutions. `turret_hint` is used only
    when the target is directly above or below the turret axis.
    """
    p = np.asarray(position, dtype=float)
    if p.shape != (3,):
        raise ValueError("position must have 3 components")
    if rail is None:
        rail = float(p[0])

    v = p - np.array([rail, geom.turret_offset_y, geom.turret_offset_z])
    horizontal = math.hypot(v[0], v[1])
    turret = turret_hint if horizontal < 1e-12 else math.atan2(-v[0], v[1])

    # Tool tip in the arm plane, relative to the shoulder axis.
    r = horizontal - geom.shoulder_offset
    h = v[2] - geom.shoulder_height
    # Wrist centre.
    wr = r - geom.tool * math.cos(pitch)
    wh = h - geom.tool * math.sin(pitch)

    l1, l2 = geom.link1, geom.link2
    c2 = (wr * wr + wh * wh - l1 * l1 - l2 * l2) / (2 * l1 * l2)
    if c2 > 1 + 1e-12 or c2 < -1 - 1e-12:
        raise UnreachableError(
            f"wrist centre is {math.hypot(wr, wh):.4f} m from the shoulder; "
            f"reachable range is {abs(l1 - l2):.4f} to {l1 + l2:.4f} m"
        )
    c2 = max(-1.0, min(1.0, c2))
    elbow = math.acos(c2)
    if elbow_up:
        elbow = -elbow  # link 2 folds down from link 1, elbow sits above the line
    shoulder = math.atan2(wh, wr) - math.atan2(l2 * math.sin(elbow), l1 + l2 * math.cos(elbow))
    shoulder = _wrap(shoulder)
    wrist = _wrap(pitch - shoulder - elbow)

    q = JointState(rail=rail, turret=turret, shoulder=shoulder, elbow=elbow, wrist=wrist)
    if enforce_limits:
        bad = check_limits(geom, q)
        if bad:
            raise UnreachableError(f"solution violates limits on: {', '.join(bad)}")
    return q


def jacobian(geom: ArmGeometry, q: JointState) -> np.ndarray:
    """6x5 geometric Jacobian of the tool tip: rows [vx, vy, vz, wx, wy, wz]."""
    f = frames(geom, q)
    z = np.array([0.0, 0.0, 1.0])
    jac = np.zeros((6, 5))
    jac[:3, 0] = [1.0, 0.0, 0.0]  # rail is prismatic along x
    jac[:3, 1] = np.cross(z, f.tip - f.turret_origin)
    jac[3:, 1] = z
    for col, origin in ((2, f.shoulder), (3, f.elbow), (4, f.wrist)):
        jac[:3, col] = np.cross(f.pitch_axis, f.tip - origin)
        jac[3:, col] = f.pitch_axis
    return jac
