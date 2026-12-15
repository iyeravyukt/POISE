"""Worst-case static actuator torques over the workspace.

    poise-size path/to/arm_params.json

Reads geometry, belt ratios, joint limits, point masses and a design tip force
from a JSON file (see analysis/sizing/arm_params.template.json), sweeps the
shoulder, elbow and wrist through their limits, and reports the largest static
torque each gearbox output and belt has to hold. Dynamic loads (acceleration)
and a safety factor are NOT included; add them on top.
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import sys
from dataclasses import dataclass

import numpy as np

from poise.coupling import BeltCoupling
from poise.geometry import JOINT_NAMES, ArmGeometry, JointLimits
from poise.kinematics import JointState
from poise.statics import PointMass, joint_torques


@dataclass
class SizingResult:
    joint_peak: np.ndarray  # |tau| per joint
    actuator_peak: np.ndarray  # |tau| per actuator output
    actuator_peak_pose: list[JointState]


def _missing(obj, path="") -> list[str]:
    if obj is None:
        return [path or "<root>"]
    if isinstance(obj, dict):
        return [
            m
            for k, v in obj.items()
            if not k.startswith("_")
            for m in _missing(v, f"{path}.{k}" if path else k)
        ]
    if isinstance(obj, list):
        return [m for i, v in enumerate(obj) for m in _missing(v, f"{path}[{i}]")]
    return []


def load_params(path: str):
    with open(path) as fh:
        raw = json.load(fh)
    missing = _missing(raw)
    if missing:
        listing = "\n  ".join(missing)
        raise ValueError(f"fill in these values from CAD/datasheets first:\n  {listing}")
    g = raw["geometry"]
    limits = {
        k: JointLimits(math.radians(v[0]), math.radians(v[1])) for k, v in raw["limits_deg"].items()
    }
    geom = ArmGeometry(limits=limits, **g)
    coupling = BeltCoupling(**raw["belt"])
    masses = [PointMass(**m) for m in raw["masses"]]
    tip_force = float(raw["design_tip_force_n"])
    steps = int(raw.get("sweep_steps", 25))
    return geom, coupling, masses, tip_force, steps


def sweep(geom, coupling, masses, tip_force, steps=25) -> SizingResult:
    ranges = []
    for name in ("shoulder", "elbow", "wrist"):
        lim = geom.limits.get(name)
        if lim is None:
            raise ValueError(f"limits for {name} are required for the sweep")
        ranges.append(np.linspace(lim.lower, lim.upper, steps))

    # The tip force is applied in every direction within the arm plane at each
    # pose (contact can push from any side), plus no tip force at all.
    directions = [None] + [
        (math.cos(a), math.sin(a)) for a in np.linspace(0, 2 * math.pi, 16, endpoint=False)
    ]
    joint_peak = np.zeros(5)
    act_peak = np.zeros(5)
    act_pose = [None] * 5
    for s, e, w in itertools.product(*ranges):
        q = JointState(0.0, 0.0, float(s), float(e), float(w))
        for d in directions:
            force = (0.0, 0.0, 0.0) if d is None else (0.0, tip_force * d[0], tip_force * d[1])
            tau = joint_torques(geom, q, masses, force)
            act = coupling.joint_torque_to_actuator(tau)
            joint_peak = np.maximum(joint_peak, np.abs(tau))
            for i in range(5):
                if abs(act[i]) > act_peak[i]:
                    act_peak[i] = abs(act[i])
                    act_pose[i] = q
    return SizingResult(joint_peak, act_peak, act_pose)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1].strip())
    parser.add_argument("params", help="JSON parameter file")
    args = parser.parse_args(argv)
    try:
        geom, coupling, masses, tip_force, steps = load_params(args.params)
    except (ValueError, KeyError, TypeError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    res = sweep(geom, coupling, masses, tip_force, steps)
    print("Static peak torques (no dynamics, no safety factor)")
    print(f"{'joint':<10}{'joint [N*m]':>14}{'actuator [N*m]':>16}   worst pose (deg s/e/w)")
    for i, name in enumerate(JOINT_NAMES):
        unit_note = " (N)" if name == "rail" else ""
        pose = res.actuator_peak_pose[i]
        if pose is None:
            pose_s = "-"
        else:
            pose_s = "/".join(
                f"{math.degrees(v):.0f}" for v in (pose.shoulder, pose.elbow, pose.wrist)
            )
        peaks = f"{res.joint_peak[i]:>14.3f}{res.actuator_peak[i]:>16.3f}"
        print(f"{name + unit_note:<10}{peaks}   {pose_s}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
