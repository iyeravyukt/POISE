"""Generate the POISE URDF from model/poise_arm.toml, and check it against poise.kinematics.

The URDF is the arm's description for the browser viewer (and later for ROS 2
tools such as RViz). It is generated, never hand-edited, so it can't drift from
the parameters the kinematics code uses.

Kinematic tree (joint angles are the TRUE joint angles, i.e. what the output
encoders read; the J2/J3 belt coupling lives in poise.coupling, not here)::

    base_link (rail, fixed to the wall)
      └─ rail      prismatic, along +x          → carriage
         └─ turret   revolute, about +z           → turret_link
            └─ shoulder revolute, about +x (lift) → link1
               └─ elbow    revolute, about +x     → link2
                  └─ wrist    revolute, about +x  → tool_link
                     └─ tool_tip fixed            → tool_tip

All links point along +y at zero angles, so the URDF frames line up with the
world frame in poise.geometry (x along the rail, y out of the wall, z up).

Geometry is placeholder boxes and cylinders. Masses and inertias come from the
parameter file and are estimates; see the comments in the generated file.

Command line (from the repo root, after ``pip install -e software``)::

    python -m poise.urdf generate          # writes model/urdf/poise.urdf
    python -m poise.urdf check             # file up to date + FK and gravity cross-checks
"""

from __future__ import annotations

import argparse
import math
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from poise.geometry import JOINT_NAMES
from poise.kinematics import JointState, frames
from poise.params import ArmParams, MassSpec, load_arm_params, repo_root
from poise.statics import GRAVITY, joint_torques

POINT_MASS_RADIUS = 0.02
"""Point masses get the inertia of a solid sphere this size (m) so every link
has a positive-definite inertia tensor, which simulators and loaders require."""

COLORS = {
    "rail": (0.55, 0.57, 0.60, 1.0),
    "carriage": (0.30, 0.32, 0.36, 1.0),
    "structure": (0.82, 0.83, 0.85, 1.0),
    "actuator": (0.13, 0.14, 0.16, 1.0),
    "belt": (0.08, 0.08, 0.08, 1.0),
    "pulley": (0.70, 0.55, 0.25, 1.0),
    "sensor": (0.15, 0.45, 0.85, 1.0),
    "tool": (0.92, 0.92, 0.90, 1.0),
}

ROT_Y_90 = (0.0, math.pi / 2, 0.0)  # URDF cylinders run along z; this turns them onto x
ROT_X_90 = (math.pi / 2, 0.0, 0.0)  # ...and this onto y


def default_urdf_path() -> Path:
    return repo_root() / "model" / "urdf" / "poise.urdf"


# ---------------------------------------------------------------------------
# Inertia helpers
# ---------------------------------------------------------------------------


def _element_inertia(m: MassSpec, cross: tuple[float, float]) -> np.ndarray:
    """Inertia of one element about its own centre, in its body frame (link along +y)."""
    if m.shape == "rod":
        # A box along y with the link's visual cross-section (x width, z depth).
        w, d = cross
        ln = m.length
        return np.diag(
            [m.kg * (ln**2 + d**2) / 12, m.kg * (w**2 + d**2) / 12, m.kg * (ln**2 + w**2) / 12]
        )
    if m.shape == "cylinder":
        # Axis along x (parallel to the joint axes).
        r, ln = m.radius, m.length
        axial = m.kg * r**2 / 2
        trans = m.kg * (3 * r**2 + ln**2) / 12
        return np.diag([axial, trans, trans])
    return np.eye(3) * (0.4 * m.kg * POINT_MASS_RADIUS**2)


def _element_position(m: MassSpec, p: ArmParams) -> np.ndarray:
    """Centre of one element in its body's URDF frame."""
    if m.body == "carriage":
        # Carriage frame sits at the world origin (block-pattern centre); `at` is from the J0 axis.
        g = p.geometry
        return np.array([0.0, g.turret_offset_y + m.at, g.turret_offset_z])
    return np.array([0.0, m.at, 0.0])


@dataclass(frozen=True)
class Inertial:
    mass: float
    com: np.ndarray
    inertia: np.ndarray  # about the CoM, body-frame axes


def body_inertial(p: ArmParams, body: str) -> Inertial | None:
    elems = [m for m in p.masses if m.body == body]
    if not elems:
        return None
    cross = (p.visual["link_width"], p.visual["link_depth"])
    total = sum(m.kg for m in elems)
    if total <= 0:
        return None
    pos = [_element_position(m, p) for m in elems]
    com = sum(m.kg * r for m, r in zip(elems, pos, strict=True)) / total
    inertia = np.zeros((3, 3))
    for m, r in zip(elems, pos, strict=True):
        d = r - com
        inertia += _element_inertia(m, cross) + m.kg * (d @ d * np.eye(3) - np.outer(d, d))
    return Inertial(total, com, inertia)


# ---------------------------------------------------------------------------
# XML building
# ---------------------------------------------------------------------------


def _fmt(x: float) -> str:
    s = f"{x:.6g}"
    return "0" if s in ("-0", "0") else s


def _vec(v) -> str:
    return " ".join(_fmt(float(x)) for x in v)


def _origin(parent: ET.Element, xyz=(0, 0, 0), rpy=(0, 0, 0)) -> None:
    ET.SubElement(parent, "origin", xyz=_vec(xyz), rpy=_vec(rpy))


def _visual(link: ET.Element, name: str, geom: tuple, color: str, xyz=(0, 0, 0), rpy=(0, 0, 0)):
    vis = ET.SubElement(link, "visual", name=name)
    _origin(vis, xyz, rpy)
    g = ET.SubElement(vis, "geometry")
    kind = geom[0]
    if kind == "box":
        ET.SubElement(g, "box", size=_vec(geom[1]))
    elif kind == "cylinder":
        ET.SubElement(g, "cylinder", radius=_fmt(geom[1]), length=_fmt(geom[2]))
    elif kind == "sphere":
        ET.SubElement(g, "sphere", radius=_fmt(geom[1]))
    ET.SubElement(vis, "material", name=color)


def _inertial(link: ET.Element, inertial: Inertial | None, note: str) -> None:
    if inertial is None:
        return
    link.append(ET.Comment(f" ESTIMATED inertial ({note}); replace with CAD mass properties "))
    el = ET.SubElement(link, "inertial")
    _origin(el, inertial.com)
    ET.SubElement(el, "mass", value=_fmt(inertial.mass))
    i = inertial.inertia
    ET.SubElement(
        el,
        "inertia",
        ixx=_fmt(i[0, 0]),
        ixy=_fmt(i[0, 1]),
        ixz=_fmt(i[0, 2]),
        iyy=_fmt(i[1, 1]),
        iyz=_fmt(i[1, 2]),
        izz=_fmt(i[2, 2]),
    )


def _joint(robot, name, jtype, parent, child, xyz, axis=None, limit=None, effort=None):
    j = ET.SubElement(robot, "joint", name=name, type=jtype)
    _origin(j, xyz)
    ET.SubElement(j, "parent", link=parent)
    ET.SubElement(j, "child", link=child)
    if axis is not None:
        ET.SubElement(j, "axis", xyz=_vec(axis))
    if limit is not None:
        # effort/velocity are required by the URDF spec. They are not used by the
        # viewer; the values are the torque-sizing estimates, not ratings.
        eff, vel = effort
        ET.SubElement(
            j, "limit", lower=_fmt(limit.lower), upper=_fmt(limit.upper), effort=_fmt(eff),
            velocity=_fmt(vel),
        )  # fmt: skip
    return j


# Sizing estimates for effort (N or N m at the joint) and speed (m/s or rad/s).
# Source: analysis/sizing (peak joint torque and joint speed assumptions).
_EFFORT_VELOCITY = {
    "rail": (28.9, 0.25),
    "turret": (30.0, 1.5),
    "shoulder": (30.0, 1.5),
    "elbow": (20.0, 1.5),
    "wrist": (5.0, 2.0),
}


def build_urdf(p: ArmParams) -> ET.Element:
    g = p.geometry
    v = p.visual
    robot = ET.Element("robot", name=str(p.meta.get("name", "poise")))
    robot.append(
        ET.Comment(
            "\n  GENERATED by `python -m poise.urdf generate` from model/poise_arm.toml."
            "\n  Do not edit by hand; edit the parameter file and regenerate."
            "\n\n  PLACEHOLDER MODEL: geometry is simple boxes and cylinders, and every"
            "\n  dimension, mass and inertia is an estimate or assumption, not CAD."
            "\n  Joint angles are true joint angles (output encoders); the J2/J3 belt"
            "\n  coupling is in software/src/poise/coupling.py.\n"
        )
    )
    for name, rgba in COLORS.items():
        mat = ET.SubElement(robot, "material", name=name)
        ET.SubElement(mat, "color", rgba=_vec(rgba))

    lim = g.limits
    rail_lo, rail_hi = lim["rail"].lower, lim["rail"].upper
    cx, cy, cz = v["carriage_size"]

    # --- base_link: the rail beam on the wall -------------------------------
    base = ET.SubElement(robot, "link", name="base_link")
    rail_len = (rail_hi - rail_lo) + cx
    _visual(
        base,
        "rail",
        ("box", (rail_len, v["rail_width"], v["rail_height"])),
        "rail",
        xyz=((rail_lo + rail_hi) / 2, 0, 0),
    )

    # --- carriage -------------------------------------------------------------
    carriage = ET.SubElement(robot, "link", name="carriage")
    plate_y = g.turret_offset_y + v["turret_radius"]
    plate_z = v["rail_height"] / 2 + cz / 2
    _visual(carriage, "carriage_block", ("box", (cx, cy, cz)), "carriage", xyz=(0, 0, plate_z))
    _visual(
        carriage,
        "shelf",
        ("box", (cx, plate_y, cz)),
        "carriage",
        xyz=(0, plate_y / 2, g.turret_offset_z - cz / 2),
    )
    _inertial(carriage, body_inertial(p, "carriage"), "carriage plate, J0 actuator, bearings")
    _joint(
        robot, "rail", "prismatic", "base_link", "carriage", (0, 0, 0), (1, 0, 0), lim["rail"],
        _EFFORT_VELOCITY["rail"],
    )  # fmt: skip

    # --- turret ----------------------------------------------------------------
    turret = ET.SubElement(robot, "link", name="turret_link")
    th = v["turret_height"]
    _visual(
        turret,
        "j0_actuator",
        ("cylinder", v["turret_radius"], th),
        "actuator",
        xyz=(0, 0, th / 2),
    )
    sx = v["link_width"] / 2 + 0.006 + v["actuator_length"] / 2
    shoulder_xyz = (0, g.shoulder_offset, g.shoulder_height)
    post_h = max(g.shoulder_height - th, 1e-3)
    _visual(
        turret,
        "shoulder_post",
        ("box", (2 * sx + v["actuator_length"], 0.04, post_h)),
        "structure",
        xyz=(0, g.shoulder_offset, th + post_h / 2 - v["actuator_radius"] * 0.5),
    )
    _visual(
        turret,
        "j1_actuator",
        ("cylinder", v["actuator_radius"], v["actuator_length"]),
        "actuator",
        xyz=(sx, g.shoulder_offset, g.shoulder_height),
        rpy=ROT_Y_90,
    )
    _visual(
        turret,
        "j2_drive_actuator",
        ("cylinder", v["actuator_radius"], v["actuator_length"]),
        "actuator",
        xyz=(-sx, g.shoulder_offset, g.shoulder_height),
        rpy=ROT_Y_90,
    )
    _inertial(turret, body_inertial(p, "turret"), "J1 and J2 drive actuators, turret structure")
    _joint(
        robot, "turret", "revolute", "carriage", "turret_link",
        (0, g.turret_offset_y, g.turret_offset_z), (0, 0, 1), lim["turret"],
        _EFFORT_VELOCITY["turret"],
    )  # fmt: skip

    # --- links 1 and 2 ---------------------------------------------------------
    w, d = v["link_width"], v["link_depth"]
    belt_gap = 0.004
    belt_width = p.belt_widths_m()

    def add_belt(link, idx, length, side):
        bw = belt_width[idx]
        r_drive = p.pulley_pitch_radius(idx, "drive")
        r_driven = p.pulley_pitch_radius(idx, "driven")
        bx = side * (w / 2 + belt_gap + bw / 2)
        # Two straight strands between a drive pulley at 0 and a driven pulley at `length`.
        for strand, sgn in (("upper", 1), ("lower", -1)):
            z0, z1 = sgn * r_drive, sgn * r_driven
            ln = math.hypot(length, z1 - z0)
            ang = math.atan2(z1 - z0, length)
            _visual(
                link,
                f"belt{idx + 1}_{strand}",
                ("box", (bw, ln, 0.002)),
                "belt",
                xyz=(bx, length / 2, (z0 + z1) / 2),
                rpy=(ang, 0, 0),
            )
        _visual(
            link,
            f"belt{idx + 1}_drive_pulley",
            ("cylinder", r_drive, bw + 0.004),
            "pulley",
            xyz=(bx, 0, 0),
            rpy=ROT_Y_90,
        )

    def add_driven_pulley(link, idx, side):
        bw = belt_width[idx]
        r_driven = p.pulley_pitch_radius(idx, "driven")
        bx = side * (w / 2 + belt_gap + bw / 2)
        _visual(
            link,
            f"belt{idx + 1}_driven_pulley",
            ("cylinder", r_driven, bw + 0.004),
            "pulley",
            xyz=(bx, 0, 0),
            rpy=ROT_Y_90,
        )

    link1 = ET.SubElement(robot, "link", name="link1")
    _visual(
        link1, "link1_structure", ("box", (w, g.link1, d)), "structure", xyz=(0, g.link1 / 2, 0)
    )
    add_belt(link1, 0, g.link1, side=-1)  # belt 1 on the J2-drive side (-x)
    ex = w / 2 + belt_gap + belt_width[1] + 0.006 + v["elbow_actuator_length"] / 2
    _visual(
        link1,
        "j3_drive_actuator",
        ("cylinder", v["elbow_actuator_radius"], v["elbow_actuator_length"]),
        "actuator",
        xyz=(ex, g.link1, 0),
        rpy=ROT_Y_90,
    )
    _inertial(link1, body_inertial(p, "link1"), "link 1 structure, belt 1, J3 drive at the elbow")
    _joint(
        robot, "shoulder", "revolute", "turret_link", "link1", shoulder_xyz, (1, 0, 0),
        lim["shoulder"], _EFFORT_VELOCITY["shoulder"],
    )  # fmt: skip

    link2 = ET.SubElement(robot, "link", name="link2")
    _visual(
        link2, "link2_structure", ("box", (w, g.link2, d)), "structure", xyz=(0, g.link2 / 2, 0)
    )
    add_driven_pulley(link2, 0, side=-1)
    add_belt(link2, 1, g.link2, side=+1)  # belt 2 on the J3-drive side (+x)
    _inertial(link2, body_inertial(p, "link2"), "link 2 structure, belt 2, wrist pulley")
    _joint(
        robot, "elbow", "revolute", "link1", "link2", (0, g.link1, 0), (1, 0, 0), lim["elbow"],
        _EFFORT_VELOCITY["elbow"],
    )  # fmt: skip

    # --- tool ------------------------------------------------------------------
    tool = ET.SubElement(robot, "link", name="tool_link")
    add_driven_pulley(tool, 1, side=+1)
    lx, ly, lz = v["load_cell_size"]
    hub = 0.025
    _visual(tool, "wrist_hub", ("box", (w, hub, d)), "structure", xyz=(0, hub / 2, 0))
    _visual(tool, "load_cell", ("box", (lx, ly, lz)), "sensor", xyz=(0, hub + ly / 2, 0))
    probe_start = hub + ly
    probe_len = max(g.tool - probe_start, 1e-3)
    _visual(
        tool,
        "probe",
        ("cylinder", v["probe_radius"], probe_len),
        "tool",
        xyz=(0, probe_start + probe_len / 2, 0),
        rpy=ROT_X_90,
    )
    _inertial(tool, body_inertial(p, "tool"), "load cell, holder and probe (1 kg tool assumption)")
    _joint(
        robot, "wrist", "revolute", "link2", "tool_link", (0, g.link2, 0), (1, 0, 0), lim["wrist"],
        _EFFORT_VELOCITY["wrist"],
    )  # fmt: skip

    ET.SubElement(robot, "link", name="tool_tip")
    _joint(robot, "tool_tip_joint", "fixed", "tool_link", "tool_tip", (0, g.tool, 0))
    return robot


def urdf_string(p: ArmParams) -> str:
    root = build_urdf(p)
    ET.indent(root, space="  ")
    return '<?xml version="1.0"?>\n' + ET.tostring(root, encoding="unicode") + "\n"


# ---------------------------------------------------------------------------
# Independent URDF forward kinematics (reads the XML, knows nothing about poise.geometry)
# ---------------------------------------------------------------------------


def _rpy_matrix(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y),
                              math.sin(y))  # fmt: skip
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    k = axis / np.linalg.norm(axis)
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(angle) * kx + (1 - math.cos(angle)) * kx @ kx


def _homog(rot: np.ndarray, pos) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = rot
    t[:3, 3] = pos
    return t


@dataclass(frozen=True)
class UrdfJoint:
    name: str
    type: str
    parent: str
    child: str
    origin: np.ndarray  # 4x4
    axis: np.ndarray


class UrdfModel:
    """Minimal URDF reader: joint tree, joint origins/axes, link inertials."""

    def __init__(self, xml_text: str):
        root = ET.fromstring(xml_text)
        self.joints: dict[str, UrdfJoint] = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            xyz = [float(s) for s in o.get("xyz", "0 0 0").split()] if o is not None else [0] * 3
            rpy = [float(s) for s in o.get("rpy", "0 0 0").split()] if o is not None else [0] * 3
            ax = j.find("axis")
            axis = np.array([float(s) for s in ax.get("xyz").split()]) if ax is not None else None
            self.joints[j.get("name")] = UrdfJoint(
                j.get("name"),
                j.get("type"),
                j.find("parent").get("link"),
                j.find("child").get("link"),
                _homog(_rpy_matrix(*rpy), xyz),
                axis if axis is not None else np.array([1.0, 0, 0]),
            )
        self.inertials: dict[str, tuple[float, np.ndarray]] = {}
        for link in root.findall("link"):
            ine = link.find("inertial")
            if ine is not None:
                com = [float(s) for s in ine.find("origin").get("xyz").split()]
                self.inertials[link.get("name")] = (
                    float(ine.find("mass").get("value")),
                    np.array(com),
                )
        self.links = {link.get("name") for link in root.findall("link")}
        children = {j.child for j in self.joints.values()}
        roots = self.links - children
        if len(roots) != 1:
            raise ValueError(f"URDF must have one root link, found {sorted(roots)}")
        self.root = roots.pop()
        self._parent_joint = {j.child: j for j in self.joints.values()}

    def link_transforms(self, q: dict[str, float]) -> dict[str, np.ndarray]:
        out = {self.root: np.eye(4)}

        def tf(link: str) -> np.ndarray:
            if link in out:
                return out[link]
            j = self._parent_joint[link]
            t = tf(j.parent) @ j.origin
            val = q.get(j.name, 0.0)
            if j.type in ("revolute", "continuous"):
                t = t @ _homog(_axis_angle(j.axis, val), (0, 0, 0))
            elif j.type == "prismatic":
                t = t @ _homog(np.eye(3), j.axis / np.linalg.norm(j.axis) * val)
            out[link] = t
            return t

        for link in self.links:
            tf(link)
        return out

    def joint_axis_world(self, name: str, transforms: dict[str, np.ndarray]) -> np.ndarray:
        j = self.joints[name]
        rot = (transforms[j.parent] @ j.origin)[:3, :3]
        return rot @ (j.axis / np.linalg.norm(j.axis))


# ---------------------------------------------------------------------------
# Cross-checks
# ---------------------------------------------------------------------------


def _random_states(p: ArmParams, n: int, seed: int) -> list[JointState]:
    rng = np.random.default_rng(seed)
    lims = p.geometry.limits
    return [
        JointState.from_array([rng.uniform(lims[k].lower, lims[k].upper) for k in JOINT_NAMES])
        for _ in range(n)
    ]


def check_forward_kinematics(p: ArmParams, xml_text: str, n: int = 2000, seed: int = 0) -> float:
    """Largest position/axis error (m or unit-vector) between the URDF and poise.kinematics."""
    model = UrdfModel(xml_text)
    worst = 0.0
    for q in _random_states(p, n, seed):
        qd = dict(zip(JOINT_NAMES, q.as_array(), strict=True))
        t = model.link_transforms(qd)
        f = frames(p.geometry, q)
        pairs = [
            (t["turret_link"][:3, 3], f.turret_origin),
            (t["link1"][:3, 3], f.shoulder),
            (t["link2"][:3, 3], f.elbow),
            (t["tool_link"][:3, 3], f.wrist),
            (t["tool_tip"][:3, 3], f.tip),
            (model.joint_axis_world("shoulder", t), f.pitch_axis),
            (model.joint_axis_world("wrist", t), f.pitch_axis),
            # Tool direction: URDF tool frame +y vs the wrist->tip unit vector.
            (t["tool_tip"][:3, 1], (f.tip - f.wrist) / p.geometry.tool),
        ]
        for a, b in pairs:
            worst = max(worst, float(np.max(np.abs(a - b))))
    return worst


def check_gravity_torques(p: ArmParams, xml_text: str, n: int = 500, seed: int = 1) -> float:
    """Largest gap (N m) between gravity torques from the URDF inertials and poise.statics."""
    model = UrdfModel(xml_text)
    down = np.array([0.0, 0.0, -GRAVITY])
    chain = {"shoulder": ["link1", "link2", "tool_link"], "elbow": ["link2", "tool_link"],
             "wrist": ["tool_link"]}  # fmt: skip
    worst = 0.0
    for q in _random_states(p, n, seed):
        qd = dict(zip(JOINT_NAMES, q.as_array(), strict=True))
        t = model.link_transforms(qd)
        expected = joint_torques(p.geometry, q, p.point_masses())
        for idx, jname in ((2, "shoulder"), (3, "elbow"), (4, "wrist")):
            j = model.joints[jname]
            origin = (t[j.parent] @ j.origin)[:3, 3]
            axis = model.joint_axis_world(jname, t)
            tau = 0.0
            for link in chain[jname]:
                mass, com = model.inertials[link]
                com_w = t[link][:3, :3] @ com + t[link][:3, 3]
                # holding torque = -(gravity torque about the axis)
                tau -= axis @ np.cross(com_w - origin, mass * down)
            worst = max(worst, abs(tau - expected[idx]))
    return worst


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m poise.urdf", description=__doc__.split("\n")[0])
    ap.add_argument("command", choices=["generate", "check"])
    ap.add_argument("--params", type=Path, default=None, help="arm parameter TOML")
    ap.add_argument("--urdf", type=Path, default=None, help="URDF path (default model/urdf/)")
    args = ap.parse_args(argv)

    p = load_arm_params(args.params)
    urdf_path = args.urdf or default_urdf_path()
    text = urdf_string(p)

    if args.command == "generate":
        urdf_path.parent.mkdir(parents=True, exist_ok=True)
        urdf_path.write_text(text)
        print(f"wrote {urdf_path}")
        return 0

    ok = True
    on_disk = urdf_path.read_text() if urdf_path.exists() else ""
    if on_disk != text:
        print(f"FAIL: {urdf_path} is out of date; run `python -m poise.urdf generate`")
        ok = False
    else:
        print(f"ok: {urdf_path} matches {p.source}")
    fk = check_forward_kinematics(p, on_disk or text)
    print(f"{'ok' if fk < 1e-9 else 'FAIL'}: URDF vs poise.kinematics, worst error {fk:.2e}")
    gt = check_gravity_torques(p, on_disk or text)
    print(
        f"{'ok' if gt < 1e-4 else 'FAIL'}: URDF vs poise.statics gravity torque, worst {gt:.2e} N m"
    )
    ok = ok and fk < 1e-9 and gt < 1e-4
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
