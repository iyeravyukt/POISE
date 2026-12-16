"""Load the shared arm parameter file (model/poise_arm.toml).

That one file feeds the URDF generator (poise.urdf), the 3D viewer and the
kinematics/statics code, so all three describe the same arm. Its values are
placeholders (estimated or assumed) until the SolidWorks CAD exists; see the tags
in the file itself.
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

from poise.coupling import BeltCoupling
from poise.geometry import JOINT_NAMES, ArmGeometry, JointLimits
from poise.statics import PointMass

if sys.version_info >= (3, 11):
    import tomllib
else:  # pragma: no cover - exercised on the 3.10 CI job
    import tomli as tomllib

HTD5M_PITCH = 0.005  # m, HTD 5M tooth pitch
BODIES = ("carriage", "turret", "link1", "link2", "tool")
SHAPES = ("point", "rod", "cylinder")


@dataclass(frozen=True)
class MassSpec:
    """One mass element from the parameter file."""

    name: str
    body: str
    kg: float
    at: float
    shape: str
    length: float = 0.0
    radius: float = 0.0

    def __post_init__(self) -> None:
        if self.body not in BODIES:
            raise ValueError(f"{self.name}: body must be one of {BODIES}, got {self.body!r}")
        if self.shape not in SHAPES:
            raise ValueError(f"{self.name}: shape must be one of {SHAPES}, got {self.shape!r}")
        if not self.kg >= 0:
            raise ValueError(f"{self.name}: mass must be non-negative")
        if self.shape == "rod" and not self.length > 0:
            raise ValueError(f"{self.name}: a rod needs a positive length")
        if self.shape == "cylinder" and not (self.length > 0 and self.radius > 0):
            raise ValueError(f"{self.name}: a cylinder needs a positive radius and length")


@dataclass(frozen=True)
class ArmParams:
    geometry: ArmGeometry
    coupling: BeltCoupling
    masses: tuple[MassSpec, ...]
    visual: dict = field(default_factory=dict)
    meta: dict = field(default_factory=dict)
    belts: dict = field(default_factory=dict)
    source: Path | None = None

    def point_masses(self) -> list[PointMass]:
        """Masses on link1/link2/tool as poise.statics PointMass objects.

        Carriage and turret masses don't load J1 to J3 (and gravity does no work
        on the rail or the vertical turret axis), so they are left out.
        """
        return [
            PointMass(m.name, m.body, m.at, m.kg)
            for m in self.masses
            if m.body in ("link1", "link2", "tool")
        ]

    def total_mass(self, bodies=BODIES) -> float:
        return sum(m.kg for m in self.masses if m.body in bodies)

    def mass(self, name: str) -> MassSpec:
        for m in self.masses:
            if m.name == name:
                return m
        raise KeyError(name)

    def pulley_pitch_radius(self, belt: int, which: str) -> float:
        """HTD 5M pitch radius (m) of belt 1 or 2's "drive" or "driven" pulley."""
        # Keys are named after the joint each belt drives: belt 1 -> J2 ("drive2_teeth").
        teeth = int(self.belts[f"{which}{belt + 2}_teeth"])
        return teeth * HTD5M_PITCH / (2 * math.pi)

    def belt_widths_m(self) -> tuple[float, float]:
        return tuple(float(w) / 1000 for w in self.belts["width_mm"])


def repo_root() -> Path:
    """The repository root when running from a checkout (software/src/poise/ -> ../../..)."""
    return Path(__file__).resolve().parents[3]


def default_params_path() -> Path:
    return repo_root() / "model" / "poise_arm.toml"


def _require(table: dict, key: str, where: str):
    if key not in table:
        raise KeyError(f"missing [{where}] {key} in the arm parameter file")
    return table[key]


def load_arm_params(path: str | Path | None = None) -> ArmParams:
    """Parse the TOML parameter file. Missing keys fail loudly; nothing is defaulted."""
    path = Path(path) if path is not None else default_params_path()
    with open(path, "rb") as fh:
        data = tomllib.load(fh)

    g = _require(data, "geometry", "geometry")
    lim_table = _require(data, "limits", "limits")
    limits = {}
    for name in JOINT_NAMES:
        lo, hi = _require(lim_table, name, "limits")
        if name != "rail":
            lo, hi = math.radians(lo), math.radians(hi)
        limits[name] = JointLimits(float(lo), float(hi))

    geometry = ArmGeometry(
        link1=float(_require(g, "link1", "geometry")),
        link2=float(_require(g, "link2", "geometry")),
        tool=float(_require(g, "tool", "geometry")),
        shoulder_height=float(_require(g, "shoulder_height", "geometry")),
        shoulder_offset=float(_require(g, "shoulder_offset", "geometry")),
        turret_offset_y=float(_require(g, "turret_offset_y", "geometry")),
        turret_offset_z=float(_require(g, "turret_offset_z", "geometry")),
        limits=limits,
    )

    b = _require(data, "belts", "belts")
    coupling = BeltCoupling.from_teeth(
        int(_require(b, "drive2_teeth", "belts")),
        int(_require(b, "driven2_teeth", "belts")),
        int(_require(b, "drive3_teeth", "belts")),
        int(_require(b, "driven3_teeth", "belts")),
        wrist_drive_on_link1=bool(_require(b, "wrist_drive_on_link1", "belts")),
    )

    body_length = {"link1": geometry.link1, "link2": geometry.link2, "tool": geometry.tool}

    def _along(raw: dict, key: str, default: float = 0.0) -> float:
        """A distance along the body: a number, or "end" / "mid" of the body's length.

        "end" and "mid" let masses follow a link-length change (link lengths are set by
        the stock belt lengths, see docs/belt-drives.md) without editing every entry.
        """
        value = raw.get(key, default)
        if isinstance(value, str):
            body = str(raw["body"])
            if body not in body_length:
                raise ValueError(
                    f"{raw['name']}: {key} = {value!r} only works on {tuple(body_length)}"
                )
            frac = {"end": 1.0, "mid": 0.5, "body": 1.0}.get(value)
            if frac is None:
                raise ValueError(f"{raw['name']}: {key} must be a number, 'end' or 'mid'")
            return frac * body_length[body]
        return float(value)

    masses = []
    for raw in data.get("mass", []):
        masses.append(
            MassSpec(
                name=str(raw["name"]),
                body=str(raw["body"]),
                kg=float(raw["kg"]),
                at=_along(raw, "at"),
                shape=str(raw["shape"]),
                length=_along(raw, "length"),
                radius=float(raw.get("radius", 0.0)),
            )
        )
    names = [m.name for m in masses]
    if len(set(names)) != len(names):
        raise ValueError("mass element names must be unique")

    return ArmParams(
        geometry=geometry,
        coupling=coupling,
        masses=tuple(masses),
        visual=dict(data.get("visual", {})),
        meta=dict(data.get("meta", {})),
        belts=dict(b),
        source=path,
    )
