"""Design inputs for one cycloidal reducer stage.

All lengths are in millimetres, forces in newtons and torques in newton-metres
at the interface (they are converted to N*mm internally where needed).
"""

from __future__ import annotations

import dataclasses
import math
import tomllib
from dataclasses import dataclass, field
from pathlib import Path


@dataclass(frozen=True)
class Material:
    """Elastic properties used for Hertz contact and mass estimates.

    The presets below are typical handbook values. Real parts vary with alloy,
    temper, print settings and supplier, so check your own datasheet before you
    rely on a number.
    """

    name: str
    youngs_modulus_mpa: float
    poisson_ratio: float
    density_kg_m3: float


MATERIALS: dict[str, Material] = {
    "steel": Material("steel", 200_000.0, 0.29, 7850.0),
    "al7075": Material("al7075", 71_700.0, 0.33, 2810.0),
    "al6061": Material("al6061", 68_900.0, 0.33, 2700.0),
    "pom": Material("pom", 2_900.0, 0.35, 1410.0),
    "pla": Material("pla", 3_500.0, 0.36, 1240.0),
}


def get_material(name: str) -> Material:
    try:
        return MATERIALS[name.lower()]
    except KeyError as exc:
        known = ", ".join(sorted(MATERIALS))
        raise ValueError(f"Unknown material '{name}'. Known presets: {known}") from exc


@dataclass
class DesignParams:
    # --- core geometry -----------------------------------------------------
    ratio: int
    """Reduction ratio i. The disc has i lobes and the housing has i + 1 pins.
    With the housing fixed and output taken from the disc, the output turns
    the opposite way to the input."""

    pin_circle_radius: float
    """R: radius of the circle through the ring-pin centres (mm)."""

    pin_radius: float
    """r_p: radius of each ring pin, or of its roller if it has one (mm)."""

    eccentricity: float
    """e: offset of the eccentric cam / disc centre from the input axis (mm)."""

    n_discs: int = 2
    """Number of discs, phased evenly around the input (2 is usual: 180 deg)."""

    disc_thickness: float = 8.0
    """Face width of one disc (mm). Used for contact stress and mass."""

    # --- output mechanism (pins through holes in the disc) ------------------
    n_output_pins: int = 6
    output_pin_circle_radius: float = 0.0
    """R_w: radius of the output pin circle (mm). 0 means 'not designed yet'."""
    output_pin_radius: float = 0.0
    """r_w: outer radius of each output pin or its roller (mm)."""
    output_hole_clearance: float = 0.0
    """Extra radial clearance added to each output hole (mm)."""

    bore_radius: float = 0.0
    """Radius of the central bore that holds the eccentric bearing's outer race (mm)."""

    # --- profile modification (backlash / assembly clearance) ---------------
    pin_radius_mod: float = 0.0
    """Equidistant modification: profile is generated with r_p + this (mm)."""
    pin_circle_mod: float = 0.0
    """Radial shift modification: profile is generated with R - this (mm)."""

    # --- loads ---------------------------------------------------------------
    output_torque_nm: float = 0.0
    """Peak output torque the whole gearbox must carry (N*m)."""
    load_share: float | None = None
    """Fraction of the output torque carried by the most loaded disc.
    None means equal sharing, 1 / n_discs."""
    efficiency: float = 1.0
    """Assumed efficiency, only used to estimate input torque."""
    input_rpm: float = 0.0
    """Input (motor) speed for bearing life estimates. 0 skips the estimate."""
    eccentric_bearing_c_n: float = 0.0
    """Basic dynamic load rating C of the eccentric bearing (N), from its datasheet."""

    output_radial_load_n: float = 0.0
    """External radial load on the output, e.g. belt pull on an output pulley (N).
    Only carried into the report for output-bearing selection."""

    # --- materials and limits ----------------------------------------------
    disc_material: str = "steel"
    pin_material: str = "steel"
    allowable_contact_mpa: float = 0.0
    """Allowable Hertz contact stress for your disc material (MPa). 0 skips the check."""
    min_wall: float = 2.0
    """Smallest wall you are willing to make or print between features (mm)."""
    tool_radius: float = 0.0
    """Smallest cutter radius you will machine the profile with (mm). 0 skips."""

    # --- numerics ------------------------------------------------------------
    n_points_check: int = 20_000
    """Profile resolution used for checks."""
    export_points: int = 0
    """Points per profile for CSV/DXF. 0 picks enough to keep the spline within
    export_tolerance of the true curve."""
    export_tolerance: float = 0.001
    """Target deviation of the exported spline from the true profile (mm)."""

    name: str = "cycloid"

    extra: dict = field(default_factory=dict)

    # ------------------------------------------------------------------------
    @property
    def n_pins(self) -> int:
        return self.ratio + 1

    @property
    def n_lobes(self) -> int:
        return self.ratio

    @property
    def k1(self) -> float:
        """Eccentricity (short-width) coefficient K1 = e * N / R."""
        return self.eccentricity * self.n_pins / self.pin_circle_radius

    @property
    def profile_R(self) -> float:
        return self.pin_circle_radius - self.pin_circle_mod

    @property
    def profile_rp(self) -> float:
        return self.pin_radius + self.pin_radius_mod

    @property
    def disc_load_share(self) -> float:
        return self.load_share if self.load_share is not None else 1.0 / self.n_discs

    @property
    def has_output_pins(self) -> bool:
        return self.output_pin_circle_radius > 0 and self.output_pin_radius > 0 and self.n_output_pins > 0

    @property
    def output_hole_radius(self) -> float:
        """Each output hole must be the pin radius plus the eccentricity."""
        return self.output_pin_radius + self.eccentricity + self.output_hole_clearance

    def validate(self) -> None:
        """Raise ValueError on inputs that make no geometric sense at all.

        Design-quality problems (undercut, thin walls, ...) are reported by
        :mod:`cycloid.checks` instead of raised here.
        """
        problems = []
        if int(self.ratio) != self.ratio or self.ratio < 2:
            problems.append("ratio must be an integer >= 2")
        for attr in ("pin_circle_radius", "pin_radius", "eccentricity", "disc_thickness"):
            if getattr(self, attr) <= 0:
                problems.append(f"{attr} must be > 0")
        if self.n_discs < 1:
            problems.append("n_discs must be >= 1")
        if not 0 < self.efficiency <= 1:
            problems.append("efficiency must be in (0, 1]")
        if self.load_share is not None and not 0 < self.load_share <= 1:
            problems.append("load_share must be in (0, 1]")
        if self.profile_rp <= 0 or self.profile_R <= 0:
            problems.append("profile modifications leave a non-positive radius")
        get_material(self.disc_material)
        get_material(self.pin_material)
        if problems:
            raise ValueError("Invalid design inputs: " + "; ".join(problems))

    def to_dict(self) -> dict:
        d = dataclasses.asdict(self)
        d.pop("extra", None)
        return d


_FIELDS = {f.name for f in dataclasses.fields(DesignParams)}


def from_dict(data: dict) -> DesignParams:
    """Build params from a flat dict or a TOML-style nested dict.

    Nested tables are flattened, so both of these work::

        ratio = 15
        [output]
        n_output_pins = 6
    """
    flat: dict = {}

    def _walk(d: dict) -> None:
        for k, v in d.items():
            if isinstance(v, dict):
                _walk(v)
            else:
                flat[k] = v

    _walk(data)
    unknown = sorted(k for k in flat if k not in _FIELDS)
    if unknown:
        raise ValueError(f"Unknown design parameter(s): {', '.join(unknown)}")
    p = DesignParams(**flat)
    p.validate()
    return p


def load_toml(path: str | Path) -> DesignParams:
    with open(path, "rb") as fh:
        data = tomllib.load(fh)
    params = from_dict(data)
    if params.name == "cycloid":
        params.name = Path(path).stem
    return params


def lobe_pitch(params: DesignParams) -> float:
    return 2 * math.pi / params.n_lobes
