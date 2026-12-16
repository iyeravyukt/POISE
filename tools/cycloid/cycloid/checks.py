"""Pass / warn / fail design checks.

Each check returns a :class:`Check`. FAIL means the part cannot work as
drawn. WARN means it might work but deserves a second look. PASS means the
check found nothing, not that the part is proven safe.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from . import geometry as geo
from .params import DesignParams

PASS, WARN, FAIL, SKIP = "PASS", "WARN", "FAIL", "SKIP"


@dataclass
class Check:
    name: str
    status: str
    value: str
    detail: str


def _fmt(x: float, unit: str = "", nd: int = 3) -> str:
    return f"{x:.{nd}f}{(' ' + unit) if unit else ''}"


def check_k1(p: DesignParams) -> Check:
    k1 = p.k1
    if k1 >= 1:
        return Check(
            "Eccentricity coefficient K1 = eN/R",
            FAIL,
            _fmt(k1),
            "K1 must be below 1. At K1 >= 1 the pin-centre path loops and no disc profile exists. "
            "Reduce e or N, or increase R.",
        )
    return Check(
        "Eccentricity coefficient K1 = eN/R",
        PASS,
        _fmt(k1),
        "Below 1, so a profile exists. Higher K1 lowers pin forces (F_max ~ 1/K1) but sharpens the lobe tips; "
        "the undercut check below is what limits it.",
    )


def check_undercut(p: DesignParams, prof: geo.Profile) -> Check:
    f = prof.offset_factor
    kappa = prof.kappa_trochoid
    convex = kappa > 0
    rho_min = float(1 / kappa[convex].max()) if np.any(convex) else math.inf
    worst = float(f.min())
    value = f"min radius of pin-centre path {rho_min:.3f} mm vs profile pin radius {p.profile_rp:.3f} mm"
    if worst <= 0:
        return Check(
            "Undercut / cusp (r_p < rho_min)",
            FAIL,
            value,
            "The pin is larger than the tightest bend in its own path, so the disc edge folds over "
            "itself at the lobe tips. Use a smaller pin, a smaller e, or a larger R.",
        )
    tip_r = float(1 / prof.kappa_profile[convex].max()) if np.any(convex) else math.inf
    if worst < 0.2:
        return Check(
            "Undercut / cusp (r_p < rho_min)",
            WARN,
            value,
            f"Valid, but the lobe tips are sharp (tip radius {tip_r:.3f} mm). Sharp tips wear fast and "
            "concentrate stress.",
        )
    return Check(
        "Undercut / cusp (r_p < rho_min)",
        PASS,
        value,
        f"No undercut. Sharpest convex radius on the disc edge is {tip_r:.3f} mm.",
    )


def check_tool_radius(p: DesignParams, prof: geo.Profile) -> Check:
    if p.tool_radius <= 0:
        return Check("Cutter fits profile valleys", SKIP, "-", "Set tool_radius to check machinability.")
    kp = prof.kappa_profile
    concave = kp < 0
    r_concave = float(1 / (-kp[concave]).max()) if np.any(concave) else math.inf
    val = f"tightest concave radius {r_concave:.3f} mm vs tool {p.tool_radius:.3f} mm"
    if r_concave < p.tool_radius:
        return Check("Cutter fits profile valleys", FAIL, val, "The cutter cannot reach the bottom of the valleys.")
    return Check("Cutter fits profile valleys", PASS, val, "The cutter can follow every concave part of the edge.")


def check_pin_spacing(p: DesignParams) -> Check:
    pitch = 2 * p.pin_circle_radius * math.sin(math.pi / p.n_pins)
    gap = pitch - 2 * p.pin_radius
    k2 = p.pin_circle_radius * math.sin(math.pi / p.n_pins) / p.pin_radius
    val = f"gap {gap:.3f} mm between neighbouring pins (K2 = {k2:.3f})"
    if gap <= 0:
        return Check(
            "Ring pins do not overlap", FAIL, val, "Neighbouring pins overlap. Use smaller pins or a larger R."
        )
    if gap < p.min_wall:
        return Check(
            "Ring pins do not overlap",
            WARN,
            val,
            f"Less than min_wall ({p.min_wall} mm) of housing material between pin bores.",
        )
    return Check("Ring pins do not overlap", PASS, val, "Room for housing material between pin bores.")


def check_output_holes(p: DesignParams) -> list[Check]:
    if not p.has_output_pins:
        return [Check("Output holes", SKIP, "-", "Set n_output_pins, output_pin_circle_radius and output_pin_radius.")]
    out = []
    rh = p.output_hole_radius
    root = p.profile_R - p.eccentricity - p.profile_rp
    outer_wall = root - (p.output_pin_circle_radius + rh)
    ligament = 2 * p.output_pin_circle_radius * math.sin(math.pi / p.n_output_pins) - 2 * rh

    def grade(name, wall, what):
        val = f"{wall:.3f} mm"
        if wall <= 0:
            out.append(Check(name, FAIL, val, f"{what} break into each other."))
        elif wall < p.min_wall:
            out.append(Check(name, WARN, val, f"{what}: thinner than min_wall ({p.min_wall} mm)."))
        else:
            out.append(Check(name, PASS, val, f"{what}: at least min_wall."))

    out.append(
        Check(
            "Output hole diameter = pin dia + 2e",
            PASS,
            f"{2 * rh:.3f} mm",
            f"Pin/roller dia {2 * p.output_pin_radius:.3f} mm + 2 x e ({2 * p.eccentricity:.3f} mm)"
            + (f" + 2 x clearance ({2 * p.output_hole_clearance:.3f} mm)" if p.output_hole_clearance else "")
            + ". Smaller and the disc jams on the output pins.",
        )
    )
    grade("Wall: output holes to profile root", outer_wall, "Output holes and lobe valleys")
    grade("Wall: between output holes", ligament, "Neighbouring output holes")
    if p.bore_radius > 0:
        inner_wall = p.output_pin_circle_radius - rh - p.bore_radius
        grade("Wall: output holes to bearing bore", inner_wall, "Output holes and the central bore")
    else:
        out.append(Check("Wall: output holes to bearing bore", SKIP, "-", "Set bore_radius to check."))
    return out


def check_meshing(p: DesignParams, n_alpha: int = 16) -> Check:
    sweep = geo.mesh_sweep(p, n_alpha=n_alpha)
    worst = float(sweep["min_gap"].min())
    biggest = float(sweep["max_gap"].max())
    tol = -2e-3  # polygon chord error at the check resolution
    val = f"min clearance {worst * 1000:.1f} um, max {biggest * 1000:.1f} um over all discs"
    if worst < tol:
        return Check(
            "Disc meshes with ring pins (all discs)",
            FAIL,
            val,
            "A pin cuts into a disc somewhere in the cycle. Check the profile modifications.",
        )
    return Check(
        "Disc meshes with ring pins (all discs)",
        PASS,
        val,
        "Swept the crank over one pin pitch for every disc; no pin overlaps a disc.",
    )


def check_contact_stress(p: DesignParams, summary: dict) -> Check:
    s = summary["contact_stress_max_mpa"]
    if p.output_torque_nm <= 0:
        return Check("Hertz contact stress", SKIP, "-", "Set output_torque_nm.")
    if p.allowable_contact_mpa <= 0:
        return Check(
            "Hertz contact stress",
            SKIP,
            f"{s:.0f} MPa (ideal model)",
            "Set allowable_contact_mpa for your disc material to grade this.",
        )
    ratio = s / p.allowable_contact_mpa
    val = f"{s:.0f} MPa vs allowable {p.allowable_contact_mpa:.0f} MPa"
    if ratio > 1:
        return Check("Hertz contact stress", FAIL, val, "Over the allowable even in the ideal load-sharing model.")
    if ratio > 0.6:
        return Check(
            "Hertz contact stress",
            WARN,
            val,
            "Within allowable in the ideal model, but real clearances put load on fewer pins.",
        )
    return Check("Hertz contact stress", PASS, val, "Comfortably under the allowable in the ideal model.")


def check_bearing_life(p: DesignParams, summary: dict) -> Check:
    if "eccentric_bearing_l10_h_ball" not in summary:
        return Check("Eccentric bearing L10 life", SKIP, "-", "Set input_rpm and eccentric_bearing_c_n.")
    h = summary["eccentric_bearing_l10_h_ball"]
    return Check(
        "Eccentric bearing L10 life",
        PASS if h > 1000 else WARN,
        f"{h:,.0f} h at peak load (ball)",
        "Computed with the peak bearing force held constant, which is pessimistic for an arm "
        "joint that rarely runs at peak torque.",
    )


def run_checks(p: DesignParams, summary: dict | None = None) -> list[Check]:
    prof = geo.disc_profile(p)
    checks = [check_k1(p)]
    if p.k1 >= 1:
        return checks
    checks += [check_undercut(p, prof), check_tool_radius(p, prof), check_pin_spacing(p)]
    checks += check_output_holes(p)
    if checks[1].status != FAIL:
        checks.append(check_meshing(p))
    if summary is not None:
        checks.append(check_contact_stress(p, summary))
        checks.append(check_bearing_life(p, summary))
    return checks


def worst_status(checks: list[Check]) -> str:
    order = {SKIP: 0, PASS: 1, WARN: 2, FAIL: 3}
    return max((c.status for c in checks), key=lambda s: order[s], default=PASS)
