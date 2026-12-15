"""First-pass load estimates for a cycloidal stage.

Model (the classical one, see docs/cycloidal-design.md for the derivation and
sources):

* Rigid parts, no profile modification, no manufacturing error, no friction.
* Under load the disc twists by a tiny angle. Each ring pin on the loaded half
  is squeezed in proportion to its lever arm ``l_k`` about the disc centre, so
  its force is ``F_k = T * l_k / sum(l_j^2)``. Its line of action runs from
  the pin centre through the pitch point, which sits ``N*e`` from the input
  axis along the eccentricity.
* Output pins work the same way with lever ``R_w * sin(theta_j)``. Their force
  on the disc is always parallel to the eccentricity.
* The eccentric bearing carries whatever balances the two sets.

Real gearboxes have clearances, so fewer pins share the load and the peak
forces are higher. Treat these numbers as a lower bound for sizing and
confirm with FEA and testing.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .geometry import disc_profile, output_hole_centres, ring_pin_centres
from .params import DesignParams, get_material


@dataclass
class DiscLoads:
    alpha: float
    ring_forces: np.ndarray  # magnitude per ring pin (N), 0 if unloaded
    ring_dirs: np.ndarray  # unit direction of each force on the disc
    ring_levers: np.ndarray  # signed lever about disc centre (mm)
    output_forces: np.ndarray  # magnitude per output pin (N)
    output_dir: complex  # common direction of output-pin forces on the disc
    bearing_force: complex  # force the eccentric bearing applies to the disc (N)
    torque_nmm: float


def disc_torque_nmm(params: DesignParams) -> float:
    """Torque carried by the most loaded disc, in N*mm."""
    return params.output_torque_nm * 1000.0 * params.disc_load_share


def input_torque_nm(params: DesignParams) -> float:
    return params.output_torque_nm / (params.ratio * params.efficiency)


def ring_lever(params: DesignParams, phi_rel: np.ndarray) -> np.ndarray:
    """Signed lever arm about the disc centre of the force on a pin that sits
    ``phi_rel`` ahead of the eccentricity direction."""
    k1 = params.k1
    e, N = params.eccentricity, params.n_pins
    return e * (N - 1) * np.sin(phi_rel) / np.sqrt(1 + k1 * k1 - 2 * k1 * np.cos(phi_rel))


def disc_loads(params: DesignParams, alpha: float = 0.0, torque_nmm: float | None = None) -> DiscLoads:
    T = disc_torque_nmm(params) if torque_nmm is None else torque_nmm
    N, e = params.n_pins, params.eccentricity
    ecc = np.exp(1j * alpha)
    pitch_point = N * e * ecc

    pins = ring_pin_centres(params)
    phi_rel = np.angle(pins / ecc)
    lever = ring_lever(params, phi_rel)
    loaded = lever > 1e-12
    denom = np.sum(lever[loaded] ** 2)
    F = np.where(loaded, T * lever / denom, 0.0)
    dirs = (pitch_point - pins) / np.abs(pitch_point - pins)

    if params.has_output_pins:
        beta = -alpha / params.n_lobes
        carrier = output_hole_centres(params) * np.exp(1j * beta)
        y = np.imag(carrier / ecc)  # lever about disc centre, along normal to ecc
        loaded_w = y > 1e-12
        Q = np.where(loaded_w, T * y / np.sum(y[loaded_w] ** 2), 0.0)
        q_dir = -ecc
    else:
        Q = np.zeros(0)
        q_dir = -ecc

    total = np.sum(F * dirs) + np.sum(Q) * q_dir
    bearing = -total
    return DiscLoads(alpha, F, dirs, lever, Q, complex(q_dir), complex(bearing), T)


def torque_about(point: complex, at: np.ndarray, force: np.ndarray) -> float:
    r = at - point
    return float(np.sum(np.imag(np.conj(r) * force)))


def closed_form_peaks(params: DesignParams) -> dict:
    """Textbook peak-force formulas (continuous approximation of the sums).

    ring pin:   F_max = 4 T / (K1 * z * R)    with z = N - 1 lobes
    output pin: Q_max = 4 T / (n_w * R_w)
    output sum: sum(Q) = 4 T / (pi * R_w)
    """
    T = disc_torque_nmm(params)
    out = {"ring_pin_max_n": 4 * T / (params.k1 * params.n_lobes * params.pin_circle_radius)}
    if params.has_output_pins:
        out["output_pin_max_n"] = 4 * T / (params.n_output_pins * params.output_pin_circle_radius)
        out["output_pin_sum_n"] = 4 * T / (math.pi * params.output_pin_circle_radius)
    return out


# ---------------------------------------------------------------------------
# Hertz line contact between ring pin and disc
# ---------------------------------------------------------------------------
def effective_modulus(params: DesignParams) -> float:
    a = get_material(params.disc_material)
    b = get_material(params.pin_material)
    return 1.0 / ((1 - a.poisson_ratio**2) / a.youngs_modulus_mpa + (1 - b.poisson_ratio**2) / b.youngs_modulus_mpa)


def contact_curvature(params: DesignParams, phi_rel: np.ndarray) -> np.ndarray:
    """Convex-positive curvature (1/mm) of the disc edge where it touches a pin
    at ``phi_rel`` from the eccentricity direction. That pin touches the
    profile at trochoid parameter ``t = phi_rel / (N - 1)``."""
    from .geometry import convex_curvature, trochoid

    t = np.asarray(phi_rel) / params.n_lobes
    _, dz, ddz = trochoid(t, params.profile_R, params.eccentricity, params.n_pins)
    k = convex_curvature(dz, ddz)
    return k / (1 - params.profile_rp * k)


def hertz_line(force_n: np.ndarray, length_mm: float, r_pin: float, kappa_disc: np.ndarray, e_star: float):
    """Peak pressure (MPa) and half-width (mm) for a cylinder on a curved edge."""
    inv_r = 1.0 / r_pin + kappa_disc
    r_eff = 1.0 / inv_r
    w = np.asarray(force_n) / length_mm
    p0 = np.sqrt(np.maximum(w, 0) * e_star / (math.pi * r_eff))
    a = np.sqrt(4 * np.maximum(w, 0) * r_eff / (math.pi * e_star))
    return p0, a


def contact_stress_curve(params: DesignParams, n: int = 721) -> dict:
    """Continuous force and contact stress versus pin position (loaded half).

    Uses the closed-form force distribution so the curve is smooth; the
    discrete pins sample it.
    """
    phi = np.linspace(1e-6, math.pi - 1e-6, n)
    T = disc_torque_nmm(params)
    lever = ring_lever(params, phi)
    # continuous approximation of sum(l^2): N e^2 (N-1)^2 / 4
    denom = params.n_pins * params.eccentricity**2 * params.n_lobes**2 / 4
    F = T * lever / denom
    kappa = contact_curvature(params, phi)
    p0, a = hertz_line(F, params.disc_thickness, params.pin_radius, kappa, effective_modulus(params))
    return {"phi": phi, "force": F, "kappa": kappa, "p0": p0, "half_width": a}


# ---------------------------------------------------------------------------
# Full-cycle sweep
# ---------------------------------------------------------------------------
def load_cycle(params: DesignParams, n_alpha: int = 720) -> dict:
    """Sweep the crank through one turn and collect peak loads."""
    alphas = np.linspace(0, 2 * math.pi, n_alpha, endpoint=False)
    e_star = effective_modulus(params)
    ring_max = np.zeros(n_alpha)
    out_max = np.zeros(n_alpha)
    bearing = np.zeros(n_alpha, dtype=complex)
    p0_max = np.zeros(n_alpha)
    n_ring_loaded = np.zeros(n_alpha, dtype=int)
    pins = ring_pin_centres(params)
    for i, a in enumerate(alphas):
        L = disc_loads(params, a)
        ring_max[i] = L.ring_forces.max()
        out_max[i] = L.output_forces.max() if L.output_forces.size else 0.0
        bearing[i] = L.bearing_force
        n_ring_loaded[i] = int(np.sum(L.ring_forces > 0))
        phi_rel = np.angle(pins / np.exp(1j * a))
        kap = contact_curvature(params, phi_rel)
        p0, _ = hertz_line(L.ring_forces, params.disc_thickness, params.pin_radius, kap, e_star)
        p0_max[i] = p0.max()
    return {
        "alpha": alphas,
        "ring_pin_max": ring_max,
        "output_pin_max": out_max,
        "bearing": bearing,
        "contact_p0_max": p0_max,
        "n_ring_loaded": n_ring_loaded,
    }


def bearing_l10_hours(c_n: float, p_n: float, rpm_relative: float, exponent: float = 3.0) -> float:
    """Basic rating life L10 in hours (ISO 281 form): (C/P)^p * 1e6 / (60 n).

    exponent = 3 for ball bearings, 10/3 for roller/needle bearings.
    """
    if c_n <= 0 or p_n <= 0 or rpm_relative <= 0:
        return float("nan")
    return (c_n / p_n) ** exponent * 1e6 / (60.0 * rpm_relative)


def eccentric_bearing_rpm(params: DesignParams) -> float:
    """Speed of the eccentric bearing's inner race relative to its outer race.

    Inner race turns with the input; outer race turns with the disc at
    -input/(N-1). Relative speed = input * N / (N - 1).
    """
    return params.input_rpm * params.n_pins / params.n_lobes


def disc_mass_kg(params: DesignParams) -> float:
    from .geometry import disc_dimensions

    dims = disc_dimensions(params, disc_profile(params, n_points=4000))
    rho = get_material(params.disc_material).density_kg_m3
    return dims["net_area_mm2"] * params.disc_thickness * 1e-9 * rho


def summarize_loads(params: DesignParams, n_alpha: int = 720) -> dict:
    cyc = load_cycle(params, n_alpha)
    bmag = np.abs(cyc["bearing"])
    out = {
        "output_torque_nm": params.output_torque_nm,
        "disc_torque_nm": disc_torque_nmm(params) / 1000.0,
        "input_torque_nm": input_torque_nm(params),
        "ring_pin_force_max_n": float(cyc["ring_pin_max"].max()),
        "ring_pins_loaded_min": int(cyc["n_ring_loaded"].min()),
        "ring_pins_loaded_max": int(cyc["n_ring_loaded"].max()),
        "output_pin_force_max_n": float(cyc["output_pin_max"].max()),
        "eccentric_bearing_force_max_n": float(bmag.max()),
        "eccentric_bearing_force_mean_n": float(bmag.mean()),
        "contact_stress_max_mpa": float(cyc["contact_p0_max"].max()),
        "effective_modulus_mpa": effective_modulus(params),
        "closed_form": closed_form_peaks(params),
    }
    # With evenly phased discs the eccentric bearing forces on the input shaft
    # cancel radially in the ideal model but form a couple: (force per disc) x
    # (axial distance between disc mid-planes). That couple loads the input
    # shaft's support bearings; see docs/cycloidal-design.md.
    if params.eccentric_bearing_c_n > 0 and params.input_rpm > 0:
        out["eccentric_bearing_rpm"] = eccentric_bearing_rpm(params)
        out["eccentric_bearing_l10_h_ball"] = bearing_l10_hours(
            params.eccentric_bearing_c_n, out["eccentric_bearing_force_max_n"], out["eccentric_bearing_rpm"], 3.0
        )
        out["eccentric_bearing_l10_h_roller"] = bearing_l10_hours(
            params.eccentric_bearing_c_n, out["eccentric_bearing_force_max_n"], out["eccentric_bearing_rpm"], 10 / 3
        )
    out["disc_mass_kg"] = disc_mass_kg(params)
    out["_cycle"] = cyc
    return out
