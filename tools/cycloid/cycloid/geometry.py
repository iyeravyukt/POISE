"""Cycloidal disc geometry.

Conventions
-----------
* Points are complex numbers ``x + 1j*y`` in millimetres.
* Housing frame: origin on the input axis. Ring pin ``k`` sits at
  ``R * exp(1j * 2*pi*k/N)``.
* Crank angle ``alpha``: the disc centre is at ``e * exp(1j*alpha)``.
* The disc turns by ``beta = -alpha / (N - 1)`` (opposite to the input).
* Disc frame: origin at the disc centre, rotated with the disc.

The disc profile is built in two steps, which is the textbook construction
(Litvin & Fuentes 2004; Shin & Kwon 2006):

1. The path of a ring-pin *centre* seen from the disc is a trochoid
   ``z(t) = R exp(-i t) - e exp(-i N t)``.
2. The disc edge is that path offset inward by the pin radius ``r_p``.

This is the same curve as the widely used closed form
``x = R cos t - r_p cos(t + psi) - e cos(N t)``,
``y = -R sin t + r_p sin(t + psi) + e sin(N t)``,
``psi = atan(sin((1-N) t) / (R/(e N) - cos((1-N) t)))``,
which :func:`closed_form_profile` implements so the tests can compare the two.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .params import DesignParams


# ---------------------------------------------------------------------------
# Trochoid (path of the pin centre in the disc frame) and its derivatives
# ---------------------------------------------------------------------------
def trochoid(t: np.ndarray, R: float, e: float, N: int):
    """Return z, dz/dt, d2z/dt2 of the pin-centre path in the disc frame."""
    a = np.exp(-1j * t)
    b = np.exp(-1j * N * t)
    z = R * a - e * b
    dz = -1j * R * a + 1j * N * e * b
    ddz = -R * a + N * N * e * b
    return z, dz, ddz


def convex_curvature(dz: np.ndarray, ddz: np.ndarray) -> np.ndarray:
    """Signed curvature, positive where the curve bulges outward (convex).

    The trochoid is traversed clockwise as t grows, so the usual
    counter-clockwise-positive curvature is negated.
    """
    return -np.imag(np.conj(dz) * ddz) / np.abs(dz) ** 3


@dataclass
class Profile:
    t: np.ndarray
    points: np.ndarray  # complex, disc frame, no repeated end point
    trochoid: np.ndarray
    normal_out: np.ndarray  # outward unit normal of the trochoid
    kappa_trochoid: np.ndarray  # convex-positive curvature of the trochoid
    rp: float

    @property
    def offset_factor(self) -> np.ndarray:
        """1 - r_p * kappa. Must stay > 0 everywhere, otherwise the inward
        offset folds over itself (undercut / cusp)."""
        return 1.0 - self.rp * self.kappa_trochoid

    @property
    def kappa_profile(self) -> np.ndarray:
        """Convex-positive curvature of the actual disc edge."""
        return self.kappa_trochoid / self.offset_factor

    @property
    def xy(self) -> np.ndarray:
        return np.column_stack([self.points.real, self.points.imag])


def disc_profile(params: DesignParams, n_points: int | None = None, phase: float = 0.0) -> Profile:
    """Disc edge in the disc frame, sampled at ``n_points`` evenly spaced t.

    ``phase`` rotates the profile about the disc centre (used for the second
    and later discs, see :func:`disc_phase`).
    """
    n = n_points or params.n_points_check
    R, rp, e, N = params.profile_R, params.profile_rp, params.eccentricity, params.n_pins
    t = np.linspace(0.0, 2 * math.pi, n, endpoint=False)
    z, dz, ddz = trochoid(t, R, e, N)
    n_out = 1j * dz / np.abs(dz)
    kappa = convex_curvature(dz, ddz)
    pts = z - rp * n_out
    rot = np.exp(1j * phase)
    return Profile(t=t, points=pts * rot, trochoid=z * rot, normal_out=n_out * rot, kappa_trochoid=kappa, rp=rp)


def closed_form_profile(params: DesignParams, t: np.ndarray) -> np.ndarray:
    """The common closed-form cycloid equations, for cross-checking."""
    R, rp, e, N = params.profile_R, params.profile_rp, params.eccentricity, params.n_pins
    psi = np.arctan2(np.sin((1 - N) * t), R / (e * N) - np.cos((1 - N) * t))
    x = R * np.cos(t) - rp * np.cos(t + psi) - e * np.cos(N * t)
    y = -R * np.sin(t) + rp * np.sin(t + psi) + e * np.sin(N * t)
    return x + 1j * y


def disc_phase(params: DesignParams, disc_index: int) -> float:
    """Rotation of disc ``m``'s profile relative to its output holes.

    All discs turn together (they share the output pins) but each sits on an
    eccentric that is ``2*pi*m/n`` further round. For its lobes to mesh, the
    profile must be turned by ``-(2*pi*m/n)/(N-1)`` relative to the holes.
    For two discs that is half a lobe.
    """
    if disc_index == 0:
        return 0.0
    lobe = 2 * math.pi / params.n_lobes
    raw = -(2 * math.pi * disc_index / params.n_discs) / params.n_lobes
    return float(np.mod(raw, lobe))


def discs_identical_flipped(params: DesignParams) -> bool:
    """True when disc 2 is just disc 1 turned 180 degrees (one part to make).

    Turning disc 1 by 180 degrees shifts its lobes by (N-1)/2 lobe pitches,
    which is the half-lobe offset disc 2 needs when N - 1 is odd, and maps
    the output holes onto themselves when their count is even.
    """
    if params.n_discs != 2 or params.n_lobes % 2 == 0:
        return False
    return (not params.has_output_pins) or params.n_output_pins % 2 == 0


def ring_pin_centres(params: DesignParams) -> np.ndarray:
    k = np.arange(params.n_pins)
    return params.pin_circle_radius * np.exp(1j * 2 * math.pi * k / params.n_pins)


def output_hole_centres(params: DesignParams) -> np.ndarray:
    """Output hole centres in the disc frame (also the output pin positions on
    the carrier, in the carrier frame)."""
    j = np.arange(params.n_output_pins)
    return params.output_pin_circle_radius * np.exp(1j * 2 * math.pi * j / params.n_output_pins)


def disc_pose(params: DesignParams, alpha: float, disc_index: int = 0):
    """Return (centre, rotation) of disc ``disc_index`` at crank angle ``alpha``."""
    a = alpha + 2 * math.pi * disc_index / params.n_discs
    centre = params.eccentricity * np.exp(1j * a)
    beta = -alpha / params.n_lobes
    return centre, beta


def to_housing(points: np.ndarray, centre: complex, beta: float) -> np.ndarray:
    return centre + points * np.exp(1j * beta)


# ---------------------------------------------------------------------------
# Distances and meshing
# ---------------------------------------------------------------------------
def _point_polygon_distance(p: np.ndarray, poly: np.ndarray) -> np.ndarray:
    """Distance from each point in ``p`` to the closed polygon ``poly``."""
    a = poly
    b = np.roll(poly, -1)
    ab = b - a
    ab2 = np.abs(ab) ** 2
    ap = p[:, None] - a[None, :]
    s = np.clip(np.real(ap * np.conj(ab)[None, :]) / ab2[None, :], 0.0, 1.0)
    proj = a[None, :] + s * ab[None, :]
    return np.min(np.abs(p[:, None] - proj), axis=1)


def _inside(p: np.ndarray, poly: np.ndarray) -> np.ndarray:
    """Even-odd point-in-polygon test."""
    x, y = p.real[:, None], p.imag[:, None]
    xa, ya = poly.real[None, :], poly.imag[None, :]
    xb, yb = np.roll(poly.real, -1)[None, :], np.roll(poly.imag, -1)[None, :]
    cond = (ya > y) != (yb > y)
    with np.errstate(divide="ignore", invalid="ignore"):
        xint = xa + (y - ya) * (xb - xa) / (yb - ya)
    hits = cond & (x < xint)
    return (np.sum(hits, axis=1) % 2) == 1


def pin_gaps(
    params: DesignParams, alpha: float, disc_index: int = 0, profile: Profile | None = None, extra_rotation: float = 0.0
) -> np.ndarray:
    """Clearance between each ring pin surface and the disc edge (mm).

    Negative means the pin cuts into the disc (interference). ``extra_rotation``
    turns the disc about its own centre on top of its normal pose, which is how
    backlash is measured.
    """
    prof = profile or disc_profile(params, phase=disc_phase(params, disc_index))
    centre, beta = disc_pose(params, alpha, disc_index)
    poly = to_housing(prof.points, centre, beta + extra_rotation)
    pins = ring_pin_centres(params)
    d = _point_polygon_distance(pins, poly)
    inside = _inside(pins, poly)
    d = np.where(inside, -d, d)
    return d - params.pin_radius


def mesh_sweep(params: DesignParams, n_alpha: int = 24, n_points: int = 6000):
    """Min and max pin clearance for every disc across one pin pitch of crank
    angle. Returns a dict with arrays ``alpha``, ``min_gap[disc, alpha]`` and
    ``max_gap[disc, alpha]``."""
    alphas = np.linspace(0, 2 * math.pi / params.n_pins, n_alpha, endpoint=False)
    mins = np.zeros((params.n_discs, n_alpha))
    maxs = np.zeros((params.n_discs, n_alpha))
    for m in range(params.n_discs):
        prof = disc_profile(params, n_points=n_points, phase=disc_phase(params, m))
        for i, a in enumerate(alphas):
            g = pin_gaps(params, a, m, prof)
            mins[m, i] = g.min()
            maxs[m, i] = g.max()
    return {"alpha": alphas, "min_gap": mins, "max_gap": maxs}


def backlash_estimate(params: DesignParams, n_points: int = 6000) -> dict:
    """Geometric backlash from profile modification only.

    Holds the crank still and turns the disc each way until it first touches a
    pin. Ignores output-pin clearance, bearing play and elastic deflection, so
    real backlash will be larger.
    """
    prof = disc_profile(params, n_points=n_points)
    if pin_gaps(params, 0.0, 0, prof).min() < 0:
        return {"cw_rad": 0.0, "ccw_rad": 0.0, "total_arcmin": 0.0, "interference": True}

    def free_angle(sign: float) -> float:
        lo, hi = 0.0, 0.05
        while pin_gaps(params, 0.0, 0, prof, sign * hi).min() > 0 and hi < 1.0:
            hi *= 2
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            if pin_gaps(params, 0.0, 0, prof, sign * mid).min() > 0:
                lo = mid
            else:
                hi = mid
        return lo

    cw = free_angle(-1.0)
    ccw = free_angle(1.0)
    return {"cw_rad": cw, "ccw_rad": ccw, "total_arcmin": math.degrees(cw + ccw) * 60, "interference": False}


# ---------------------------------------------------------------------------
# Summary geometry
# ---------------------------------------------------------------------------
def polygon_area(points: np.ndarray) -> float:
    x, y = points.real, points.imag
    return 0.5 * abs(float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))))


def disc_dimensions(params: DesignParams, profile: Profile | None = None) -> dict:
    prof = profile or disc_profile(params)
    r = np.abs(prof.points)
    area = polygon_area(prof.points)
    holes = 0.0
    if params.has_output_pins:
        holes += params.n_output_pins * math.pi * params.output_hole_radius**2
    if params.bore_radius > 0:
        holes += math.pi * params.bore_radius**2
    return {
        "outer_radius": float(r.max()),
        "root_radius": float(r.min()),
        "outer_radius_theory": params.profile_R + params.eccentricity - params.profile_rp,
        "root_radius_theory": params.profile_R - params.eccentricity - params.profile_rp,
        "profile_area_mm2": area,
        "net_area_mm2": area - holes,
    }


def spline_fit_error(points: np.ndarray, reference: np.ndarray) -> float:
    """Max distance from a periodic cubic spline through ``points`` to the dense
    ``reference`` curve. Approximates what CAD does with fitted splines."""
    from scipy.interpolate import CubicSpline

    pts = np.append(points, points[0])
    seg = np.abs(np.diff(pts))
    s = np.concatenate([[0.0], np.cumsum(seg)])
    cs_x = CubicSpline(s, pts.real, bc_type="periodic")
    cs_y = CubicSpline(s, pts.imag, bc_type="periodic")
    ss = np.linspace(0, s[-1], 20 * len(points), endpoint=False)
    fitted = cs_x(ss) + 1j * cs_y(ss)
    # distance from each fitted sample to the reference polyline (chunked)
    return float(_nearest_on_dense(fitted, reference).max())


def _nearest_on_dense(p: np.ndarray, ref: np.ndarray, chunk: int = 256) -> np.ndarray:
    """Distance from each point to the closed polyline ``ref``.

    Finds the nearest vertex, then projects onto the two adjacent segments, so
    it is accurate when ``ref`` is dense. Works in chunks to bound memory.
    """
    if len(p) > chunk:
        return np.concatenate([_nearest_on_dense(p[i : i + chunk], ref, chunk) for i in range(0, len(p), chunk)])
    idx = np.argmin(np.abs(p[:, None] - ref[None, :]), axis=1)
    best = np.full(len(p), np.inf)
    for off in (-1, 0):
        a = ref[(idx + off) % len(ref)]
        b = ref[(idx + off + 1) % len(ref)]
        ab = b - a
        s = np.clip(np.real((p - a) * np.conj(ab)) / np.abs(ab) ** 2, 0, 1)
        best = np.minimum(best, np.abs(p - (a + s * ab)))
    return best


def export_profile(params: DesignParams, phase: float = 0.0) -> tuple[Profile, float]:
    """Profile sampled for export, plus its spline deviation (mm).

    If ``params.export_points`` is 0, doubles the count from 24 points per lobe
    until the deviation is below ``params.export_tolerance`` (capped at 256 per
    lobe).
    """
    dense = disc_profile(params, n_points=max(params.n_points_check, 200 * params.n_lobes), phase=phase)
    if params.export_points:
        prof = disc_profile(params, n_points=params.export_points, phase=phase)
        return prof, spline_fit_error(prof.points, dense.points)
    per_lobe = 24
    while True:
        prof = disc_profile(params, n_points=per_lobe * params.n_lobes, phase=phase)
        err = spline_fit_error(prof.points, dense.points)
        if err <= params.export_tolerance or per_lobe >= 256:
            return prof, err
        per_lobe *= 2
