"""Plots for the design report (static PNGs, light background)."""

from __future__ import annotations

import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from . import geometry as geo
from . import loads as ld
from .params import DesignParams

BLUE, ORANGE, AQUA, RED = "#257de0", "#f47230", "#00b894", "#ec4647"
TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"

plt.rcParams.update(
    {
        "font.size": 10,
        "axes.edgecolor": TEXT2,
        "axes.labelcolor": TEXT,
        "axes.titlecolor": TEXT,
        "axes.titleweight": "bold",
        "axes.titlesize": 11,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.grid": True,
        "axes.axisbelow": True,
        "grid.color": GRID,
        "grid.linewidth": 0.8,
        "xtick.color": TEXT2,
        "ytick.color": TEXT2,
        "lines.linewidth": 2,
        "figure.dpi": 110,
        "svg.fonttype": "none",
        "savefig.dpi": 160,
        "savefig.bbox": "tight",
    }
)


def _circle(ax, c: complex, r: float, **kw):
    t = np.linspace(0, 2 * math.pi, 120)
    z = c + r * np.exp(1j * t)
    ax.plot(z.real, z.imag, **kw)


def plot_layout(p: DesignParams, path: Path, alpha: float = 0.0) -> None:
    """Assembled view at one crank angle: ring pins, every disc, output pins."""
    fig, ax = plt.subplots(figsize=(7, 7))
    colours = [BLUE, ORANGE, AQUA]
    for m in range(p.n_discs):
        prof = geo.disc_profile(p, n_points=3000, phase=geo.disc_phase(p, m))
        centre, beta = geo.disc_pose(p, alpha, m)
        z = geo.to_housing(prof.points, centre, beta)
        col = colours[m % len(colours)]
        ax.plot(
            np.append(z.real, z.real[0]),
            np.append(z.imag, z.imag[0]),
            color=col,
            lw=1.6,
            label=f"Disc {m + 1}" + (f" (phase {math.degrees(geo.disc_phase(p, m)):.2f} deg)" if m else ""),
        )
        if p.has_output_pins:
            for c in geo.output_hole_centres(p):
                _circle(ax, centre + c * np.exp(1j * beta), p.output_hole_radius, color=col, lw=1)
        if p.bore_radius > 0:
            _circle(ax, centre, p.bore_radius, color=col, lw=1, ls="--")
    for c in geo.ring_pin_centres(p):
        _circle(ax, c, p.pin_radius, color=TEXT, lw=1.2)
    if p.has_output_pins:
        beta = -alpha / p.n_lobes
        for c in geo.output_hole_centres(p) * np.exp(1j * beta):
            _circle(ax, c, p.output_pin_radius, color=TEXT2, lw=1.2)
    _circle(ax, 0, p.pin_circle_radius, color=TEXT2, lw=0.8, ls=":")
    ax.plot([0], [0], "+", color=TEXT, ms=10)
    ax.set_aspect("equal")
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    ax.set_title(
        f"{p.name}: {p.ratio}:1, N={p.n_pins} pins, e={p.eccentricity} mm, crank {math.degrees(alpha):.0f} deg"
    )
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.09), ncol=3, frameon=False)
    fig.savefig(path)
    plt.close(fig)


def plot_ring_forces(p: DesignParams, path: Path) -> None:
    L = ld.disc_loads(p, 0.0)
    pins = geo.ring_pin_centres(p)
    phi = np.degrees(np.mod(np.angle(pins), 2 * math.pi))
    curve = ld.contact_stress_curve(p)
    fig, ax = plt.subplots(figsize=(7.5, 4))
    ax.bar(phi, L.ring_forces, width=0.55 * 360 / p.n_pins, color=BLUE, label="Each pin (crank at 0 deg)")
    ax.plot(np.degrees(curve["phi"]), curve["force"], color=ORANGE, label="Continuous approximation")
    ax.set_xlim(0, 360)
    ax.set_xlabel("Pin position from eccentricity direction (deg)")
    ax.set_ylabel("Pin force on one disc (N)")
    ax.set_title(f"Ring pin forces at {p.output_torque_nm:g} N*m output, ideal load sharing")
    ax.legend(frameon=False)
    fig.savefig(path)
    plt.close(fig)


def plot_curvature(p: DesignParams, path: Path) -> None:
    prof = geo.disc_profile(p, n_points=40 * 200)
    lobe = 2 * math.pi / p.n_lobes
    sel = prof.t < lobe
    tt = prof.t[sel] / lobe * 360  # one lobe, 0..360 "lobe degrees"
    kp = prof.kappa_profile[sel]
    fig, ax = plt.subplots(figsize=(7.5, 4))
    ax.plot(tt, kp, color=BLUE, label="Disc edge curvature (convex +)")
    ax.axhline(0, color=TEXT2, lw=0.8)
    if p.tool_radius > 0:
        ax.axhline(-1 / p.tool_radius, color=RED, lw=1.2, ls="--", label=f"Cutter limit (r = {p.tool_radius} mm)")
    ax.set_xlabel("Position along one lobe (0 = valley, 180 = tip)")
    ax.set_ylabel("Curvature (1/mm)")
    margin = prof.offset_factor.min()
    ax.set_title(f"Edge curvature over one lobe; undercut margin 1 - r_p*kappa = {margin:.3f} (must be > 0)")
    ax.legend(frameon=False)
    fig.savefig(path)
    plt.close(fig)


def plot_contact_stress(p: DesignParams, path: Path) -> None:
    c = ld.contact_stress_curve(p)
    fig, ax = plt.subplots(figsize=(7.5, 4))
    ax.plot(np.degrees(c["phi"]), c["p0"], color=BLUE, label="Peak Hertz pressure")
    if p.allowable_contact_mpa > 0:
        ax.axhline(p.allowable_contact_mpa, color=RED, ls="--", lw=1.2, label="Allowable (your input)")
    ax.set_xlim(0, 180)
    ax.set_xlabel("Pin position from eccentricity direction (deg)")
    ax.set_ylabel("Contact pressure (MPa)")
    ax.set_title(
        f"Pin-to-disc contact stress, {p.disc_material} disc / {p.pin_material} pin, b = {p.disc_thickness} mm"
    )
    ax.legend(frameon=False)
    fig.savefig(path)
    plt.close(fig)


def plot_bearing(p: DesignParams, path: Path, cycle: dict) -> None:
    a = np.degrees(cycle["alpha"])
    fig, ax = plt.subplots(figsize=(7.5, 4))
    ax.plot(a, np.abs(cycle["bearing"]), color=BLUE, label="Eccentric bearing (per disc)")
    if p.has_output_pins:
        ax.plot(a, cycle["output_pin_max"], color=ORANGE, label="Most loaded output pin")
    ax.plot(a, cycle["ring_pin_max"], color=AQUA, label="Most loaded ring pin")
    ax.set_xlim(0, 360)
    ax.set_ylim(bottom=0)
    ax.set_xlabel("Crank (input) angle (deg)")
    ax.set_ylabel("Force (N)")
    ax.set_title("Peak forces over one input turn (ideal model)")
    ax.legend(frameon=False, loc="lower right")
    fig.savefig(path)
    plt.close(fig)


def plot_all(p: DesignParams, out_dir: Path, summary: dict, fmt: str = "svg") -> list[Path]:
    """Write every plot. SVG by default: text files that render on GitHub and
    stay out of Git LFS (the repo sends *.png to LFS)."""
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = [out_dir / f"layout.{fmt}", out_dir / f"curvature.{fmt}"]
    plot_layout(p, paths[0])
    plot_curvature(p, paths[1])
    if p.output_torque_nm > 0:
        extra = [
            out_dir / f"ring_pin_forces.{fmt}",
            out_dir / f"contact_stress.{fmt}",
            out_dir / f"forces_vs_crank.{fmt}",
        ]
        plot_ring_forces(p, extra[0])
        plot_contact_stress(p, extra[1])
        plot_bearing(p, extra[2], summary["_cycle"])
        paths += extra
    return paths
