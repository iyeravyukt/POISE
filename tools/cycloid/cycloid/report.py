"""Markdown + JSON design report."""

from __future__ import annotations

import json
import math
from datetime import date
from pathlib import Path

from . import geometry as geo
from .checks import Check, worst_status
from .export import disc_phase_degrees
from .params import DesignParams

DISCLAIMER = (
    "These are **design estimates** from an idealised model (rigid parts, zero clearance, perfect load "
    "sharing, no friction). They are not test results. Real peak forces are higher because clearances put "
    "the load on fewer pins. Confirm with FEA and with measurements on the test stand."
)


def _row(*cells) -> str:
    return "| " + " | ".join(str(c) for c in cells) + " |"


def build_report(
    p: DesignParams,
    dims: dict,
    summary: dict | None,
    checks: list[Check],
    files: dict,
    plots: list[Path],
    backlash: dict | None,
) -> str:
    lines = [
        f"# Cycloidal stage report: {p.name}",
        "",
        f"Generated {date.today().isoformat()} by `tools/cycloid` (POISE). Overall: **{worst_status(checks)}**.",
        "",
        f"> {DISCLAIMER}",
        "",
    ]

    lines += ["## Inputs", "", _row("Parameter", "Value"), _row("---", "---")]
    for k, v in p.to_dict().items():
        if k in ("n_points_check",):
            continue
        lines.append(_row(f"`{k}`", v))
    lines.append("")

    lines += [
        "## Derived geometry",
        "",
        _row("Quantity", "Value"),
        _row("---", "---"),
        _row("Ring pins N / disc lobes", f"{p.n_pins} / {p.n_lobes}"),
        _row("Reduction (housing fixed)", f"{p.ratio}:1, output turns opposite to input"),
        _row("K1 = eN/R", f"{p.k1:.4f}"),
        _row("Disc outer diameter", f"{2 * dims['outer_radius']:.3f} mm"),
        _row("Disc root diameter", f"{2 * dims['root_radius']:.3f} mm"),
        _row("Ring pin circle diameter", f"{2 * p.pin_circle_radius:.3f} mm"),
        _row("Housing envelope (pin circle + pin)", f"{2 * (p.pin_circle_radius + p.pin_radius):.3f} mm min"),
    ]
    if p.has_output_pins:
        lines += [
            _row("Output hole diameter", f"{2 * p.output_hole_radius:.3f} mm"),
            _row("Output pin circle diameter", f"{2 * p.output_pin_circle_radius:.3f} mm"),
        ]
    lines.append(
        _row(
            "Disc profile phase vs holes",
            ", ".join(f"disc {i + 1}: {d:.4f} deg" for i, d in enumerate(disc_phase_degrees(p))),
        )
    )
    if p.n_discs == 2:
        lines.append(
            _row(
                "Disc 2 = disc 1 flipped 180 deg?",
                "yes: make two of the same part, mount the second turned 180 deg"
                if geo.discs_identical_flipped(p)
                else "no: disc 2 is a different part (use disc2.dxf)",
            )
        )
    lines.append(_row("Net disc face area", f"{dims['net_area_mm2']:.1f} mm^2"))
    if summary:
        lines.append(_row(f"Disc mass ({p.disc_material}, estimate)", f"{summary['disc_mass_kg'] * 1000:.1f} g each"))
    if backlash is not None:
        if p.pin_radius_mod or p.pin_circle_mod:
            lines.append(
                _row(
                    "Geometric backlash from profile modification",
                    f"{backlash['total_arcmin']:.2f} arcmin total (profile only; real backlash is larger)",
                )
            )
        else:
            lines.append(
                _row(
                    "Geometric backlash from profile modification",
                    "0 (no modification: zero clearance, will bind if parts are not perfect)",
                )
            )
    lines.append("")

    if summary and p.output_torque_nm > 0:
        cf = summary["closed_form"]
        lines += [
            "## Load estimates",
            "",
            _row("Quantity", "Value", "Note"),
            _row("---", "---", "---"),
            _row("Output torque (gearbox)", f"{summary['output_torque_nm']:.3f} N*m", "your input"),
            _row(
                "Torque on most loaded disc",
                f"{summary['disc_torque_nm']:.3f} N*m",
                f"load share {p.disc_load_share:.3f}",
            ),
            _row("Input torque needed", f"{summary['input_torque_nm']:.4f} N*m", f"efficiency {p.efficiency}"),
            _row(
                "Peak ring pin force",
                f"{summary['ring_pin_force_max_n']:.1f} N",
                f"closed form {cf['ring_pin_max_n']:.1f} N; {summary['ring_pins_loaded_min']}-"
                f"{summary['ring_pins_loaded_max']} pins share load",
            ),
        ]
        if p.has_output_pins:
            lines.append(
                _row(
                    "Peak output pin force",
                    f"{summary['output_pin_force_max_n']:.1f} N",
                    f"closed form {cf['output_pin_max_n']:.1f} N",
                )
            )
        lines += [
            _row(
                "Eccentric bearing radial load",
                f"{summary['eccentric_bearing_force_max_n']:.1f} N peak, "
                f"{summary['eccentric_bearing_force_mean_n']:.1f} N mean",
                "per disc",
            ),
            _row(
                "Peak Hertz contact stress",
                f"{summary['contact_stress_max_mpa']:.0f} MPa",
                f"E* = {summary['effective_modulus_mpa']:.0f} MPa",
            ),
        ]
        if "eccentric_bearing_l10_h_ball" in summary:
            lines.append(
                _row(
                    "Eccentric bearing L10",
                    f"{summary['eccentric_bearing_l10_h_ball']:,.0f} h (ball), "
                    f"{summary['eccentric_bearing_l10_h_roller']:,.0f} h (roller)",
                    f"{summary['eccentric_bearing_rpm']:.0f} rpm relative, peak load held constant",
                )
            )
        if p.n_discs >= 2:
            lines.append(
                _row(
                    "Input shaft support bearings",
                    "radial forces cancel (ideal), couple = bearing load x disc spacing",
                    "size the input shaft bearings for this couple",
                )
            )
        if p.output_radial_load_n > 0:
            lines.append(
                _row(
                    "External radial load on output",
                    f"{p.output_radial_load_n:.1f} N",
                    "your input (e.g. belt pull); add to output bearing selection with its moment arm",
                )
            )
        lines.append("")

    lines += ["## Checks", "", _row("Check", "Status", "Value", "Detail"), _row("---", "---", "---", "---")]
    for c in checks:
        lines.append(_row(c.name, f"**{c.status}**", c.value, c.detail))
    lines.append("")

    if files:
        lines += ["## Files", ""]
        for f in files.values():
            extra = ""
            if "spline_error_mm" in f:
                extra = f" ({f['points']} points, spline within {f['spline_error_mm'] * 1000:.2f} um of the true curve)"
            lines.append(f"- `{Path(f['path']).name}`{extra}")
        lines.append("")
    if plots:
        lines += ["## Plots", ""]
        for pth in plots:
            lines.append(f"![{pth.stem}]({pth.name})")
        lines.append("")
    lines += [
        "See `docs/cycloidal-design.md` for the equations and sources, and "
        "`docs/cycloid-cad-import.md` for getting the files into SolidWorks (or Fusion).",
        "",
    ]
    return "\n".join(lines)


def _jsonable(x):
    import numpy as np

    if isinstance(x, dict):
        return {k: _jsonable(v) for k, v in x.items() if not k.startswith("_")}
    if isinstance(x, (list, tuple)):
        return [_jsonable(v) for v in x]
    if isinstance(x, (np.floating, np.integer)):
        return x.item()
    if isinstance(x, float) and math.isnan(x):
        return None
    return x


def write_json(
    path: Path, p: DesignParams, dims: dict, summary: dict | None, checks: list[Check], backlash: dict | None
) -> None:
    data = {
        "inputs": p.to_dict(),
        "derived": {
            "n_pins": p.n_pins,
            "n_lobes": p.n_lobes,
            "k1": p.k1,
            "output_hole_radius": p.output_hole_radius if p.has_output_pins else None,
            "disc_phase_deg": disc_phase_degrees(p),
            **dims,
        },
        "loads": summary,
        "backlash": backlash,
        "checks": [c.__dict__ for c in checks],
        "overall": worst_status(checks),
        "note": DISCLAIMER,
    }
    path.write_text(json.dumps(_jsonable(data), indent=2))


__all__ = ["build_report", "geo", "write_json"]
