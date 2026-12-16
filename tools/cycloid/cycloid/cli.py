"""Command line interface.

Examples::

    python -m cycloid design examples/j1_shoulder_15to1.toml --out out/example
    python -m cycloid design examples/j1_shoulder_15to1.toml --set eccentricity=1.2 --set ratio=20
    python -m cycloid sweep examples/j1_shoulder_15to1.toml --e 0.8:2.4:0.1 --rp 2:6:0.25 --out out/sweep
"""

from __future__ import annotations

import argparse
import csv
import dataclasses
import math
import sys
from pathlib import Path

import numpy as np

from . import checks as chk
from . import geometry as geo
from . import loads as ld
from .params import DesignParams, from_dict, load_toml


def _coerce(field: dataclasses.Field, text: str):
    if text.lower() in ("none", "null"):
        return None
    typ = str(field.type)
    if "int" in typ and "float" not in typ:
        return int(text)
    if "float" in typ:
        return float(text)
    return text


def apply_overrides(p: DesignParams, sets: list[str]) -> DesignParams:
    fields = {f.name: f for f in dataclasses.fields(DesignParams)}
    data = p.to_dict()
    for s in sets or []:
        if "=" not in s:
            raise SystemExit(f"--set expects key=value, got '{s}'")
        k, v = s.split("=", 1)
        if k not in fields:
            raise SystemExit(f"Unknown parameter '{k}'")
        data[k] = _coerce(fields[k], v)
    return from_dict(data)


def run_design(p: DesignParams, out: Path, mode: str = "spline", make_plots: bool = True, fmt: str = "svg") -> dict:
    from . import export, plots, report

    out.mkdir(parents=True, exist_ok=True)
    prof = geo.disc_profile(p)
    dims = geo.disc_dimensions(p, prof)
    summary = ld.summarize_loads(p) if p.output_torque_nm > 0 else None
    if summary is None:
        summary_for_mass = {"disc_mass_kg": ld.disc_mass_kg(p)}
    checks = chk.run_checks(p, summary)
    files = {}
    backlash = None
    if p.k1 < 1 and prof.offset_factor.min() > 0:
        files = export.export_all(p, out, mode)
        backlash = geo.backlash_estimate(p)
    plot_paths = plots.plot_all(p, out, summary or {}, fmt) if make_plots and p.k1 < 1 else []
    md = report.build_report(p, dims, summary or summary_for_mass, checks, files, plot_paths, backlash)
    (out / "report.md").write_text(md)
    report.write_json(out / "summary.json", p, dims, summary, checks, backlash)
    return {"checks": checks, "summary": summary, "dims": dims, "files": files, "out": out}


def _range(spec: str) -> np.ndarray:
    a, b, step = (float(x) for x in spec.split(":"))
    return np.round(np.arange(a, b + step / 2, step), 6)


def run_sweep(p: DesignParams, e_values: np.ndarray, rp_values: np.ndarray, out: Path) -> Path:
    """Grid over eccentricity and pin radius with fast closed-form checks."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from .plots import TEXT2  # noqa: F401  (applies rc style)

    out.mkdir(parents=True, exist_ok=True)
    rows = []
    grid = np.full((len(rp_values), len(e_values)), np.nan)
    for i, rp in enumerate(rp_values):
        for j, e in enumerate(e_values):
            q = dataclasses.replace(p, eccentricity=float(e), pin_radius=float(rp))
            k1 = q.k1
            row = {
                "eccentricity": e,
                "pin_radius": rp,
                "k1": k1,
                "valid": False,
                "undercut_margin": math.nan,
                "pin_gap": 2 * q.pin_circle_radius * math.sin(math.pi / q.n_pins) - 2 * rp,
                "ring_pin_max_n": math.nan,
                "contact_max_mpa": math.nan,
            }
            if k1 < 1:
                prof = geo.disc_profile(q, n_points=200 * q.n_lobes)
                margin = float(prof.offset_factor.min())
                row["undercut_margin"] = margin
                row["valid"] = margin > 0 and row["pin_gap"] > 0
                if q.output_torque_nm > 0 and row["valid"]:
                    c = ld.contact_stress_curve(q, n=361)
                    row["ring_pin_max_n"] = float(c["force"].max())
                    row["contact_max_mpa"] = float(c["p0"].max())
                    grid[i, j] = row["contact_max_mpa"]
            rows.append(row)
    csv_path = out / "sweep.csv"
    with open(csv_path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    if np.isfinite(grid).any():
        fig, ax = plt.subplots(figsize=(8, 5))
        de = (e_values[1] - e_values[0]) if len(e_values) > 1 else 0.1
        dr = (rp_values[1] - rp_values[0]) if len(rp_values) > 1 else 0.1
        im = ax.imshow(
            grid,
            origin="lower",
            aspect="auto",
            cmap="Blues",
            extent=[e_values[0] - de / 2, e_values[-1] + de / 2, rp_values[0] - dr / 2, rp_values[-1] + dr / 2],
        )
        fig.colorbar(im, ax=ax, label="Peak Hertz contact stress (MPa)")
        ax.grid(False)
        ax.set_xlabel("Eccentricity e (mm)")
        ax.set_ylabel("Ring pin radius r_p (mm)")
        ax.set_title(
            f"{p.name}: R = {p.pin_circle_radius} mm, {p.ratio}:1. Blank = invalid (undercut, K1>=1, pins overlap)"
        )
        fig.savefig(out / "sweep_contact_stress.svg")
        plt.close(fig)
    return csv_path


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="cycloid", description="Cycloidal disc design tool (POISE)")
    sub = ap.add_subparsers(dest="cmd", required=True)

    d = sub.add_parser("design", help="Generate profile, DXF/CSV, plots and a report for one design")
    d.add_argument("config", type=Path, help="TOML file with design parameters")
    d.add_argument("--out", type=Path, default=None, help="Output folder (default out/<name>)")
    d.add_argument("--set", action="append", default=[], metavar="KEY=VALUE", help="Override a parameter")
    d.add_argument("--polyline", action="store_true", help="Write the DXF profile as a polyline instead of a spline")
    d.add_argument("--no-plots", action="store_true")
    d.add_argument("--format", choices=["svg", "png"], default="svg", help="Plot file format (default svg)")

    s = sub.add_parser("sweep", help="Grid search over eccentricity and pin radius")
    s.add_argument("config", type=Path)
    s.add_argument("--e", required=True, help="start:stop:step for eccentricity (mm)")
    s.add_argument("--rp", required=True, help="start:stop:step for ring pin radius (mm)")
    s.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    s.add_argument("--out", type=Path, default=None)

    args = ap.parse_args(argv)
    p = apply_overrides(load_toml(args.config), args.set)

    if args.cmd == "design":
        out = args.out or Path("out") / p.name
        res = run_design(p, out, "polyline" if args.polyline else "spline", not args.no_plots, args.format)
        width = max(len(c.name) for c in res["checks"])
        for c in res["checks"]:
            print(f"{c.status:4}  {c.name:<{width}}  {c.value}")
        print(f"\nOverall: {chk.worst_status(res['checks'])}. Report: {out / 'report.md'}")
        return 1 if chk.worst_status(res["checks"]) == chk.FAIL else 0

    out = args.out or Path("out") / f"{p.name}_sweep"
    path = run_sweep(p, _range(args.e), _range(args.rp), out)
    print(f"Wrote {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
