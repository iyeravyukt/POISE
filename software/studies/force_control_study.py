"""Force-control design study for POISE (SIMULATION, ASSUMED PARAMETERS).

Runs the planar sweep scenario in poise.sim for three controllers and sweeps
controller gains, belt stiffness, gearbox backlash and load-cell rate.
Writes CSV, a markdown summary and SVG plots to studies/output/.

    cd software
    pip install -e '.[dev,sim]'
    python studies/force_control_study.py            # full study, ~3 min on 4 cores
    python studies/force_control_study.py --quick    # fewer points, for CI

Nothing here is a measurement. Rerun with measured parameters once the
test stand gives belt stiffness, gearbox stiffness, backlash and friction.
"""

from __future__ import annotations

import argparse
import csv
import math
import os
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

from poise.sim import (
    AdmittanceController,
    CartesianGains,
    ForcePIController,
    ImpedanceController,
    Scenario,
    assumed_parameters,
    run,
)
from poise.sim.params import ARCMIN

OUT = Path(__file__).resolve().parent / "output"
CONTROLLERS = {
    "force_pi": ForcePIController,
    "impedance": ImpedanceController,
    "admittance": AdmittanceController,
}
LABELS = {
    "force_pi": "Direct force PI",
    "impedance": "Impedance (no force feedback)",
    "admittance": "Admittance (position-based)",
}
COLORS = {"force_pi": "#257de0", "impedance": "#f47230", "admittance": "#00b894"}
BLUES = ["#84b9f3", "#338ced", "#1b64be", "#0e3d7e"]
TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"
SIM_NOTE = "SIMULATION with assumed parameters, not measured data"


def _params(belt_scale=1.0, backlash_arcmin=None, lc_rate=None, lc_filter=None):
    p = assumed_parameters().with_belt_scale(belt_scale)
    if lc_filter is not None:
        p = replace(p, sensors=replace(p.sensors, load_cell_filter_hz=lc_filter))
    if backlash_arcmin is not None:
        b = backlash_arcmin * ARCMIN
        p = replace(p, transmission=replace(p.transmission, gearbox_backlash=(b, b, b)))
    if lc_rate is not None:
        p = replace(p, sensors=replace(p.sensors, load_cell_rate=lc_rate))
    return p


def _job(spec: dict) -> dict:
    p = _params(
        spec.get("belt_scale", 1.0),
        spec.get("backlash_arcmin"),
        spec.get("lc_rate"),
        spec.get("lc_filter"),
    )
    kwargs = dict(spec.get("gains", {}))
    if "cart" in spec:
        kwargs["gains"] = CartesianGains(**spec["cart"])
    ctrl = CONTROLLERS[spec["controller"]](p, **kwargs)
    res = run(p, ctrl, Scenario())
    row = dict(spec)
    row["gains"] = ";".join(f"{k}={v}" for k, v in spec.get("gains", {}).items())
    if "cart" in spec:
        row["cart"] = ";".join(f"{k}={v}" for k, v in spec["cart"].items())
    row.update(res.metrics)
    if spec.get("keep_trace"):
        row["trace"] = res
    return row


def build_jobs(quick: bool) -> list[dict]:
    jobs = []
    for c in CONTROLLERS:
        jobs.append({"study": "baseline", "controller": c, "keep_trace": True})

    kps = [0, 2, 8, 20] if quick else [0, 0.5, 1, 2, 3, 4, 6, 8, 12, 20]
    kis = [15] if quick else [5, 15, 30]
    for ki in kis:
        for kp in kps:
            jobs.append({"study": "gain", "controller": "force_pi", "gains": {"kp": kp, "ki": ki}})
    for kz in [200, 800, 3200] if quick else [200, 400, 800, 1600, 3200, 6400]:
        jobs.append({"study": "gain", "controller": "impedance", "gains": {"kz": kz}})
    for b in [100, 400, 1600] if quick else [50, 100, 200, 400, 800, 1600, 3200]:
        jobs.append({"study": "gain", "controller": "admittance", "gains": {"damping": b}})

    scales = [0.1, 1, 10] if quick else [0.1, 0.2, 0.5, 1, 2, 5, 10]
    for s in scales:
        for c in CONTROLLERS:
            jobs.append({"study": "belt", "controller": c, "belt_scale": s})
        jobs.append(
            {
                "study": "belt_aggressive",
                "controller": "force_pi",
                "belt_scale": s,
                "gains": {"kp": 3, "ki": 30},
            }
        )

    for b in [0, 15] if quick else [0, 5, 15, 30]:
        for c in CONTROLLERS:
            jobs.append({"study": "backlash", "controller": c, "backlash_arcmin": b})

    for rate in [80, 320] if quick else [80, 320, 1000]:
        for gains in ({"kp": 1, "ki": 15}, {"kp": 3, "ki": 30}):
            jobs.append(
                {"study": "lc_rate", "controller": "force_pi", "lc_rate": rate, "gains": gains}
            )
    # Where the sweep-direction damping is measured: output encoders (through
    # the belts) or each driver's motor encoder.
    for belt in [1.0, 0.2]:
        for dx in [0, 30, 60] if quick else [0, 15, 30, 60, 90, 120]:
            cart = {"dx": dx, "motor_damping": (0.0, 0.0, 0.0)}
            jobs.append(
                {
                    "study": "damping_link",
                    "controller": "force_pi",
                    "belt_scale": belt,
                    "cart": cart,
                    "x": dx,
                }
            )
        for md in [0.5, 2] if quick else [0.25, 0.5, 1, 2, 4]:
            cart = {"dx": 0.0, "motor_damping": (md, md, md / 5)}
            jobs.append(
                {
                    "study": "damping_motor",
                    "controller": "force_pi",
                    "belt_scale": belt,
                    "cart": cart,
                    "x": md,
                }
            )
    for fc in [10, 40, 160] if quick else [10, 20, 40, 80, 160]:
        for gains in ({"kp": 1, "ki": 15}, {"kp": 3, "ki": 30}):
            jobs.append(
                {"study": "lc_filter", "controller": "force_pi", "lc_filter": fc, "gains": gains}
            )
    return jobs


# ---------------------------------------------------------------- plotting
def _style(ax, title, xlabel, ylabel):
    ax.set_title(title, loc="left", fontsize=11, color=TEXT)
    ax.set_xlabel(xlabel, color=TEXT2)
    ax.set_ylabel(ylabel, color=TEXT2)
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color("#bdbdbd")
    ax.tick_params(colors=TEXT2)


def _footer(fig):
    fig.text(0.01, 0.01, SIM_NOTE, fontsize=8, color=TEXT2, style="italic")


def _finite(v):
    return v if math.isfinite(v) else math.nan


def plot_baseline(rows, plt):
    fig, axes = plt.subplots(2, 1, figsize=(9, 6.5), sharex=True, height_ratios=[2.2, 1])
    for r in rows:
        tr = r["trace"]
        axes[0].plot(
            tr.t,
            tr.force_true,
            color=COLORS[r["controller"]],
            lw=1.6,
            label=f"{LABELS[r['controller']]}  (RMS {r['rms_error_n']:.2f} N)",
        )
    tr = rows[0]["trace"]
    axes[0].plot(tr.t, tr.force_ref, color=TEXT, lw=1.0, ls="--", label="Target")
    _style(
        axes[0],
        "Probe force during an 8 N sweep over a curved gel phantom",
        "",
        "Force along probe axis [N]",
    )
    axes[0].legend(frameon=False, fontsize=8, loc="lower right")
    slide = tr.phase == 3
    if slide.any():
        t0, t1 = tr.t[slide][0], tr.t[slide][-1]
        for ax in axes:
            ax.axvspan(t0, t1, color="#f3f3f3", zorder=0)
        axes[0].text(t0 + 0.05, 0.4, "slide at 20 mm/s", fontsize=8, color=TEXT2)
    axes[1].plot(tr.t, (tr.surface_z - tr.surface_z[0]) * 1000, color=TEXT2, lw=1.4)
    _style(
        axes[1],
        "Phantom surface height under the probe (unknown to the controller)",
        "Time [s]",
        "mm",
    )
    _footer(fig)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(OUT / "baseline_force_traces.svg")
    plt.close(fig)


def plot_gains(rows, plt):
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.2))
    pi = [r for r in rows if r["controller"] == "force_pi"]
    kis = sorted({float(r["gains"].split("ki=")[1]) for r in pi})
    for i, ki in enumerate(kis):
        sel = sorted(
            (r for r in pi if float(r["gains"].split("ki=")[1]) == ki),
            key=lambda r: float(r["gains"].split(";")[0].split("=")[1]),
        )
        kp = [float(r["gains"].split(";")[0].split("=")[1]) for r in sel]
        rms = [_finite(r["rms_error_n"]) for r in sel]
        col = BLUES[min(i + 1, len(BLUES) - 1)]
        axes[0].plot(kp, rms, "-o", color=col, lw=2, ms=6, label=f"Ki = {ki:g} /s")
        for k, r in zip(kp, sel, strict=True):
            if r["aborted"]:
                axes[0].plot(k, 1.0, "x", color="#ec4647", ms=9, mew=2)
    axes[0].text(
        0.02,
        0.95,
        "x = unstable (hit force limit)",
        transform=axes[0].transAxes,
        fontsize=8,
        color=TEXT2,
        va="top",
    )
    axes[0].set_xscale("symlog", linthresh=1)
    axes[0].set_ylim(0, 1.1)
    axes[0].legend(frameon=False, fontsize=8, loc="center left")
    _style(
        axes[0],
        "Direct force PI",
        "Proportional force gain Kp [-]",
        "RMS force error over slide [N]",
    )

    for ax, c, _key, xl in (
        (axes[1], "impedance", "kz", "Normal stiffness Kz [N/m]"),
        (axes[2], "admittance", "damping", "Admittance damping B [N s/m]"),
    ):
        sel = sorted(
            (r for r in rows if r["controller"] == c), key=lambda r: float(r["gains"].split("=")[1])
        )
        xs = [float(r["gains"].split("=")[1]) for r in sel]
        ax.plot(xs, [_finite(r["rms_error_n"]) for r in sel], "-o", color=COLORS[c], lw=2, ms=6)
        for x, r in zip(xs, sel, strict=True):
            if r["aborted"]:
                ax.plot(x, 0.2, "x", color="#ec4647", ms=9, mew=2)
        ax.set_xscale("log")
        ax.set_xticks(xs)
        ax.set_xticklabels([f"{x:g}" for x in xs])
        ax.minorticks_off()
        ax.set_ylim(bottom=0)
        _style(ax, LABELS[c], xl, "RMS force error over slide [N]")
    _footer(fig)
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(OUT / "gain_sweeps.svg")
    plt.close(fig)


def _line_by_controller(rows, plt, xkey, fname, title, xlabel, logx, extra=None):
    fig, ax = plt.subplots(figsize=(8, 4.6))
    groups = [(c, LABELS[c], COLORS[c], "-o") for c in CONTROLLERS]
    for c, label, col, style in groups:
        sel = sorted(
            (r for r in rows if r["controller"] == c and r["study"] != "belt_aggressive"),
            key=lambda r: r[xkey],
        )
        if not sel:
            continue
        ax.plot(
            [r[xkey] for r in sel],
            [_finite(r["rms_error_n"]) for r in sel],
            style,
            color=col,
            lw=2,
            ms=6,
            label=label,
        )
    if extra:
        sel = sorted(extra, key=lambda r: r[xkey])
        ax.plot(
            [r[xkey] for r in sel],
            [_finite(r["rms_error_n"]) for r in sel],
            "--s",
            color=BLUES[3],
            lw=1.6,
            ms=6,
            label="Direct force PI, aggressive (Kp 3, Ki 30)",
        )
        for r in sel:
            if r["aborted"]:
                ax.plot(r[xkey], 0.05, "x", color="#ec4647", ms=9, mew=2)
    if logx:
        ax.set_xscale("log")
    ax.set_ylim(bottom=0)
    _style(ax, title, xlabel, "RMS force error over slide [N]")
    ax.legend(frameon=False, fontsize=8)
    _footer(fig)
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(OUT / fname)
    plt.close(fig)


def plot_damping(link, motor, plt):
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.4), sharey=True)
    for ax, rows, title, xl in (
        (
            axes[0],
            link,
            "Damping from OUTPUT encoders (through belts)",
            "Sweep-direction damping Dx [N s/m]",
        ),
        (
            axes[1],
            motor,
            "Damping from MOTOR encoders (on each driver)",
            "Driver damping on J1/J2 [N m s/rad] (J3 = 1/5)",
        ),
    ):
        for i, belt in enumerate(sorted({r["belt_scale"] for r in rows}, reverse=True)):
            sel = sorted((r for r in rows if r["belt_scale"] == belt), key=lambda r: r["x"])
            ax.plot(
                [r["x"] for r in sel],
                [_finite(r["rms_error_n"]) for r in sel],
                "-o",
                color=BLUES[1 + 2 * i],
                lw=2,
                ms=6,
                label=f"Belt stiffness x{belt:g}",
            )
            for r in sel:
                if r["aborted"]:
                    ax.plot(r["x"], 0.05, "x", color="#ec4647", ms=9, mew=2)
        ax.set_ylim(bottom=0)
        _style(ax, title, xl, "RMS force error over slide [N]")
        ax.legend(frameon=False, fontsize=8)
        ax.text(
            0.02, 0.95, "x = unstable", transform=ax.transAxes, fontsize=8, color=TEXT2, va="top"
        )
    _footer(fig)
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(OUT / "damping_placement.svg")
    plt.close(fig)


def write_outputs(rows):
    keys = [
        "study",
        "controller",
        "gains",
        "belt_scale",
        "backlash_arcmin",
        "lc_rate",
        "lc_filter",
        "rms_error_n",
        "max_abs_error_n",
        "mean_error_n",
        "overshoot_n",
        "peak_force_n",
        "contact_loss_s",
        "aborted",
    ]
    with open(OUT / "force_control_results.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow(
                {k: (f"{r[k]:.4g}" if isinstance(r.get(k), float) else r.get(k, "")) for k in keys}
            )

    def fmt(v):
        return "unstable" if not math.isfinite(v) else f"{v:.2f}"

    lines = [
        "# Force-control study results",
        "",
        f"**{SIM_NOTE}.** Generated by `software/studies/force_control_study.py`.",
        "Errors are true probe-axis force minus target, over the 7.5 s slide.",
        "",
        "| Study | Controller | Gains | Belt scale | Backlash [arcmin] | Load cell [Hz] |"
        " Filter [Hz] | RMS err [N] | Max err [N] | Overshoot [N] | Note |",
        "|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for r in rows:
        cells = [
            r["study"],
            r["controller"],
            (r["gains"] or "default") + (f"; {r['cart']}" if r.get("cart") else ""),
            r.get("belt_scale", 1),
            r.get("backlash_arcmin", "default"),
            r.get("lc_rate", 320),
            r.get("lc_filter", 40),
            fmt(r["rms_error_n"]),
            fmt(r["max_abs_error_n"]),
            fmt(r.get("overshoot_n", math.inf)),
            r["aborted"],
        ]
        lines.append("| " + " | ".join(str(c) for c in cells) + " |")
    (OUT / "force_control_results.md").write_text("\n".join(lines) + "\n")


def main() -> None:
    global OUT
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--no-plots", action="store_true")
    ap.add_argument("--workers", type=int, default=os.cpu_count())
    ap.add_argument("--out", type=Path, default=OUT, help="output folder")
    args = ap.parse_args()
    OUT = args.out
    OUT.mkdir(parents=True, exist_ok=True)

    jobs = build_jobs(args.quick)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = list(pool.map(_job, jobs))
    write_outputs(rows)
    for r in rows:
        if r["study"] == "baseline":
            print(
                f"{r['controller']:>11}: RMS {r['rms_error_n']:.3f} N, "
                f"max {r['max_abs_error_n']:.3f} N"
            )

    if args.no_plots:
        return
    import matplotlib

    matplotlib.use("svg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({"font.family": "DejaVu Sans", "svg.fonttype": "none", "font.size": 9})
    by = lambda s: [r for r in rows if r["study"] == s]  # noqa: E731
    plot_baseline(by("baseline"), plt)
    plot_gains(by("gain"), plt)
    _line_by_controller(
        by("belt"),
        plt,
        "belt_scale",
        "belt_stiffness_sweep.svg",
        "Force error vs belt stiffness (1 = assumed HTD 5M belts)",
        "Belt stiffness multiplier [-]",
        True,
        extra=by("belt_aggressive"),
    )
    _line_by_controller(
        by("backlash"),
        plt,
        "backlash_arcmin",
        "backlash_sweep.svg",
        "Force error vs cycloidal gearbox backlash",
        "Backlash at each gearbox output [arcmin]",
        False,
    )
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.4))
    for ax, study, key, title, xl in (
        (
            axes[0],
            "lc_rate",
            "lc_rate",
            "Load-cell sample rate (40 Hz filter)",
            "Load-cell output data rate [Hz]",
        ),
        (
            axes[1],
            "lc_filter",
            "lc_filter",
            "Force filter cutoff (320 Hz samples)",
            "Low-pass cutoff on force [Hz]",
        ),
    ):
        rows_s = by(study)
        for i, g in enumerate(sorted({r["gains"] for r in rows_s})):
            sel = sorted((r for r in rows_s if r["gains"] == g), key=lambda r: r[key])
            ax.plot(
                [r[key] for r in sel],
                [_finite(r["rms_error_n"]) for r in sel],
                "-o",
                color=BLUES[1 + 2 * i],
                lw=2,
                ms=6,
                label=f"Direct force PI ({g.replace(';', ', ')})",
            )
            for r in sel:
                if r["aborted"]:
                    ax.plot(r[key], 0.05, "x", color="#ec4647", ms=9, mew=2)
        ax.set_xscale("log")
        ax.set_ylim(bottom=0)
        _style(ax, title, xl, "RMS force error over slide [N]")
        ax.legend(frameon=False, fontsize=8)
        ax.text(
            0.02, 0.95, "x = unstable", transform=ax.transAxes, fontsize=8, color=TEXT2, va="top"
        )
    _footer(fig)
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(OUT / "load_cell_sweeps.svg")
    plt.close(fig)
    plot_damping(by("damping_link"), by("damping_motor"), plt)
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
