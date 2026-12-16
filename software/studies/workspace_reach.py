"""Workspace and reach of the POISE arm (CALCULATED from placeholder parameters).

Reads model/poise_arm.toml (estimated/assumed dimensions and joint limits, not
CAD) and computes:

* the side-view workspace in the arm plane: every tool-tip position the
  shoulder, elbow and wrist can reach within their limits, at any tool pitch;
* the probe-down workspace: positions the tip can reach with the tool pointing
  straight down (pitch -90 deg), which is what ultrasound scanning, sanding and
  inspection need. Solved with poise.kinematics.inverse_kinematics, both elbow
  branches, joint limits enforced;
* the top-view probe-down footprint at the working height where that reach is
  widest, swept along the rail and around the turret, in front of the wall.

Self-collision and collision of the links with the wall are NOT checked.

Usage (from software/, with the sim extra for matplotlib)::

    python studies/workspace_reach.py              # writes studies/output/workspace_*
    python studies/workspace_reach.py --no-plots   # numbers only (CI)
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np

from poise import JointState, UnreachableError, forward_kinematics, inverse_kinematics
from poise.params import load_arm_params

HERE = Path(__file__).resolve().parent
PROBE_DOWN = -math.pi / 2

INK = "#191919"
INK_2 = "#666666"
GRID = "#e6e6e6"
C_ANY = "#257de0"  # series 1
C_DOWN = "#f47230"  # series 2


def plane_samples(p, n=241, n_wrist=61):
    """Tool-tip (r, z) in the arm plane over a joint-space grid. r from the turret axis."""
    g = p.geometry
    lim = g.limits
    a1 = np.linspace(lim["shoulder"].lower, lim["shoulder"].upper, n)
    q2 = np.linspace(lim["elbow"].lower, lim["elbow"].upper, n)
    q3 = np.linspace(lim["wrist"].lower, lim["wrist"].upper, n_wrist)
    s, e, w = np.meshgrid(a1, q2, q3, indexing="ij")
    a2 = s + e
    a3 = a2 + w
    r = g.shoulder_offset + g.link1 * np.cos(s) + g.link2 * np.cos(a2) + g.tool * np.cos(a3)
    z = (
        g.turret_offset_z
        + g.shoulder_height
        + g.link1 * np.sin(s)
        + g.link2 * np.sin(a2)
        + g.tool * np.sin(a3)
    )
    # Spot-check the closed form against poise.kinematics.
    for idx in [(0, 0, 0), (n // 3, n // 2, n_wrist // 4), (n - 1, n - 1, n_wrist - 1)]:
        q = JointState(0.0, 0.0, s[idx], e[idx], w[idx])
        tip = forward_kinematics(g, q).position
        assert abs(tip[1] - g.turret_offset_y - r[idx]) < 1e-9 and abs(tip[2] - z[idx]) < 1e-9
    return r.ravel(), z.ravel()


def probe_down_ok(p, r: float, z: float) -> bool:
    """Tool-down IK check for a point in front of the turret axis (r > 0), via poise.kinematics."""
    g = p.geometry
    target = [0.0, g.turret_offset_y + r, z]
    for elbow_up in (True, False):
        try:
            inverse_kinematics(g, target, PROBE_DOWN, rail=0.0, elbow_up=elbow_up)
            return True
        except UnreachableError:
            continue
    return False


def probe_down_grid(p, step, n=1500, n_check=400, seed=0):
    """Cells of an (r, z) grid the tip reaches with the tool straight down.

    Sweeps shoulder and elbow over their limits, sets the wrist so the tool points
    down, and keeps the poses whose wrist angle is within limits. This covers
    r < 0 too (links folded back toward the wall), which inverse_kinematics
    treats as a turret flip. A random sample of the cells with r > 0 is then
    confirmed with inverse_kinematics.
    """
    g = p.geometry
    lim = g.limits
    s, e = np.meshgrid(
        np.linspace(lim["shoulder"].lower, lim["shoulder"].upper, n),
        np.linspace(lim["elbow"].lower, lim["elbow"].upper, n),
        indexing="ij",
    )
    w = PROBE_DOWN - s - e
    keep = (w >= lim["wrist"].lower) & (w <= lim["wrist"].upper)
    s, e = s[keep], e[keep]
    r = g.shoulder_offset + g.link1 * np.cos(s) + g.link2 * np.cos(s + e)
    z = g.turret_offset_z + g.shoulder_height + g.link1 * np.sin(s) + g.link2 * np.sin(s + e)
    z = z - g.tool

    reach = g.shoulder_offset + g.link1 + g.link2 + g.tool
    z0 = g.turret_offset_z + g.shoulder_height
    rs = np.arange(-reach, reach + step / 2, step)
    zs = np.arange(z0 - reach, z0 + reach + step / 2, step)
    ri = np.round((r - rs[0]) / step).astype(int)
    zi = np.round((z - zs[0]) / step).astype(int)
    ok = np.zeros((zs.size, rs.size), dtype=bool)
    ok[zi, ri] = True

    rng = np.random.default_rng(seed)
    cand = np.argwhere(ok & (rs[None, :] > step))
    for i, j in cand[rng.choice(len(cand), size=min(n_check, len(cand)), replace=False)]:
        if not probe_down_ok(p, float(rs[j]), float(zs[i])):
            # Cell centres can sit up to half a step outside the sampled boundary.
            ok_near = any(
                probe_down_ok(p, float(rs[j] + dr), float(zs[i] + dz))
                for dr in (-step / 2, step / 2)
                for dz in (-step / 2, step / 2)
            )
            assert ok_near, f"IK disagrees at r={rs[j]:.3f}, z={zs[i]:.3f}"
    return rs, zs, ok


def best_working_height(p, rs, zs, ok):
    """Height whose probe-down band (r >= 0, in front of the turret) is widest."""
    front = rs >= 0
    widths = []
    for i in range(zs.size):
        rr = rs[front][ok[i, front]]
        widths.append(rr.max() - rr.min() if rr.size else 0.0)
    widths = np.array(widths)
    i = int(np.argmax(widths))
    rr = rs[front][ok[i, front]]
    return zs[i], rr.min(), rr.max(), widths


def footprint(p, z, r_min, r_max, step):
    """Top-view (x, y) points reachable tool-down at height z, sweeping rail and turret.

    A point is reachable if some rail position puts it at a horizontal radius in
    [r_min, r_max] from the turret axis, at a turret angle within limits, with
    y > 0 (in front of the wall). Assumes the probe-down band at this height is
    one interval, which the caller checks.
    """
    g = p.geometry
    lim = g.limits
    rail = np.linspace(lim["rail"].lower, lim["rail"].upper, 201)
    xs = np.arange(lim["rail"].lower - r_max - step, lim["rail"].upper + r_max + step, step)
    ys = np.arange(0.0, g.turret_offset_y + r_max + step, step)
    X, Y = np.meshgrid(xs, ys)
    ok = np.zeros_like(X, dtype=bool)
    for x_c in rail:
        dx = X - x_c
        dy = Y - g.turret_offset_y
        rad = np.hypot(dx, dy)
        turret = np.arctan2(-dx, dy)
        ok |= (
            (rad >= r_min)
            & (rad <= r_max)
            & (turret >= lim["turret"].lower)
            & (turret <= lim["turret"].upper)
        )
    ok &= Y > 0
    return xs, ys, ok


def compute(p, step):
    g = p.geometry
    r_any, z_any = plane_samples(p)
    rs, zs, ok = probe_down_grid(p, step)
    z_best, r_lo, r_hi, widths = best_working_height(p, rs, zs, ok)
    # Check the band at the chosen height is one interval (no hole), as footprint() assumes.
    i = int(np.argmin(np.abs(zs - z_best)))
    row = ok[i, rs >= 0]
    runs = np.count_nonzero(np.diff(row.astype(int)) == 1) + int(row[0])
    xs, ys, fp = footprint(p, z_best, r_lo, r_hi, step)
    down_r = rs[np.any(ok, axis=0)]
    down_z = zs[np.any(ok, axis=1)]
    res = {
        "max_reach_any_pitch_m": float(np.max(np.abs(r_any))),
        "max_reach_straight_arm_m": g.shoulder_offset + g.link1 + g.link2 + g.tool,
        "z_range_any_pitch_m": (float(z_any.min()), float(z_any.max())),
        "probe_down_r_range_m": (float(down_r.min()), float(down_r.max())),
        "probe_down_z_range_m": (float(down_z.min()), float(down_z.max())),
        "probe_down_best_z_m": float(z_best),
        "probe_down_band_at_best_z_m": (float(r_lo), float(r_hi)),
        "probe_down_band_runs": runs,
        "footprint_area_m2": float(fp.sum() * step * step),
        "footprint_x_range_m": (
            float(xs[np.any(fp, axis=0)].min()),
            float(xs[np.any(fp, axis=0)].max()),
        ),
        "footprint_y_max_m": float(ys[np.any(fp, axis=1)].max()),
        "grid_step_m": step,
    }
    data = dict(r_any=r_any, z_any=z_any, rs=rs, zs=zs, ok=ok, widths=widths, xs=xs, ys=ys, fp=fp)
    return res, data


def _style(ax):
    ax.set_aspect("equal")
    ax.grid(True, color=GRID, lw=0.6)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(INK_2)
    ax.tick_params(colors=INK_2, labelsize=8)
    ax.xaxis.label.set_color(INK)
    ax.yaxis.label.set_color(INK)


def plot(p, res, data, out: Path):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch

    plt.rcParams["svg.fonttype"] = "none"
    plt.rcParams["font.size"] = 9
    g = p.geometry
    step = res["grid_step_m"]
    mm = 1000.0

    # --- side view -----------------------------------------------------------
    fig, ax = plt.subplots(figsize=(7.2, 5.6))
    H, re, ze = np.histogram2d(
        data["r_any"],
        data["z_any"],
        bins=[
            np.arange(data["rs"][0], data["rs"][-1] + step, step),
            np.arange(data["zs"][0], data["zs"][-1] + step, step),
        ],
    )
    hit = H.T > 0
    # Plot only: fill single-cell sampling gaps (3x3 dilation) so the region reads as
    # solid. The reported numbers come from the samples, not this mask.
    pad = np.pad(hit, 1)
    any_mask = np.zeros_like(hit)
    for di in (0, 1, 2):
        for dj in (0, 1, 2):
            any_mask |= pad[di : di + hit.shape[0], dj : dj + hit.shape[1]]
    any_mask = any_mask.astype(float)
    ext = [re[0] * mm, re[-1] * mm, ze[0] * mm, ze[-1] * mm]
    ax.contourf(
        (re[:-1] + re[1:]) / 2 * mm,
        (ze[:-1] + ze[1:]) / 2 * mm,
        any_mask,
        levels=[0.5, 1.5],
        colors=[C_ANY],
        alpha=0.22,
    )
    ax.contourf(
        data["rs"] * mm,
        data["zs"] * mm,
        data["ok"].astype(float),
        levels=[0.5, 1.5],
        colors=[C_DOWN],
        alpha=0.75,
    )
    wall_r = -g.turret_offset_y * mm
    ax.axvline(wall_r, color=INK, lw=2)
    ax.text(wall_r - 8, ext[3] - 40, "wall", ha="right", va="top", color=INK, fontsize=8)
    ax.axvline(0, color=INK_2, lw=0.8, ls=(0, (4, 3)))
    ax.text(6, ext[2] + 30, "turret axis", color=INK_2, fontsize=8)
    sh = (g.shoulder_offset * mm, (g.turret_offset_z + g.shoulder_height) * mm)
    ax.plot(*sh, "o", ms=8, mfc="white", mec=INK, mew=2)
    ax.annotate("J1 shoulder", sh, (sh[0] + 40, sh[1] + 60), fontsize=8, color=INK,
                arrowprops=dict(arrowstyle="-", color=INK_2, lw=0.8))  # fmt: skip
    zb = res["probe_down_best_z_m"] * mm
    lo, hi = (v * mm for v in res["probe_down_band_at_best_z_m"])
    ax.plot([lo, hi], [zb, zb], color=INK, lw=2, solid_capstyle="butt")
    ax.text(
        (lo + hi) / 2,
        zb + 14,
        f"widest probe-down band: {hi - lo:.0f} mm at z = {zb:.0f} mm",
        ha="center",
        va="bottom",
        bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="none", alpha=0.9),
        fontsize=8,
        color=INK,
    )
    ax.set_xlabel("Horizontal distance from turret axis, in the arm plane (mm)")
    ax.set_ylabel("Height above rail axis, z (mm)")
    ax.set_xlim(ext[0] - 20, ext[1] + 20)
    ax.set_ylim(ext[2] - 20, ext[3] + 20)
    _style(ax)
    ax.legend(
        handles=[
            Patch(color=C_ANY, alpha=0.3, label="Tip reachable at some tool angle"),
            Patch(color=C_DOWN, alpha=0.75, label="Tip reachable with tool straight down"),
        ],
        loc="upper right",
        frameon=False,
        fontsize=8,
    )
    ax.set_title(
        "POISE side-view workspace (calculated from placeholder dimensions, not CAD)",
        fontsize=9,
        color=INK,
        loc="left",
    )
    note = "Joint limits from model/poise_arm.toml. Link and wall collisions are not checked."
    fig.text(0.01, 0.01, note, fontsize=7, color=INK_2)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(out / "workspace_side.svg")
    plt.close(fig)

    # --- top view ------------------------------------------------------------
    lim = g.limits
    fig, ax = plt.subplots(figsize=(7.2, 4.6))
    ax.contourf(
        data["xs"] * mm,
        data["ys"] * mm,
        data["fp"].astype(float),
        levels=[0.5, 1.5],
        colors=[C_DOWN],
        alpha=0.75,
    )
    ax.axhline(0, color=INK, lw=2)
    ax.plot([lim["rail"].lower * mm, lim["rail"].upper * mm], [g.turret_offset_y * mm] * 2,
            color=INK, lw=1.2, ls=(0, (4, 3)))  # fmt: skip
    ax.text(
        lim["rail"].upper * mm,
        g.turret_offset_y * mm + 15,
        "turret axis path along rail travel",
        ha="right",
        va="bottom",
        fontsize=8,
        color=INK,
    )
    ax.text(data["xs"][0] * mm + 10, 12, "wall", fontsize=8, color=INK, va="bottom")
    ax.set_xlabel("x, along the rail (mm)")
    ax.set_ylabel("y, out from the wall (mm)")
    ax.set_ylim(-40, data["ys"][-1] * mm + 40)
    _style(ax)
    zb = res["probe_down_best_z_m"] * mm
    ax.set_title(
        f"POISE probe-down footprint at z = {zb:.0f} mm (calculated, placeholder dimensions)",
        fontsize=9,
        color=INK,
        loc="left",
    )
    ax.legend(
        handles=[Patch(color=C_DOWN, alpha=0.75, label="Tip reachable with tool straight down")],
        loc="upper right",
        frameon=False,
        fontsize=8,
    )
    fig.tight_layout()
    fig.savefig(out / "workspace_top.svg")
    plt.close(fig)


def write_results(p, res, out: Path):
    mm = lambda v: f"{v * 1000:.0f}"  # noqa: E731
    lim = p.geometry.limits
    deg = lambda n: f"{math.degrees(lim[n].lower):.0f} to {math.degrees(lim[n].upper):.0f} deg"  # noqa: E731
    lines = [
        "# POISE workspace and reach (calculated)",
        "",
        "Generated by `software/studies/workspace_reach.py` from `model/poise_arm.toml`.",
        "Every input is a placeholder (estimated or assumed), so every number below is",
        "**calculated from placeholders**, not a spec. Regenerate when the CAD changes.",
        "Self-collision and link-to-wall collision are not checked.",
        "",
        "| Quantity | Value (calculated) |",
        "|---|---|",
        f"| Straight-arm reach, turret axis to tip | {mm(res['max_reach_straight_arm_m'])} mm |",
        f"| Max horizontal reach, any tool angle | {mm(res['max_reach_any_pitch_m'])} mm |",
        "| Tip height range, any tool angle | "
        f"{mm(res['z_range_any_pitch_m'][0])} to {mm(res['z_range_any_pitch_m'][1])} mm |",
        "| Probe-down horizontal range (all heights) | "
        f"{mm(res['probe_down_r_range_m'][0])} to {mm(res['probe_down_r_range_m'][1])} mm |",
        "| Probe-down height range | "
        f"{mm(res['probe_down_z_range_m'][0])} to {mm(res['probe_down_z_range_m'][1])} mm |",
        f"| Height with the widest probe-down band | {mm(res['probe_down_best_z_m'])} mm |",
        "| Probe-down band at that height (from turret axis) | "
        f"{mm(res['probe_down_band_at_best_z_m'][0])} to "
        f"{mm(res['probe_down_band_at_best_z_m'][1])} mm |",
        f"| Probe-down footprint area at that height | {res['footprint_area_m2']:.2f} m² |",
        "| Footprint extent along the rail | "
        f"{mm(res['footprint_x_range_m'][0])} to {mm(res['footprint_x_range_m'][1])} mm |",
        f"| Footprint extent out from the wall | up to {mm(res['footprint_y_max_m'])} mm |",
        "",
        f"Grid step {mm(res['grid_step_m'])} mm. Heights are above the rail axis; horizontal",
        "distances are from the turret (J0) axis. Joint limits used: rail "
        f"{mm(lim['rail'].lower)} to {mm(lim['rail'].upper)} mm, turret {deg('turret')}, "
        f"shoulder {deg('shoulder')}, elbow {deg('elbow')}, wrist {deg('wrist')}.",
        "",
        "![Side view](workspace_side.svg)",
        "",
        "![Top view](workspace_top.svg)",
        "",
    ]
    (out / "workspace_results.md").write_text("\n".join(lines))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--params", type=Path, default=None)
    ap.add_argument("--out", type=Path, default=HERE / "output")
    ap.add_argument("--step", type=float, default=0.005, help="grid step (m)")
    ap.add_argument("--no-plots", action="store_true")
    args = ap.parse_args(argv)

    p = load_arm_params(args.params)
    res, data = compute(p, args.step)
    if res["probe_down_band_runs"] != 1:
        raise SystemExit("probe-down band at the chosen height has a hole; footprint() needs work")
    args.out.mkdir(parents=True, exist_ok=True)
    write_results(p, res, args.out)
    if not args.no_plots:
        plot(p, res, data, args.out)
    for k, v in res.items():
        print(f"{k}: {v}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
