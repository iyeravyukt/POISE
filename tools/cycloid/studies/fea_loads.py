"""Export the load set for a static stress study of one cycloidal disc (SolidWorks or Fusion).

For a chosen crank angle this writes every force that acts on disc 1, in the
disc's own frame (the same frame as ``disc1.dxf``: origin at the disc centre,
+X along the DXF X axis):

* each loaded ring pin: contact point on the disc edge and force vector,
* each loaded output pin: contact point on the output hole wall and force,
* the eccentric bearing force on the bore.

The forces come from the idealised model in ``cycloid.loads`` (calculated,
not measured). They balance, which the script checks before writing.

    cd tools/cycloid
    python studies/fea_loads.py examples/j1_shoulder_15to1_revb.toml --load-share 1.0

By default it picks the crank angle (within one lobe pitch) where the peak
ring pin force is highest. Use ``--alpha-deg`` to choose another.
"""

from __future__ import annotations

import argparse
import csv
import dataclasses
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from cycloid import geometry as geo  # noqa: E402
from cycloid import loads as ld  # noqa: E402
from cycloid.params import load_toml  # noqa: E402


def worst_alpha(p, n: int = 241) -> float:
    pitch = 2 * math.pi / p.n_lobes
    alphas = np.linspace(0, pitch, n)
    peaks = [ld.disc_loads(p, a).ring_forces.max() for a in alphas]
    return float(alphas[int(np.argmax(peaks))])


def load_rows(p, alpha: float) -> list[dict]:
    L = ld.disc_loads(p, alpha)
    centre, beta = geo.disc_pose(p, alpha, 0)
    to_disc = np.exp(-1j * beta)
    ecc = np.exp(1j * alpha)

    def row(kind, idx, point_h, force_h):
        pt = (point_h - centre) * to_disc
        f = force_h * to_disc
        return {
            "item": kind,
            "index": idx,
            "x_mm": round(pt.real, 4),
            "y_mm": round(pt.imag, 4),
            "fx_n": round(f.real, 3),
            "fy_n": round(f.imag, 3),
            "f_n": round(abs(f), 3),
            "angle_deg": round(math.degrees(math.atan2(f.imag, f.real)), 3),
        }

    rows = []
    pins = geo.ring_pin_centres(p)
    for k, (pc, F, d) in enumerate(zip(pins, L.ring_forces, L.ring_dirs, strict=True)):
        if F > 0:
            rows.append(row("ring_pin", k, pc + p.pin_radius * d, F * d))
    if p.has_output_pins:
        carrier = geo.output_hole_centres(p) * np.exp(1j * beta)
        for j, (pc, Q) in enumerate(zip(carrier, L.output_forces, strict=True)):
            if Q > 0:
                rows.append(row("output_pin", j, pc - p.output_pin_radius * ecc, Q * L.output_dir))
    rows.append(row("bearing_on_bore", 0, centre, L.bearing_force))
    return rows


def check_balance(rows: list[dict], torque_nmm: float) -> tuple[float, float]:
    f = sum(complex(r["fx_n"], r["fy_n"]) for r in rows)
    m_ring = sum(r["x_mm"] * r["fy_n"] - r["y_mm"] * r["fx_n"] for r in rows if r["item"] == "ring_pin")
    return abs(f), abs(abs(m_ring) - torque_nmm) / torque_nmm


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("design", type=Path)
    ap.add_argument("--load-share", type=float, default=None, help="fraction of output torque on this disc")
    ap.add_argument("--alpha-deg", type=float, default=None, help="crank angle; default = worst ring pin force")
    ap.add_argument("--out", type=Path, default=HERE / "out")
    a = ap.parse_args(argv)

    p = load_toml(a.design)
    if a.load_share is not None:
        p = dataclasses.replace(p, load_share=a.load_share)
        p.validate()
    alpha = math.radians(a.alpha_deg) if a.alpha_deg is not None else worst_alpha(p)
    rows = load_rows(p, alpha)
    resid, m_err = check_balance(rows, ld.disc_torque_nmm(p))
    if resid > 1e-3 * max(r["f_n"] for r in rows) or m_err > 0.01:
        print(f"Load set does not balance (residual {resid:.3f} N, torque error {m_err:.2%})", file=sys.stderr)
        return 1

    a.out.mkdir(parents=True, exist_ok=True)
    tag = f"{p.name}_share{p.disc_load_share:.2f}_alpha{math.degrees(alpha):.2f}"
    path = a.out / f"fea_loads_{tag}.csv"
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"{p.name}: disc torque {ld.disc_torque_nmm(p) / 1000:.2f} N*m, crank angle {math.degrees(alpha):.2f} deg")
    print(f"force residual {resid:.2e} N, ring pin torque error {m_err:.2e}")
    for r in rows:
        print(
            f"  {r['item']:<16}{r['index']:>3}  at ({r['x_mm']:8.3f}, {r['y_mm']:8.3f}) mm"
            f"  F = {r['f_n']:8.2f} N at {r['angle_deg']:8.2f} deg"
        )
    print(f"wrote {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
