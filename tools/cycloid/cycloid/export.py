"""DXF and CSV export for Autodesk Fusion (or any CAD that reads DXF).

Files written per run (``m`` is the disc index, starting at 1):

* ``disc{m}.dxf``             disc edge, output holes and bore, disc centre at the origin
* ``disc{m}_profile_mm.csv``  x, y, z of the disc edge in millimetres
* ``disc{m}_profile_cm.csv``  the same points in centimetres, for Fusion's
                              stock ImportSplineCSV sample, which reads cm
* ``disc{m}_circles_mm.csv``  kind, x, y, radius of every hole on the disc
* ``housing_layout.dxf``      ring pins, output pins and reference disc in the
                              assembled position (input axis at the origin)
"""

from __future__ import annotations

import csv
import math
from pathlib import Path

import ezdxf
import numpy as np

from . import geometry as geo
from .params import DesignParams

LAYERS = {
    "DISC_PROFILE": 5,  # blue
    "OUTPUT_HOLES": 1,  # red
    "BORE": 3,  # green
    "RING_PINS": 6,  # magenta
    "OUTPUT_PINS": 2,  # yellow
    "CONSTRUCTION": 8,  # grey
    "REFERENCE_DISC": 9,
}


def _new_doc():
    doc = ezdxf.new("R2010", setup=True)
    doc.units = ezdxf.units.MM
    doc.header["$INSUNITS"] = 4  # millimetres
    doc.header["$MEASUREMENT"] = 1  # metric
    for name, colour in LAYERS.items():
        if name not in doc.layers:
            doc.layers.add(name, color=colour)
    doc.layers.get("CONSTRUCTION").dxf.linetype = "DASHED"
    return doc


def periodic_bspline(pts: np.ndarray):
    """Closed, curvature-continuous cubic B-spline through ``pts``.

    Returns (control_points, knots). Written to DXF as control points rather
    than fit points, because not every CAD importer rebuilds a spline from
    fit points alone.
    """
    from scipy.interpolate import make_interp_spline

    closed = np.append(pts, pts[0])
    s = np.concatenate([[0.0], np.cumsum(np.abs(np.diff(closed)))])
    b = make_interp_spline(s, np.column_stack([closed.real, closed.imag]), k=3, bc_type="periodic")
    n_ctrl = len(b.t) - 4
    return b.c[:n_ctrl], b.t


def _add_profile(msp, pts: np.ndarray, layer: str, mode: str) -> None:
    if mode == "polyline":
        xy = [(float(p.real), float(p.imag)) for p in pts]
        msp.add_lwpolyline(xy, close=True, dxfattribs={"layer": layer})
        return
    ctrl, knots = periodic_bspline(pts)
    msp.add_open_spline(
        [(float(x), float(y), 0.0) for x, y in ctrl],
        degree=3,
        knots=[float(k) for k in knots],
        dxfattribs={"layer": layer},
    )


def disc_holes(params: DesignParams) -> list[tuple[str, float, float, float]]:
    holes = []
    if params.has_output_pins:
        for c in geo.output_hole_centres(params):
            holes.append(("output_hole", float(c.real), float(c.imag), params.output_hole_radius))
    if params.bore_radius > 0:
        holes.append(("bore", 0.0, 0.0, params.bore_radius))
    return holes


def write_disc_dxf(params: DesignParams, path: Path, disc_index: int = 0, mode: str = "spline") -> dict:
    prof, err = geo.export_profile(params, phase=geo.disc_phase(params, disc_index))
    doc = _new_doc()
    msp = doc.modelspace()
    _add_profile(msp, prof.points, "DISC_PROFILE", mode)
    for kind, x, y, r in disc_holes(params):
        msp.add_circle((x, y), r, dxfattribs={"layer": "BORE" if kind == "bore" else "OUTPUT_HOLES"})
    if params.has_output_pins:
        msp.add_circle((0, 0), params.output_pin_circle_radius, dxfattribs={"layer": "CONSTRUCTION"})
    doc.saveas(path)
    return {"path": str(path), "points": len(prof.points), "spline_error_mm": err}


def write_housing_dxf(params: DesignParams, path: Path, mode: str = "spline") -> dict:
    doc = _new_doc()
    msp = doc.modelspace()
    for c in geo.ring_pin_centres(params):
        msp.add_circle((float(c.real), float(c.imag)), params.pin_radius, dxfattribs={"layer": "RING_PINS"})
    msp.add_circle((0, 0), params.pin_circle_radius, dxfattribs={"layer": "CONSTRUCTION"})
    if params.has_output_pins:
        for c in geo.output_hole_centres(params):
            msp.add_circle(
                (float(c.real), float(c.imag)), params.output_pin_radius, dxfattribs={"layer": "OUTPUT_PINS"}
            )
        msp.add_circle((0, 0), params.output_pin_circle_radius, dxfattribs={"layer": "CONSTRUCTION"})
    # reference disc 1 at crank angle 0: centre at (e, 0)
    prof, _ = geo.export_profile(params)
    centre, beta = geo.disc_pose(params, 0.0, 0)
    _add_profile(msp, geo.to_housing(prof.points, centre, beta), "REFERENCE_DISC", mode)
    for _kind, x, y, r in disc_holes(params):
        msp.add_circle((x + centre.real, y + centre.imag), r, dxfattribs={"layer": "REFERENCE_DISC"})
    msp.add_circle((0, 0), params.eccentricity, dxfattribs={"layer": "CONSTRUCTION"})
    doc.saveas(path)
    return {"path": str(path)}


def write_profile_csv(params: DesignParams, path: Path, disc_index: int = 0, scale: float = 1.0) -> dict:
    """x, y, z rows with no header line, which is what Fusion's spline-import
    samples expect. ``scale`` = 0.1 writes centimetres."""
    prof, err = geo.export_profile(params, phase=geo.disc_phase(params, disc_index))
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        for p in prof.points:
            w.writerow([f"{p.real * scale:.6f}", f"{p.imag * scale:.6f}", "0"])
    return {"path": str(path), "points": len(prof.points), "spline_error_mm": err}


def write_circles_csv(params: DesignParams, path: Path) -> dict:
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["kind", "x_mm", "y_mm", "radius_mm"])
        for kind, x, y, r in disc_holes(params):
            w.writerow([kind, f"{x:.6f}", f"{y:.6f}", f"{r:.6f}"])
    return {"path": str(path)}


def export_all(params: DesignParams, out_dir: Path, mode: str = "spline") -> dict:
    out_dir.mkdir(parents=True, exist_ok=True)
    files = {}
    for m in range(params.n_discs):
        tag = f"disc{m + 1}"
        files[f"{tag}_dxf"] = write_disc_dxf(params, out_dir / f"{tag}.dxf", m, mode)
        files[f"{tag}_csv_mm"] = write_profile_csv(params, out_dir / f"{tag}_profile_mm.csv", m, 1.0)
        files[f"{tag}_csv_cm"] = write_profile_csv(params, out_dir / f"{tag}_profile_cm.csv", m, 0.1)
        files[f"{tag}_circles"] = write_circles_csv(params, out_dir / f"{tag}_circles_mm.csv")
    files["housing_dxf"] = write_housing_dxf(params, out_dir / "housing_layout.dxf", mode)
    return files


def disc_phase_degrees(params: DesignParams) -> list[float]:
    return [math.degrees(geo.disc_phase(params, m)) for m in range(params.n_discs)]
