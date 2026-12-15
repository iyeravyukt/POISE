"""Fusion script: import a cycloidal disc made by tools/cycloid.

What it does
1. Asks for a ``disc*_profile_mm.csv`` file (x, y, z per line, millimetres).
2. Draws the disc edge as one closed fitted spline in a new sketch on the XY
   plane of the active component.
3. If ``disc*_circles_mm.csv`` sits next to it, draws the output holes and the
   bearing bore too.
4. Asks for a thickness and extrudes the disc as a new body (leave the box
   empty or press Cancel to stop after the sketch).

Fusion's API works in centimetres, so every value is divided by 10.

Status: written against the documented Fusion API but NOT yet run inside
Fusion. If something fails, the error box shows the traceback; please note it
in the repo so the script can be fixed.
"""

import csv
import os
import traceback

import adsk.core
import adsk.fusion

MM_TO_CM = 0.1


def _read_profile(path):
    pts = []
    with open(path, newline="") as fh:
        for row in csv.reader(fh):
            if not row:
                continue
            try:
                x, y = float(row[0]), float(row[1])
            except ValueError:
                continue  # header or comment line
            pts.append((x, y))
    # drop a repeated closing point if present
    if len(pts) > 2 and abs(pts[0][0] - pts[-1][0]) < 1e-9 and abs(pts[0][1] - pts[-1][1]) < 1e-9:
        pts.pop()
    return pts


def _read_circles(path):
    out = []
    if not os.path.exists(path):
        return out
    with open(path, newline="") as fh:
        for row in csv.DictReader(fh):
            out.append((row["kind"], float(row["x_mm"]), float(row["y_mm"]), float(row["radius_mm"])))
    return out


def run(context):
    ui = None
    try:
        app = adsk.core.Application.get()
        ui = app.userInterface
        design = adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            ui.messageBox("Open or create a Fusion design first.")
            return

        dlg = ui.createFileDialog()
        dlg.title = "Pick a disc profile CSV (mm) from tools/cycloid"
        dlg.filter = "Profile CSV (*_profile_mm.csv);;CSV files (*.csv)"
        if dlg.showOpen() != adsk.core.DialogResults.DialogOK:
            return
        profile_path = dlg.filename
        pts = _read_profile(profile_path)
        if len(pts) < 10:
            ui.messageBox(f"Found fewer than 10 points in\n{profile_path}")
            return

        circles_path = profile_path.replace("_profile_mm.csv", "_circles_mm.csv")
        circles = _read_circles(circles_path) if circles_path != profile_path else []

        comp = design.activeComponent
        sketch = comp.sketches.add(comp.xYConstructionPlane)
        sketch.name = os.path.splitext(os.path.basename(profile_path))[0]
        sketch.isComputeDeferred = True

        coll = adsk.core.ObjectCollection.create()
        for x, y in pts:
            coll.add(adsk.core.Point3D.create(x * MM_TO_CM, y * MM_TO_CM, 0))
        spline = sketch.sketchCurves.sketchFittedSplines.add(coll)
        spline.isClosed = True

        for _kind, x, y, r in circles:
            sketch.sketchCurves.sketchCircles.addByCenterRadius(
                adsk.core.Point3D.create(x * MM_TO_CM, y * MM_TO_CM, 0), r * MM_TO_CM
            )
        sketch.isComputeDeferred = False

        msg = f"Imported {len(pts)} profile points and {len(circles)} circles into sketch '{sketch.name}'."

        value, cancelled = ui.inputBox("Disc thickness in mm (Cancel = sketch only):", "Extrude disc", "8")
        if cancelled or not value.strip():
            ui.messageBox(msg)
            return
        thickness_mm = float(value)

        # The disc region is the profile with the largest area (holes are
        # their own small profiles).
        best, best_area = None, 0.0
        for prof in sketch.profiles:
            area = prof.areaProperties(adsk.fusion.CalculationAccuracy.MediumCalculationAccuracy).area
            if area > best_area:
                best, best_area = prof, area
        if best is None:
            ui.messageBox(msg + "\nNo closed profile found to extrude.")
            return
        extrudes = comp.features.extrudeFeatures
        dist = adsk.core.ValueInput.createByReal(thickness_mm * MM_TO_CM)
        ext = extrudes.addSimple(best, dist, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        if ext.bodies.count:
            ext.bodies.item(0).name = sketch.name.replace("_profile_mm", "")
        ui.messageBox(msg + f"\nExtruded {thickness_mm:.3f} mm. Net face area {best_area * 100:.1f} mm^2.")
    except Exception:  # noqa: BLE001
        if ui:
            ui.messageBox(f"Failed:\n{traceback.format_exc()}")
