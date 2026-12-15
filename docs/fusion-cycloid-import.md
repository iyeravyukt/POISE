# Getting a cycloidal disc into Fusion

The design tool ([`tools/cycloid/`](../tools/cycloid/)) writes each disc in three forms. Use whichever is
easiest; all three are in millimetres unless the file name says otherwise.

| File | Best for |
|---|---|
| `disc1.dxf`, `disc2.dxf` | Quickest. One closed spline plus the output holes and bore. |
| `disc1_profile_mm.csv` + `disc1_circles_mm.csv` | The included Fusion script, which can also extrude the disc. |
| `disc1_profile_cm.csv` | Fusion's own sample script *ImportSplineCSV*, which reads values in centimetres. |
| `housing_layout.dxf` | Ring pin and output pin positions, with disc 1 drawn in place for reference. |

Ready-made files for the two candidate stages are in
[`tools/cycloid/designs/`](../tools/cycloid/designs/). To make new ones, see
[`tools/cycloid/README.md`](../tools/cycloid/README.md).

---

## Option A: Insert DXF (recommended)

1. In the **Design** workspace, choose **Insert → Insert DXF**.
2. **Plane/Sketch:** pick the XY plane (or the face you want the disc on).
3. **Units:** set to **mm**. The files are tagged as millimetres, but set it anyway.
4. Select `disc1.dxf` and click **OK**. You get a sketch with:
   - layer `DISC_PROFILE`: the disc edge as one closed spline,
   - layer `OUTPUT_HOLES`: the output pin holes (already sized pin + 2e),
   - layer `BORE`: the eccentric bearing bore,
   - layer `CONSTRUCTION`: the output pin circle (turn it into a construction line if you like).
5. **Extrude** the region between the spline and the holes to the disc thickness.
6. Check: **Inspect → Measure** across two opposite lobe tips. It should match "Disc outer diameter" in the
   design's `report.md`.

The disc centre is at the sketch origin. Disc 2 is a separate file because its lobes are turned half a lobe
relative to its holes. If the report says "Disc 2 = disc 1 flipped 180 deg: yes", you can skip disc 2 and
instead mount a second copy of disc 1 turned 180°.

For the housing, insert `housing_layout.dxf` the same way. Its origin is the input axis. Layer
`RING_PINS` gives the pin bores, `OUTPUT_PINS` the output pin positions on the output flange, and
`REFERENCE_DISC` shows disc 1 in its assembled position at crank angle 0 (disc centre at x = +e).

## Option B: the POISE import script (sketch + optional extrude)

The script lives in [`tools/cycloid/fusion/ImportCycloidCSV/`](../tools/cycloid/fusion/ImportCycloidCSV/).

1. In Fusion open **Utilities → Add-Ins → Scripts and Add-Ins** (Shift+S).
2. Click the **+** next to *My Scripts* and pick the `ImportCycloidCSV` folder.
3. Select **ImportCycloidCSV** and click **Run**.
4. Choose `disc1_profile_mm.csv`. If `disc1_circles_mm.csv` sits next to it, the holes and bore are drawn
   too.
5. Enter the disc thickness in mm to extrude a body, or press **Cancel** to stop at the sketch.

> **Not yet tested inside Fusion.** It was written against the documented Fusion API. If it errors, the
> message box shows the traceback; note it in the build log so the script can be fixed. Option A does not
> depend on it.

## Option C: Fusion's stock ImportSplineCSV sample

Fusion ships a sample script that reads `x, y, z` lines. The original version reads them as
**centimetres** (Fusion's internal unit), which is why the tool also writes `*_profile_cm.csv`. Some newer
versions of the sample use the document's units instead, so measure the result: if the disc comes in 10×
too small or too large, use the other CSV. The stock script draws an open spline through the points; close
it by adding a short line or by editing the spline's end points.

## Tips

- **Accuracy.** Each export is checked against the true curve: the report lists how far the spline can
  stray (under 1 µm by default). Change `export_tolerance` if you want it tighter or lighter.
- **Parametric changes.** These are dumb splines, not parametric sketches. When a parameter changes,
  re-run the tool and re-insert. Keep the disc in its own component so swapping it is easy.
- **Clearance is already in the profile** if `pin_radius_mod` or `pin_circle_mod` is non-zero. Do not
  offset the spline again in Fusion.
- **Machining.** The report's "Cutter fits profile valleys" check tells you if your end mill can follow the
  valleys. For a water-jet or laser, the DXF can go straight to the cutter's software.
- **3D printing a test disc.** Fine for checking fit and motion. Expect a PLA disc to deflect far more than
  aluminium or steel, so do not use it for stiffness or backlash numbers.
