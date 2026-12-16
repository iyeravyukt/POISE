# FEA plan: cycloidal disc static stress (SolidWorks Simulation, or Fusion)

**Status: plan only. No FEA has been run yet.** The results tables at the end are empty on purpose; fill them
in from real solver runs. Do not put a number in them that did not come out of a solve.

Part under study: one Rev B disc of the 15:1 stage
([`designs/j1_shoulder_15to1_revb/`](../tools/cycloid/designs/j1_shoulder_15to1_revb/report.md)),
7075-T6, 10 mm thick. Why Rev B and 7075: see [disc-material-trade-study.md](disc-material-trade-study.md).

## 1. What the FEA is for (and what it is not)

The cycloid tool already computes the **Hertz contact stress** at each ring pin analytically. The contact
patch is only about 0.1 mm wide, so getting that peak out of FEA would need elements of ~0.01 mm along the
whole edge, which is impractical in a general FEA package and adds nothing over the closed-form answer.

So the FEA answers the questions the tool **cannot**:

1. **Bulk stress** in the disc body: lobe roots, the thin wall between the output holes and the lobe valleys
   (6.7 mm), the ligaments between output holes (10.6 mm), and the wall between output holes and the bearing
   bore (5.1 mm). Is the peak von Mises stress well below yield, and below fatigue strength?
2. **Output hole edge stress**, where a 5 mm pin pushes into a 7.8 mm hole with up to 586 N
   (pessimistic case). The tool does not model this contact.
3. **Disc deflection**, to estimate how much the disc itself adds to the joint's torsional compliance. That is
   a prediction to compare against the test-stand stiffness measurement later.
4. **A check on the tool**: the solver's reaction forces should match the tool's forces.

Optional extra (section 7): a local check of Hertz stress at one pin, to confirm FEA and the analytic model
agree, and as an FEA-skills exercise.

## 2. Load sets (generated, not typed by hand)

[`tools/cycloid/studies/fea_loads.py`](../tools/cycloid/studies/fea_loads.py) writes every force on disc 1,
in the **disc frame** (origin at the disc centre, same X/Y axes as `disc1.dxf`), at the crank angle that gives
the highest ring pin force. It checks that the forces balance before writing.

```bash
cd tools/cycloid
python studies/fea_loads.py examples/j1_shoulder_15to1_revb.toml                   # LC1 ideal
python studies/fea_loads.py examples/j1_shoulder_15to1_revb.toml --load-share 1.0  # LC2 pessimistic
```

Committed outputs are in [`tools/cycloid/studies/out/`](../tools/cycloid/studies/out/). For LC2
(29.1 N·m on one disc, crank angle 13.9°) the script gives (calculated):

| Item | Count loaded | Force range | Direction |
|---|---|---|---|
| Ring pins 1-8 | 8 | 54 to 347 N | different for each pin; see CSV `angle_deg` |
| Output pins 1-4 | 4 | 155 to 586 N | all at −165.2° |
| Eccentric bearing on bore | 1 | 1850 N | 63.3° |

LC1 (ideal, 14.55 N·m) is exactly half of every force. Since the model is linear, LC1 results are half of
LC2's; solve LC2 and halve, or solve both as a check that the study really is linear.

| Load case | Disc torque | Use |
|---|---|---|
| LC1 ideal | 14.55 N·m | Expected peak |
| LC2 pessimistic | 29.1 N·m | Design case: report safety factors here |
| LC3 (optional) | LC2 at the crank angle of peak output pin force | Run `fea_loads.py --alpha-deg <angle>` with the angle that maximises `output_pin_force` |

## 3. Model setup

The CAD is in SolidWorks ([cad-plan.md](cad-plan.md)), so the default is **SOLIDWORKS Simulation** (check it is under
*Tools → Add-Ins* on day 1). If your licence doesn't include it, export the disc as STEP and run the same study in
Fusion's Simulation workspace on the Mac. The steps below use generic names; the table maps them.

| Step | SOLIDWORKS Simulation | Fusion Simulation |
|---|---|---|
| Study | *New Study → Static* | *New Simulation Study → Static Stress* |
| Load patch | *Insert → Curve → Split Line* on the profile face | split face with a sketch |
| Force | *External Loads → Force*, "Selected direction" or components | *Loads → Force*, vector components |
| Bearing load | *External Loads → Bearing Load* | *Loads → Bearing Load* |
| Fixed patch | *Fixtures → Fixed Geometry* | *Constraints → Fixed* |
| In-plane hold | *Fixtures → Roller/Slider* on one face | *Constraints → Frictionless* |
| Element order | *Mesh → High quality* (second order) | Parabolic elements |
| Local refinement | *Mesh Control* | *Local Mesh Control* |
| Reactions | *Result Tools → List Result Force* | Reaction force results |


1. **Geometry.** Import `disc1.dxf` into a sketch ([cycloid-cad-import.md](cycloid-cad-import.md)),
   extrude 10 mm. Keep the bore and output holes. No fillets or chamfers on the profile edge in this model.
2. **Load patches.** Forces need a face to sit on. For each loaded ring pin:
   - Sketch a point at the contact point `(x_mm, y_mm)` from the CSV.
   - Split the profile face with two planes or a 1 mm wide sketch strip centred on that point (0.5 mm each
     side). A 1 mm strip is much wider than the true contact (~0.1 mm), which spreads the load and
     **under-predicts** stress right at the edge, on purpose: that peak belongs to Hertz (section 1).
   - For each loaded output hole, split off a 60° arc of the hole wall centred on the output pin contact point.
3. **Study.** New Simulation study, type **Static Stress**.
4. **Material.** The library's 7075-T6 entry. Before solving, check its E (~71 GPa), Poisson's ratio
   (~0.33) and yield (~480-500 MPa) against your material cert and note what the solver used.
5. **Loads.**
   - Ring pins: a **Force** on each split strip, magnitude `f_n`, direction set by components
     `fx_n`, `fy_n` from the CSV (both packages let you enter vector components).
   - Bearing: a **Bearing Load** on the bore face, magnitude and direction from the `bearing_on_bore` row.
     Bearing Load spreads the force over the loaded half of the bore, which is closer to reality than a
     flat pressure.
6. **Constraints.** The forces balance, so the disc only needs to be held still, not supported:
   - **Fixed** constraint on the split output-hole wall patches (that is where the real output pins hold the
     disc against the torque), and
   - remove the output pin forces from the load list, since the constraints now provide them.
   - Then check that the constraint **reactions** match the `output_pin` rows of the CSV (step 9).
   - If the solver warns about rigid body modes, add a **Frictionless** (SolidWorks: Roller/Slider) constraint on one disc face (Z only).
7. **Mesh.**
   - Parabolic (second-order) elements.
   - Global size about 1.5 mm (gives several elements through the 5-7 mm walls), then **local mesh control**
     of ~0.3 mm on the ring pin strips, the output hole walls and the bore.
   - Turn on **adaptive mesh refinement** if your licence offers it, or run the manual convergence in
     step 8.
8. **Mesh convergence.** Solve at three local sizes (0.5, 0.3, 0.2 mm). Record peak von Mises **away from
   the edges of load patches and constraints** (those are singularities and keep rising as the mesh shrinks).
   Accept when the probed value changes less than 5 % between the last two meshes.
9. **Sanity checks before trusting anything.**
   - Reaction forces at the output hole constraints vs the CSV output pin forces (within ~5 %).
   - Total applied force ≈ 0 (the reaction summary).
   - Deformed shape (exaggerated) looks like the disc twisting against the output holes, not flying off.
   - LC1 results = half of LC2.

## 4. What to report

For each load case:

| Quantity | Where to read it | Compare against |
|---|---|---|
| Peak von Mises in the disc body (probe, excluding patch edges) and its location | Stress plot, probes | Yield 480 MPa (7075-T6 datasheet): want safety factor ≥ 2 on LC2 |
| von Mises at: lobe root, output hole-to-valley wall, output hole ligament, hole-to-bore wall | Probes | Same; plus fatigue strength (below) |
| Peak stress at the output hole edge | Probe | Yield; flags whether output pins need sleeves or a bigger hole |
| Minimum safety factor (Factor of Safety plot) and where | Safety factor plot | ≥ 2 on LC2 away from singularities |
| Max displacement, and tangential displacement at the ring pin contacts | Displacement plot | Convert to disc wind-up: rotation ≈ tangential displacement / radius (rad), then N·m/arcmin |
| Reaction forces at output holes | Reaction summary | `fea_loads.py` CSV |
| Mesh convergence table | Your three runs | < 5 % change |

**Fatigue.** Each disc point is loaded once per eccentric turn (zero to peak), so the stress range equals the
peak. Compare peak body stresses against your datasheet's fatigue strength for 7075-T6 (MakeItFrom lists
160 MPa; check the cycle count your source gives). Stresses above that at the LC1 level would be a reason to
thicken walls before cutting metal.

Screenshots to save in `media/fea/` (as PNG or SVG; PNG goes through Git LFS, so commit from a desktop): von
Mises, safety factor, displacement, mesh close-up, setup showing loads and constraints.

## 5. Pass / fail criteria (proposed)

| Check | Pass if |
|---|---|
| Body von Mises, LC2 | ≤ 240 MPa (safety factor ≥ 2 on 480 MPa yield) |
| Body von Mises, LC1 | ≤ fatigue strength from your datasheet |
| Output hole edge, LC2 | ≤ 480 MPa (local yield would mean hole wear and backlash) |
| Reactions vs tool | within 5 % |
| Mesh convergence | < 5 % change in the probed peaks |

If a check fails: thicker walls first (larger root circle via a smaller bore bearing, or fewer, bigger output
pins), then a stronger material per the trade study.

## 6. Results (to fill in after running)

| Run | Load case | Local mesh | Peak body von Mises (MPa) | Location | Min SF | Max displacement (mm) | Output hole edge (MPa) | Reactions vs tool |
|---|---|---|---|---|---|---|---|---|
| 1 | | | | | | | | |
| 2 | | | | | | | | |
| 3 | | | | | | | | |

## 7. Optional: local Hertz check

To compare FEA with the analytic contact stress at one pin:

1. Model a 20° slice of the disc around the most loaded ring pin plus that 8 mm pin as a second body.
2. Contact type **Separation** between pin and disc (not Bonded).
3. Local mesh of ~0.01 mm in a 0.5 mm zone around the contact (the contact half-width is about 0.05 mm).
4. Push the pin with its LC2 force; fix the slice's cut faces.
5. Compare peak contact pressure with the tool's p0 (489 MPa for 7075, LC2). Agreement within ~10-15 % is
   good for this kind of model; a big gap means a setup problem, not a new design value.

## 8. Later FEA (not in this plan)

- Housing: ring pin bores in a 7075 housing carrying up to 347 N per pin (LC2).
- Output carrier and output pins in bending.
- Input shaft and eccentric under the bearing couple.
- Link and bracket stiffness for the arm itself.
