# Winter break CAD plan (Fusion)

**Goal:** the whole arm, rail and J1 test stand modelled in Autodesk Fusion by the **M1 Design freeze on Sun 10 Jan
2027**, with J1 and the test stand drawn well enough to order and machine in January.

**Status: plan only.** Nothing here has been modelled yet. Hour figures are my **estimates** from the part counts in
the design docs, not measurements; fill in the *Actual h* column as you go so the Phase 2 and 3 plans can use real
numbers.

Assumptions (change the plan if any is wrong):
- About **4 to 5 hours of CAD a day**, with Dec 24, 25, 31 and Jan 1 off. Total planned: **about 89 h** over 20 working
  days, plus Jan 10 as buffer.
- You have a **Fusion Education licence** (free for students). It has no editable-document cap and includes
  Simulation for the FEA. On Fusion for Personal Use, only 10 documents can be editable at once
  ([Autodesk](https://www.autodesk.com/products/fusion-360/blog/the-10-document-limit-for-personal-use-explained-in-7-steps/)),
  and this plan uses 9 designs, so it is tight. I didn't confirm Simulation availability per licence: check
  **Simulation** shows up in your workspace switcher on day 1.
- The design inputs are the docs on PR 4's branch, which are proposals Avyukt hasn't approved yet (see
  [Decisions with deadlines](#decisions-with-deadlines)).

Contents: [Fusion project structure](#1-fusion-project-structure) · [Naming](#2-naming) ·
[Parameters](#3-parameters-csv-to-fusion) · [Exports](#4-what-to-export-where) · [Day by day](#5-day-by-day) ·
[Checkpoints](#6-checkpoints-and-github-issues) · [Decisions with deadlines](#decisions-with-deadlines)

---

## 1. Fusion project structure

One Fusion project, **POISE**, with one design per subsystem. Subsystems are inserted into the top-level assembly as
**linked** components (Insert into Current Design keeps the link), so the 15:1 actuator is modelled once and appears
three times (J0, J1, J2 drive). Edit a subsystem in its own design; the assembly then shows *Update available*.

```
POISE (Fusion project)
├── 00 Assembly/
│   └── POISE arm               top level: skeleton + linked subsystems, joints, motion links
├── 10 Actuators/
│   ├── ACT15 actuator          M8325s + 15:1 Rev B cycloidal (J0 turret, J1 shoulder, J2 drive)
│   └── ACT10 wrist actuator    GL80 + 10:1 cycloidal (J3 drive, rides at the elbow)
├── 20 Arm/
│   ├── LINK1 belt 1            link 1, J2 drive pulley on the J1 axis, belt 1, elbow joint + 60T pulley
│   ├── LINK2 belt 2            link 2, J3 drive pulley on the J2 axis, belt 2, wrist joint + 48T pulley
│   └── WRIST tool end          J3 output, output encoder, load cell, tool holder, probe placeholder
├── 30 Rail/
│   ├── RAIL wall rail          2080 extrusions, HGR20 rails, belt drive, switches, bumpers, wall reference
│   └── CARRIAGE                carriage plate, 4 blocks, J0 shelf + gussets, belt clamps, trip dogs
├── 40 Test stand/
│   └── STAND J1 test stand     base, upright, lever, load link, indicator arm (ACT15 linked in)
└── 90 Purchased/               vendor STEP models opened once and saved as Fusion designs (read-only use)
```

Inside each design:
- **Every part is its own component** with one body. Never leave bodies loose at the design root.
- Model parts **in place** inside the subsystem design (top-down), driven by the user parameters, so a parameter
  change moves everything that depends on it.
- The top-level **POISE arm** design starts with a **skeleton** component: one sketch per joint plane with the joint
  axes placed from the layout parameters (`link1_len`, `sh_fwd`, `j0_out`, ...). Subsystems are jointed to the
  skeleton, not to each other, so a link length change only moves the skeleton.
- **Purchased parts** (motors, bearings, pulleys, HGR20 rails and blocks, load cell, steppers): use the vendor's STEP or
  Fusion's McMaster-Carr insert. Where no model exists, model only the envelope and the mounting features (bolt
  circle, pilot, shaft) from the vendor drawing, and add `(envelope)` to the component description.
- Fasteners: model only the ones that set clearances or that you need to count for the BOM (M4/M5 on the actuator,
  lag screws). Everything else goes in the BOM by hand.

## 2. Naming

| Thing | Rule | Example |
|---|---|---|
| Fusion design | `<CODE> <words>` | `ACT15 actuator` |
| Component | `<subsystem>_<part>` in lower case, hyphens inside words | `act15_motor-can`, `link1_pulley-60t` |
| Purchased component | `pur_<part number>` | `pur_61808-2rs`, `pur_m8325s` |
| Sketch | `sk_<what>` | `sk_ring-pins`, `sk_skeleton-side` |
| Construction plane / axis | `pl_<what>`, `ax_<what>` | `ax_j1` |
| Joint | `j_<what>` | `j_j1-shoulder`, `j_rail` |
| User parameter | lower-case snake case, prefix per table (`b1_`, `b2_`, `rail_`, `blk_`, `lay_`) | `b1_center` |
| Exported file | `<subsystem>_<part>_v<rev>.<ext>` ([cad/README.md](../cad/README.md)) | `act15_disc_v1.step`, `arm_assembly_v1.step` |

Subsystem slugs: `act15`, `act10`, `link1`, `link2`, `wrist`, `rail`, `carriage`, `stand`, `arm` (top level).
`<rev>` is the **hardware revision** (v1 is what gets built in January), not Fusion's save number. Put Fusion's version
number (for example "Fusion v23") in the commit message and the build log when you export, so every STEP can be traced
to a save.

## 3. Parameters: CSV to Fusion

The CSVs in the repo are the source of truth. Change a number in the CSV (or re-run the script that writes it), then
load it into Fusion again. Never change a parameter only in Fusion: the analysis scripts read the CSVs.

| Fusion design | CSVs to load | Written by |
|---|---|---|
| ACT15 actuator | [`cad/j1-test-stand/parameters.csv`](../cad/j1-test-stand/parameters.csv) | hand; checked by `stand_calcs.py` |
| STAND J1 test stand | same file (lever, indicator and stand rows) | hand |
| ACT10 wrist actuator | [`cad/j3-wrist-actuator/parameters.csv`](../cad/j3-wrist-actuator/parameters.csv) (new) | hand, from the cycloid tool's `j3_wrist_10to1` |
| LINK1 belt 1, LINK2 belt 2 | [`analysis/belts/output/fusion_parameters.csv`](../analysis/belts/output/fusion_parameters.csv) | `analysis/belts/poise_belt_drives.py` (don't edit by hand) |
| RAIL wall rail, CARRIAGE | [`cad/rail/parameters.csv`](../cad/rail/parameters.csv) (new) | hand, from [rail-and-carriage.md](rail-and-carriage.md) |
| POISE arm | belts CSV + rail CSV + [`cad/arm-layout/parameters.csv`](../cad/arm-layout/parameters.csv) (new) | hand; link lengths come from the belts CSV |
| WRIST tool end | none yet: dimensions come from the load cell and probe drawings | |

Notes on the new tables:
- `cad/arm-layout/parameters.csv` sets `link1_len = b1_center` and `link2_len = b2_center`, so the skeleton follows
  the belt script. Those are 386.26 mm and 308.91 mm (calculated), not the 0.38 / 0.30 m still in
  [`model/poise_arm.toml`](../model/poise_arm.toml); update the TOML from the CAD on Jan 5.
- The rail doc puts the J0 axis **160 mm** out from the block face and J1 **60 mm** above the block centre; the TOML's
  `turret_offset_y = 0.12` and `turret_offset_z = 0.05` are older assumptions. CAD settles it; then update the TOML.
- Rows with a **blank expression** are values nobody has sourced yet (GL80 dimensions, HGH20CA block length). The
  loader skips them and lists them. Fill them from the vendor drawing, never from memory.

### Option A: the loader script (try this first)

[`cad/fusion/LoadPoiseParameters/`](../cad/fusion/LoadPoiseParameters/) is a Fusion script that reads the CSVs above
and adds or updates user parameters in the open design.

1. Open the design (for example *ACT15 actuator*).
2. **Utilities → Add-Ins → Scripts and Add-Ins** (Shift+S), click **+** next to *My Scripts*, pick the
   `cad/fusion/LoadPoiseParameters` folder in your clone of the repo.
3. Run **LoadPoiseParameters**, type the number of the preset for this design (or 0 to pick CSVs yourself).
4. It shows how many parameters it will add and update, what it skips, and any name or unit conflicts. Click **Yes**.
5. Check **Modify → Change Parameters**: values should match the CSV.

It never deletes parameters and never changes a parameter's unit. It works out the order itself, so a parameter is
created after the ones its expression uses, and running it again only changes what differs.

> **Not yet run inside Fusion.** It was written against the documented Fusion API
> ([UserParameters.add](https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/UserParameters_add.htm),
> [ValueInput.createByString](https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/ValueInput_createByString.htm)).
> The CSV reading and ordering part is tested in CI (`cad/fusion/test_poise_params.py`); the Fusion calls are not. If it
> fails, the error box shows the traceback: note it in the build log and fall back to option B.

### Option B: by hand

**Modify → Change Parameters → +** (User Parameters), then for each row: Name, Unit, Expression, Comment. Enter rows in
file order (each file lists a parameter after the ones it uses). Fusion has no built-in CSV import for user
parameters. Unitless rows (tooth counts, pin counts) use **No Units**.

## 4. What to export where

| What | When | Where in the repo | Storage |
|---|---|---|---|
| STEP of each subsystem | at its checkpoint (section 6) and at freeze | `cad/step/<subsystem>_assembly_v1.step` | Git LFS |
| STEP of the whole arm | at freeze | `cad/step/arm_assembly_v1.step` | Git LFS |
| STEP of each machined part | when its drawing is done | `cad/step/<subsystem>_<part>_v1.step` | Git LFS |
| PDF drawings | machined parts of ACT15 and the stand by Jan 7, the rest as they're drawn | `cad/drawings/<subsystem>_<part>_v1.pdf` | plain Git (small; PDFs are not in `.gitattributes`) |
| STL | only parts you will actually print | `cad/stl/<subsystem>_<part>_v1.stl` | Git LFS |
| Disc DXF for the waterjet | already in the repo | `tools/cycloid/designs/j1_shoulder_15to1_revb/` | plain Git |
| Mass properties | Jan 5, and after any big change | `cad/mass-properties.csv` (columns: component, mass_kg, com_x_mm, com_y_mm, com_z_mm, material, fusion_version) | plain Git |
| Fusion archive (`.f3z`) of the top-level design | once, at freeze | `cad/f3d/arm_v1.f3z` | Git LFS |
| Live Fusion models | always | a **public share link** per design in a *Live models* table in [`cad/README.md`](../cad/README.md) | link only |

**Git LFS or link?** Commit files at **checkpoints and freeze only**, not every save: the live model and its history
stay in Fusion, and the share link covers "latest". GitHub Free includes **10 GiB** of LFS storage and 10 GiB of
bandwidth a month ([GitHub docs](https://docs.github.com/en/billing/concepts/product-billing/git-lfs)); a few dozen
STEP files and one archive per revision stay far below that. CI does not download LFS files (`actions/checkout` skips
them by default), so they cost nothing there.

**Text exports matter for reviews.** Claude cloud sessions can't download LFS files, so a STEP is invisible to them.
The mass-properties CSV, PDF drawings, interference notes in the build log and updated parameter CSVs are what let
the analysis scripts (and any reviewer) check the CAD.

To export a STEP: right-click the component in the browser → **Save As STEP**, or **File → Export → STEP**. For a
linked subsystem, export from its own design so it doesn't carry the skeleton.

## 5. Day by day

Each day ends with a Fusion save with a short description ("D3: discs and cams") and a line in
[`build-log.md`](build-log.md). Commit to the repo only at checkpoints.

| Day | Date | Work | Done when | Est. h | Actual h |
|---|---|---|---|---:|---:|
| 1 | Thu Dec 17 | **Setup.** Create the POISE project and folders (section 1). Check Simulation is available. Clone the repo, run `LoadPoiseParameters` in an empty test design with each preset, log whether it works. Run `ImportCycloidCSV` and Insert DXF once with the Rev B `disc1.dxf` (both are untested in Fusion). Download vendor models: M8325s (ODrive), 61903, 61801, 61808 bearings, HGR20 rail + HGH20CA block, Optibelt pulleys if available. | Project exists, both scripts tried (results in the build log), purchased models in *90 Purchased* | 3 | |
| 2 | Fri Dec 18 | **ACT15, motor side.** Load parameters. Motor (purchased or envelope), motor plate (part 1), motor can + bulkhead (part 2) with the 16 ring-pin bores on `ring_pcd`, lock port. | Parts 1 and 2 fully driven by parameters; change `mot_od` and the can follows | 4.5 | |
| 3 | Sat Dec 19 | **ACT15, gear train.** Insert `disc1.dxf` in its own component, extrude `disc_t`; second disc as a copy turned 180° (the report says that's valid). Input shaft with two cams at `ecc`, 180° apart (part 4). Lock ring (part 3). 61903 bearings on the cams. Ring and output pins (part 10). | Discs sit on the cams with the right eccentricity; Measure across lobe tips = `disc_od` (74.76 mm) | 5 | |
| 4 | Sun Dec 20 | **ACT15, output side.** Pin support ring (6), output carrier with the 61801 recess and hub (7), end cap with the 61808 seat and circlip grooves (8), spacers (9), 61808 pair, output face (6× M4 + 2× Ø4 dowels on `hub_bc`). | Every part in [test-stand-design.md section 4](test-stand-design.md#4-housing-concept-parts-to-cad-in-fusion) exists | 4.5 | |
| 5 | Mon Dec 21 | **ACT15 check.** Joints: revolute input, revolute output, and a Motion Link input:output = 15:1 so you can drive it. **Inspect → Interference** on the whole actuator; check each 0.5 mm running gap; Section Analysis through the axis vs [`stackup.svg`](../cad/j1-test-stand/stackup.svg). Physical material on every part; note the mass vs the 0.90 kg estimate. Export STEP. **Checkpoint C1.** | No interference; stack-up length within 1 mm of `calcs.md`; STEP committed | 4 | |
| 6 | Tue Dec 22 | **Disc FEA** per [fea-plan.md](fea-plan.md): LC2 load set from `fea_loads.py`, 7075-T6 (or whatever the material decision is), mesh convergence, fill in the results tables with solved numbers only. **Checkpoint C2.** | fea-plan results tables filled from real solves | 5 | |
| 7 | Wed Dec 23 | **STAND J1 test stand.** New design, link ACT15 in. Base plate, upright (`mot_plate_t`), lever (`lever_r`, `lever_t`, `lever_h`), load link and turnbuckle mount for the S-beam cell, unloaded indicator arm at `ind_r`, input lock pin access, Prony brake clamp. Axis at `axis_h`. **Checkpoint C3.** | You can trace every test in test-stand-design.md section 7 on the model; STEP committed | 5 | |
| | Dec 24, 25 | off | | | |
| 8 | Sat Dec 26 | **Turret (J0) and shoulder.** In *POISE arm*: load parameters, draw the skeleton (rail axis, J0 axis, J1 axis, layout pose). Link ACT15 three times: J0 (vertical axis, output up), J1 and J2 drive side by side on the J1 axis with `drive_gap`. Turret bracket that carries both on the J0 output, with the J1 output free to swing link 1. Check the 61808 pair's moment loading against the real link offset (test-stand-design.md section 3). | Three actuators placed on the skeleton; turret bracket modelled | 5 | |
| 9 | Sun Dec 27 | **ACT10 wrist actuator.** Same layout as ACT15, scaled: load its CSV, fill the blank GL80 rows from the CubeMars drawing, insert `j3_wrist_10to1/disc1.dxf`, pick the eccentric and output bearings (none chosen yet: note the picks in the build log). Keep the 30 mm hollow shaft clear for cables. | ACT10 exists with no blank parameters; mass vs the 0.70 kg estimate noted | 5 | |
| 10 | Mon Dec 28 | **LINK1 belt 1.** Load the belts CSV. Small 30T pulley on 2× 6804 on the Ø20 stub fixed to link 1, bolted to the J2 drive's output face; 60T pulley at the elbow (pocketed between hub and teeth); belt as a 25 mm band on the pitch circles at `b1_center`; slotted backside idler with `b1_idler_travel`. Link 1 structure (plate pair or tube) between the J1 output face and the elbow bearings. Needs the **reach decision**. | Belt wraps both pulleys at the calculated centre; idler slot covers the travel; no rub between belt and link | 5 | |
| 11 | Tue Dec 29 | **LINK2 belt 2.** Same pattern: 24T on 2× 6803 on the Ø17 stub at the elbow driven by ACT10, 48T at the wrist, 9 mm belt at `b2_center`, idler. ACT10 body fixed to link 1. Link 2 structure. | Same checks as belt 1 | 4.5 | |
| 12 | Wed Dec 30 | **WRIST tool end.** J3 joint bearings, output encoder magnet and board, load cell (SparkFun TAL220 10 kg bar proposed in the BOM, FRC-1; get its drawing), tool holder, ultrasound probe placeholder (Ø36 mm as in the viewer, assumed; `tool_len` to the tip). Run a quick Motion Link check of the belt coupling (J1 moves → elbow angle changes by 1/`belt1_ratio`). **Checkpoint C4.** | Arm from J0 to probe tip modelled; belt coupling behaves as in [belt-drives.md](belt-drives.md) | 3.5 | |
| | Dec 31, Jan 1 | off | | | |
| 13 | Sat Jan 2 | **RAIL wall rail.** Load the rail CSV. Two 2080 extrusions against a wall reference plane with stud lines every `stud_oc`; HGR20 rails at `rail_spacing`; lag screws at `lag_off` (check head clearance to the 44 mm blocks); NEMA 23 + 20T pulley at one end, idler on a slotted mount at the other, 15 mm belt; limit and overtravel switches, bumpers, end blocks. Needs the **wall type** for the anchors (model the rest anyway). | Carriage travel in the model = `rail_travel` (640 mm) between the limit switches | 5 | |
| 14 | Sun Jan 3 | **CARRIAGE.** Plate (`car_len` × `car_wid` × `car_t`), 4 HGH20CA blocks on `blk_pitch` × `rail_spacing`, J0 shelf (`shelf_depth`) with gussets, belt clamps, trip dogs, drag chain envelope. Static stress check of the shelf under the 38.3 N·m worst moment (rail doc section 5, calculated). **Checkpoint C5.** | Shelf deflection and stress from a real solve noted in rail-and-carriage.md | 4.5 | |
| 15 | Mon Jan 4 | **Full assembly.** Link RAIL and CARRIAGE into *POISE arm*. Joints: slider (rail, limits 0 to 640 mm), J0 to J3 revolutes with the `lim_*` limits, Motion Links for both belts. Drive each joint through its range: interference at the extremes, belt and cable clearance, probe reaches the phantom zone in the [workspace study](../software/studies/output/workspace_results.md). Pick a spot for the electronics box. | No interference across the joint ranges you need; list of collisions and the limit each one sets | 5 | |
| 16 | Tue Jan 5 | **Feed CAD back.** Export `cad/mass-properties.csv`. Update `model/poise_arm.toml` (masses, link lengths, offsets), then re-run `analysis/sizing`, `analysis/belts`, `analysis/rail` and `software/studies/workspace_reach.py`. Compare torques with the estimate-based ones. **Checkpoint C6.** | Every TOML value tagged `[cad]`, scripts re-run, torque changes listed | 4 | |
| 17 | Wed Jan 6 | **Fix list.** Whatever day 16 broke (for example a joint torque above a motor's rating with the real masses), plus anything left from earlier days. Buffer if nothing broke. | Fix list empty or each item filed as an issue | 4 | |
| 18 | Thu Jan 7 | **Drawings for ordering.** PDF drawings of every machined ACT15 and stand part: fits (H7, k5), the match-drilled ring pin note, thread callouts, material. These are what January's build needs first. | One PDF per machined part in `cad/drawings/` | 5 | |
| 19 | Fri Jan 8 | **Printed parts and BOM.** STL for printed parts (covers, spacers, cable guides; depends on whether you have a printer at home). Update `docs/bom.csv` from the CAD: fasteners counted, bearing and pulley quantities, anything CAD added or removed. **Checkpoint C7.** | BOM matches the model; STLs committed | 4 | |
| 20 | Sat Jan 9 | **Freeze prep.** Export all subsystem STEPs and the arm STEP, the `.f3z` archive, share links in `cad/README.md`, PR into main, tag `design-freeze-v1` after merge. **Checkpoint C8.** | PR merged, tag pushed, M1 milestone closed | 3 | |
| | Sun Jan 10 | buffer; **M1 Design freeze** | | 0 to 3 | |
| | | | **Total** | **≈ 89** | |

The order is by dependency: ACT15 first because J1 is built and tested first (Phase 2) and it sets the turret and
link 1 interfaces; FEA and the stand next because they finish everything needed to order J1; then outwards along the
arm; the rail last because nothing on the arm depends on it except the J0 mounting face.

If you fall behind, cut in this order: day 19 STLs → day 14 shelf sim (hand calc instead) → day 12 detail. Never cut
days 2 to 7: they are what Phase 2 builds from.

## 6. Checkpoints and GitHub issues

Each checkpoint is one branch and one pull request that closes or updates the issue. Use a branch per checkpoint
(`cad/act15-v1`, `cad/stand-v1`, ...) and write "Closes #11" in the PR description.

| Checkpoint | Day | Issue | Commit | Tag |
|---|---|---|---|---|
| C1 ACT15 modelled, no interference | 5 (Dec 21) | [#11 CAD: J1 cycloidal gearbox v1](https://github.com/iyeravyukt/poise/issues/11) | `cad/step/act15_assembly_v1.step`, build log | `gearbox-v1` |
| C2 Disc FEA done | 6 (Dec 22) | [#12 FEA: cycloidal disc stress and deflection](https://github.com/iyeravyukt/poise/issues/12) | filled tables in `docs/fea-plan.md`, result plots as SVG or PDF | |
| C3 Test stand modelled | 7 (Dec 23) | [#13 CAD: single-joint test stand](https://github.com/iyeravyukt/poise/issues/13) | `cad/step/stand_assembly_v1.step` | |
| C4 Arm J0 to tool modelled | 12 (Dec 30) | [#9 Size J2/J3 belts and pulleys](https://github.com/iyeravyukt/poise/issues/9) (CAD confirms the fit), progress on [#14](https://github.com/iyeravyukt/poise/issues/14) | link, actuator and wrist STEPs | |
| C5 Rail and carriage modelled | 14 (Jan 3) | progress on [#14 CAD: full arm and rail assembly](https://github.com/iyeravyukt/poise/issues/14) | rail and carriage STEPs, shelf result in rail doc | |
| C6 CAD masses fed back | 16 (Jan 5) | [#6 Joint torque sizing](https://github.com/iyeravyukt/poise/issues/6), [#5 Requirements](https://github.com/iyeravyukt/poise/issues/5) (reach as built) | `cad/mass-properties.csv`, updated `model/poise_arm.toml`, re-run script outputs | |
| C7 BOM from CAD | 19 (Jan 8) | [#16 BOM v1](https://github.com/iyeravyukt/poise/issues/16) | `docs/bom.csv`, drawings, STLs | |
| C8 Design freeze | 20 (Jan 9) | closes [#14](https://github.com/iyeravyukt/poise/issues/14), milestone **M1 Design freeze** | arm STEP, `.f3z`, share links | `design-freeze-v1` |

Not CAD, but due in the same milestone: [#15 Wiring and e-stop diagram](https://github.com/iyeravyukt/poise/issues/15)
(day 15 gives the electronics box location and cable lengths).

## Decisions with deadlines

These are open in the other design docs. Each one has a day it blocks; until then, model with the proposal.

| Decision | Proposal (from) | Blocks | Decide by |
|---|---|---|---|
| Can the M8325s rotor bearings take ~226 N radial (calculated)? Ask ODrive | If no: add a bulkhead bearing and a flexible coupling ([test-stand-design.md](test-stand-design.md)) | Day 3 shaft design | Dec 19 |
| Disc material | 7075-T6, Rev B geometry ([disc-material-trade-study.md](disc-material-trade-study.md)) | Day 6 FEA material | Dec 22 |
| Reach: L1/L2 | 1000-5M + 800-5M belts, 0.815 m reach ([belt-drives.md](belt-drives.md)); or 950-5M for ~0.79 m | Day 10 link 1 | Dec 28 |
| Wall type and location | Wood studs 16 in o.c. (assumed, [rail-and-carriage.md](rail-and-carriage.md)) | Day 13 anchors only | Jan 2 |
| Load cell part | SparkFun TAL220 10 kg straight bar ([bom.csv](bom.csv) FRC-1, proposed) | Day 12 tool end | Dec 30 |
| 3D printer at home? | Assumed no: printed parts go to the Invention Studio | Day 19 STLs | Jan 7 |
