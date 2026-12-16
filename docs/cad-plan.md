# Winter break CAD plan (SolidWorks)

**Goal:** the arm and the J1 test stand modelled in SolidWorks by the **M1 Design freeze on Sun 10 Jan 2027**, with
**fully toleranced part drawings (ASME Y14.5 GD&T)** for every machined part of the 15:1 actuator (ACT15) and the test
stand, so J1 can be ordered and machined in January. The rest of the drawings follow after the freeze, before each
part is made ([section 7](#7-after-the-freeze)).

**Why SolidWorks:** Avyukt's call (16 Dec 2026): SolidWorks part drawings with GD&T match what mechanical internship
postings ask for. This replaces the earlier Fusion plan; the Fusion version is in git history.

**Status: plan only.** Nothing has been modelled or drawn yet. Hour figures are my **estimates** from part counts,
not measurements. Fill in the *Actual h* column as you go.

Contents: [Before day 1](#0-before-day-1-where-solidworks-runs) · [File structure](#1-file-structure) ·
[Naming](#2-naming-and-custom-properties) · [Parameters](#3-parameters-csv-to-solidworks-global-variables) ·
[Exports](#4-what-to-export-where) · [Day by day](#5-day-by-day) · [Checkpoints](#6-checkpoints-and-github-issues) ·
[After the freeze](#7-after-the-freeze) · [Decisions with deadlines](#decisions-with-deadlines)

Drawing and GD&T rules, the proposed fits and the datum scheme for each ACT15 part are in
[drawings-and-gdt.md](drawings-and-gdt.md).

---

## 0. Before day 1: where SolidWorks runs

SolidWorks is a **Windows-only** program. Dassault's
[system requirements](https://www.solidworks.com/support/system-requirements) list Windows clients on x86-64
processors; for macOS they list only the eDrawings viewer. They do list **Parallels Desktop** as a tested hypervisor
(26.0.1 for SOLIDWORKS 2026), but the same page lists only x86-64 processors, so it does not say that Windows on an
Apple-silicon Mac is supported. Your laptop is an Apple-silicon MacBook Pro.

Options, in the order I'd try them:

| Option | Gain | Cost |
|---|---|---|
| Georgia Tech lab or virtual lab machine with SolidWorks | Supported setup, campus licence | Campus access over break; files must live on a drive you can reach from home |
| Parallels + Windows 11 on the Mac | Works at home | Not confirmed supported on Apple silicon; GPU-heavy views can be slow; keep files on the Windows disk, not a Mac shared folder |
| A Windows PC (family, friend, lab loaner) | Supported | Availability |

**Licence:** Georgia Tech provides SolidWorks to engineering students (check OIT's software page for the current
route; I didn't confirm it). Check on day 1 that **SOLIDWORKS Simulation** appears under *Tools → Add-Ins*: the disc
FEA on day 6 needs it. If it doesn't, run the FEA in Fusion's Simulation on the Mac (free education licence) from a
STEP of the disc: [fea-plan.md](fea-plan.md) covers both.

## 1. File structure

SolidWorks keeps files on disk, not in a cloud project, so the repo is the project. Work in a clone of the repo on the
Windows side, in `cad/sw/`. Native SolidWorks files are stored with Git LFS (`.gitattributes`); commit them at
checkpoints only, not every save.

```
cad/sw/
├── templates/        poise-part.prtdot, poise-assembly.asmdot, poise-drawing.drwdot, poise-b.slddrt (sheet format)
├── 00-arm/           arm.SLDASM (top level), arm_skeleton.SLDPRT (joint axes from the layout globals)
├── 10-act15/         act15.SLDASM + its parts (motor plate, can, lock ring, shaft, disc, ring, carrier, end cap, spacers)
├── 11-act10/         act10.SLDASM + parts (same layout, scaled)
├── 20-link1/         link1.SLDASM: link 1 structure, belt 1, pulleys, idler
├── 21-link2/         link2.SLDASM: link 2 structure, belt 2, pulleys, idler
├── 22-wrist/         wrist.SLDASM: J3 output, encoder, load cell, tool holder, probe envelope
├── 30-rail/          rail.SLDASM: extrusions, HGR20 rails, drive, switches
├── 31-carriage/      carriage.SLDASM: plate, blocks, J0 shelf, gussets, clamps
├── 40-stand/         stand.SLDASM: base, upright, lever, load link, indicator arm (ACT15 inserted)
└── 90-purchased/     vendor STEP files opened once and saved as SLDPRT (motors, bearings, rails, pulleys, load cell)
```

How to model (all of this shows up in the drawings, so it is worth doing from the start):
- **Every part is its own SLDPRT**, built bottom-up, with its driving dimensions set equal to global variables
  (section 3). Avoid in-context (external) references between parts: they make drawings and reuse fragile. Where a
  part must follow another, both read the same global variable instead.
- **Assemblies mate to a skeleton.** `arm_skeleton.SLDPRT` holds one sketch per joint plane with the joint axes placed
  from `link1_len`, `sh_fwd`, `j0_out`, ... Subassemblies mate to the skeleton's axes and planes, not to each other, so
  a link length change only moves the skeleton. ACT15 is one subassembly inserted three times (J0, J1, J2 drive).
- **Design for the drawing.** Put the datum features (section 3 of [drawings-and-gdt.md](drawings-and-gdt.md)) on the
  first sketch/feature of each part, so their dimensions come straight from the model.
- **Purchased parts:** vendor STEP where it exists (ODrive for the M8325s, HIWIN for HGR20/HGH20CA, McMaster for
  bearings and pins). Where none exists, model the envelope and the mounting features from the vendor drawing and put
  `(envelope)` in the Description property. Bearings and standard pins can also come from SolidWorks **Toolbox** if your
  licence includes it.
- **Fasteners:** model only the ones that set clearances or that the BOM needs counted (M4/M5 on the actuator, lag
  screws); Toolbox or McMaster models.
- **Material** on every part (*Edit Material*). Mass properties and the drawing title block read it.

## 2. Naming and custom properties

| Thing | Rule | Example |
|---|---|---|
| Part / assembly file | `<subsystem>_<part>` lower case, hyphens inside words | `act15_disc.SLDPRT`, `act15.SLDASM` |
| Drawing file | same name as the part (SolidWorks pairs them by name) | `act15_disc.SLDDRW` |
| Purchased part | `pur_<part number>` | `pur_61808-2rs.SLDPRT`, `pur_m8325s.SLDPRT` |
| Part number (custom property `PartNo`) | `P-<SUBSYSTEM>-<nn>`, nn from the part tables | `P-ACT15-05` (disc, part 5 in [test-stand-design.md §4](test-stand-design.md#4-housing-concept-parts-to-cad)) |
| Revision (custom property `Revision`) | hardware revision, letters from `A` | `A` for what gets built in January |
| Sketch | `sk_<what>` | `sk_ring-pins` |
| Reference plane / axis | `pl_<what>`, `ax_<what>` | `ax_j1` |
| Mate | rename the important ones `m_<what>` | `m_j1-shoulder`, `m_rail-slide` |
| Global variable | lower-case snake case from the CSV | `ring_pcd` |
| Exported file | `<subsystem>_<part>_rev<rev>.<ext>` | `act15_disc_revA.pdf`, `act15_disc_revA.step` |

Subsystem slugs: `act15`, `act10`, `link1`, `link2`, `wrist`, `rail`, `carriage`, `stand`, `arm`.

Custom properties on every part (put them in the part template so they exist from the start): `PartNo`,
`Description`, `Revision`, `Material` (link to the material: `"SW-Material@<part>.SLDPRT"`), `Finish`, `DrawnBy`,
`CheckedBy`, `Source` (`made` or `purchased`). The drawing title block and the assembly BOM table read these, so the
BOM in `docs/bom.csv` can be checked against the model.

## 3. Parameters: CSV to SolidWorks global variables

The CSVs in the repo are the source of truth, and the arm numbers in them must match
[`model/poise_arm.toml`](../model/poise_arm.toml) (CI checks this). Never change a value only in SolidWorks: the analysis
scripts read the CSVs and the TOML.

[`cad/solidworks/make_equations.py`](../cad/solidworks/make_equations.py) turns the CSVs into one SolidWorks
**global-variable file** per subsystem in [`cad/solidworks/equations/`](../cad/solidworks/equations/). Each part and
assembly **links** to its file, so editing a CSV and re-running the script updates every linked part on rebuild.

| Equations file | Link it in | Made from | CSV written by |
|---|---|---|---|
| `act15.txt` | every ACT15 part and `act15.SLDASM`; every STAND part | [`cad/j1-test-stand/parameters.csv`](../cad/j1-test-stand/parameters.csv) | hand; checked by `stand_calcs.py` |
| `act10.txt` | ACT10 parts and assembly | [`cad/j3-wrist-actuator/parameters.csv`](../cad/j3-wrist-actuator/parameters.csv) | hand, from the cycloid tool's `j3_wrist_10to1` |
| `belts.txt` | LINK1 and LINK2 parts and assemblies | [`analysis/belts/output/cad_parameters.csv`](../analysis/belts/output/cad_parameters.csv) | `analysis/belts/poise_belt_drives.py` (don't edit by hand) |
| `rail.txt` | RAIL and CARRIAGE parts and assemblies | [`cad/rail/parameters.csv`](../cad/rail/parameters.csv) | hand, from [rail-and-carriage.md](rail-and-carriage.md) |
| `arm.txt` | `arm.SLDASM` and `arm_skeleton.SLDPRT` | belts CSV + rail CSV + [`cad/arm-layout/parameters.csv`](../cad/arm-layout/parameters.csv) | hand; link lengths come from the belts CSV |

Each line is one global variable, for example:

```
"can_id"= "mot_od" + 2 * "can_clear"   'Motor can inner diameter
```

Plain numbers carry their unit (`92mm`, `30deg`), so a value doesn't depend on the document's unit setting. Rows
with a blank expression (values nobody has sourced yet, like the GL80 dimensions and the HGH20CA block length) are
left out and listed when the script runs. Fill them from the vendor drawing, never from memory.

**After editing a CSV:**

```bash
python cad/solidworks/make_equations.py     # rewrites cad/solidworks/equations/*.txt
pytest -q cad/solidworks                    # same numbers as the CSVs, arm values match poise_arm.toml
```

Then in SolidWorks rebuild (Ctrl+Q). CI fails if a CSV changed and the equations files weren't regenerated.

**Linking a file (do it once per part, in the part template if you like):** *Tools → Equations* (or right-click
*Equations* in the FeatureManager tree → *Manage Equations*), then **Link to external file** and pick the `.txt`. The
exact button names move between versions; SolidWorks' help topic
[Exporting and Linking Equations to External Files](https://help.solidworks.com/2023/English/SolidWorks/sldworks/t_exporting_and_linking_equations.htm)
has the current steps. Then set a dimension to a global variable by typing `=` in its value box and picking the
variable. Set **Angular equation units** to *Degrees* in the Equations dialog
([operators and functions](https://help.solidworks.com/2024/english/SolidWorks/sldworks/r_operators_functions_and_constants.htm)),
and the document units to **MMGS**.

> **Not yet read by SolidWorks.** The file format is the one SolidWorks writes when it exports equations
> (`"name"= value 'comment`, CRLF line ends), produced by plain text processing and tested only against the CSVs.
> Day 1 checks it: make a part, add one global variable by hand, export it, and compare the line with
> `act15.txt`. If SolidWorks rejects a line, note it in the build log and fix the script; typing the variables by
> hand from the CSV (in file order) always works.

**Disc profiles** come in as DXF: *File → Open* the design's `disc1.dxf`, choose **Import to existing part / 2D
sketch** in the DXF/DWG import wizard with units **millimetres**, then extrude to `disc_t`. Details and the layer
names: [cycloid-cad-import.md](cycloid-cad-import.md).

## 4. What to export where

| What | When | Where in the repo | Storage |
|---|---|---|---|
| Native SolidWorks files (`cad/sw/**`) | at checkpoints and freeze | `cad/sw/` | Git LFS |
| **PDF drawings** | when a drawing is released (section 5, [drawings-and-gdt.md](drawings-and-gdt.md)) | `cad/drawings/<subsystem>_<part>_rev<rev>.pdf` | plain Git |
| STEP of each machined part | with its drawing (the shop or a quote service may want it) | `cad/step/<subsystem>_<part>_rev<rev>.step` | Git LFS |
| STEP of each subsystem and the arm | at checkpoints and freeze | `cad/step/<subsystem>_assembly_rev<rev>.step` | Git LFS |
| eDrawings (`.easm`, `.eprt`) of the arm and ACT15 | at freeze | `cad/edrawings/` | Git LFS (open on the Mac with eDrawings) |
| DXF flat patterns for waterjet/laser | when a plate part's drawing is released | `cad/dxf/<subsystem>_<part>_rev<rev>.dxf` | plain Git |
| STL | only parts you will print | `cad/stl/<subsystem>_<part>_rev<rev>.stl` | Git LFS |
| Mass properties | day 17, and after any big change | `cad/mass-properties.csv` (columns: component, mass_kg, com_x_mm, com_y_mm, com_z_mm, material, sw_file) | plain Git |
| Disc DXF for machining | already in the repo | `tools/cycloid/designs/j1_shoulder_15to1_revb/` | plain Git |

**Why both LFS and text exports:** GitHub Free includes 10 GiB of LFS storage and 10 GiB of bandwidth a month
([GitHub docs](https://docs.github.com/en/billing/concepts/product-billing/git-lfs)), plenty for checkpoint commits.
But Claude cloud sessions and CI can't read LFS files, so the PDFs, the mass-properties CSV, the parameter CSVs and the
build log are what let the analysis scripts (and any reviewer) check the CAD.

PDF from SolidWorks: *File → Save As → Adobe PDF* from the drawing. STEP: *File → Save As → STEP AP214* (or AP242
if offered, which can carry the GD&T as semantic PMI only if you used MBD; plain AP214 geometry is fine here).

## 5. Day by day

Each day ends with a save and a line in [`build-log.md`](build-log.md) (what you did, actual hours, anything that
didn't work). Commit to the repo only at checkpoints.

Assumptions: about **4 to 6 hours a day**, Dec 24, 25, 31 and Jan 1 off, and that you've made SolidWorks parts and
drawings before (if not, add about 6 h across days 1 and 7 for the first drawing). The **rail and carriage move to
after the freeze**: nothing on the arm depends on them except the J0 mounting face, and it frees the time the drawings
need.

| Day | Date | Work | Done when | Est. h | Actual h |
|---|---|---|---|---:|---:|
| 1 | Thu Dec 17 | **Setup.** Pick where SolidWorks runs (section 0) and install. Check Simulation and Toolbox under Add-Ins. Make the templates: part (MMGS, Degrees for equations, the custom properties of section 2), assembly, and drawing (**ANSI** drafting standard, third-angle, B-size sheet format with the title block and general tolerance block from [drawings-and-gdt.md §1](drawings-and-gdt.md#1-drawing-standard-and-template)). Run `make_equations.py`, link `act15.txt` into a test part and do the format check from section 3. Import the Rev B `disc1.dxf` once. Download vendor models into `90-purchased/`. | SolidWorks runs, templates saved in `cad/sw/templates/`, equations file and DXF import tried (results in the build log) | 6 | |
| 2 | Fri Dec 18 | **ACT15, motor side.** Motor (purchased or envelope), motor plate (part 1), motor can + bulkhead (part 2) with the 16 ring-pin bores on `ring_pcd`, lock port. Add the locating pilots proposed in [drawings-and-gdt.md §3](drawings-and-gdt.md#3-act15-parts-datums-and-gdt) as you go. | Parts 1 and 2 driven by global variables; change `mot_od` and the can follows | 4.5 | |
| 3 | Sat Dec 19 | **ACT15, gear train.** Disc from `disc1.dxf`, extruded `disc_t`; second disc as a second instance turned 180° (the report says that's valid). Input shaft with two cams at `ecc`, 180° apart (part 4). Lock ring (part 3). 61903 bearings on the cams. Ring and output pins (part 10). | Discs sit on the cams with the right eccentricity; Measure across lobe tips = `disc_od` (74.76 mm) | 5 | |
| 4 | Sun Dec 20 | **ACT15, output side.** Pin support ring (6), output carrier with the 61801 recess and hub (7), end cap with the 61808 seat and circlip grooves (8), spacers (9), 61808 pair, output face (6× M4 + 2× Ø4 dowels on `hub_bc`). | Every part in [test-stand-design.md §4](test-stand-design.md#4-housing-concept-parts-to-cad) exists | 4.5 | |
| 5 | Mon Dec 21 | **ACT15 check.** Mates: concentric + coincident for each bearing, a **Gear mate** 15:1 between input and output so you can drive it. *Tools → Evaluate → Interference Detection* on the whole actuator; check each 0.5 mm running gap; a section view through the axis vs [`stackup.svg`](../cad/j1-test-stand/stackup.svg). Material on every part; note the mass vs the 0.90 kg estimate. Export STEP. **Checkpoint C1.** | No interference; stack-up length within 1 mm of `calcs.md`; STEP committed | 4 | |
| 6 | Tue Dec 22 | **Disc FEA** per [fea-plan.md](fea-plan.md) in SolidWorks Simulation (or Fusion, section 0): LC2 load set from `fea_loads.py`, 7075-T6 (or the material decision), mesh convergence, fill in the results tables with solved numbers only. **Checkpoint C2.** | fea-plan results tables filled from real solves | 5 | |
| 7 | Wed Dec 23 | **ACT15 tolerancing, then drawings 1.** Work the two stack-ups in [drawings-and-gdt.md §4](drawings-and-gdt.md#4-tolerance-stack-ups-to-do-before-releasing-act15) (axial running gaps; ring-pin circle vs input axis) and settle the fits. Draw the three hardest parts: **disc** (5), **end cap** (8), **can + bulkhead** (2) with datums, fits and GD&T. | Stack-ups written up in `docs/act15-tolerance-stackup.md`; three drawings pass the checklist in [drawings-and-gdt.md §6](drawings-and-gdt.md#6-drawing-checklist) | 6.5 | |
| | Dec 24, 25 | off | | | |
| 8 | Sat Dec 26 | **ACT15 drawings 2.** Output carrier (7), input shaft (4), lock ring (3), pin support ring (6), motor plate (1), spacers (9, one tabulated drawing). Assembly drawing of ACT15 with a BOM table and balloons. | All 8 ACT15 part drawings + assembly drawing exported as PDF to `cad/drawings/` | 6 | |
| 9 | Sun Dec 27 | **STAND J1 test stand.** New assembly, ACT15 inserted. Base plate, upright (`mot_plate_t`), lever (`lever_r`, `lever_t`, `lever_h`), load link and turnbuckle mount for the S-beam cell, unloaded indicator arm at `ind_r`, input lock pin access, Prony brake clamp. Axis at `axis_h`. **Checkpoint C3.** | You can trace every test in test-stand-design.md §7 on the model; STEP committed | 5 | |
| 10 | Mon Dec 28 | **Stand drawings + J1 drawing pack.** About 5 plate/bar drawings (base, upright, lever, load-link mount, indicator arm): face/edge/edge datums, bolt pattern positions, perpendicularity of the upright to the base. Re-check all ACT15 drawings against the checklist with fresh eyes. **Checkpoint C3b: J1 drawing pack, rev A.** | Every machined ACT15 and stand part has a PDF drawing; DXFs for the plate parts | 5 | |
| 11 | Tue Dec 29 | **Turret (J0) and shoulder.** `arm.SLDASM`: link `arm.txt`, draw the skeleton (rail axis, J0 axis, J1 axis, layout pose). Insert ACT15 three times: J0 (vertical axis, output up), J1 and J2 drive side by side on the J1 axis with `drive_gap`. Turret bracket that carries both on the J0 output. Check the 61808 pair's moment loading against the real link offset (test-stand-design.md §3). | Three actuators placed on the skeleton; turret bracket modelled | 5 | |
| 12 | Wed Dec 30 | **ACT10 wrist actuator.** Copy ACT15's parts with *Pack and Go* into `11-act10/`, relink to `act10.txt`, fill the blank GL80 rows from the CubeMars drawing, insert `j3_wrist_10to1/disc1.dxf`, pick the eccentric and output bearings (note the picks in the build log). Keep the 30 mm hollow shaft clear for cables. | ACT10 exists with no blank parameters; mass vs the 0.70 kg estimate noted | 5 | |
| | Dec 31, Jan 1 | off | | | |
| 13 | Sat Jan 2 | **LINK1 belt 1.** Link `belts.txt`. 30T pulley on 2× 6804 on the Ø20 stub fixed to link 1, bolted to the J2 drive's output face; 60T pulley at the elbow; belt as a 25 mm band on the pitch circles at `b1_center`; slotted backside idler with `b1_idler_travel`. Link 1 structure between the J1 output face and the elbow bearings. Needs the **reach decision**. | Belt wraps both pulleys at the calculated centre; idler slot covers the travel; no rub between belt and link | 5 | |
| 14 | Sun Jan 3 | **LINK2 belt 2.** Same pattern: 24T on 2× 6803 on the Ø17 stub at the elbow driven by ACT10, 48T at the wrist, 9 mm belt at `b2_center`, idler. ACT10 body fixed to link 1. Link 2 structure. | Same checks as belt 1 | 4.5 | |
| 15 | Mon Jan 4 | **WRIST tool end.** J3 joint bearings, output encoder magnet and board, load cell (TAL220 proposed, BOM FRC-1; get its drawing), tool holder, probe placeholder (Ø36 mm, assumed; `tool_len` to the tip). Gear mates for the belts (J1 moves → elbow angle changes by 1/`belt1_ratio`). **Checkpoint C4.** | Arm from J0 to probe tip modelled; belt coupling behaves as in [belt-drives.md](belt-drives.md) | 3.5 | |
| 16 | Tue Jan 5 | **Full arm assembly (turret to tool).** Limit angle mates from `lim_*`. Drive each joint through its range: interference at the extremes, belt and cable clearance, probe reaches the phantom zone in the [workspace study](../software/studies/output/workspace_results.md). The J0 face is the interface the carriage will meet later. Pick a spot for the electronics box. | No interference across the joint ranges you need; list of collisions and the limit each one sets | 4 | |
| 17 | Wed Jan 6 | **Feed CAD back.** *Tools → Evaluate → Mass Properties* per subassembly into `cad/mass-properties.csv`. Update `model/poise_arm.toml` (masses, link lengths, offsets), then re-run the scripts in [design-summary.md](design-summary.md). Compare torques with the estimate-based ones. Carriage masses stay estimates until the rail CAD. **Checkpoint C6.** | Every arm value in the TOML tagged `[cad]`, scripts re-run, torque changes listed | 4 | |
| 18 | Thu Jan 7 | **Fix list.** Whatever day 17 broke (for example a joint torque above a motor's rating with the real masses), and any drawing that changed because of it (bump to rev B only if it was already sent out). Buffer if nothing broke. | Fix list empty or each item filed as an issue | 4 | |
| 19 | Fri Jan 8 | **Printed parts and BOM.** STL for printed parts (depends on whether you have a printer at home). Update `docs/bom.csv` from the assembly BOM table: fasteners counted, bearing and pulley quantities, anything CAD added or removed. **Checkpoint C7.** | BOM matches the model; STLs committed | 4 | |
| 20 | Sat Jan 9 | **Freeze prep.** Export subsystem and arm STEPs, eDrawings, commit `cad/sw/`, PR into main, tag `design-freeze-v1` after merge. **Checkpoint C8.** | PR merged, tag pushed, M1 milestone closed | 3 | |
| | Sun Jan 10 | buffer; **M1 Design freeze** | | 0 to 3 | |
| | | | **Total to the freeze** | **≈ 94** | |

**What changed from the Fusion plan (≈ 89 h):** **+15.5 h** for SolidWorks setup and templates (+3), the ACT15
stack-ups and GD&T drawings (+7.5 over the half day of basic drawings the old plan had) and the stand drawings (+5);
**−10.5 h** by moving the rail and carriage after the freeze and shortening the full assembly that no longer includes
them. Net about 94 h, about 4.7 h a day. Add about **44 h after the freeze** for the remaining drawings and the rail
([section 7](#7-after-the-freeze)), so the whole CAD and drawing job is about **138 h**, not 89.

If you fall behind, cut in this order: day 19 STLs → day 15 detail → day 12 ACT10 detail (envelope only). Never cut
days 2 to 10: they are what the J1 build and the drawing portfolio come from.

## 6. Checkpoints and GitHub issues

Each checkpoint is one branch and one pull request (`cad/act15-revA`, `cad/stand-revA`, ...) with "Closes #11" or
"Part of #14" in the description.

| Checkpoint | Day | Issue | Commit | Tag |
|---|---|---|---|---|
| C1 ACT15 modelled, no interference | 5 (Dec 21) | [#11 CAD: J1 cycloidal gearbox v1](https://github.com/iyeravyukt/poise/issues/11) | `cad/sw/10-act15/`, STEP, build log | |
| C2 Disc FEA done | 6 (Dec 22) | [#12 FEA: cycloidal disc stress and deflection](https://github.com/iyeravyukt/poise/issues/12) | filled tables in `docs/fea-plan.md`, plots as SVG or PDF | |
| C3 Test stand modelled | 9 (Dec 27) | [#13 CAD: single-joint test stand](https://github.com/iyeravyukt/poise/issues/13) | `cad/sw/40-stand/`, STEP | |
| C3b J1 drawing pack rev A | 10 (Dec 28) | closes #11 and #13 | `cad/drawings/act15_*_revA.pdf`, `stand_*_revA.pdf`, DXFs, `docs/act15-tolerance-stackup.md` | `gearbox-revA` |
| C4 Arm J0 to tool modelled | 15 (Jan 4) | [#9 Size J2/J3 belts and pulleys](https://github.com/iyeravyukt/poise/issues/9) (CAD confirms the fit), progress on [#14](https://github.com/iyeravyukt/poise/issues/14) | link, actuator and wrist files | |
| C6 CAD masses fed back | 17 (Jan 6) | [#6 Joint torque sizing](https://github.com/iyeravyukt/poise/issues/6), [#5 Requirements](https://github.com/iyeravyukt/poise/issues/5) (reach as built) | `cad/mass-properties.csv`, updated `model/poise_arm.toml`, re-run outputs | |
| C7 BOM from CAD | 19 (Jan 8) | [#16 BOM v1](https://github.com/iyeravyukt/poise/issues/16) | `docs/bom.csv`, STLs | |
| C8 Design freeze | 20 (Jan 9) | milestone **M1 Design freeze**; #14 stays open for the rail | arm STEP, eDrawings, `cad/sw/` | `design-freeze-v1` |

Not CAD, but due in the same milestone: [#15 Wiring and e-stop diagram](https://github.com/iyeravyukt/poise/issues/15)
(day 16 gives the electronics box location and cable lengths).

## 7. After the freeze

Before each subsystem is machined (Phase 3), not by Jan 10. Estimates, same basis as above.

| Work | Drawings (about) | Est. h |
|---|---:|---:|
| RAIL wall rail model (was day 13): extrusions, HGR20 at `rail_spacing`, lag screws at `lag_off`, NEMA 23 drive, switches | | 5 |
| CARRIAGE model + shelf stress check in Simulation (was day 14) | | 4.5 |
| ACT10 drawings (copied from ACT15's, then edited) | 8 | 10 |
| Turret bracket, link 1 and 2 structures, belt stubs, idler brackets, bored-out pulleys | 9 | 12 |
| Wrist: J3 output hub, load cell adaptor, tool holder | 3 | 4 |
| Rail and carriage plates, end blocks, motor and idler mounts | 7 | 6 |
| Checking pass and arm assembly drawing | | 2.5 |
| **Total** | **≈ 27** | **≈ 44** |

## Decisions with deadlines

Open in this plan or the other design docs. Until each is decided, model with the proposal.

| Decision | Proposal (from) | Blocks | Decide by |
|---|---|---|---|
| Where SolidWorks runs (lab machine, Parallels on the Mac, Windows PC) | Try a Georgia Tech machine first, Parallels second (section 0) | Day 1 | Dec 17 |
| Freeze scope: rail and carriage after the freeze | Yes, as planned here | Days 11 to 20 | Dec 17 |
| Can the M8325s rotor bearings take ~226 N radial (calculated)? Ask ODrive | If no: add a bulkhead bearing and a flexible coupling ([test-stand-design.md](test-stand-design.md)) | Day 3 shaft design | Dec 19 |
| Disc material | 7075-T6, Rev B geometry ([disc-material-trade-study.md](disc-material-trade-study.md)) | Day 6 FEA material | Dec 22 |
| Disc profile tolerance the Invention Studio can hold | Profile 0.02 mm ([drawings-and-gdt.md §3](drawings-and-gdt.md#3-act15-parts-datums-and-gdt)); if they can't, outsource the discs or open up the profile clearance in the cycloid tool | Day 7 disc drawing | Dec 23 |
| Ring-pin hole fit (pins roll or are held) | F7 holes with m6 pins ([drawings-and-gdt.md §2](drawings-and-gdt.md#2-proposed-fits)) | Day 7 | Dec 23 |
| Reach: L1/L2 | 1000-5M + 800-5M belts, 0.815 m reach ([belt-drives.md](belt-drives.md)); or 950-5M for ~0.79 m | Day 13 link 1 | Jan 2 |
| Load cell part | SparkFun TAL220 10 kg straight bar ([bom.csv](bom.csv) FRC-1, proposed) | Day 15 tool end | Jan 4 |
| 3D printer at home? | Assumed no: printed parts go to the Invention Studio | Day 19 STLs | Jan 7 |
| Wall type and location | Wood studs 16 in o.c. (assumed, [rail-and-carriage.md](rail-and-carriage.md)) | Rail model, after the freeze | before the rail CAD |
