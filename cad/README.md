# cad/

Snapshots of the POISE mechanical design, exported from Autodesk Fusion. The live models stay in Fusion's cloud; this folder holds a copy at each milestone so test data can be matched to the exact hardware it came from.

## What goes here
- `step/`: STEP exports of assemblies and parts (`.step`, `.stp`)
- `drawings/`: PDF drawings for machined or printed parts
- `stl/`: print-ready STL files
- `f3d/`: optional Fusion archive exports (`.f3d`, `.f3z`)

## Conventions
- Name exports `<subsystem>_<part>_v<rev>`, for example `act15_disc_v1.step`. Subsystem slugs and the full naming scheme are in [`docs/cad-plan.md`](../docs/cad-plan.md#2-naming).
- Tag the commit with the hardware revision when a design is frozen for a build, for example `gearbox-v1`.
- STEP, STL and Fusion files are stored with Git LFS (see `.gitattributes`). Commit them at checkpoints and design freezes only; the live model stays in Fusion.
- PDF drawings and `mass-properties.csv` are plain Git, so scripts and reviewers without LFS can read them.

## Parameter tables
Fusion user parameters come from CSVs in the repo, loaded with [`fusion/LoadPoiseParameters`](fusion/LoadPoiseParameters/) (not yet run inside Fusion) or typed in by hand. Which CSV goes into which design: [`docs/cad-plan.md` section 3](../docs/cad-plan.md#3-parameters-csv-to-fusion).

| Folder | Design |
|---|---|
| [`j1-test-stand/`](j1-test-stand/) | ACT15 actuator and the J1 test stand |
| [`j3-wrist-actuator/`](j3-wrist-actuator/) | ACT10 wrist actuator (GL80 rows still blank) |
| [`rail/`](rail/) | Wall rail and carriage |
| [`arm-layout/`](arm-layout/) | Top-level skeleton (uses the belt table in `analysis/belts/output/`) |

## Live models
Public Fusion share links, one per design. Add them as the designs are created.

| Design | Link |
|---|---|
| POISE arm | |
| ACT15 actuator | |
| ACT10 wrist actuator | |
| STAND J1 test stand | |
