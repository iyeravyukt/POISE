# cad/

The POISE mechanical design in SolidWorks, its exports, and the parameter tables that drive it. The plan, file
structure and naming are in [`docs/cad-plan.md`](../docs/cad-plan.md); drawing rules, fits and GD&T in
[`docs/drawings-and-gdt.md`](../docs/drawings-and-gdt.md).

## What goes here
- `sw/`: native SolidWorks parts, assemblies, drawings and templates (`.SLDPRT`, `.SLDASM`, `.SLDDRW`), Git LFS
- `drawings/`: released PDF drawings, `<subsystem>_<part>_rev<rev>.pdf` (plain Git, readable without LFS)
- `step/`: STEP exports of parts and assemblies (Git LFS)
- `edrawings/`: eDrawings files to view the model on a Mac (Git LFS)
- `dxf/`: flat patterns for waterjet or laser (plain Git)
- `stl/`: print-ready STL files (Git LFS)
- `inspection/`: measured dimensions of machined parts against their drawings (CSV, plain Git)
- `mass-properties.csv`: masses and centres of mass from SolidWorks, fed back into `model/poise_arm.toml`

## Conventions
- Name files `<subsystem>_<part>`, exports `<subsystem>_<part>_rev<rev>.<ext>`, for example `act15_disc_revA.pdf`.
  Subsystem slugs and the full naming scheme: [`docs/cad-plan.md`](../docs/cad-plan.md#2-naming-and-custom-properties).
- Commit native files at checkpoints and design freezes only, and tag the commit with the hardware revision when a
  design is frozen for a build, for example `gearbox-revA`.
- PDFs, DXFs, CSVs and the parameter tables are plain Git, so scripts, CI and reviewers without LFS can read them.

## Parameter tables
Every driving dimension lives in a CSV (`name, unit, expression, comment`). The arm-level numbers must match
[`model/poise_arm.toml`](../model/poise_arm.toml), the single source of truth; CI checks that.
[`solidworks/make_equations.py`](solidworks/make_equations.py) turns the CSVs into SolidWorks global-variable files in
[`solidworks/equations/`](solidworks/equations/) that the parts link to.

| Folder | Equations file | Design |
|---|---|---|
| [`j1-test-stand/`](j1-test-stand/) | `act15.txt` | ACT15 actuator and the J1 test stand |
| [`j3-wrist-actuator/`](j3-wrist-actuator/) | `act10.txt` | ACT10 wrist actuator (GL80 rows still blank) |
| [`../analysis/belts/output/`](../analysis/belts/output/) | `belts.txt` | LINK1 and LINK2 belt drives (written by the belt script) |
| [`rail/`](rail/) | `rail.txt` | Wall rail and carriage |
| [`arm-layout/`](arm-layout/) | `arm.txt` (with the belt and rail tables) | Top-level skeleton |
