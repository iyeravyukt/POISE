# cad/

Snapshots of the POISE mechanical design, exported from Autodesk Fusion. The live models stay in Fusion's cloud; this folder holds a copy at each milestone so test data can be matched to the exact hardware it came from.

## What goes here
- `step/`: STEP exports of assemblies and parts (`.step`, `.stp`)
- `drawings/`: PDF drawings for machined or printed parts
- `stl/`: print-ready STL files
- `f3d/`: optional Fusion archive exports (`.f3d`, `.f3z`)

## Conventions
- Name exports `<subsystem>_<part>_v<rev>`, for example `j1-shoulder_cycloidal-disc_v1.step`.
- Tag the commit with the hardware revision when a design is frozen for a build, for example `gearbox-v1`.
- STEP, STL and Fusion files are stored with Git LFS (see `.gitattributes`).
