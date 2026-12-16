# tools/cycloid: cycloidal disc design tool

Python tool that designs the cycloidal discs for POISE's joints. Give it a ratio, pin circle, pin size and
eccentricity, and it:

- draws the exact disc profile (and the second disc, phased correctly),
- exports DXF files for SolidWorks (or any CAD that reads DXF) and CSV files for Autodesk Fusion,
- sizes the output pin holes,
- checks the design: K1, undercut/cusp, cutter access, pin spacing, wall thicknesses, and a full mesh
  interference sweep for every disc,
- estimates ring pin and output pin forces, Hertz contact stress, eccentric bearing load and L10 life,
  input torque and disc mass,
- estimates geometric backlash from the profile modification,
- writes plots and a Markdown report with every number it calculated.

Everything it prints is a **calculated estimate** from an idealised model, not test data. The math and
sources are in [`docs/cycloidal-design.md`](../../docs/cycloidal-design.md); CAD import steps are in
[`docs/cycloid-cad-import.md`](../../docs/cycloid-cad-import.md).

## Setup

```bash
cd tools/cycloid
python -m pip install -e ".[test]"     # numpy, scipy, matplotlib, ezdxf, pytest
python -m pytest                      # 36 tests, a few seconds
```

Python 3.11 or newer.

## Use

```bash
# one design: profile, DXF/CSV, plots, report.md, summary.json
python -m cycloid design examples/j1_shoulder_15to1.toml --out designs/j1_shoulder_15to1

# try a change without editing the file
python -m cycloid design examples/j1_shoulder_15to1.toml --set eccentricity=1.4 --set disc_thickness=10

# explore: grid over eccentricity and pin radius, contact stress heat map (SVG), invalid designs left blank
python -m cycloid sweep examples/j1_shoulder_15to1.toml --e 0.6:2.4:0.1 --rp 1.5:5.5:0.25
```

`design` exits with code 1 if any check FAILs, so it can run in CI.

## Inputs

A design is one TOML file. Tables (`[output]`, `[loads]`, ...) are only for readability; every key is
listed in [`cycloid/params.py`](cycloid/params.py) with its meaning and units (mm, N, N·m).

| Example | What it is |
|---|---|
| [`examples/j1_shoulder_15to1.toml`](examples/j1_shoulder_15to1.toml) | Candidate 15:1 stage for J0, J1 and the J2 drive, loaded with the J1 peak torque from the torque sizing (29.1 N·m, estimate; a test in `analysis/sizing` fails if the sizing moves) |
| [`examples/j1_shoulder_15to1_revb.toml`](examples/j1_shoulder_15to1_revb.toml) | Rev B of the 15:1 stage: 8 mm pins, 10 mm discs, e = 1.4 mm, 7075-T6 graded against an 800 MPa static limit. Proposed in the disc material trade study |
| [`examples/j3_wrist_10to1.toml`](examples/j3_wrist_10to1.toml) | Candidate 10:1 stage for the J3 wrist drive (1.6 N·m peak, estimate) |

The geometry in both is a first guess, chosen to pass every check. It still needs real part choices (pin
and bearing sizes you can buy) and FEA before it is a design.

## Studies

Scripts in [`studies/`](studies/) use the tool's model for one-off questions; their outputs are committed in
`studies/out/`.

| Script | What |
|---|---|
| [`disc_material_study.py`](studies/disc_material_study.py) | Contact stress for each disc material and geometry tweak, ideal and pessimistic load sharing. Feeds [`docs/disc-material-trade-study.md`](../../docs/disc-material-trade-study.md) |
| [`fea_loads.py`](studies/fea_loads.py) | Every force on one disc at the worst crank angle, in the disc frame, for the disc FEA. See [`docs/fea-plan.md`](../../docs/fea-plan.md) |

## Outputs

Generated results for both examples are committed under [`designs/`](designs/) so they can go straight into
the CAD. Each folder holds:

| File | What |
|---|---|
| `report.md` | Inputs, derived geometry, loads, checks, plots |
| `summary.json` | Same numbers, machine-readable |
| `disc1.dxf`, `disc2.dxf` | Disc edge (closed cubic B-spline), output holes, bore. Origin = disc centre. |
| `disc*_profile_mm.csv` / `_cm.csv` | Profile points for spline import |
| `disc*_circles_mm.csv` | Holes and bore |
| `housing_layout.dxf` | Ring pins, output pins, reference disc. Origin = input axis. |
| `*.svg` | Layout, curvature, ring pin forces, contact stress, forces over one input turn |

Re-run the command above after any change; the folder is overwritten.

## Layout

```
cycloid/
  params.py     inputs, material presets, TOML loading
  geometry.py   profile, curvature, disc phasing, mesh and backlash checks, spline fitting
  loads.py      pin forces, bearing loads, Hertz stress, L10
  checks.py     pass / warn / fail checks
  export.py     DXF and CSV writers
  plots.py      matplotlib figures
  report.py     Markdown and JSON report
  cli.py        `design` and `sweep` commands
fusion/ImportCycloidCSV/   Fusion script: CSV -> sketch -> optional extrude (untested in Fusion)
tests/          unit tests (geometry cross-checks, force balance, export round-trips)
```

## How the tests keep it honest

The tests mostly check the model against itself in independent ways instead of against stored numbers:

- the profile matches the textbook closed-form equations,
- an unmodified disc touches every pin with no interference at any crank angle, for both discs,
- disc 2 interferes if its phase offset is removed (so the offset is really needed),
- every force set balances: ring pins give −T, output pins +T, and the bearing's moment about the input
  axis equals the input torque share,
- the discrete pin forces match the closed-form peak formulas,
- the DXF spline read back from disk stays within tolerance of the true curve.
