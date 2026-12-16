# cad/j1-test-stand/

Inputs for the J1 shoulder actuator and test stand CAD. The design itself is explained in
[`docs/test-stand-design.md`](../../docs/test-stand-design.md).

| File | What it is |
|---|---|
| `parameters.csv` | Every key dimension as a CAD parameter (`name, unit, expression, comment`). `cad/solidworks/make_equations.py` turns it into the SolidWorks global-variable file `equations/act15.txt`, so the model and the checks use the same numbers. |
| `stand_calcs.py` | Reads `parameters.csv`, writes `stackup.svg` and `calcs.md`. Standard library only. |
| `stackup.svg` | To-scale schematic half-section of the actuator on the stand. |
| `calcs.md` | Axial stack-up table and every hand check (bearing lives, pin bending, lever bending, dowels, currents). |

```bash
python cad/j1-test-stand/stand_calcs.py   # from the repo root, after editing parameters.csv
```

All numbers are calculated estimates, not measurements. When the SolidWorks model exists, export STEP files to
`cad/step/` with the `act15_<part>_v<rev>` (actuator) and `stand_<part>_v<rev>` naming in [`cad/README.md`](../README.md).
