# analysis/belts/

Design calculations for the two proximal belt drives (shoulder → elbow, elbow → wrist). Every output is
**calculated** from catalogue data, the torque-sizing **estimates** and the assumptions stated in the script.
The write-up is in [`docs/belt-drives.md`](../../docs/belt-drives.md).

```bash
pip install numpy matplotlib                 # matplotlib only for the SVGs
pip install -e software                      # the coupling check imports poise.coupling
python analysis/belts/poise_belt_drives.py   # writes analysis/belts/output/
python analysis/belts/poise_belt_drives.py --sim   # also reruns the force-control sim check (~1 min)
python -m pytest analysis/belts
```

Outputs in `output/`:
- `belt_drive_results.md`: geometry, tensions, hub and bearing loads, idler travel, stiffness, coupling, sim check
- `belt_drives.csv`: the same numbers, one column per belt
- `cad_parameters.csv`: CAD parameters (Name, Unit, Expression, Comment), turned into SolidWorks global variables by [`cad/solidworks/make_equations.py`](../../cad/solidworks/make_equations.py)
- `inputs_used.json`: the exact inputs behind the results
- `sim_check.csv`: force-control sim with this design's belts (simulated, assumed parameters)
- `belt_layout.svg`, `belt_stiffness.svg`

To change a pulley, belt or bearing, edit `DRIVES` in the script (and the torques if the sizing changes), re-run,
and update the doc.
