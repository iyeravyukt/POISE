# analysis/sizing/

Hand-calculation scripts for sizing. Every output is **calculated** from **estimated** parameters until CAD masses and test data replace them.

## `poise_sizing.py`

Joint torque sizing for the rail, J0 turret, J1 shoulder, J2 elbow (belt-driven from the shoulder) and J3 wrist (belt-driven from the elbow). It also screens candidate motors and cycloidal ratios, and checks HTD 5M belt widths. The write-up is in [`docs/torque-sizing.md`](../../docs/torque-sizing.md).

Geometry, masses, belt teeth and the pose range are read from [`model/poise_arm.toml`](../../model/poise_arm.toml) (through `software/src/poise/params.py`), so edit them there. Loads and drive assumptions (tip force, accelerations, efficiency, safety factor) are in the script.

```bash
pip install -e 'software[dev]' matplotlib   # numpy + the poise package (for the shared model); matplotlib for the plot
python analysis/sizing/poise_sizing.py  # writes analysis/sizing/output/
python analysis/sizing/poise_sizing.py --dump-params > my_params.json   # edit, then:
python analysis/sizing/poise_sizing.py --params my_params.json
python -m pytest analysis/sizing        # sanity checks against hand calculations
```

A params file can be partial. Only the keys you give are overridden, for example:

```json
{"masses": {"tool_loadcell_holder_wand": [0.8, "tool", 0.06]}, "loads": {"contact_force": 15}}
```

Outputs in `output/`:
- `sizing_results.md`: full tables (requirements, motor options, belt checks, belt ratio sweep, sensitivity, rail)
- `actuator_torques.csv`: one row per actuator
- `params_used.json`: the exact parameters behind the results
- `gravity_torque_vs_pose.svg`: gravity holding torque vs link 1 angle

To add a motor, append it to `MOTORS` in the script with its source in `basis`, and link the source in the doc.
