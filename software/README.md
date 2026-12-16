# software/

Laptop-side Python for POISE: kinematics, belt coupling, statics, and a force-control simulation. Later: motion planning and the USB link to `firmware/`.

## Install and test

```bash
cd software
python -m venv .venv && source .venv/bin/activate
pip install -e '.[dev]'
pytest
```

## What's here

| Module | Does |
|---|---|
| `poise.geometry` | `ArmGeometry` (link lengths and offsets, all from CAD, no defaults) and `JointLimits`. The docstring defines the world frame and angle conventions. |
| `poise.kinematics` | Forward kinematics, closed-form inverse kinematics (elbow up/down, rail position chosen or given), joint-limit checks, tool-tip Jacobian. |
| `poise.coupling` | `BeltCoupling`: maps J2/J3 actuator angles to true joint angles and back, and joint torques to actuator torques. |
| `poise.statics` | Joint torques to hold a pose against gravity (point masses on each link) and a tip contact force. Used later for gravity compensation; also a cross-check on `analysis/sizing/`. |
| `poise.params` | Loads [`model/poise_arm.toml`](../model/poise_arm.toml), the one parameter file shared with the URDF and viewer, into `ArmGeometry`, `BeltCoupling` and mass elements. Values are placeholders (estimated or assumed) until CAD exists. |
| `poise.urdf` | Generates `model/urdf/poise.urdf` from that file and cross-checks it: an independent URDF reader's forward kinematics and gravity torques must match `poise.kinematics` and `poise.statics`. `python -m poise.urdf generate` / `check`. See [`model/README.md`](../model/README.md). |
| `poise.sim` | **Simulation only, assumed parameters.** Planar J1 to J3 dynamics with flexible, backlashed belts and gearboxes, a gel-phantom contact model, a 320 Hz load cell, and three force controllers (direct force PI, admittance, impedance). See [`docs/force-control-design.md`](../docs/force-control-design.md). |

## Force-control simulation

```bash
pip install -e '.[dev,sim]'                    # adds matplotlib for the plots
python studies/force_control_study.py          # ~4 min on 4 cores, writes studies/output/
```

```python
from poise.sim import ForcePIController, assumed_parameters, run

p = assumed_parameters()  # every value is a guess; see params.py
res = run(p, ForcePIController(p, kp=2, ki=15))
print(res.metrics["rms_error_n"])  # simulated, not measured
```

## Workspace study

```bash
python studies/workspace_reach.py   # writes studies/output/workspace_{side,top}.svg and workspace_results.md
```

Reach and the probe-down workspace, calculated from the placeholder parameters in `model/poise_arm.toml`. No collision checking.

## Conventions

* World frame: x along the rail, y out of the wall, z up. SI units, radians.
* Turret 0 points the arm straight out from the wall.
* Shoulder angle is link 1 above horizontal; elbow and wrist are relative angles. Positive lifts.
* Tool pitch = shoulder + elbow + wrist (−90° = tool pointing straight down).

## Belt coupling

The elbow drive sits at the shoulder and its belt runs along link 1, so moving the shoulder alone also turns the elbow:

```
elbow = k2 * (alpha2 - shoulder)      k2 = drive teeth / driven teeth
wrist = k3 * (alpha3 - elbow)         (wrist actuator body fixed to link 1)
```

`alpha` are gearbox output angles. Set `wrist_drive_on_link1=False` if the wrist actuator ends up fixed to link 2 instead. The same matrix gives actuator torques: `tau_actuator = M^T tau_joint`, which is what the belts and gearboxes must hold.

## Example

```python
import math
from poise import ArmGeometry, inverse_kinematics, forward_kinematics

from poise.params import load_arm_params

geom = load_arm_params().geometry  # model/poise_arm.toml (placeholder values for now)
q = inverse_kinematics(geom, position=[x, y, z], pitch=-math.pi / 2)
```
