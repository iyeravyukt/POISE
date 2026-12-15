# software/

Laptop-side Python for POISE: kinematics, belt coupling, statics and joint torque sizing. Later: motion planning, force control and the USB link to `firmware/`.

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
| `poise.statics` | Joint torques to hold a pose against gravity (point masses on each link) and a tip contact force. |
| `poise.sizing` | `poise-size params.json`: sweeps the workspace and reports peak static torque per joint and per gearbox output. |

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

## Joint torque sizing

1. Copy `analysis/sizing/arm_params.template.json` to `analysis/sizing/arm_params.json`.
2. Fill every `null` from the Fusion model (link lengths, masses and centre-of-mass distances from Inspect > Properties) and datasheets.
3. Run `poise-size analysis/sizing/arm_params.json`.

The script refuses to run while any value is blank. Results are static only: add acceleration loads and a safety factor before picking motors and gearbox ratios.

## Example

```python
import math
from poise import ArmGeometry, inverse_kinematics, forward_kinematics

geom = ArmGeometry(link1=..., link2=..., tool=...)  # from CAD
q = inverse_kinematics(geom, position=[x, y, z], pitch=-math.pi / 2)
```
