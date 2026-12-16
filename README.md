# POISE

**Custom Cycloidal Robotic Arm for Force-Controlled Contact**

[![CI](https://github.com/iyeravyukt/poise/actions/workflows/ci.yml/badge.svg)](https://github.com/iyeravyukt/poise/actions/workflows/ci.yml)

POISE is a robotic arm designed and built from scratch to do one thing well: touch things safely, with a steady, controlled force. It rides on a horizontal rail mounted to a wall, and every rotary joint is driven by a custom cycloidal gearbox designed in-house.

> **Status:** Design phase (December 2026). Nothing has been built or tested yet. All specifications and results below are **TBD** until they are measured or calculated.

---

## Overview

| | |
|---|---|
| **Degrees of freedom** | 5: wall rail + J0 turret (yaw) + J1 shoulder + J2 elbow + J3 wrist |
| **Gearboxes** | 4 custom cycloidal reducers (turret, shoulder, elbow drive, wrist drive); the rail uses a standard drive |
| **Actuation** | Proximal: elbow and wrist motors sit near the base and drive their joints through timing belts |
| **Sensing** | Output-side encoder on every joint, rail encoder with limit switches, single-axis load cell at the tool tip, motor current from the drivers |
| **End effector** | Fixed tool holder behind the load cell (no gripper) |
| **Safety** | Hardware emergency stop that cuts motor power |
| **Control** | C++ firmware on a microcontroller; laptop-side kinematics, motion planning and force control over USB |
| **CAD** | SolidWorks: part drawings with GD&T to ASME Y14.5 ([plan](docs/cad-plan.md)) |

### Architecture

From the wall out:

1. **Rail.** A wall-mounted linear rail driven by a motor with an encoder, with a limit switch at each end for homing and crash protection.
2. **J0 turret.** Motor, cycloidal gearbox and encoder on a vertical axis. Swings the whole arm left and right.
3. **J1 shoulder.** BLDC motor, cycloidal gearbox and encoder. Swings link 1.
4. **J2 elbow.** Its drive sits at the shoulder, on the J1 axis. The gearbox output turns a pulley riding on bearings around the J1 shaft, and a timing belt along link 1 drives the elbow.
5. **J3 wrist.** Same idea one joint further out: the drive sits at the elbow and a belt along link 2 tilts the tool.
6. **Tool.** Wrist, then load cell, then a fixed tool holder. The demo tool is an ultrasound probe.

Keeping the heavy motors near the base makes the moving arm lighter, faster and safer to have in contact with people. The trade-off is belt compliance and joint coupling (moving J1 changes the elbow angle by the pulley ratio), which the output encoders and a software correction handle.

### Specifications

Targets are the current **proposed** baseline: calculated from estimated masses or assumed, not measured. Each one is
traced to its source in [`docs/design-summary.md`](docs/design-summary.md). The Measured column stays empty until the
hardware exists.

| Parameter | Target (proposed) | Measured |
|---|---|---|
| Reach | 0.815 m from the shoulder, 0.865 m from the turret axis (calculated) | |
| Rail travel | 0.64 m on 1 m rails (calculated) | |
| Payload | 1 kg tool: load cell, holder, probe (assumed) | |
| Gear ratio per joint | 15:1 cycloidal on J0, J1, J2; 10:1 on J3; 2:1 belts to J2 and J3 | |
| Peak joint torque | 29.1 N·m at J1 (calculated) | |
| Tip force range | up to 20 N (design assumption) | |
| Force-tracking error | not set; simulation only so far | |
| Total mass (moving arm) | 5.65 kg arm and turret actuators, 9.85 kg on the rail (estimated) | |

---

## Applications

The core skill is steady, controlled pressure against a surface, which carries over to several tasks:

- **Robotic ultrasound scanning.** The portfolio demo: the arm slides an ultrasound probe over a gel phantom while holding a constant contact force. Robotic ultrasound is an active research area.
- **Rehab and assistive tasks.** Guiding a patient's arm through a motion with gentle, limited force.
- **Surface inspection.** Following a surface with a sensor at a consistent standoff or contact pressure.
- **Sanding and polishing.** Working a surface with even pressure for a uniform finish.

---

## Planned characterization

The goal is engineering data, with each measurement compared against its design prediction. All values are TBD until tested.

| Test | What it shows | Predicted | Measured |
|---|---|---|---|
| Backlash per joint | Play in each cycloidal gearbox | TBD | TBD |
| Torsional stiffness per joint | How much the joint twists under load | TBD | TBD |
| Gearbox efficiency | Output torque vs. input torque | TBD | TBD |
| Torque vs. motor current | How well current predicts joint torque | TBD | TBD |
| Belt stiffness and backlash | Belt-driven joint vs. direct drive | TBD | TBD |
| Force-tracking error | Commanded vs. measured tip force during a scan | TBD | TBD |
| Load cell vs. current estimate | Agreement between the two force estimates | TBD | TBD |
| Cycloidal disc FEA | Stress and deflection in the disc | TBD | n/a |

Raw data lives in [`test-data/raw/`](test-data/raw/), processing scripts in [`analysis/`](analysis/), and results in [`test-data/processed/`](test-data/processed/).

---

## Roadmap

Target: fully built and running under software control by **late August 2027**.

- [ ] **Winter 2026–27: Design.** Joint torque sizing first, then full arm and rail CAD, motor and part selection, cycloidal disc FEA, bill of materials.
- [ ] **Jan–Feb 2027: First joint.** Order parts, build and test one joint on a test stand, revise the gearbox design.
- [ ] **Mar–May 2027: Full arm.** Build the remaining joints, assemble on the rail, basic C++ motor control.
- [ ] **Jun–Aug 2027: Control and demo.** Kinematics and motion control, force control, ultrasound scan on a gel phantom, demo video and project page.

Detailed plan with exit criteria: [roadmap](docs/roadmap.md). Progress is recorded in the [build log](docs/build-log.md).

---

## Repository layout

```
cad/          SolidWorks files and exports (Git LFS), PDF drawings, global-variable files from the CSVs
firmware/     C++ microcontroller firmware (PlatformIO)
software/     Laptop-side kinematics, motion planning and force control
model/        Arm parameter file, generated URDF and browser 3D viewer (placeholder geometry)
analysis/     MATLAB processing scripts, FEA and sizing calculations
tools/        Python design tools (cycloid/: cycloidal disc generator, DXF for the CAD, load checks)
test-data/    raw/ measurements and processed/ results
docs/         Design decisions, BOM, build log
media/        Photos, videos and diagrams (Git LFS)
```

## Working with this repo

CAD files, images and video are stored with [Git LFS](https://git-lfs.com/). Install it once before cloning:

```bash
git lfs install
git clone https://github.com/iyeravyukt/POISE.git
```

Hardware revisions are tagged (for example `gearbox-v1`) so every test result can be traced to the design it came from.

## Author

**Avyukt Iyer**, Mechanical Engineering, Georgia Tech · [avyuktiyer.com](https://avyuktiyer.com)

## License

[MIT](LICENSE)
