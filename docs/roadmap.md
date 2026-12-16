# Roadmap

Deadline: fully built and running under software control by **late August 2027**. Estimated total effort: 200 to 300 hours.

Each phase is a GitHub milestone, and every item below is an issue in that milestone. Close issues as they are done; this page holds the plan and the exit criteria.

## Phase 1: Design (winter break, Dec 2026 to Jan 10, 2027)

Milestone: **M1 Design freeze**

Torque sizing comes first: motors, gear ratios, belts and structure all depend on it.

1. Set requirements: reach, rail travel, payload, tip force range, speed
2. Joint torque sizing (`analysis/sizing/`), including dynamic loads and a safety factor
3. Choose a motor for each joint
4. Choose cycloidal ratio and lobe/pin count per joint
5. Size J2/J3 belts and pulleys for full joint torque (HTD 5M, width, ratio)
6. Confirm microcontroller, motor drivers, encoders and load cell amplifier (proposed in the electronics architecture)
7. CAD: cycloidal gearbox v1 for J1 (the first test joint)
8. FEA: cycloidal disc stress and deflection ([plan](fea-plan.md))
9. CAD: single-joint test stand (input lock, lever arm, load cell). Plan: [test-stand-design.md](test-stand-design.md)
10. CAD: full arm and rail assembly. Day-by-day plan for items 7, 9 and 10: [cad-plan.md](cad-plan.md)
11. Wiring and e-stop diagram
12. BOM v1 with costs and lead times

**Exit criteria:** every joint has a torque number with its source, parts are chosen, J1 gearbox and test stand are ready to order or print.

## Phase 2: First joint (Jan to Feb 2027)

Milestone: **M2 First joint tested**

1. Order J1 and test stand parts
2. Build the J1 gearbox and test stand
3. Firmware: real encoder and motor driver backends
4. Test: J1 backlash and torsional stiffness
5. Test: J1 efficiency and torque vs. motor current
6. Revise the gearbox from test results and tag `gearbox-v2`

**Exit criteria:** measured backlash, stiffness, efficiency and torque constant for J1, each compared with the prediction, and the design changes they caused.

The first cycloidal almost always needs changes, so the other joints are not built until this phase is done.

## Phase 3: Full arm (Mar to May 2027)

Milestone: **M3 Arm moving**

1. Build the remaining joints and the rail
2. Firmware: fixed-rate joint position control and rail homing with the limit switches
3. Software: USB serial link to the firmware
4. Test: belt-driven joint stiffness and backlash vs. direct drive

**Exit criteria:** the whole arm moves to commanded joint positions from the laptop, with the e-stop working.

## Phase 4: Control and demo (Jun to Aug 2027)

Milestone: **M4 Force control demo**

1. Joint trajectory planning using the kinematics in `software/`
2. Force control at the tool tip (load cell, with motor current as backup)
3. Test: force tracking on a gel phantom
4. Demo video and project page on avyuktiyer.com

**Exit criteria:** the arm scans a gel phantom at a steady commanded force, with measured tracking error, on video.

## Risks

- **Schedule:** Spring 2027 is 15 credits plus about 10 hours a week of lab work, and Summer 2027 is about 13 credits plus research. Phase 1 over winter break is the best time to get ahead.
- **First gearbox:** expect at least one redesign; Phase 2 is sized for it.
- **Belt torque:** the belts carry full joint torque because each gearbox sits before its pulley. Size them from the torque numbers, not by eye.

## Already in the repo

Everything below is design work or tooling. Nothing has been built or measured yet; numbers in these docs are calculated, estimated or sourced, as each doc labels them.

**Phase 1 (design) progress**

| Roadmap item | Where | State |
|---|---|---|
| 2. Joint torque sizing | [torque-sizing.md](torque-sizing.md), `analysis/sizing/` | first pass done from estimated masses; redo with CAD masses |
| 3. Motor per joint | [torque-sizing.md](torque-sizing.md), [bom.md](bom.md) | proposed |
| 4. Cycloidal ratio and pin count | [cycloidal-design.md](cycloidal-design.md), [disc-material-trade-study.md](disc-material-trade-study.md), `tools/cycloid/` | 15:1 Rev B and 10:1 candidates |
| 5. J2/J3 belts and pulleys | [belt-drives.md](belt-drives.md) | parts chosen; link lengths follow stock belts |
| 6. Electronics | [electronics-architecture.md](electronics-architecture.md) | proposed |
| 8. Disc FEA | [fea-plan.md](fea-plan.md) | plan written; run in SolidWorks Simulation (or Fusion) |
| 9. Single-joint test stand | [test-stand-design.md](test-stand-design.md) | plan and stack-up done; CAD next |
| 10. Rail and carriage | [rail-and-carriage.md](rail-and-carriage.md) | sized; full-arm CAD next |
| 12. BOM | [bom.md](bom.md), [bom.csv](bom.csv) | v1 with quoted and estimated prices |

Items 1 (requirements), 7 (J1 gearbox CAD), 11 (wiring diagram) and the CAD halves of 9 and 10 still need you in SolidWorks. [cad-plan.md](cad-plan.md) orders that CAD and drawing work and links the parameters in as global variables; [drawings-and-gdt.md](drawings-and-gdt.md) has the fits and GD&T.

**Code and tools**

- `software/`: kinematics, belt coupling, statics, shared arm parameters, URDF export and a force-control simulation ([force-control-design.md](force-control-design.md)), with tests
- `firmware/`: PlatformIO project with moteus CAN-FD, NAU7802 load cell, e-stop, rail stepper and limit switch drivers, a shoulder bring-up tool and host unit tests; not yet run on hardware ([firmware-bringup.md](firmware-bringup.md))
- `tools/cycloid/`: cycloidal disc generator with load checks and DXF export for the CAD ([cycloid-cad-import.md](cycloid-cad-import.md))
- `model/`: URDF and browser 3D viewer from one parameter file (placeholder geometry)
- `analysis/matlab/`: backlash/stiffness, efficiency, torque constant and force tracking functions with self-checks
- `test-data/templates/`: CSV headers for each planned test
- CI runs every package's tests on each pull request
