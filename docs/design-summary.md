# Design summary: current baseline

> **Status: proposed, 16 December 2026.** One page with the numbers the design currently rests on. Nothing here
> is measured: every number is **calculated** from estimated masses, **sourced** from a catalogue, **estimated** or
> **assumed**, as marked. Each row links the page that owns it. If a row and its source page disagree, the source
> page wins and this page is out of date.

## Where the numbers live

[`model/poise_arm.toml`](../model/poise_arm.toml) is the single source for the arm's geometry, joint limits, belt
teeth and widths, and mass estimates. These all read it, so they cannot drift apart:

| Reads the model | What it uses |
|---|---|
| [`software/src/poise/params.py`](../software/src/poise/params.py) → kinematics, statics, URDF, 3D viewer, workspace study | everything |
| [`software/src/poise/sim/params.py`](../software/src/poise/sim/params.py) → force-control sim | link lengths, masses, belt teeth, widths, spans |
| [`analysis/sizing/poise_sizing.py`](../analysis/sizing/poise_sizing.py) → joint torques | geometry, masses, belt teeth, pose range, carriage mass |
| [`analysis/belts/poise_belt_drives.py`](../analysis/belts/poise_belt_drives.py) → belt drives | teeth, widths, stock belts, link lengths; torques from the sizing |
| [`analysis/rail/poise_rail.py`](../analysis/rail/poise_rail.py) → rail loads | arm and carriage masses, J0/J1 position on the carriage |

Three hand-off points are copies, guarded by tests instead: the J1 and J3 peak torques in
[`tools/cycloid/examples/*.toml`](../tools/cycloid/examples/) (a test in `analysis/sizing` fails if the sizing moves
by more than 0.05 N·m), the test stand calculations, which read the generated Rev B cycloid design, and the CAD
parameter tables in [`cad/`](../cad/README.md#parameter-tables) that become the SolidWorks global variables (a test in
`cad/solidworks` fails if link lengths, offsets, limits, belt teeth or rail travel differ from the model).

**After changing the model**, re-run in this order (all from the repo root):

```bash
python analysis/sizing/poise_sizing.py
python analysis/belts/poise_belt_drives.py --sim        # about a minute with --sim
python analysis/rail/poise_rail.py
(cd software && python -m poise.urdf generate && python studies/workspace_reach.py && python studies/force_control_study.py)
# if the J1 or J3 peak moved: edit tools/cycloid/examples/*.toml, then
(cd tools/cycloid && for d in j1_shoulder_15to1 j1_shoulder_15to1_revb j3_wrist_10to1; do python -m cycloid design examples/$d.toml --out designs/$d; done \
  && python studies/disc_material_study.py && python studies/fea_loads.py examples/j1_shoulder_15to1_revb.toml \
  && python studies/fea_loads.py examples/j1_shoulder_15to1_revb.toml --load-share 1.0)
python cad/j1-test-stand/stand_calcs.py
python cad/solidworks/make_equations.py              # SolidWorks global-variable files
```

## Key numbers

| Quantity | Value | Basis | Source |
|---|---|---|---|
| Link 1 / link 2 (joint to joint) | 386 / 309 mm | calculated: stock belt centre distances | [belt-drives.md](belt-drives.md) |
| Wrist axis to tool tip | 120 mm | estimated | [torque-sizing.md](torque-sizing.md) |
| Reach from J1 / from the J0 axis | 0.815 m / 0.865 m | calculated | [workspace results](../software/studies/output/workspace_results.md) |
| Rail | 2 × HGR20, 1000 mm, 0.64 m travel | calculated travel, sourced kit | [rail-and-carriage.md](rail-and-carriage.md) |
| Joint limits | turret ±170°, shoulder ±90°, elbow ±150°, wrist ±120° | assumed / sizing pose range | [`poise_arm.toml`](../model/poise_arm.toml) |
| Tool mass, max tip force | 1.0 kg, 20 N in any direction | assumed | [torque-sizing.md](torque-sizing.md) |
| Moving mass on the rail | 9.85 kg (5.65 kg arm and turret, 4.2 kg carriage) | estimated | [rail-and-carriage.md](rail-and-carriage.md) |
| J0 turret torque, cont / peak | 17.3 / 23.0 N·m; 17.0 N·m overturning on its bearing | calculated | [torque-sizing.md](torque-sizing.md) |
| J1 shoulder torque, cont / peak | 25.8 / 29.1 N·m (5.1 N·m pressing straight down) | calculated | [torque-sizing.md](torque-sizing.md) |
| J2 elbow drive, cont / peak | 6.0 / 6.3 N·m at the drive, 12.6 N·m at the joint | calculated | [torque-sizing.md](torque-sizing.md) |
| J3 wrist drive, cont / peak | 1.5 / 1.6 N·m at the drive, 3.1 N·m at the joint | calculated | [torque-sizing.md](torque-sizing.md) |
| Rail drive | 30.8 N peak, 0.49 N·m on a 20T pulley; closed-loop NEMA 23 (3.0 N·m) | calculated / sourced | [rail-and-carriage.md](rail-and-carriage.md) |
| Motors | M8325s on J0, J1, J2; GL80 KV30 on J3 | proposed | [torque-sizing.md](torque-sizing.md) |
| J1 margin (M8325s + 15:1) | 1.54 continuous / 2.7 peak (needs ≥ 1.5) | calculated, Kt × I ignores saturation | [torque-sizing.md](torque-sizing.md) |
| J1 motor current, conservative case | about 25.9 A, against 26 A for a cooled moteus-n1 | calculated | [torque-sizing.md](torque-sizing.md) |
| Cycloidal stages | 15:1 (16 pins) on J0–J2; 10:1 (11 pins) on J3 | proposed | [cycloidal-design.md](cycloidal-design.md) |
| 15:1 geometry (Rev B) | 80 mm pin circle, 8 mm ring pins, 10 mm discs, e = 1.4 mm, 8 × 5 mm output pins | proposed | [disc-material-trade-study.md](disc-material-trade-study.md) |
| Rev B contact stress, 7075 disc | 346 MPa ideal, 489 MPa one disc, against 800 MPa static | calculated | [Rev B report](../tools/cycloid/designs/j1_shoulder_15to1_revb/report.md) |
| Rev B profile backlash | 6.7 arcmin (profile only; real will be larger) | calculated | [Rev B report](../tools/cycloid/designs/j1_shoulder_15to1_revb/report.md) |
| 15:1 bearings | 2 × 61903 eccentric, 1 × 61801 input support, 2 × 61808 output | proposed; 61903 L10 ≈ 10,600 h at peak | [test-stand-design.md](test-stand-design.md) |
| Belt 1 (shoulder → elbow) | Gates 1000-5M-25, 30T → 60T, 2:1; rating / peak 2.47; 370 N hub load | sourced parts, calculated loads | [belt-drives.md](belt-drives.md) |
| Belt 2 (elbow → wrist) | Gates 800-5M-09, 24T → 48T, 2:1; rating / peak 2.15; 114 N hub load | sourced parts, calculated loads | [belt-drives.md](belt-drives.md) |
| Belt stiffness at the joint | elbow 2,365–4,453, wrist 681–1,283 N·m/rad (sim's EA to Gates cord, no mesh compliance) | calculated | [belt-drives.md](belt-drives.md) |
| Rail guide, worst block | 218 N; static safety factor 84 with unbranded blocks derated 50 % | calculated | [rail-and-carriage.md](rail-and-carriage.md) |
| Simulated force tracking (8 N on a gel phantom) | direct force PI 0.04 N RMS; admittance 0.24 N; impedance 2.2 N | **simulation, assumed parameters** | [force-control-design.md](force-control-design.md) |
| Cost | ≈ $1,561 test stand, ≈ $3,292 full arm (≈ $581 / $951 of that estimated) | quoted 15–16 Dec 2026 + estimates | [bom.md](bom.md) |

## Open decisions (need Avyukt)

1. **Reach: keep the 1000-5M-25 belt (L1 = 386 mm, reach 0.815 m) or switch to 950-5M-25 (L1 ≈ 362 mm, 0.79 m).**
   Recommendation: keep 1000 mm; it is the baseline everywhere now and costs only 1.8 % of J1 torque. See
   [belt-drives.md](belt-drives.md) §9.
2. **Wall type and rail location** (wood studs, concrete, or no drilling and a freestanding frame). Everything assumes wood
   studs at 16 in. See [rail-and-carriage.md](rail-and-carriage.md).
3. **Disc material:** 7075-T6 Rev B for the first test joint, 4140 as the drop-in upgrade. See
   [design-decisions.md](design-decisions.md) D8.
4. **J1 driver in the conservative case:** the cooled moteus-n1 is at its 26 A limit (calculated 25.9 A) when pushing
   20 N in the worst direction at full reach. Options: accept it (scanning straight down needs only about 5 A), use a
   moteus-x1 at J1 ($175), or lower the force target. Recommendation: keep the n1 for the test stand, decide after T4
   measures the real torque constant.
5. **Contact force target and tool mass** (20 N, 1 kg assumed). They drive J0, J1 and belt 1 more than anything else.
6. **CAD in SolidWorks: where it runs and the freeze scope.** SolidWorks needs Windows and the laptop is an
   Apple-silicon Mac; the plan moves the rail and carriage after the 10 Jan freeze so the ACT15 and stand drawings
   with GD&T fit. See [cad-plan.md](cad-plan.md) §0 and the decisions table there, including the disc profile
   tolerance and ring-pin hole fit from [drawings-and-gdt.md](drawings-and-gdt.md).

## Assumptions still unconfirmed

- 0.8 m class reach and a 1 kg tool; 20 N maximum tip force in any direction; 5 rad/s² joint acceleration.
- No 3D printer at home; the Invention Studio CNC is available for discs and plates.
- Wall of wood studs at 16 in centres behind 1/2 in drywall.
- Turret travel ±170° (cable wrap and hard stop); the rail load sweep only covers ±90° of yaw, on the
  assumption that the arm never points back into the wall.
- J0 axis 160 mm out from the rail-block face and J1 60 mm above the block centre (concept layout, not CAD).
- 80 % cycloidal efficiency; gearbox stiffness 3,000 / 1,500 N·m/rad; backlash 5–8 arcmin; belt EA 8 kN/mm. All
  four are test-stand measurements waiting to happen.
- Unbranded HGH20CA blocks at 50 % of the HIWIN rating.
- Fits and GD&T values in [drawings-and-gdt.md](drawings-and-gdt.md) are proposals; the SKF fit-table rows are
  marked for checking before release.
- Several parts were sold out or only priced in GBP on 15–16 Dec 2026 (M8325s, ODrive S1, Optibelt pulleys); recheck
  before ordering.

## Changed in this audit (16 Dec 2026)

- `model/poise_arm.toml` now carries the belt-drive link lengths (386 / 309 mm instead of 380 / 300), the 30T/60T and
  24T/48T pulleys, belt widths and stock belts, the 4.2 kg carriage split into its four parts, and the J0/J1 position from
  the rail design (it used a 0.12 m / 0.15 m guess before). Masses at a link end now follow the link length.
- The torque sizing, force sim, belt and rail scripts read the model instead of keeping their own copies, and were
  re-run. J1 peak moved from 28.6 to 29.1 N·m, so the cycloid examples, the disc study, the FEA loads and the test
  stand calculations were re-run at 29.1 N·m.
- The cycloid examples no longer put a 386 N belt pull on the gearbox output: the belt pulleys spin on stubs fixed to
  the links, so belt tension stays out of the gearbox.
- The README specification table now shows these proposed targets.
