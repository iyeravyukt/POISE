# J1 shoulder actuator test stand

> **Status: proposed (December 2026). Plans only.** Nothing on this page has been built or measured. Every
> load, life and deflection is a **calculated estimate** from catalogue ratings, the cycloid tool's idealised
> model and simple beam theory, produced by [`cad/j1-test-stand/stand_calcs.py`](../cad/j1-test-stand/stand_calcs.py)
> (full output in [`calcs.md`](../cad/j1-test-stand/calcs.md)). The design torques come from
> [`torque-sizing.md`](torque-sizing.md), which uses **estimated** masses. Dimensions are starting values for
> the SolidWorks model, not a frozen design.

Goal of the stand (roadmap M2): build one J1 actuator (ODrive M8325s + 15:1 cycloidal) and measure
**backlash, torsional stiffness, efficiency and torque vs. motor current**, each against its prediction,
before any other joint is made. The same actuator design is reused for J0 and the J2 drive.

Contents: [Design targets](#1-design-targets) · [Stack-up](#2-actuator-stack-up) · [Bearings](#3-bearing-selection) ·
[Housing parts to CAD](#4-housing-concept-parts-to-cad) · [Fixture](#5-test-fixture) ·
[Instruments and logging](#6-instruments-and-data-logging) · [Procedures](#7-test-procedures) ·
[Safety](#8-safety) · [Pre-build checklist](#9-pre-build-checklist) · [Sources](#sources)

---

## 1. Design targets

| Item | Value | Source |
|---|---|---|
| Peak output torque (design) | 29.1 N·m | torque-sizing.md, estimated masses (was 28.6 before the belt-drive link lengths) |
| Continuous output torque | 25.8 N·m (conservative case), 5.1 N·m pressing straight down | torque-sizing.md |
| Max output speed | 1.5 rad/s (215 rpm at the motor) | torque-sizing.md |
| Fixture load rating | 1.5 × peak = 43.7 N·m | this page. **Tests stop at 29.1 N·m**; the margin is for the fixture only |
| Gearbox | 15:1 **Rev B**: 16 ring pins Ø8 on Ø80, e = 1.4 mm, 2 discs × 10 mm, 8 output pins Ø5 on Ø48 | [`tools/cycloid/designs/j1_shoulder_15to1_revb`](../tools/cycloid/designs/j1_shoulder_15to1_revb/report.md), chosen in [`disc-material-trade-study.md`](disc-material-trade-study.md) (proposed) |
| Predicted geometric backlash | 6.67 arcmin (profile modification only; real backlash will be larger) | cycloid tool report |
| Motor | ODrive M8325s 100KV: Ø92, 46.5 mm mounting plane to rotor face, stator M4 on Ø40, rotor M3 on Ø31 with a Ø3 locating pin, Kt 0.083 N·m/A | [ODrive shop page](https://shop.odriverobotics.com/products/m8325s), [ODrive motor docs](https://docs.odriverobotics.com/v/latest/hardware/odrive-motors.html) |
| Driver | mjbots moteus-n1 with heatsink + fan, MA600 output encoder on AUX2 | bom.md |

Motor current needed at the output, using Kt × 15 × the **assumed** 80 % efficiency: 5 A for 5 N·m, 10 A for 10 N·m,
20 A for 20 N·m, 29.2 A for 29.1 N·m. Anything above the cooled n1's 26 A continuous rating is a short hold only.

## 2. Actuator stack-up

![J1 actuator stack-up, schematic half-section to scale](../cad/j1-test-stand/stackup.svg)

Axial positions in mm from the motor's stator mounting plane (z = 0), positive toward the output. All of these are
user parameters in [`parameters.csv`](../cad/j1-test-stand/parameters.csv); change them there and re-run the script.

| z from | z to | Part | Notes |
|---:|---:|---|---|
| −8.0 | 0 | Motor plate | 6061. Stator bolts on with 4× M4 on Ø40; moteus-n1 mounts behind it over the motor's shaft magnet |
| 0 | 46.5 | M8325s | Outrunner: the rotor face at z = 46.5 is the input |
| 46.5 | 52.5 | Lock ring + input shaft flange | Bolted to the rotor through its M3 holes on Ø31, centred on the Ø3 pin. 16 radial Ø4 lock holes in its rim |
| 54.0 | 62.0 | Bulkhead (motor-side pin wall) | Part of the motor can. 16 ring-pin bores Ø8 on Ø80 |
| 62.5 | 66.5 | Output pin support ring | Ties the free ends of the 8 output pins together (see below) |
| 67.0 | 77.0 | Disc A on 61903 | Cam offset +1.4 mm |
| 78.0 | 88.0 | Disc B on 61903 | Cam offset −1.4 mm. Same part as disc A, mounted turned 180° |
| 88.5 | 96.5 | Output carrier flange (Ø62) + end-cap pin wall | 61801 support bearing for the input shaft sits in the carrier centre |
| 97.0 | 117.0 | 2× 61808 with a 6 mm spacer | Output bearings in the end cap. DIN 471 40 ring outboard |
| 119.0 | | Output face | 6× M4 + 2× Ø4 dowels on Ø30, magnet pocket in the centre |

**Package: Ø104 mm × 127 mm** from the back of the motor plate to the output face (moteus-n1 and its fan add to
the back). The 104 mm comes from a 2 mm gap and 4 mm wall around the 92 mm rotor.

### Why the output pins get a support ring

The cycloid tool's peak output-pin force is 303.1 N. If each 5 mm pin only sticks out of the carrier like a
cantilever, the far disc loads it about 15 mm out and the script gives **131 µm** of deflection and 408 MPa bending
stress. That deflection is more than six times the 20 µm running clearance the disc profile is designed with, so the
load sharing the tool assumes would not happen. A 4 mm ring that links the pin tips (it turns with the output)
cuts this to **6 µm and 101 MPa**. Cost: 4.5 mm of length and one more part.

Ring pins are seated at both ends (bulkhead and end cap) with 26.5 mm free span: 0.5 µm and 12 MPa at the 173.4 N
peak pin force.

### Input shaft

One-piece steel shaft (1045 or 4140): Ø12 journal at the motor end (pressed into the lock ring and pinned, with a
Ø3 centre hole that fits the rotor's locating pin), **cam A Ø17 offset +1.4 mm, 1 mm relief groove, cam B Ø17 offset
−1.4 mm**, Ø12 journal at the output end in the 61801. Bearing A slides on from the motor end and bearing B from the
output end, so no keys are needed. Turning it needs two offset set-ups (4-jaw chuck or an offset fixture).

Fallback if the offset turning is a problem: a Ø10 shaft with two identical eccentric bushings (Ø17 OD, Ø10 bore
offset 1.4 mm; 2.1 mm wall at the thin side), each keyed on its **thick** side with a 3 × 3 key, and two keyways in the shaft 180° apart. Do not
use a Ø12 shaft with bushings: the thin side of the bushing is only 1.1 mm.

Torque on the shaft is tiny (2.4 N·m peak input, about 12 MPa shear at Ø10). The loads that matter are the
bearing loads below.

## 3. Bearing selection

Ratings from the Schaeffler catalogue pages (links in [Sources](#sources)), read 2026-12-15. Lives use the cycloid
tool's **peak** loads held constant, which is pessimistic for an arm that rarely runs at peak.

| Position | Part | d × D × B (mm) | Cr / C0r (kN) | Load (calculated) | Result (calculated) |
|---|---|---|---|---|---|
| Eccentric, one per disc (×2) | 61903-2RS | 17 × 30 × 7 | 4.90 / 2.55 | 930 N peak | L10 = 10,616 h at 229 rpm relative; C0/P = 2.7 |
| Input shaft support, in the carrier (×1) | 61801-2RS | 12 × 21 × 5 | 2.04 / 1.04 | 230 N | L10 ≈ 50,700 h; C0/P = 4.5 |
| Output, in the end cap (×2) | 61808-2RS | 40 × 52 × 7 | 5.40 / 4.40 | 196 N / 341 N at 1.5 × peak on the lever | C0/P = 13 (static, test stand) |

Notes:
- **The 61903 is set by the disc design.** The tool's `bore_radius = 15` is the 61903's 30 mm OD. The 10,616 h
  matches the tool's own L10 check (11,181 h) when `eccentric_bearing_c_n = 4900` (it is 0 in the example file; worth
  setting).
- **The two discs' bearing forces cancel, but their moment does not.** 930 N × 11 mm disc spacing = 10.2 N·m. It is
  reacted by the 61801 and by the motor's own rotor bearings. The script takes the motor bearing reaction at the
  rotor face (the shortest plausible span, so pessimistic): 230 N. **Ask ODrive whether the M8325s bearings
  accept about 230 N of radial load at the rotor face.** If not, add a bearing in the bulkhead and decouple the
  shaft from the rotor with a short flexible coupling.
- **61808 pair for the arm.** On the stand the output bearings only see the lever load. On the arm, J1's output
  also carries link 1's moment, and the J2 copy carries a 386 N belt pull. 13 mm between bearing centres is short
  for moment loads: recheck in CAD with the real link offset, and widen the spacer or move to a crossed roller
  (BRG-3) if needed.
- Use the 2RS sealed versions and keep the grease. Ring pins and discs run in their own grease (see section 4).

## 4. Housing concept: parts to CAD

Link [`parameters.csv`](../cad/j1-test-stand/parameters.csv) into the parts as SolidWorks global variables
(`cad/solidworks/equations/act15.txt`, [cad-plan.md §3](cad-plan.md#3-parameters-csv-to-solidworks-global-variables)) so the CAD and the script stay in sync.
Fits and GD&T for these parts are proposed in [drawings-and-gdt.md](drawings-and-gdt.md); where they differ from the
fits in this table (disc bore M7, cams and journal j5, pin holes F7/N7), that page is newer. Import the discs with
[`cycloid-cad-import.md`](cycloid-cad-import.md).

| # | Part | Material / process | Key features |
|---|---|---|---|
| 1 | Motor plate | 6061, 8 mm, waterjet/mill | 4× M4 c'sunk on Ø40 for the stator; centre hole for the shaft magnet; moteus-n1 mounting holes behind; 6× M4 to the can flange; 4× M5 to the stand upright |
| 2 | Motor can + bulkhead | 6061, turned + milled | ID 96, wall 4, flange at the plate end. Bulkhead 8 mm with 16× Ø8 ring-pin bores on Ø80 and a Ø20 centre bore. One radial Ø4 H7 lock port at z = 49.5. Vent slots in the wall so the motor can breathe. 2× Ø4 dowel holes to the end cap |
| 3 | Lock ring | 6061, Ø84 × 6 | M3 c'bores on Ø31 to the rotor, Ø12 H7 centre (shaft press fit + Ø3 cross pin), 16 radial Ø4 H7 holes 8 mm deep in the rim |
| 4 | Input shaft | 1045/4140, turned | See 2. Cams Ø17 k5 for the 61903 inner races; journals Ø12 k5 |
| 5 | Discs A and B (same part) | 7075-T6 plate, 10 mm (v1) | From the Rev B `disc1.dxf`; Ø30 H7 bore for the 61903, 8× Ø7.8 output holes on Ø48. Material proposed in [`disc-material-trade-study.md`](disc-material-trade-study.md) (ideal-model Hertz 346 MPa); FEA per [`fea-plan.md`](fea-plan.md) before cutting metal |
| 6 | Pin support ring | 7075 or steel, Ø62 × 4 | 8× Ø5 H7 (slip) on Ø48, Ø24 bore (clears the cam orbit) |
| 7 | Output carrier | 4140 or 7075, turned | Ø62 × 8 flange with 8× Ø5 press holes on Ø48; Ø40 k5 hub through the 61808s; Ø21 H7 × 5 recess for the 61801 on the inside; output face: 6× M4 and 2× Ø4 H7 on Ø30, magnet pocket in the centre; DIN 471 40 × 1.75 groove |
| 8 | End cap | 6061, turned + milled | 8 mm pin wall with 16× Ø8 on Ø80 (match-drilled with part 2); Ø52 H7 seat for the 61808 pair with a shoulder at the inner end and a DIN 472 52 × 2 groove at the outer end; flange to the can |
| 9 | Bearing spacers | 6061 | Inner race 40 × 46 × 6, outer race 46 × 52 × 6 |
| 10 | Pins | Hardened dowels ISO 8734 (DIN 6325) m6 | 16× 8 × 45 ring pins (42.5 mm seated length), 8× 5 × 35 output pins (34 mm) |

Fabrication notes:
- **Match-drill the ring-pin holes.** Clamp the can bulkhead and the end cap together on their alignment dowels
  and drill + ream all 16 holes in one set-up. A small position error between the two walls tilts every pin. Ream
  for the slight clearance the trade study recommends, so the ring pins can roll.
- **The output face is too small for bolts alone.** 6× M4 on Ø30 cannot carry 43 N·m by friction, so 2× Ø4
  dowels take the torque (calculated 1,455 N each at 1.5 × peak: 116 MPa shear, 45 MPa bearing on 6061). The arm's
  link 1 uses the same pattern.
- **Running gaps:** 0.5 mm between parts that turn at different speeds (support ring, discs, carrier). Use PTFE or
  bronze shim washers if a disc rubs.
- **Lubrication:** grease the ring pins, output pins and disc edges (a lithium EP grease is a common choice). Note
  the grease in the test metadata; it changes efficiency.

### 4.5 Build order

1. **v0 fit check (optional, one evening):** print parts 2, 3, 5, 6, 7, 8 in PETG with real bearings and pins, spin
   it by hand and at low current (under about 3 N·m). Checks assembly order and clearances, not performance.
2. **v1:** machined parts as listed, tag the commit `gearbox-v1` (cad/README convention) before any test.

Assembly order: bearings into the end cap → carrier hub through the bearings from inside → DIN 471 ring → output
pins pressed into the carrier → disc B (turned 180°) on its bearing → disc A on its bearing, both on the shaft →
shaft end into the 61801 → support ring over the pin tips → ring pins into the end cap → can + bulkhead over the pins
and onto the dowels → lock ring onto the shaft → bolt the whole gearbox to the rotor and the can to the motor plate.
Check that it turns smoothly by hand before powering it.

## 5. Test fixture

The actuator axis is **horizontal**, so the lever works in a vertical plane like the real shoulder, and dead weights
can be hung directly.

| Part | Concept | Size (starting values) |
|---|---|---|
| Base plate | 6061, clamped to the bench with two C-clamps. A 3 mm steel strip along it for the magnetic bases | 12 × 300 × 450 mm |
| Upright | 6061, two corner gussets to the base. Actuator motor plate bolts to its face with 4× M5; cut-out behind for the moteus-n1, fan and wires | 12 × 220 × 350 mm, axis 250 mm above the base |
| Input lock | Hardened Ø4 L-pin through the can's radial port into one of the lock ring's 16 holes. Any input position, in 22.5° steps | Pin force 69 N at 1.5 × peak (calculated). 0.02 mm pin clearance shows up as only 0.11 arcmin at the output |
| Indicator arm (unloaded) | Light bar clamped to the output face **under** the lever with the same bolts and dowels. The dial indicators read this arm, not the loaded lever | 20 × 10 × 460 mm 6061, flat pads at ±200 mm, Ø20 centre hole |
| Lever | Bar on the output face, Ø6 H7 load holes at ±100, ±200, ±300 mm, Ø20 centre hole | 30 (deep) × 12 × 680 mm 6061 |
| Load link | Rod end → S-beam load cell → M8 RH/LH turnbuckle → rod end → clevis on the base. Vertical when the lever is level. Turning the turnbuckle pulls **or pushes**, so torque sweeps smoothly through zero | 97 N at peak, 146 N at 1.5 × peak (49 % of a 30 kg cell) |
| Dial indicators (×2) | 0.01 mm, on the steel strip, plungers on the indicator arm pads at +200 and −200 mm | |
| Hard stops | Two rubber-capped M8 screws under the lever ends, set to about ±3° | |
| Output encoder bracket | Small bridge from the base that holds the MA600 breakout in front of the lever's centre hole, facing the magnet in the output face | Gap per the MA600 breakout docs |
| Weight hanger | Clevis + hook for slotted masses at any load hole | |
| Prony brake (efficiency test) | 6061 drum Ø80 × 20 on the output face (same bolt pattern) instead of the lever. Split arm with two UHMW-PE shoes, clamped by 2× M6 bolts with springs. The arm's end at r = 200 mm reacts on the same load link (fixed length) | Up to about 43 W to absorb (28.6 N·m × 1.5 rad/s) |

**Why a separate indicator arm:** under 146 N at 300 mm, the 30 × 12 lever itself bends 279 µm at the 200 mm
indicator radius (calculated), which would read as **4.8 arcmin of fake joint twist**. That is the same size as the
backlash being measured. Reading an unloaded arm removes it.

**Why two indicators on opposite sides:** the output hub also moves sideways a little as the bearings deflect. Both
indicators see that motion equally, and it cancels in the difference.

## 6. Instruments and data logging

| Quantity | Instrument | How it reaches the CSV |
|---|---|---|
| Link force | Phidgets FRC4162_0 (30 kg S-beam) → SparkFun NAU7802 → Teensy | Firmware `load_cell` module, logged over USB |
| Output angle (static tests) | Two 0.01 mm dial indicators at r_d = 200 mm | Read by eye, typed in |
| Output angle and speed (moving tests) | MA600 on the moteus AUX2 port | moteus telemetry |
| Motor current, speed, temperature | moteus-n1 telemetry (q-axis current, velocity, board and motor temperature) | Logged with the same timestamps |
| Masses | Slotted masses, each checked on a scale | Metadata line |

Conversions (write these in the CSV `# setup:` line so the numbers can be checked later):
- **Sign convention:** looking at the output face, counter-clockwise is positive for both torque and angle (set the
  MA600 direction to match).
- **Angle from the indicators:** right indicator (at +r_d) reading d_R, left (at −r_d) reading d_L, both in mm, both
  increasing when the plunger is pushed in. `angle_rad = (d_R − d_L) / (2 × r_d)`. A hub that moves straight up adds
  the same to both and cancels.
- **Torque from the link:** link force F (N, tension positive) at lever radius r_L (m, measured hole to axis):
  `torque_nm = −F × r_L` when the link is on the right-hand (+x) end (tension pulls that end down, which is clockwise).
- **Motor torque from current:** `τ_motor = Kt_cal × i_q − τ_drag(ω)`, with Kt_cal and τ_drag from test T1.

File naming follows [`test-data/README.md`](../test-data/README.md):
`<date>_j1_<test>_gearbox-v1_run<NN>.csv` in `test-data/raw/`. Fill every `#` metadata line.

## 7. Test procedures

Run them in this order. Each later test relies on numbers from an earlier one. Before every test: e-stop tested,
hard stops set, current limit set for that test (section 8), and the stand clamped down.

### T0. Load cell calibration (before anything else)
Template: [`loadcell_calibration.csv`](../test-data/templates/loadcell_calibration.csv) (`force_n, reading_counts`).
1. Hang the S-beam from a fixed hook. Tare with nothing on it.
2. Hang 0, 1, 2, 5, 10, 15 kg (as available), then back down. Wait 10 s at each, average 2 s of readings.
3. `force_n` = mass × 9.81, with each mass checked on a scale first.
4. Fit with `poise_torque_constant(reading_counts, force_n)`: `k_nm_per_a` is then N per count, `offset_nm` the
   zero offset, and `r_squared` should be very close to 1. Repeat in compression with a mass resting on the cell.

### T1. Motor-only torque constant and drag (gearbox not yet fitted)
Template: [`torque_vs_current.csv`](../test-data/templates/torque_vs_current.csv), joint `j1-motor-only`.
1. Bolt a short lever (adapter plate on the rotor's M3 holes) to the bare motor, link on at 100 mm.
2. Torque mode, current steps 0 → 10 A → −10 A → 0 in 1 A steps, 2 s each; average the load cell over the last 1 s.
3. `poise_torque_constant` gives **Kt_cal**. Compare with ODrive's 0.083 N·m/A.
4. Drag: remove the lever, spin the motor at the input speeds used in T5 (3.75, 7.5, 15, 22.5 rad/s), both
   directions, and log the steady current. τ_drag(ω) = Kt_cal × i_q at each speed. Record it in an `efficiency.csv`
   with output columns set to 0 and note "motor only, no load" in the setup line.

### T2. Run-in and no-load drag of the gearbox
Template: `efficiency.csv` with `output_torque_nm = 0`.
1. Gearbox fitted, output free (lever off). Run 0.5 rad/s output for 10 min each way, then 1.5 rad/s for 5 min each way.
2. Log current and speed at each speed after run-in. This is the no-load input torque and the starting friction
   number. Note any noise, ticking (a pin or bearing), or a once-per-revolution current ripple (eccentricity or a
   tight spot); a once-per-output-turn ripple points at the output pins or bearings.
3. Check the measured ratio `input_speed / output_speed` = 15.00.

### T3. Backlash and torsional stiffness (input locked)
Template: [`backlash_stiffness.csv`](../test-data/templates/backlash_stiffness.csv) (`torque_nm, angle_rad`).
Script: `poise_backlash_stiffness` (or copy [`analyze_backlash.m`](../analysis/matlab/analyze_backlash.m)).
1. Driver **disabled**. Insert the lock pin. Fit the indicator arm and lever, link on the +300 mm hole. Zero both
   indicators with the turnbuckle at zero force.
2. Load path, approaching every point in one direction only (if you overshoot, carry on, do not back up):
   0 → +T_max in 10 steps → −T_max in 20 steps → 0 in 10 steps. Wait 5 s at each step, then record F, d_R, d_L.
3. Do 3 cycles at T_max = 10 N·m, then 3 at 20 N·m, then 3 at **29.1 N·m** (the design peak, 97 N on the link).
   Stop if the curve shows a sudden jump or a crunch is heard.
4. Save each T_max as its own file. Also log the MA600 angle in a second file with the same torques, to compare the
   encoder against the indicators (its resolution is much coarser than the indicators).
5. Analyse with the default `load_fraction` 0.5. Report **lost motion (arcmin)** and **stiffness (N·m/rad)** per
   T_max, and compare lost motion with the 6.67 arcmin profile-only prediction.
6. Repeat once with the driver in position hold instead of the lock pin (servo-locked) and note the difference. That
   is the stiffness the arm will actually have under control.

What the measurement includes: profile backlash, output-hole and pin clearances, bearing play, and the twist of pins,
discs, carrier and housing. Lock-pin play adds only about 0.1 arcmin (divided by 15).

### T4. Torque vs. motor current (output stalled, input free)
Template: [`torque_vs_current.csv`](../test-data/templates/torque_vs_current.csv) (`current_a, torque_nm`).
Script: `poise_torque_constant`.
1. Lock pin **out**. Lever on, link at +300 mm, turnbuckle set so the lever is level. The output is now held by the
   link and cannot turn more than the stand's compliance.
2. Torque mode. Current steps: 0 → 20 A in 2 A steps → 0 → −20 A → 0. Hold 2 s each, average the last 1 s of F.
3. Then single short points at 24 and 29.2 A (≤ 2 s, watch the driver temperature), each direction.
4. Fit: `k_nm_per_a` is the effective output torque constant. Compare with Kt_cal × 15 × efficiency (from T5).
   The up and down ramps will differ because of static friction: report both fits and the gap between them. That gap
   is how far motor current alone misjudges contact force, which matters for force control.

### T5. Efficiency (Prony brake)
Template: [`efficiency.csv`](../test-data/templates/efficiency.csv)
(`input_torque_nm, input_speed_rad_s, output_torque_nm, output_speed_rad_s`). Script: `poise_efficiency`.
1. Swap the lever for the brake drum. Brake arm on the link at r_b = 200 mm, link at a fixed length.
2. Velocity mode at output speeds 0.25, 0.5, 1.0, 1.5 rad/s (input 3.75 to 22.5 rad/s).
3. At each speed, tighten the brake until the output torque reaches 2, 5, 10, 15, 20, 25 N·m. Once steady, log 5 s
   and average. Keep each point under 20 s and let the drum cool between rows (check it stays under about 60 °C).
4. Columns: `input_torque_nm = Kt_cal × i_q − τ_drag(ω)`, `input_speed_rad_s` from the motor encoder,
   `output_torque_nm = F × r_b`, `output_speed_rad_s` from the MA600.
5. Run both directions. Report efficiency vs. torque at each speed and compare with the 80 % assumed in the
   torque sizing. If it differs, re-run the sizing with the measured value.

### T6. Backdrive torque (does the arm fall when power is cut?)
Template: `backlash_stiffness.csv` columns, one file per case. No script yet: read the breakaway point off the plot.
1. Lock pin out, driver output **off** (phases open). Turn the turnbuckle slowly and note the torque at which the
   output starts to turn continuously.
2. Repeat with the phases shorted (dynamic braking), and turn at a steady rate by hand to note the resisting torque.
3. Compare with J1's gravity torque (13.0 N·m, calculated). This answers the open question in
   [`electronics-architecture.md`](electronics-architecture.md): if breakaway is below 13 N·m the arm will sag on
   an e-stop.

### T7. Thermal hold
No template: log moteus telemetry and note the result in the build log.
1. Hold 13 N·m (J1's gravity case) against the link for 10 min, then 20 N·m for 2 min.
2. Log driver and motor temperature every second. Stop at the moteus temperature limits. This checks the heatsink
   and fan plan for the J1 driver.

### After the tests
Take the gearbox apart. Photograph the disc edges, pins and output holes. Look for wear marks: an even polish means
good load sharing, marks on a few pins only mean the clearance or the pin circle is off. Note it in
[`build-log.md`](build-log.md) with the run files it came after, then decide the `gearbox-v2` changes (roadmap M2,
step 6).

## 8. Safety

- **E-stop first.** The motor bus goes through the e-stop contactor from day one, including T1.
- **Current limit per test** in the moteus config (`servo.max_current_A`): 10 A for T1–T2, 20 A for the T4 ramps,
  raised only for the short peak points. Also set output position limits (`servopos.position_min/max`) to a few
  degrees during T3–T4.
- **Stay out of the lever's plane** when loading. The hard stops catch it if something breaks.
- **Dead weights** hang no higher than 300 mm above the base, with something soft under them.
- **The brake drum gets hot.** Let it cool between rows.
- Never exceed 29.1 N·m in a test. The fixture is sized for 1.5 × that so a mistake does not break it.

## 9. Pre-build checklist

Design and ordering (before cutting metal):
- [ ] Confirm the target tip force and tool mass (they set 29.1 N·m), or accept the current estimates
- [ ] Check M8325s stock (sold out on 2026-12-15); fallback D6374 at 18:1 needs a new cycloid design
- [ ] Download the M8325s model from ODrive's Onshape page; confirm the rotor's M3 hole count and depth, the
      locating pin, and the shaft magnet position for the moteus-n1
- [ ] Ask ODrive whether the M8325s bearings take about 230 N radial at the rotor face (section 3)
- [ ] Accept or change the proposed disc material and Rev B geometry ([`disc-material-trade-study.md`](disc-material-trade-study.md)); run the disc FEA in [`fea-plan.md`](fea-plan.md)
- [ ] Set `eccentric_bearing_c_n = 4900` in `j1_shoulder_15to1_revb.toml` and regenerate (L10 then passes at 11,181 h)
- [ ] Link `act15.txt` in SolidWorks; model parts 1–10; check every running gap with Interference Detection
      through one full input turn
- [ ] Check the S-beam's thread size on its datasheet and order matching rod ends
- [ ] Find the magnet size and air gap for the MA600 in the mjbots docs; size the output-face pocket
- [ ] Order: BOM rows with `qty_test_stand` > 0 ([`bom.csv`](bom.csv)), including BRG-1/2/4/5/6 and TST-1 to TST-5

Before the first power-up:
- [ ] Gearbox turns smoothly by hand through several output turns, with no tight spot
- [ ] Measured ring-pin circle, pin diameters and disc profile (calipers or CMM at the Invention Studio) written down
- [ ] Hardware revision tagged `gearbox-v1`, commit hash in every CSV's `hardware_rev`
- [ ] E-stop and contactor tested with the motor unpowered
- [ ] moteus calibrated on the bare motor; MA600 direction matches the sign convention
- [ ] Load cell calibrated (T0)

## Sources

- ODrive M8325s product page (dimensions, mounting, CAD link): https://shop.odriverobotics.com/products/m8325s
- ODrive motor characteristics (Kt, current ratings): https://docs.odriverobotics.com/v/latest/hardware/odrive-motors.html
- Schaeffler 61903-2Z (Cr 4.9 kN, C0r 2.55 kN): https://medias-at.schaeffler.com/en/product/rotary/rolling-and-plain-bearings/ball-bearings/deep-groove-ball-bearings/61903-2z%3En/p/353730
- Schaeffler 61808-2RSR (Cr 5.4 kN, C0r 4.4 kN): https://medias-at.schaeffler.com/en/product/rotary/rolling-and-plain-bearings/ball-bearings/deep-groove-ball-bearings/61808-2rsr%3En/p/353641
- Schaeffler 61801 (Cr 2.04 kN, C0r 1.04 kN): https://medias-at.schaeffler.com/en/product/rotary/rolling-and-plain-bearings/ball-bearings/deep-groove-ball-bearings/61801%3En/p/2563218
- Phidgets S-type load cells (FRC4162_0, 30 kg, $40): https://www.phidgets.com/?prodid=229
- ISO 281:2007 (bearing rating life), ISO 76 (static load rating), ISO 8734 (hardened dowel pins), DIN 471/472
  (retaining rings): cited by designation; check the current editions before quoting them formally.
- Cycloid loads and geometry (Rev B): [`tools/cycloid/designs/j1_shoulder_15to1_revb/report.md`](../tools/cycloid/designs/j1_shoulder_15to1_revb/report.md)
