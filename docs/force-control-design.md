# Force-control design (simulation study)

> **Everything on this page is from a simulation with assumed parameters. Nothing here is measured.**
> Masses come from the early torque-sizing estimates, and belt stiffness, gearbox stiffness, backlash,
> friction and phantom stiffness are educated guesses. The point is to find which choices matter
> before hardware exists, and to have a model ready to re-run with test-stand numbers. Do not quote
> these force errors as POISE performance.

Code: [`software/src/poise/sim/`](../software/src/poise/sim/) · Study script:
[`software/studies/force_control_study.py`](../software/studies/force_control_study.py) · Raw results:
[`software/studies/output/`](../software/studies/output/)

## Summary

The demo task is holding an ultrasound probe on a gel phantom at about 8 N while sliding it 15 cm
at 20 mm/s. The phantom surface has ±4 mm of curvature the controller doesn't know about. Three
controllers were simulated on a model of J1 to J3 with flexible belts and gearboxes, backlash,
joint friction, and a 320 Hz load cell.

| Controller (default gains) | RMS force error over the slide | Worst error | Verdict |
|---|---|---|---|
| **Direct force PI** (load-cell feedback, torque mode) | **0.04 N** | 0.12 N | Use this for the demo |
| Admittance (load cell moves a position setpoint) | 0.24 N | 0.39 N | Good fallback. Less sensitive to soft belts, and position mode is easier to make safe |
| Impedance (spring toward a guessed surface, no load cell) | 2.2 N | 3.7 N | Not enough on its own: surface error turns straight into force error |

Design takeaways (all from simulation):

1. **Close the force loop on the load cell.** Without force feedback, every millimetre of surface
   error costs about the spring stiffness in force. With ±4 mm of unknown shape, impedance control
   alone is off by 2 to 4 N.
2. **Put damping on the motor side, not the output side.** Damping computed from the output
   encoders acts through the belts. In the study it made errors worse and went unstable as damping
   rose (Dx = 120 N·s/m). Asking each moteus to damp its own motor encoder (its `kd` term) fixed it and
   cut the error by about 3x. This is the most useful finding for firmware.
3. **The belts matter, the backlash mostly doesn't.** Errors stay flat down to about half the assumed
   belt stiffness and grow below that (0.2x to 0.3 N). During contact, gravity and the pressing force
   keep each gearbox loaded on one side, so backlash up to 30 arcmin barely changed the result.
   Backlash still matters when the arm moves freely and at the moment of contact.
4. **The NAU7802 at 320 Hz is fast enough** for the gains that work here. At 80 Hz, the higher-gain
   controller got about 5x worse.
5. **Measure belt stiffness early** (it's already planned for the test stand). It's the parameter
   the force loop is most sensitive to, and the guessed value is the least certain.

## The model

Planar model of the vertical plane J1 (shoulder), J2 (elbow) and J3 (wrist) move in. Rail and
turret are held still, which matches the planned sweep. Plane frame: origin on the J1 axis, x away
from the wall, z up. Angles follow `poise.geometry` (tool pitch = q1 + q2 + q3, −90° = probe straight
down).

```
 motor ─(15:1 cycloidal, stiffness Kg, backlash b)─ gearbox output α ─(belt, ratio k, stiffness Kb)─ joint q ─ link
          moteus loop runs here on the motor encoder                      output encoder reads here
```

* **Rigid-body arm:** point masses with their own inertia (same estimates as
  [`analysis/sizing/`](../analysis/sizing/)). Gravity torques are checked against `poise.statics` in
  the tests, and energy is conserved when the arm swings freely.
* **Flexible transmission per joint:** gearbox and belt springs in series, a dead band for gearbox
  backlash, and light structural damping. Belt coupling uses the same matrix as `poise.coupling`
  (moving J1 turns the elbow belt). Each motor's rotor inertia is reflected through its gear ratio.
* **Joint friction:** Coulomb plus viscous at each gearbox output.
* **Drivers:** each moteus runs `tau = kp(pos − α) + kd(vel − α̇) + tau_ff` at the simulation rate
  (5 kHz), clipped to a torque limit.
* **Gel phantom:** Hunt-Crossley contact `F = k·d^1.5·(1 + c·ḋ)`, sized so 8 N is about 5 mm deep.
  Friction is μ = 0.15 with ultrasound gel. The surface has a ±4 mm, 15 cm wavelength curve.
* **Sensors:** 14-bit output encoders, filtered velocity estimate, and a single-axis load cell along
  the probe axis. The load cell is sampled at the NAU7802's 320 Hz, has 0.03 N noise, and gets a
  40 Hz low-pass. The control loop runs at 1 kHz on the Teensy.
* **Controller model error:** the controllers' arm model is 10% heavier than the "real" one, and they
  never see the true surface.

### Table 1: assumed parameters

Every value below is an assumption. Replace each one as CAD or test data comes in. They all live in
`poise.sim.params.assumed_parameters()`.

| Parameter | Assumed value | Where it came from | How to replace it |
|---|---|---|---|
| Link lengths L1, L2, tool | 0.38, 0.30, 0.12 m | Torque sizing estimates | CAD |
| Link and tool masses | 0.2 to 1.0 kg each, 3.05 kg on J1 to J3 | Torque sizing estimates | CAD mass properties |
| Gear ratios | 15:1, 15:1, 10:1 | Torque sizing (PR #3) | Final cycloidal design |
| Rotor inertia | 1e-4, 1e-4, 5e-5 kg·m² | Sizing estimate, wrist guessed | Motor datasheets |
| Gearbox torsional stiffness | 3000, 3000, 1500 N·m/rad | Guess: about 1/10 of a commercial unit this size | Test stand (torque vs. twist) |
| Gearbox backlash | 5, 5, 8 arcmin | Guess | Test stand (`analyze_backlash.m`) |
| Belt EA | 8 kN per mm of width | Guess for glass-cord HTD rubber belt | Test stand (belt stretch vs. load) |
| Belt widths, spans | 25 mm / 0.38 m, 9 mm / 0.30 m | Torque sizing (the belt drive design now gives 0.386 / 0.308 m spans and 60T / 48T driven pulleys: about 2.2x the elbow belt stiffness at the same EA, see [belt-drives.md](belt-drives.md) section 5) | CAD |
| Joint stiffness that results | 3000, 979, 450 N·m/rad | Calculated from the rows above | |
| Joint friction | 0.4, 0.4, 0.2 N·m Coulomb | Guess | Test stand (current at slow constant speed) |
| Torque limits | 40, 40, 12 N·m | Torque sizing peak margins | Motor and driver limits |
| Phantom | 8 N at 5 mm deep, exponent 1.5 | Guess for a soft gel phantom with a ~5 cm probe face | Press the real phantom on the load cell |
| Phantom friction | μ = 0.15 | Guess, probe sliding on ultrasound gel | Drag test |
| Surface shape | ±4 mm over 15 cm | Chosen to stress the controller | Real phantom |
| Load cell | 320 Hz, 0.03 N noise, 40 Hz filter | NAU7802 max rate; noise guessed | Bench test of the TAL220 + NAU7802 |
| Control rate | 1 kHz | Planned Teensy loop | Firmware |

## The scenario

1. Start 8 mm above the phantom with the probe pointing down. Move down at 10 mm/s until the load
   cell reads more than 0.5 N.
2. Ramp the target from the reading at contact up to 8 N over 0.5 s, then hold for 1 s.
3. Slide 15 cm along +x at 20 mm/s while holding 8 N, then hold for 0.5 s.

Force error is the true force along the probe axis minus the target, over the 7.5 s slide. If the
normal force goes over 40 N, the run is stopped and marked unstable, as the firmware's force limit
would.

## The controllers

All three share the same sweep-direction (x) and tool-pitch control: a Cartesian spring
(1500 N/m, 30 N·m/rad) with gravity feedforward from the (10% wrong) model. They differ only along
the surface normal:

* **Impedance:** a spring (Kz) whose rest point sits below the surface height found at contact, deep
  enough to give 8 N on a flat phantom of the expected stiffness. No load-cell feedback.
* **Direct force PI:** normal force command = target + Kp·error + Ki·∫error, plus damping on normal
  velocity. The drivers run in torque mode.
* **Admittance:** the force error drives a virtual mass-damper (M = 1 kg, B) that moves the normal
  position setpoint. Inverse kinematics turn it into joint targets, and each moteus holds them with a
  stiff position loop on its motor encoder.

Damping along x and on tool pitch comes from each driver's `kd` on its motor encoder (2, 2,
0.4 N·m·s/rad at the gearbox output). The planned sweep velocity is the velocity target, so the
damping doesn't fight the slide. See [finding 2](#3-where-the-damping-comes-from).

## Results

### 1. Baseline comparison

![Force traces for the three controllers](../software/studies/output/baseline_force_traces.svg)

| Controller | Gains | RMS error | Worst error | Mean error | Overshoot at contact |
|---|---|---|---|---|---|
| Direct force PI | Kp 1, Ki 15 /s, Dz 60 N·s/m | 0.04 N | 0.12 N | +0.01 N | +0.50 N |
| Admittance | M 1 kg, B 100 N·s/m | 0.24 N | 0.39 N | −0.07 N | +0.51 N |
| Impedance | Kz 800 N/m, Dz 50 N·s/m | 2.21 N | 3.69 N | −1.40 N | +1.23 N |

Simulated, assumed parameters. The full table is in
[`force_control_results.md`](../software/studies/output/force_control_results.md).

Impedance control's error follows the surface shape: the spring has no way to know the phantom
rose or fell. Its average is also 1.4 N low, mostly from joint friction and the 10% gravity model
error, which the load-cell loops remove.

### 2. Controller gains

![Force error vs gains](../software/studies/output/gain_sweeps.svg)

* **Direct force PI:** the error is low over a wide range. Kp 0.5 to 4 with Ki 15 to 30 /s gives
  0.03 to 0.04 N RMS. From Kp 6 it gets worse (0.15 to 0.5 N). At Kp 20 the loop goes unstable,
  or with Ki 5 overshoots by 18 N at contact. A wide
  stable range is useful on real hardware, where the true contact stiffness isn't known.
* **Impedance:** a softer spring helps a little (less force per mm of surface error), but the best
  setting (400 N/m) still gives 2.1 N RMS. Stiffer springs make it worse: 5 N RMS at 6400 N/m.
* **Admittance:** less damping B means the setpoint follows force errors faster. B = 100 N·s/m was
  best. At B = 50 the approach overshoots, and above about 800 it can't keep up with the surface.

### 3. Where the damping comes from

![Damping placement](../software/studies/output/damping_placement.svg)

The first version of the controllers damped the x motion using velocity from the **output**
encoders, the usual textbook Cartesian PD. Between those encoders and the motors are the belts and
gearboxes. Damping fed back across a spring like that lags behind the motor, and the study showed
it:

* With only output-side damping, the error **grows** with damping, and at Dx = 120 N·s/m the arm
  oscillates sideways at about 20 Hz near the far end of the sweep until the force limit trips. A
  stiffer force gain (Kp 4) or a softer belt hit the same limit at lower damping.
* With damping on each driver's **motor** encoder (collocated with the motor torque), every value
  tried was stable. It also beat the output-side version: 0.04 N RMS against 0.13 N at Dx = 60 with
  the assumed belts. With belts at 0.2x it was 0.13 N against about 0.30 N.

What this means for firmware: send the drivers a velocity target and a `kd` even in force mode, and
keep any output-encoder damping small. moteus already supports this in its position-mode command
(velocity, kd and feedforward torque all at once).

### 4. Belt stiffness

![Force error vs belt stiffness](../software/studies/output/belt_stiffness_sweep.svg)

The x-axis multiplies the assumed belt stiffness (1 = assumed HTD 5M belts, 25 mm and 9 mm wide).
For direct force PI, the error stays flat from 0.5x up and grows below that (0.22 N at 0.2x, 0.31 N
at 0.1x). A more aggressive PI (Kp 3, Ki 30, dashed) holds up better at 0.2x (0.06 N) but still
degrades at 0.1x (0.15 N). Admittance (0.24 N) and impedance (2.2 N) barely change. Their errors
come from somewhere else: admittance from its own bandwidth, impedance from the surface shape.
Because of that, **admittance beats direct force PI if the belts turn out to be 10x softer than
assumed**, which is a reason to keep both in the firmware.

Design takeaway: don't go narrower than the sizing's belt widths, and measure the real stiffness. If
a belt turns out much softer than assumed, a wider belt or shorter span will help more than gain
tuning.

### 5. Backlash

![Force error vs backlash](../software/studies/output/backlash_sweep.svg)

From 0 to 30 arcmin at every gearbox, the error during the slide hardly changes (worst error 0.12 to
0.17 N for direct force PI). Gravity and the 8 N contact force keep every gearbox pushed to one side
of its play, so the dead band is never crossed. That won't hold for moves where a joint's torque
changes sign, such as lifting off, free motion, or pressing sideways. The test stand's backlash
number still matters for position accuracy.

### 6. Load-cell rate and filtering

![Load cell sweeps](../software/studies/output/load_cell_sweeps.svg)

With moderate gains (Kp 1, Ki 15), 80 Hz to 1 kHz sampling makes no difference. With higher gains
(Kp 3, Ki 30), 80 Hz is about 5x worse than 320 Hz. Filter cutoffs from 10 to 160 Hz all work. The
40 Hz default trades a little response for less noise. Takeaway: run the NAU7802 at its 320 SPS
setting, not the 10/80 SPS defaults common on HX711-style boards.

### 7. A small ripple when the probe stops

When the slide ends and the probe holds still, direct force PI shows a steady ripple of about
0.3 to 0.4 N peak to peak at about 6 Hz, with the probe creeping back and forth by under 1 mm. It
doesn't grow. Turning off joint Coulomb friction removes most of the creep, so it looks like
stick-slip between joint friction and the sweep-direction spring. It isn't in the slide numbers
above. Things to try on hardware if it shows up: friction feedforward, or a small dead band on the
x error while holding.

## Limits of this model

* Planar only. The turret and rail are fixed, and out-of-plane forces and turret flex are ignored.
* Links are rigid. Flexing of printed or aluminium links would add more compliance in series.
* The load cell is rigid and is assumed tared at a fixed probe pitch (so the probe's weight is
  removed).
* Rotor gyroscopic coupling and motor electrical dynamics are ignored. moteus current loops are much
  faster than these dynamics.
* The phantom is a single lumped contact with fixed friction. Real gel is viscoelastic and creeps.
* Assumed parameters. See Table 1.

## How to rerun with real numbers

```bash
cd software
pip install -e '.[dev,sim]'
pytest -q tests/test_sim.py                   # model consistency checks
python studies/force_control_study.py         # full study, ~4 min on 4 cores
python studies/force_control_study.py --quick --no-plots --out /tmp/fc   # quick check (what CI runs)
```

Edit `assumed_parameters()` in `software/src/poise/sim/params.py` (or build a `SimParams` from test
data), rerun the study, and update this page. Once the real arm runs the sweep, process the logged
load-cell data with `analysis/matlab/poise_force_tracking.m` and put **measured** results next to these
simulated ones, clearly labelled.

### What the test stand should measure for this model

| Measurement | Sets | Priority |
|---|---|---|
| Belt stiffness (stretch vs. tension, both belts) | `belt_ea_per_mm` | High: the force loop is most sensitive to it |
| Gearbox torsional stiffness | `gearbox_stiffness` | High |
| Joint friction (current at slow constant speed, both directions) | `coulomb_friction`, `viscous_friction` | Medium |
| Backlash | `gearbox_backlash` | Medium for force, high for position |
| Phantom force vs. depth (press with the load cell) | `ContactParams.stiffness`, `exponent` | Medium |
| Load-cell noise at 320 SPS | `load_cell_noise` | Low |
