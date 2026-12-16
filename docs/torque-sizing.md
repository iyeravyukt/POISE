# Joint torque sizing, motor selection and belt checks

> **Status: proposed (December 2026).** Every torque, force and safety factor on this page is **calculated** by
> [`analysis/sizing/poise_sizing.py`](../analysis/sizing/poise_sizing.py) from **estimated** masses and
> dimensions. Nothing has been built or measured. Motor and belt figures are taken from the seller and
> catalogue pages linked at the bottom; where a number is derived (for example Kt × current) it says so.
> Re-run the script whenever a mass or length changes, and replace the estimates with Fusion mass
> properties as soon as the CAD exists.
>
> **Inputs now come from [`model/poise_arm.toml`](../model/poise_arm.toml)** (geometry, masses, belt teeth, pose
> range), the same file the URDF, the force-control sim, the belt and the rail scripts read. Numbers below are from
> the December 16 re-run with the belt-drive link lengths (386 / 309 mm), the 30T and 24T small pulleys and the 4.2 kg
> carriage from the rail design. See [design-summary.md](design-summary.md) for the current baseline.

Full generated output: [`analysis/sizing/output/sizing_results.md`](../analysis/sizing/output/sizing_results.md)
(with [`actuator_torques.csv`](../analysis/sizing/output/actuator_torques.csv) and
[`params_used.json`](../analysis/sizing/output/params_used.json)).

![Gravity holding torque vs link 1 angle](../analysis/sizing/output/gravity_torque_vs_pose.svg)

---

## 1. Assumptions (all estimates, all adjustable)

| Item | Value | Notes |
|---|---|---|
| Link 1, shoulder to elbow (L1) | 0.386 m | set by the stock 1000-5M-25 belt ([belt-drives.md](belt-drives.md)) |
| Link 2, elbow to wrist (L2) | 0.309 m | set by the stock 800-5M-09 belt |
| Wrist axis to tool tip | 0.12 m | load cell + holder + wand |
| Total reach from J1 | 0.815 m | plus 0.05 m offset from the J0 axis to the J1 axis |
| Tool (load cell, holder, wand, cable) | 1.0 kg | CoM 0.07 m past the wrist axis |
| Link 1 structure + belt 1 | 0.50 kg | CoM at mid-link, treated as a slender rod |
| J3 drive actuator at the elbow (on link 1) | 0.70 kg | motor + cycloidal + housing |
| Elbow pulleys, bearings, J2 output encoder | 0.30 kg | at the elbow |
| Link 2 structure + belt 2 | 0.35 kg | CoM at mid-link |
| Wrist pulley, bearings, J3 output encoder | 0.20 kg | at the wrist |
| J1 actuator, J2 drive actuator, turret | 0.9 + 0.9 + 0.8 kg | on the turret, near the J0 axis |
| Carriage plate, J0 shelf, J0 actuator, 4 rail blocks | 1.5 + 0.6 + 0.9 + 1.2 = 4.2 kg | rail sizing only; from [rail-and-carriage.md](rail-and-carriage.md) (was 2.5 kg in the first run) |
| Belt ratios (driven / driver teeth) | 2:1 on both belts | 30T → 60T (belt 1), 24T → 48T (belt 2), from [belt-drives.md](belt-drives.md); the first run used 20T → 40T |
| Maximum tip contact force | 20 N | design assumption; check against your literature review of scanning forces |
| Joint acceleration | 5 rad/s² | all joints; gentle, suited to contact with a person |
| Joint speed | 1.5 rad/s (J0, J1, J2), 2 rad/s (J3) | about 86°/s and 115°/s |
| Cycloidal efficiency | 80 % | estimate; measure it on the test stand |
| Bus voltage | 24 V | one supply for every joint |
| Safety factor on motor torque | 1.5 | |
| Belt service factor | 1.5 | on top of the catalogue rating |
| Pose range | J1 −90°…90°, elbow ±150°, wrist ±120° | swept in 5° steps (about 110k poses) |

## 2. Method

- **Planar arm, exact belt kinematics.** The J2 drive sits on the turret and turns its pulley around the J1 shaft. The J3
  drive sits on link 1 at the elbow and turns its pulley around the J2 shaft. In those actuator coordinates the elbow angle
  is `q2 = (a2 − θ1) / r1` and the wrist angle is `q3 = (a3 − q2) / r2`. Torques come from virtual work
  (gravity: `τ = ∂V/∂a`; tip force: `τ = Jᵀ F`), with derivatives taken numerically. Unit tests check the result against
  hand calculations for simple cases ([`test_poise_sizing.py`](../analysis/sizing/test_poise_sizing.py)).
- **A useful side effect of proximal actuation.** Because the J2 motor is fixed to the turret, it holds link 2's moment
  about the elbow (divided by the belt ratio), and the J1 motor no longer has to. With these masses, the J1 gravity load is
  13.2 Nm instead of about 15.5 Nm for a conventional elbow motor. In the same way the J3 drive takes part of the elbow load.
- **Continuous requirement** = the worst pose of |gravity| + 20 N at the tip in the worst direction for that joint. This
  is conservative: it covers pushing up or sideways at full reach (sanding, inspection). Pressing straight down while
  scanning needs much less, and the table lists that case too.
- **Peak requirement** = continuous + arm inertia × acceleration at that pose + motor rotor inertia × ratio² ×
  acceleration (rotor inertia estimated at 1×10⁻⁴ kg·m²).
- **J0** has no gravity torque (vertical axis), so it is sized by the sideways tip force at full reach plus inertia. Its
  bearing still has to carry the overturning moment.
- **Rail**: friction + contact force + mass × acceleration, through a 20T HTD 5M pulley.

## 3. Required torques (calculated)

Torque at the **actuator output** (the cycloidal output). For belt-driven joints the joint itself sees that torque × the belt ratio.

| Actuator | Gravity max | Tip force only | Continuous | Peak | Torque at the joint | Pressing straight down |
|---|---|---|---|---|---|---|
| J0 turret | 0 | 17.3 | 17.3 | 23.0 | 23.0 | n/a |
| J1 shoulder | 13.2 | 12.6 | 25.8 | 29.1 | 29.1 | 5.1 |
| J2 elbow drive (at shoulder) | 2.3 | 3.7 | 6.0 | 6.3 | 12.6 | 1.4 |
| J3 wrist drive (at elbow) | 0.34 | 1.2 | 1.5 | 1.6 | 3.1 | 0.9 |

All in Nm. J0 overturning moment with the arm horizontal: **17.0 Nm** (for bearing selection).
Rail: 9.9 kg moving, 21.0 N continuous, 30.8 N peak, which is **0.49 Nm peak at 150 rpm** on a 20T HTD 5M pulley (the rail's own pulley, not an arm belt).

What moves these numbers most (see the sensitivity table in the generated output): every 10 N of tip force adds about
6.3 Nm at J1, and every extra 0.5 kg of tool adds about 2.9 Nm. The tool mass and the force target are the two numbers to
pin down first.

## 4. Motor and cycloidal ratio options

The script tries ratios 10, 12, 15, 18, 20, 25, 30, 35 and 40:1 (a single-stage cycloidal with N lobes and N+1 pins gives
N:1) and reports the **lowest** ratio that meets continuous, peak and speed with SF 1.5. Lower ratios backdrive more
easily, which matters for force control and for using motor current as a torque estimate.

| Motor | Rated / peak torque (Nm) | Mass | Price | J0 turret | J1 shoulder | J2 elbow drive | J3 wrist drive |
|---|---|---|---|---|---|---|---|
| ODrive M8325s 100KV | 3.32 / 6.64 (calc. Kt×I) | 840 g | $149 | 10:1 | **15:1** | 10:1 | 10:1 |
| ODrive D6374 150KV | 2.76 / 4.96 (ODrive docs) | not listed | $119 | 12:1 | 18:1 | 10:1 | 10:1 |
| ODrive D5065 270KV | 1.40 / 2.64 (calc. Kt×I) | not listed | $89 | 25:1 | 35:1 | 10:1 | 10:1 |
| mjbots mj5208 330KV | not published / 1.7 | 193 g | $74 | 30:1 | 35:1 | 10:1 | 10:1 |
| CubeMars GL80 KV30 | 1.0 / 2.9 | 315 g | $227.90 | 35:1 | none | 12:1 | **10:1** |
| CubeMars GL60 KV25 | 0.6 / 1.75 | 230 g | $108.99 | none | none | none | none (speed at 24 V) |

"Calc. Kt×I" = torque constant from the ODrive docs × the rated current. It ignores magnetic saturation, so the real peak
is lower; treat those rows as optimistic until measured. Prices and stock are from the linked pages on 15 Dec 2026, and
**several ODrive items show as sold out** there.

### Proposed selection

| Joint | Motor | Cycloidal ratio | Calculated margin (cont / peak) | Why |
|---|---|---|---|---|
| J0 turret | ODrive M8325s | 15:1 | 2.3 / 3.4 | Same actuator as J1: one gearbox design, one driver type, shared spares |
| J1 shoulder | ODrive M8325s | 15:1 | 1.54 / 2.7 | Lowest ratio that passes; the hardest joint, so build this one first on the test stand |
| J2 elbow drive | ODrive M8325s | 15:1 | 6.7 / 12.2 | Sits on the turret, so its mass costs little; a third identical actuator |
| J3 wrist drive | CubeMars GL80 KV30 | 10:1 | 5.2 / 14 | Light (it rides at the elbow) and has a 30 mm hollow shaft for routing cables |
| Rail | NEMA 23 closed-loop stepper (CL57T kit, [rail-and-carriage.md](rail-and-carriage.md)) | none (direct on a 20T pulley) | n/a | 0.49 Nm peak against 3.0 Nm holding |

That gives **one 15:1 cycloidal design for three joints** (J0, J1, J2) and one smaller 10:1 design for the wrist. The
J1 actuator is the one to prototype first: it has the highest torque and validates the design for J0 and J2.

**Fallback if the M8325s stays out of stock:** the D6374 at 18:1 covers J0, J1 and J2 (it is also listed as sold out). The D5065 needs 35:1 at J1, which hurts backdrivability. Check stock before the January order.

**Motor drivers.** The draft BOM (PR #2) picks the mjbots moteus-n1 for the joints. These checks use its published limits:
- [moteus-n1](https://mjbots.github.io/moteus/reference/hardware): 10–54 V, 100 A peak, 9 A continuous without cooling or
  26 A with it. For the M8325s at J1, the calculated continuous motor current in the conservative case is about 25.9 A
  (25.8 Nm ÷ 15 ÷ 0.8 = 2.15 Nm at the motor, ÷ 0.083 Nm/A), so **J1 needs the heatsink or fan, and even then it sits at
  the cooled 26 A limit** in the conservative case (20 N in the worst direction at full reach). If that case matters, use
  the moteus-x1 at J1 or lower the force target. Holding the arm out horizontally against gravity alone (13.2 Nm at the
  joint) is about 13 A, still above the uncooled 9 A. Pressing straight down while scanning (5.1 Nm) is about 5 A, within it.
- [ODrive S1](https://shop.odriverobotics.com/products/odrive-s1): 12–48 V, 40 A continuous with the heat spreader, $149.
  It would cover J1 without extra cooling, but it was sold out on 15 Dec 2026.
- For the GL80 at the wrist, the calculated peak need at the motor is about 0.3 Nm including the safety factor, so a
  small driver is enough: moteus-c1 (20 A peak) or [ODrive Micro](https://shop.odriverobotics.com/products/odrive-micro)
  (3.5 A continuous / 7 A peak, $89, sold out on 15 Dec 2026).

**Data issue to resolve:** the GL80 listing gives Kt = 0.17 Nm/A, but KV 30 would imply roughly 0.28–0.32 Nm/A.
Confirm with CubeMars's datasheet before sizing its driver current.

## 5. HTD 5M belt check

> **Superseded in detail by [belt-drives.md](belt-drives.md):** the small pulleys are now 30T (belt 1) and 24T (belt 2) so bearings fit inside them, still 2:1, with real part numbers, tensions, bearing loads and stiffness.

The gearbox sits before the pulley, so the **driver pulley carries the full actuator output torque**. The rating is the
ContiTech CONTI SYNCHROBELT HTD 5M power table at 100 rpm, converted to torque, with a 1.5 service factor. 14.4 (belt 1)
and 11.5 (belt 2) teeth are in mesh, so no teeth-in-mesh derating applies (6 or more teeth).

| Belt | Driver torque at peak | 9 mm | 15 mm | 25 mm | Effective pull |
|---|---|---|---|---|---|
| Belt 1, shoulder to elbow (30T → 60T) | 6.32 Nm | 4.63 Nm ✗ | 8.73 Nm ✗ | 15.59 Nm ✓ | 265 N |
| Belt 2, elbow to wrist (24T → 48T) | 1.56 Nm | 3.34 Nm ✓ | 6.38 Nm ✓ | 11.36 Nm ✓ | 81 N |

(✓ = rating ≥ 1.5 × driver torque.)

**Selected:** belt 1 **25 mm wide**, belt 2 **9 mm wide**. The first run of this script used 20T → 40T; the belt-drive
design moved to 30T and 24T small pulleys so a bearing pair fits inside them (a 20T pulley is only 31.8 mm pitch Ø).
To get belt 1 down to 15 mm it would need a 36T → 72T pair (115 mm elbow pulley). The full ratio × teeth table is in the
generated output. If the force target drops to 10 N, re-run: belt 1 may fit at 15 mm.

Other belt notes:
- Belt tension, bearings and stiffness: [belt-drives.md](belt-drives.md). The small pulleys spin on stubs fixed to the
  link that carries the belt, so belt tension does not load the gearbox output bearings.
- Joint coupling: with r1 = 2, moving J1 by Δ changes the elbow angle by −Δ/2 unless the J2 drive compensates. The kinematics in `software/` must include this.

## 6. What to do next

1. Model the arm in Fusion and replace the masses above with Fusion's mass properties (`--params` JSON file). Re-run.
2. Decide the real contact force target (it drives J0, J1 and belt 1 more than anything else).
3. Check stock for the M8325s before the January order, and fold this selection into the BOM (motors are still TBD there).
4. Design the 15:1 cycloidal around the M8325s (15 lobes, 16 pins) and run the disc FEA at the 29.1 Nm peak with a margin
   (done as Rev B in [disc-material-trade-study.md](disc-material-trade-study.md) and [fea-plan.md](fea-plan.md)).
5. On the test stand, measure gearbox efficiency, backlash, stiffness and torque vs current, and put the measured
   efficiency back into the script in place of the 80 % estimate.

## Sources

- ODrive motor data (Kt, current ratings, D6374 torque with S1): [ODrive Motors docs](https://docs.odriverobotics.com/v/latest/hardware/odrive-motors.html)
- [ODrive M8325s](https://shop.odriverobotics.com/products/m8325s) (price, 840 g, 92 mm)
- [ODrive D6374 150KV](https://shop.odriverobotics.com/products/odrive-custom-motor-d6374-150kv)
- [ODrive D5065 270KV](https://shop.odriverobotics.com/products/odrive-custom-motor-d5065)
- [ODrive controller comparison](https://docs.odriverobotics.com/v/latest/hardware/odrive-comparison.html), [ODrive S1](https://shop.odriverobotics.com/products/odrive-s1), [ODrive Micro](https://shop.odriverobotics.com/products/odrive-micro)
- [CubeMars GL60 KV25](https://www.cubemars.com/product/gl60-kv25-gimbal-motor.html)
- [CubeMars GL80 KV30 at RobotShop](https://robotshop.com/products/cubemars-cubemars-gl80-kv30-outrunning-gimbal-motor-gimbal-system-drone-pods-autonomous-driving-navigation)
- [mjbots mj5208 (price-tracker listing)](https://reach.dog/shop/mjbots-robotic-systems/products/mj5208) and [moteus hardware reference](https://mjbots.github.io/moteus/reference/hardware)
- HTD 5M ratings and allowable pull: [ContiTech CONTI SYNCHROBELT HTD catalogue (RS Components PDF)](https://docs.rs-online.com/6f9c/0900766b803c5d9d.pdf)
