# Proximal belt drives: shoulder → elbow and elbow → wrist

> **Status: proposed (December 2026).** Every number on this page is **calculated** by
> [`analysis/belts/poise_belt_drives.py`](../analysis/belts/poise_belt_drives.py). The inputs are catalogue data
> (linked under Sources), the torque-sizing **estimates** (built on estimated masses) and the assumptions listed
> in section 1. Nothing has been built or measured. Part prices and stock are from the linked pages on 16 Dec 2026.
> Full generated output: [`analysis/belts/output/belt_drive_results.md`](../analysis/belts/output/belt_drive_results.md).

![Belt drive layout](../analysis/belts/output/belt_layout.svg)

## Summary

| | Belt 1: shoulder → elbow (J2) | Belt 2: elbow → wrist (J3) |
|---|---|---|
| Belt | HTD 5M, **25 mm**, Gates 1000-5M-25 (200 teeth) | HTD 5M, **9 mm**, Gates 800-5M-09 (160 teeth) |
| Pulleys | **30T → 60T** (2:1) | **24T → 48T** (2:1) |
| Pitch Ø | 47.75 → 95.49 mm | 38.20 → 76.39 mm |
| Centre distance (= link length) | **386.3 mm** nominal | **308.9 mm** nominal |
| Small-pulley bearings | 2 × 6804-2RS (20×32×7) on a Ø20 stub | 2 × 6803-2RS (17×26×5) on a Ø17 stub |
| Installed tension per strand | 185 N | 57 N |
| Hub (bearing) load from the belt | 370 N | 114 N |
| Belt stiffness at the joint | 2,365 to 4,453 N m/rad | 681 to 1,283 N m/rad |
| Catalogue rating / peak torque | 2.47 (need 1.5) | 2.14 |
| Tensioner | backside idler, Ø40, ~25 mm slot travel | backside idler, Ø32, ~22 mm slot travel |

What changed from the torque sizing (PR #3): the small pulleys grew from **20T to 30T and 24T** so a bearing pair fits
inside them (a 20T pulley has a 31.8 mm pitch Ø, too small to bore out for any useful bearing), and the joint pulleys grew
with them to keep the **2:1 ratio**, so the joint torques in [torque-sizing.md](torque-sizing.md) still hold. The link
lengths are now set by stock belt lengths: **L1 = 386 mm, L2 = 309 mm** instead of 380 and 300 (reach from J1 is
0.815 m instead of 0.80 m). Those lengths are now in [`model/poise_arm.toml`](../model/poise_arm.toml), and the sizing
re-run on it (with the link masses moved to the new link ends) raises the J1 peak from 28.6 to **29.1 Nm** (+1.8 %), and
the M8325s + 15:1 continuous margin from 1.57 to 1.54, still above 1.5. If you'd rather keep 0.80 m, use a
Gates **950-5M-25** for belt 1 (L1 ≈ 362 mm, reach 0.79 m, J1 peak 27.9 Nm); nothing else on this page changes much.

## 1. Inputs and assumptions

| Input | Value | Basis |
|---|---|---|
| Actuator-output (small pulley) torque, belt 1 | 5.95 Nm cont / 6.32 Nm peak | **Estimate**: read from the torque sizing, re-run on `model/poise_arm.toml` (L1 = 386, L2 = 309 mm) each time the script runs |
| Same, belt 2 | 1.54 / 1.56 Nm | **Estimate**, same run |
| HTD 5M outside Ø = pitch Ø − 1.14 mm | | **Sourced**: Optibelt 305M25, 605M25, 245M9 pages |
| Pulley groove-bottom Ø ≈ OD − 2 × 2.06 mm | | **Approximate** (belt tooth height); the pulley drawing governs |
| Belt cord stiffness | 86,000 lb/in/in for 1 in wide = **15.06 kN per unit strain per mm width** | **Sourced**: Gates Synchronous Belt Data Summary |
| Recommended working tension | 102 lb for 1 in wide = **17.9 N/mm width** | **Sourced**: same Gates summary (below 300 rpm) |
| Slack-side tension | 20 % of the effective pull | **Assumed**, inside Gates's 10 to 30 % range (Timing Belt Theory paper) |
| Belt length tolerance | ±0.5 mm | **Assumed**: check the belt maker's table before machining the idler slot |
| Gearbox stiffness at the gearbox output | 3,000 (J2) and 1,500 (J3) N m/rad | **Assumed** in the force sim; unknown until the test stand |

## 2. Layout and why it's arranged this way

**Belt 1.** The J2 drive actuator (M8325s + 15:1 cycloidal) bolts to the turret on the J1 axis, on the opposite side of
link 1 from the J1 actuator. Its gearbox output bolts to the face of the **30T pulley**, which spins on **two 6804-2RS
bearings on a Ø20 stub axle fixed to link 1's shoulder hub**. The belt runs along link 1 to the **60T pulley, bolted to
link 2** at the elbow.

**Belt 2.** The J3 drive actuator (GL80 + 10:1) bolts to link 1 at the elbow. Its output bolts to the **24T pulley**,
which spins on **two 6803-2RS on a Ø17 stub fixed to link 2's elbow hub**. The belt runs along link 2 to the **48T
pulley, bolted to the wrist output** (load cell side).

**Why the stub is on the link, not on the actuator.** With the small pulley's bearings on the same link that carries the
other pulley, the belt tension is a closed force loop inside that link. Belt 1's 370 N hub load goes into link 1 and the
**elbow joint bearings**, but not into the J2 gearbox's output bearings and not into the J1 bearings. Belt 2's 114 N goes
into link 2 and the **wrist joint bearings**. Size the elbow and wrist joint bearings for these loads on top of the link
loads.

The gearbox output and the pulley are both on the J1 axis but on different bearing sets, so the bolted joint between them
must not fight a small misalignment. Recommended: a **dowel-pin or tang drive** (two or three hardened dowels in
slightly oversize holes, preloaded with a wave washer) instead of a fully bolted, piloted joint. That keeps torsional
stiffness and lets the pulley float radially by a few hundredths of a mm. If you bolt it rigidly, machine both bores in
one setup and check runout.

**Bearings inside the small pulleys.** Bored out to the bearing OD, the 30T pulley keeps **5.2 mm** of steel under the
teeth (root Ø ≈ 42.5 mm vs 32 mm bore) and the 24T keeps **3.5 mm** (32.9 vs 26 mm). Both are above the catalogue
**maximum bore** (20 mm for 305M25, 16 mm for 245M9), which is set by the hub and keyway, not by the tooth ring. So:
machine off the catalogue hub, bore through, and confirm the groove depth on the Optibelt drawing before cutting. The
calculated loads are small, but the wall is the dimension to check first in CAD.

Bearing check (calculated): each 6804 carries about **278 N** at peak (half the hub load × 1.5 for an off-centre belt
plane and misalignment), against C0 = 2.32 kN, a static safety factor of **8.4**. Each 6803 carries about 86 N
(C0/P = 14.9). The pulleys turn slowly relative to the stub, so fatigue life (thousands of millions of revolutions)
isn't a concern.

## 3. Ratios, rating and teeth in mesh

Both belts are 2:1, the ratio the torque sizing used. Belt 1 at 30T and 25 mm wide is rated **15.6 Nm** at the small
pulley (ContiTech HTD table at 100 rpm, from the sizing script) against 6.32 Nm peak: **2.47×**, above the 1.5 service
factor. At 15 mm wide it would be about 8.7 Nm, 1.39×, which fails, so **keep 25 mm**. Belt 2 at 24T and 9 mm: 3.34 Nm
against 1.56 Nm, 2.15×. Teeth in mesh on the small pulleys: 14.4 and 11.5 (Gates: up to 15 teeth share the load, so
there's no derating).

## 4. Tension and tensioner

The joint torque reverses (holding against gravity one way, pressing the other), so either strand can be the slack one.
Installed tension per strand **Ti = Te/2 + 0.2 Te** at peak torque keeps the slack strand at 20 % of the effective pull
whichever way the torque acts:

| | Belt 1 | Belt 2 |
|---|---|---|
| Effective pull at peak, Te = T / r | 265 N | 81 N |
| Installed tension per strand, Ti | **185 N** | **57 N** |
| Tight side at peak | 318 N (71 % of the 447 N recommended working tension) | 98 N (61 % of 161 N) |
| Slack side at peak | 53 N | 16 N |
| Hub load (both pulleys) | 370 N | 114 N |

In a fixed-centre drive the sum of the two strand tensions stays about 2 Ti, so the hub load hardly changes with torque.

**Why an idler.** Both centre distances are joint-to-joint, so they can't slide to take up slack. Each belt gets a
**backside idler** pressing inward on one strand at mid-span, on a slotted (or eccentric) mount that is locked after
tensioning. The centre distance is set 0.5 mm shorter than a stock belt would need so that the shortest belt in tolerance
still slips on with the idler backed off.

| | Belt 1 | Belt 2 |
|---|---|---|
| Belt stretch to reach Ti (at the sim's softer 8 kN/mm) | 0.93 mm | 0.63 mm |
| Idler deflection needed | 16.6 to 21.7 mm | 13.2 to 18.2 mm |
| Slot travel (calc. max + 3 mm) | **25 mm** | **22 mm** |
| Idler load at peak | 71 N | 23 N |
| Idler | Ø40 × 27 mm aluminium sleeve on 2 × 6001-2RS | Ø32 × 11 mm sleeve on 1 × 6000-2RS |

The idler travel is long because a mid-span idler is a weak lever on belt length (extra length ≈ 2 δ² / span). A shorter
alternative is an idler close to one pulley, or an eccentric bushing. Check the idler Ø against Gates's minimum backside
idler diameter for 5M before ordering (not checked here). A backside idler slightly increases wrap on both pulleys.

**Setting the tension.** Ti can be set by measuring strand vibration frequency (Gates's sonic tension method):
f = (1 / 2L) √(T / m), with L the free strand length and m the belt mass per metre. Use the belt maker's m for the
exact belt. Example only, using the Elatech PU catalogue value of 0.12 kg/m for a 25 mm HTD 5M belt (Gates's rubber
belt will differ): 185 N on a 0.386 m strand gives f ≈ 51 Hz. A phone spectrum app is enough. Record the value you set in
the build log.

## 5. Belt stiffness (feeds the force sim)

![Belt stiffness at the joint](../analysis/belts/output/belt_stiffness.svg)

Gates's model ([Timing Belt Theory](https://gates.com/content/dam/documents-library/whitepapers/timing-belt-theory-white-paper.pdf)):
the two strands act in parallel, k = c_sp b (1/L1 + 1/L2), and the rotational stiffness at a pulley is k r². That is
the same formula as `TransmissionParams.belt_joint_stiffness()` in the force sim. The tooth mesh adds a compliance in
series (1/k_total = 1/k_strands + 1/k_mesh) that Gates doesn't publish for HTD, so **the Gates number is an upper
bound** and the sim's 8 kN/mm guess (about half) is a reasonable working value.

| | First sizing belts (20T→40T, 8 kN/mm) | This design, 8 kN/mm | This design, Gates cord 15.06 kN/mm |
|---|---|---|---|
| Elbow, belt only | 1,067 N m/rad | 2,365 | 4,453 |
| Wrist, belt only | 486 | 681 | 1,283 |

The bigger driven pulleys raise the belt stiffness at the elbow by **2.2× at the same EA** (stiffness grows with the pulley
radius squared). The force sim found errors flat above about 0.5× its baseline belts, so this design sits well inside the
flat region even if the mesh compliance halves the stiffness again. The force sim now takes this design's teeth, widths
and link lengths from `model/poise_arm.toml`; its baseline scenario with the first sizing's belts and with this design
(`--sim`, simulated with assumed parameters, not measured):

| Case | Direct force PI, RMS / max error | Impedance | Admittance |
|---|---|---|---|
| First sizing belts | 0.04 / 0.20 N | 2.17 / 3.62 N | 0.24 / 0.39 N |
| This design, 8 kN/mm | 0.04 / 0.20 N | 2.17 / 3.62 N | 0.24 / 0.36 N |
| This design, 15.06 kN/mm | 0.04 / 0.19 N | 2.18 / 3.63 N | 0.24 / 0.35 N |

So the belts are not what limits force tracking in the model; the controller choice is. All three rows use the 386 / 309 mm
link lengths and the moved masses (the max errors went from about 0.12 to 0.20 N for the PI controller with that change,
not with the belts). The sim keeps `belt_ea_per_mm = 8000` until the test stand measures it.

Belt wind-up at the peak joint torque (Gates upper-bound stiffness): **0.16° at the elbow, 0.14° at the wrist**. The
output encoders see it; comparing them with the motor-side angle through the coupling below is how the test stand
measures belt stiffness.

## 6. Joint coupling

Both belt drives ride on the link before them, so moving a proximal joint turns the distal pulleys. With k = driver
teeth / driven teeth (k2 = 30/60 = 0.5, k3 = 24/48 = 0.5), α the gearbox-output angles and q the joint angles
(`software/src/poise/coupling.py`, unchanged):

```
q_elbow = k2 (α2 − q_shoulder)                 α2 = q_shoulder + q_elbow / k2
q_wrist = k3 (α3 − q_elbow)                    α3 = q_elbow    + q_wrist / k3
```

The right-hand column is what the firmware commands. Worked examples (calculated by the script through `BeltCoupling`):

- Shoulder actuator +10° with the other actuators held: elbow **−5.0°**, wrist **+2.5°**. To hold the elbow still while
  the shoulder moves, the J2 drive must turn by the same angle as the shoulder (α2 += Δq_shoulder). The wrist then
  needs nothing extra, because it couples to the elbow, not the shoulder.
- Torques go the other way, τ_actuator = Mᵀ τ_joint. Holding 12.6 Nm at the elbow and 3.1 Nm at the wrist takes
  +5.52 Nm at the J2 drive (12.6 × 0.5 − 3.1 × 0.25), +1.56 Nm at the J3 drive, and **−5.52 Nm at the J1 actuator**: the
  shoulder reacts the elbow drive's belt torque. The torque sizing already includes this.

## 7. CAD parameters

[`analysis/belts/output/cad_parameters.csv`](../analysis/belts/output/cad_parameters.csv) lists them as
Name, Unit, Expression, Comment. Tooth counts drive the diameters through expressions (`b1_pd_drive =
b1_z_drive * htd_pitch / PI`), so changing a tooth count updates the sketches. Centre distances are plain
values from the script because the CAD can't solve the belt-length equation: if you change a tooth count or a belt,
re-run the script. [`cad/solidworks/make_equations.py`](../cad/solidworks/make_equations.py) turns this file into the
SolidWorks global-variable file `cad/solidworks/equations/belts.txt` that the link parts link to
([cad-plan.md §3](cad-plan.md#3-parameters-csv-to-solidworks-global-variables)).

| Name | Expression | Comment |
|---|---|---|
| htd_pitch | 5 mm | HTD 5M pitch |
| b1_z_drive / b1_z_driven | 30 / 60 | belt 1 teeth |
| b1_width | 25 mm | |
| b1_center | 386.26 mm | link 1 length (J1 to J2 axis) |
| b1_stub_dia, b1_brg_od, b1_brg_w | 20, 32, 7 mm | 6804-2RS × 2 |
| b1_idler_od, b1_idler_travel | 40, 25 mm | |
| b2_z_drive / b2_z_driven | 24 / 48 | belt 2 teeth |
| b2_width | 9 mm | |
| b2_center | 308.91 mm | link 2 length (J2 to J3 axis) |
| b2_stub_dia, b2_brg_od, b2_brg_w | 17, 26, 5 mm | 6803-2RS × 2 |
| b2_idler_od, b2_idler_travel | 32, 22 mm | |

## 8. Parts

| Item | Part | Source | Price (16 Dec 2026) | Notes |
|---|---|---|---|---|
| Belt 1 | Gates PowerGrip HTD **1000-5M-25** | [Motion](https://www.motion.com/products/sku/00742621) | $98.19 (quote request) | Alt: [Optibelt 1000 5M 25 at RS](https://uk.rs-online.com/web/p/timing-belts/0176511). Zoro lists the Gates part as discontinued. 950-5M-25 is [$66.89 at Zoro](https://www.zoro.com/gates-timing-belt-950-5m-25-curvilinear-950-5m-25/i/G916212204/) if you pick the 0.79 m option |
| Belt 2 | Gates **800-5M-09** | [Zoro](https://www.zoro.com/gates-timing-belt-800-5m-09-curvilinear-800-5m-09/i/G716212107) | $21.59 | Alt: [Optibelt 800 5M 9 at RS](https://uk.rs-online.com/web/p/timing-belts/2042946) |
| Belt 1 small pulley | Optibelt **305M25**, 30T, steel, pilot bore, flanged | [RS 236-5610](https://uk.rs-online.com/web/p/belt-pulleys/2365610) | £10.48 | Bore out for bearings (section 2). Steel is fine at the shoulder |
| Belt 1 joint pulley | Optibelt **605M25**, 60T, aluminium, pilot bore | [RS 236-5743](https://uk.rs-online.com/web/p/belt-pulleys/2365743) | £37.05 | No flange listed: put the flange on the small pulley (which has one) or add a flange plate |
| Belt 2 small pulley | Optibelt **245M9**, 24T, steel, flanged | [RS 236-5529](https://uk.rs-online.com/web/p/belt-pulleys/2365529) | £5.57 | Bore out for bearings |
| Belt 2 joint pulley | Optibelt **485M9**, 48T, aluminium | [RS 236-5726](https://uk.rs-online.com/web/p/belt-pulleys/2365726) | £17.05 | |
| Belt 1 pulley bearings | SKF **61804-2RS1** (6804-2RS), ×2 | [RS](https://uk.rs-online.com/web/p/ball-bearings/2850582) | £19.63 each | C 4.03 kN, C0 2.32 kN. Generic 6804-2RS 10-packs are already in the BOM (BRG-8) |
| Belt 2 pulley bearings | SKF **61803-2RS1** (6803-2RS), ×2 | [RS](https://uk.rs-online.com/web/p/ball-bearings/2850560) | £17.44 each | C 2.03 kN, C0 1.27 kN |
| Idlers | 6001-2RS ×2 (belt 1), 6000-2RS ×1 (belt 2), machined sleeves | any | not priced | Loads are under 100 N |

**Watch out for profile mix-ups at RS.** Several Optibelt aluminium 25 mm pulleys there are **T5 or AT5**, not HTD
(for example 30-236T5 and 30-236AT5, both "30 tooth, 25 mm, 5 mm pitch"). The parts above are the HTD 5M ones (part
numbers ending 5M25 / 5M9). I didn't find a 30T **aluminium** HTD 5M 25 mm pulley in stock, hence the steel 305M25.

**US sourcing.** RS UK is the one place I found all four pulleys in HTD 5M. US options I could verify: B&B
Manufacturing sells 25 mm HTD 5M pulleys only in steel/iron (32T and up, [catalogue page](https://zoro.com/static/cms/enhanced_pdf/B&B%20Manufacturing_QD112xx5Mxx25xxfilexx20211130xx1xx59e1cd.pdf));
a cast-iron QD60 at the elbow would be far heavier than the aluminium one. B&B does sell **aluminium 9 mm** HTD 5M
pulleys (for example [30-5M09-6FA3, $20.35](https://bbman.com/catalog/product/30-5M09-6FA3)), so belt 2 can be sourced in
the US if the 24T/48T sizes exist there (not checked).

**Mass note.** A solid 60T aluminium pulley (94.35 mm OD × 27 mm) is about **0.51 kg** (calculated upper bound, before
pocketing), and a solid 48T × 11 mm about 0.13 kg. The torque sizing assumed 0.30 kg for *everything* at the elbow
(pulleys, bearings, encoder). Pocket the 60T pulley between the hub and the tooth ring, and replace the estimate with the
CAD mass once modelled.

## 9. What to do next

1. Decide L1/L2: 1000 + 800 mm belts (reach 0.815 m, recommended, now the baseline in `model/poise_arm.toml`) or 950 + 800 (0.79 m). To switch, change `link1` and `belt_teeth` there, the belt part numbers here, and re-run the scripts listed in [design-summary.md](design-summary.md).
2. Model both drives in SolidWorks from the parameter table. Check the bore-out wall on the real Optibelt drawings.
3. Size the elbow and wrist joint bearings including the belt hub loads above.
4. On the test stand: set Ti by strand frequency, then measure joint stiffness (output encoder vs motor angle through the
   coupling) and compare with the 681 to 4,453 N m/rad range above. Put the measured value into `belt_ea_per_mm`.

## Sources

- Gates, *Synchronous Belt Data Summary* (17611-T): tensile modulus and recommended working tension for 5M PowerGrip HTD.
  [PDF hosted by MIT CBA](https://fab.cba.mit.edu/classes/865.21/topics/mechanical_design/reference/BeltTensileProperties.pdf)
- Gates Mectrol, [*Timing Belt Theory* white paper](https://gates.com/content/dam/documents-library/whitepapers/timing-belt-theory-white-paper.pdf):
  slack-side tension 10–30 % of Te, strand + mesh stiffness model, up to 15 teeth share load.
- Elatech HTD 5M catalogue (PU steel-cord belts, for comparison and belt mass): [PDF at Tyma](https://www.tyma.eu/pdf/elatech-htd-5m-timing-belts.pdf)
- Belt rating: ContiTech HTD table, as used in [torque-sizing.md](torque-sizing.md).
- Pulley, belt and bearing pages: linked in section 8.
