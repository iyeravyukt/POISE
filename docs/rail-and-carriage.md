# Wall rail and carriage

> **Status: proposed (December 2026).** Every load, life, safety factor and stiffness on this page is
> **calculated** by [`analysis/rail/poise_rail.py`](../analysis/rail/poise_rail.py) from **estimated** masses and
> dimensions (the arm masses are the same estimates as [`torque-sizing.md`](torque-sizing.md)). Catalogue ratings and
> prices are **sourced** and linked in [Sources](#sources). Nothing has been built or measured. Re-run the script when
> the CAD masses exist.

Full generated output: [`analysis/rail/output/rail_results.md`](../analysis/rail/output/rail_results.md).

![Concept layout of the rail, carriage and wall mounting](../analysis/rail/output/rail_layout.svg)

## Summary

| Decision | Proposal | Why |
|---|---|---|
| Guide | 2 × **HGR20** rails, 4 × **HGH20CA** blocks, rails 180 mm apart, blocks 200 mm apart ([VXB 1000 mm kit, $118.87](https://vxb.com/products/heavy-duty-hgr20-1000mm-linear-guide-rail-kit-with)) | Strength is not the issue: even derated 50 %, the worst block has a static safety factor of about 84. Two rails far apart give the carriage a stiff base for force control. Already in the BOM (RAIL-1) |
| Length | **1000 mm** rails, about **0.64 m** of carriage travel | Fits a 0.6 m phantom sweep, spans three 16 in studs, matches the kit. 1500 mm is the upgrade |
| Drive | **HTD 5M, 15 mm, steel-cord belt** with a 20T pulley on the closed-loop NEMA 23 already in the BOM (MOT-4) | 6× torque margin, 4,000 steps/s at top speed, no speed limit from length. A ball screw would cap speed at about 0.13 m/s on 1 m |
| Wall mount | Each rail on its own **2080 extrusion**, lag-screwed through to the studs, 2 screws per stud per extrusion | Worst design tension about 140 N per screw against about 2,000 N working capacity (calculated). **Wall type still unknown: see below** |
| End of travel | Limit switch (to the Teensy) → overtravel switch (e-stop loop) → rubber bumper, at each end | Three independent layers. Bumpers must absorb about 0.31 J |
| Homing | Two-pass homing on the low-end switch, then move 10 mm off it | Implemented in `firmware/lib/poise_core/src/rail.*` with host tests |

### Needs Avyukt

**Where will the rail go, and what is the wall?** The loads are small, but a rail on drywall alone, or on a
wall you can't drill (dorm or rented room), doesn't work. Options, best first:

1. **Wood studs** (most US houses): lag-screw into studs as below. Find studs with a stud finder and confirm with a small pilot hole.
2. **Concrete or block wall**: 3/8 in Titen HD screw anchors (or similar). Check which kind of block, because hollow block needs different anchors.
3. **Can't drill**: mount the two 2080 extrusions on a freestanding frame (an A-frame of 2080/4040 extrusion bolted to a heavy bench). The same carriage and rail work unchanged. The frame then has to resist the 50 Nm class moments below without tipping; size it when the location is known.

**My assumption until you answer:** wood studs at 16 in centres, 1/2 in drywall. Everything below is designed for that.

---

## 1. Assumptions (estimates unless marked)

| Item | Value | Notes |
|---|---|---|
| Arm masses, reach, tip force, rail speed and acceleration | as in [`torque-sizing.md`](torque-sizing.md) | 20 N tip force in any direction, 0.25 m/s, 1 m/s² |
| Carriage plate | 1.5 kg, 6 mm 6061 | about 300 × 300 mm |
| J0 shelf and gussets | 0.6 kg | shelf 120 mm below the block centre |
| J0 actuator | 0.9 kg | on the shelf |
| Guide blocks | 4 × 0.3 kg | **sourced** (HIWIN HGH20CA data) |
| J0 axis | 160 mm out from the block face | room for the J0 actuator and turret |
| J1 axis | 60 mm above the block-pattern centre | |
| Rail spacing / block spacing | 180 mm / 200 mm | |
| Wall assembly (extrusions, rails, motor, belt, switches) | 11.5 kg | |
| Guide friction coefficient | 0.01 | |

**This raised the moving mass from 8.2 kg (first torque sizing) to 9.85 kg**, because the carriage estimate here is 4.2 kg
instead of 2.5 kg. The carriage masses now live in [`model/poise_arm.toml`](../model/poise_arm.toml), so the torque
sizing uses the same 9.85 kg, and the J0 axis (160 mm out) and J1 height (60 mm above the block centre) there match
this page. The rail motor still has a 6× margin, so nothing else changes.

## 2. Guide choice and moment loads

The arm hangs off the carriage, so the blocks see mostly **moments**, not forces. The script builds the force and
moment at the centre of the four blocks for **31,941 arm poses × 81 load cases** (tip force in 26 directions or none,
rail acceleration −1, 0, +1 m/s²). It splits each onto the four blocks assuming a rigid carriage and equal block
stiffness (the usual catalogue method for 2 rails, 4 blocks), and takes the equivalent load as
`P = |radial| + |lateral|` (X = Y = 1 for 4-way equal-load blocks, per [THK's equivalent load table](https://www.thk.com/eu/en/products/lm_guide/selection/0004/)).

Worst case (calculated): arm straight out at 30° yaw, pushing 20 N diagonally, while the rail accelerates. Moment at the
blocks: **38.7 Nm** about the rail axis, 19.2 Nm and 15.2 Nm about the other two.

| Guide | C (N) | C0 (N) | Worst block P (N) | Static SF C0/P | Life at worst load |
|---|---:|---:|---:|---:|---:|
| HIWIN HGH20CA, genuine | 27,100 | 36,680 | 218 | 168 | about 3 × 10⁷ km |
| Unbranded HGH20CA (the kit), derated to 50 % | 13,550 | 18,340 | 218 | 84 | about 4 × 10⁶ km |
| HIWIN MGN15H | 6,370 | 9,110 | 218 | 42 | about 4 × 10⁵ km |

Ratings are sourced ([HGH20CA](https://www.lily-bearing.com/products/hgh20ca1r820zac/),
[MGN15H](https://damencnc.com/userdata/file/3455-3_HIWIN_MGN_and_MGW_Product_Catalog_2023.pdf)); the 50 % derating of
unbranded blocks is my assumption, since the kit seller publishes no ratings. Life uses load factor 1.5 and HIWIN's
50 km rated distance.

![Worst block load vs J0 yaw](../analysis/rail/output/block_load_vs_yaw.svg)

**What this means:** any of these guides is far stronger than needed. The real reasons to pick HGR20 are **stiffness**
(the rails are 180 mm apart, so a moment turns into small forces on stiff blocks), tolerance to imperfect mounting, the
cheap kit, and that it is already in the BOM. MGN15 would also pass if you want a lighter rail. V-slot wheels are not
recommended here: their moment stiffness and play would show up directly as tip error during force control.

How to buy: the VXB kit's blocks are unbranded. That is fine for strength. Before mounting, slide each block along its
rail by hand: it should run smoothly with no rough spots or play you can feel. A genuine HIWIN set costs more; only worth
it if the kit blocks feel loose.

## 3. Rail length

| Rails | Carriage travel (calculated) | Anchors (16 in studs) | Notes |
|---:|---:|---:|---|
| 600 mm | 0.24 m | 8 | Cut-down rails. Too short to move the arm along a phantom |
| **1000 mm** | **0.64 m** | **12** | VXB kit ([$118.87](https://vxb.com/products/heavy-duty-hgr20-1000mm-linear-guide-rail-kit-with)). Recommended |
| 1500 mm | 1.14 m | 16 | VEVOR kit with 2 × HGR20 1500 mm and a 1605 ball screw ([$141.54 at Home Depot](https://homedepot.com/p/VEVOR-Linear-Guide-Rail-2-Piece-HGR20-1500mm-Linear-Slide-Rail-with-1-Piece-RM1605-1500mm-Ballscrew-with-BF12-BK12-Kit-ZXDGTZHGR20-15001V0-1021/333366087)); check whether it includes blocks |

Travel = rail length − 300 mm carriage − 2 × 30 mm for switches and bumpers.

## 4. Drive: belt, not ball screw

| | HTD 5M belt (recommended) | SFU1605 ball screw | Rack and pinion |
|---|---|---|---|
| Speed limit on 1 m | none in this range | **0.13 m/s** (calculated critical speed × 0.8) | none |
| Stiffness along the rail | about 0.42 N/µm with the motor (below) | stiffer | depends on backlash |
| Backlash | none with a tensioned belt | nut play unless preloaded | gear backlash |
| Parts | belt, 2 pulleys, idler, 2 clamps (RAIL-2) | [VXB 1000 mm kit, $117.87](https://vxb.com/products/sfu1605-1000mm-ball-screw-bk-bf12-kit) | rack + pinion |
| Verdict | **Use** | Only if travel stays under about 0.6 m | Only for travel over 1.5 m |

Belt drive numbers (calculated): 30.8 N peak force, **0.49 Nm** peak on a 20T pulley, against 3.0 Nm holding torque for
the [23HS45-4204D-E1000](https://www.omc-stepperonline.com/ts-series-3-0-nm-424-92oz-in-1-axis-closed-loop-stepper-cnc-kit-nema-23-motor-driver-w-2m-cable-1-cl57t-s30a)
(6× margin; holding torque falls with speed, but 150 rpm is low for a NEMA 23). At 1600 steps/rev the belt moves
62.5 µm per step and needs 4,000 steps/s at 0.25 m/s.

Parts: 20T HTD 5M 15 mm pulley with an 8 mm bore to match the motor's 8 mm shaft (example:
[Powerhouse 20-5M15M6A8, $15.34](https://texasbelting.com/products/bb-20-5m15m6a8)), the same as an idler at the other
end on a slotted tensioning mount, and an open-length belt clamped to the carriage at both ends. Prefer a
**steel-cord** belt.

**Stiffness along the rail (estimate).** Gates lists a specific stiffness of 585 kN for a 25 mm steel-cord HTD5V belt
([data sheet](https://gates.com/content/dam/documents-library/data-sheets/htd5v-data-sheet.pdf)); scaled to 15 mm, two
spans in parallel at mid travel give about 1.4 N/µm. The stepper's own holding stiffness, from the standard small-angle
model `k = 50 × T_hold / r²`, is about 0.59 N/µm at the carriage. In series: **about 0.42 N/µm, or roughly 50 µm**
under the full 20 N along the rail. The closed-loop driver stiffens this at low frequency. Rubber/fibreglass belts are
softer. **Measure it**: it is a good rail-vs-joint compliance data point for the portfolio. The CL57T may reduce idle
current when standing still, which lowers holding stiffness; check its settings.

## 5. Carriage and J0 shelf

- **Carriage plate:** 6 mm 6061, about 300 × 300 mm, four HGH20CA blocks on a 200 × 180 mm pattern (M5 per the block).
- **Shelf for J0:** an L-bracket below the blocks, about 230 mm deep, with two triangular gussets. The J0 actuator bolts
  on top so the J0 axis is 160 mm out from the block face. Put the J1 axis about 60 mm above the block centre; that
  keeps the arm's lever on the blocks short.
- **Belt clamps** at each end of the plate, at the height of the belt, between the two rails.
- **Cable carrier** (drag chain) from the carriage to the fixed end, for the moteus CAN/power cables and the load cell
  cable. Size it once the cable bundle is known. Keep the CAN pair twisted.
- **Switch trip dogs:** a small tab on the carriage that presses the roller levers at each end.
- In SolidWorks Simulation, check the J0 shelf deflection under the worst moment (39 Nm, calculated): it is a cantilever and will be the
  softest part of the carriage.

## 6. Wall mounting and anchor loads

Each rail bolts to its own **2080 extrusion** (T-nuts), and each extrusion is lag-screwed through to every stud it
crosses, **two screws per stud, 30 mm above and below the rail**. Shim the extrusions so the two rails are flat and
parallel: slide the bare carriage by hand through full travel and it must not bind anywhere.

The script moves the carriage wrench to the wall, adds the 11.5 kg wall assembly, and splits it over the screws
(tension from pull-out and moments, shear from in-plane loads by the bolt-group method), worst over every load case with
the carriage at either end and the middle, then multiplies by a **dynamic factor of 2** (my assumption, for hard stops,
e-stops and bumps).

| Rails | Screws | Worst tension (N) | Worst shear (N) | Design tension × 2 (N) | Design shear × 2 (N) |
|---:|---:|---:|---:|---:|---:|
| 1000 mm | 12 | 69 | 38 | **137** | **77** |

| Anchor | Capacity (N) | Design tension / capacity |
|---|---:|---:|
| 5/16 in lag, 2.5 in thread into a spruce-pine-fir stud | 10,250 ultimate (calculated, [USDA Wood Handbook ch. 8](https://www.fpl.fs.usda.gov/documnts/fplgtr/fplgtr282/chapter_08_fpl_gtr282.pdf): `p = 125.4 G^1.5 D^0.75 L`, G = 0.42 assumed) → 2,050 working with a safety factor of 5 (assumption) | 0.07 |
| 3/8 in lag, same | 11,760 ultimate → 2,350 working | 0.06 |
| 3/8 in Titen HD, 2.5 in embed, uncracked concrete | 5,580 allowable static tension ([Simpson technical notes](https://www.buildsite.com/pdf/simpsonstrongtie/Titen-HD-Heavy-Duty-Screw-Anchor-Technical-Notes-2249275.pdf)) | 0.02 |

**Recommendation:** 3/8 in × 5 in lag screws with washers. Through the 40 mm extrusion and 1/2 in drywall that leaves
about 2.9 in of screw in the stud; check that at least 2.5 in of that is **threaded** (the length used above), since lag
screws have a plain shank under the head. Pre-drill: shank-size clearance through the extrusion, and a
lead hole of about 40 to 70 % of the shank diameter in the stud for softwoods (Wood Handbook). The margin is large on
purpose: it covers missing a stud centre, old wood and hand-tightening variation. **Never rely on drywall anchors or
toggles for this.**

Check before drilling: wall type (wood stud, metal stud, concrete, block), stud spacing, and no pipes or wires behind
(use a stud finder with AC detection). **Metal studs** need different fasteners; don't use lag screws.

Lag heads 30 mm from the rail centre sit close to the 44 mm-wide blocks (22 mm half-width): check clearance in CAD, or
use socket-head lag screws or move the screws to 35 mm.

## 7. Limit switches, overtravel and bumpers

From each end of travel inward:

1. **Rubber bumper** on a fixed end block. Must absorb the carriage's **0.31 J** at 0.25 m/s (calculated). After a power
   cut with only guide friction, the carriage would coast about 0.32 m, so the bumper is what stops it.
2. **Overtravel switch** (NC, in series with the e-stop button in the contactor coil loop; see
   [`electronics-architecture.md`](electronics-architecture.md)). Cuts motor power with no software.
3. **Limit switch** (NC, to a Teensy input). The low-end one is also the **home switch**.
4. **Soft limit** in firmware, a few mm inside the limit switch. Moves beyond it are refused.

Use roller-lever microswitches (BOM ENC-3, Omron SS-5GL class) wired **normally closed** to GND with the Teensy's pull-up,
so a cut wire reads "at the limit" and stops the rail. Leave enough distance between the limit and overtravel
switches that the carriage stops before the second one: the firmware stops at once on a limit trip (at 0.1 m/s bring-up
speed that is fine; measure the stopping distance at full speed). Measure the home switch's repeatability (home ten times
and record the spread in the build log); that table stays empty until it is measured.

| Measurement | Value |
|---|---|
| Home repeatability (10 runs, spread) | |
| Stopping distance after a limit trip at 0.25 m/s | |
| Stiffness along the rail, mid travel | |

## 8. Homing and firmware

Implemented in [`firmware/lib/poise_core/src/rail.h`](../firmware/lib/poise_core/src/rail.h) and
[`limit_switch.h`](../firmware/lib/poise_core/src/limit_switch.h), tested on the host in
[`firmware/test/test_rail/`](../firmware/test/test_rail/test_main.cpp), with the Teensy step generator in
[`src/hw/teensy_stepper.*`](../firmware/src/hw/teensy_stepper.h). **Not tested on hardware.**

Homing (`HOME` command):
1. If already on the home switch, drive off it.
2. Seek the home switch at 20 mm/s. Fault if it hasn't tripped within 1.1 m.
3. Back off 5 mm. Fault if the switch is still pressed.
4. Seek again at 4 mm/s. The trip point is **position 0**. Fault if it doesn't trip within 15 mm.
5. Move to 10 mm and stop. Fault if the switch is still pressed there.

Moves (`POS 0 <metres>`) use a trapezoidal profile, are refused until homed and outside the soft limits, and wait
200 ms after enabling (the CL57T manual requires ENA to lead DIR by at least 200 ms). The rail forgets its home on a
power cut, a driver alarm, a limit switch trip and, by default, whenever it is disabled (`kRailForgetHomeOnDisable`):
with the driver off the carriage can be pushed by hand. A rail fault stops the whole arm.

### Wiring

| Teensy 4.1 | Via | CL57T / switch | Notes |
|---|---|---|---|
| pin 4 (STEP) | 74AHCT125, 5 V supply | PUL+ (PUL− to GND) | Teensy is 3.3 V; the CL57T wants ≥ 3.5 V high on its 5 V setting |
| pin 5 (DIR) | 74AHCT125 | DIR+ (DIR− to GND) | |
| pin 6 (ENA) | 74AHCT125 | ENA+ (ENA− to GND) | ENA driven = motor off (check on the bench) |
| pin 7 | direct, INPUT_PULLUP | ALM+ (ALM− to GND) | open-collector alarm; check polarity by unplugging the motor encoder |
| pin 8 | direct, INPUT_PULLUP | low-end limit / home switch, NC to GND | |
| pin 9 | direct, INPUT_PULLUP | high-end limit switch, NC to GND | |

CL57T settings: **set the S3 input-voltage switch to 5 V** (factory setting is 24 V per the manual), DIP switches to
1600 pulses/rev. The CL57T accepts up to 500 kHz with ≥ 1 µs pulses and ≥ 2 µs DIR setup
([user manual](https://manuals.online/stepperonline/control-unit/cl57t/user-manual/147my)); the firmware uses 25 µs
pulses, so timing has a wide margin.

## 9. Open items

- [ ] **Wall type and location** (see [Needs Avyukt](#needs-avyukt))
- [ ] Carriage, shelf and extrusion CAD in SolidWorks (after the design freeze, [cad-plan.md §7](cad-plan.md#7-after-the-freeze)); replace the estimated masses and re-run the script
- [ ] Check lag-head clearance to the blocks
- [ ] Pick the bumper (≥ 0.31 J with margin) and the cable carrier
- [ ] Bench-check CL57T ENA and ALM polarity, set S3 to 5 V
- [ ] Measure home repeatability, stopping distance and rail stiffness (table above)

## Sources

- HIWIN HGH20CA ratings (C 27.1 kN, C0 36.68 kN, 0.3 kg block, M5 bolts, 60 mm hole pitch), via [Lily Bearing](https://www.lily-bearing.com/products/hgh20ca1r820zac/)
- [HIWIN MGN/MGW catalogue 2023](https://damencnc.com/userdata/file/3455-3_HIWIN_MGN_and_MGW_Product_Catalog_2023.pdf) (MGN15H ratings, 50 km rated life)
- [THK equivalent load](https://www.thk.com/eu/en/products/lm_guide/selection/0004/) (X = Y = 1 for 4-way equal-load blocks)
- [VXB HGR20 1000 mm kit](https://vxb.com/products/heavy-duty-hgr20-1000mm-linear-guide-rail-kit-with), [VXB SFU1605 1000 mm kit](https://vxb.com/products/sfu1605-1000mm-ball-screw-bk-bf12-kit), [VEVOR HGR20 1500 mm kit](https://homedepot.com/p/VEVOR-Linear-Guide-Rail-2-Piece-HGR20-1500mm-Linear-Slide-Rail-with-1-Piece-RM1605-1500mm-Ballscrew-with-BF12-BK12-Kit-ZXDGTZHGR20-15001V0-1021/333366087) (prices read 2026-12-15/16)
- [MISUMI ball screw selection](https://us.misumi-ec.com/maker/misumi/mech/product/bs/choice/choice04.html) (coefficient 15.1 for fixed-supported, 80 % of critical speed); SFU1605 root diameter 12.9 mm is an **estimate**, check the seller's drawing
- [Gates HTD5V data sheet](https://gates.com/content/dam/documents-library/data-sheets/htd5v-data-sheet.pdf) (specific stiffness)
- [StepperOnline CL57T kit](https://www.omc-stepperonline.com/ts-series-3-0-nm-424-92oz-in-1-axis-closed-loop-stepper-cnc-kit-nema-23-motor-driver-w-2m-cable-1-cl57t-s30a) and [CL57T user manual](https://manuals.online/stepperonline/control-unit/cl57t/user-manual/147my)
- [Powerhouse 20T HTD 5M 15 mm pulley](https://texasbelting.com/products/bb-20-5m15m6a8)
- [USDA Wood Handbook, ch. 8](https://www.fpl.fs.usda.gov/documnts/fplgtr/fplgtr282/chapter_08_fpl_gtr282.pdf) (lag screw withdrawal, lead holes)
- [Simpson Titen HD technical notes](https://www.buildsite.com/pdf/simpsonstrongtie/Titen-HD-Heavy-Duty-Screw-Anchor-Technical-Notes-2249275.pdf) (allowable tension in concrete)
