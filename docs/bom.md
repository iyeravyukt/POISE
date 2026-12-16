# Bill of materials

**Status: draft, December 2026.** The full line-item list is in [`bom.csv`](bom.csv). This page summarizes it and explains the main picks.

Motors, drivers per joint and belt widths now follow the calculated results in [`torque-sizing.md`](torque-sizing.md): ODrive M8325s + 15:1 cycloidal on J0, J1 and J2, and CubeMars GL80 KV30 + 10:1 on the J3 wrist. Those torques come from **estimated** masses, so re-check the BOM when the CAD masses replace them. Bearing sizes and belt lengths are still placeholders until the CAD exists.

## How to read the CSV

| Column | Meaning |
|---|---|
| `qty_test_stand` | What to buy for the one-joint test stand (Jan to Feb 2027) |
| `qty_full_arm` | Total for the complete arm, **including** the test stand parts (they get reused) |
| `price_basis` | `quoted 2026-12-15` means the price was read off the linked vendor page that day. `estimate` means a ballpark with no specific listing yet |
| `status` | `recommended` (in the totals), `alternative` or `optional` (not in totals), `TBD` (waits on a decision) |

Prices move and several items were sold out on 2026-12-15 (noted in the CSV). Recheck before ordering.

## Cost summary

Totals count `recommended` rows only. The test stand is the J1 shoulder actuator (the hardest joint, per torque sizing) with one belt-1 set.

| Subsystem | Test stand (USD) | Full arm (USD) |
|---|---:|---:|
| Motors (3x M8325s, 1x GL80, rail stepper kit) | 149 | 739 |
| Motor drivers (3x moteus-n1, 1x moteus-c1, J1 cooling) | 169 | 536 |
| Output encoders + rail switches | 30 | 126 |
| Force sensing | 31 | 31 |
| Controller (Teensy 4.1) | 32 | 32 |
| Communication (CAN-FD, USB isolator) | 148 | 152 |
| Power (PSU, contactor, precharge, fuses, wire) | 345 | 345 |
| Safety (e-stop, reset, enclosure) | 75 | 75 |
| Gearbox bearings and pins | 67 | 216 |
| Belt drive (incl. pulley bearings) | 230 | 440 |
| Rail (guides, drive, mounting, carriage) | 0 | 316 |
| Structure and fasteners | 120 | 120 |
| Test equipment | 165 | 165 |
| **Total** | **≈ $1,561** | **≈ $3,292** |

About $581 of the test stand total and $951 of the full arm total are estimates, not quoted prices (calculated from `bom.csv`). The test-equipment rows (two dial indicators, S-beam load cell, load link, Prony brake) come from [`test-stand-design.md`](test-stand-design.md); the belt rows come from [`belt-drives.md`](belt-drives.md); the rail rows RAIL-2 to RAIL-8 from [`rail-and-carriage.md`](rail-and-carriage.md).

The test stand costs more than the earlier $250 to $400 guess because it buys the **shared electronics once**: power supply, e-stop chain, precharge board and USB-to-CAN adapter (about $500 together). The arm reuses all of it. Without those, one joint is roughly $400 to $500.

The full arm now lands about $300 over the earlier $1,500 to $3,000 estimate, because the belt drives, test equipment and the rail mounting, carriage and cable carrier (rows RAIL-3 to RAIL-8, all estimates; see [`rail-and-carriage.md`](rail-and-carriage.md)) are now itemised. Biggest risks to the number: the M8325s was **sold out** on 2026-12-15 (fallback D6374 at $119 with an 18:1 gearbox), and 25 mm HTD pulleys vary a lot in price (machining them at the Invention Studio may be cheapest).

## Key picks and why

### Motor drivers: mjbots moteus-n1 (recommended)
- Reads a **second, output-side encoder** on its aux port and can close the position loop on it. That is exactly the design in D3 (encoders after the gearbox). mjbots documents this setup in its [dual-encoder guide](https://mjbots.github.io/moteus/guides/dual-encoders) for the c1, n1 and x1.
- CAN-FD at 5 Mbit/s, so all four joints share one daisy-chained bus.
- Torque mode with current sensing, so motor current gives the backup torque estimate you want to compare against the load cell.
- Per [`torque-sizing.md`](torque-sizing.md), J1 needs about 25.9 A continuous in the conservative case (20 N at full reach in the worst direction). The n1 is rated 9 A uncooled and 26 A cooled, so **the J1 board gets a heatsink and fan** (row COOL-1), and even cooled it has almost no margin in that case. The moteus-x1 ($175, 25 A uncooled / 62 A with fan) is the alternative if that runs hot. Scanning straight down needs only about 5 A.
- The wrist GL80 needs only about 0.3 Nm at the motor, so J3 uses a moteus-c1 ($69).
- ODrive S1 ($149) is a solid alternative with an onboard brake chopper, but was sold out on 2026-12-15 and uses classic CAN by default.
- B-G431B-ESC1 ($40) is the budget route, but you would write or port the FOC firmware yourself. Good learning, bad for the timeline.

### Output encoders: mjbots MA600 breakout
Plugs straight into the moteus-n1/c1 AUX2 port with the included cable, about 0.1° accuracy after calibration. Absolute, so the arm knows its pose at power-up without homing the rotary joints.

### Load cell: TAL220 10 kg bar + NAU7802 ADC
Cheap and good enough to get the force loop working. The NAU7802 runs much faster than the common HX711 (max 80 samples/s), which matters for closed-loop force control. If you later want cleaner data for the portfolio, the FUTEK LSB205 is the industrial upgrade (price on request). A 6-axis force/torque sensor stays optional.

### Microcontroller: Teensy 4.1 vs STM32

| | Teensy 4.1 | STM32 NUCLEO-G474RE |
|---|---|---|
| Price (2026-12-15) | $31.50, in stock | $20.13, 0 in stock at DigiKey |
| CPU | 600 MHz Cortex-M7 | 170 MHz Cortex-M4F |
| CAN | 3 ports, 1 CAN-FD | 3 FDCAN |
| Tooling | PlatformIO / Arduino core, fast start | STM32CubeIDE + HAL, more setup |
| Debugging | Serial prints only (no SWD) | Onboard ST-LINK: breakpoints, live variables |
| Résumé signal | "C++ firmware on Teensy" | "C++ firmware on STM32" reads as more industry-standard |

**Recommendation: Teensy 4.1.** It is faster, in stock, and gets you to a working force loop sooner, which matters with the August 2027 deadline. If you want hardware debugging later, the firmware can be ported because the drivers do the hard real-time motor work.

### Rail: HGR20 rails + closed-loop NEMA 23 stepper
The rail only needs position control, not force control, so a closed-loop stepper (built-in encoder, $64 kit) is cheaper and simpler than a fifth BLDC. It runs off the same 24 V bus. Two limit switches home it; two more overtravel switches sit in the e-stop loop. Guide loads, wall anchors, belt vs ball screw and homing are worked out in [`rail-and-carriage.md`](rail-and-carriage.md): every calculated load is far below the ratings, and the wall type still needs confirming.

### Belts: from the belt drive design
See [`belt-drives.md`](belt-drives.md). Belt 1 (shoulder to elbow) is a **Gates 1000-5M-25** (HTD 5M, 25 mm) on **30T → 60T** pulleys; belt 2 (elbow to wrist) is a **Gates 800-5M-09** on **24T → 48T**. Both are 2:1, the ratio the torque sizing used. The small pulleys grew from 20T so a bearing pair fits inside them, and the stock belt lengths set L1 = 386 mm and L2 = 309 mm. Pulleys are Optibelt HTD 5M from RS UK (the only place all four turned up in HTD 5M); their USD prices are estimates until shipping is quoted.

### Bearings and pins: from the J1 stack-up
The 15:1 gearbox bearings and pins now follow the stack-up in [`test-stand-design.md`](test-stand-design.md): 2x 61903 eccentric bearings, 1x 61801 input-shaft support bearing, 2x 61808 output bearings, 16x 8 x 45 mm ring pins and 8x 5 x 35 mm output pins per joint (Rev B geometry). Bearing prices are estimates, and the 61808 pair still needs a check against the arm's link moment in CAD. The J0 turret bearing must carry about 17.0 Nm overturning moment (calculated); a crossed roller bearing is the likely pick. The 15:1 gearbox has 16 ring pins; the 10:1 wrist gearbox has 11.

## Open items
- [x] Joint torque sizing ([`torque-sizing.md`](torque-sizing.md)): motors, drivers per joint, belt widths
- [ ] Check M8325s stock before the January order (fallback: D6374 at 18:1)
- [ ] Confirm the GL80 torque constant with CubeMars's datasheet
- [x] J1 (15:1) bearing and pin sizes from the stack-up ([`test-stand-design.md`](test-stand-design.md))
- [ ] J0 overturning bearing and J3 wrist (10:1) bearings from CAD
- [x] Belt lengths and pulleys ([`belt-drives.md`](belt-drives.md)); link lengths now follow the stock belts
- [ ] Confirm PSU size after torque sizing (see [electronics-architecture.md](electronics-architecture.md))
- [ ] Decide load cell range once the target contact force is set
