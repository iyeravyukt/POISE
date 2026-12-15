# Bill of materials

**Status: draft, December 2026.** The full line-item list is in [`bom.csv`](bom.csv). This page summarizes it and explains the main picks.

Motors are **TBD**. They wait on joint torque sizing, so everything that depends on motor size (driver model per joint, bearing sizes, belt width and length) is a starting point, not a final pick.

## How to read the CSV

| Column | Meaning |
|---|---|
| `qty_test_stand` | What to buy for the one-joint test stand (Jan to Feb 2027) |
| `qty_full_arm` | Total for the complete arm, **including** the test stand parts (they get reused) |
| `price_basis` | `quoted 2026-12-15` means the price was read off the linked vendor page that day. `estimate` means a ballpark with no specific listing yet |
| `status` | `recommended` (in the totals), `alternative` or `optional` (not in totals), `TBD` (waits on a decision) |

Prices move and several items were sold out on 2026-12-15 (noted in the CSV). Recheck before ordering.

## Cost summary

Totals count `recommended` rows plus motor candidate A (mjbots mj5208) as a stand-in for the TBD motors.

| Subsystem | Test stand (USD) | Full arm (USD) |
|---|---:|---:|
| Motors (placeholder: mj5208 + rail stepper kit) | 74 | 360 |
| Motor drivers (moteus-n1) | 149 | 596 |
| Output encoders + rail switches | 30 | 126 |
| Force sensing | 31 | 31 |
| Controller (Teensy 4.1) | 32 | 32 |
| Communication (CAN-FD, USB isolator) | 148 | 152 |
| Power (PSU, contactor, precharge, fuses, wire) | 345 | 345 |
| Safety (e-stop, reset, enclosure) | 75 | 75 |
| Gearbox bearings and pins | 81 | 206 |
| Belt drive | 68 | 169 |
| Rail | 0 | 179 |
| Structure and fasteners | 120 | 120 |
| Test equipment | 55 | 55 |
| **Total** | **≈ $1,207** | **≈ $2,446** |

About $366 of the test stand total and $460 of the full arm total are estimates, not quoted prices.

The test stand costs more than the earlier $250 to $400 guess because it buys the **shared electronics once**: power supply, e-stop chain, precharge board and USB-to-CAN adapter (about $500 together). The arm reuses all of it. Without those, one joint is roughly $400 to $500.

The full arm lands inside the earlier $1,500 to $3,000 estimate. The biggest swing is the motors: if torque sizing pushes the shoulder and elbow to GL80-class motors (about $182 each), add roughly $220. Dropping J0 and J3 to moteus-c1 drivers saves $160.

## Key picks and why

### Motor drivers: mjbots moteus-n1 (recommended)
- Reads a **second, output-side encoder** on its aux port and can close the position loop on it. That is exactly the design in D3 (encoders after the gearbox). mjbots documents this setup in its [dual-encoder guide](https://mjbots.github.io/moteus/guides/dual-encoders) for the c1, n1 and x1.
- CAN-FD at 5 Mbit/s, so all four joints share one daisy-chained bus.
- Torque mode with current sensing, so motor current gives the backup torque estimate you want to compare against the load cell.
- moteus-c1 ($69) is a cheaper fit for the turret and wrist if their motors turn out small (20 A peak, 250 W limit).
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
The rail only needs position control, not force control, so a closed-loop stepper (built-in encoder, $64 kit) is cheaper and simpler than a fifth BLDC. It runs off the same 24 V bus. Two limit switches home it; two more overtravel switches sit in the e-stop loop.

### Bearings, pins, belts: placeholders
Sizes in the CSV (61808 output pair, 6804 support bearings, 4 mm pins, HTD 5M 15 mm belts) match the concept but **must be re-checked against CAD and the torque numbers**. In particular, check each belt's rated load against the joint torque it carries, since the gearbox sits before the pulley.

## Open items
- [ ] Joint torque sizing, then pick motors (MOT rows) and confirm n1 vs c1 per joint
- [ ] Final bearing, pin and belt sizes from CAD
- [ ] Belt lengths from link lengths
- [ ] Confirm PSU size after torque sizing (see [electronics-architecture.md](electronics-architecture.md))
- [ ] Decide load cell range once the target contact force is set
