# Firmware bring-up: J1 shoulder test stand

**Status: written December 2026, not yet run on hardware.** The drivers are unit tested on a computer against fake buses, and the moteus frame encoder reproduces the example frames in the mjbots documentation byte for byte. Nothing below has been checked against a real Teensy, moteus, MA600 or NAU7802 yet. Expect to fix things at each phase, and record what you find in [`build-log.md`](build-log.md).

Work through the phases in order. Each one has a pass condition; don't start the next phase until it passes.

## What the firmware does

| Part | How the Teensy talks to it | Code |
|---|---|---|
| moteus-n1 (J1 shoulder, CAN id 2) | CAN-FD on CAN3, 1 Mbit/s nominal / 5 Mbit/s data | `lib/poise_core/src/moteus_protocol.*`, `moteus_servo.*`, `src/hw/teensy_can.*` |
| MA600 output encoder | Plugged into the moteus **AUX2** port. moteus reads it; the Teensy gets its angle from register 0x052 | `MoteusState::encoder1_rev` |
| NAU7802 + TAL220 load cell | I2C (`Wire`, pins 18/19), address 0x2A | `nau7802.*`, `load_cell.*` |
| E-stop and contactor status | Two digital inputs with pull-ups (pins 2 and 3) | `estop.*` |

A direct SPI driver for the MA600 (`ma600.*`) also exists for a reference encoder read by the Teensy itself. The normal design does not use it.

Two programs are built from `firmware/`:
- `pio run -e shoulder_bringup -t upload`: the bring-up tool in `src/bringup/shoulder_bringup.cpp`. Interactive commands over the serial monitor, one joint only.
- `pio run -e teensy41 -t upload`: the main firmware the laptop talks to (protocol in [`firmware/README.md`](../firmware/README.md)).

References used for the code: moteus [`docs/protocol/can.md`](https://github.com/mjbots/moteus/blob/main/docs/protocol/can.md), [`docs/protocol/registers.md`](https://github.com/mjbots/moteus/blob/main/docs/protocol/registers.md), [`docs/integration/can-fd.md`](https://github.com/mjbots/moteus/blob/main/docs/integration/can-fd.md), [`docs/guides/dual-encoders.md`](https://github.com/mjbots/moteus/blob/main/docs/guides/dual-encoders.md), [`docs/reference/configuration.md`](https://github.com/mjbots/moteus/blob/main/docs/reference/configuration.md); the MA600 SPI commands as implemented in moteus [`fw/ma732.h`](https://github.com/mjbots/moteus/blob/main/fw/ma732.h); the [FlexCAN_T4](https://github.com/tonton81/FlexCAN_T4) README for CAN-FD on the Teensy 4.1; the Nuvoton NAU7802 datasheet (power-on sequence, section 9.1) cross-checked against the [SparkFun NAU7802 library](https://github.com/sparkfun/SparkFun_Qwiic_Scale_NAU7802_Arduino_Library).

## Before you start

- [ ] E-stop chain built and tested on its own per [`electronics-architecture.md`](electronics-architecture.md) (pressing it reads 0 V at the fuse block)
- [ ] Gearbox output can move freely through the test range, with nothing in the way of a ±40° swing
- [ ] Python with `pip install moteus moteus-gui`, and an fdcanusb, for the moteus setup steps
- [ ] PlatformIO installed (`pip install platformio`)
- [ ] `cd firmware && pio test -e native` passes on your computer

## Wiring

| From | To | Notes |
|---|---|---|
| Teensy pin 30 (CRX3) | TJA1051T/3 RXD | |
| Teensy pin 31 (CTX3) | TJA1051T/3 TXD | |
| Teensy 3.3 V | TJA1051T/3 VIO | sets the logic level to 3.3 V |
| 5 V | TJA1051T/3 VCC | the CAN side needs 5 V |
| GND | TJA1051T/3 GND and S | S low = normal mode (S high = listen only) |
| TJA1051T/3 CANH / CANL | moteus CAN connector | twisted pair, 120 Ω at each end of the bus |
| Teensy pins 18 / 19 | NAU7802 SDA / SCL | plus 3.3 V and GND; load cell wires per its datasheet |
| Teensy pin 2 | e-stop spare **NO** contact, other side to GND | closed (LOW) = pressed |
| Teensy pin 3 | K1 auxiliary **NC** contact, other side to GND | closed (LOW) = contactor open, no motor power |
| MA600 breakout | moteus-n1 AUX2 | with the cable that comes with the breakout |

**The status contacts must be dry contacts that only ever see the Teensy's 3.3 V.** Use separate contact blocks from the ones in the 24 V coil loop. The Teensy 4.1's pins are not 5 V tolerant, and 24 V on any pin destroys it.

These inputs are for information only. An unplugged status wire reads as "power on", so the hardware e-stop loop is what makes the system safe, not these pins. As a backstop, cutting motor power also unpowers the moteus, so its replies stop and the firmware stops on the CAN timeout.

## Phase 0: set up the moteus on the bench (fdcanusb, no Teensy)

Do this with the motor **uncoupled** from the gearbox, because calibration spins the rotor.

1. Connect the fdcanusb to the moteus and power it from the bench supply. Run `python3 -m moteus_gui.tview --target 1` and check that values update.
2. Set the CAN id to 2 (J1 shoulder is `JointId::Shoulder` = 2 in `firmware/lib/poise_core/src/joint.h`): in the tview console type `conf set id.id 2`. Close tview, reopen with `--target 2`, then type `conf write`.
3. Calibrate: `python3 -m moteus.moteus_tool --target 2 --calibrate`.
4. Apply the stand configuration: `python3 -m moteus.moteus_tool --target 2 --restore-config firmware/moteus/j1_shoulder.cfg`. Read the file first; the current cap and travel limits are bring-up values.
5. Couple the motor to the gearbox. Match the MA600's sign: in tview plot `motor_position.sources.0.filtered_value` and `motor_position.sources.1.filtered_value`, turn the output by hand, and check that both move the same way. If not, `conf set motor_position.sources.1.sign -1` (a single-stage cycloidal reverses direction, so this is likely), then `conf write`.
6. Match the offsets so both sources read 0 at the same place (dual-encoder guide, "Offset match"), then set the output zero with the joint at its zero position: `python3 -m moteus.moteus_tool --target 2 --zero-offset`.
7. Power cycle. In tview, check that the output position (`servo_stats` telemetry, or `q` in Phase 1 later) reads the same output angle as before the power cycle (the MA600 makes it absolute).

**Pass:** the reported output position matches a protractor or the CAD zero to within a degree or so, survives a power cycle, and increases in the direction you call positive.

Write the sign and offset values you set into `docs/build-log.md`.

## Phase 1: Teensy CAN link

1. Wire the Teensy and transceiver to the bus (the fdcanusb can stay connected as a second node, which helps for debugging). Measure about 60 Ω between CANH and CANL with power off.
2. `cd firmware && pio run -e shoulder_bringup -t upload`, then `pio device monitor -b 115200`.
3. Type `q`.

**Pass:** `replies=` increases each time you type `q`, `bus=` shows about 24 V, and `pos=` agrees with tview.

If `replies=0`:
- Swap CANH/CANL, check the terminators, check that the transceiver's S pin is grounded and VCC has 5 V.
- Watch the bus with the fdcanusb (see the fdcanusb reference from mjbots for its serial commands). If the Teensy's frames never appear, the bit timing is wrong: try `t.sample` of 70 or 75 in `src/hw/teensy_can.cpp`, or another `t.clock`. moteus needs 1/5 Mbit/s with a sample point of 0.666 (moteus `docs/integration/can-fd.md`).
- If the Teensy's frames appear but no replies come back, check the id (`0x8002` = from 0 to 2 with a reply requested) and that moteus is not set to another `can.prefix`.

## Phase 2: e-stop status

1. With motor power on, `q` shows `power=on estop=released contactor=closed`.
2. Press the e-stop. `q` shows `power=OFF estop=PRESSED contactor=open`, and `hold` is refused.
3. Release it. Power stays off until Reset is pressed (that's the hardware seal-in, not firmware).

**Pass:** all three. If an input reads backwards, check NO vs NC wiring before changing code.

## Phase 3: hold and slow moves

Torque cap starts at 2 N·m (`limit` changes it, up to the 8 N·m hard cap in the sketch).

1. `hold`: the joint should resist a gentle push and spring back.
2. `move 5`, then `move -5`, then `move 0`. Moves run at about 11°/s.
3. Leave it holding without typing for 30 s: it should stop on its own (dead-man).
4. While moving, press the e-stop: the motor goes limp at once.

**Pass:** moves end within about a degree of the target on both the rotor-derived `pos` and the output encoder `encoder (source 1)`, with no faults. The gap between them is a first look at lost motion.

If it oscillates, lower the gains in tview (`servo.pid_position.kp`, `kd`) before going further; the defaults are for a direct-drive motor, not a 15:1 gearbox.

## Phase 4: torque mode

With the output free to move (nothing attached):
1. `torque 0.3`, then `stop`. It should creep in one direction; `torque -0.3` the other.
2. `ramp 1 4`: torque goes 0 → 1 N·m → 0 over 4 seconds.

**Pass:** the sign of motion matches the sign of torque, and `iq` rises and falls with the ramp.

## Phase 5: load cell

1. `q` should show `load cell: raw=...` changing slightly from noise.
2. With nothing on it, `tare`.
3. Hang a known mass (weigh it on a kitchen scale first) and `cal <kg>`. Copy the printed scale into `config::kLoadCellScaleNPerCount` in `include/config.h`.
4. Hang a *different* known mass and check the reported force against it.

**Pass:** the check mass reads within a few percent. Write both masses and readings in the build log.

## Phase 6: first data runs

Log with `log 200` (CSV at 200 Hz), copy the output into a file, and remove `#` lines that come after the header:

```bash
pio device monitor -b 115200 | tee capture.txt     # type commands, then Ctrl+C
grep -v '^#' capture.txt > test-data/raw/2027-01-xx_j1_torque-current_gearbox-v1_run01.csv
```

Put a `#` metadata block at the top of the file (date, lever arm length, masses, config used), as described in [`test-data/README.md`](../test-data/README.md).

Columns: `t_ms, mode, pos_rev, vel_hz, torque_nm, iq_a, bus_v, temp_c, fault, enc1_rev, enc_valid, cmd_torque_nm, load_raw, force_n`. `torque_nm` is moteus' own estimate from current; the measured torque is `force_n` × lever arm.

- **Torque vs. current:** lever on the output pressing on the load cell, `ramp 3 10`. Feed `iq_a` and `force_n × lever` to `poise_torque_constant` in `analysis/matlab/`.
- **Backlash and stiffness:** `hold`, then push the output through a slow positive/negative load cycle by hand or with weights. Feed `force_n × lever` and `enc1_rev × 2π` to `poise_backlash_stiffness`.

## Phase 7: main firmware

1. In `include/config.h`, set `kJointSign` and `kJointOffsetRad` for the shoulder (index 2), and check `kJointPresent` lists only what's on the bus.
2. `pio run -e teensy41 -t upload`, open the monitor, and try `PING`, `STATUS`, `STATE`, `EN 1`, `POS 2 0.1`, `CMD 2 0.1`, `EN 0`.
3. Stop sending for 200 ms while enabled: it should print `FAULT watchdog` and stop.

**Pass:** all commands answer as in `firmware/README.md`, and every fault path (watchdog, e-stop, unplugged CAN) stops the motor.

## Phase 8: rail (after the rail is on the wall)

Wiring and the switch layout are in [`rail-and-carriage.md`](rail-and-carriage.md#wiring). Do this with the arm **not**
on the carriage.

1. CL57T: set S3 to **5 V**, DIP switches to 1600 pulses/rev. STEP, DIR and ENA go through the 74AHCT125 buffer.
2. In `include/config.h` set `kRailPresent = true` and keep the bring-up speed (0.1 m/s) and short soft limit (0.3 m).
3. With motor power on but `EN 0`, press each limit switch by hand and check `STATE`/`STATUS` change only for that switch.
   Unplug a switch: it must read as triggered (NC wiring).
4. Check the alarm input: with the drive enabled, unplug the motor encoder cable. `FAULT rail driver alarm` should
   appear. If it shows at power-up instead, flip `kRailAlarmActiveLow`.
5. Move the carriage to mid travel by hand, `EN 1`, `HOME`, and keep sending `STATE` (the 200 ms watchdog applies).
   It must drive **toward** the home switch; if it drives away, press the e-stop and flip `kRailDirInvert`.
   If the motor does not hold or move at all, `kRailEnaHighDisables` is probably backwards.
6. After `homed=1`, `POS 0 0.1`, `POS 0 0.25`, `POS 0 0.05`. Check each against a tape measure.
7. Home ten times from different places; record the spread of the trip position (see the table in
   `rail-and-carriage.md`).
8. Measure the real distance from home to the high switch and set `kRailSoftMaxM` a few mm short of it. Then raise
   `kRailMaxSpeedMps` and `kRailAccelMps2` toward the sized 0.25 m/s and 1 m/s².
9. Press the e-stop during a move: power drops, the bumper and friction stop the carriage, and `homed` goes to 0.

**Pass:** positions within about 0.5 mm of the tape, every fault path stops the rail, and home repeats to within the
spread you record.

## Known gaps

- **Untested on hardware**, as above. The most likely trouble spots are the FlexCAN_T4 bit timing and mailbox setup, and the NAU7802 start-up sequence.
- The rail step generator (`src/hw/teensy_stepper.*`) has never run on a Teensy; check the pulse train on a scope or logic analyser before connecting the CL57T.
- The elbow and wrist belt coupling (joint angle depends on the joint before it) is not corrected yet; see `joint.h`.
- Torque caps, joint limits and the force limit in `config.h` are bring-up placeholders, not design values.
