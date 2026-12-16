# firmware/

C++ firmware for the POISE microcontroller, built with [PlatformIO](https://platformio.org/).

## Status

Drivers written for the proposed electronics ([`docs/electronics-architecture.md`](../docs/electronics-architecture.md)): **Teensy 4.1** as CAN-FD master for **mjbots moteus** joint drivers, **MA600** output encoders read by the moteus, a **NAU7802** load cell ADC, e-stop/contactor status inputs, and the **rail**: step/dir to a CL57T closed-loop stepper driver, two limit switches and homing ([`docs/rail-and-carriage.md`](../docs/rail-and-carriage.md)).

**Not yet tested on hardware.** The drivers are unit tested on a computer against fake buses, and the moteus frames match the example frames in the mjbots docs byte for byte. Bring the first joint up with [`docs/firmware-bringup.md`](../docs/firmware-bringup.md) before trusting any of it.

## Layout

```
platformio.ini           targets: teensy41 (main), shoulder_bringup, native (host tests)
include/config.h         pins, CAN ids, torque caps, limits (bring-up values)
src/main.cpp             main firmware: serial protocol, control loop, safety
src/bringup/             shoulder_bringup.cpp: interactive one-joint test tool
src/hw/                  Teensy-only glue: CAN3 via FlexCAN_T4, Wire, SPI, time, rail step pulses
moteus/j1_shoulder.cfg   moteus settings for the shoulder stand (moteus_tool --restore-config)
lib/poise_core/src/      hardware-independent logic, unit tested on the host
  can_fd.h, hal.h        bus interfaces the drivers use (CAN-FD, I2C, SPI, time)
  moteus_protocol.*      moteus CAN-FD register protocol: encode commands, decode replies
  moteus_servo.*         one moteus: stop / position / torque commands, decoded state
  nau7802.*              NAU7802 load cell ADC driver
  ma600.*                MA600 direct SPI reader (only if the Teensy reads one itself)
  estop.*                debounced e-stop and contactor status
  encoder.*              absolute encoder counts -> angle, multi-turn unwrapping
  load_cell.*            tare, one-point calibration, low-pass filter (NaN until calibrated)
  motor.*                MotorDriver interface + MotorChannel (enable, saturation, slew limit)
  pid.*                  PID with anti-windup and derivative on measurement
  safety.h               comms watchdog, soft joint limits, latching fault flags
  rail.*                 rail axis: homing, trapezoidal moves, limit and driver-alarm faults
  limit_switch.h         debounced, fail-safe (normally closed) limit switch input
  protocol.*             line-based ASCII command parser
  joint.h                joint ids shared with software/, moteus rev <-> joint rad
test/test_core/          Unity tests for the core logic
test/test_drivers/       Unity tests for the drivers, against fake buses and mjbots' example frames
test/test_rail/          Unity tests for the rail: homing, moves, limit/alarm faults, in a small simulation
```

Joint ids: 0 rail, 1 turret (J0), 2 shoulder (J1), 3 elbow (J2), 4 wrist (J3). Each moteus' CAN id equals its joint id. The rail is joint 0 in the protocol, in metres; it is off (`config::kRailPresent = false`) for the shoulder test stand.

## Build and test

```bash
pip install platformio
cd firmware
pio test -e native                      # run the unit tests on your computer
pio run                                 # build the main firmware
pio run -e shoulder_bringup -t upload   # flash the one-joint bring-up tool
pio run -e teensy41 -t upload           # flash the main firmware
```

## Serial protocol

One command per line at 115200 baud:

| Command | Meaning | Reply |
|---|---|---|
| `PING` | link check | `PONG` |
| `STATUS` | enable state, motor power, load cell found, fault bits (and the rail, if present) | `STATUS en=<0/1> pwr=<0/1> lc=<0/1> faults=0x<hex> [rail=<state> homed=<0/1>]` |
| `STATE` | every present joint and the tip force | `STATE t=<ms> en=<0/1> faults=0x<hex> f=<N> [j0=<m>,<m/s>,<homed>,<state>] j<id>=<rad>,<rad/s>,<Nm>,<moteus mode>,<moteus fault> ...` |
| `EN 1` / `EN 0` | enable / disable motors (`EN 0` also clears faults) | `OK` or `ERR <reason>` |
| `CMD <joint> <value>` | torque command in [-1, 1] as a fraction of that joint's cap in `config.h` | `OK` or `ERR ...` |
| `POS <joint> <rad>` | hold a joint position with the moteus position loop (slow, velocity-limited) | `OK` or `ERR ...` |
| `POS 0 <m>` | move the rail to a position in metres from home (needs `HOME` first, inside the soft limits) | `OK` or `ERR ...` |
| `HOME` | home the rail on its low-end switch (see `docs/rail-and-carriage.md`) | `OK` or `ERR ...`; watch `STATE` for `homed=1` |
| `STOP` | decelerate the rail to a stop | `OK` |
| `TARE` | zero the load cell | `OK` |
| `CAL <newtons>` | calibrate the load cell with a known force applied (after `TARE`) | `OK scale_n_per_count=<value>` |

`EN 1` is refused while a fault is latched, motor power is off, a present joint is not replying or is outside its soft limits.

While enabled the firmware stops every joint and latches a fault bit if:

| Bit | Fault |
|---|---|
| 0x01 | no line from the laptop for 200 ms (watchdog) |
| 0x02 | rail low-end limit switch tripped (outside homing) |
| 0x04 | rail high-end limit switch tripped |
| 0x08 | tip force above `kMaxForceN` |
| 0x20 | a moteus reported a fault |
| 0x40 | e-stop pressed or contactor open |
| 0x80 | a moteus stopped replying for 50 ms |
| 0x100 | load cell dead (only if `kRequireLoadCell`) |
| 0x200 | rail driver alarm (CL57T position error) |
| 0x400 | rail homing failed (switch not found, stuck, or still pressed after clearing) |

Any rail fault also makes the rail forget its home position, so it must `HOME` again after `EN 0`.

Each moteus also gets a 0.1 s watchdog with every command, so it stops on its own if the Teensy hangs.

## Safety

A hardware emergency stop cuts motor power independently of this firmware. Firmware limits are a second layer, never the only one. The e-stop status inputs only tell the firmware what happened; see [`docs/firmware-bringup.md`](../docs/firmware-bringup.md#wiring).
