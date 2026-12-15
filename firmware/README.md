# firmware/

C++ firmware for the POISE microcontroller, built with [PlatformIO](https://platformio.org/).

## Status

Skeleton only. The microcontroller, motor drivers, encoders and load cell amplifier are not chosen yet. **Teensy 4.1** is the build target, matching the proposed electronics architecture (Teensy as CAN-FD master for the joint drivers). Change `[env:teensy41]` in `platformio.ini` if that changes.

## Layout

```
platformio.ini         build targets: teensy41 (provisional) and native (host tests)
include/config.h       board-level constants (baud, watchdog timeout, TBD pins)
src/main.cpp           Arduino entry point: serial protocol, watchdog, faults
lib/poise_core/src/    hardware-independent logic, unit tested on the host
  encoder.*            absolute encoder counts -> angle, multi-turn unwrapping
  load_cell.*          tare, one-point calibration, low-pass filter (NaN until calibrated)
  motor.*              MotorDriver interface + MotorChannel (enable, saturation, slew limit)
  pid.*                PID with anti-windup and derivative on measurement
  safety.h             comms watchdog, soft joint limits, latching fault flags
  protocol.*           line-based ASCII command parser
  joint.h              joint ids shared with software/
test/test_core/        Unity tests for poise_core
```

Hardware glue is marked `TODO(hw)` in `src/main.cpp`. A driver backend implements `MotorDriver`; everything above it stays the same.

## Build and test

```bash
pip install platformio
cd firmware
pio run                 # build for the target board
pio test -e native      # run the unit tests on your computer
pio run -t upload       # flash (once the board exists)
```

## Serial protocol

One command per line at 115200 baud:

| Command | Meaning | Reply |
|---|---|---|
| `PING` | link check | `PONG` |
| `STATUS` | enable state and fault bits | `STATUS en=<0/1> faults=0x<hex>` |
| `EN 1` / `EN 0` | enable / disable motors (`EN 0` also clears faults) | `OK` or `ERR ...` |
| `CMD <joint> <value>` | normalised command in [-1, 1]; joint 0 rail, 1 turret, 2 shoulder, 3 elbow, 4 wrist | `OK` or `ERR ...` |
| `TARE` | zero the load cell | `OK` |

If no line arrives for 200 ms while enabled, the firmware disables the motors and latches a watchdog fault.

## Safety

A hardware emergency stop cuts motor power independently of this firmware. Firmware limits are a second layer, never the only one.
