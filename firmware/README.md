# firmware/

C++ firmware for the POISE microcontroller, built with [PlatformIO](https://platformio.org/).

## Responsibilities (planned)
- Motor control for the rail and the four joints (J0 turret, J1 shoulder, J2 elbow, J3 wrist)
- Reading the output-side joint encoders and the rail encoder
- Rail limit switches and homing
- Reading the tip load cell
- Reporting motor driver current for torque estimates
- USB link to the laptop-side software in `software/`

The microcontroller, motor drivers and communication protocol are not chosen yet (TBD). The PlatformIO project (`platformio.ini`, `src/`, `include/`, `lib/`, `test/`) will be created here once the board is selected.

## Safety
A hardware emergency stop cuts motor power independently of this firmware. Firmware limits are a second layer, never the only one.
