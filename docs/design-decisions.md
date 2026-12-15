# Design decisions

One entry per decision: what was chosen, the alternatives, and why. Mark anything not final as **proposed**.

## D1. Layout: wall rail plus four rotary joints (proposed)
Five motors: rail, J0 turret (yaw), J1 shoulder, J2 elbow, J3 wrist. The rail uses a standard drive; each rotary joint uses a custom cycloidal gearbox.

## D2. Proximal actuation with timing belts (proposed)
The J2 drive sits at the shoulder on the J1 axis, and the J3 drive sits at the elbow on the J2 axis. Each drives a pulley on bearings around the joint shaft, with a timing belt to the next joint. This keeps motor mass near the base so the arm is lighter and safer. Each gearbox sits before its pulley, so the belt carries full joint torque and must be sized for it.

## D3. Encoders on the gearbox output side (proposed)
Reads the true joint angle including gear play and belt stretch.

## D4. Single-axis load cell at the tip (proposed)
Mounted between the wrist and a fixed tool holder. A 6-axis force/torque sensor is an optional later upgrade.

## D5. Provisional firmware target: Teensy 4.1 (proposed)
Chosen only so the firmware compiles in CI. The real microcontroller choice depends on the motor drivers and encoder interface and is still open. All hardware-independent logic lives in `firmware/lib/poise_core` so changing boards only touches `platformio.ini` and the driver backends.

## D6. Laptop-side software in Python (proposed)
Kinematics, sizing and later motion planning and force control run in Python on the laptop (numpy, pytest). Real-time loops stay in the C++ firmware.
