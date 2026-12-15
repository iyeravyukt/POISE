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

## D5. Joint drivers: mjbots moteus-n1 on one CAN-FD bus (proposed)
Chosen because it reads a second, output-side encoder and can close the position loop on it (matches D3), has current sensing for torque estimates, and daisy-chains on CAN-FD. Per [torque-sizing.md](torque-sizing.md): n1 on J0, J1, J2 (J1 with heatsink and fan, about 25.5 A continuous in the conservative case) and a moteus-c1 on the J3 wrist. Alternatives: moteus-x1 for J1, ODrive S1, or a budget B-G431B-ESC1 with SimpleFOC. See [bom.md](bom.md).

## D6. Microcontroller: Teensy 4.1 (proposed)
Faster (600 MHz) and quicker to start with than an STM32 Nucleo, with one CAN-FD port for the drivers. Trade-off: no SWD hardware debugging. See the comparison in [bom.md](bom.md).

## D7. E-stop cuts the 24 V motor bus through a DC contactor (proposed)
A twist-release e-stop and rail overtravel switches sit in a seal-in coil loop for a DC contactor after the power supply. No software in that path, and motors only restart after a manual Reset. Open question: the arm sags under gravity when power is cut; measure on the test stand. See [electronics-architecture.md](electronics-architecture.md).
