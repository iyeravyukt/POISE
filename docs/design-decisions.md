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
Chosen because it reads a second, output-side encoder and can close the position loop on it (matches D3), has current sensing for torque estimates, and daisy-chains on CAN-FD. Per [torque-sizing.md](torque-sizing.md): n1 on J0, J1, J2 (J1 with heatsink and fan, about 25.9 A continuous, right at the cooled 26 A rating, in the conservative case) and a moteus-c1 on the J3 wrist. Alternatives: moteus-x1 for J1, ODrive S1, or a budget B-G431B-ESC1 with SimpleFOC. See [bom.md](bom.md).

## D6. Microcontroller: Teensy 4.1 (proposed)
Faster (600 MHz) and quicker to start with than an STM32 Nucleo, with one CAN-FD port for the drivers. Trade-off: no SWD hardware debugging. See the comparison in [bom.md](bom.md).

## D7. E-stop cuts the 24 V motor bus through a DC contactor (proposed)
A twist-release e-stop and rail overtravel switches sit in a seal-in coil loop for a DC contactor after the power supply. No software in that path, and motors only restart after a manual Reset. Open question: the arm sags under gravity when power is cut; measure on the test stand. See [electronics-architecture.md](electronics-architecture.md).

## D8. Cycloidal discs: 7075-T6, Rev B geometry, hardened steel pins (proposed)
First test-joint discs in 7075-T6 with 8 mm hardened ring pins, 10 mm discs and e = 1.4 mm (Rev B). Peak Hertz contact stress drops from 440 to 346 MPa at the 29.1 N·m J1 peak (ideal load sharing; 489 MPa if one disc carries everything), against about 800 MPa for the onset of yield in 7075. Aluminium contact-fatigue life is unknown, so the test stand decides: if lobes wear or pit, switch to 4140 pre-hardened discs on the same CNC program. Alternatives: 4140 from the start (heavier, slower to machine), hardened tool steel (send out), laser-cut AR500 (too coarse a tolerance), printed (fit checks only). See [disc-material-trade-study.md](disc-material-trade-study.md) and [fea-plan.md](fea-plan.md).

## D9. Belt drives: 30T→60T 25 mm and 24T→48T 9 mm HTD 5M, pulley bearings on the link (proposed)
The small pulleys grew from the sizing's 20T to 30T and 24T so a bearing pair fits inside them; the joint pulleys grew with them to keep 2:1, so the sizing torques still hold. Each small pulley spins on a stub axle fixed to the link that carries its belt, so belt tension stays inside that link and never loads a gearbox output bearing or the J1 bearings. Link lengths follow stock belts (1000-5M-25 and 800-5M-09: L1 386 mm, L2 309 mm). Fixed centres, so each belt has a locked backside idler. Alternatives: 15 mm belt 1 (fails the rating at 30T), tensioning by sliding the elbow (moves a joint axis), 950-5M-25 for a 0.79 m reach. See [belt-drives.md](belt-drives.md).

## D10. Rail: HGR20 on 1 m, HTD 5M belt, lagged to studs (proposed)
Two HGR20 rails 180 mm apart with four HGH20CA blocks, 1000 mm long (about 0.64 m travel), driven by a 15 mm steel-cord HTD 5M belt from the closed-loop NEMA 23. Each rail sits on a 2080 extrusion lag-screwed to the studs. Calculated loads are far below every rating (worst block static safety factor about 84 even with unbranded blocks derated 50 %, worst lag screw at under 10 % of its working capacity), so the picks are about stiffness, cost and simplicity. A ball screw would cap speed at about 0.13 m/s over 1 m. Waits on: the wall type and location. See [rail-and-carriage.md](rail-and-carriage.md).

## D11. CAD in SolidWorks with full part drawings and GD&T (decided by Avyukt, 16 Dec 2026)
Avyukt's call: SolidWorks part drawings with GD&T to ASME Y14.5-2018 match what mechanical internship postings ask for, so the winter break CAD moves from Fusion to SolidWorks. The CSV parameter tables stay the source for the CAD (arm values checked against `model/poise_arm.toml`) and become SolidWorks global-variable files through `cad/solidworks/make_equations.py`. Costs: SolidWorks needs Windows (the laptop is an Apple-silicon Mac), and the drawings add about 50 h, so the rail and carriage move after the 10 Jan freeze (proposed). See [cad-plan.md](cad-plan.md) and [drawings-and-gdt.md](drawings-and-gdt.md).
