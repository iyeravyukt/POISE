# Electronics architecture

**Status: proposed, December 2026.** Part numbers are in [`bom.csv`](bom.csv). Motors and per-joint currents come from [`torque-sizing.md`](torque-sizing.md) (calculated from estimated masses), so re-check wire and fuse sizes when the CAD masses are in.

## Overview

- **Laptop** runs kinematics, motion planning and the high-level force controller (`software/`). It talks to the microcontroller over USB, through a USB isolator.
- **Teensy 4.1** runs the C++ firmware (`firmware/`): the fast force loop, safety checks, load cell reading, rail stepper, limit switches and e-stop status. It is the only master on the CAN-FD bus.
- **Four moteus drivers** (n1 on J0 turret, J1 shoulder and J2 elbow drive; c1 on J3 wrist) run field-oriented control on each BLDC motor. Each reads its motor encoder on board and an **output-side MA600 encoder** after the gearbox.
- **Rail** uses a closed-loop NEMA 23 stepper with its own driver, commanded by step/direction from the Teensy through a 5 V buffer (74AHCT125), because the CL57T wants at least 3.5 V for a high input and the Teensy drives 3.3 V. Wiring, limit switches and homing: [`rail-and-carriage.md`](rail-and-carriage.md).
- **24 V bus** from one Mean Well LRS-600-24 feeds all motor drivers. A **hardware e-stop** opens a DC contactor that cuts that bus. The Teensy and encoders' logic side stay powered from USB so they can report what happened.

## Block diagram

```mermaid
flowchart LR
    subgraph PC["Laptop"]
        SW["software/<br/>kinematics, planning,<br/>force control"]
    end

    ISO["USB isolator<br/>ADuM3160"]
    FDU["fdcanusb<br/>(setup and tuning only)"]

    subgraph BOX["Electronics box"]
        MCU["Teensy 4.1<br/>firmware/"]
        XCVR["CAN-FD transceiver<br/>TJA1051T/3"]
        ADC["NAU7802<br/>load cell ADC"]
        RAILDRV["CL57T<br/>stepper driver"]
    end

    subgraph ARM["Arm"]
        D0["moteus-n1 J0"] --- M0(("J0 motor")) 
        D1["moteus-n1 J1"] --- M1(("J1 motor"))
        D2["moteus-n1 J2"] --- M2(("J2 motor"))
        D3["moteus-c1 J3"] --- M3(("J3 motor"))
        E0["MA600 J0 output"] --> D0
        E1["MA600 J1 output"] --> D1
        E2["MA600 J2 output"] --> D2
        E3["MA600 J3 output"] --> D3
        LC["TAL220 load cell<br/>at wrist"]
    end

    subgraph RAIL["Wall rail"]
        RM(("NEMA 23<br/>closed loop"))
        LS["Home switches x2"]
    end

    SW <-->|USB| ISO <-->|USB| MCU
    SW -.->|USB, bench only| FDU
    MCU <--> XCVR
    XCVR <-->|CAN-FD 5 Mbit/s| D0
    D0 <-->|CAN-FD| D1
    D1 <-->|CAN-FD| D2
    D2 <-->|CAN-FD| D3
    FDU -.->|CAN-FD| D0
    LC --> ADC -->|I2C| MCU
    MCU -->|step / dir / enable| RAILDRV --> RM
    LS --> MCU
```

Notes:
- The CAN bus is one daisy chain with a 120 Ω terminator at each end (Teensy end and J3 end).
- The fdcanusb is only plugged in to calibrate motors and tune gains with `moteus_tool` / `tview`. In normal runs the Teensy owns the bus.
- The load cell signal is tiny (millivolts). Keep its cable twisted, shielded if possible, and away from the motor phase wires. Mount the NAU7802 close to the wrist if the cable run gets long, or run I2C at a low clock rate.

## Power and e-stop circuit

```mermaid
flowchart TB
    AC["AC mains"] --> INLET["IEC inlet<br/>fuse + switch"]
    INLET --> PSU["Mean Well LRS-600-24<br/>24 V, 25 A"]
    PSU -->|"+24 V"| F0["Main fuse 30 A"]
    F0 --> K1["DC contactor K1<br/>main contact (NO)"]
    K1 --> PRE["mjpower-ss<br/>precharge + fanout"]
    PRE --> FB["Fuse block<br/>one fuse per driver"]
    FB --> D0["moteus J0"]
    FB --> D1["moteus J1"]
    FB --> D2["moteus J2"]
    FB --> D3["moteus J3"]
    FB --> RD["CL57T rail driver"]

    subgraph COIL["Contactor coil loop (24 V from PSU, ahead of K1)"]
        direction LR
        ES["E-stop<br/>NC contact"] --> OT["Rail overtravel<br/>switches, NC, in series"]
        OT --> SEAL["Reset button (NO)<br/>parallel with<br/>K1 aux NO (seal-in)"]
        SEAL --> KC["K1 coil"]
    end

    PSU -.->|"+24 V"| ES
    ES2["E-stop NO contact"] -.->|status| MCU["Teensy input"]
    KAUX["K1 aux NC"] -.->|status| MCU
```

How it works:
1. Pressing **Reset** energizes the K1 coil. K1's auxiliary NO contact closes and holds the coil on (a *seal-in* circuit), so Reset can be released.
2. Pressing the **e-stop** (or hitting a rail **overtravel switch**) breaks the coil loop. K1 opens and the 24 V motor bus is cut. This path has **no software in it**.
3. Releasing the e-stop does **not** restart the motors. Power only returns when someone presses Reset again. This avoids a surprise restart.
4. The e-stop's NO contact and K1's aux NC contact go to Teensy inputs so firmware knows motor power is gone. It can then stop sending commands and tell the laptop.
5. The mjpower-ss precharges the drivers' capacitors after K1 closes, so the contactor does not weld from inrush current. **Its own power switch is firmware-mediated** (the mjbots reference documents a "force on" command that disables the physical switch), so it must never be the e-stop. The e-stop is K1.

Why cut the DC side, not the AC side: the PSU's output capacitors would keep the motors powered for a moment after an AC cut. Cutting DC after the PSU stops them immediately. The contactor is rated to break DC (a normal AC relay is not; DC arcs don't self-extinguish).

## Safety layers

| Layer | What it does | Depends on software? |
|---|---|---|
| 1. E-stop + contactor | Cuts all motor power | No |
| 2. Rail overtravel switches | In series with the e-stop loop; cut power if the carriage overruns | No |
| 3. Driver limits (moteus) | Max current, position limits per joint, command timeout so a driver stops if the Teensy goes silent | Driver firmware only |
| 4. Teensy firmware | Force limit from the load cell, joint velocity limits, heartbeat check on the laptop link, stops on e-stop status | Yes |
| 5. Laptop software | Workspace limits, force setpoint ramps, motion planning | Yes |

Rules:
- Firmware limits are a second layer, never the only one. Anything touching a "body" (even a phantom) needs layer 1 working first.
- Test the e-stop on every power-up before running anything that touches the phantom.

## Known issues to resolve on the test stand

1. **The arm will sag or fall when power is cut.** Cutting motor power is the safest default for a contact task (stop category 0), but the shoulder and elbow carry gravity load and cycloidal gearboxes at low ratios are often back-drivable. Measure how back-drivable your gearbox is on the test stand. Options if it falls too fast: higher gear ratio, a counterbalance spring on J1, a phase-shorting relay for dynamic braking on power loss, or an electromagnetic brake on the shoulder.
2. **Regenerated energy.** When a joint decelerates or is pushed by hand, the motor acts as a generator and pushes energy back onto the 24 V bus. A Mean Well supply cannot absorb it, so bus voltage rises. moteus limits regenerative power to its configured limit, and at 24 V with a light arm this is probably small. Watch the bus voltage on the test stand. If drivers fault on overvoltage, add a brake resistor with a shunt regulator, or a bus capacitor bank.
3. **PSU size and J1 driver heat.** 600 W at 24 V (25 A) is a starting guess. The J1 motor may draw about 25.5 A *phase* current in the conservative case, but holding torque at low speed takes little *bus* power (bus current ≈ mechanical power + losses ÷ 24 V), so the supply sees far less. Measure bus current on the test stand. The phase current does heat the J1 driver: it needs a heatsink and fan.
4. **Grounding.** Tie all grounds at one point (PSU negative). The CAN ground must be shared between the Teensy and the drivers. The USB isolator keeps the laptop off this ground.
5. **Encoder magnet temperature.** Keep output encoder magnets and any printed parts below their rated temperature (PETG is about 60 to 65 °C). Set the moteus fault temperature to match, as mjbots recommends for printed housings.

## Wiring checklist (first power-up)
- [ ] Mains side fully enclosed; inlet fuse fitted; checked by someone experienced before first plug-in
- [ ] Polarity checked on every XT connector with a multimeter before connecting a driver
- [ ] E-stop opens K1 with the bus unloaded (measure 0 V at the fuse block)
- [ ] Reset does not latch while the e-stop is pressed
- [ ] CAN termination: about 60 Ω measured between CAN-H and CAN-L with power off
- [ ] Teensy reads e-stop status and K1 state correctly
- [ ] One driver at a time on the bench, current limit set low, before the full chain
