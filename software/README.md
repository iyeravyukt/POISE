# software/

Laptop-side control software. It plans motion and sends commands to the microcontroller over USB.

## Planned modules
- `kinematics/`: forward and inverse kinematics for the rail plus four joints, including the belt-coupling correction for J2 and J3 (moving J1 changes the elbow angle by the pulley ratio)
- `control/`: joint trajectory control and force control at the tool tip, using the load cell with motor current as a backup estimate
- `comms/`: USB serial link to `firmware/`
- `demos/`: task scripts, starting with the ultrasound scan on a gel phantom

Language and libraries: TBD.
