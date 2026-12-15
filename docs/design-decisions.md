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

## D5. Actuators: one 15:1 cycloidal design for J0, J1 and J2; a lighter 10:1 design for J3 (proposed)
J0, J1 and the J2 drive all use an ODrive M8325s with a 15:1 cycloidal. The J3 drive uses a CubeMars GL80 KV30 with a 10:1 cycloidal. Alternatives were the D6374 (18:1 at J1), the D5065 (35:1 at J1) and small gimbal motors. Why: 15:1 is the lowest ratio that meets the calculated J1 load with a 1.5 safety factor (lower ratio means better backdrivability for force control), and one design for three joints means one gearbox to perfect and shared spares. The wrist drive rides at the elbow, so it is chosen for low mass and a hollow shaft. Details and margins: [torque-sizing.md](torque-sizing.md). Revisit after CAD masses replace the estimates and the motors' stock is checked.

## D6. Belts: HTD 5M, 25 mm wide shoulder to elbow and 9 mm wide elbow to wrist, both 2:1 (proposed)
Calculated from the catalogue rating with a 1.5 service factor, under the conservative 20 N worst-direction tip force. The 2:1 ratio halves the torque on the belt at the small pulley and adds free reduction. Alternative: 15 mm wide on belt 1 with larger pulleys (115 mm at the elbow). See [torque-sizing.md](torque-sizing.md).
