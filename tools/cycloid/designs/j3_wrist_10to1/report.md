# Cycloidal stage report: j3_wrist_10to1

Generated 2026-12-15 by `tools/cycloid` (POISE). Overall: **PASS**.

> These are **design estimates** from an idealised model (rigid parts, zero clearance, perfect load sharing, no friction). They are not test results. Real peak forces are higher because clearances put the load on fewer pins. Confirm with FEA and with measurements on the test stand.

## Inputs

| Parameter | Value |
| --- | --- |
| `ratio` | 10 |
| `pin_circle_radius` | 30.0 |
| `pin_radius` | 2.5 |
| `eccentricity` | 1.2 |
| `n_discs` | 2 |
| `disc_thickness` | 5.0 |
| `n_output_pins` | 6 |
| `output_pin_circle_radius` | 19.5 |
| `output_pin_radius` | 2.0 |
| `output_hole_clearance` | 0.0 |
| `bore_radius` | 13.5 |
| `pin_radius_mod` | 0.02 |
| `pin_circle_mod` | 0.0 |
| `output_torque_nm` | 1.6 |
| `load_share` | None |
| `efficiency` | 0.8 |
| `input_rpm` | 382.0 |
| `eccentric_bearing_c_n` | 0.0 |
| `output_radial_load_n` | 386.0 |
| `disc_material` | al7075 |
| `pin_material` | steel |
| `allowable_contact_mpa` | 0.0 |
| `min_wall` | 2.0 |
| `tool_radius` | 1.5 |
| `export_points` | 0 |
| `export_tolerance` | 0.001 |
| `name` | j3_wrist_10to1 |

## Derived geometry

| Quantity | Value |
| --- | --- |
| Ring pins N / disc lobes | 11 / 10 |
| Reduction (housing fixed) | 10:1, output turns opposite to input |
| K1 = eN/R | 0.4400 |
| Disc outer diameter | 57.360 mm |
| Disc root diameter | 52.560 mm |
| Ring pin circle diameter | 60.000 mm |
| Housing envelope (pin circle + pin) | 65.000 mm min |
| Output hole diameter | 6.400 mm |
| Output pin circle diameter | 39.000 mm |
| Disc profile phase vs holes | disc 1: 0.0000 deg, disc 2: 18.0000 deg |
| Disc 2 = disc 1 flipped 180 deg? | no: disc 2 is a different part (use disc2.dxf) |
| Net disc face area | 1633.3 mm^2 |
| Disc mass (al7075, estimate) | 22.9 g each |
| Geometric backlash from profile modification | 11.47 arcmin total (profile only; real backlash is larger) |

## Load estimates

| Quantity | Value | Note |
| --- | --- | --- |
| Output torque (gearbox) | 1.600 N*m | your input |
| Torque on most loaded disc | 0.800 N*m | load share 0.500 |
| Input torque needed | 0.2000 N*m | efficiency 0.8 |
| Peak ring pin force | 24.3 N | closed form 24.2 N; 5-6 pins share load |
| Peak output pin force | 27.4 N | closed form 27.4 N |
| Eccentric bearing radial load | 79.7 N peak, 77.4 N mean | per disc |
| Peak Hertz contact stress | 206 MPa | E* = 58797 MPa |
| Input shaft support bearings | radial forces cancel (ideal), couple = bearing load x disc spacing | size the input shaft bearings for this couple |
| External radial load on output | 386.0 N | your input (e.g. belt pull); add to output bearing selection with its moment arm |

## Checks

| Check | Status | Value | Detail |
| --- | --- | --- | --- |
| Eccentricity coefficient K1 = eN/R | **PASS** | 0.440 | Below 1, so a profile exists. Higher K1 lowers pin forces (F_max ~ 1/K1) but sharpens the lobe tips; the undercut check below is what limits it. |
| Undercut / cusp (r_p < rho_min) | **PASS** | min radius of pin-centre path 10.649 mm vs profile pin radius 2.520 mm | No undercut. Sharpest convex radius on the disc edge is 8.129 mm. |
| Cutter fits profile valleys | **PASS** | tightest concave radius 4.970 mm vs tool 1.500 mm | The cutter can follow every concave part of the edge. |
| Ring pins do not overlap | **PASS** | gap 11.904 mm between neighbouring pins (K2 = 3.381) | Room for housing material between pin bores. |
| Output hole diameter = pin dia + 2e | **PASS** | 6.400 mm | Pin/roller dia 4.000 mm + 2 x e (2.400 mm). Smaller and the disc jams on the output pins. |
| Wall: output holes to profile root | **PASS** | 3.580 mm | Output holes and lobe valleys: at least min_wall. |
| Wall: between output holes | **PASS** | 13.100 mm | Neighbouring output holes: at least min_wall. |
| Wall: output holes to bearing bore | **PASS** | 2.800 mm | Output holes and the central bore: at least min_wall. |
| Disc meshes with ring pins (all discs) | **PASS** | min clearance 20.0 um, max 20.0 um over all discs | Swept the crank over one pin pitch for every disc; no pin overlaps a disc. |
| Hertz contact stress | **SKIP** | 206 MPa (ideal model) | Set allowable_contact_mpa for your disc material to grade this. |
| Eccentric bearing L10 life | **SKIP** | - | Set input_rpm and eccentric_bearing_c_n. |

## Files

- `disc1.dxf` (240 points, spline within 0.11 um of the true curve)
- `disc1_profile_mm.csv` (240 points, spline within 0.11 um of the true curve)
- `disc1_profile_cm.csv` (240 points, spline within 0.11 um of the true curve)
- `disc1_circles_mm.csv`
- `disc2.dxf` (240 points, spline within 0.11 um of the true curve)
- `disc2_profile_mm.csv` (240 points, spline within 0.11 um of the true curve)
- `disc2_profile_cm.csv` (240 points, spline within 0.11 um of the true curve)
- `disc2_circles_mm.csv`
- `housing_layout.dxf`

## Plots

![layout](layout.svg)
![curvature](curvature.svg)
![ring_pin_forces](ring_pin_forces.svg)
![contact_stress](contact_stress.svg)
![forces_vs_crank](forces_vs_crank.svg)

See `docs/cycloidal-design.md` for the equations and sources, and `docs/fusion-cycloid-import.md` for getting the files into Fusion.
