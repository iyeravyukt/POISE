# Cycloidal stage report: j1_shoulder_15to1_revb

Generated 2026-12-16 by `tools/cycloid` (POISE). Overall: **PASS**.

> These are **design estimates** from an idealised model (rigid parts, zero clearance, perfect load sharing, no friction). They are not test results. Real peak forces are higher because clearances put the load on fewer pins. Confirm with FEA and with measurements on the test stand.

## Inputs

| Parameter | Value |
| --- | --- |
| `ratio` | 15 |
| `pin_circle_radius` | 40.0 |
| `pin_radius` | 4.0 |
| `eccentricity` | 1.4 |
| `n_discs` | 2 |
| `disc_thickness` | 10.0 |
| `n_output_pins` | 8 |
| `output_pin_circle_radius` | 24.0 |
| `output_pin_radius` | 2.5 |
| `output_hole_clearance` | 0.0 |
| `bore_radius` | 15.0 |
| `pin_radius_mod` | 0.02 |
| `pin_circle_mod` | 0.0 |
| `output_torque_nm` | 29.1 |
| `load_share` | None |
| `efficiency` | 0.8 |
| `input_rpm` | 215.0 |
| `eccentric_bearing_c_n` | 0.0 |
| `output_radial_load_n` | 0.0 |
| `disc_material` | al7075 |
| `pin_material` | steel |
| `allowable_contact_mpa` | 800.0 |
| `min_wall` | 2.0 |
| `tool_radius` | 1.5 |
| `export_points` | 0 |
| `export_tolerance` | 0.001 |
| `name` | j1_shoulder_15to1_revb |

## Derived geometry

| Quantity | Value |
| --- | --- |
| Ring pins N / disc lobes | 16 / 15 |
| Reduction (housing fixed) | 15:1, output turns opposite to input |
| K1 = eN/R | 0.5600 |
| Disc outer diameter | 74.760 mm |
| Disc root diameter | 69.160 mm |
| Ring pin circle diameter | 80.000 mm |
| Housing envelope (pin circle + pin) | 88.000 mm min |
| Output hole diameter | 7.800 mm |
| Output pin circle diameter | 48.000 mm |
| Disc profile phase vs holes | disc 1: 0.0000 deg, disc 2: 12.0000 deg |
| Disc 2 = disc 1 flipped 180 deg? | yes: make two of the same part, mount the second turned 180 deg |
| Net disc face area | 2995.5 mm^2 |
| Disc mass (al7075, estimate) | 84.2 g each |
| Geometric backlash from profile modification | 6.67 arcmin total (profile only; real backlash is larger) |

## Load estimates

| Quantity | Value | Note |
| --- | --- | --- |
| Output torque (gearbox) | 29.100 N*m | your input |
| Torque on most loaded disc | 14.550 N*m | load share 0.500 |
| Input torque needed | 2.4250 N*m | efficiency 0.8 |
| Peak ring pin force | 173.4 N | closed form 173.2 N; 7-8 pins share load |
| Peak output pin force | 303.1 N | closed form 303.1 N |
| Eccentric bearing radial load | 930.4 N peak, 913.5 N mean | per disc |
| Peak Hertz contact stress | 346 MPa | E* = 58797 MPa |
| Input shaft support bearings | radial forces cancel (ideal), couple = bearing load x disc spacing | size the input shaft bearings for this couple |

## Checks

| Check | Status | Value | Detail |
| --- | --- | --- | --- |
| Eccentricity coefficient K1 = eN/R | **PASS** | 0.560 | Below 1, so a profile exists. Higher K1 lowers pin forces (F_max ~ 1/K1) but sharpens the lobe tips; the undercut check below is what limits it. |
| Undercut / cusp (r_p < rho_min) | **PASS** | min radius of pin-centre path 9.515 mm vs profile pin radius 4.020 mm | No undercut. Sharpest convex radius on the disc edge is 5.495 mm. |
| Cutter fits profile valleys | **PASS** | tightest concave radius 4.993 mm vs tool 1.500 mm | The cutter can follow every concave part of the edge. |
| Ring pins do not overlap | **PASS** | gap 7.607 mm between neighbouring pins (K2 = 1.951) | Room for housing material between pin bores. |
| Output hole diameter = pin dia + 2e | **PASS** | 7.800 mm | Pin/roller dia 5.000 mm + 2 x e (2.800 mm). Smaller and the disc jams on the output pins. |
| Wall: output holes to profile root | **PASS** | 6.680 mm | Output holes and lobe valleys: at least min_wall. |
| Wall: between output holes | **PASS** | 10.569 mm | Neighbouring output holes: at least min_wall. |
| Wall: output holes to bearing bore | **PASS** | 5.100 mm | Output holes and the central bore: at least min_wall. |
| Disc meshes with ring pins (all discs) | **PASS** | min clearance 19.8 um, max 20.0 um over all discs | Swept the crank over one pin pitch for every disc; no pin overlaps a disc. |
| Hertz contact stress | **PASS** | 346 MPa vs allowable 800 MPa | Comfortably under the allowable in the ideal model. |
| Eccentric bearing L10 life | **SKIP** | - | Set input_rpm and eccentric_bearing_c_n. |

## Files

- `disc1.dxf` (360 points, spline within 0.33 um of the true curve)
- `disc1_profile_mm.csv` (360 points, spline within 0.33 um of the true curve)
- `disc1_profile_cm.csv` (360 points, spline within 0.33 um of the true curve)
- `disc1_circles_mm.csv`
- `disc2.dxf` (360 points, spline within 0.33 um of the true curve)
- `disc2_profile_mm.csv` (360 points, spline within 0.33 um of the true curve)
- `disc2_profile_cm.csv` (360 points, spline within 0.33 um of the true curve)
- `disc2_circles_mm.csv`
- `housing_layout.dxf`

## Plots

![layout](layout.svg)
![curvature](curvature.svg)
![ring_pin_forces](ring_pin_forces.svg)
![contact_stress](contact_stress.svg)
![forces_vs_crank](forces_vs_crank.svg)

See `docs/cycloidal-design.md` for the equations and sources, and `docs/cycloid-cad-import.md` for getting the files into SolidWorks (or Fusion).
