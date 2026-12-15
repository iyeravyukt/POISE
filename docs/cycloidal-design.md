# Cycloidal gearbox design: the math, simply

> **Status: proposed (December 2026).** This page explains what the design tool in
> [`tools/cycloid/`](../tools/cycloid/) calculates and where each equation comes from. Every number the
> tool prints is a **calculated estimate** from an idealised model. None of it is measured. Test data
> goes in [`test-data/`](../test-data/) once the first joint is on the test stand.

Contents: [How it works](#1-how-a-cycloidal-stage-works) · [Inputs](#2-the-inputs) ·
[Disc profile](#3-the-disc-profile) · [Undercut](#4-undercut-when-the-profile-breaks) ·
[Second disc](#5-the-second-disc) · [Output holes](#6-output-pins-and-holes) ·
[Clearance and backlash](#7-clearance-and-backlash) · [Forces](#8-forces) · [Contact stress](#9-contact-stress) ·
[Bearings](#10-bearing-loads) · [Limits](#11-what-the-model-leaves-out) · [Sources](#sources)

---

## 1. How a cycloidal stage works

- A ring of **N pins** is fixed in the housing.
- A **disc** with **N − 1 lobes** sits inside the ring on an **eccentric cam** on the input shaft. The cam
  offsets the disc centre by the **eccentricity e**.
- One turn of the input rolls the disc around the inside of the pin ring. Because the disc has one lobe
  fewer than there are pins, it ends up turned backwards by one lobe: **1/(N − 1)** of a turn.
- **Output pins** on the output flange pass through holes in the disc. The holes are bigger than the pins
  by exactly e, so the pins pick up the disc's slow rotation and ignore its wobble.

So with the housing fixed the reduction is **i = N − 1**, and the output turns the opposite way to the
input. In the tool you enter the ratio i, and it uses N = i + 1 pins.

Two discs are normally used, on cams 180° apart, so the wobble forces cancel and the load is shared.

## 2. The inputs

| Symbol | Tool name | Meaning |
|---|---|---|
| i | `ratio` | Reduction ratio = number of lobes. N = i + 1 pins. |
| R | `pin_circle_radius` | Radius of the circle through the ring-pin centres |
| r_p | `pin_radius` | Radius of a ring pin (or its roller) |
| e | `eccentricity` | Cam offset |
| R_w, r_w, n_w | `output_pin_circle_radius`, `output_pin_radius`, `n_output_pins` | Output pins |
| b | `disc_thickness` | Disc face width, for contact stress |
| T | `output_torque_nm` | Peak output torque of the whole gearbox |

Two ratios that come up in the literature:

- **K1 = e·N / R**, the eccentricity coefficient (Sensinger 2010 calls the same idea the
  "eccentricity ratio"). It must be **below 1**, otherwise the pin path loops and no disc can be drawn.
  Higher K1 means lower pin forces (see [section 8](#8-forces)) but sharper lobes.
- **K2 = R·sin(π/N) / r_p**, the pin spacing coefficient. Neighbouring pins overlap when K2 ≤ 1. The tool
  reports the actual gap in mm instead, because that is what matters for housing wall thickness.

## 3. The disc profile

**Idea.** Sit on the disc and watch one ring pin. Its *centre* traces a wavy closed curve (a trochoid). The
disc edge is that curve moved inward by the pin radius, so the pin always just touches it. This is the
standard "envelope" construction (Litvin & Fuentes 2004, ch. 6–7; Shin & Kwon 2006).

**Pin-centre path,** written as a complex number z = x + iy, for t from 0 to 2π:

$$ z(t) = R\,e^{-it} - e\,e^{-iNt} $$

**Disc edge:** step inward from z(t) by r_p along the outward normal n(t):

$$ p(t) = z(t) - r_p\,n(t), \qquad n(t) = \frac{i\,z'(t)}{|z'(t)|} $$

Written out in x and y, this is the same curve as the closed-form equations that most cycloidal drive
write-ups use:

$$ x = R\cos t - r_p\cos(t+\psi) - e\cos(Nt) $$
$$ y = -R\sin t + r_p\sin(t+\psi) + e\sin(Nt) $$
$$ \psi = \arctan\!\left(\frac{\sin((1-N)t)}{R/(eN) - \cos((1-N)t)}\right) $$

The tool computes it the first way and a unit test checks it against the closed form to 10⁻⁹ mm.

Quick sanity numbers: the disc's outer radius is **R + e − r_p** (lobe tips) and its root radius is
**R − e − r_p** (valleys). Both are checked in the tests.

## 4. Undercut: when the profile breaks

Moving a curve inward by r_p is only safe where the curve bends more gently than r_p. Near the lobe tips
the pin-centre path bends hardest. If its radius of curvature ρ there is smaller than r_p, the offset curve
folds over itself and the disc edge gets a cusp or a loop (undercut). The condition is

$$ 1 - r_p\,\kappa(t) > 0 \quad\text{for every } t $$

where κ is the curvature of the pin-centre path, counted positive where it bulges outward. At the lobe
tip this works out to

$$ \rho_{\text{tip}} = \frac{(R + N e)^2}{R + N^2 e} $$

(the tool evaluates κ everywhere, and a test checks this tip value). The fix for an undercut is a smaller
pin, a smaller e, or a larger R.

The tool also reports the tightest **concave** radius of the disc edge. If you set `tool_radius` (your end
mill radius) it checks the cutter can reach the bottom of every valley.

## 5. The second disc

Both discs share the same output pins, so they turn together. But disc 2 sits on a cam 180° further round,
so its lobes must be **turned half a lobe pitch** relative to its output holes for it to mesh. In general,
disc m of n is turned by −(2πm/n)/(N − 1). The tool writes `disc2.dxf` with that offset built in, and the
mesh check sweeps the crank for every disc to prove no pin cuts into any disc.

Handy shortcut: when the number of lobes is **odd** and the number of output pins is **even**, disc 2 is
exactly disc 1 flipped 180°, so you only make one part twice. The report says whether that applies.

## 6. Output pins and holes

Each output hole must be the output pin (or roller) diameter **plus 2e**:

$$ d_{\text{hole}} = 2 r_w + 2e $$

Smaller and the disc jams; larger adds backlash. The tool also checks the material left between:

- the holes and the lobe valleys (root radius minus R_w minus hole radius),
- neighbouring holes (2·R_w·sin(π/n_w) − hole diameter),
- the holes and the central bearing bore (R_w − hole radius − bore radius),

against your `min_wall`.

## 7. Clearance and backlash

A perfect profile touches every pin at once, so any manufacturing error makes it bind. Real discs are
made slightly small with one of two standard modifications (Shin & Kwon 2006; Sensinger 2010):

- **Equidistant:** draw the profile with a slightly bigger pin, r_p + Δr_p (`pin_radius_mod`). This gives a
  uniform gap all round the disc.
- **Radial shift:** draw it with a slightly smaller pin circle, R − ΔR (`pin_circle_mod`). This gives a gap
  that varies around the disc.

The tool reports the resulting **geometric backlash**: hold the input still and find how far the disc can
turn each way before it touches a pin. This only covers the profile. Output-hole clearance, bearing play
and elastic twist all add to the real number, which you measure on the test stand.

## 8. Forces

**Model.** This is the classical load-sharing model used by Malhotra & Parameswaran (1983), Gorla et al.
(2008) and Blagojević et al. (2011). Assume rigid parts and zero clearance. Under torque the disc twists by
a tiny angle, which squeezes each loaded pin in proportion to its lever arm, so each pin's force is
proportional to its lever arm. Torque balance then gives the size of every force:

$$ F_k = \frac{T_d\,l_k}{\sum_j l_j^2} $$

where T_d is the torque on one disc and l_k is the perpendicular distance from the disc centre to pin k's
line of action. That line runs from the pin centre through the **pitch point**, which sits N·e from the
input axis along the eccentricity. For a pin at angle φ from the eccentricity:

$$ l(\varphi) = \frac{e (N-1) \sin\varphi}{\sqrt{1 + K_1^2 - 2K_1\cos\varphi}} $$

Only pins with l > 0 (half the ring, minus the ends) push. Approximating the sum by an integral gives the
textbook peak-force formula:

$$ F_{\max} \approx \frac{4\,T_d}{K_1\,(N-1)\,R} $$

The tool sums the actual pins at 720 crank angles; a test checks the result lands within 2 % of this
formula. It also shows why a bigger K1 or a bigger R lowers the pin force.

**Output pins** work the same way. The force from each output pin on its hole is always parallel to the
eccentricity (the hole and pin centres are always exactly e apart in that direction), with lever
R_w·sin θ:

$$ Q_j = \frac{T_d\,R_w \sin\theta_j}{\sum (R_w \sin\theta)^2}, \qquad Q_{\max} \approx \frac{4\,T_d}{n_w R_w} $$

**Torque per disc.** With two discs the tool assumes each carries half the output torque. If you expect
uneven sharing (manufacturing error), set `load_share` to something above 0.5.

**Self-checks in the tests.** For every crank angle tested, the ring-pin torque about the disc centre
equals −T_d, the output-pin torque equals +T_d, all forces on the disc add to zero once the bearing force
is included, and the bearing force's moment about the input axis equals T_d/(N − 1), which is the input
torque for that disc. If any of those failed, the force model would be inconsistent.

## 9. Contact stress

Each ring pin presses a line contact into the disc edge. Hertz theory for two cylinders (Johnson 1985,
ch. 4) gives the peak pressure

$$ p_0 = \sqrt{\frac{(F/b)\,E^*}{\pi R'}}, \qquad \frac{1}{R'} = \frac{1}{r_p} + \kappa_{\text{disc}}, \qquad
\frac{1}{E^*} = \frac{1-\nu_1^2}{E_1} + \frac{1-\nu_2^2}{E_2} $$

where κ_disc is the disc edge curvature at the contact (negative where the edge is concave, which helps).
The pin at angle φ from the eccentricity touches the disc at profile parameter t = φ/(N − 1); a unit test
checks this mapping against the actual geometry.

The tool does **not** ship allowable stresses. Enter `allowable_contact_mpa` from data for your actual disc
material and heat treatment, and it will grade the result. The material presets (steel, 7075, 6061, POM,
PLA) only hold typical elastic moduli and densities.

## 10. Bearing loads

- **Eccentric bearing** (between cam and disc): carries the vector sum of all ring-pin and output-pin forces
  on that disc. The tool reports its peak and mean over one input turn. The bearing's inner race turns at
  the input speed and its outer race at −input/(N − 1), so the relative speed is **input × N/(N − 1)**.
  If you enter the bearing's dynamic rating C, the tool gives the basic rating life
  (ISO 281): L10 = (C/P)^p × 10⁶ / (60·n) hours, with p = 3 for ball and 10/3 for roller bearings,
  using the peak load as P (pessimistic for an arm that rarely runs at peak torque).
- **Input shaft support bearings:** with two discs 180° apart the eccentric bearing forces cancel
  radially but form a couple equal to (force per disc) × (axial distance between the disc mid-planes).
  Keep the discs close together and size these bearings for that couple.
- **Output bearing:** the output-pin forces from the two discs also cancel radially and form a couple.
  Belt-driven joints add the belt pull on the output pulley (`output_radial_load_n`; 386 N for belt 1 per
  [`torque-sizing.md`](torque-sizing.md)) and its moment arm. The tool records the belt load in the report;
  the moment depends on your layout.

## 11. What the model leaves out

- **Clearance.** With a modified profile only a few pins touch at first, so real peak forces are higher
  than the ideal model says until the parts deflect enough to share load. Published FEA and tests
  (e.g. Gorla et al. 2008; Blagojević et al. 2011) model this explicitly. Treat the tool's forces as a lower
  bound and run FEA on the disc.
- **Friction** (pins, rollers, bearings), so efficiency is an input, not an output.
- **Manufacturing error,** deflection of pins, housing and output flange.
- **Dynamic loads.** Use the peak torque from the sizing, which already includes acceleration.

## Sources

1. F. L. Litvin and A. Fuentes, *Gear Geometry and Applied Theory*, 2nd ed. Cambridge University Press, 2004.
   (Envelopes of curve families and offset curves; basis of the profile construction.)
2. J.-H. Shin and S.-M. Kwon, "On the lobe profile design in a cycloid reducer using instant velocity
   center," *Mechanism and Machine Theory*, vol. 41, no. 5, pp. 596–616, 2006.
3. J. W. Sensinger, "Unified approach to cycloid drive profile, stress, and efficiency optimization,"
   *Journal of Mechanical Design*, vol. 132, no. 2, 024503, 2010.
4. S. K. Malhotra and M. A. Parameswaran, "Analysis of a cycloid speed reducer," *Mechanism and Machine
   Theory*, vol. 18, no. 6, pp. 491–499, 1983. [doi:10.1016/0094-114X(83)90066-6](https://doi.org/10.1016/0094-114X(83)90066-6)
5. C. Gorla, P. Davoli, F. Rosa, C. Longoni, F. Chiozzi and A. Samarani, "Theoretical and experimental
   analysis of a cycloidal speed reducer," *Journal of Mechanical Design*, vol. 130, no. 11, 112604, 2008.
   [doi:10.1115/1.2978342](https://doi.org/10.1115/1.2978342)
6. M. Blagojević, N. Marjanović, Z. Djordjević, B. Stojanović and A. Disić, "A new design of a two-stage
   cycloidal speed reducer," *Journal of Mechanical Design*, vol. 133, no. 8, 085001, 2011.
   [doi:10.1115/1.4004540](https://doi.org/10.1115/1.4004540)
7. K. L. Johnson, *Contact Mechanics*. Cambridge University Press, 1985. (Hertz line contact, ch. 4.)
8. ISO 281:2007, *Rolling bearings — Dynamic load ratings and rating life*.

DOIs for 4–6 were checked online on 2026-12-15. The others are standard references cited from their
title pages; check volume and page numbers before quoting them anywhere formal.
