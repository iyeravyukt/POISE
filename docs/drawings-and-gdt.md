# Drawings and GD&T plan

> **Status: proposed, 16 December 2026. Nothing here has been checked by the person who will machine the parts.**
> Every fit, datum choice and tolerance value is a **proposal** for Avyukt to confirm or change while drawing.
> Fit limits are ISO 286-2 values for the named tolerance class (check them with a fits calculator or Machinery's
> Handbook before release). Fit choices follow bearing makers' rules, cited where used; where I couldn't open the
> maker's own table, the row says so. Geometric tolerance values are engineering proposals, not sourced numbers.

The goal is a drawing for every machined part that a shop could make and inspect without asking a question, in the
style internship interviewers ask about: functional datums, fits shown as limits, GD&T to
**ASME Y14.5-2018** (reaffirmed 2024). The schedule is in [cad-plan.md](cad-plan.md) (days 7, 8, 10, and section 7).

Contents: [Standard and template](#1-drawing-standard-and-template) · [Fits](#2-proposed-fits) ·
[ACT15 datums and GD&T](#3-act15-parts-datums-and-gdt) · [Stack-ups](#4-tolerance-stack-ups-to-do-before-releasing-act15) ·
[Other parts](#5-test-stand-and-other-parts) · [Checklist](#6-drawing-checklist) · [Inspection](#7-inspection)

---

## 1. Drawing standard and template

| Item | Proposal |
|---|---|
| Standard | ASME Y14.5-2018 for dimensioning and GD&T. Note on every sheet: *INTERPRET PER ASME Y14.5-2018*. Y14.5-2018 removed the concentricity and symmetry symbols, so use **position**, **runout** or **profile** for coaxial and symmetric features |
| Units, projection | Millimetres, third-angle projection (US practice). SolidWorks: *Document Properties → Drafting Standard → ANSI*, units MMGS |
| Sheet | B size (11 × 17 in) landscape; A size for simple plates |
| Title block (from custom properties) | Part number, description, revision, material, finish, scale, sheet n of m, drawn/checked by and date, *DIMENSIONS IN MILLIMETERS*, *THIRD ANGLE PROJECTION* symbol |
| General tolerances (title block) | Proposed: whole mm ±0.5, X.X ±0.2, X.XX ±0.05, angles ±0.5°; break sharp edges 0.2–0.5; surface finish Ra 3.2 µm unless noted. These suit the Invention Studio's manual and CNC mills; tighten only where a feature needs it |
| Fits | Write the class and the limits: `Ø52 H7 (52.000/52.030)`. SolidWorks dimension *Tolerance/Precision → Fit with tolerance* shows both |
| Material callout | Full spec, for example *ALUMINUM 6061-T6 PLATE* or *7075-T651 PLATE*, *4140 PRE-HARDENED* |
| Datum features | Datum feature symbols on real, functional surfaces (the ones that locate the part in the assembly), never on centre lines |

SolidWorks' **DimXpert** (*Tools → DimXpert*) can propose a datum scheme and tolerances in the part. It is a good way to
learn the symbols, but read every callout it adds: it doesn't know which surfaces are functional.

## 2. Proposed fits

**How the fit is chosen.** The bearing ring that turns relative to the direction of its load needs an interference
fit, or it creeps and wears its seat; a ring whose load direction is fixed relative to the ring can have a loose or
transition fit. (SKF, [bearing maintenance handbook](https://web.mit.edu/course/2/2.70/Reading%20Materials/SKF-bearing-maintenance-handbook.pdf),
p. 32 table 1.) The same handbook asks for a shaft seat of at least **IT6** and a housing seat of at least **IT7** for
normal-tolerance bearings (p. 35), form tolerance **one to two IT grades better** than the size tolerance, and
abutment perpendicularity **one grade better** (p. 36). For shafts with a rotating inner-ring load, Autodesk's
bearing table lists **j5** below 18 mm and **k5** from 18 to 140 mm for medium loads
([Inventor help](https://help.autodesk.com/cloudhelp/2026/ENU/Inventor-Help/files/GUID-C6E1640B-55C9-42CC-ADEE-7785D72D3704.htm)).
SKF's own fit selection tables are on pp. 56–58 of the
[SKF Bearing installation and maintenance guide](https://www.skf.com/binaries/pub12/Images/0901d1968024f02a-140-710_BIMG_July_2019_tcm_12-114679.pdf);
I couldn't open those pages from here, so check the rows marked *check SKF p. 58* against them before release.

**A cycloidal drive turns the usual rule around for the eccentric bearings.** The load on each 61903 comes from the
disc and points roughly along the eccentric, so it **turns with the cam**. Relative to the inner ring (on the cam) the
load stands still; relative to the outer ring (in the disc) it rotates. So the disc bore, not the cam, needs the
tighter fit. The same holds for the 61801 at the shaft end: its load turns with the shaft. The earlier part list
(test-stand-design.md §4) had H7 in the disc and k5 on the cams; this table swaps that.

| Feature (part) | Mating part | Load relative to the ring | Proposed class | Limits (mm) | Resulting fit | Basis |
|---|---|---|---|---|---|---|
| Ø52 seat for 2× 61808 (end cap, 8) | 61808 outer ring, Ø52 | fixed direction, ring fixed: stationary | **H7** | 52.000 / 52.030 | sliding to light clearance | SKF housing ≥ IT7; stationary outer ring |
| Ø40 hub (output carrier, 7) | 61808 inner ring, Ø40 | ring turns with the output, load fixed in space: rotating | **k5** | 40.002 / 40.013 | light interference | Autodesk table, 18–140 mm, k5 |
| Ø30 bore for 61903 (disc, 5) | 61903 outer ring, Ø30 | rotating (load turns with the crank) | **M7** | 29.979 / 30.000 | transition to light press | Rotating outer-ring load needs a tighter housing class (*check SKF p. 58*: I recall M7 for light loads, N7 for normal). Aluminium grows faster than steel when warm, which loosens it; that's another reason not to use H7 here |
| Ø17 cams (input shaft, 4) | 61903 inner ring, Ø17 | stationary (load turns with the cam) | **j5** | 16.997 / 17.005 | transition | Loose-to-transition is enough for a stationary inner-ring load; j5 instead of the earlier k5 lets the bearing slide on without heat |
| Ø12 journal (input shaft, 4) | 61801 inner ring, Ø12 | stationary (load turns with the shaft) | **j5** | 11.997 / 12.005 | transition | as above |
| Ø21 recess for 61801 (output carrier, 7) | 61801 outer ring, Ø21 | rotating | **M7** | 20.979 / 21.000 | transition to light press | as for the disc bore (*check SKF p. 58*) |
| 16× Ø8 ring-pin holes (can bulkhead 2, end cap 8, match-drilled) | Ø8 m6 dowel (8.006 / 8.015) | n/a | **F7** | 8.013 / 8.028 | −0.002 to +0.022 clearance | [disc-material-trade-study.md](disc-material-trade-study.md) asks for slight clearance so pins can roll. **Decision:** clearance here adds lost motion against a 20 µm profile clearance; E7 (8.025 / 8.040) always clears but adds more. Pressed pins (N7) roll on nothing but remove the play |
| 8× Ø5 output-pin holes, press (output carrier, 7) | Ø5 m6 dowel (5.004 / 5.012) | n/a | **N7** | 4.984 / 4.996 | 0.008 to 0.028 interference | press fit for the pins that carry torque |
| 8× Ø5 output-pin holes, slip (pin support ring, 6) | Ø5 m6 dowel | n/a | **F7** | 5.010 / 5.022 | −0.002 to +0.018 | the earlier "Ø5 H7 slip" would be a transition fit against m6 pins (up to 0.012 interference) |
| 8× Ø7.8 output holes (disc, 5) | Ø5 pin orbiting by 2e = 2.8 | n/a | Ø7.800 +0.020 / 0 | 7.800 / 7.820 | design clearance from the cycloid tool, plus 0–0.020 | over-size adds backlash one-for-one; position matters more (§3) |
| 2× Ø4 dowel holes, press side (can 2; output face of 7) | Ø4 m6 dowel (4.004 / 4.012) | n/a | **N7** | 3.984 / 3.996 | 0.008 to 0.028 interference | press in one part… |
| 2× Ø4 dowel holes, slip side (end cap 8; mating link) | Ø4 m6 dowel | n/a | **F7** | 4.010 / 4.022 | −0.002 to +0.018 | …slip in the other, so the parts come apart |
| Ø4 lock-pin holes (lock ring 3, lock port in 2) | Ø4 h6 ground pin (3.992 / 4.000) | n/a | **H7** | 4.000 / 4.012 | 0 to 0.020 clearance | removable pin |
| Ø20 / Ø17 belt pulley stubs (link 1 and 2) | 6804 / 6803 inner rings | stationary (stub fixed, belt pull fixed) | **h6** | 19.987 / 20.000; 16.989 / 17.000 | clearance to line-to-line | stationary inner ring; easy assembly |
| Pulley bores for 6804 (Ø32) / 6803 (Ø26) | outer rings | rotating (pulley turns under a fixed belt pull) | **M7** | 31.975 / 32.000; 25.979 / 26.000 | transition to light press | as for the disc bore (*check SKF p. 58*) |

Dowel and ring pins are ISO 8734 (DIN 6325) hardened dowels, tolerance m6, as in
[test-stand-design.md](test-stand-design.md).

## 3. ACT15 parts: datums and GD&T

Part numbers follow [test-stand-design.md §4](test-stand-design.md#4-housing-concept-parts-to-cad). The functional
chain that matters most is **the ring-pin circle must be centred on the input (crank) axis and the output axis**:
the Rev B profile clearance is about 20 µm, so a centre offset or pin position error of a few hundredths of a
millimetre loads some lobes and leaves others slack. The datums below follow that chain.

Two design changes this suggests (proposed, model them on day 2 and 4):
- **Locating pilots** between the motor plate and the can, and between the can and the end cap (a short spigot, for
  example H7/g6). Bolts in clearance holes don't centre anything; a pilot (or the two dowels, if you keep them) is
  what makes the end cap's bearing axis and the can's ring-pin holes share an axis.
- **Dowel the can to the end cap before match-drilling** the ring-pin holes, and make the dowel pattern a datum on both
  drawings, so the two halves go back together in the same place.

| # | Part | Datums (A primary, then B, C) | Key callouts (proposed values) | Why |
|---|---|---|---|---|
| 8 | **End cap** | **A** face that seats on the can flange. **B** Ø52 H7 bearing seat. **C** slip dowel hole (one of 2× Ø4) | Ø52 H7: cylindricity 0.013 (IT5, two grades better than the H7 size); perpendicularity of B to A Ø0.02. Bearing shoulder: perpendicularity 0.019 to B (IT6). 16× Ø8 F7 ring-pin holes: position Ø0.02 \| A \| B; note *MATCH DRILL AND REAM WITH P-ACT15-02 ON DOWELS*. DIN 472 groove per the standard. Pilot (if added): position Ø0.02 \| A \| B | Output axis (B) and ring-pin circle must share a centre; the pins must be square to the face so both discs mesh along their whole width |
| 2 | **Motor can + bulkhead** | **A** flange face to the end cap. **B** 2× Ø4 dowel holes (pattern as a datum). | 16× Ø8 F7: position Ø0.02 \| A \| B, same match-drill note. Pilot to the motor plate: position Ø0.05 \| A \| B. Lock port Ø4 H7: position Ø0.1 \| A \| B. Ø20 centre bore: clearance, position Ø0.2 | Same ring-pin circle as the end cap; the motor-side pilot sets how well the rotor (input) axis lines up with the output axis |
| 5 | **Disc** (×2, same part) | **A** one face. **B** Ø30 M7 bore | Profile of a surface **0.02** \| A \| B on the lobes (the DXF is the basic profile; put *PROFILE PER DISC1.DXF REV B* on the drawing). 8× Ø7.8 +0.02/0: position Ø0.02 \| A \| B. Bore: perpendicularity Ø0.01 \| A. Face: flatness 0.01; other face parallelism 0.02 \| A; thickness 10 −0.02/−0.06 so two discs and the spacer can't bind | Profile and hole positions relative to the bore **are** the gear accuracy. 0.02 mm (±0.01) uses half the 20 µm profile clearance: see the decision below |
| 7 | **Output carrier** | **A** Ø40 k5 hub (axis). **B** shoulder face that seats on the 61808 inner ring | Hub: cylindricity 0.006 (two grades finer than k5's 0.011 size band). Shoulder: perpendicularity 0.011 \| A. Ø21 M7 recess: circular runout 0.01 \| A. 8× Ø5 N7 press holes on Ø48: position Ø0.02 \| B \| A. Output face: flatness 0.02; 6× M4 and 2× Ø4 dowels on Ø30: position Ø0.05 \| B \| A. DIN 471 groove per the standard | Output pins must sit on the same axis the output bearings turn about; the 61801 recess carries the shaft end, so it must run true to the hub |
| 4 | **Input shaft** | **A–B** common axis of the Ø12 j5 journal (A) and the lock-ring seat (B) | Each Ø17 j5 cam: cylindricity 0.004; **position Ø0.01 \| A–B** at basic eccentricity `ecc` = 1.4 and 180° apart (runout can't control an eccentric feature, so use position with basic dimensions). Cam shoulders: perpendicularity 0.008 \| A–B. Cross-pin hole Ø3: position Ø0.05 \| A–B | Eccentricity error shifts every lobe contact at once; the two cams must be exactly opposite to balance |
| 3 | **Lock ring** | **A** face that bolts to the rotor. **B** Ø12 H7 centre bore | 16× radial Ø4 H7 holes: position Ø0.05 \| A \| B (angular spacing basic 22.5°). M3 counterbores on Ø31 (`mot_rotor_bc`): position Ø0.1 \| A \| B. Bore: perpendicularity Ø0.02 \| A | Lock pins must enter every hole without binding; the face must be square to the shaft |
| 6 | **Pin support ring** | **A** face. **B** the 8× Ø5 F7 hole pattern | Hole pattern: position Ø0.02 \| A (the pattern itself must match the carrier's). OD and Ø24 bore: position Ø0.2 \| A \| B, both loose | It floats on the pins, so the pins are its datum: a good example of a pattern datum |
| 1 | **Motor plate** | **A** face the can bolts to. **B** pilot for the can. **C** one stand dowel/edge | Stator 4× M4 on Ø40 (`mot_mount_bc`): position Ø0.1 \| A \| B; check the M8325s drawing for a stator pilot and use it as the motor's locator if there is one. 6× M4 to the can, 4× M5 to the stand: position Ø0.2 \| A \| B \| C. Flatness of A 0.05 | Sets where the rotor axis sits relative to the gearbox; matters more if the shaft is rigidly coupled (open ODrive bearing question) |
| 9 | **Bearing spacers** (one tabulated drawing, inner and outer) | **A** one face | Thickness 6 ±0.01, parallelism 0.01 \| A. ID / OD loose (±0.05) | The inner and outer spacers must be the same length or they preload the 61808 pair |

**Decision attached to the disc drawing:** can the Invention Studio hold a 0.02 mm profile on 7075 (it needs a CNC
finishing pass with a sharp end mill and a check on a CMM or optical comparator)? If not: send the discs out (wire
EDM), or increase the profile clearance in the cycloid tool and accept more backlash. The trade study's waterjet
column assumed ±0.127 mm, which is far outside this.

## 4. Tolerance stack-ups to do before releasing ACT15

Write these up in `docs/act15-tolerance-stackup.md` on day 7, with the values from the drawings above. No numbers here
yet: they have to come from the modelled dimensions.

1. **Axial stack, worst case and RSS:** motor plate face → can → bulkhead → gap → disc A → spacer → disc B → gap →
   support ring → gap → carrier → 61808 pair and spacers → circlip groove. Show each 0.5 mm running gap stays above,
   say, 0.2 mm worst case, and that the spacer length difference (part 9) can't preload the 61808s.
2. **Radial: ring-pin circle centre vs crank axis.** Chain: rotor bearing → motor plate pilot → can pilot → dowels →
   end cap Ø52 seat → 61808 radial play → carrier hub → Ø21 recess → 61801 play → shaft journal → cam position.
   Sum worst case and RSS, and compare with the ~20 µm profile clearance. This is the number that tells you whether
   the positional tolerances in §3 are tight enough, or too tight to be worth paying for. Bearing radial internal
   clearance comes from the bearing maker's table for normal (CN) clearance, not from memory.

## 5. Test stand and other parts

The stand parts (base plate, upright, lever, load-link mount, indicator arm) are plate and bar parts. Use a **3-2-1
datum scheme**: **A** the large face, **B** a long edge, **C** a short edge. Hole patterns position Ø0.2 \| A \| B \| C;
the upright's mounting face perpendicularity 0.1 \| A on the base so the actuator axis stays horizontal; the lever's
load-pin hole position Ø0.1 relative to its pivot bore (it sets the lever arm `lever_r` the torque reading uses).
Export a DXF for each plate part that goes to the waterjet or laser.

The later drawings ([cad-plan.md §7](cad-plan.md#7-after-the-freeze)) reuse §2's fits: pulley bores and stubs, the J3
bearings once picked, the HGR20 rail seats (follow HIWIN's mounting-surface tolerances from the rail catalogue), and
the carriage block pattern (position relative to the rail-side datum edge, since block alignment loads the rails).

## 6. Drawing checklist

Before a drawing goes to `cad/drawings/` as a PDF:
- [ ] Every feature has a size and a location, each given once (no double dimensions, no closed chains)
- [ ] Datums are functional surfaces, in the order the part is located in the assembly
- [ ] Every bearing seat, pin hole and dowel hole shows class **and** limits from §2
- [ ] GD&T frames reference datums that exist on this sheet; position frames have basic dimensions to locate them
- [ ] Title block filled from properties: part number, revision, material, finish, scale, drawn/checked, *INTERPRET PER ASME Y14.5-2018*
- [ ] Notes: break edges, match-drill notes, thread specs (M4×0.7-6H), hardware to install, surface finish where tighter than the title block
- [ ] A second look the next day, or by someone else: could the shop make it without a question?
- [ ] PDF named `<subsystem>_<part>_rev<rev>.pdf`; the revision matches the property

## 7. Inspection

The drawings are only useful if the parts are checked against them. Ask the Invention Studio which instruments are
available (bore gauges, pin gauges, a height gauge and surface plate, a CMM or optical comparator); I didn't confirm
any. Plan to record each machined part's critical dimensions (every fit and every position callout above) in
`cad/inspection/<subsystem>_<part>_revA.csv` (feature, nominal, limits, measured, instrument, pass/fail). A first-article
inspection record like that, next to the drawing, is the part of this work that reads most like industry practice.
