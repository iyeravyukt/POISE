#!/usr/bin/env python3
"""
POISE proximal belt drives: belt 1 (shoulder -> elbow) and belt 2 (elbow -> wrist).

Every number this script produces is CALCULATED. The inputs are a mix of:
  * SOURCED catalogue data (pulley pitch/outside diameters, belt stiffness and
    working tension, bearing load ratings), with the source in `SOURCES`;
  * ESTIMATES carried over from the torque sizing (analysis/sizing), which are
    themselves built on estimated masses; and
  * ASSUMPTIONS made here (pre-tension rule, belt length tolerance, idler
    position), each labelled where it is set.

Nothing has been built or measured. Re-run after any CAD or test-stand change:

    python analysis/belts/poise_belt_drives.py            # writes analysis/belts/output/
    python analysis/belts/poise_belt_drives.py --no-plots
    python analysis/belts/poise_belt_drives.py --sim      # also runs the force-control sim check
    python -m pytest analysis/belts

Layout (see docs/belt-drives.md for the figure):
  * Belt 1: the J2 drive actuator sits on the turret on the J1 axis. Its cycloidal
    output bolts to a 30T pulley that spins on two bearings on a 20 mm stub axle
    fixed to link 1's shoulder hub. A 25 mm HTD 5M belt runs along link 1 to a 60T
    pulley fixed to link 2 at the elbow.
  * Belt 2: the J3 drive actuator sits on link 1 at the elbow. Its output bolts to
    a 24T pulley that spins on two bearings on a 17 mm stub fixed to link 2's elbow
    hub. A 9 mm belt runs along link 2 to a 48T pulley fixed to the wrist output.
  * Because each small pulley's bearings sit on the link that carries the belt,
    the belt tension is a closed loop inside that link. It loads the pulley
    bearings and the next joint's bearings, but not the gearbox output bearings
    and not the J1 bearings.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
from dataclasses import asdict, dataclass

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
LBF = 4.4482216152605  # N per lbf
INCH_MM = 25.4

# ---------------------------------------------------------------------------
# HTD 5M geometry
# ---------------------------------------------------------------------------
PITCH_MM = 5.0
# Outside diameter = pitch diameter - 1.14 mm for HTD 5M. Checked against the Optibelt
# catalogue pages for 305M25 (PD 47.75, OD 46.61), 605M25 (95.49 / 94.35) and
# 245M9 (38.2 / 37.06). SOURCED.
PD_MINUS_OD_MM = 1.14
# HTD 5M belt tooth height 2.06 mm, used to estimate the pulley groove-bottom (root)
# diameter as OD - 2 x 2.06. APPROXIMATE: the groove depth on the pulley drawing governs.
TOOTH_HEIGHT_MM = 2.06


def pitch_dia(teeth: int) -> float:
    """Pitch diameter in mm."""
    return teeth * PITCH_MM / math.pi


def outside_dia(teeth: int) -> float:
    return pitch_dia(teeth) - PD_MINUS_OD_MM


def root_dia(teeth: int) -> float:
    return outside_dia(teeth) - 2 * TOOTH_HEIGHT_MM


def open_belt_length(c: float, d: float, big: float) -> float:
    """Pitch length (mm) of an open two-pulley belt, exact form."""
    beta = math.asin((big - d) / (2 * c))
    span = math.sqrt(c**2 - ((big - d) / 2) ** 2)
    return 2 * span + (math.pi / 2) * (big + d) + beta * (big - d)


def center_for_length(length: float, d: float, big: float) -> float:
    """Centre distance (mm) for a given belt pitch length, by bisection on the exact form."""
    lo, hi = (big - d) / 2 + 1e-6, length / 2
    for _ in range(200):
        mid = (lo + hi) / 2
        if open_belt_length(mid, d, big) < length:
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2


def wrap_small_deg(c: float, d: float, big: float) -> float:
    return 180.0 - 2 * math.degrees(math.asin((big - d) / (2 * c)))


def idler_extra_length(delta: float, span: float, frac: float = 0.5) -> float:
    """Extra belt path (mm) when a backside idler pushes one strand sideways by `delta`.

    Straight-segment approximation: ignores the wrap around the idler itself and the
    small change of wrap on the pulleys. Good enough for travel sizing (delta << span).
    """
    a, b = frac * span, (1 - frac) * span
    return math.hypot(a, delta) + math.hypot(b, delta) - span


def idler_deflection_for(extra: float, span: float, frac: float = 0.5) -> float:
    lo, hi = 0.0, span / 2
    for _ in range(200):
        mid = (lo + hi) / 2
        if idler_extra_length(mid, span, frac) < extra:
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2


# ---------------------------------------------------------------------------
# Inputs
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Bearing:
    name: str
    bore: float  # mm
    od: float  # mm
    width: float  # mm
    c_dyn_n: float  # N, basic dynamic load rating (SOURCED)
    c0_n: float  # N, basic static load rating (SOURCED)
    source: str


@dataclass(frozen=True)
class Drive:
    key: str
    title: str
    driver_teeth: int
    driven_teeth: int
    width_mm: int
    belt_teeth: int  # stock belt, pitch length = teeth x 5 mm
    belt_part: str
    driver_part: str
    driven_part: str
    stub_dia: float  # mm, axle the small pulley spins on
    bearing: Bearing  # two of these inside the small pulley
    # Actuator-output (= small pulley) torques from the torque sizing, ESTIMATES, Nm.
    torque_cont: float
    torque_peak: float
    idler_od: float  # mm, backside idler sleeve OD (design choice; check belt maker's minimum)
    model_center: float  # mm, the link length in model/poise_arm.toml (should match c_nominal)


SKF_61804 = Bearing("SKF 61804-2RS1 (6804-2RS)", 20, 32, 7, 4030, 2320, "rs_61804")
SKF_61803 = Bearing("SKF 61803-2RS1 (6803-2RS)", 17, 26, 5, 2030, 1270, "rs_61803")



def _model_and_sizing():
    """Shared arm model (teeth, widths, link lengths) and the torque sizing run on it."""
    sys.path.insert(0, os.path.join(REPO, "software", "src"))
    sys.path.insert(0, os.path.join(REPO, "analysis", "sizing"))
    import poise_sizing  # noqa: E402  (also puts software/src on the path)
    from poise.params import load_arm_params  # noqa: E402

    model = load_arm_params()
    res = poise_sizing.run(poise_sizing.copy.deepcopy(poise_sizing.DEFAULT_PARAMS))
    acts = {a["actuator"]: a for a in res["actuators"]}
    return model, acts


def build_drives() -> tuple[Drive, Drive]:
    """Belt drives with teeth, widths and link lengths from model/poise_arm.toml and the
    actuator torques from analysis/sizing (re-run on the same model). Part numbers are
    this script's picks; a check below stops them drifting from the model's teeth."""
    model, acts = _model_and_sizing()
    b, g = model.belts, model.geometry
    j2 = acts["J2 elbow drive (at shoulder)"]
    j3 = acts["J3 wrist drive (at elbow)"]
    drives = (
        Drive(
            key="belt1",
            title="Belt 1: shoulder (J2 drive) -> elbow",
            driver_teeth=int(b["drive2_teeth"]),
            driven_teeth=int(b["driven2_teeth"]),
            width_mm=int(b["width_mm"][0]),
            belt_teeth=int(b["belt_teeth"][0]),
            belt_part="Gates PowerGrip HTD 1000-5M-25",
            driver_part="Optibelt ZRS 305M25 (steel, pilot bore), bored out for bearings",
            driven_part="Optibelt ZRS 605M25 (aluminium, pilot bore)",
            stub_dia=20.0,
            bearing=SKF_61804,
            torque_cont=j2["continuous_req"],
            torque_peak=j2["peak_req"],
            idler_od=40.0,
            model_center=g.link1 * 1000,
        ),
        Drive(
            key="belt2",
            title="Belt 2: elbow (J3 drive) -> wrist",
            driver_teeth=int(b["drive3_teeth"]),
            driven_teeth=int(b["driven3_teeth"]),
            width_mm=int(b["width_mm"][1]),
            belt_teeth=int(b["belt_teeth"][1]),
            belt_part="Gates PowerGrip HTD 800-5M-09",
            driver_part="Optibelt ZRS 245M9 (steel, pilot bore), bored out for bearings",
            driven_part="Optibelt ZRS 485M9 (aluminium, pilot bore)",
            stub_dia=17.0,
            bearing=SKF_61803,
            torque_cont=j3["continuous_req"],
            torque_peak=j3["peak_req"],
            idler_od=32.0,
            model_center=g.link2 * 1000,
        ),
    )
    # The part numbers encode teeth, width and belt length: refuse to run if the model moved.
    expect = ((30, 60, 25, 200), (24, 48, 9, 160))
    for d, e in zip(drives, expect, strict=True):
        got = (d.driver_teeth, d.driven_teeth, d.width_mm, d.belt_teeth)
        if got != e:
            raise SystemExit(
                f"{d.key}: model/poise_arm.toml has {got} but the part numbers here are for {e}. "
                "Pick new parts in DRIVES and update this check."
            )
    return drives


DRIVES = build_drives()

# Belt tensile stiffness. SOURCED: Gates "Synchronous Belt Data Summary" (17611-T 3/07)
# lists 86,000 lb/in/in for 1 in wide 5M PowerGrip HTD (force per unit strain), i.e.
# 86,000 lbf x 4.448 / 25.4 mm = 15.06 kN per unit strain per mm of width. This is the
# free-span (cord) stiffness. Tooth/mesh compliance is NOT included, so real drive
# stiffness is lower by an amount only the test stand can tell.
CSP_GATES_N_PER_MM = 86000 * LBF / INCH_MM
# What the force-control sim assumed (software/src/poise/sim/params.py): 8 kN/mm. ASSUMED.
CSP_SIM_N_PER_MM = 8000.0
# Recommended working (tight-side) tension. SOURCED, same Gates summary: 102 lb for 1 in
# wide 5M PowerGrip HTD, scaled directly with width.
T_WORK_N_PER_MM = 102 * LBF / INCH_MM

# Pre-tension rule. Gates "Timing belt theory" white paper: slack-side tension should be
# 10-30 % of the effective tension. The joint torque reverses, so EITHER strand can be the
# slack one: Ti = Te/2 + SLACK_FRACTION x Te at peak torque keeps both strands taut.
SLACK_FRACTION = 0.20  # ASSUMED, middle of the 10-30 % band

# Belt pitch-length tolerance. ASSUMED +/-0.5 mm for 800-1000 mm belts: check the
# belt maker's tolerance table before machining the idler slot.
BELT_LENGTH_TOL_MM = 0.5
INSTALL_CLEARANCE_MM = 0.5  # ASSUMED: slack to slip the shortest belt on with the idler backed off
IDLER_FRACTION = 0.5  # ASSUMED: idler at mid-span of one strand

# Cycloidal stiffness assumed by the force sim (N m/rad at gearbox output). ASSUMED there.
GEARBOX_STIFFNESS = {"belt1": 3000.0, "belt2": 1500.0}

SOURCES = {
    "gates_data_summary": (
        "Gates Synchronous Belt Data Summary 17611-T (tensile modulus, working tension)",
        "https://fab.cba.mit.edu/classes/865.21/topics/mechanical_design/reference/"
        "BeltTensileProperties.pdf",
    ),
    "gates_theory": (
        "Gates Mectrol, Timing Belt Theory white paper (pre-tension, stiffness model)",
        "https://gates.com/content/dam/documents-library/whitepapers/"
        "timing-belt-theory-white-paper.pdf",
    ),
    "rs_61804": (
        "SKF 61804-2RS1 at RS: C 4.03 kN, C0 2.32 kN, 20x32x7",
        "https://uk.rs-online.com/web/p/ball-bearings/2850582",
    ),
    "rs_61803": (
        "SKF 61803-2RS1 at RS: C 2.03 kN, C0 1.27 kN, 17x26x5",
        "https://uk.rs-online.com/web/p/ball-bearings/2850560",
    ),
}


# ---------------------------------------------------------------------------
# Calculations
# ---------------------------------------------------------------------------
def analyse(drive: Drive, csp: float = CSP_GATES_N_PER_MM) -> dict:
    d, big = pitch_dia(drive.driver_teeth), pitch_dia(drive.driven_teeth)
    ratio = drive.driven_teeth / drive.driver_teeth
    belt_len = drive.belt_teeth * PITCH_MM
    c_belt = center_for_length(belt_len, d, big)

    # Nominal centre: the shortest belt in tolerance slips on with INSTALL_CLEARANCE
    # of slack when the idler is backed off.
    c_nom = center_for_length(belt_len - BELT_LENGTH_TOL_MM - INSTALL_CLEARANCE_MM, d, big)
    beta = math.asin((big - d) / (2 * c_nom))
    span = math.sqrt(c_nom**2 - ((big - d) / 2) ** 2)
    wrap = wrap_small_deg(c_nom, d, big)
    teeth_in_mesh = drive.driver_teeth * wrap / 360

    # Tensions
    r_small = d / 2000  # m
    te_peak = drive.torque_peak / r_small
    te_cont = drive.torque_cont / r_small
    ti = te_peak * (0.5 + SLACK_FRACTION)
    t1_peak, t2_peak = ti + te_peak / 2, ti - te_peak / 2
    t_allow = T_WORK_N_PER_MM * drive.width_mm

    # Hub load on each pulley (vector sum of both strands); same on both pulleys.
    def hub(t1, t2):
        return math.hypot((t1 + t2) * math.cos(beta), (t1 - t2) * math.sin(beta))

    hub_static = hub(ti, ti)
    hub_peak = hub(t1_peak, t2_peak)

    # Idler travel. Elongation to reach Ti uses the softer (sim) stiffness so the slot
    # is long enough even if the real belt is softer than the catalogue cord value.
    stretch = ti * belt_len / (CSP_SIM_N_PER_MM * drive.width_mm)
    extra_min = INSTALL_CLEARANCE_MM + stretch
    extra_max = 2 * BELT_LENGTH_TOL_MM + INSTALL_CLEARANCE_MM + stretch
    delta_min = idler_deflection_for(extra_min, span, IDLER_FRACTION)
    delta_max = idler_deflection_for(extra_max, span, IDLER_FRACTION)
    theta = math.atan(delta_max / (IDLER_FRACTION * span)) + math.atan(
        delta_max / ((1 - IDLER_FRACTION) * span)
    )
    idler_load_peak = t1_peak * 2 * math.sin(theta / 2)

    # Bearings in the small pulley: two, belt centred between them (equal split).
    # The pulley also takes the gearbox output bolted to its face; a 1.5 factor covers
    # an off-centre belt plane and misalignment (ASSUMED).
    p_bearing = 1.5 * hub_peak / 2
    s0 = drive.bearing.c0_n / p_bearing
    l10_mrev = (drive.bearing.c_dyn_n / p_bearing) ** 3

    # Wall left under the teeth when the small pulley is bored to the bearing OD.
    wall = (root_dia(drive.driver_teeth) - drive.bearing.od) / 2

    # Stiffness. Gates model: strands act in parallel, k = csp b (1/L1 + 1/L2);
    # rotational stiffness at a pulley = k r^2. Both strands ~ the free span here
    # (the idler splits one strand but its two pieces are in series = same length).
    span_m = span / 1000
    k_lin = csp * drive.width_mm * (2 / span_m)  # N/m
    r_big = big / 2000
    k_joint_belt = k_lin * r_big**2  # N m/rad at the driven (joint) pulley
    k_gb_at_joint = GEARBOX_STIFFNESS[drive.key] * ratio**2  # gearbox seen through the belt
    k_joint_total = 1 / (1 / k_joint_belt + 1 / k_gb_at_joint)
    joint_torque_peak = drive.torque_peak * ratio
    stretch_deg = math.degrees(joint_torque_peak / k_joint_belt)

    # Catalogue rating (from the sizing script's ContiTech table)
    rated = _rated_torque(drive.driver_teeth, drive.width_mm)

    return {
        "key": drive.key,
        "title": drive.title,
        "ratio": ratio,
        "driver_pd": d,
        "driver_od": outside_dia(drive.driver_teeth),
        "driver_root": root_dia(drive.driver_teeth),
        "driven_pd": big,
        "driven_od": outside_dia(drive.driven_teeth),
        "belt_length": belt_len,
        "c_belt_only": c_belt,
        "c_nominal": c_nom,
        "model_center": drive.model_center,
        "free_span": span,
        "wrap_small_deg": wrap,
        "teeth_in_mesh": teeth_in_mesh,
        "rated_torque": rated,
        "rating_over_peak": rated / drive.torque_peak,
        "te_cont": te_cont,
        "te_peak": te_peak,
        "ti": ti,
        "t1_peak": t1_peak,
        "t2_peak": t2_peak,
        "t_allow": t_allow,
        "t1_over_allow": t1_peak / t_allow,
        "hub_static": hub_static,
        "hub_peak": hub_peak,
        "stretch_to_ti": stretch,
        "idler_delta_min": delta_min,
        "idler_delta_max": delta_max,
        "idler_load_peak": idler_load_peak,
        "bearing_load_each": p_bearing,
        "bearing_s0": s0,
        "bearing_l10_mrev": l10_mrev,
        "wall_under_teeth": wall,
        "csp": csp,
        "k_lin_n_per_mm": k_lin / 1000,
        "k_joint_belt": k_joint_belt,
        "k_gb_at_joint": k_gb_at_joint,
        "k_joint_total": k_joint_total,
        "joint_torque_peak": joint_torque_peak,
        "stretch_deg_at_peak": stretch_deg,
    }


def sim_assumed_joint_stiffness(width_mm: float, span_m: float) -> float:
    """Belt stiffness of the first sizing's belts (20T -> 40T) with the sim's EA:
    2 EA w / span x r^2, 40T driven pulley. Kept for comparison only."""
    r = pitch_dia(40) / 2000
    return 2 * CSP_SIM_N_PER_MM * width_mm / span_m * r**2


def _rated_torque(teeth: int, width: int) -> float:
    sys.path.insert(0, os.path.join(REPO, "analysis", "sizing"))
    from poise_sizing import htd5m_rated_torque  # noqa: E402

    return htd5m_rated_torque(teeth, width)


def coupling_examples(drives=DRIVES) -> dict:
    """Coupling matrix and worked examples from software/src/poise/coupling.py."""
    sys.path.insert(0, os.path.join(REPO, "software", "src"))
    import numpy as np  # noqa: E402
    from poise.coupling import BeltCoupling  # noqa: E402

    b1, b2 = drives
    bc = BeltCoupling.from_teeth(b1.driver_teeth, b1.driven_teeth, b2.driver_teeth, b2.driven_teeth)
    m = bc.matrix()
    # Order: rail, turret, shoulder, elbow, wrist (actuator angles in, joint angles out)
    move_j1 = m @ np.array([0, 0, math.radians(10), 0, 0])
    # Joint torques -> actuator torques: hold elbow 12.6 Nm, wrist 3.1 Nm at the joints
    tau_joint = np.array([0, 0, 0, b1.torque_peak * 2, b2.torque_peak * 2])
    tau_act = bc.joint_torque_to_actuator(tau_joint)
    return {
        "k2": bc.k2,
        "k3": bc.k3,
        "matrix": m.tolist(),
        "move_j1_10deg_joint_deg": [math.degrees(v) for v in move_j1],
        "tau_joint": tau_joint.tolist(),
        "tau_actuator": tau_act.tolist(),
    }


# ---------------------------------------------------------------------------
# CAD parameters
# ---------------------------------------------------------------------------
def cad_parameters(results: list[dict], drives=DRIVES) -> list[dict]:
    """CAD parameters (Name, Unit, Expression, Comment) for cad/solidworks/make_equations.py.

    Teeth counts drive everything else through expressions, so changing a tooth count
    in the CAD updates the pitch circles. Centre distances are values (from this script)
    because the CAD has no solver for the belt-length equation.
    """
    rows = [
        {"Name": "htd_pitch", "Unit": "mm", "Expression": "5 mm", "Comment": "HTD 5M pitch"},
        {
            "Name": "htd_pd_od",
            "Unit": "mm",
            "Expression": f"{PD_MINUS_OD_MM} mm",
            "Comment": "PD minus OD, HTD 5M (Optibelt catalogue)",
        },
        {
            "Name": "htd_tooth_h",
            "Unit": "mm",
            "Expression": f"{TOOTH_HEIGHT_MM} mm",
            "Comment": "belt tooth height, approx. root = OD - 2h",
        },
    ]
    for drv, res in zip(drives, results, strict=True):
        p = "b1" if drv.key == "belt1" else "b2"
        rows += [
            {
                "Name": f"{p}_z_drive",
                "Unit": "",
                "Expression": str(drv.driver_teeth),
                "Comment": f"{drv.title}: small pulley teeth",
            },
            {
                "Name": f"{p}_z_driven",
                "Unit": "",
                "Expression": str(drv.driven_teeth),
                "Comment": "joint pulley teeth",
            },
            {
                "Name": f"{p}_width",
                "Unit": "mm",
                "Expression": f"{drv.width_mm} mm",
                "Comment": "belt width",
            },
            {
                "Name": f"{p}_face",
                "Unit": "mm",
                "Expression": f"{p}_width + 2 mm",
                "Comment": "pulley tooth face, belt + 2 mm (check pulley drawing)",
            },
            {
                "Name": f"{p}_pd_drive",
                "Unit": "mm",
                "Expression": f"{p}_z_drive * htd_pitch / PI",
                "Comment": "pitch dia, small",
            },
            {
                "Name": f"{p}_pd_driven",
                "Unit": "mm",
                "Expression": f"{p}_z_driven * htd_pitch / PI",
                "Comment": "pitch dia, joint",
            },
            {
                "Name": f"{p}_od_drive",
                "Unit": "mm",
                "Expression": f"{p}_pd_drive - htd_pd_od",
                "Comment": "outside dia, small",
            },
            {
                "Name": f"{p}_od_driven",
                "Unit": "mm",
                "Expression": f"{p}_pd_driven - htd_pd_od",
                "Comment": "outside dia, joint",
            },
            {
                "Name": f"{p}_root_drive",
                "Unit": "mm",
                "Expression": f"{p}_od_drive - 2 * htd_tooth_h",
                "Comment": "approx. groove-bottom dia, small",
            },
            {
                "Name": f"{p}_belt_len",
                "Unit": "mm",
                "Expression": f"{drv.belt_teeth * 5} mm",
                "Comment": drv.belt_part,
            },
            {
                "Name": f"{p}_center",
                "Unit": "mm",
                "Expression": f"{res['c_nominal']:.2f} mm",
                "Comment": "nominal joint-to-joint distance (= link length), from script",
            },
            {
                "Name": f"{p}_stub_dia",
                "Unit": "mm",
                "Expression": f"{drv.stub_dia:g} mm",
                "Comment": "stub axle under the small pulley",
            },
            {
                "Name": f"{p}_brg_od",
                "Unit": "mm",
                "Expression": f"{drv.bearing.od:g} mm",
                "Comment": f"{drv.bearing.name}, two per pulley",
            },
            {
                "Name": f"{p}_brg_w",
                "Unit": "mm",
                "Expression": f"{drv.bearing.width:g} mm",
                "Comment": "bearing width",
            },
            {
                "Name": f"{p}_idler_od",
                "Unit": "mm",
                "Expression": f"{drv.idler_od:g} mm",
                "Comment": "backside idler sleeve OD (check belt maker's minimum)",
            },
            {
                "Name": f"{p}_idler_travel",
                "Unit": "mm",
                "Expression": f"{math.ceil(res['idler_delta_max'] + 3):g} mm",
                "Comment": "idler slot travel, calc. max deflection + 3 mm",
            },
        ]
    return rows


# ---------------------------------------------------------------------------
# Optional force-control sim check
# ---------------------------------------------------------------------------
def sim_check(results: list[dict]) -> list[dict]:
    """Baseline sweep with the sim's assumed belts vs this design's geometry."""
    sys.path.insert(0, os.path.join(REPO, "software", "src"))
    from dataclasses import replace

    from poise.sim import (
        AdmittanceController,
        ForcePIController,
        ImpedanceController,
        Scenario,
        assumed_parameters,
        run,
    )
    from poise.sim.simulate import metrics

    base = assumed_parameters()  # already this design's teeth and widths (model/poise_arm.toml)
    r1, r2 = results
    design_tr = replace(
        base.transmission,
        belt_span=(r1["free_span"] / 1000, r2["free_span"] / 1000),
        driven_pulley_radius=(r1["driven_pd"] / 2000, r2["driven_pd"] / 2000),
    )
    first_sizing_tr = replace(
        base.transmission,
        belt_span=(0.38, 0.30),
        driven_pulley_radius=(pitch_dia(40) / 2000, pitch_dia(40) / 2000),
    )
    cases = {
        "first sizing belts (40T driven, EA 8 kN/mm)": replace(base, transmission=first_sizing_tr),
        "this design, EA 8 kN/mm (sim's guess)": replace(base, transmission=design_tr),
        "this design, EA 15.06 kN/mm (Gates cord)": replace(
            base, transmission=replace(design_tr, belt_ea_per_mm=CSP_GATES_N_PER_MM)
        ),
    }
    rows = []
    for name, p in cases.items():
        kb = p.transmission.belt_joint_stiffness()
        for cname, cls in (
            ("force_pi", ForcePIController),
            ("impedance", ImpedanceController),
            ("admittance", AdmittanceController),
        ):
            sc = Scenario()
            m = metrics(run(p, cls(p), sc), sc)
            rows.append(
                {
                    "case": name,
                    "controller": cname,
                    "k_belt_elbow": kb[0],
                    "k_belt_wrist": kb[1],
                    "rms_err_N": m.get("rms_error_n"),
                    "max_err_N": m.get("max_abs_error_n"),
                }
            )
    return rows


# ---------------------------------------------------------------------------
# Output
# ---------------------------------------------------------------------------
def write_report(results, coupling, out_dir, sim_rows=None):
    os.makedirs(out_dir, exist_ok=True)
    lines = []
    w = lines.append
    w("# POISE belt drive results (generated)")
    w("")
    w("> Generated by `analysis/belts/poise_belt_drives.py`. Every number is **calculated**.")
    w("> Inputs are catalogue data (sourced), torque-sizing estimates and stated assumptions.")
    w("> Nothing here is measured.")
    w("")
    rows = [
        ("Ratio (driven / driver)", "ratio", "{:.2f}"),
        ("Small pulley pitch Ø (mm)", "driver_pd", "{:.2f}"),
        ("Small pulley OD (mm)", "driver_od", "{:.2f}"),
        ("Small pulley approx. root Ø (mm)", "driver_root", "{:.2f}"),
        ("Joint pulley pitch Ø (mm)", "driven_pd", "{:.2f}"),
        ("Joint pulley OD (mm)", "driven_od", "{:.2f}"),
        ("Belt pitch length (mm)", "belt_length", "{:.0f}"),
        ("Centre distance, belt alone (mm)", "c_belt_only", "{:.2f}"),
        ("Nominal centre distance with idler (mm)", "c_nominal", "{:.2f}"),
        ("Link length in model/poise_arm.toml (mm)", "model_center", "{:.1f}"),
        ("Free span (mm)", "free_span", "{:.1f}"),
        ("Wrap on small pulley (deg)", "wrap_small_deg", "{:.1f}"),
        ("Teeth in mesh, small pulley", "teeth_in_mesh", "{:.1f}"),
        ("Catalogue rating at small pulley (Nm)", "rated_torque", "{:.2f}"),
        ("Rating / peak torque (need >= 1.5)", "rating_over_peak", "{:.2f}"),
        ("Effective pull, continuous (N)", "te_cont", "{:.0f}"),
        ("Effective pull, peak (N)", "te_peak", "{:.0f}"),
        ("Installed tension per strand Ti (N)", "ti", "{:.0f}"),
        ("Tight side at peak (N)", "t1_peak", "{:.0f}"),
        ("Slack side at peak (N)", "t2_peak", "{:.0f}"),
        ("Recommended working tension (N)", "t_allow", "{:.0f}"),
        ("Tight side / working tension", "t1_over_allow", "{:.2f}"),
        ("Hub load, installed (N)", "hub_static", "{:.0f}"),
        ("Hub load, at peak (N)", "hub_peak", "{:.0f}"),
        ("Belt elongation to reach Ti (mm)", "stretch_to_ti", "{:.2f}"),
        ("Idler deflection, min (mm)", "idler_delta_min", "{:.1f}"),
        ("Idler deflection, max (mm)", "idler_delta_max", "{:.1f}"),
        ("Idler load at peak (N)", "idler_load_peak", "{:.0f}"),
        ("Load per small-pulley bearing, x1.5 (N)", "bearing_load_each", "{:.0f}"),
        ("Bearing static safety C0/P", "bearing_s0", "{:.1f}"),
        ("Bearing L10 (million rev)", "bearing_l10_mrev", "{:.0f}"),
        ("Wall under teeth when bored for bearings (mm)", "wall_under_teeth", "{:.2f}"),
        ("Linear belt stiffness, both strands (N/mm)", "k_lin_n_per_mm", "{:.0f}"),
        ("Belt stiffness at the joint (N m/rad)", "k_joint_belt", "{:.0f}"),
        ("Gearbox stiffness seen at the joint (N m/rad, sim's guess)", "k_gb_at_joint", "{:.0f}"),
        ("Belt + gearbox at the joint (N m/rad)", "k_joint_total", "{:.0f}"),
        ("Peak joint torque (Nm)", "joint_torque_peak", "{:.2f}"),
        ("Belt wind-up at peak joint torque (deg)", "stretch_deg_at_peak", "{:.3f}"),
    ]
    w("| Quantity | " + " | ".join(r["title"] for r in results) + " |")
    w("|---|" + "---|" * len(results))
    for label, key, fmt in rows:
        w(f"| {label} | " + " | ".join(fmt.format(r[key]) for r in results) + " |")
    w("")
    w(
        f"Belt stiffness uses the Gates cord value {CSP_GATES_N_PER_MM:.0f} N per unit strain per "
        "mm width and leaves out tooth/mesh compliance, so it is an upper bound."
    )
    w(
        f"Pre-tension: Ti = Te/2 + {SLACK_FRACTION:.2f} Te at peak (slack side stays at "
        f"{SLACK_FRACTION:.0%} of Te whichever way the torque acts)."
    )
    w("")
    w("## Coupling (from `poise.coupling.BeltCoupling`)")
    w("")
    w(
        f"k2 = {coupling['k2']:.3f}, k3 = {coupling['k3']:.3f}. joint = M @ actuator, order "
        "(rail, turret, shoulder, elbow, wrist):"
    )
    w("")
    w("```")
    for row in coupling["matrix"]:
        w("  ".join(f"{v:7.3f}" for v in row))
    w("```")
    j = coupling["move_j1_10deg_joint_deg"]
    w("")
    w(
        f"Shoulder actuator +10° with the other actuators held: shoulder {j[2]:+.2f}°, "
        f"elbow {j[3]:+.2f}°, wrist {j[4]:+.2f}°."
    )
    t = coupling["tau_actuator"]
    tj = coupling["tau_joint"]
    w(
        f"Holding {tj[3]:.2f} Nm at the elbow and {tj[4]:.2f} Nm "
        f"at the wrist needs actuator torques shoulder {t[2]:+.2f}, elbow drive {t[3]:+.2f}, "
        f"wrist drive {t[4]:+.2f} Nm (tau_act = M^T tau_joint)."
    )
    if sim_rows:
        w("")
        w("## Force-control sim check (SIMULATION, assumed parameters)")
        w("")
        w(
            "| Case | Controller | Belt k elbow (N m/rad) | Belt k wrist (N m/rad) "
            "| RMS err (N) | Max err (N) |"
        )
        w("|---|---|---|---|---|---|")
        for r in sim_rows:
            w(
                f"| {r['case']} | {r['controller']} | {r['k_belt_elbow']:.0f} "
                f"| {r['k_belt_wrist']:.0f} "
                f"| {_fmt(r['rms_err_N'])} | {_fmt(r['max_err_N'])} |"
            )
    w("")
    w("## Sources")
    w("")
    for title, url in SOURCES.values():
        w(f"- [{title}]({url})")
    with open(os.path.join(out_dir, "belt_drive_results.md"), "w") as f:
        f.write("\n".join(lines) + "\n")

    with open(os.path.join(out_dir, "belt_drives.csv"), "w", newline="") as f:
        keys = [k for k in results[0] if k not in ("title",)]
        wr = csv.writer(f)
        wr.writerow(["quantity"] + [r["key"] for r in results])
        for k in keys[1:]:
            wr.writerow([k] + [_num(r[k]) for r in results])

    with open(os.path.join(out_dir, "cad_parameters.csv"), "w", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=["Name", "Unit", "Expression", "Comment"])
        wr.writeheader()
        wr.writerows(cad_parameters(results))

    with open(os.path.join(out_dir, "inputs_used.json"), "w") as f:
        json.dump(
            {
                "drives": [asdict(d) for d in DRIVES],
                "csp_gates_n_per_mm": CSP_GATES_N_PER_MM,
                "csp_sim_n_per_mm": CSP_SIM_N_PER_MM,
                "t_work_n_per_mm": T_WORK_N_PER_MM,
                "slack_fraction": SLACK_FRACTION,
                "belt_length_tol_mm": BELT_LENGTH_TOL_MM,
                "install_clearance_mm": INSTALL_CLEARANCE_MM,
                "idler_fraction": IDLER_FRACTION,
                "gearbox_stiffness": GEARBOX_STIFFNESS,
            },
            f,
            indent=2,
        )
    if sim_rows:
        with open(os.path.join(out_dir, "sim_check.csv"), "w", newline="") as f:
            wr = csv.DictWriter(f, fieldnames=list(sim_rows[0]))
            wr.writeheader()
            wr.writerows(sim_rows)


def _fmt(v):
    return "n/a" if v is None or (isinstance(v, float) and not math.isfinite(v)) else f"{v:.2f}"


def _num(v):
    return f"{v:.4g}" if isinstance(v, float) else v


def plot(results, out_dir):
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed, skipping plots", file=sys.stderr)
        return
    matplotlib.rcParams["svg.hashsalt"] = "poise"
    matplotlib.rcParams["font.size"] = 9
    text, text2, grid = "#191919", "#666666", "#e6e6e6"
    belt_c, pulley_c, idler_c = "#257de0", "#191919", "#f47230"

    # Layout drawing
    fig, axes = plt.subplots(2, 1, figsize=(8.5, 4.6))
    for ax, drv, r in zip(axes, DRIVES, results, strict=True):
        c = r["c_nominal"]
        rs, rb = r["driver_pd"] / 2, r["driven_pd"] / 2
        beta = math.asin((rb - rs) / c)
        th = [i * 2 * math.pi / 200 for i in range(201)]
        for x0, rad, ls in ((0, rs, "-"), (c, rb, "-")):
            ax.plot(
                [x0 + rad * math.cos(t) for t in th],
                [rad * math.sin(t) for t in th],
                color=pulley_c,
                lw=1.0,
                ls=ls,
            )
            ax.plot([x0], [0], marker="+", color=pulley_c, ms=8)
        # bearings inside small pulley, stub
        bo = drv.bearing.od / 2
        ax.plot(
            [bo * math.cos(t) for t in th],
            [bo * math.sin(t) for t in th],
            color=text2,
            lw=0.8,
            ls="--",
        )
        # strands: upper straight, lower pushed by idler at mid-span
        ang = math.pi / 2 + beta
        p_s_up = (rs * math.cos(ang), rs * math.sin(ang))
        p_b_up = (c + rb * math.cos(ang), rb * math.sin(ang))
        ax.plot([p_s_up[0], p_b_up[0]], [p_s_up[1], p_b_up[1]], color=belt_c, lw=2)
        p_s_dn = (rs * math.cos(-ang), rs * math.sin(-ang))
        p_b_dn = (c + rb * math.cos(-ang), rb * math.sin(-ang))
        mid = ((p_s_dn[0] + p_b_dn[0]) / 2, (p_s_dn[1] + p_b_dn[1]) / 2)
        dmax = r["idler_delta_max"]
        bend = (mid[0], mid[1] + dmax)
        ax.plot(
            [p_s_dn[0], bend[0], p_b_dn[0]], [p_s_dn[1], bend[1], p_b_dn[1]], color=belt_c, lw=2
        )
        ri = drv.idler_od / 2
        ax.plot(
            [bend[0] + ri * math.cos(t) for t in th],
            [bend[1] - ri + ri * math.sin(t) for t in th],
            color=idler_c,
            lw=1.2,
        )
        ax.annotate(
            "",
            xy=(bend[0] + ri + 6, bend[1] - ri),
            xytext=(bend[0] + ri + 6, mid[1] - ri),
            arrowprops=dict(arrowstyle="<->", color=idler_c, lw=0.8),
        )
        ax.text(
            bend[0] + ri + 10,
            bend[1] - ri - dmax / 2 - 3,
            f"idler travel ≈{math.ceil(dmax + 3)} mm",
            color=text2,
            fontsize=8,
        )
        ax.annotate(
            "",
            xy=(0, rb + 14),
            xytext=(c, rb + 14),
            arrowprops=dict(arrowstyle="<->", color=text2, lw=0.8),
        )
        ax.text(
            c / 2,
            rb + 18,
            f"C = {c:.1f} mm  ({drv.belt_part})",
            ha="center",
            color=text,
            fontsize=8,
        )
        ax.text(
            0,
            -rb - 22,
            f"{drv.driver_teeth}T, PD {r['driver_pd']:.1f}\n"
            f"2x {drv.bearing.name.split(' (')[1][:-1]} on Ø{drv.stub_dia:g} stub",
            ha="center",
            va="top",
            fontsize=8,
            color=text,
        )
        ax.text(
            c,
            -rb - 6,
            f"{drv.driven_teeth}T, PD {r['driven_pd']:.1f}",
            ha="center",
            va="top",
            fontsize=8,
            color=text,
        )
        ax.set_title(
            f"{drv.title}, {drv.width_mm} mm HTD 5M, ratio {r['ratio']:.0f}:1",
            loc="left",
            fontsize=9,
            color=text,
        )
        ax.set_aspect("equal")
        ax.set_xlim(-60, c + 90)
        ax.set_ylim(-rb - 50, rb + 30)
        ax.axis("off")
    fig.text(
        0.01,
        0.01,
        "Calculated layout to scale (mm). Idler shown at max travel. Not a CAD drawing.",
        fontsize=7,
        color=text2,
    )
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(os.path.join(out_dir, "belt_layout.svg"))
    plt.close(fig)

    # Stiffness comparison
    fig, ax = plt.subplots(figsize=(6.5, 3.0))
    labels = ["Elbow (belt 1)", "Wrist (belt 2)"]
    sim_vals = [sim_assumed_joint_stiffness(25, 0.38), sim_assumed_joint_stiffness(9, 0.30)]
    des8 = [r["k_joint_belt"] * CSP_SIM_N_PER_MM / r["csp"] for r in results]
    des15 = [r["k_joint_belt"] for r in results]
    series = [
        ("First sizing belts (40T, EA 8 kN/mm)", sim_vals, "#84b9f3"),
        ("This design, EA 8 kN/mm", des8, "#257de0"),
        ("This design, Gates cord 15.1 kN/mm (upper bound)", des15, "#0e3d7e"),
    ]
    h = 0.25
    for i, (name, vals, col) in enumerate(series):
        ys = [j + (i - 1) * h for j in range(2)]
        ax.barh(ys, vals, height=h - 0.03, color=col, label=name)
        for y, v in zip(ys, vals, strict=True):
            ax.text(v + 60, y, f"{v:,.0f}", va="center", fontsize=8, color=text)
    ax.set_yticks(range(2), labels)
    ax.invert_yaxis()
    ax.set_xlabel("Belt stiffness at the joint (N m/rad), calculated", color=text2)
    ax.grid(axis="x", color=grid)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.legend(frameon=False, fontsize=7.5, loc="lower right")
    ax.set_xlim(0, max(des15) * 1.2)
    fig.text(
        0.01,
        0.01,
        "Calculated, not measured. Tooth/mesh compliance not included.",
        fontsize=7,
        color=text2,
    )
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(os.path.join(out_dir, "belt_stiffness.svg"))
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--out", default=os.path.join(HERE, "output"))
    ap.add_argument("--no-plots", action="store_true")
    ap.add_argument("--sim", action="store_true", help="also run the force-control sim check")
    a = ap.parse_args(argv)
    results = [analyse(d) for d in DRIVES]
    coupling = coupling_examples()
    sim_rows = sim_check(results) if a.sim else None
    if not a.sim:
        prev = os.path.join(a.out, "sim_check.csv")
        if os.path.exists(prev):  # keep the last sim check in the report
            with open(prev) as f:
                sim_rows = [
                    {k: (float(v) if k not in ("case", "controller") else v) for k, v in r.items()}
                    for r in csv.DictReader(f)
                ]
    write_report(results, coupling, a.out, sim_rows)
    if not a.no_plots:
        plot(results, a.out)
    for r in results:
        print(
            f"{r['title']}: C {r['c_nominal']:.1f} mm, Ti {r['ti']:.0f} N, "
            f"hub {r['hub_peak']:.0f} N, k_joint {r['k_joint_belt']:.0f} N m/rad"
        )


if __name__ == "__main__":
    main()
