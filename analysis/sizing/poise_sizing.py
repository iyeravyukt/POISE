#!/usr/bin/env python3
"""
POISE joint torque sizing, motor selection and belt checks.

Every number this script produces is CALCULATED from the parameters below.
The parameters themselves are ESTIMATES (nothing has been built or measured yet).
Geometry, masses and belts come from model/poise_arm.toml (the shared arm model).
Edit that file, or override any value in a JSON file passed with --params:

    python analysis/sizing/poise_sizing.py                      # defaults
    python analysis/sizing/poise_sizing.py --params my.json     # overrides
    python analysis/sizing/poise_sizing.py --dump-params > my.json

Model summary
-------------
* The arm (J1 shoulder, J2 elbow, J3 wrist) moves in a vertical plane. J0 turns
  that plane about a vertical axis, and the whole thing rides on a horizontal
  wall rail.
* Proximal belt drives are modelled exactly, not as plain joints:
    - The J2 drive actuator sits on the turret, on the J1 axis. Its output pulley
      (angle a2, turret frame) drives the elbow pulley through belt 1 with ratio r1
      (driven teeth / driver teeth):  q2 = (a2 - th1) / r1.
    - The J3 drive actuator sits on link 1 at the elbow. Its output pulley
      (angle a3, link-1 frame) drives the wrist pulley through belt 2 with ratio r2:
      q3 = (a3 - q2) / r2.
  Actuator torques come from the principle of virtual work: tau_i = dV/da_i for
  gravity, and J^T F for a tip force, with derivatives taken numerically in
  actuator coordinates. A side effect worth knowing: because the J2 motor's
  stator is on the turret, it carries part of the load the J1 motor would
  otherwise hold (the J1 actuator holds link 1 plus the distal mass as a point
  at the elbow, the J2 actuator holds link 2's moment about the elbow / r1).
* Worst case = maximum over a grid of poses of |gravity| + |worst-direction tip
  force| (+ inertia x acceleration for peak). That is deliberately conservative.

Outputs go to analysis/sizing/output/ (markdown report, CSV tables, plot).
"""
from __future__ import annotations

import argparse
import copy
import csv
import json
import math
import os
import sys

import numpy as np

G = 9.81
HERE = os.path.dirname(os.path.abspath(__file__))

# ---------------------------------------------------------------------------
# Parameters. ALL VALUES ARE ESTIMATES until CAD masses or measurements exist.
# Units: SI (m, kg, N, Nm, rad/s, rad/s^2) unless the key name says otherwise.
#
# Geometry, masses, belt teeth and the pose range come from the shared arm model
# model/poise_arm.toml (loaded through software/src/poise/params.py), so this
# script, the URDF, the force-control sim, the belt and the rail scripts all use
# the same numbers. Loads and drive assumptions below are this script's own.
# ---------------------------------------------------------------------------
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, "software", "src"))
from poise.params import load_arm_params  # noqa: E402

POSE_STEP_DEG = 5  # pose grid step for the sweep (about 110k poses)


def params_from_model(path=None):
    """The arm part of the sizing parameters, built from model/poise_arm.toml."""
    arm = load_arm_params(path)
    g = arm.geometry
    b = arm.belts

    def deg(lim):
        return [round(math.degrees(lim.lower), 6), round(math.degrees(lim.upper), 6), POSE_STEP_DEG]

    masses = {m.name: [m.kg, m.body, m.at] for m in arm.masses if m.body in ("link1", "link2", "tool")}
    rods = {m.name: m.length for m in arm.masses if m.shape == "rod"}
    base = {m.name: [m.kg, m.at] for m in arm.masses if m.body == "turret"}
    return {
        "_source": "model/poise_arm.toml",
        "geometry": {
            "L1": g.link1,          # shoulder (J1) to elbow (J2) axis
            "L2": g.link2,          # elbow (J2) to wrist (J3) axis
            "L_tool": g.tool,       # wrist axis to tool tip (load cell + holder + wand)
            "j0_to_j1_offset": g.shoulder_offset,  # horizontal offset of the J1 axis from the J0 axis
        },
        # name: [kg, body, distance along body from its proximal joint (m)]
        # body: "link1" (moves with th1), "link2" (moves with th2), "tool" (moves with th3)
        "masses": masses,
        # link structures treated as slender rods for rotary inertia about their CoM: name -> length
        "link_rod_inertia": rods,
        # carried by the turret, near the J0 axis: [kg, horizontal radius from J0 axis]
        "base_masses": base,
        # carriage plate, shelf, J0 actuator, rail blocks (kg): rail sizing only
        "carriage_and_j0_mass": round(arm.total_mass(("carriage",)), 9),
        "belts": {
            "r1": b["driven2_teeth"] / b["drive2_teeth"],  # belt 1 ratio, driven (elbow) / driver
            "r2": b["driven3_teeth"] / b["drive3_teeth"],  # belt 2 ratio, driven (wrist) / driver
            "driver_teeth_1": int(b["drive2_teeth"]),
            "driver_teeth_2": int(b["drive3_teeth"]),
            "width_mm_1": int(b["width_mm"][0]),
            "width_mm_2": int(b["width_mm"][1]),
            "center_distance_1": g.link1,
            "center_distance_2": g.link2,
            "service_factor": 1.5,  # applied on top of the catalogue rating (estimate)
        },
        "pose_range_deg": {
            "th1": deg(g.limits["shoulder"]),  # link 1 absolute angle from horizontal
            "q2": deg(g.limits["elbow"]),      # elbow relative angle
            "q3": deg(g.limits["wrist"]),      # wrist relative angle
        },
    }


DEFAULT_PARAMS = {
    "_note": "All values are estimates for early sizing. Replace with CAD masses as the design firms up.",
    **params_from_model(),
    "loads": {
        "contact_force": 20.0,           # max tip force (N), design assumption, adjustable
        "alpha_joint": {"J0": 5.0, "J1": 5.0, "J2": 5.0, "J3": 5.0},   # joint accel (rad/s^2)
        "omega_joint": {"J0": 1.5, "J1": 1.5, "J2": 1.5, "J3": 2.0},   # joint speed (rad/s)
        "rail_accel": 1.0,               # m/s^2
        "rail_speed": 0.25,              # m/s
        "rail_friction_coeff": 0.01,     # recirculating-ball guide, estimate
        "rail_pulley_teeth": 20,         # HTD 5M pulley on the rail motor
    },
    "drive": {
        "gearbox_efficiency": 0.80,      # cycloidal, estimate; measure on the test stand
        "belt_efficiency": 0.95,
        "rotor_inertia": 1.0e-4,         # kg m^2 per motor, estimate for a 60-90 mm outrunner
        "bus_voltage": 24.0,
        "usable_speed_fraction": 0.7,    # fraction of Kv*V that is usable under load
        "safety_factor": 1.5,
        "cycloidal_ratios": [10, 12, 15, 18, 20, 25, 30, 35, 40],
    },
}

# Candidate motors. Sources are linked in docs/torque-sizing.md.
# "basis" says where the torque numbers come from. None = not published.
MOTORS = [
    {"name": "CubeMars GL60 KV25", "t_cont": 0.60, "t_peak": 1.75, "kv": 21.5, "mass": 0.230,
     "price_usd": 108.99, "driver": "ODrive Micro (3.5 A cont)",
     "basis": "manufacturer page: rated 0.6 Nm, peak 1.75 Nm"},
    {"name": "CubeMars GL80 KV30", "t_cont": 1.00, "t_peak": 2.90, "kv": 30.0, "mass": 0.315,
     "price_usd": 227.90, "driver": "ODrive Micro or moteus-c1",
     "basis": "RobotShop listing: rated 1 Nm, peak 2.9 Nm"},
    {"name": "mjbots mj5208 330KV", "t_cont": None, "t_peak": 1.70, "kv": 330.0, "mass": 0.193,
     "price_usd": 74.00, "driver": "moteus-n1 / c1",
     "basis": "seller page: peak 1.7 Nm, continuous not published"},
    {"name": "ODrive D5065 270KV", "t_cont": 1.40, "t_peak": 2.64, "kv": 270.0, "mass": None,
     "price_usd": 89.00, "driver": "ODrive S1",
     "basis": "calculated Kt*I: 0.031 Nm/A x 45 A cont / 85 A peak (ignores saturation)"},
    {"name": "ODrive D6374 150KV", "t_cont": 2.756, "t_peak": 4.96, "kv": 150.0, "mass": None,
     "price_usd": 119.00, "driver": "ODrive S1",
     "basis": "ODrive docs: ~2.756 Nm cont, ~4.96 Nm peak with S1 at 48 V"},
    {"name": "ODrive M8325s 100KV", "t_cont": 3.32, "t_peak": 6.64, "kv": 100.0, "mass": 0.840,
     "price_usd": 149.00, "driver": "ODrive S1",
     "basis": "calculated Kt*I: 0.083 Nm/A x 40 A cont / 80 A peak (ignores saturation)"},
]

# HTD 5M low-speed torque rating at the smaller pulley, from ContiTech CONTI SYNCHROBELT
# HTD power tables (100 rpm column, kW converted to Nm: T = P / (2*pi*100/60)).
# 9 mm table covers 14-48 teeth; 15 and 25 mm tables are read at 14/20/28/40 teeth and
# interpolated as a width factor relative to 9 mm.
_HTD5M_9MM_KW_100RPM = {14: 0.022, 16: 0.026, 20: 0.030, 24: 0.035, 28: 0.044,
                        32: 0.053, 36: 0.064, 40: 0.075, 44: 0.086, 48: 0.099}
_HTD5M_WIDTH_KW_100RPM = {
    15: {14: 0.043, 20: 0.058, 28: 0.083, 40: 0.141},
    25: {14: 0.076, 20: 0.103, 28: 0.148, 40: 0.253},
}
_W100 = 2 * math.pi * 100 / 60


def htd5m_rated_torque(teeth: int, width_mm: int) -> float:
    """Catalogue low-speed torque rating (Nm) of an HTD 5M belt on a `teeth` pulley."""
    t9 = sorted(_HTD5M_9MM_KW_100RPM)
    kw9 = float(np.interp(teeth, t9, [_HTD5M_9MM_KW_100RPM[t] for t in t9]))
    if width_mm == 9:
        kw = kw9
    else:
        table = _HTD5M_WIDTH_KW_100RPM[width_mm]
        tt = sorted(table)
        factors = [table[t] / _HTD5M_9MM_KW_100RPM[t] for t in tt]
        kw = kw9 * float(np.interp(teeth, tt, factors))
    return kw * 1000 / _W100


def htd5m_pitch_radius(teeth: int) -> float:
    return teeth * 0.005 / (2 * math.pi)


# ---------------------------------------------------------------------------
# Kinematics in actuator coordinates
# ---------------------------------------------------------------------------
def absolute_angles(a, p):
    """Actuator angles (a1, a2, a3) -> absolute link angles (th1, th2, th3)."""
    r1, r2 = p["belts"]["r1"], p["belts"]["r2"]
    a1, a2, a3 = a
    th1 = a1
    q2 = (a2 - th1) / r1
    q3 = (a3 - q2) / r2
    th2 = th1 + q2
    th3 = th2 + q3
    return th1, th2, th3


def actuator_angles(th1, q2, q3, p):
    r1, r2 = p["belts"]["r1"], p["belts"]["r2"]
    return th1, th1 + r1 * q2, q2 + r2 * q3


def _dist(value, p):
    if isinstance(value, str):
        return p["geometry"][value]
    return value


def mass_positions(a, p):
    """Return {name: (x, y)} for every arm mass, plus 'tip'. Vectorised over a."""
    g = p["geometry"]
    th1, th2, th3 = absolute_angles(a, p)
    ex, ey = g["L1"] * np.cos(th1), g["L1"] * np.sin(th1)
    wx, wy = ex + g["L2"] * np.cos(th2), ey + g["L2"] * np.sin(th2)
    out = {}
    for name, (m, body, d) in p["masses"].items():
        d = _dist(d, p)
        if body == "link1":
            out[name] = (d * np.cos(th1), d * np.sin(th1))
        elif body == "link2":
            out[name] = (ex + d * np.cos(th2), ey + d * np.sin(th2))
        elif body == "tool":
            out[name] = (wx + d * np.cos(th3), wy + d * np.sin(th3))
        else:
            raise ValueError(f"unknown body {body!r} for {name}")
    out["tip"] = (wx + g["L_tool"] * np.cos(th3), wy + g["L_tool"] * np.sin(th3))
    return out


def potential(a, p):
    pos = mass_positions(a, p)
    return sum(m * G * pos[name][1] for name, (m, _, _) in p["masses"].items())


def _grad(fun, a, i, h=1e-6):
    ap = list(a)
    am = list(a)
    ap[i] = ap[i] + h
    am[i] = am[i] - h
    return (fun(ap) - fun(am)) / (2 * h)


def gravity_torques(a, p):
    """Torque each actuator output must supply to hold the arm against gravity."""
    return [_grad(lambda x: potential(x, p), a, i) for i in range(3)]


def tip_jacobian(a, p):
    """2x3 Jacobian d(tip x, tip y)/d(a1, a2, a3), as a list of (dx, dy) columns."""
    cols = []
    for i in range(3):
        dx = _grad(lambda x: mass_positions(x, p)["tip"][0], a, i)
        dy = _grad(lambda x: mass_positions(x, p)["tip"][1], a, i)
        cols.append((dx, dy))
    return cols


def mass_matrix_diag(a, p):
    """Diagonal of the arm mass matrix in actuator coordinates (kg m^2), no rotors."""
    diag = []
    for i in range(3):
        acc = 0.0
        for name, (m, body, _) in p["masses"].items():
            dx = _grad(lambda x: mass_positions(x, p)[name][0], a, i)
            dy = _grad(lambda x: mass_positions(x, p)[name][1], a, i)
            acc = acc + m * (dx ** 2 + dy ** 2)
            if name in p["link_rod_inertia"]:
                body_idx = {"link1": 0, "link2": 1, "tool": 2}[body]
                dth = _grad(lambda x: absolute_angles(x, p)[body_idx], a, i)
                L = p["link_rod_inertia"][name]
                acc = acc + m * L ** 2 / 12 * dth ** 2
        diag.append(acc)
    return diag


# ---------------------------------------------------------------------------
# Sizing
# ---------------------------------------------------------------------------
def pose_grid(p):
    r = p["pose_range_deg"]
    axes = [np.radians(np.arange(lo, hi + 1e-9, step)) for lo, hi, step in (r["th1"], r["q2"], r["q3"])]
    th1, q2, q3 = np.meshgrid(*axes, indexing="ij")
    return th1.ravel(), q2.ravel(), q3.ravel()


def size_planar_actuators(p):
    th1, q2, q3 = pose_grid(p)
    a = actuator_angles(th1, q2, q3, p)
    tg = gravity_torques(a, p)
    jac = tip_jacobian(a, p)
    md = mass_matrix_diag(a, p)
    F = p["loads"]["contact_force"]
    r1, r2 = p["belts"]["r1"], p["belts"]["r2"]
    alpha_j = p["loads"]["alpha_joint"]
    # actuator-output acceleration that gives the joint acceleration (belt ratios)
    alpha_a = [alpha_j["J1"], alpha_j["J2"] * r1, alpha_j["J3"] * r2]
    names = ["J1 shoulder", "J2 elbow drive (at shoulder)", "J3 wrist drive (at elbow)"]
    results = []
    for i in range(3):
        f_term = F * np.hypot(jac[i][0], jac[i][1])
        # tip pushed up by the surface (pressing down): tau = dV/da - J^T (0, F)
        scan = tg[i] - jac[i][1] * F
        cont = np.abs(tg[i]) + f_term
        peak = cont + md[i] * alpha_a[i]
        k = int(np.argmax(peak))
        results.append({
            "actuator": names[i],
            "gravity_max": float(np.max(np.abs(tg[i]))),
            "contact_only_max": float(np.max(f_term)),
            "scan_press_down_max": float(np.max(np.abs(scan))),
            "continuous_req": float(np.max(cont)),
            "inertia_at_peak_pose": float(md[i][k]),
            "alpha_output": alpha_a[i],
            "peak_req": float(peak[k]),
            "peak_pose_deg": (float(np.degrees(th1[k])), float(np.degrees(q2[k])), float(np.degrees(q3[k]))),
        })
    # Torque at the joint itself (what the joint output pulley sees)
    results[1]["joint_torque_peak"] = results[1]["peak_req"] * r1
    results[2]["joint_torque_peak"] = results[2]["peak_req"] * r2
    results[0]["joint_torque_peak"] = results[0]["peak_req"]
    return results


def arm_point_masses_outstretched(p):
    """(mass, horizontal distance from J0 axis) for every arm mass with the arm horizontal."""
    a = actuator_angles(0.0, 0.0, 0.0, p)
    pos = mass_positions(a, p)
    off = p["geometry"]["j0_to_j1_offset"]
    return [(m, pos[name][0] + off) for name, (m, _, _) in p["masses"].items()], pos["tip"][0] + off


def size_turret(p):
    pts, tip_r = arm_point_masses_outstretched(p)
    I = sum(m * r ** 2 for m, r in pts)
    for name, L in p["link_rod_inertia"].items():
        I += p["masses"][name][0] * L ** 2 / 12
    I += sum(m * r ** 2 for m, r in p["base_masses"].values())
    F = p["loads"]["contact_force"]
    alpha = p["loads"]["alpha_joint"]["J0"]
    tau_cont = F * tip_r
    tau_peak = tau_cont + I * alpha
    overturning = sum(m * G * r for m, r in pts)
    return {
        "actuator": "J0 turret",
        "gravity_max": 0.0,
        "contact_only_max": tau_cont,
        "continuous_req": tau_cont,
        "inertia_at_peak_pose": I,
        "alpha_output": alpha,
        "peak_req": tau_peak,
        "joint_torque_peak": tau_peak,
        "overturning_moment": overturning,
        "tip_radius": tip_r,
    }


def size_rail(p):
    m_arm = sum(m for m, _, _ in p["masses"].values())
    m_base = sum(m for m, _ in p["base_masses"].values())
    m = m_arm + m_base + p["carriage_and_j0_mass"]
    L = p["loads"]
    friction = L["rail_friction_coeff"] * m * G
    f_cont = friction + L["contact_force"]
    f_peak = f_cont + m * L["rail_accel"]
    r = htd5m_pitch_radius(L["rail_pulley_teeth"])
    rpm = L["rail_speed"] / r * 60 / (2 * math.pi)
    return {"moving_mass": m, "force_cont": f_cont, "force_peak": f_peak,
            "pulley_radius": r, "torque_cont": f_cont * r, "torque_peak": f_peak * r,
            "pulley_rpm": rpm}


def motor_options(req_cont, req_peak_arm, omega_out, alpha_out, p):
    """req_peak_arm excludes the motor rotor; reflected rotor inertia J*N^2*alpha is added per ratio."""
    d = p["drive"]
    rows = []
    for mot in MOTORS:
        best = None
        for N in d["cycloidal_ratios"]:
            req_peak = req_peak_arm + d["rotor_inertia"] * N ** 2 * alpha_out
            out_cont = None if mot["t_cont"] is None else mot["t_cont"] * N * d["gearbox_efficiency"]
            out_peak = mot["t_peak"] * N * d["gearbox_efficiency"]
            speed_out = mot["kv"] * d["bus_voltage"] * d["usable_speed_fraction"] * 2 * math.pi / 60 / N
            ok_cont = out_cont is None or out_cont >= d["safety_factor"] * req_cont
            ok_peak = out_peak >= d["safety_factor"] * req_peak
            ok_speed = speed_out >= omega_out
            if ok_cont and ok_peak and ok_speed:
                best = {"ratio": N, "out_cont": out_cont, "out_peak": out_peak, "speed_out": speed_out,
                        "sf_cont": None if out_cont is None else out_cont / req_cont,
                        "sf_peak": out_peak / req_peak, "req_peak": req_peak}
                break
        reason = None
        if best is None:
            N = max(d["cycloidal_ratios"])
            n_min = min(d["cycloidal_ratios"])
            fails = []
            if mot["t_cont"] is not None and mot["t_cont"] * N * d["gearbox_efficiency"] < d["safety_factor"] * req_cont:
                fails.append(f"continuous torque even at {N}:1")
            if mot["t_peak"] * N * d["gearbox_efficiency"] < d["safety_factor"] * (req_peak_arm + d["rotor_inertia"] * N ** 2 * alpha_out):
                fails.append(f"peak torque even at {N}:1")
            if mot["kv"] * d["bus_voltage"] * d["usable_speed_fraction"] * 2 * math.pi / 60 / n_min < omega_out:
                fails.append(f"speed even at {n_min}:1")
            reason = "too low: " + ", ".join(fails) if fails else "torque and speed can't both be met by one ratio"
        rows.append({"motor": mot, "best": best, "reason": reason})
    return rows


def belt_check(drive_pulley_torque, teeth, ratio, center, p):
    sf = p["belts"]["service_factor"]
    d_small = 2 * htd5m_pitch_radius(teeth)
    d_big = d_small * ratio
    wrap = math.pi - (d_big - d_small) / center  # rad, small pulley (if ratio >= 1)
    teeth_in_mesh = teeth * wrap / (2 * math.pi)
    c1 = 1.0 if teeth_in_mesh >= 6 else {3: 0.4, 4: 0.6, 5: 0.8}.get(int(teeth_in_mesh), 0.4)
    rows = []
    for w in (9, 15, 25):
        rated = htd5m_rated_torque(teeth, w) * c1
        rows.append({"width": w, "rated": rated, "sf": rated / drive_pulley_torque,
                     "ok": rated >= sf * drive_pulley_torque})
    effective_pull = drive_pulley_torque / (d_small / 2)
    return {"teeth": teeth, "teeth_in_mesh": teeth_in_mesh, "c1": c1, "rows": rows,
            "effective_pull": effective_pull, "driven_pitch_dia": d_big, "driver_pitch_dia": d_small}


# ---------------------------------------------------------------------------
# Report
# ---------------------------------------------------------------------------
def fmt(x, nd=2):
    return "n/a" if x is None else f"{x:.{nd}f}"


def run(p):
    planar = size_planar_actuators(p)
    turret = size_turret(p)
    rail = size_rail(p)
    r1, r2 = p["belts"]["r1"], p["belts"]["r2"]
    om = p["loads"]["omega_joint"]
    omega_out = {"J0 turret": om["J0"], planar[0]["actuator"]: om["J1"],
                 planar[1]["actuator"]: om["J2"] * r1, planar[2]["actuator"]: om["J3"] * r2}
    actuators = [turret] + planar
    for act in actuators:
        act["omega_output"] = omega_out[act["actuator"]]
        act["options"] = motor_options(act["continuous_req"], act["peak_req"], act["omega_output"], act["alpha_output"], p)
    b = p["belts"]
    belts = {
        "belt 1 (shoulder -> elbow)": belt_check(planar[1]["peak_req"], b["driver_teeth_1"], r1, b["center_distance_1"], p),
        "belt 2 (elbow -> wrist)": belt_check(planar[2]["peak_req"], b["driver_teeth_2"], r2, b["center_distance_2"], p),
    }
    return {"actuators": actuators, "rail": rail, "belts": belts}


def belt_sweep(p, joint_torque_peak, center):
    """Narrowest HTD 5M width for each (belt ratio, driver teeth) pair, at a fixed joint torque."""
    rows = []
    for ratio in (1.0, 1.5, 2.0, 2.5, 3.0):
        for teeth in (20, 24, 30, 36):
            drive_t = joint_torque_peak / ratio
            bc = belt_check(drive_t, teeth, ratio, center, p)
            ok = [r["width"] for r in bc["rows"] if r["ok"]]
            rows.append({"ratio": ratio, "teeth": teeth, "drive_torque": drive_t,
                         "driven_dia_mm": bc["driven_pitch_dia"] * 1000,
                         "width": ok[0] if ok else None})
    return rows


def sensitivity(p):
    """Continuous requirement of J1 and the J2 drive vs tool mass and contact force."""
    rows = []
    for tool in (0.5, 1.0, 1.5, 2.0):
        for force in (0.0, 10.0, 20.0, 30.0):
            q = copy.deepcopy(p)
            q["masses"]["tool_loadcell_holder_wand"][0] = tool
            q["loads"]["contact_force"] = force
            q["pose_range_deg"] = {"th1": [-90, 90, 10], "q2": [-150, 150, 10], "q3": [-120, 120, 10]}
            r = size_planar_actuators(q)
            rows.append({"tool": tool, "force": force, "J1": r[0]["continuous_req"],
                         "J2": r[1]["continuous_req"], "J3": r[2]["continuous_req"]})
    return rows


def report_md(res, p):
    L = []
    w = L.append
    w("# POISE torque sizing results (generated)")
    w("")
    w("> Generated by `analysis/sizing/poise_sizing.py`. Every number below is **calculated** from")
    w("> **estimated** parameters. Nothing here is measured. Re-run the script after changing parameters.")
    w("")
    d = p["drive"]
    w(f"Contact force {p['loads']['contact_force']:.0f} N, safety factor {d['safety_factor']}, "
      f"gearbox efficiency {d['gearbox_efficiency']}, bus {d['bus_voltage']:.0f} V, "
      f"belt ratios r1 = {p['belts']['r1']}, r2 = {p['belts']['r2']}.")
    w("")
    w("## Required torque at each actuator output (gearbox output)")
    w("")
    w("| Actuator | Gravity max (Nm) | Tip force only (Nm) | Continuous req. (Nm) | Inertia (kg m²) | Accel (rad/s²) | Peak req. (Nm) | Torque at joint (Nm) |")
    w("|---|---|---|---|---|---|---|---|")
    for a in res["actuators"]:
        w(f"| {a['actuator']} | {fmt(a['gravity_max'])} | {fmt(a['contact_only_max'])} | {fmt(a['continuous_req'])} | "
          f"{fmt(a['inertia_at_peak_pose'], 3)} | {fmt(a['alpha_output'], 1)} | {fmt(a['peak_req'])} | {fmt(a['joint_torque_peak'])} |")
    w("")
    w("Continuous = worst pose of |gravity| + tip force in its worst direction. Peak adds inertia × acceleration at that pose.")
    w("For the belt-driven joints, the actuator output is the driver pulley, so torque at the joint = actuator torque × belt ratio.")
    w("")
    for a in res["actuators"][1:]:
        w(f"- {a['actuator']}: worst pose th1, q2, q3 = {', '.join(f'{v:.0f}°' for v in a['peak_pose_deg'])}; "
          f"while pressing straight down the requirement is {fmt(a['scan_press_down_max'])} Nm.")
    t = res["actuators"][0]
    w(f"- J0 turret: overturning moment on the J0 bearing with the arm horizontal is {fmt(t['overturning_moment'])} Nm "
      f"(tip radius {fmt(t['tip_radius'])} m). Size the J0 bearing (crossed-roller or angular-contact pair) for this, not the motor.")
    w("")
    w("## Motor options per actuator")
    w("")
    w("Smallest cycloidal ratio from the candidate list that meets continuous, peak and speed with the safety factor.")
    w("SF = delivered output torque / required torque (after gearbox efficiency). The peak requirement here also includes")
    w("the motor rotor's reflected inertia (rotor inertia × ratio² × acceleration). 'none' means no ratio in the list works.")
    w("")
    for a in res["actuators"]:
        w(f"### {a['actuator']}  (cont {fmt(a['continuous_req'])} Nm, peak {fmt(a['peak_req'])} Nm, "
          f"speed {fmt(a['omega_output'])} rad/s at output)")
        w("")
        w("| Motor | Ratio | Out cont (Nm) | Out peak (Nm) | SF cont | SF peak | Out speed (rad/s) | Torque basis |")
        w("|---|---|---|---|---|---|---|---|")
        for o in a["options"]:
            m, bst = o["motor"], o["best"]
            if bst is None:
                w(f"| {m['name']} | none ({o['reason']}) | | | | | | {m['basis']} |")
            else:
                w(f"| {m['name']} | {bst['ratio']}:1 | {fmt(bst['out_cont'])} | {fmt(bst['out_peak'])} | "
                  f"{fmt(bst['sf_cont'])} | {fmt(bst['sf_peak'])} | {fmt(bst['speed_out'])} | {m['basis']} |")
        w("")
    w("## HTD 5M belt check (driver pulley carries the full actuator output torque)")
    w("")
    for name, bc in res["belts"].items():
        w(f"### {name}: driver {bc['teeth']}T (pitch Ø {bc['driver_pitch_dia']*1000:.1f} mm), "
          f"driven pitch Ø {bc['driven_pitch_dia']*1000:.1f} mm, teeth in mesh {bc['teeth_in_mesh']:.1f}, "
          f"effective pull at peak {bc['effective_pull']:.0f} N")
        w("")
        w("| Width (mm) | Catalogue rating (Nm) | Rating / peak torque | Meets service factor? |")
        w("|---|---|---|---|")
        for r in bc["rows"]:
            w(f"| {r['width']} | {fmt(r['rated'])} | {fmt(r['sf'])} | {'yes' if r['ok'] else 'no'} |")
        w("")
    w("### Belt 1 options at the same elbow joint torque")
    w("")
    jt = res["actuators"][2]["joint_torque_peak"]
    w(f"Narrowest HTD 5M width (9/15/25 mm) that meets the service factor for a peak elbow joint torque of {jt:.2f} Nm. "
      "A bigger belt ratio lowers the torque the belt carries at the small pulley but grows the elbow pulley.")
    w("")
    w("| Belt ratio | Driver teeth | Driver torque (Nm) | Elbow pulley pitch Ø (mm) | Narrowest width |")
    w("|---|---|---|---|---|")
    for r in belt_sweep(p, jt, p["belts"]["center_distance_1"]):
        w(f"| {r['ratio']:.1f} | {r['teeth']} | {r['drive_torque']:.2f} | {r['driven_dia_mm']:.0f} | "
          f"{str(r['width']) + ' mm' if r['width'] else 'over 25 mm'} |")
    w("")
    w("## Sensitivity: continuous torque requirement (Nm) vs tool mass and contact force")
    w("")
    w("10° pose grid, so values can sit slightly below the main table.")
    w("")
    w("| Tool mass (kg) | Contact force (N) | J1 shoulder | J2 elbow drive | J3 wrist drive |")
    w("|---|---|---|---|---|")
    for r in sensitivity(p):
        w(f"| {r['tool']:.1f} | {r['force']:.0f} | {r['J1']:.2f} | {r['J2']:.2f} | {r['J3']:.2f} |")
    w("")
    r = res["rail"]
    w("## Rail drive")
    w("")
    w(f"- Moving mass (estimated): {r['moving_mass']:.1f} kg")
    w(f"- Force: {r['force_cont']:.1f} N continuous (friction + contact), {r['force_peak']:.1f} N peak (+ acceleration)")
    w(f"- On a {p['loads']['rail_pulley_teeth']}T HTD 5M pulley (r = {r['pulley_radius']*1000:.1f} mm): "
      f"{r['torque_cont']:.2f} Nm continuous, {r['torque_peak']:.2f} Nm peak, {r['pulley_rpm']:.0f} rpm at top speed")
    w("")
    return "\n".join(L)


def write_csv(res, path):
    with open(path, "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["actuator", "gravity_max_Nm", "contact_only_Nm", "continuous_req_Nm",
                     "peak_req_Nm", "joint_torque_peak_Nm", "inertia_kgm2", "alpha_rad_s2", "omega_rad_s"])
        for a in res["actuators"]:
            wr.writerow([a["actuator"], f"{a['gravity_max']:.3f}", f"{a['contact_only_max']:.3f}",
                         f"{a['continuous_req']:.3f}", f"{a['peak_req']:.3f}", f"{a['joint_torque_peak']:.3f}",
                         f"{a['inertia_at_peak_pose']:.4f}", a["alpha_output"], a["omega_output"]])


def plot_gravity(p, path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed, skipping plot", file=sys.stderr)
        return
    th1 = np.radians(np.linspace(-90, 90, 181))
    zeros = np.zeros_like(th1)
    a = actuator_angles(th1, zeros, zeros, p)
    tg = gravity_torques(a, p)
    colors = ["#257de0", "#f47230", "#00b894"]
    labels = ["J1 shoulder", "J2 elbow drive", "J3 wrist drive"]
    fig, ax = plt.subplots(figsize=(7, 4))
    matplotlib.rcParams["svg.hashsalt"] = "poise"  # deterministic SVG ids
    xs = np.degrees(th1)
    for y, c, lab, dy in zip(tg, colors, labels, (6, 12, -12)):
        ax.plot(xs, y, color=c, lw=2)
        k = int(np.argmin(np.abs(xs - 40)))
        ax.annotate(f"{lab}: max {np.max(np.abs(y)):.2f} Nm", xy=(xs[k], float(y[k])), xytext=(6, dy),
                    textcoords="offset points", fontsize=8, color="#191919")
    ax.axhline(0, color="#999999", lw=0.8)
    ax.set_xlabel("Link 1 angle from horizontal (deg), arm straight")
    ax.set_ylabel("Gravity holding torque at actuator output (Nm)")
    ax.set_title("POISE gravity torque, arm straight (calculated from estimated masses)", fontsize=10)
    ax.grid(True, color="#e5e5e5", lw=0.6)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    fig.tight_layout()
    fig.savefig(path, metadata={"Date": None})
    plt.close(fig)


def deep_update(base, upd):
    for k, v in upd.items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            deep_update(base[k], v)
        else:
            base[k] = v
    return base


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--params", help="JSON file with parameter overrides (partial is fine)")
    ap.add_argument("--dump-params", action="store_true", help="print default parameters as JSON and exit")
    ap.add_argument("--out", default=os.path.join(HERE, "output"), help="output folder")
    args = ap.parse_args(argv)
    p = copy.deepcopy(DEFAULT_PARAMS)
    if args.dump_params:
        print(json.dumps(p, indent=2))
        return 0
    if args.params:
        with open(args.params) as f:
            deep_update(p, json.load(f))
    res = run(p)
    md = report_md(res, p)
    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.out, "sizing_results.md"), "w") as f:
        f.write(md + "\n")
    write_csv(res, os.path.join(args.out, "actuator_torques.csv"))
    with open(os.path.join(args.out, "params_used.json"), "w") as f:
        json.dump(p, f, indent=2)
    plot_gravity(p, os.path.join(args.out, "gravity_torque_vs_pose.svg"))
    print(md)
    return 0


if __name__ == "__main__":
    sys.exit(main())
