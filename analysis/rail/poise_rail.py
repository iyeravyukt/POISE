#!/usr/bin/env python3
"""
POISE wall rail and carriage sizing.

Every number this script produces is CALCULATED from the parameters below.
The parameters are ESTIMATES (nothing has been built or measured), except the
catalogue ratings in GUIDES and ANCHORS, which are SOURCED and linked in
docs/rail-and-carriage.md. Re-run whenever a mass or dimension changes:

    python analysis/rail/poise_rail.py                    # defaults
    python analysis/rail/poise_rail.py --params my.json   # partial overrides
    python analysis/rail/poise_rail.py --dump-params > my.json

What it checks
--------------
1. Linear guide blocks. The arm's weight and a tip force in any direction, at
   every pose on a grid, are turned into a force + moment (wrench) at the
   centre of the four guide blocks. That wrench is split over the four blocks
   assuming a rigid carriage and equal block stiffness (the usual catalogue
   method for a 2-rail, 4-block layout). Each block's equivalent load is
   P = |radial| + |lateral| (X = Y = 1 for 4-way equal-load blocks, per THK's
   equivalent-load table). From P: static safety factor C0 / P and rated life
   (C / (fw P))^3 x 50 km.
2. Wall anchors. The same loads, plus the weight of the rail assembly, are
   carried by a back plate bolted to the wall at a grid of anchors. Tension per
   anchor from pull-out and moments, shear per anchor from the in-plane forces
   (bolt-group method), times an assumed dynamic factor, compared with lag
   screws in wood studs and screw anchors in concrete.
3. Drive. Moving mass, force and motor torque for a belt drive, belt stiffness
   at the carriage, ball screw critical speed for the alternative drive, and
   the energy the end bumpers must absorb if power is cut at full speed.

Frame: x along the rail, y out of the wall, z up. Origin at the centre of the
four guide blocks, on their top (mounting) face.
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

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sizing"))

import poise_sizing as ps  # noqa: E402  (arm masses and kinematics, one source of truth)
from poise.params import load_arm_params  # noqa: E402  (on the path via poise_sizing)

G = 9.81

# ---------------------------------------------------------------------------
# Parameters. ALL VALUES ARE ESTIMATES until CAD masses or measurements exist.
# ---------------------------------------------------------------------------
# The shared arm model (model/poise_arm.toml) uses this script's frame, so the J0/J1
# position on the carriage and the carriage masses come from it.
_MODEL = load_arm_params()
_G = _MODEL.geometry
# Carriage parts: [x, y, z] CoM positions are this script's (concept layout); kg from the model.
_CARRIAGE_POS = {
    "carriage_plate_6mm_al": [0.0, 0.004, 0.0],
    "j0_shelf_and_gussets": [0.0, 0.09, -0.12],
    "j0_actuator": [0.0, 0.16, -0.08],
}

DEFAULT_PARAMS = {
    "_note": "Estimates for early sizing. Arm and carriage masses come from model/poise_arm.toml.",
    "layout": {
        "block_spacing_x": 0.20,  # centre-to-centre of the two blocks on one rail (m)
        "rail_spacing_z": 0.18,  # centre-to-centre of the upper and lower rail (m)
        "j0_axis_y": _G.turret_offset_y,  # J0 axis out from the block face (m), model
        # J1 axis height above the block-pattern centre (m), model
        "j1_axis_z": round(_G.turret_offset_z + _G.shoulder_height, 9),
        "carriage_width_x": 0.30,  # carriage plate length along the rail (m)
        "end_clearance": 0.03,  # per end: bumper + switch trip distance (m)
    },
    # Carriage parts that move with the rail: [kg, x, y, z] (CoM, m)
    "carriage_masses": {name: [_MODEL.mass(name).kg, *pos] for name, pos in _CARRIAGE_POS.items()},
    # per HGH20CA block (sourced, HIWIN data via distributor), model
    "block_mass": round(_MODEL.mass("rail_blocks_4x_hgh20ca").kg / 4, 9),
    "wall_assembly": {
        # Each rail sits on its own 2080 extrusion (80 mm tall, 40 mm deep), lagged
        # through to the studs, so the anchor rows are at the rail heights.
        "mass": 11.5,  # 2 extrusions, 2 rails, belt, motor, idler, switches (kg)
        "com_y": 0.04,  # CoM out from the wall surface (m)
        "extrusion_height_z": 0.08,
        "extrusion_depth_y": 0.04,
        # two lag screws per stud per extrusion, 30 mm above and below the rail
        "anchor_rows_z": [0.12, 0.06, -0.06, -0.12],
        "anchor_col_spacing_x": 0.406,  # 16 in stud spacing (m)
        "block_face_y": 0.07,  # wall surface to block top face: 40 mm extrusion + 30 mm guide
    },
    "loads": {
        "contact_force": 20.0,  # tip force, any direction (N), same as torque sizing
        "rail_accel": 1.0,  # m/s^2, same as torque sizing
        "rail_speed": 0.25,  # m/s, same as torque sizing
        "friction_coeff": 0.01,  # recirculating-ball guide, estimate
        "yaw_deg": [
            -90,
            90,
            15,
        ],  # J0 range used for loads (arm cannot point into the wall)
        "th1_deg": [-90, 90, 15],
        "q2_deg": [-150, 150, 15],
        "q3_deg": [-120, 120, 30],
    },
    "factors": {
        "fw_load": 1.5,  # load factor for life, light impact (estimate in catalogue range)
        "fs_static_min": 3.0,  # target static safety factor, upper end for impact/vibration
        "clone_derate": 0.5,  # assumed fraction of HIWIN rating for unbranded blocks
        "anchor_dynamic_factor": 2.0,  # on arm loads, for stops, e-stop and bumps (assumption)
        "wood_ultimate_sf": 5.0,  # ultimate withdrawal / working load (assumption)
    },
    "drive": {
        "pulley_teeth": 20,  # HTD 5M
        "microsteps_per_rev": 1600,
        "belt_cord_stiffness_n": 351000.0,  # c_sp for 15 mm, see BELT_STIFFNESS note
        "motor_holding_torque": 3.0,  # 23HS45-4204D-E1000 (sourced)
        "motor_rotor_teeth": 50,  # standard 1.8 deg hybrid stepper
        "screw_root_d_mm": 12.9,  # SFU1605 root diameter, estimate; check the seller drawing
        "screw_lead_mm": 5.0,
    },
    "rail_lengths": [0.6, 1.0, 1.5],
}

# Catalogue guide ratings (SOURCED). Moments are not used for a 4-block layout.
GUIDES = {
    "HIWIN HGH20CA (genuine)": {
        "C": 27100.0,
        "C0": 36680.0,
        "src": "HIWIN data via lily-bearing.com HGH20CA listing",
    },
    "Unbranded HGH20CA (kit)": {
        "C": 27100.0,
        "C0": 36680.0,
        "derate": True,
        "src": "same nominal size, no published rating: derated",
    },
    "HIWIN MGN15H": {
        "C": 6370.0,
        "C0": 9110.0,
        "src": "HIWIN MGN/MGW catalogue 2023",
    },
}

# Gates HTD5V (urethane, steel cord) lists specific stiffness 585,000 N for 25 mm.
# Scaled by width to 15 mm (351,000 N) as an ESTIMATE for a steel-cord HTD 5M belt.
# A rubber/fibreglass belt will be softer: measure it.
BELT_STIFFNESS_NOTE = "Gates HTD5V 25 mm steel: 585 kN (sourced), scaled to 15 mm (estimate)"


def htd5m_pitch_radius(teeth):
    return ps.htd5m_pitch_radius(teeth)


def deep_update(base, upd):
    for k, v in upd.items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            deep_update(base[k], v)
        else:
            base[k] = v
    return base


# ---------------------------------------------------------------------------
# Loads on the carriage
# ---------------------------------------------------------------------------
def _rng(spec):
    lo, hi, step = spec
    return np.radians(np.arange(lo, hi + 1e-9, step))


def force_directions():
    """26 unit vectors: faces, edges and corners of a cube (covers 'any direction')."""
    dirs = []
    for i in (-1, 0, 1):
        for j in (-1, 0, 1):
            for k in (-1, 0, 1):
                if (i, j, k) != (0, 0, 0):
                    v = np.array([i, j, k], float)
                    dirs.append(v / np.linalg.norm(v))
    return np.array(dirs)


def arm_points(p, arm=None):
    """Arm point masses and tip in the carriage frame, over the pose grid.

    Returns (masses [kg] shape (n_m,), positions shape (n_pose, n_m, 3),
    tip shape (n_pose, 3), poses shape (n_pose, 4) in degrees).
    """
    arm = arm or copy.deepcopy(ps.DEFAULT_PARAMS)
    lay, L = p["layout"], p["loads"]
    yaw, th1, q2, q3 = (_rng(L[k]) for k in ("yaw_deg", "th1_deg", "q2_deg", "q3_deg"))
    Y, T1, Q2, Q3 = (a.ravel() for a in np.meshgrid(yaw, th1, q2, q3, indexing="ij"))
    a = ps.actuator_angles(T1, Q2, Q3, arm)
    pos = ps.mass_positions(a, arm)
    off = arm["geometry"]["j0_to_j1_offset"]
    j0 = np.array([0.0, lay["j0_axis_y"], lay["j1_axis_z"]])
    ux, uy = np.sin(Y), np.cos(Y)  # yaw 0 = straight out from the wall

    def place(rho, h):
        r = off + rho
        return np.stack([j0[0] + r * ux, j0[1] + r * uy, j0[2] + h], axis=-1)

    names = list(arm["masses"])
    masses = [arm["masses"][n][0] for n in names]
    pts = [place(*pos[n]) for n in names]
    # turret-mounted actuators: fixed radius from the J0 axis, at J1 height
    for _, (m, r) in arm["base_masses"].items():
        masses.append(m)
        pts.append(place(np.full_like(Y, r - off), np.zeros_like(Y)))
    tip = place(*pos["tip"])
    poses = np.degrees(np.stack([Y, T1, Q2, Q3], axis=-1))
    return np.array(masses), np.stack(pts, axis=1), tip, poses


def carriage_points(p):
    cm = p["carriage_masses"]
    m = np.array([v[0] for v in cm.values()], float)
    r = np.array([v[1:] for v in cm.values()], float).reshape(-1, 3)
    return m, r


def wrenches(p, arm=None):
    """Wrench (Fx, Fy, Fz, Mx, My, Mz) at the block-pattern centre for every pose x load case.

    Load cases: tip force in 26 directions (and none) x rail acceleration (-a, 0, +a).
    Returns W shape (n_pose, n_case, 6), the case table, and the poses.
    """
    m_arm, r_arm, tip, poses = arm_points(p, arm)
    m_car, r_car = carriage_points(p)
    F = p["loads"]["contact_force"]
    acc = p["loads"]["rail_accel"]

    # gravity (+ inertial force -m*a along x) on every moving mass, per accel case
    cases = []
    W_list = []
    dirs = np.vstack([np.zeros(3), force_directions()])
    for a in (-acc, 0.0, acc):
        f_unit = np.array([-a, 0.0, -G])  # per kg
        # arm: varies with pose
        f_arm = m_arm[None, :, None] * f_unit[None, None, :]
        F_arm = np.broadcast_to(f_arm.sum(axis=1), (r_arm.shape[0], 3))
        M_arm = np.cross(r_arm, np.broadcast_to(f_arm, r_arm.shape)).sum(axis=1)
        # carriage: constant
        f_car = m_car[:, None] * f_unit[None, :]
        F_car = f_car.sum(axis=0)
        M_car = np.cross(r_car, f_car).sum(axis=0)
        base = np.concatenate([F_arm + F_car, M_arm + M_car], axis=1)  # (n_pose, 6)
        for d in dirs:
            ft = F * d
            Mt = np.cross(tip, np.broadcast_to(ft, tip.shape))
            W_list.append(base + np.concatenate([np.broadcast_to(ft, tip.shape), Mt], axis=1))
            cases.append((a, *d))
    W = np.stack(W_list, axis=1)
    return W, np.array(cases), poses


def block_loads(W, p):
    """Split a wrench over four blocks at (+-Lx/2, +-Hz/2). Returns (Fy_i, Fz_i), each (..., 4).

    Block reactions R balance the external wrench: sum R = -F, sum r x R = -M.
    With a rigid carriage and equal stiffness the reactions vary linearly with
    position, which gives the closed form below.
    """
    lx = p["layout"]["block_spacing_x"]
    hz = p["layout"]["rail_spacing_z"]
    xs = np.array([-lx / 2, lx / 2, -lx / 2, lx / 2])
    zs = np.array([hz / 2, hz / 2, -hz / 2, -hz / 2])
    Fy, Fz, Mx, My, Mz = (W[..., i : i + 1] for i in (1, 2, 3, 4, 5))
    sum_x2 = np.sum(xs**2)
    sum_z2 = np.sum(zs**2)
    Ry = -Fy / 4 + Mx * zs / sum_z2 - Mz * xs / sum_x2
    Rz = -Fz / 4 + My * xs / sum_x2
    return Ry, Rz


def equivalent_load(Ry, Rz):
    return np.abs(Ry) + np.abs(Rz)


def guide_check(p, P_max, P_typ):
    f = p["factors"]
    rows = []
    for name, g in GUIDES.items():
        k = f["clone_derate"] if g.get("derate") else 1.0
        C, C0 = g["C"] * k, g["C0"] * k
        fs = C0 / P_max
        life_km_worst = (C / (f["fw_load"] * P_max)) ** 3 * 50.0
        life_km_typ = (C / (f["fw_load"] * P_typ)) ** 3 * 50.0
        rows.append(
            {
                "guide": name,
                "C_N": C,
                "C0_N": C0,
                "fs_static": fs,
                "passes_fs": fs >= f["fs_static_min"],
                "life_km_worst": life_km_worst,
                "life_km_typical": life_km_typ,
                "source": g["src"],
            }
        )
    return rows


# ---------------------------------------------------------------------------
# Wall anchors
# ---------------------------------------------------------------------------
def anchor_grid(p, rail_length):
    wa = p["wall_assembly"]
    n_cols = int(math.floor(rail_length / wa["anchor_col_spacing_x"] + 1e-9)) + 1
    span = (n_cols - 1) * wa["anchor_col_spacing_x"]
    xs = np.linspace(-span / 2, span / 2, n_cols)
    zs = np.array(wa["anchor_rows_z"], float)
    X, Z = np.meshgrid(xs, zs)
    return X.ravel(), Z.ravel()


def anchor_loads(W_arm, p, rail_length, carriage_x):
    """Tension and shear per anchor (N) for carriage wrenches W_arm (..., 6) at carriage_x.

    The wall origin is the wall surface at the plate centre. Tension is
    positive when the plate is pulled off the wall. Linear (elastic) bolt-group
    distribution; compression is ignored for tension (conservative).
    """
    wa = p["wall_assembly"]
    xs, zs = anchor_grid(p, rail_length)
    n = len(xs)
    # move the carriage wrench to the wall origin
    r = np.array([carriage_x, wa["block_face_y"], 0.0])
    F = W_arm[..., :3]
    M = W_arm[..., 3:] + np.cross(np.broadcast_to(r, F.shape), F)
    # rail assembly weight
    fw = np.array([0.0, 0.0, -wa["mass"] * G])
    F = F + fw
    M = M + np.cross(np.array([0.0, wa["com_y"], 0.0]), fw)
    Fx, Fy, Fz = F[..., 0:1], F[..., 1:2], F[..., 2:3]
    Mx, My, Mz = M[..., 0:1], M[..., 1:2], M[..., 2:3]
    T = Fy / n - Mx * zs / np.sum(zs**2) + Mz * xs / np.sum(xs**2 + 1e-12)
    J = np.sum(xs**2 + zs**2)
    # torque My about the wall normal: anchor at (x, z) sees My / J * (z, -x)
    Vx = Fx / n + My * zs / J
    Vz = Fz / n - My * xs / J
    V = np.hypot(Vx, Vz)
    return T, V, n


def lag_screw_ultimate_n(G_sg, d_mm, thread_pen_mm):
    """USDA Wood Handbook (FPL-GTR-282, ch. 8): p = 125.4 G^1.5 D^0.75 L, ultimate (N)."""
    return 125.4 * G_sg**1.5 * d_mm**0.75 * thread_pen_mm


LBF = 4.44822
ANCHORS = {
    "5/16 in lag screw, 2.5 in thread into SPF stud": {
        "kind": "wood",
        "G": 0.42,  # Spruce-Pine-Fir, assumed; check the species
        "d_mm": 7.94,
        "pen_mm": 63.5,
        "src": "USDA Wood Handbook ch. 8 withdrawal equation (ultimate), / assumed SF",
    },
    "3/8 in lag screw, 2.5 in thread into SPF stud": {
        "kind": "wood",
        "G": 0.42,
        "d_mm": 9.53,
        "pen_mm": 63.5,
        "src": "USDA Wood Handbook ch. 8 withdrawal equation (ultimate), / assumed SF",
    },
    "3/8 in Simpson Titen HD, 2.5 in embed, uncracked concrete": {
        "kind": "allowable",
        "tension_n": 1255 * LBF,
        "src": "Simpson Titen HD technical notes, allowable static tension, f'c 2500 psi",
    },
}


def anchor_capacities(p):
    out = {}
    for name, a in ANCHORS.items():
        if a["kind"] == "wood":
            ult = lag_screw_ultimate_n(a["G"], a["d_mm"], a["pen_mm"])
            out[name] = {
                "ultimate_n": ult,
                "working_n": ult / p["factors"]["wood_ultimate_sf"],
            }
        else:
            out[name] = {"ultimate_n": None, "working_n": a["tension_n"]}
        out[name]["src"] = a["src"]
    return out


# ---------------------------------------------------------------------------
# Drive
# ---------------------------------------------------------------------------
def moving_mass(p, arm=None):
    arm = arm or ps.DEFAULT_PARAMS
    m_arm = sum(v[0] for v in arm["masses"].values()) + sum(
        v[0] for v in arm["base_masses"].values()
    )
    m_car = sum(v[0] for v in p["carriage_masses"].values()) + 4 * p["block_mass"]
    return m_arm + m_car, m_arm, m_car


def travel(p, rail_length):
    lay = p["layout"]
    return rail_length - lay["carriage_width_x"] - 2 * lay["end_clearance"]


def belt_drive(p, rail_length, arm=None):
    m, _, _ = moving_mass(p, arm)
    L, d = p["loads"], p["drive"]
    f_cont = L["friction_coeff"] * m * G + L["contact_force"]
    f_peak = f_cont + m * L["rail_accel"]
    r = htd5m_pitch_radius(d["pulley_teeth"])
    mm_per_rev = d["pulley_teeth"] * 5.0
    steps_per_m = d["microsteps_per_rev"] / (mm_per_rev / 1000.0)
    # belt stiffness at the carriage: two spans in parallel, softest at mid travel
    span = rail_length / 2
    k = 2 * d["belt_cord_stiffness_n"] / span
    # Hybrid stepper holding stiffness near equilibrium: T = T_h sin(N theta) -> k = N T_h
    # (small-signal, open loop). Seen at the carriage through the pulley radius.
    k_motor = d["motor_rotor_teeth"] * d["motor_holding_torque"] / r**2
    k_series = 1.0 / (1.0 / k + 1.0 / k_motor)
    return {
        "moving_mass": m,
        "force_cont": f_cont,
        "force_peak": f_peak,
        "torque_peak": f_peak * r,
        "torque_margin": d["motor_holding_torque"] / (f_peak * r),
        "rpm_top": L["rail_speed"] / (2 * math.pi * r) * 60,
        "steps_per_m": steps_per_m,
        "step_rate_top": L["rail_speed"] * steps_per_m,
        "resolution_um": 1e6 / steps_per_m,
        "stiffness_n_per_um_mid": k / 1e6,
        "motor_stiffness_n_per_um": k_motor / 1e6,
        "series_stiffness_n_per_um": k_series / 1e6,
        "deflection_um_at_contact": L["contact_force"] / k_series * 1e6,
    }


def ball_screw_speed(p, rail_length):
    """Critical speed, fixed-supported, simplified: n = 15.1 d_r / L^2 x 1e7 (rpm), x 0.8."""
    d = p["drive"]
    L_mm = rail_length * 1000.0
    n_c = 15.1 * d["screw_root_d_mm"] / L_mm**2 * 1e7
    n_ok = 0.8 * n_c
    return {
        "n_crit": n_c,
        "n_allow": n_ok,
        "v_max": n_ok * d["screw_lead_mm"] / 1000 / 60,
    }


def bumper_energy(p, arm=None):
    m, _, _ = moving_mass(p, arm)
    v = p["loads"]["rail_speed"]
    ke = 0.5 * m * v**2
    friction = p["loads"]["friction_coeff"] * m * G
    return {"energy_j": ke, "coast_m_friction_only": ke / friction}


# ---------------------------------------------------------------------------
# Run + report
# ---------------------------------------------------------------------------
def run(p, arm=None):
    W, cases, poses = wrenches(p, arm)
    Ry, Rz = block_loads(W, p)
    P = equivalent_load(Ry, Rz).max(axis=-1)  # worst block, (n_pose, n_case)
    i_pose, i_case = np.unravel_index(np.argmax(P), P.shape)
    P_max = float(P[i_pose, i_case])

    # "typical" scanning case: arm horizontal straight out, tool vertical, 20 N straight down
    typ = copy.deepcopy(p)
    typ["loads"].update(
        {
            "yaw_deg": [0, 0, 1],
            "th1_deg": [0, 0, 1],
            "q2_deg": [0, 0, 1],
            "q3_deg": [-90, -90, 1],
        }
    )
    Wt, ct, _ = wrenches(typ, arm)
    k_down = int(np.where((ct[:, 0] == 0) & np.isclose(ct[:, 3], -1) & (ct[:, 1] == 0))[0][0])
    Ryt, Rzt = block_loads(Wt[:, k_down], typ)
    P_typ = float(equivalent_load(Ryt, Rzt).max())

    # pose envelope vs yaw (for the plot)
    yaws = np.unique(poses[:, 0])
    P_vs_yaw = [float(P[poses[:, 0] == y].max()) for y in yaws]

    # anchors: worst over carriage at either end of travel and centre, per rail length
    anchors = []
    caps = anchor_capacities(p)
    fdyn = p["factors"]["anchor_dynamic_factor"]
    for Lr in p["rail_lengths"]:
        tr = travel(p, Lr)
        T_max = V_max = -np.inf
        for xc in (-tr / 2, 0.0, tr / 2):
            T, V, n = anchor_loads(W * 1.0, p, Lr, xc)
            T_max = max(T_max, float(T.max()))
            V_max = max(V_max, float(V.max()))
        anchors.append(
            {
                "rail_length": Lr,
                "n_anchors": n,
                "tension_n": T_max,
                "shear_n": V_max,
                "tension_design_n": T_max * fdyn,
                "shear_design_n": V_max * fdyn,
            }
        )

    lengths = []
    for Lr in p["rail_lengths"]:
        bd = belt_drive(p, Lr, arm)
        bs = ball_screw_speed(p, Lr)
        lengths.append({"rail_length": Lr, "travel": travel(p, Lr), "belt": bd, "screw": bs})

    m_total, m_arm, m_car = moving_mass(p, arm)
    return {
        "P_max": P_max,
        "worst_pose": poses[i_pose].tolist(),
        "worst_case": cases[i_case].tolist(),
        "worst_wrench": W[i_pose, i_case].tolist(),
        "P_typ": P_typ,
        "typ_wrench": Wt[0, k_down].tolist(),
        "guides": guide_check(p, P_max, P_typ),
        "yaws": yaws.tolist(),
        "P_vs_yaw": P_vs_yaw,
        "anchors": anchors,
        "anchor_caps": caps,
        "lengths": lengths,
        "moving_mass": (m_total, m_arm, m_car),
        "bumper": bumper_energy(p, arm),
        "n_poses": int(poses.shape[0]),
        "n_cases": int(cases.shape[0]),
    }


def fmt(x, nd=1):
    return f"{x:,.{nd}f}"


def report_md(res, p):
    out = []
    w = out.append
    w("# Rail and carriage sizing results")
    w("")
    w("Generated by `analysis/rail/poise_rail.py`. **Every number is calculated** from estimated")
    w("masses and dimensions (see `params_used.json`), except catalogue ratings, which are sourced")
    w("and linked in `docs/rail-and-carriage.md`. Nothing has been built or measured.")
    w("")
    m_total, m_arm, m_car = res["moving_mass"]
    w(
        f"Moving mass: {fmt(m_total, 2)} kg ({fmt(m_arm, 2)} kg arm and turret actuators, "
        f"{fmt(m_car, 2)} kg carriage, J0 actuator and blocks)."
    )
    w(
        f"Load cases: {res['n_poses']:,} arm poses x {res['n_cases']} cases "
        "(tip force in 26 directions or none, rail acceleration -a / 0 / +a)."
    )
    w("")
    w("## Guide blocks")
    w("")
    wp = res["worst_pose"]
    wc = res["worst_case"]
    w(f"- Worst block equivalent load: **{fmt(res['P_max'])} N**")
    w(
        f"  at yaw {wp[0]:.0f} deg, link 1 {wp[1]:.0f} deg, elbow {wp[2]:.0f} deg, "
        f"wrist {wp[3]:.0f} deg; rail accel {wc[0]:+.1f} m/s^2, "
        f"tip force direction ({wc[1]:+.2f}, {wc[2]:+.2f}, {wc[3]:+.2f})"
    )
    ww = res["worst_wrench"]
    w(
        f"  (wrench at block centre: F = ({fmt(ww[0])}, {fmt(ww[1])}, {fmt(ww[2])}) N, "
        f"M = ({fmt(ww[3], 2)}, {fmt(ww[4], 2)}, {fmt(ww[5], 2)}) Nm)"
    )
    w(
        f"- Typical scanning load (arm straight out, 20 N straight down): "
        f"**{fmt(res['P_typ'])} N** on the worst block"
    )
    w("")
    w(
        "| Guide | C (N) | C0 (N) | Static SF C0/P | Meets SF target "
        "| Life, worst (km) | Life, typical (km) |"
    )
    w("|---|---:|---:|---:|---|---:|---:|")
    for g in res["guides"]:
        w(
            f"| {g['guide']} | {fmt(g['C_N'], 0)} | {fmt(g['C0_N'], 0)} | {fmt(g['fs_static'], 0)} "
            f"| {'yes' if g['passes_fs'] else 'NO'} | {g['life_km_worst']:.3g} "
            f"| {g['life_km_typical']:.3g} |"
        )
    w("")
    w(
        f"Static SF target {p['factors']['fs_static_min']}; life uses load factor "
        f"fw = {p['factors']['fw_load']} and a 50 km rated life. Unbranded blocks are derated to "
        f"{p['factors']['clone_derate']:.0%} of the HIWIN rating (assumption)."
    )
    w("")
    w("## Wall anchors")
    w("")
    w(
        f"Per anchor, worst over all load cases with the carriage at either end or the middle. "
        f"Design values include a dynamic factor of {p['factors']['anchor_dynamic_factor']} "
        "(assumption) on top of the static loads."
    )
    w("")
    w(
        "| Rail length (m) | Anchors | Tension (N) | Shear (N) "
        "| Design tension (N) | Design shear (N) |"
    )
    w("|---:|---:|---:|---:|---:|---:|")
    for a in res["anchors"]:
        w(
            f"| {a['rail_length']:.1f} | {a['n_anchors']} | {fmt(a['tension_n'])} | "
            f"{fmt(a['shear_n'])} | {fmt(a['tension_design_n'])} | {fmt(a['shear_design_n'])} |"
        )
    w("")
    w("| Anchor | Ultimate (N) | Working tension (N) | Basis |")
    w("|---|---:|---:|---|")
    for name, c in res["anchor_caps"].items():
        ult = fmt(c["ultimate_n"], 0) if c["ultimate_n"] else "n/a"
        w(f"| {name} | {ult} | {fmt(c['working_n'], 0)} | {c['src']} |")
    w("")
    w("## Drive and rail length")
    w("")
    w(
        "| Rail (m) | Travel (m) | Belt peak force (N) | Motor torque peak (Nm) "
        "| Holding / peak | Belt stiffness mid-travel (N/um) | Ball screw max speed (m/s) |"
    )
    w("|---:|---:|---:|---:|---:|---:|---:|")
    for r in res["lengths"]:
        b, s = r["belt"], r["screw"]
        w(
            f"| {r['rail_length']:.1f} | {r['travel']:.2f} | {fmt(b['force_peak'])} | "
            f"{b['torque_peak']:.2f} | {b['torque_margin']:.1f}x | "
            f"{b['stiffness_n_per_um_mid']:.2f} | {s['v_max']:.2f} |"
        )
    b = res["lengths"][0]["belt"]
    w("")
    w(
        f"Belt drive on a {p['drive']['pulley_teeth']}T HTD 5M pulley: {b['rpm_top']:.0f} rpm and "
        f"{b['step_rate_top']:,.0f} steps/s at {p['loads']['rail_speed']} m/s, "
        f"{b['steps_per_m']:,.0f} steps/m ({b['resolution_um']:.1f} um per microstep at "
        f"{p['drive']['microsteps_per_rev']} steps/rev)."
    )
    w(f"Belt stiffness basis: {BELT_STIFFNESS_NOTE}.")
    w(
        f"Stepper holding stiffness at the carriage (open loop, small angle, k = N T_h / r^2): "
        f"{b['motor_stiffness_n_per_um']:.2f} N/um, so belt + motor in series at mid travel on "
        f"1 m rails: {res['lengths'][1]['belt']['series_stiffness_n_per_um']:.2f} N/um, or "
        f"{res['lengths'][1]['belt']['deflection_um_at_contact']:.0f} um under the full "
        f"{p['loads']['contact_force']:.0f} N along the rail."
    )
    w(
        f"Ball screw: SFU1605 fixed-supported, root diameter {p['drive']['screw_root_d_mm']} mm "
        "(estimate), critical speed x 0.8."
    )
    w("")
    bu = res["bumper"]
    w("## End bumpers")
    w("")
    w(
        f"Kinetic energy at {p['loads']['rail_speed']} m/s: **{bu['energy_j']:.2f} J**. "
        f"With only guide friction to stop it, the carriage would coast about "
        f"{bu['coast_m_friction_only']:.2f} m after a power cut (an unpowered stepper adds some "
        "drag, not counted), so the bumpers at each end must absorb this energy."
    )
    w("")
    return "\n".join(out)


def write_csv(res, path):
    with open(path, "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["yaw_deg", "worst_block_equivalent_load_N"])
        for y, P in zip(res["yaws"], res["P_vs_yaw"], strict=True):
            wr.writerow([f"{y:.0f}", f"{P:.1f}"])


def plot_svgs(res, p, out_dir):
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.patches import Circle, Rectangle
    except ImportError:
        print("matplotlib not installed, skipping plots", file=sys.stderr)
        return
    matplotlib.rcParams["svg.hashsalt"] = "poise"

    # 1. worst block load vs yaw
    fig, ax = plt.subplots(figsize=(6.4, 3.6))
    ax.plot(res["yaws"], res["P_vs_yaw"], marker="o", color="#2a6f97")
    ax.set_xlabel("J0 yaw (deg), 0 = straight out from the wall")
    ax.set_ylabel("Worst block load P (N)")
    ax.set_title("Guide block equivalent load, worst over poses and tip-force directions")
    ax.grid(alpha=0.3)
    ax.set_ylim(bottom=0)
    fig.text(0.01, 0.01, "Calculated from estimated masses. Not measured.", fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "block_load_vs_yaw.svg"), metadata={"Date": None})
    plt.close(fig)

    # 2. layout sketch: front view (looking at the wall) and side view
    lay, wa = p["layout"], p["wall_assembly"]
    Lr = 1.0
    tr = travel(p, Lr)
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 4.2), gridspec_kw={"width_ratios": [3, 1.2]})
    # front view
    eh, ed = wa["extrusion_height_z"], wa["extrusion_depth_y"]
    for z in (lay["rail_spacing_z"] / 2, -lay["rail_spacing_z"] / 2):
        a1.add_patch(Rectangle((-Lr / 2, z - eh / 2), Lr, eh, fc="#eeeeee", ec="k", lw=0.8))
        a1.add_patch(Rectangle((-Lr / 2, z - 0.01), Lr, 0.02, fc="#999999", ec="k", lw=0.5))
    cw = lay["carriage_width_x"]
    a1.add_patch(Rectangle((-cw / 2, -0.15), cw, 0.30, fc="#bcd4e6", ec="k", lw=0.8, alpha=0.9))
    for x in (-lay["block_spacing_x"] / 2, lay["block_spacing_x"] / 2):
        for z in (lay["rail_spacing_z"] / 2, -lay["rail_spacing_z"] / 2):
            a1.add_patch(Rectangle((x - 0.039, z - 0.022), 0.078, 0.044, fc="#555", ec="k"))
    xs, zs = anchor_grid(p, Lr)
    for x, z in zip(xs, zs, strict=True):
        a1.add_patch(Circle((x, z), 0.012, fc="#c1121f", ec="k", lw=0.5))
    for s in (-1, 1):
        a1.plot([s * Lr / 2 * 0.96] * 2, [-0.05, 0.05], color="#e09f3e", lw=4)
    a1.annotate(
        "",
        xy=(tr / 2, -0.24),
        xytext=(-tr / 2, -0.24),
        arrowprops={"arrowstyle": "<->", "color": "k"},
    )
    a1.text(
        0,
        -0.27,
        f"carriage centre travel {tr:.2f} m (1.0 m rails)",
        ha="center",
        fontsize=8,
    )
    a1.text(-Lr / 2, 0.2, "2080 extrusion per rail, red = lag screws into 16 in studs", fontsize=8)
    a1.text(0, 0.0, "carriage", ha="center", va="center", fontsize=8)
    a1.text(Lr / 2 * 0.93, 0.0, "switches", ha="right", va="center", fontsize=7)
    a1.set_xlim(-0.6, 0.6)
    a1.set_ylim(-0.32, 0.28)
    a1.set_aspect("equal")
    a1.set_title("Front view (looking at the wall)", fontsize=9)
    a1.set_xlabel("x along rail (m)")
    # side view
    by = wa["block_face_y"]
    a2.add_patch(Rectangle((-0.05, -0.3), 0.05, 0.6, fc="#d8c3a5", ec="k", lw=0.5, hatch="//"))
    for z in (lay["rail_spacing_z"] / 2, -lay["rail_spacing_z"] / 2):
        a2.add_patch(Rectangle((0, z - eh / 2), ed, eh, fc="#eeeeee", ec="k", lw=0.8))
        a2.add_patch(Rectangle((ed, z - 0.022), by - ed, 0.044, fc="#555", ec="k"))
    a2.add_patch(Rectangle((by, -0.15), 0.008, 0.30, fc="#bcd4e6", ec="k"))
    jy = by + lay["j0_axis_y"]
    a2.add_patch(Rectangle((by, -0.13), lay["j0_axis_y"] + 0.07, 0.012, fc="#bcd4e6", ec="k"))
    a2.add_patch(Rectangle((jy - 0.05, -0.118), 0.10, 0.08, fc="#7a9e7e", ec="k"))
    a2.plot([jy, jy], [-0.2, 0.2], "k-.", lw=0.7)
    a2.text(jy, 0.21, "J0 axis", ha="center", fontsize=7)
    a2.text(jy, -0.08, "J0", ha="center", fontsize=7, color="w")
    a2.text(-0.045, 0.31, "wall", fontsize=7)
    a2.set_xlim(-0.06, 0.36)
    a2.set_ylim(-0.32, 0.28)
    a2.set_aspect("equal")
    a2.set_title("Side view", fontsize=9)
    a2.set_xlabel("y out of wall (m)")
    fig.text(0.01, 0.01, "Concept layout from estimated dimensions, not CAD.", fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "rail_layout.svg"), metadata={"Date": None})
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("--params", help="JSON file with partial overrides")
    ap.add_argument("--dump-params", action="store_true")
    ap.add_argument("--out", default=os.path.join(HERE, "output"))
    ap.add_argument("--no-plots", action="store_true")
    args = ap.parse_args(argv)
    p = copy.deepcopy(DEFAULT_PARAMS)
    if args.dump_params:
        json.dump(p, sys.stdout, indent=2)
        print()
        return 0
    if args.params:
        with open(args.params) as f:
            deep_update(p, json.load(f))
    res = run(p)
    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.out, "rail_results.md"), "w") as f:
        f.write(report_md(res, p))
    write_csv(res, os.path.join(args.out, "block_load_vs_yaw.csv"))
    with open(os.path.join(args.out, "params_used.json"), "w") as f:
        json.dump(p, f, indent=2)
        f.write("\n")
    if not args.no_plots:
        plot_svgs(res, p, args.out)
    print(report_md(res, p))
    return 0


if __name__ == "__main__":
    sys.exit(main())
