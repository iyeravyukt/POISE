"""Sanity checks for poise_sizing.py. Run with:  python -m pytest analysis/sizing"""
import copy
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import poise_sizing as ps  # noqa: E402


def tip_mass_only_params(r1=1.0, r2=1.0, m=1.0):
    p = copy.deepcopy(ps.DEFAULT_PARAMS)
    p["masses"] = {"tip_mass": [m, "tool", p["geometry"]["L_tool"]]}
    p["link_rod_inertia"] = {}
    p["belts"]["r1"] = r1
    p["belts"]["r2"] = r2
    return p


def close(a, b, tol=1e-5):
    return abs(a - b) <= tol * max(1.0, abs(b))


def test_parallelogram_gravity_split():
    """With 1:1 belts, each actuator holds the tip mass times its own link's lever arm."""
    p = tip_mass_only_params()
    g = p["geometry"]
    a = ps.actuator_angles(0.0, 0.0, 0.0, p)
    t1, t2, t3 = ps.gravity_torques(a, p)
    mg = 1.0 * ps.G
    # a1 moves link 1 only (link 2 keeps its absolute angle); the tool turns with link 1
    # because the J3 drive stator rides on link 1.
    assert close(t1, mg * (g["L1"] + g["L_tool"]))
    assert close(t2, mg * g["L2"])
    assert close(t3, mg * g["L_tool"])


def test_belt_ratio_scales_drive_torque():
    """Doubling the belt-1 ratio halves the J2 drive torque for a mass carried by link 2."""
    p1 = tip_mass_only_params(r1=1.0)
    p2 = tip_mass_only_params(r1=2.0)
    for p in (p1, p2):
        p["masses"] = {"wrist_mass": [1.0, "link2", p["geometry"]["L2"]]}
    a1 = ps.actuator_angles(0.0, 0.0, 0.0, p1)
    a2 = ps.actuator_angles(0.0, 0.0, 0.0, p2)
    assert close(ps.gravity_torques(a2, p2)[1], ps.gravity_torques(a1, p1)[1] / 2)


def test_total_gravity_moment_conserved():
    """J1 actuator + J2 drive torque add up to the whole arm's moment about J1 for 1:1 belts
    when only link-2 masses are present."""
    p = tip_mass_only_params()
    p["masses"] = {"wrist_mass": [1.0, "link2", p["geometry"]["L2"]]}
    a = ps.actuator_angles(0.0, 0.0, 0.0, p)
    t1, t2, _ = ps.gravity_torques(a, p)
    total = 1.0 * ps.G * (p["geometry"]["L1"] + p["geometry"]["L2"])
    assert close(t1 + t2, total)


def test_htd5m_rating_matches_table():
    # 9 mm, 20 teeth: 0.030 kW at 100 rpm -> 2.865 Nm
    assert close(ps.htd5m_rated_torque(20, 9), 30.0 / (2 * math.pi * 100 / 60), 1e-9)
    # wider belts carry more
    assert ps.htd5m_rated_torque(20, 25) > ps.htd5m_rated_torque(20, 15) > ps.htd5m_rated_torque(20, 9)


def test_default_run_is_sane():
    res = ps.run(copy.deepcopy(ps.DEFAULT_PARAMS))
    acts = {a["actuator"]: a for a in res["actuators"]}
    j1 = acts["J1 shoulder"]
    assert j1["gravity_max"] > 0
    assert j1["peak_req"] >= j1["continuous_req"] >= j1["gravity_max"]
    assert res["rail"]["force_peak"] > res["rail"]["force_cont"] > 0


def _load_toml(path):
    if sys.version_info >= (3, 11):
        import tomllib
    else:  # pragma: no cover
        import tomli as tomllib
    with open(path, "rb") as fh:
        return tomllib.load(fh)


def test_params_come_from_the_shared_model():
    """Geometry, masses and belts are read from model/poise_arm.toml, not typed in here."""
    from poise.params import load_arm_params

    arm = load_arm_params()
    g = ps.DEFAULT_PARAMS["geometry"]
    assert (g["L1"], g["L2"], g["L_tool"]) == (arm.geometry.link1, arm.geometry.link2, arm.geometry.tool)
    b = ps.DEFAULT_PARAMS["belts"]
    assert b["driver_teeth_1"] == arm.belts["drive2_teeth"]
    assert b["r1"] == arm.belts["driven2_teeth"] / arm.belts["drive2_teeth"]


def test_cycloid_examples_carry_the_sized_torque():
    """The cycloid examples (and through them the test stand) use this script's peak torques.

    Fails when the sizing moves by more than rounding: update output_torque_nm in
    tools/cycloid/examples/*.toml, regenerate the designs and run cad/j1-test-stand/stand_calcs.py.
    """
    res = ps.run(copy.deepcopy(ps.DEFAULT_PARAMS))
    acts = {a["actuator"]: a for a in res["actuators"]}
    j1 = acts["J1 shoulder"]["peak_req"]
    j3 = acts["J3 wrist drive (at elbow)"]["peak_req"]
    ex = os.path.join(ps.REPO, "tools", "cycloid", "examples")
    for name in ("j1_shoulder_15to1.toml", "j1_shoulder_15to1_revb.toml"):
        t = _load_toml(os.path.join(ex, name))["loads"]["output_torque_nm"]
        assert abs(t - j1) <= 0.05, f"{name}: {t} N*m vs sized J1 peak {j1:.2f} N*m"
    t3 = _load_toml(os.path.join(ex, "j3_wrist_10to1.toml"))["loads"]["output_torque_nm"]
    assert abs(t3 - j3) <= 0.05, f"j3_wrist_10to1.toml: {t3} N*m vs sized J3 peak {j3:.2f} N*m"
