"""Sanity checks for poise_rail.py. Run with:  python -m pytest analysis/rail"""

import copy
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import poise_rail as pr  # noqa: E402


def params():
    return copy.deepcopy(pr.DEFAULT_PARAMS)


def coarse(p):
    """A small pose grid so tests run fast."""
    p["loads"].update(
        {
            "yaw_deg": [-90, 90, 45],
            "th1_deg": [-90, 90, 45],
            "q2_deg": [-150, 150, 75],
            "q3_deg": [-120, 120, 120],
        }
    )
    return p


def reactions_balance(W, p):
    """Rebuild the block reactions and check they cancel the applied wrench."""
    Ry, Rz = pr.block_loads(np.array(W, float), p)
    lx = p["layout"]["block_spacing_x"]
    hz = p["layout"]["rail_spacing_z"]
    xs = np.array([-lx / 2, lx / 2, -lx / 2, lx / 2])
    zs = np.array([hz / 2, hz / 2, -hz / 2, -hz / 2])
    F = np.array([0.0, Ry.sum(), Rz.sum()])
    M = np.zeros(3)
    for x, z, ry, rz in zip(xs, zs, Ry, Rz, strict=True):
        M += np.cross([x, 0.0, z], [0.0, ry, rz])
    return F, M


def test_pure_pull_out_shares_equally():
    p = params()
    Ry, Rz = pr.block_loads(np.array([0, 100.0, 0, 0, 0, 0]), p)
    assert np.allclose(Ry, -25.0)
    assert np.allclose(Rz, 0.0)


def test_roll_moment_is_a_couple_between_rails():
    """Mx (about the rail axis) loads the top and bottom rail in opposite directions."""
    p = params()
    Mx = 18.0
    Ry, _ = pr.block_loads(np.array([0, 0, 0, Mx, 0, 0]), p)
    h = p["layout"]["rail_spacing_z"]
    assert np.allclose(np.abs(Ry), Mx / h / 2)
    assert Ry[0] == Ry[1] and Ry[2] == Ry[3] and Ry[0] == -Ry[2]


def test_reactions_balance_any_wrench():
    p = params()
    rng = np.random.default_rng(1)
    for _ in range(20):
        W = rng.normal(size=6) * [0, 50, 50, 10, 10, 10]
        F, M = reactions_balance(W, p)
        assert np.allclose(F[1:], -W[1:3], atol=1e-9)
        assert np.allclose(M, -W[3:], atol=1e-9)


def test_single_point_mass_wrench():
    """Hand check: arm reduced to one 1 kg mass straight out from the wall at J1 height."""
    p = params()
    p["carriage_masses"] = {}
    p["loads"]["contact_force"] = 0.0
    p["loads"]["rail_accel"] = 0.0
    for k in ("yaw_deg", "th1_deg", "q2_deg", "q3_deg"):
        p["loads"][k] = [0, 0, 1]
    arm = copy.deepcopy(pr.ps.DEFAULT_PARAMS)
    arm["masses"] = {"m": [1.0, "link1", 0.4]}
    arm["base_masses"] = {}
    W, _, _ = pr.wrenches(p, arm)
    w = W[0, 0]
    y = p["layout"]["j0_axis_y"] + arm["geometry"]["j0_to_j1_offset"] + 0.4
    assert math.isclose(w[2], -pr.G, rel_tol=1e-9)
    assert math.isclose(w[3], -pr.G * y, rel_tol=1e-9)  # Mx = y * Fz
    assert abs(w[4]) < 1e-9 and abs(w[5]) < 1e-9


def test_lag_screw_equation():
    # 125.4 * 0.42^1.5 * 7.94^0.75 * 63.5, worked by hand: about 10.25 kN
    assert math.isclose(pr.lag_screw_ultimate_n(0.42, 7.94, 63.5), 10252, rel_tol=2e-3)


def test_ball_screw_critical_speed():
    p = params()
    s = pr.ball_screw_speed(p, 1.0)
    assert math.isclose(s["n_crit"], 15.1 * 12.9 / 1000**2 * 1e7, rel_tol=1e-9)
    assert math.isclose(s["v_max"], 0.8 * s["n_crit"] * 5 / 1000 / 60, rel_tol=1e-9)


def test_anchor_pull_out_shares_equally():
    p = params()
    p["wall_assembly"]["mass"] = 0.0
    W = np.array([[0, 60.0, 0, 0, 0, 0]])
    T, V, n = pr.anchor_loads(W, p, 1.0, 0.0)
    assert n == 12
    # the carriage pull-out also creates moments about the wall only through its offset,
    # which is zero for a pure y force on the y axis
    assert np.allclose(T, 5.0)
    assert np.allclose(V, 0.0)


def test_run_coarse_grid_is_sane():
    p = coarse(params())
    res = pr.run(p)
    m_total = res["moving_mass"][0]
    # the worst block carries at least its share of the weight
    assert res["P_max"] > m_total * pr.G / 4
    for g in res["guides"]:
        assert g["fs_static"] > 1.0
    assert res["anchors"][0]["tension_n"] > 0
    assert res["lengths"][1]["travel"] > 0.5


def test_model_rail_travel_matches_this_script():
    """model/poise_arm.toml's rail limit is the travel this script gives for 1.0 m rails."""
    p = params()
    assert pr._G.limits["rail"].upper == pytest.approx(pr.travel(p, 1.0), abs=1e-9)


def test_carriage_masses_cover_the_model_carriage():
    p = params()
    _, _, m_car = pr.moving_mass(p)
    assert m_car == pytest.approx(pr._MODEL.total_mass(("carriage",)))
