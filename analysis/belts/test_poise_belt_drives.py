"""Sanity checks for the belt drive calculations against hand calculations."""

import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import poise_belt_drives as bd  # noqa: E402


def test_pitch_and_outside_diameters_match_catalogue():
    # Optibelt 305M25: PD 47.75, OD 46.61. 605M25: PD 95.49, OD 94.35. 245M9: 38.2 / 37.06.
    assert bd.pitch_dia(30) == pytest.approx(47.75, abs=0.01)
    assert bd.outside_dia(30) == pytest.approx(46.61, abs=0.01)
    assert bd.pitch_dia(60) == pytest.approx(95.49, abs=0.01)
    assert bd.outside_dia(60) == pytest.approx(94.35, abs=0.01)
    assert bd.outside_dia(24) == pytest.approx(37.06, abs=0.01)


def test_belt_length_equal_pulleys_is_two_c_plus_circumference():
    c, d = 300.0, 50.0
    assert bd.open_belt_length(c, d, d) == pytest.approx(2 * c + math.pi * d)


def test_belt_length_matches_textbook_approximation():
    c, d, big = 386.0, 47.75, 95.49
    approx = 2 * c + math.pi * (d + big) / 2 + (big - d) ** 2 / (4 * c)
    assert bd.open_belt_length(c, d, big) == pytest.approx(approx, abs=0.05)


def test_center_for_length_inverts_length():
    c = bd.center_for_length(1000.0, 47.75, 95.49)
    assert bd.open_belt_length(c, 47.75, 95.49) == pytest.approx(1000.0, abs=1e-6)


def test_idler_geometry_small_deflection():
    # Extra length ~ 2 delta^2 / span for a mid-span idler and small delta.
    span, delta = 400.0, 5.0
    assert bd.idler_extra_length(delta, span) == pytest.approx(2 * delta**2 / span, rel=0.01)
    assert bd.idler_deflection_for(bd.idler_extra_length(12.0, span), span) == pytest.approx(12.0)


@pytest.fixture(scope="module")
def results():
    return [bd.analyse(d) for d in bd.DRIVES]


def test_tension_rule_keeps_slack_side_taut(results):
    for r in results:
        assert r["t2_peak"] == pytest.approx(bd.SLACK_FRACTION * r["te_peak"])
        assert r["t1_peak"] - r["t2_peak"] == pytest.approx(r["te_peak"])
        assert r["t1_over_allow"] < 1.0


def test_hub_load_is_about_twice_ti(results):
    for r in results:
        assert r["hub_static"] == pytest.approx(2 * r["ti"], rel=0.01)


def test_effective_pull_hand_calc(results):
    r1 = results[0]
    assert r1["te_peak"] == pytest.approx(bd.DRIVES[0].torque_peak / (0.04775 / 2), rel=1e-3)


def test_model_link_lengths_match_stock_belt_centres(results):
    """model/poise_arm.toml link1/link2 must be the centre distance the stock belts give."""
    for r in results:
        assert r["model_center"] == pytest.approx(r["c_nominal"], abs=0.5)


def test_torques_come_from_the_sizing():
    assert 5.0 < bd.DRIVES[0].torque_peak < 8.0  # J2 drive, about 6.3 Nm (calculated)
    assert bd.DRIVES[1].torque_peak < bd.DRIVES[0].torque_peak


def test_stiffness_matches_sim_formula(results):
    # Sim: k = 2 EA w / span * r^2. Same formula here with this design's numbers.
    for d, r in zip(bd.DRIVES, results, strict=True):
        k = 2 * r["csp"] * d.width_mm / (r["free_span"] / 1000) * (r["driven_pd"] / 2000) ** 2
        assert r["k_joint_belt"] == pytest.approx(k)


def test_belts_pass_service_factor_and_teeth_in_mesh(results):
    for r in results:
        assert r["rating_over_peak"] >= 1.5
        assert r["teeth_in_mesh"] >= 6


def test_bearings_fit_inside_small_pulleys(results):
    for r in results:
        assert r["wall_under_teeth"] > 3.0


def test_coupling_signs():
    c = bd.coupling_examples()
    j = c["move_j1_10deg_joint_deg"]
    assert j[3] == pytest.approx(-5.0)
    assert j[4] == pytest.approx(2.5)


def test_fusion_parameters_have_unique_names(results):
    names = [r["Name"] for r in bd.fusion_parameters(results)]
    assert len(names) == len(set(names))
