"""URDF generator and shared parameter file checks.

These use the real model/poise_arm.toml (placeholder values) because the point
is that the committed URDF, the parameter file and the kinematics code agree.
"""

import dataclasses
import importlib.util
import math

import numpy as np
import pytest

from poise import JointState, forward_kinematics
from poise.params import load_arm_params, repo_root
from poise.urdf import (
    UrdfModel,
    body_inertial,
    check_forward_kinematics,
    check_gravity_torques,
    default_urdf_path,
    urdf_string,
)


@pytest.fixture(scope="module")
def params():
    return load_arm_params()


@pytest.fixture(scope="module")
def urdf_text(params):
    return urdf_string(params)


def test_committed_urdf_is_up_to_date(urdf_text):
    path = default_urdf_path()
    assert path.read_text() == urdf_text, "run `python -m poise.urdf generate`"


def test_urdf_fk_matches_kinematics(params, urdf_text):
    assert check_forward_kinematics(params, urdf_text, n=500) < 1e-9


def test_urdf_gravity_matches_statics(params, urdf_text):
    assert check_gravity_torques(params, urdf_text, n=200) < 1e-4


def test_fk_check_catches_a_wrong_link_length(params, urdf_text):
    g = dataclasses.replace(params.geometry, link1=params.geometry.link1 + 0.01)
    wrong = dataclasses.replace(params, geometry=g)
    assert check_forward_kinematics(wrong, urdf_text, n=50) > 1e-3


def test_gravity_check_catches_a_wrong_mass(params, urdf_text):
    masses = tuple(
        dataclasses.replace(m, kg=m.kg * 1.2) if m.body == "tool" else m for m in params.masses
    )
    wrong = dataclasses.replace(params, masses=masses)
    assert check_gravity_torques(wrong, urdf_text, n=50) > 0.05


def test_every_moving_link_has_a_valid_inertia(params):
    for body in ("carriage", "turret", "link1", "link2", "tool"):
        ine = body_inertial(params, body)
        assert ine is not None and ine.mass > 0
        eig = np.linalg.eigvalsh(ine.inertia)
        assert np.all(eig > 0), body
        # Triangle inequality for a physical inertia tensor.
        a, b, c = sorted(eig)
        assert a + b >= c - 1e-12


def test_urdf_tree_and_limits(params, urdf_text):
    model = UrdfModel(urdf_text)
    assert model.root == "base_link"
    movable = [j for j in model.joints.values() if j.type != "fixed"]
    assert [j.name for j in movable] == ["rail", "turret", "shoulder", "elbow", "wrist"]
    assert model.joints["rail"].type == "prismatic"


def test_zero_pose_tip_position(params):
    g = params.geometry
    tip = forward_kinematics(g, JointState(0, 0, 0, 0, 0)).position
    reach = g.shoulder_offset + g.link1 + g.link2 + g.tool
    np.testing.assert_allclose(
        tip, [0, g.turret_offset_y + reach, g.turret_offset_z + g.shoulder_height]
    )


def _load_sizing():
    path = repo_root() / "analysis" / "sizing" / "poise_sizing.py"
    spec = importlib.util.spec_from_file_location("poise_sizing", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_parameter_file_matches_torque_sizing(params):
    """The torque sizing builds its arm parameters from model/poise_arm.toml: check it does."""
    sizing = _load_sizing().DEFAULT_PARAMS
    g = params.geometry
    sg = sizing["geometry"]
    assert (g.link1, g.link2, g.tool) == (sg["L1"], sg["L2"], sg["L_tool"])
    assert g.shoulder_offset == sg["j0_to_j1_offset"]
    by_name = {m.name: m for m in params.masses}
    for name, (kg, body, at) in sizing["masses"].items():
        m = by_name[name]
        assert (m.kg, m.body, m.at) == (kg, body, at), name
    for name, (kg, _radius) in sizing["base_masses"].items():
        assert by_name[name].kg == kg and by_name[name].body == "turret"
    assert params.total_mass(("carriage",)) == pytest.approx(sizing["carriage_and_j0_mass"])
    b = sizing["belts"]
    assert (b["center_distance_1"], b["center_distance_2"]) == (g.link1, g.link2)
    for joint, key in (("shoulder", "th1"), ("elbow", "q2"), ("wrist", "q3")):
        lo, hi, _ = sizing["pose_range_deg"][key]
        lim = g.limits[joint]
        assert lim.lower == pytest.approx(math.radians(lo))
        assert lim.upper == pytest.approx(math.radians(hi))
    k2 = 1 / sizing["belts"]["r1"]
    k3 = 1 / sizing["belts"]["r2"]
    assert params.coupling.k2 == pytest.approx(k2) and params.coupling.k3 == pytest.approx(k3)


def test_parameter_file_matches_sim_assumptions(params):
    from poise.sim import assumed_parameters

    sim = assumed_parameters()
    g = params.geometry
    assert sim.arm.link_lengths == (g.link1, g.link2, g.tool)
    assert sim.transmission.belt_ratio == (params.coupling.k2, params.coupling.k3)
    by_name = {m.name: m for m in params.masses}
    for el in sim.arm.masses:
        assert by_name[el.name].kg == pytest.approx(el.mass), el.name
        assert by_name[el.name].at == pytest.approx(el.distance), el.name
    assert sim.transmission.belt_span == (g.link1, g.link2)
    assert sim.transmission.belt_width_mm == tuple(float(w) for w in params.belts["width_mm"])


def test_link_masses_follow_link_length(params):
    """Masses tagged "end" / "mid" in the toml sit at the end / middle of their link."""
    g = params.geometry
    assert params.mass("j3_drive_actuator_at_elbow").at == g.link1
    assert params.mass("wrist_pulley_bearings_encoder").at == g.link2
    assert params.mass("link1_structure_and_belt1").at == pytest.approx(g.link1 / 2)
    assert params.mass("link1_structure_and_belt1").length == g.link1


def test_belt_pulleys_from_teeth(params):
    # HTD 5M: pitch radius = teeth x 5 mm / 2 pi
    assert params.pulley_pitch_radius(0, "drive") == pytest.approx(30 * 0.005 / (2 * math.pi))
    assert params.pulley_pitch_radius(1, "driven") == pytest.approx(48 * 0.005 / (2 * math.pi))
