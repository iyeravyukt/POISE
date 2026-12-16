import math

import numpy as np
import pytest

from poise import JointState, UnreachableError, forward_kinematics, inverse_kinematics
from poise.kinematics import jacobian


def test_straight_out_pose(geom):
    q = JointState(0.2, 0.0, 0.0, 0.0, 0.0)
    pose = forward_kinematics(geom, q)
    reach = geom.shoulder_offset + geom.link1 + geom.link2 + geom.tool
    expected = [0.2, geom.turret_offset_y + reach, geom.turret_offset_z + geom.shoulder_height]
    np.testing.assert_allclose(pose.position, expected, atol=1e-12)
    assert pose.pitch == 0.0


def test_turret_rotates_toward_minus_x(geom):
    q = JointState(0.0, math.pi / 2, 0.0, 0.0, 0.0)
    p = forward_kinematics(geom, q).position
    assert p[0] < 0
    assert p[1] == pytest.approx(geom.turret_offset_y)


def test_positive_shoulder_lifts(geom):
    lo = forward_kinematics(geom, JointState(0, 0, 0.0, 0, 0)).position
    hi = forward_kinematics(geom, JointState(0, 0, 0.3, 0, 0)).position
    assert hi[2] > lo[2]


def test_tool_pointing_down(geom):
    q = JointState(0.0, 0.0, 0.0, -math.pi / 2, 0.0)
    p = forward_kinematics(geom, q)
    assert p.pitch == pytest.approx(-math.pi / 2)
    expected_z = geom.turret_offset_z + geom.shoulder_height - geom.link2 - geom.tool
    assert p.position[2] == pytest.approx(expected_z)


@pytest.mark.parametrize("elbow_up", [True, False])
def test_ik_round_trip_random(geom, elbow_up):
    rng = np.random.default_rng(0)
    for _ in range(500):
        q = JointState(
            rail=rng.uniform(-1, 1),
            turret=rng.uniform(-math.pi, math.pi),
            shoulder=rng.uniform(-1.2, 1.2),
            elbow=-rng.uniform(0.1, 2.8) if elbow_up else rng.uniform(0.1, 2.8),
            wrist=rng.uniform(-1.5, 1.5),
        )
        pose = forward_kinematics(geom, q)
        sol = inverse_kinematics(geom, pose.position, pose.pitch, rail=q.rail, elbow_up=elbow_up)
        np.testing.assert_allclose(forward_kinematics(geom, sol).position, pose.position, atol=1e-9)
        pitch_err = math.remainder(forward_kinematics(geom, sol).pitch - pose.pitch, 2 * math.pi)
        assert pitch_err == pytest.approx(0, abs=1e-9)


def test_ik_default_rail_faces_wall_out(geom):
    target = [0.4, 0.6, 0.2]
    q = inverse_kinematics(geom, target, pitch=-math.pi / 2)
    assert q.rail == pytest.approx(0.4)
    assert q.turret == pytest.approx(0.0)
    np.testing.assert_allclose(forward_kinematics(geom, q).position, target, atol=1e-9)


def test_ik_two_elbow_solutions_differ(geom):
    target = [0.0, 0.6, 0.1]
    up = inverse_kinematics(geom, target, pitch=-math.pi / 2, elbow_up=True)
    down = inverse_kinematics(geom, target, pitch=-math.pi / 2, elbow_up=False)
    assert up.elbow < 0 < down.elbow
    for q in (up, down):
        np.testing.assert_allclose(forward_kinematics(geom, q).position, target, atol=1e-9)


def test_ik_unreachable(geom):
    with pytest.raises(UnreachableError):
        inverse_kinematics(geom, [0.0, 5.0, 0.0], pitch=0.0)


def test_ik_respects_limits(limited_geom):
    # Reachable geometrically, but needs a shoulder angle below -30 degrees.
    target = forward_kinematics(
        limited_geom, JointState(0, 0, math.radians(-60), math.radians(-10), 0)
    ).position
    with pytest.raises(UnreachableError, match="shoulder"):
        inverse_kinematics(limited_geom, target, pitch=math.radians(-70))
    q = inverse_kinematics(limited_geom, target, pitch=math.radians(-70), enforce_limits=False)
    np.testing.assert_allclose(forward_kinematics(limited_geom, q).position, target, atol=1e-9)


def test_jacobian_matches_finite_difference(geom):
    rng = np.random.default_rng(1)
    for _ in range(20):
        q0 = rng.uniform(-1, 1, 5)
        jac = jacobian(geom, JointState.from_array(q0))
        eps = 1e-6
        for i in range(5):
            dq = np.zeros(5)
            dq[i] = eps
            p_plus = forward_kinematics(geom, JointState.from_array(q0 + dq)).position
            p_minus = forward_kinematics(geom, JointState.from_array(q0 - dq)).position
            np.testing.assert_allclose(jac[:3, i], (p_plus - p_minus) / (2 * eps), atol=1e-6)
