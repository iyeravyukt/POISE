import math

import numpy as np
import pytest

from poise import JointState
from poise.kinematics import jacobian
from poise.statics import GRAVITY, PointMass, joint_torques


def test_horizontal_arm_point_mass(geom):
    q = JointState(0, 0, 0, 0, 0)
    m = PointMass("payload", "tool", geom.tool, 1.0)
    tau = joint_torques(geom, q, [m])
    w = GRAVITY
    # Each pitch joint holds weight * horizontal lever arm, positive (lifting).
    assert tau[2] == pytest.approx(w * (geom.link1 + geom.link2 + geom.tool))
    assert tau[3] == pytest.approx(w * (geom.link2 + geom.tool))
    assert tau[4] == pytest.approx(w * geom.tool)
    assert tau[0] == pytest.approx(0)
    assert tau[1] == pytest.approx(0)


def test_vertical_link_has_no_gravity_torque(geom):
    q = JointState(0, 0, math.pi / 2, 0, 0)
    tau = joint_torques(geom, q, [PointMass("m", "link2", 0.1, 2.0)])
    assert tau[2] == pytest.approx(0, abs=1e-12)


def test_mass_on_link1_does_not_load_elbow(geom):
    q = JointState(0, 0, 0.2, -0.5, 0.1)
    tau = joint_torques(geom, q, [PointMass("j3_actuator", "link1", geom.link1, 0.8)])
    assert tau[3] == 0 and tau[4] == 0
    assert tau[2] > 0


def test_tip_force_matches_jacobian_transpose(geom):
    rng = np.random.default_rng(3)
    for _ in range(20):
        q = JointState.from_array(rng.uniform(-1, 1, 5))
        f = rng.normal(size=3)
        tau = joint_torques(geom, q, [], tip_force=f)
        np.testing.assert_allclose(tau, -jacobian(geom, q)[:3].T @ f, atol=1e-12)


def test_rejects_unknown_body():
    with pytest.raises(ValueError):
        PointMass("x", "link3", 0.1, 1.0)
