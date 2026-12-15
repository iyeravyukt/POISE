import numpy as np
import pytest

from poise import BeltCoupling, JointState


def test_moving_shoulder_alone_moves_elbow():
    c = BeltCoupling(k2=1.5, k3=1.0)
    q = c.actuator_to_joint([0, 0, 0.2, 0.0, 0.0])
    assert q.shoulder == pytest.approx(0.2)
    assert q.elbow == pytest.approx(-1.5 * 0.2)
    # Wrist actuator on link 1 sees the elbow motion too.
    assert q.wrist == pytest.approx(-1.0 * q.elbow)


def test_round_trip():
    c = BeltCoupling.from_teeth(20, 30, 18, 36)
    q = JointState(0.1, 0.4, 0.3, -1.1, 0.7)
    act = c.joint_to_actuator(q)
    np.testing.assert_allclose(c.actuator_to_joint(act).as_array(), q.as_array(), atol=1e-12)


def test_hold_elbow_fixed_while_shoulder_moves():
    c = BeltCoupling(k2=0.5, k3=2.0)
    a = c.joint_to_actuator(JointState(0, 0, 0.0, 0.3, 0.0))
    b = c.joint_to_actuator(JointState(0, 0, 0.5, 0.3, 0.0))
    # To keep the elbow still, alpha2 must follow the shoulder 1:1.
    assert b[3] - a[3] == pytest.approx(0.5)


def test_uncoupled_wrist_layout():
    c = BeltCoupling(k2=1.0, k3=2.0, wrist_drive_on_link1=False)
    q = c.actuator_to_joint([0, 0, 0.0, 0.5, 0.25])
    assert q.wrist == pytest.approx(0.5)


def test_torque_map_is_virtual_work_consistent():
    c = BeltCoupling(k2=1.3, k3=0.8)
    rng = np.random.default_rng(2)
    tau_joint = rng.normal(size=5)
    d_act = rng.normal(size=5)
    d_joint = c.matrix() @ d_act
    tau_act = c.joint_torque_to_actuator(tau_joint)
    assert tau_act @ d_act == pytest.approx(tau_joint @ d_joint)


def test_rejects_bad_ratio():
    with pytest.raises(ValueError):
        BeltCoupling(k2=0.0, k3=1.0)
