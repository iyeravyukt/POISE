"""Checks on the force-control simulation (poise.sim).

These test that the model is internally consistent (physics, coupling,
sign conventions), not that its assumed parameters are right.
"""

import math
from dataclasses import replace

import numpy as np
import pytest

from poise import ArmGeometry, BeltCoupling
from poise.kinematics import JointState
from poise.sim import (
    AdmittanceController,
    ForcePIController,
    GelPhantom,
    ImpedanceController,
    PlanarArm,
    Plant,
    Scenario,
    assumed_parameters,
    coupling_matrix,
    run,
)
from poise.sim.plant import DriveCommand, deadband
from poise.statics import PointMass, joint_torques

BODY_NAMES = ("link1", "link2", "tool")
SHORT = Scenario(x_end=0.43)  # 1.5 s slide keeps tests quick


@pytest.fixture(scope="module")
def params():
    return assumed_parameters()


@pytest.fixture(scope="module")
def arm(params):
    return PlanarArm(params.arm)


def test_gravity_matches_statics_module(params, arm):
    l1, l2, lt = params.arm.link_lengths
    geom = ArmGeometry(link1=l1, link2=l2, tool=lt)
    masses = [PointMass(e.name, BODY_NAMES[e.body], e.distance, e.mass) for e in params.arm.masses]
    for q in ([0.3, -1.2, -0.6], [-0.4, 0.9, 0.2], [1.0, -2.0, 1.5]):
        expected = joint_torques(geom, JointState(0.0, 0.0, *q), masses)[2:]
        np.testing.assert_allclose(arm.gravity(q), expected, rtol=1e-9, atol=1e-9)


def test_mass_matrix_symmetric_positive_definite(arm):
    for q in ([0.0, 0.0, 0.0], [0.5, -1.5, 0.7]):
        m = arm.mass_matrix(q)
        np.testing.assert_allclose(m, m.T, atol=1e-12)
        assert np.all(np.linalg.eigvalsh(m) > 0)


def test_jacobian_matches_finite_difference(arm):
    q = np.array([0.4, -1.1, -0.9])
    jac = arm.jacobian(q)
    eps = 1e-7
    for j in range(3):
        dq = np.zeros(3)
        dq[j] = eps
        np.testing.assert_allclose(
            (arm.pose(q + dq) - arm.pose(q - dq)) / (2 * eps), jac[:, j], atol=1e-6
        )


def test_inverse_kinematics_round_trip(arm):
    q = arm.inverse(0.45, -0.22, -math.pi / 2)
    np.testing.assert_allclose(arm.pose(q), [0.45, -0.22, -math.pi / 2], atol=1e-12)


def test_free_swing_conserves_energy(arm):
    """Unactuated arm falling under gravity: RK4 should keep total energy constant."""
    q, qd = np.array([0.3, -0.5, 0.2]), np.zeros(3)

    def f(state):
        mm, bias = arm.terms(state[:3], state[3:])
        return np.concatenate([state[3:], np.linalg.solve(mm, -bias)])

    s = np.concatenate([q, qd])
    e0 = arm.kinetic_energy(q, qd) + arm.potential_energy(q)
    h = 2e-4
    for _ in range(2500):  # 0.5 s of swinging
        k1 = f(s)
        k2 = f(s + h / 2 * k1)
        k3 = f(s + h / 2 * k2)
        k4 = f(s + h * k3)
        s = s + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    e1 = arm.kinetic_energy(s[:3], s[3:]) + arm.potential_energy(s[:3])
    assert abs(arm.kinetic_energy(s[:3], s[3:])) > 0.1  # it actually moved
    assert abs(e1 - e0) < 1e-6


@pytest.mark.parametrize("on_link1", [True, False])
def test_coupling_matches_poise_coupling(params, on_link1):
    tr = replace(params.transmission, belt_ratio=(0.5, 0.4), wrist_drive_on_link1=on_link1)
    full = BeltCoupling(0.5, 0.4, wrist_drive_on_link1=on_link1).matrix()
    np.testing.assert_allclose(coupling_matrix(tr), full[2:, 2:])


def test_series_stiffness_and_backlash(params):
    tr = params.transmission
    k = tr.joint_stiffness()
    kb = tr.belt_joint_stiffness()
    assert k[0] == tr.gearbox_stiffness[0]
    # Series springs: softer than either part.
    assert k[1] < kb[0] and k[1] < tr.gearbox_stiffness[1] / tr.belt_ratio[0] ** 2
    stiffer = replace(tr, belt_stiffness_scale=10.0)
    assert stiffer.joint_stiffness()[1] > k[1]
    np.testing.assert_allclose(
        deadband(np.array([0.5, -0.5, 0.05]), np.array([0.2, 0.2, 0.2])), [0.4, -0.4, 0.0]
    )


def test_phantom_force_and_friction(params):
    ph = GelPhantom(replace(params.contact, amplitude=0.0))
    z0 = params.contact.surface_z
    f, fn, _ = ph.force(np.array([0.4, z0 + 0.001]), np.zeros(2))
    assert fn == 0.0 and not f.any()
    d = 0.005
    f, fn, depth = ph.force(np.array([0.4, z0 - d]), np.zeros(2))
    assert depth == pytest.approx(d)
    assert fn == pytest.approx(params.contact.force_at_depth(d))
    assert f[1] > 0  # phantom pushes up on the probe
    f, fn, _ = ph.force(np.array([0.4, z0 - d]), np.array([0.05, 0.0]))
    assert f[0] == pytest.approx(-params.contact.friction_coefficient * fn, rel=1e-3)


def test_plant_holds_still_with_gravity_feedforward(params):
    p = params
    arm = PlanarArm(p.arm)
    q0 = arm.inverse(0.45, -0.15, -math.pi / 2)
    plant = Plant(p, q0)
    c = coupling_matrix(p.transmission)
    for _ in range(1000):  # 0.2 s
        cmd = DriveCommand(torque=c.T @ arm.gravity(plant.q))
        plant.step(cmd, p.dt)
    np.testing.assert_allclose(plant.q, q0, atol=2e-4)


def test_load_cell_sign_is_positive_when_pressing(params):
    arm = PlanarArm(params.arm)
    z0 = params.contact.surface_z
    q = arm.inverse(params.contact.x0, z0 - 0.004, -math.pi / 2)
    plant = Plant(params, q)
    plant.step(DriveCommand(), params.dt)
    assert plant.load_cell_true() > 0


@pytest.mark.parametrize(
    "make, max_rms",
    [
        (lambda p: ForcePIController(p), 0.3),
        (lambda p: AdmittanceController(p), 1.5),
        (lambda p: ImpedanceController(p), 4.0),
    ],
)
def test_sweep_reaches_and_holds_target(params, make, max_rms):
    res = run(params, make(params), SHORT)
    assert res.aborted == ""
    m = res.metrics
    assert m["rms_error_n"] < max_rms
    assert m["contact_loss_s"] == 0.0
    # The probe really did slide along the phantom.
    assert res.x[res.phase == 4][-1] == pytest.approx(SHORT.x_end, abs=5e-3)


def test_force_pi_removes_bias_that_impedance_keeps(params):
    pi = run(params, ForcePIController(params), SHORT).metrics
    imp = run(params, ImpedanceController(params), SHORT).metrics
    assert abs(pi["mean_error_n"]) < abs(imp["mean_error_n"])


def test_too_much_force_gain_goes_unstable(params):
    res = run(params, ForcePIController(params, kp=20, ki=15))  # full sweep
    assert res.aborted
