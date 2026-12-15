"""Unit tests for the cycloid design tool.

Most tests check the model against itself in independent ways (two profile
formulas, force balance, mesh interference) rather than against stored
numbers, so they stay valid when defaults change.
"""

from __future__ import annotations

import math

import ezdxf
import numpy as np
import pytest

from cycloid import checks as chk
from cycloid import export
from cycloid import geometry as geo
from cycloid import loads as ld
from cycloid.cli import main as cli_main
from cycloid.params import DesignParams, from_dict


def make(**kw) -> DesignParams:
    base = dict(
        ratio=15,
        pin_circle_radius=45.0,
        pin_radius=4.0,
        eccentricity=1.5,
        n_output_pins=6,
        output_pin_circle_radius=27.0,
        output_pin_radius=3.0,
        bore_radius=18.5,
        output_torque_nm=20.0,
        n_points_check=6000,
    )
    base.update(kw)
    p = DesignParams(**base)
    p.validate()
    return p


# ---------------------------------------------------------------- geometry
@pytest.mark.parametrize("ratio,R,rp,e", [(15, 45, 4, 1.5), (10, 30, 3, 1.0), (29, 60, 3, 1.2), (8, 25, 2.5, 1.8)])
def test_profile_matches_closed_form(ratio, R, rp, e):
    p = make(ratio=ratio, pin_circle_radius=R, pin_radius=rp, eccentricity=e)
    prof = geo.disc_profile(p, n_points=3000)
    cf = geo.closed_form_profile(p, prof.t)
    assert np.abs(cf - prof.points).max() < 1e-9


def test_profile_extremes():
    p = make()
    prof = geo.disc_profile(p, n_points=p.n_lobes * 400)
    r = np.abs(prof.points)
    assert r.max() == pytest.approx(p.pin_circle_radius + p.eccentricity - p.pin_radius, abs=1e-6)
    assert r.min() == pytest.approx(p.pin_circle_radius - p.eccentricity - p.pin_radius, abs=1e-6)


def test_profile_has_n_minus_1_lobes():
    p = make(ratio=12)
    prof = geo.disc_profile(p, n_points=4800)
    r = np.abs(prof.points)
    peaks = np.sum((r > np.roll(r, 1)) & (r > np.roll(r, -1)))
    assert peaks == p.n_lobes


def test_tip_curvature_matches_analytic():
    # At the lobe tip the pin-centre path has radius (R + N e)^2 / (R + N^2 e).
    p = make()
    R, e, N = p.pin_circle_radius, p.eccentricity, p.n_pins
    t = np.array([math.pi / (N - 1)])
    _, dz, ddz = geo.trochoid(t, R, e, N)
    rho = 1 / geo.convex_curvature(dz, ddz)[0]
    assert rho == pytest.approx((R + N * e) ** 2 / (R + N * N * e), rel=1e-12)


def test_unmodified_disc_touches_every_pin_without_interference():
    p = make()
    sweep = geo.mesh_sweep(p, n_alpha=6, n_points=8000)
    # polygon chords sit slightly inside the true curve, hence the micron tolerance
    assert sweep["min_gap"].min() > -1e-3
    assert sweep["max_gap"].max() < 1e-3


def test_second_disc_needs_its_phase_offset():
    p = make()
    good = geo.pin_gaps(p, 0.3, disc_index=1)
    assert good.min() > -1e-3
    wrong = geo.disc_profile(p, phase=0.0)  # disc 2 without the offset
    bad = geo.pin_gaps(p, 0.3, disc_index=1, profile=wrong)
    assert bad.min() < -0.1


def test_disc_phase_two_discs_is_half_lobe():
    p = make(n_discs=2)
    assert geo.disc_phase(p, 1) == pytest.approx(math.pi / p.n_lobes)


@pytest.mark.parametrize("ratio,n_out,expected", [(15, 8, True), (15, 7, False), (14, 8, False)])
def test_identical_flipped_discs(ratio, n_out, expected):
    p = make(ratio=ratio, n_output_pins=n_out, output_pin_radius=2.0)
    assert geo.discs_identical_flipped(p) is expected
    if expected:
        d1 = geo.disc_profile(p, n_points=p.n_lobes * 40).points * np.exp(1j * math.pi)
        d2 = geo.disc_profile(p, n_points=p.n_lobes * 40, phase=geo.disc_phase(p, 1)).points
        # same set of points (sampling is aligned because 180 deg is a whole number of samples)
        assert np.abs(np.sort_complex(np.round(d1, 9)) - np.sort_complex(np.round(d2, 9))).max() < 1e-6
        h = geo.output_hole_centres(p)
        assert np.abs(np.sort_complex(np.round(h * -1, 9)) - np.sort_complex(np.round(h, 9))).max() < 1e-6


def test_equidistant_modification_gives_uniform_clearance():
    p = make(pin_radius_mod=0.05)
    g = geo.pin_gaps(p, 0.0)
    assert g.min() == pytest.approx(0.05, abs=2e-3)
    assert g.max() == pytest.approx(0.05, abs=2e-3)


def test_backlash_zero_without_modification_and_grows_with_it():
    small = geo.backlash_estimate(make(pin_radius_mod=0.01), n_points=4000)["total_arcmin"]
    large = geo.backlash_estimate(make(pin_radius_mod=0.04), n_points=4000)["total_arcmin"]
    assert 0 < small < large


def test_undercut_detected():
    # big pin, sharp path: r_p larger than the tightest bend of the pin-centre path
    p = make(ratio=10, pin_circle_radius=30, pin_radius=6.0, eccentricity=2.6)
    prof = geo.disc_profile(p, n_points=4000)
    assert prof.offset_factor.min() < 0
    res = chk.run_checks(p)
    assert any(c.status == chk.FAIL and "Undercut" in c.name for c in res)


def test_k1_over_one_fails():
    p = make(eccentricity=3.0)  # 3 * 16 / 45 > 1
    res = chk.run_checks(p)
    assert res[0].status == chk.FAIL


def test_spline_export_error_within_tolerance():
    p = make(export_tolerance=0.001)
    prof, err = geo.export_profile(p)
    assert err <= 0.001


# ---------------------------------------------------------------- loads
@pytest.mark.parametrize("alpha", [0.0, 0.17, 1.3])
def test_disc_force_and_torque_balance(alpha):
    p = make()
    L = ld.disc_loads(p, alpha)
    pins = geo.ring_pin_centres(p)
    c = p.eccentricity * np.exp(1j * alpha)
    carrier = geo.output_hole_centres(p) * np.exp(-1j * alpha / p.n_lobes)
    ring = L.ring_forces * L.ring_dirs
    out = L.output_forces * L.output_dir
    # torque about disc centre: ring pins resist, output pins drive
    assert ld.torque_about(c, pins, ring) == pytest.approx(-L.torque_nmm, rel=1e-9)
    assert ld.torque_about(c, carrier, out) == pytest.approx(L.torque_nmm, rel=1e-9)
    # force balance including the bearing
    assert abs(ring.sum() + out.sum() + L.bearing_force) < 1e-9
    # moment about the input axis: the bearing torque equals disc torque / (N - 1),
    # i.e. the input torque share for this disc
    tb = ld.torque_about(0, np.array([c]), np.array([L.bearing_force]))
    assert tb == pytest.approx(L.torque_nmm / p.n_lobes, rel=1e-9)


def test_pins_only_push():
    L = ld.disc_loads(make(), 0.4)
    assert (L.ring_forces >= 0).all() and (L.output_forces >= 0).all()
    # roughly half the pins carry load in the ideal model
    n = np.sum(L.ring_forces > 0)
    assert abs(n - make().n_pins / 2) <= 1


def test_discrete_peaks_match_closed_form():
    p = make(ratio=29, pin_circle_radius=60, pin_radius=3, eccentricity=1.2, n_output_pins=10)
    s = ld.summarize_loads(p, n_alpha=180)
    cf = s["closed_form"]
    assert s["ring_pin_force_max_n"] == pytest.approx(cf["ring_pin_max_n"], rel=0.02)
    assert s["output_pin_force_max_n"] == pytest.approx(cf["output_pin_max_n"], rel=0.05)


def test_forces_scale_linearly_with_torque():
    a = ld.disc_loads(make(output_torque_nm=10), 0.2)
    b = ld.disc_loads(make(output_torque_nm=30), 0.2)
    np.testing.assert_allclose(b.ring_forces, 3 * a.ring_forces, rtol=1e-12)
    assert abs(b.bearing_force) == pytest.approx(3 * abs(a.bearing_force))


def test_lever_formula_matches_geometry():
    # lever = distance from disc centre to the line pin-centre -> pitch point
    p = make()
    phi = 0.7
    C = p.pin_circle_radius * np.exp(1j * phi)
    P = p.n_pins * p.eccentricity
    disc_centre = p.eccentricity
    d = C - P
    dist = abs(np.imag(np.conj(d) * (disc_centre - P))) / abs(d)
    assert ld.ring_lever(p, np.array([phi]))[0] == pytest.approx(dist, rel=1e-12)


def test_contact_normal_points_at_pitch_point():
    # Pin k at crank alpha touches the disc at trochoid parameter
    # t = beta - phi_k. There the disc normal must pass through the pitch
    # point (N e along the eccentricity), and (N - 1) t must equal the pin's
    # angle from the eccentricity, which is what contact_curvature assumes.
    p = make()
    N, e = p.n_pins, p.eccentricity
    for alpha in (0.0, 0.37, 2.1):
        centre, beta = geo.disc_pose(p, alpha)
        for k in range(N):
            phi_k = 2 * math.pi * k / N
            t = np.array([beta - phi_k])
            z, dz, _ = geo.trochoid(t, p.pin_circle_radius, e, N)
            rot = np.exp(1j * beta)
            pin = geo.to_housing(z, centre, beta)[0]
            assert abs(pin - p.pin_circle_radius * np.exp(1j * phi_k)) < 1e-9
            n = (1j * dz[0] / abs(dz[0])) * rot
            P = N * e * np.exp(1j * alpha)
            assert abs(np.imag(np.conj(n) * (P - pin))) < 1e-9
            phi_rel = phi_k - alpha
            diff = np.angle(np.exp(1j * ((N - 1) * t[0] - phi_rel)))
            assert abs(diff) < 1e-9


def test_hertz_against_hand_calc():
    # Two steel cylinders, r1 = 4 mm, flat counter-face, 1000 N over 10 mm.
    e_star = 1 / (2 * (1 - 0.29**2) / 200_000)
    p0, a = ld.hertz_line(np.array([1000.0]), 10.0, 4.0, np.array([0.0]), e_star)
    hand = math.sqrt(100 * e_star / (math.pi * 4.0))
    assert p0[0] == pytest.approx(hand, rel=1e-12)
    assert a[0] == pytest.approx(math.sqrt(4 * 100 * 4.0 / (math.pi * e_star)), rel=1e-12)


def test_l10():
    assert ld.bearing_l10_hours(1000, 100, 1000) == pytest.approx(1e3 * 1e6 / 60000)
    assert math.isnan(ld.bearing_l10_hours(0, 100, 1000))


# ---------------------------------------------------------------- checks & IO
def test_output_hole_checks():
    p = make(output_pin_circle_radius=36.0)  # holes break into the lobe valleys
    res = chk.check_output_holes(p)
    assert any(c.status == chk.FAIL for c in res)


def test_example_design_passes():
    res = chk.run_checks(make(), ld.summarize_loads(make(), n_alpha=90))
    assert chk.worst_status(res) in (chk.PASS, chk.WARN)


def test_from_dict_nested_and_unknown():
    p = from_dict(
        {"ratio": 11, "pin_circle_radius": 30, "pin_radius": 3, "eccentricity": 1, "loads": {"output_torque_nm": 5}}
    )
    assert p.output_torque_nm == 5 and p.n_pins == 12
    with pytest.raises(ValueError):
        from_dict({"ratio": 11, "pin_circle_radius": 30, "pin_radius": 3, "eccentricity": 1, "typo": 1})
    with pytest.raises(ValueError):
        from_dict({"ratio": 1, "pin_circle_radius": 30, "pin_radius": 3, "eccentricity": 1})


def test_dxf_roundtrip(tmp_path):
    p = make()
    info = export.write_disc_dxf(p, tmp_path / "d.dxf")
    doc = ezdxf.readfile(tmp_path / "d.dxf")
    msp = doc.modelspace()
    splines = msp.query("SPLINE")
    circles = msp.query("CIRCLE")
    assert len(splines) == 1
    assert len([c for c in circles if c.dxf.layer == "OUTPUT_HOLES"]) == p.n_output_pins
    assert doc.header["$INSUNITS"] == 4
    pts = np.array([v.x + 1j * v.y for v in splines[0].construction_tool().approximate(3000)])
    dense = geo.disc_profile(p, n_points=20000).points
    assert geo._nearest_on_dense(pts, dense).max() < 5 * p.export_tolerance
    assert info["spline_error_mm"] <= p.export_tolerance


def test_csv_units(tmp_path):
    p = make()
    export.write_profile_csv(p, tmp_path / "mm.csv", scale=1.0)
    export.write_profile_csv(p, tmp_path / "cm.csv", scale=0.1)
    mm = np.loadtxt(tmp_path / "mm.csv", delimiter=",")
    cm = np.loadtxt(tmp_path / "cm.csv", delimiter=",")
    np.testing.assert_allclose(mm[:, :2], cm[:, :2] * 10, atol=1e-5)
    assert np.hypot(mm[:, 0], mm[:, 1]).max() == pytest.approx(42.48, abs=0.05)


def test_cli_end_to_end(tmp_path):
    cfg = tmp_path / "c.toml"
    cfg.write_text(
        'name = "t"\nratio = 15\npin_circle_radius = 45.0\npin_radius = 4.0\neccentricity = 1.5\n'
        "n_output_pins = 6\noutput_pin_circle_radius = 27.0\noutput_pin_radius = 3.0\n"
        "output_torque_nm = 10.0\nn_points_check = 4000\n"
    )
    rc = cli_main(["design", str(cfg), "--out", str(tmp_path / "o"), "--set", "pin_radius_mod=0.02"])
    assert rc == 0
    for name in ("report.md", "summary.json", "disc1.dxf", "disc2.dxf", "housing_layout.dxf", "layout.svg"):
        assert (tmp_path / "o" / name).exists()
    rc = cli_main(["sweep", str(cfg), "--e", "1.0:2.0:0.5", "--rp", "3:4:0.5", "--out", str(tmp_path / "s")])
    assert rc == 0 and (tmp_path / "s" / "sweep.csv").exists()
