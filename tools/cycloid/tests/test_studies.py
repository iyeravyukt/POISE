"""Smoke tests for the scripts in studies/."""

import importlib.util
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def _load(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "studies" / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_fea_load_set_balances():
    fl = _load("fea_loads")
    from cycloid import loads as ld
    from cycloid.params import load_toml

    p = load_toml(ROOT / "examples" / "j1_shoulder_15to1_revb.toml")
    rows = fl.load_rows(p, fl.worst_alpha(p, n=31))
    resid, m_err = fl.check_balance(rows, ld.disc_torque_nmm(p))
    assert resid < 0.05
    assert m_err < 1e-3
    # contact points sit on the disc: ring pins near the outer edge, output pins inside
    for r in rows:
        rad = math.hypot(r["x_mm"], r["y_mm"])
        if r["item"] == "ring_pin":
            assert 34.0 < rad < 37.5
        elif r["item"] == "output_pin":
            assert rad < 24.0 + 3.9 + 1e-6


def test_thicker_disc_lowers_contact_stress():
    st = _load("disc_material_study")
    thin = st.evaluate({}, "al7075", 0.5)["p0_mpa"]
    thick = st.evaluate({"disc_thickness": 12.0}, "al7075", 0.5)["p0_mpa"]
    assert math.isclose(thick / thin, math.sqrt(8 / 12), rel_tol=0.01)
