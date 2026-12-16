"""Checks on the Fusion parameter tables and the loader's pure-Python part.

Run from the repo root: pytest -q cad/fusion
"""

import math
import os
import re
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "LoadPoiseParameters"))

import poise_params as pp  # noqa: E402

ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))


@pytest.mark.parametrize("preset", list(pp.PRESETS))
def test_every_preset_loads(preset):
    rows, skipped = pp.load_preset(ROOT, preset)
    assert rows, preset
    names = [r.name for r in rows]
    assert len(names) == len(set(names))
    # dependency order: every reference is defined earlier
    seen = set()
    for r in rows:
        assert pp.references(r.expression) <= seen, r
        seen.add(r.name)
    for r in skipped:
        assert r.name not in seen


def test_every_csv_in_a_preset_exists():
    for paths in pp.PRESETS.values():
        for p in paths:
            assert os.path.isfile(os.path.join(ROOT, p)), p


def _write(tmp_path, name, text):
    p = tmp_path / name
    p.write_text(text)
    return str(p)


def test_order_resolves_forward_references(tmp_path):
    p = _write(tmp_path, "a.csv", "name,unit,expression,comment\nb,mm,a + 1 mm,\na,mm,2,\n")
    rows, skipped = pp.load_files([p])
    assert [r.name for r in rows] == ["a", "b"]
    assert skipped == []


def test_blank_rows_and_dependants_are_skipped(tmp_path):
    p = _write(
        tmp_path,
        "a.csv",
        "Name,Unit,Expression,Comment\nx,mm,,unknown yet\ny,mm,x * 2,\nz,mm,5,\n",
    )
    rows, skipped = pp.load_files([p])
    assert [r.name for r in rows] == ["z"]
    assert {r.name for r in skipped} == {"x", "y"}


def test_unknown_name_and_cycle_raise(tmp_path):
    p = _write(tmp_path, "a.csv", "name,unit,expression\na,mm,nope * 2\n")
    with pytest.raises(pp.ParamError, match="unknown name"):
        pp.load_files([p])
    p = _write(tmp_path, "b.csv", "name,unit,expression\na,mm,b\nb,mm,a\n")
    with pytest.raises(pp.ParamError, match="circular"):
        pp.load_files([p])


def test_conflicting_duplicate_raises(tmp_path):
    a = _write(tmp_path, "a.csv", "name,unit,expression\nw,mm,5\n")
    b = _write(tmp_path, "b.csv", "name,unit,expression\nw,mm,6\n")
    with pytest.raises(pp.ParamError, match="defined twice"):
        pp.load_files([a, b])


def _evaluate(rows):
    """Rough evaluator for the checks below: strips units, handles PI. mm in, mm out."""
    env = {"PI": math.pi}
    for r in rows:
        expr = re.sub(r"\b(mm|deg)\b", "", r.expression)
        env[r.name] = eval(expr, {"__builtins__": {}}, env)  # noqa: S307 - our own CSVs
    return env


def test_layout_matches_belt_script_and_rail_travel():
    rows, _ = pp.load_preset(ROOT, "POISE arm (top-level assembly)")
    v = _evaluate(rows)
    assert v["link1_len"] == pytest.approx(386.26)
    assert v["link2_len"] == pytest.approx(308.91)
    assert v["rail_travel"] == pytest.approx(640.0)
    assert v["belt1_ratio"] == pytest.approx(2.0)
    assert v["rail_pulley_pd"] == pytest.approx(31.831, abs=1e-3)
