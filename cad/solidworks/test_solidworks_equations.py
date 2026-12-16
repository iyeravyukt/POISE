"""Checks on the CAD parameter tables and the SolidWorks global-variable files.

Run from the repo root: pytest -q cad/solidworks
"""

import math
import os
import re
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import make_equations as me  # noqa: E402
import poise_params as pp  # noqa: E402

ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))


# --- parameter tables ---------------------------------------------------------------


@pytest.mark.parametrize("design", list(pp.DESIGNS))
def test_every_design_loads_in_dependency_order(design):
    rows, skipped = pp.load_design(ROOT, design)
    assert rows, design
    names = [r.name for r in rows]
    assert len(names) == len(set(names))
    seen = set()
    for r in rows:
        assert pp.references(r.expression) <= seen, r
        seen.add(r.name)
    for r in skipped:
        assert r.name not in seen


def test_every_csv_exists():
    for _users, paths in pp.DESIGNS.values():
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


# --- evaluation helpers -------------------------------------------------------------


def _eval_csv(rows):
    """CSV expressions, units stripped (mm and deg in, mm and deg out)."""
    env = {"PI": math.pi}
    for r in rows:
        expr = re.sub(r"\b(mm|deg)\b", "", r.expression)
        env[r.name] = eval(expr, {"__builtins__": {}}, env)  # noqa: S307 - our own CSVs
    return env


def _eval_sw(text):
    """Evaluate a generated equations file the way SolidWorks would, units stripped."""
    env = {"pi": math.pi}
    out = {}
    for line in text.split("\r\n"):
        if not line:
            continue
        m = re.fullmatch(r'"([A-Za-z_][A-Za-z0-9_]*)"= (.+?)(?:   \'(.*))?', line)
        assert m, line
        name, expr = m.group(1), m.group(2)
        assert "'" not in expr and "^" not in expr, line
        py = re.sub(r'"([A-Za-z_][A-Za-z0-9_]*)"', r"v_\1", expr)
        py = re.sub(r"(\d)(mm|deg)\b", r"\1", py)
        val = eval(py, {"__builtins__": {}}, {**env, **{f"v_{k}": v for k, v in out.items()}})  # noqa: S307
        out[name] = val
    return out


# --- generated SolidWorks files -----------------------------------------------------


def test_equation_files_are_up_to_date():
    assert me.main(["--check"]) == 0, "run: python cad/solidworks/make_equations.py"


@pytest.mark.parametrize("design", list(pp.DESIGNS))
def test_equation_file_gives_the_same_numbers_as_the_csv(design):
    rows, skipped = pp.load_design(ROOT, design)
    text, _ = me.render(design, ROOT)
    sw = _eval_sw(text)
    csv_vals = _eval_csv(rows)
    assert set(sw) == {r.name for r in rows}
    for name, val in sw.items():
        assert val == pytest.approx(csv_vals[name], rel=1e-12, abs=1e-12), name
    for r in skipped:
        assert f'"{r.name}"' not in text


@pytest.mark.parametrize("design", list(pp.DESIGNS))
def test_names_are_unique_ignoring_case(design):
    """Assume SolidWorks treats global variable names case-insensitively, to be safe."""
    rows, _ = pp.load_design(ROOT, design)
    lower = [r.name.lower() for r in rows]
    assert len(lower) == len(set(lower))


def test_plain_numbers_carry_their_unit():
    row = pp.Row("a", "mm", "92", "", "t")
    assert me.translate(row) == "92mm"
    assert me.translate(pp.Row("q", "deg", "-60", "", "t")) == "-60deg"
    assert me.translate(pp.Row("n", "", "16", "", "t")) == "16"
    assert me.translate(pp.Row("p", "mm", "5 mm", "", "t")) == "5mm"
    assert me.translate(pp.Row("d", "mm", "z * p / PI", "", "t")) == '"z" * "p" / pi'


def test_untranslated_functions_and_units_are_refused():
    with pytest.raises(me.TranslateError):
        me.translate(pp.Row("a", "mm", "sqrt(b)", "", "t"))
    with pytest.raises(me.TranslateError):
        me.translate(pp.Row("a", "in", "2", "", "t"))
    with pytest.raises(me.TranslateError):
        me.translate(pp.Row("a", "mm", "b ^ 2", "", "t"))


def test_comments_cannot_break_a_line():
    assert me.clean_comment('it\'s "quoted"\n  x') == "its quoted x"


# --- single source of truth: model/poise_arm.toml ---------------------------------------


@pytest.mark.parametrize("key", sorted(pp.TOML_LINKS))
def test_cad_tables_match_the_arm_model(key):
    design, name = key
    rows, _ = pp.load_design(ROOT, design)
    vals = _eval_csv(rows)
    link = pp.TOML_LINKS[key]
    want = pp.toml_value(pp.load_toml(ROOT), link)
    assert vals[name] == pytest.approx(want, abs=link[4] or 1e-9), (
        f"{name} = {vals[name]} in the CAD tables but {want} from {pp.TOML_PATH} "
        f"[{link[0]}] {link[1]}. Fix the CSV (or the TOML, then re-run the scripts)."
    )


def test_layout_matches_belt_script_and_rail_travel():
    rows, _ = pp.load_design(ROOT, "arm")
    v = _eval_csv(rows)
    assert v["link1_len"] == pytest.approx(386.26)
    assert v["link2_len"] == pytest.approx(308.91)
    assert v["rail_travel"] == pytest.approx(640.0)
    assert v["belt1_ratio"] == pytest.approx(2.0)
    assert v["rail_pulley_pd"] == pytest.approx(31.831, abs=1e-3)
