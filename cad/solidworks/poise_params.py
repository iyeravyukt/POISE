"""Read the POISE CAD parameter CSVs and put them in dependency order.

Pure Python (standard library only). ``make_equations.py`` uses it to write the SolidWorks
global-variable files in ``cad/solidworks/equations/``; ``test_solidworks_equations.py``
tests both.

CSV format (either header capitalisation works)::

    name,unit,expression,comment
    mot_od,mm,92,M8325s outer diameter
    can_id,mm,mot_od + 2 * can_clear,Motor can inner diameter

* ``unit`` is ``mm``, ``deg`` or empty for a unitless number (tooth counts, pin counts).
* ``expression`` is a number, or arithmetic (``+ - * / ( )``) on numbers, other parameter
  names and ``PI``. A plain number takes the row's unit. A blank expression means "not known
  yet": the row is skipped and reported.
"""

from __future__ import annotations

import csv
import os
import re
from dataclasses import dataclass

try:  # Python 3.11+
    import tomllib
except ModuleNotFoundError:  # pragma: no cover - Python 3.10 (CI matrix)
    import tomli as tomllib

# One SolidWorks equations file per parameter set. Key = file name in equations/ (no .txt).
# Value = (what links to it, CSVs relative to the repository root, in load order).
DESIGNS: dict[str, tuple[str, list[str]]] = {
    "act15": (
        "ACT15 actuator parts and assembly (J0, J1, J2 drive) and the STAND J1 test stand",
        ["cad/j1-test-stand/parameters.csv"],
    ),
    "act10": ("ACT10 wrist actuator parts and assembly", ["cad/j3-wrist-actuator/parameters.csv"]),
    "belts": (
        "LINK1 and LINK2 parts and assemblies (belt drives)",
        ["analysis/belts/output/cad_parameters.csv"],
    ),
    "rail": ("RAIL and CARRIAGE parts and assemblies", ["cad/rail/parameters.csv"]),
    "arm": (
        "POISE arm top-level assembly and its skeleton part",
        [
            "analysis/belts/output/cad_parameters.csv",
            "cad/rail/parameters.csv",
            "cad/arm-layout/parameters.csv",
        ],
    ),
}

# CAD parameters that repeat a number from model/poise_arm.toml, the single source of truth.
# (design, parameter) -> (TOML table, key, index or None, scale from TOML units to the CSV unit,
# allowed difference). CI fails if the CSV drifts from the TOML.
TOML_LINKS: dict[tuple[str, str], tuple[str, str, int | None, float, float]] = {
    ("arm", "link1_len"): ("geometry", "link1", None, 1000.0, 0.5),
    ("arm", "link2_len"): ("geometry", "link2", None, 1000.0, 0.5),
    ("arm", "tool_len"): ("geometry", "tool", None, 1000.0, 1e-6),
    ("arm", "sh_fwd"): ("geometry", "shoulder_offset", None, 1000.0, 1e-6),
    ("arm", "sh_up"): ("geometry", "shoulder_height", None, 1000.0, 1e-6),
    ("arm", "j0_out"): ("geometry", "turret_offset_y", None, 1000.0, 1e-6),
    ("arm", "rail_travel"): ("limits", "rail", 1, 1000.0, 1e-6),
    ("arm", "lim_j0"): ("limits", "turret", 1, 1.0, 1e-6),
    ("arm", "lim_j1"): ("limits", "shoulder", 1, 1.0, 1e-6),
    ("arm", "lim_j2"): ("limits", "elbow", 1, 1.0, 1e-6),
    ("arm", "lim_j3"): ("limits", "wrist", 1, 1.0, 1e-6),
    ("arm", "b1_z_drive"): ("belts", "drive2_teeth", None, 1.0, 0.0),
    ("arm", "b1_z_driven"): ("belts", "driven2_teeth", None, 1.0, 0.0),
    ("arm", "b2_z_drive"): ("belts", "drive3_teeth", None, 1.0, 0.0),
    ("arm", "b2_z_driven"): ("belts", "driven3_teeth", None, 1.0, 0.0),
}

TOML_PATH = "model/poise_arm.toml"


def load_toml(repo_root: str) -> dict:
    with open(os.path.join(repo_root, TOML_PATH), "rb") as fh:
        return tomllib.load(fh)


def toml_value(data: dict, link: tuple[str, str, int | None, float, float]) -> float:
    table, key, index, scale, _tol = link
    v = data[table][key]
    if index is not None:
        v = v[index]
    return float(v) * scale


NAME_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")
TOKEN_RE = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")

# Words that may appear in an expression without being a parameter: units, constants and
# math functions. Anything else must be a parameter. make_equations.py only translates the
# subset the CSVs use today and refuses the rest, so a new function can't slip through.
KNOWN_WORDS = {
    # length, angle, mass units
    "mm",
    "cm",
    "m",
    "km",
    "um",
    "micron",
    "in",
    "ft",
    "yd",
    "mil",
    "thou",
    "deg",
    "rad",
    "grad",
    "g",
    "kg",
    "lb",
    "lbmass",
    "N",
    # constants
    "PI",
    "pi",
    # functions
    "sqrt",
    "sin",
    "cos",
    "tan",
    "asin",
    "acos",
    "atan",
    "abs",
    "ceil",
    "floor",
    "round",
    "exp",
    "ln",
    "log",
    "min",
    "max",
    "sign",
    "pow",
}


@dataclass(frozen=True)
class Row:
    name: str
    unit: str
    expression: str
    comment: str
    source: str  # "path:line" for messages

    @property
    def blank(self) -> bool:
        return self.expression == ""


class ParamError(ValueError):
    pass


def repo_root_from(script_dir: str) -> str:
    """cad/solidworks -> repository root."""
    return os.path.abspath(os.path.join(script_dir, "..", ".."))


def read_csv(path: str, label: str | None = None) -> list[Row]:
    label = label or path
    rows: list[Row] = []
    with open(path, newline="", encoding="utf-8") as fh:
        reader = csv.DictReader(fh)
        if reader.fieldnames is None:
            raise ParamError(f"{label}: empty file")
        fields = {f.strip().lower(): f for f in reader.fieldnames}
        missing = {"name", "unit", "expression"} - set(fields)
        if missing:
            raise ParamError(f"{label}: missing column(s) {sorted(missing)}")
        for i, raw in enumerate(reader, start=2):
            name = (raw.get(fields["name"]) or "").strip()
            if not name or name.startswith("#"):
                continue
            if not NAME_RE.match(name):
                raise ParamError(f"{label}:{i}: bad parameter name {name!r}")
            if name in KNOWN_WORDS:
                raise ParamError(f"{label}:{i}: {name!r} clashes with a unit or function")
            rows.append(
                Row(
                    name=name,
                    unit=(raw.get(fields["unit"]) or "").strip(),
                    expression=(raw.get(fields["expression"]) or "").strip(),
                    comment=(raw.get(fields.get("comment", ""), "") or "").strip(),
                    source=f"{label}:{i}",
                )
            )
    return rows


def references(expression: str) -> set[str]:
    """Identifiers in an expression that are not units, constants or functions."""
    return {t for t in TOKEN_RE.findall(expression) if t not in KNOWN_WORDS}


def merge(groups: list[list[Row]]) -> list[Row]:
    """Join several files. The same name twice is allowed only with the same expression."""
    seen: dict[str, Row] = {}
    out: list[Row] = []
    for rows in groups:
        for r in rows:
            prev = seen.get(r.name)
            if prev is None:
                seen[r.name] = r
                out.append(r)
            elif (prev.expression, prev.unit) != (r.expression, r.unit):
                raise ParamError(
                    f"{r.name} defined twice with different values: {prev.source} and {r.source}"
                )
    return out


def order(rows: list[Row]) -> tuple[list[Row], list[Row]]:
    """Return (rows to load in dependency order, skipped blank rows).

    A row that depends on a blank row is skipped too. Raises on unknown names and cycles.
    """
    by_name = {r.name: r for r in rows}
    skipped = [r for r in rows if r.blank]
    skip_names = {r.name for r in skipped}

    for r in rows:
        for ref in references(r.expression):
            if ref not in by_name:
                raise ParamError(f"{r.source}: {r.name} uses unknown name {ref!r}")

    # Propagate skips to dependants.
    changed = True
    while changed:
        changed = False
        for r in rows:
            if r.name not in skip_names and references(r.expression) & skip_names:
                skip_names.add(r.name)
                skipped.append(r)
                changed = True

    done: list[Row] = []
    placed: set[str] = set()
    pending = [r for r in rows if r.name not in skip_names]
    while pending:
        progress = [r for r in pending if references(r.expression) <= placed]
        if not progress:
            names = ", ".join(r.name for r in pending)
            raise ParamError(f"circular references among: {names}")
        for r in progress:
            done.append(r)
            placed.add(r.name)
        pending = [r for r in pending if r.name not in placed]
    return done, skipped


def load_design(repo_root: str, design: str) -> tuple[list[Row], list[Row]]:
    groups = [read_csv(os.path.join(repo_root, p), label=p) for p in DESIGNS[design][1]]
    return order(merge(groups))


def load_files(paths: list[str]) -> tuple[list[Row], list[Row]]:
    return order(merge([read_csv(p, label=os.path.basename(p)) for p in paths]))
