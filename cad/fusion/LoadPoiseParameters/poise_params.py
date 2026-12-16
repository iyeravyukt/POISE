"""Read the POISE parameter CSVs and put them in an order Fusion can accept.

Pure Python (standard library only), so it runs in Fusion's interpreter and in CI.
The Fusion script ``LoadPoiseParameters.py`` imports it; ``cad/fusion/test_poise_params.py``
tests it.

CSV format (either header capitalisation works)::

    name,unit,expression,comment
    mot_od,mm,92,M8325s outer diameter
    can_id,mm,mot_od + 2 * can_clear,Motor can inner diameter

* ``unit`` is a Fusion unit string (``mm``, ``deg``) or empty for a unitless number.
* ``expression`` is anything Fusion's parameter dialog accepts. A plain number takes the
  row's unit. A blank expression means "not known yet": the row is skipped and reported.
"""

from __future__ import annotations

import csv
import os
import re
from dataclasses import dataclass

# Paths are relative to the repository root.
PRESETS: dict[str, list[str]] = {
    "ACT15 cycloidal actuator (J0, J1, J2 drive)": ["cad/j1-test-stand/parameters.csv"],
    "STAND J1 test stand": ["cad/j1-test-stand/parameters.csv"],
    "ACT10 wrist actuator": ["cad/j3-wrist-actuator/parameters.csv"],
    "LINK1 / LINK2 belt drives": ["analysis/belts/output/fusion_parameters.csv"],
    "RAIL + CARRIAGE": ["cad/rail/parameters.csv"],
    "POISE arm (top-level assembly)": [
        "analysis/belts/output/fusion_parameters.csv",
        "cad/rail/parameters.csv",
        "cad/arm-layout/parameters.csv",
    ],
}

NAME_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")
TOKEN_RE = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")

# Words that may appear in an expression without being a parameter: units, constants and
# the math functions Fusion's expression parser knows. Anything else must be a parameter.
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
    "E",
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
    """cad/fusion/LoadPoiseParameters -> repository root."""
    return os.path.abspath(os.path.join(script_dir, "..", "..", ".."))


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


def load_preset(repo_root: str, preset: str) -> tuple[list[Row], list[Row]]:
    groups = [read_csv(os.path.join(repo_root, p), label=p) for p in PRESETS[preset]]
    return order(merge(groups))


def load_files(paths: list[str]) -> tuple[list[Row], list[Row]]:
    return order(merge([read_csv(p, label=os.path.basename(p)) for p in paths]))
