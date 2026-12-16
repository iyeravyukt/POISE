"""Write SolidWorks global-variable files from the POISE CAD parameter CSVs.

    python cad/solidworks/make_equations.py          # rewrite cad/solidworks/equations/*.txt
    python cad/solidworks/make_equations.py --check  # CI: fail if a file is out of date

Each file in ``equations/`` is linked into the SolidWorks parts and assemblies listed in
``poise_params.DESIGNS`` (Equations > Link to external file). Edit the CSVs, never the .txt
files and never the values inside SolidWorks: the analysis scripts read the CSVs and
model/poise_arm.toml.

Line format (one global variable per line, the format SolidWorks writes when it exports
equations)::

    "can_id"= "mot_od" + 2 * "can_clear"   'Motor can inner diameter

Translation from the CSV expression:

* a parameter name becomes ``"name"`` (SolidWorks quotes global variable names),
* ``PI`` becomes ``pi``,
* a number with a unit (``5 mm``) loses the space (``5mm``); a plain-number row gets its
  row unit (``92`` in an mm row becomes ``92mm``), so the value doesn't depend on the
  document's unit setting,
* rows with a blank expression (value not sourced yet) and rows that use them are left out
  and listed at the end of the run, exactly as the old Fusion loader did.

Anything else (a function name, ``^``) is refused so that a CSV change can't produce a file
SolidWorks would read differently. This is plain text processing: it has not been run against
SolidWorks itself (see docs/cad-plan.md, day 1, for the check).
"""

from __future__ import annotations

import argparse
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import poise_params as pp  # noqa: E402

OUT_DIR = os.path.join(HERE, "equations")
UNITS = {"mm", "deg", ""}
# A number, optionally followed by a unit, or a name, or an operator / bracket.
TOKEN = re.compile(
    r"\s*(?:(?P<num>\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)\s*(?P<unit>mm|deg)?\b"
    r"|(?P<name>[A-Za-z_][A-Za-z0-9_]*)|(?P<op>[-+*/()]))"
)


class TranslateError(ValueError):
    pass


def translate(row: pp.Row) -> str:
    """CSV expression -> SolidWorks expression."""
    if row.unit not in UNITS:
        raise TranslateError(f"{row.source}: unit {row.unit!r} not handled (use mm, deg or none)")
    expr = row.expression
    out: list[str] = []
    pos = 0
    names = 0
    while pos < len(expr):
        m = TOKEN.match(expr, pos)
        if not m or m.end() == pos:
            raise TranslateError(f"{row.source}: can't translate {expr[pos:]!r} in {expr!r}")
        pos = m.end()
        if m.group("num") is not None:
            out.append(m.group("num") + (m.group("unit") or ""))
        elif m.group("name") is not None:
            word = m.group("name")
            if word in ("PI", "pi"):
                out.append("pi")
            elif word in pp.KNOWN_WORDS:
                raise TranslateError(
                    f"{row.source}: {word!r} is not translated yet (add it to make_equations.py)"
                )
            else:
                out.append(f'"{word}"')
                names += 1
        else:
            out.append(m.group("op"))
    text = " ".join(out).replace("( ", "(").replace(" )", ")")
    # A lone number (maybe negative) takes the row's unit.
    lone = re.fullmatch(r"(-)?\s*(\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)", text)
    if lone:
        text = (lone.group(1) or "") + lone.group(2) + row.unit
    return text


def clean_comment(text: str) -> str:
    """SolidWorks comments start with an apostrophe and run to the end of the line."""
    return " ".join(text.replace("'", "").replace('"', "").split())


def render(design: str, root: str) -> tuple[str, list[pp.Row]]:
    rows, skipped = pp.load_design(root, design)
    lines = []
    for r in rows:
        line = f'"{r.name}"= {translate(r)}'
        comment = clean_comment(r.comment)
        if comment:
            line += f"   '{comment}"
        lines.append(line)
    # CRLF: SolidWorks is a Windows program and its exported files use CRLF.
    return "\r\n".join(lines) + "\r\n", skipped


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true", help="fail if equations/ is out of date")
    args = ap.parse_args(argv)
    root = pp.repo_root_from(HERE)
    os.makedirs(OUT_DIR, exist_ok=True)
    stale = []
    for design, (users, _csvs) in pp.DESIGNS.items():
        text, skipped = render(design, root)
        path = os.path.join(OUT_DIR, f"{design}.txt")
        old = None
        if os.path.exists(path):
            with open(path, newline="", encoding="utf-8") as fh:
                old = fh.read()
        n = text.count("\r\n")
        if args.check:
            if old != text:
                stale.append(path)
        elif old != text:
            with open(path, "w", newline="", encoding="utf-8") as fh:
                fh.write(text)
        print(f"{design}.txt: {n} global variables for {users}")
        for r in skipped:
            print(f"    left out {r.name} (blank or uses a blank row): {r.source}")
    if stale:
        print("Out of date, run: python cad/solidworks/make_equations.py", file=sys.stderr)
        for p in stale:
            print(f"    {os.path.relpath(p, root)}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
