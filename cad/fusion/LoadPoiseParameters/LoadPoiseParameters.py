"""Fusion script: load POISE parameter CSVs into the active design's user parameters.

What it does
1. Asks which design you are in (a preset from poise_params.PRESETS) or lets you pick
   CSV files yourself.
2. Reads the CSVs, checks every name an expression uses is defined, and sorts the rows so
   a parameter is created after the parameters it refers to.
3. Shows what it will add and change, and asks before touching the design.
4. Adds missing parameters, and updates the expression and comment of ones that differ.
   It never deletes a parameter, and never changes a parameter's unit (it reports a unit
   mismatch instead so you can fix it by hand).

Run it again whenever a CSV changes: the CSV in the repo is the source, Fusion follows it.

Status: written against the documented Fusion API (UserParameters.add,
UserParameter.expression, ValueInput.createByString) but NOT yet run inside Fusion.
If something fails, the message box shows the traceback; please note it in
docs/build-log.md so the script can be fixed. Typing the values into
Modify > Change Parameters by hand always works as a fallback.
"""

import os
import sys
import traceback

import adsk.core
import adsk.fusion

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

import poise_params  # noqa: E402

_app = None
_ui = None


def _choose(ui):
    """Return (title, rows, skipped) or None if cancelled."""
    presets = list(poise_params.PRESETS)
    lines = [f"{i + 1}. {name}" for i, name in enumerate(presets)]
    lines.append("0. Pick CSV files myself")
    prompt = "Which design is this?\n\n" + "\n".join(lines)
    value, cancelled = ui.inputBox(prompt, "Load POISE parameters", "1")
    if cancelled:
        return None
    try:
        choice = int(value.strip())
    except ValueError:
        ui.messageBox(f"Not a number: {value!r}")
        return None

    if choice == 0:
        dlg = ui.createFileDialog()
        dlg.title = "Pick one or more POISE parameter CSVs"
        dlg.filter = "CSV files (*.csv)"
        dlg.isMultiSelectEnabled = True
        if dlg.showOpen() != adsk.core.DialogResults.DialogOK:
            return None
        paths = list(dlg.filenames)
        rows, skipped = poise_params.load_files(paths)
        return ", ".join(os.path.basename(p) for p in paths), rows, skipped

    if not 1 <= choice <= len(presets):
        ui.messageBox(f"No preset {choice}")
        return None
    preset = presets[choice - 1]
    root = poise_params.repo_root_from(_HERE)
    rows, skipped = poise_params.load_preset(root, preset)
    return preset, rows, skipped


def _plan(design, rows):
    """Split rows into (to_add, to_update, unchanged, unit_mismatch)."""
    params = design.userParameters
    to_add, to_update, unchanged, mismatch = [], [], [], []
    for r in rows:
        existing = params.itemByName(r.name)
        if existing is None:
            if design.allParameters.itemByName(r.name) is not None:
                mismatch.append((r, "name is already used by a model parameter"))
            else:
                to_add.append(r)
        elif existing.unit != r.unit:
            mismatch.append((r, f"unit in Fusion is {existing.unit!r}, CSV says {r.unit!r}"))
        elif existing.expression.replace(" ", "") != r.expression.replace(" ", "") or (
            existing.comment != r.comment
        ):
            to_update.append((r, existing))
        else:
            unchanged.append(r)
    return to_add, to_update, unchanged, mismatch


def _short(items, fmt, limit=15):
    out = [fmt(i) for i in items[:limit]]
    if len(items) > limit:
        out.append(f"... and {len(items) - limit} more")
    return "\n".join(out)


def run(context):
    global _app, _ui
    try:
        _app = adsk.core.Application.get()
        _ui = _app.userInterface
        design = adsk.fusion.Design.cast(_app.activeProduct)
        if not design:
            _ui.messageBox("Open a Fusion design (Design workspace) first.")
            return

        picked = _choose(_ui)
        if picked is None:
            return
        title, rows, skipped = picked
        to_add, to_update, unchanged, mismatch = _plan(design, rows)

        summary = [
            f"Source: {title}",
            f"Add: {len(to_add)}   Update: {len(to_update)}   Unchanged: {len(unchanged)}",
        ]
        if to_update:
            summary.append(
                "\nWill update:\n"
                + _short(
                    to_update, lambda p: f"  {p[0].name}: {p[1].expression} -> {p[0].expression}"
                )
            )
        if skipped:
            summary.append(
                "\nSkipped (blank in the CSV, or depends on a blank):\n"
                + _short(skipped, lambda r: f"  {r.name}")
            )
        if mismatch:
            summary.append(
                "\nNot touched, fix by hand:\n"
                + _short(mismatch, lambda p: f"  {p[0].name}: {p[1]}")
            )
        summary.append("\nContinue?")
        answer = _ui.messageBox(
            "\n".join(summary),
            "Load POISE parameters",
            adsk.core.MessageBoxButtonTypes.YesNoButtonType,
        )
        if answer != adsk.core.DialogResults.DialogYes:
            return

        failed = []
        added = updated = 0
        params = design.userParameters
        # to_add is already in dependency order; updates may reference new names, so
        # add first, then update.
        for r in to_add:
            try:
                value = adsk.core.ValueInput.createByString(r.expression)
                if params.add(r.name, value, r.unit, r.comment) is None:
                    failed.append((r, "Fusion returned no parameter"))
                else:
                    added += 1
            except Exception as exc:  # Fusion raises RuntimeError with its message
                failed.append((r, str(exc).splitlines()[0]))
        for r, existing in to_update:
            try:
                existing.expression = r.expression
                existing.comment = r.comment
                updated += 1
            except Exception as exc:
                failed.append((r, str(exc).splitlines()[0]))

        msg = f"Done. Added {added}, updated {updated}, failed {len(failed)}."
        if failed:
            msg += "\n\nFailed:\n" + _short(
                failed, lambda p: f"  {p[0].name} ({p[0].source}): {p[1]}"
            )
        _ui.messageBox(msg)
    except Exception:
        if _ui:
            _ui.messageBox(f"Failed:\n{traceback.format_exc()}")
