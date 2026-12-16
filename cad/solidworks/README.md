# cad/solidworks: CAD parameter tables to SolidWorks global variables

```bash
python cad/solidworks/make_equations.py          # rewrite equations/*.txt from the CSVs
python cad/solidworks/make_equations.py --check  # what CI runs: fail if a file is out of date
pytest -q cad/solidworks
```

- [`poise_params.py`](poise_params.py) reads the CSVs listed in `DESIGNS`, checks names, references and cycles, and
  puts the rows in dependency order. `TOML_LINKS` lists the CAD parameters that repeat a number from
  `model/poise_arm.toml`; the tests fail if one drifts.
- [`make_equations.py`](make_equations.py) writes one file per design in [`equations/`](equations/):
  `"name"= expression   'comment`, CRLF line ends. Each SolidWorks part and assembly links its file
  (*Equations → Link to external file*), so a CSV change reaches the model on rebuild.
- [`test_solidworks_equations.py`](test_solidworks_equations.py) evaluates every generated file and checks it gives
  the same numbers as the CSVs.

**Not yet read by SolidWorks.** The format follows SolidWorks' exported equation files; day 1 of
[`docs/cad-plan.md`](../../docs/cad-plan.md#3-parameters-csv-to-solidworks-global-variables) checks it in SolidWorks.
Don't edit the `.txt` files by hand: edit the CSV and re-run.
