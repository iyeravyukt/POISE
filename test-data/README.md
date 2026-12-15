# test-data/

Measurements from the test stand and the assembled arm.

- `raw/`: data exactly as recorded. Never edit these files; add a new file instead.
- `processed/`: cleaned and derived data produced by scripts in `analysis/`.

## Templates
Blank headers for each test are in `templates/`. Copy one into `raw/`, rename it, fill the `#` metadata lines and add data rows. The scripts in `analysis/matlab/` read these columns directly.

## File naming
`<date>_<joint>_<test>_<hardware-rev>_<run>.csv`, for example `2027-02-14_j1_backlash_gearbox-v1_run03.csv`.

## Each test should record
- Date, hardware revision (git tag) and joint
- Test setup and instruments used
- Units in the column headers

## Planned tests
Backlash, torsional stiffness, efficiency, torque vs. motor current, belt stiffness and backlash vs. direct drive, and force-tracking error. See the top-level README for the full list.
