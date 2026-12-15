# analysis/

Engineering analysis and test-data processing.

## Layout
- `matlab/`: functions that turn files in `test-data/raw/` into numbers and plots in `test-data/processed/`. Written to run in both MATLAB and GNU Octave.
- `sizing/`: joint torque sizing inputs (`arm_params.template.json`, run with `poise-size` from `software/`).
- `fea/`: FEA setups and results (starting with the cycloidal disc), with a short note on loads, boundary conditions and mesh for each study.

## MATLAB functions

| Function | Input columns | Output |
|---|---|---|
| `poise_read_csv` | any POISE CSV (`#` metadata lines, then a header row) | struct of column vectors + `meta_` |
| `poise_backlash_stiffness` | `torque_nm`, `angle_rad` (hysteresis sweep, input locked) | lost motion (rad, arcmin), torsional stiffness (N·m/rad) from linear fits of the high-load regions |
| `poise_efficiency` | `input_torque_nm`, `input_speed_rad_s`, `output_torque_nm`, `output_speed_rad_s` | efficiency and measured ratio per point |
| `poise_torque_constant` | `current_a`, `torque_nm` | effective output torque constant, offset, R² |
| `poise_force_tracking` | `time_s`, `force_cmd_n`, `force_meas_n` | RMS, max and mean force error after a settle time |

`analyze_backlash.m` is a worked script: set `RAW_FILE`, run it, and it prints results and saves a plot and a results file to `test-data/processed/`. Copy it for the other tests.

Blank CSV headers for each test are in [`test-data/templates/`](../test-data/templates/).

## Self-checks
```bash
cd analysis/matlab
octave --no-gui --eval "addpath('tests'); run_tests"     # or in MATLAB: addpath('tests'); run_tests
```
The checks use synthetic signals with known parameters, generated in memory, to confirm each function recovers them. They are not test data and nothing synthetic is saved to `test-data/`.

## Rules
- Every plot must trace back to a raw data file and the script that produced it.
- Compare each measurement against its design prediction, and record both.
- Only report numbers that were actually measured or calculated.
