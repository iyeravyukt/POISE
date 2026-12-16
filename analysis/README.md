# analysis/

Engineering analysis and test-data processing.

## What goes here
- `matlab/`: MATLAB scripts that turn files in `test-data/raw/` into results in `test-data/processed/` and plots
- `fea/`: FEA setups and results (starting with the cycloidal disc), with a short note on loads, boundary conditions and mesh for each study
- `sizing/`: joint torque sizing, belt sizing and other hand calculations

## Rules
- Every plot must trace back to a raw data file and the script that produced it.
- Compare each measurement against its design prediction, and record both.
- Only report numbers that were actually measured or calculated.
