# EICROC Tools

Software for EICROC ASIC testing and characterization
for AC-LGAD detector development.

## Repository structure

- psu/: E3648A power supply GUI, CLI and probe utilities.
- psu/logger_development/: Experimental timestamped PSU logger.
- daq/timing_development/: Timestamped DAQ development,
  source versions, replay tests and validation benchmarks.
- analysis/: Data analysis scripts.
- plotting/: Visualization and diagnostic scripts.

## DAQ upstream

https://github.com/ajentsch/EICROC_BNL_Rice

Baseline commit:
ddade782859cf5c10b1c8abed0fff446e4058b2a

The original BNL-Rice working repository is maintained separately.

Raw data, acquisition outputs, PSU logs, compiled binaries
and credentials are excluded from this repository.

The timestamped PSU logger is experimental and has not
been validated for live hardware operation.
