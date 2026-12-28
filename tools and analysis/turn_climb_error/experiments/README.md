Rough working scripts behind the results in issue 3, kept as a record. They expect the sample files
and replay programs in the current folder, and are not maintained.

- `gload.py`: g-load and climb error in the recordings in `test-data`. Run from the repository root.
- `v_shift.py`: like `simulate_circling.py`, with sensor errors that change after takeoff.
- `stress.py`, `strep.py`: spirals and pressure gusts, and their report.
- `start.py`, `startrep.py`: start-up and shaking, and their report.
- `vrep.py`: compares filter variants over the simulated flights.
- `v_328.py`, `rep328.py`, `v328_pause_rules.patch`: the same flights through the full v3.2.8 path,
  comparing its limits for pausing bias learning with 0.5 g limits and with almost no pause.
- `repw.py`: compares limits for pausing bias learning in the fix for v3.2.7 and earlier.
