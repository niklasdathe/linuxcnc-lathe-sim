# LinuxCNC reference outputs (closed-loop phase C0)

Outputs of LinuxCNC itself, recorded so the trace checks can be replayed without a
LinuxCNC build (`tests/test_trace.py`, replay section). LinuxCNC is GPL; these files are
its *output* for programs of this repository, not LinuxCNC code, and are committed under
this repository's licence (proprietary, see `LICENSE`).

- **LinuxCNC:** commit `f6d2c4efbe7be7a5d8fd3aef4f9cd42fc2ee022f` (2.10 pre, `uspace`), built
  as in `.github/workflows/ci.yml`.
- **Recorded:** 2026-12-11, in a CI-like Ubuntu 24.04 container (non-realtime `uspace`).

## Files

| File | What | Command |
|---|---|---|
| `<program>.canon` | Canonical machining calls of `rs274` (standalone interpreter) for the six C0 programs (`nc_files/01`–`03`, `nc_files/intuicam/*`), each with its machine's headless ini and tool table | `trace_check.run_rs274(lcnc, ini, tbl, ngc)`: stages the ini like `run_sim.py`, prefixes each block with `N<file line>`, runs `rs274 -g -i ini -t tbl -v var -n 0` |
| `01_facing_and_od_turn_g64p0.001.ngc`, `02_g76_threading_g64p0.001.ngc` | The sample programs with `G64 P0.001` inserted before the first block (`test_trace.with_path_tolerance`) | |
| `*_g64p0.001.canon` | rs274 canon of those two programs | as above |
| `*_g64p0.001.trace.csv.gz` | Servo-rate traces of those two programs on `modulathe_v2_headless.ini`, `G54 X0 Z0`, feed override 100 (capped at the 50 mm/s machine limit; G76 is spindle-synchronised and ignores it) | `run_sim.py --feed-override 100 --trace` |
| `01_facing_and_od_turn_default.trace.csv.gz` | Trace of `nc_files/01_facing_and_od_turn.ngc` as it is (plain `G64`, no `P`), feed override 1.0: shows the ~25 µm corner rounding of the known issue (niklasdathe/IntuiCAM#228) | `run_sim.py --feed-override 1.0 --trace` |

`test_rs274_canon_matches_recorded_reference` regenerates the canon files on every live run;
if LinuxCNC's interpreter changes, that test fails and the files (and traces) are recorded again.
