# tools/: contract

Stdlib Python checkers (3.12 floor), run by the tests and `tools/hooks/`, and one benchmark, which imports `mechsim`.

## check_imports.py

`python3 tools/check_imports.py [--root ROOT] [paths...]`. Parses with `ast`, dynamic imports included. Exit 1 on any violation, else 0.

Rules (`RULES`):
- `mujoco`, `mechsim.physics.mujoco`: forbidden anywhere (prefix `""`), the bridge retired (ADR 0004, PHY-026)
- Qt, PySide, PyQt, OpenGL, tkinter, vispy, glfw, pygame, pyqtgraph: only under `mechsim/viewer/` (invariant 9)
- `hppfcl`, `fcl`, `pycollision`: only under `tests/` (R-05)
- `mechsim.viewer`: only under `mechsim/viewer/`, `mechsim/facade/` (the facade serves it, VIE-014; ruling 15) and `tests/` (invariant 9)
- `tests`: never under `mechsim/`

## traceability.py

`python3 tools/traceability.py [--write] [--root PATH]`. Checks spec IDs against Python and C++ citations and compares the generated `docs/spec/traceability.md`.

- `--write`: regenerate the matrix instead of comparing
- `--root PATH`: repository root (default: parent of `tools/`)
- Exit 0: clean. Exit 1: violations, or a stale matrix without `--write`. Exit 2: usage error.

## realtime_factor.py

`uv run python tools/realtime_factor.py [case.yaml ...] [--repeats N]` (ENG-029): each case (default all of `test_cases/`)
run as `mechsim run` runs it, one line of factors and one of seconds per phase; needs a machine with nothing else on it.

- `measure(case, repeats)` -> `Timing`: `engine_factor` (simulated time over the time inside the physics party's steps,
  the smallest of `repeats` runs with every party wrapped in `TimedParty`), `run_factor` (over first tick to closed
  archive, one plain run), `line()`, `split()`; a case that errors is a `MeasurementError`
- Used by `tests/unit/test_eng_stubs.py` (`-k eng_029`), which skips under `-n`: a failure with
  `MECHSIM_REQUIRE_REALTIME=1`

## Section index

| Section | File | Line |
|---|---|---|
| Data model | traceability.py | 40 |
| File helpers | traceability.py | 89 |
| Spec parsing | traceability.py | 129 |
| Python citations | traceability.py | 240 |
| C++ citations | traceability.py | 334 |
| Checks | traceability.py | 473 |
| Matrix | traceability.py | 518 |
| CLI | traceability.py | 592 |
