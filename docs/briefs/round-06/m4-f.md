# M4-F: FEA load handoff (ruling M4-1)

Agent: module-writer (Opus). Worktree `../MechatronicsSimulator-06-f` on branch `wip/06-f` from
`round/06-milestone-4`. Read first: root `CLAUDE.md` (tables), `mechsim/integrity/CLAUDE.md`,
`mechsim/integrity/export.py` (152 lines: a load-case export exists), spec rows INT-032 to INT-035
(`docs/spec/int.md`), DES-034, DES-035 (`des.md`), BLD-019 and its "Calibration scheme" tolerance row (`bld.md`),
their stubs (`tests/unit/test_int_stubs.py`), the `Calibration` and `FlexibleMember` models in
`mechsim/design/schema.py` (about lines 665 to 700), the requirements doc's "Load handoff with FEA tools" (search
that phrase). Call cap 120. Commit once ("M4-F: FEA load-case export and result import"), no trailer, no push.

You own: `mechsim/integrity/export.py`, new `mechsim/integrity/fea_import.py`, the `fea-import` subcommand in
`mechsim/cli.py` and its handler, new `schemas/fea_result.json` with its generating model, new unit tests
(`tests/unit/test_fea_handoff.py`), the stubs of INT-032 to INT-035, `docs/spec/int.md`,
`mechsim/integrity/CLAUDE.md`. Do not edit `mechsim/integrity/config.py`, `registry.py` or `checks/` (brief B1 owns
them this wave), nor `mechsim/design/schema.py` (report a needed field under Open issues).

## Item 1: load-case export, INT-032 and INT-033

`export.load_case` and `write_beside` exist and the stubs are still strict expected failures. Find what the rows
ask that the export does not do, and close it: per test case, the peak force and torque at each joint and mount
with location (a point in a stated frame: the world frame at the instant of the peak, and the body the load acts
on), direction (unit vector) and magnitude, in SI with units named in the file; the time of each peak; the design
name, semver and file blob hash (D3) and the run id in every file; force and torque peaks taken separately (the
peak force and the peak torque need not coincide) and, for a mount, the combined instant as well when a check
uses it. Windowed by the case's evaluation start as the integrity table is (TST-044). An empty recording, a joint
with no recorded reaction, or a non-finite value is an error naming it (invariant 7), never a row of zeros.
Oracle: a static cantilever case from the reference designs (tip load P on length L): the root mount's exported
force is P within 1e-9 and its moment P L within the lumped chain's stated tolerance, direction (0, 0, -1) and
(0, 1 or -1, 0) per the frame convention you state in the row; and the gantry's G15 export has one entry per
joint and mount of the design, no more and no fewer (count them from the design file, not a literal).

## Item 2: FEA result import, INT-034, INT-035, DES-035

A result file (YAML, validated by a schema generated from a pydantic model as every other data file is, L4):
`design_version` (semver, required), and per member: `load` and `deflection` at the load point (the calibration
convention of DES-034: tip of a free end, else midspan), `first_natural_frequency`, optionally `stiffness`
(load / deflection, cross-checked against the two within 1e-6 relative when all three are given; a mismatch is
an error), with explicit units. `mechsim fea-import <result.yaml> --design <design.yaml>` writes each matching
flexible member's `calibration` block into the design file with `source: fea` and the design version, through the
round-trip YAML writer so comments and key order elsewhere are preserved (L6); a member in the result that the
design does not have, or that is not flexible, is an error naming it; a design version differing from the design
file's is an error naming both (INT-035) and nothing is written; a member whose calibration is an open parameter
is an error (the design decides, not the import); running the import twice is idempotent (byte-identical file).
Oracle: for the reference cantilever design, a result file carrying the closed forms (deflection P L^3 / (3 E I),
first frequency (1.8751^2 / (2 pi)) sqrt(E I / (rho A L^4))) imports, the design builds, and the built member's
`stiffness_scale` and `mass_scale` (BLD-019) come out at the values the lumped chain's known discretisation error
predicts: state the expected scales from the chain's own deflection and frequency for that segment count and
assert them to 1e-9, with the 2 percent row as the outer bound.

## Commands

Filtered: `uv run pytest tests/unit/test_fea_handoff.py tests/unit/test_int_stubs.py tests/unit/test_cli.py -q`.
At the end: `uv run ruff check .`, `uv run ruff format --check .`, `uv run mypy`, `python3 tools/check_imports.py`,
`python3 tools/traceability.py`, and the schema staleness test for the new schema. No full suite here: CI runs it
after the coordinator pushes (W-09).

## Report

The agent file's template, under 200 words, plus one line: what INT-032 needed beyond the existing export.
