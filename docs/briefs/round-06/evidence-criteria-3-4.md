# Acceptance criteria 3 and 4: the evidence by feature equalisation (M4-1, round 6)

Ruling M4-1 (2026-11-17): no direct Simscape or Fusion comparison. Criteria 3 (dynamics against Simscape) and 4
(structure against Fusion's FEA) are rewritten as analytical checks (ACC-037 to ACC-043: each result against a
closed form within a stated band), and feature equalisation supplies the seams that let a user move a design, its
loads and its results between the tools. The matching tolerances between the tools stay owed by the gantry team.
Assembled by the coordinator from the spec rows and their tests at the round 6 gate head; the gate review checks
each line.

## The rewritten criteria

| Row | Criterion | Case | Tolerance (row, T4) | State |
|---|---|---|---|---|
| ACC-037 | 3: rope pendulum period and amplitude decay against the chain's closed form (ADR 0016) | `designs/rope_pendulum` | 2 % (ruling 61: half used by the scheme's measured -0.98 % at 50 microseconds) | converted (round 5 X1b) |
| ACC-038 | 3: stepper pull-out torque against its published curve | dynamometer harness on the gantry's part | 0.01 N m proposed (owner) | open: strict expected failure, needs the electrical tier; SIG-033's harness checks the model implements the curve |
| ACC-039 | 3: settle time of a step response | `test_cases/rope_spring/S1_settle.yaml` | [0.151551, 0.162404] s about 0.159219 s | converted |
| ACC-040, ACC-041 | 4: cantilever static deflection, first frequency | `test_cases/cantilever_beam/B1_cantilever.yaml` | 2 % of 5.634768 mm and 8.255100 Hz | converted |
| ACC-042, ACC-043 | 4: simply supported deflection, first frequency | `test_cases/simple_beam/B2_simply_supported.yaml` | 2 % of 0.586955 mm and 23.172418 Hz | converted |

Each converted case carries its oracle two-sided in the case and a perturbed run that must fail (round 5 rulings 60,
62); the reference designs are release designs (ruling 62, brief M4-X1a).

## The seams (feature equalisation)

| Seam | Rows | Tests (CI tier) | Tolerance (row, T4) | What it shows |
|---|---|---|---|---|
| URDF import (design in from a CAD or robotics tool) | DES-021, DES-022, DES-024, DES-027, DES-037, ACC-035 | `tests/unit/test_urdf_import.py` (parse, joint map, declared mass properties, rejection by name, relative paths, material declared), `tests/unit/test_cli.py` and `test_facade_service.py` (the `import-urdf` command), `tests/acceptance/test_acc_stubs.py` ACC-035 (the pendulum built from an imported URDF with no design-specific code) | n/a (structural); DES-022's declared-against-recomputed mass tolerance not set (owner; it needs STEP) | A URDF (the fixture is a hand-written pendulum URDF, plan assumption 5) becomes a design the loader accepts, with the declared masses and inertias used as given; unsupported joints and missing files are errors |
| FEA load-case export (loads out to Fusion's FEA) | INT-032, INT-033 | `tests/unit/test_fea_handoff.py` (export per case: peak force and torque at each joint and mount with location, direction and magnitude; the design version recorded), `tests/unit/test_integrity_facade.py` | INT-032: exported force and torque equal the static equilibrium within 1e-9 relative on a rigid fixed-joint chain at rest (proposed, owner) | The loads a run puts on each joint and mount leave in a file an FEA tool can apply, tied to the design version |
| FEA result import (stiffness back from Fusion) | INT-034, INT-035, DES-035 | `tests/unit/test_fea_handoff.py` (stiffness, deflection and natural frequencies read; calibrated deflection and first frequency written into the design; a version mismatch an error), `tests/unit/test_cli.py`, `tests/acceptance/test_facade_conformance_stubs.py` | INT-034: stiffness cross-check 1e-6 relative; built scales at the chain's own values within 1e-9 (proposed, owner) | An FEA result calibrates a flexible member's lumped chain (BLD-019), so the simulator's deflection and first mode match the FEA model's by construction |
| MAT export (series out to MATLAB and Simscape) | REC-017 | `tests/unit/test_record_export.py` | n/a | Any recorded series leaves as a MAT file a Simscape model can be compared against |
| Stepper against its published curve | ACC-038, SIG-033 | `tests/acceptance/test_acc_stubs.py`: `test_sig_033_pull_out_follows_the_catalog_curve` (75 to 600 rpm), `test_sig_033_pull_out_at_the_curve_s_last_speed` (900 rpm, strict expected failure), `test_acc_038` (strict expected failure) | SIG-033's harness: pull-out between T_p - r / omega_d and T_p + 7.7e-5 N m (2.81e-3 to 1.49e-3 N m); ACC-038's 0.01 N m proposed (owner) | The model implements the curve it is given; an independent check of model against motor needs the electrical tier: criterion 3's motor part is open |
| Analytical checks (each result tied to a closed form) | the reference tier: ENG, BLD, INT, LIB rows labelled `reference`; ACC-039 to ACC-043 (rope spring settle, cantilever and simply supported beam deflection and first frequency) | `tests/reference/`, `core/**/tests` with the `reference` label, `tests/acceptance/test_acc_stubs.py` ACC-039 to 043 | per row; ACC-039 to 043 in the analytical tolerances row of `docs/spec/acc.md` (2 % bands, owner) | The quantities a Simscape or FEA model would produce (periods, settle times, deflections, frequencies, reactions) agree with closed forms within stated bands; the reference-validator's gate report lists the measured values |

Not shown, by ruling: no Simscape or Fusion model of the gantry is run; no tolerance between the simulator and
either tool is set (owed by the gantry team); STEP import (DES-017 to 020, 023, LIB-028) waits on the owner's
decision after spike T, so the declared-against-recomputed mass check of DES-022 is not exercised; no URDF exported by
Fusion or a robotics tool was read, and no FEA tool has read the load-case file or written the result file the import
reads (plan assumption 6); no seam is exercised on a gantry case.
