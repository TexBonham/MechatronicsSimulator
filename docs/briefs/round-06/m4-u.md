# M4-U: URDF import (rulings M4-1, M4-2)

Agent: module-writer (Opus). Worktree `../MechatronicsSimulator-06-u` on branch `wip/06-u` from
`round/06-milestone-4`. Read first: root `CLAUDE.md` (tables), `mechsim/design/CLAUDE.md`, `mechsim/design/cad.py`
(167 lines: the interface and the mass cross-check that exist), spec rows DES-021, DES-022, DES-024, DES-027,
DES-037, DES-051 (`docs/spec/des.md`) and ACC-035 (`acc.md`), their stubs (`tests/unit/test_des_stubs.py`,
`tests/acceptance/test_acc_stubs.py` search "ACC-035"), `designs/pendulum/design.yaml` with its README, the body,
joint and placement models in `mechsim/design/schema.py` (reach them by the section index in
`mechsim/design/CLAUDE.md`, never a full read), `mechsim/cli.py` (the subcommand table, lines 160 to 190). Call cap
120. Commit once ("M4-U: URDF import"), no trailer, no push.

You own: `mechsim/design/cad.py`, new `mechsim/design/urdf.py`, the `import-urdf` subcommand in `mechsim/cli.py`
and its handler, new fixtures under `tests/fixtures/urdf/`, new `tests/unit/test_urdf_import.py`, the stubs of the
rows below, `docs/spec/des.md`, `acc.md`, `mechsim/design/CLAUDE.md`, the README's command list if it has one.
Nothing in `mechsim/builder/` or the design schema: if the design model cannot express something URDF carries,
report it under Open issues.

## What to build

`UrdfImporter` implemented with the standard library's XML parser (no new dependency): a URDF file becomes a
`UrdfImportResult` and, through one function, a design document fragment the loader accepts: bodies with mass,
centre of mass and inertia from `<inertial>` (DES-022: the declared values are the design's values), joints with
type, parent, child, origin, axis and limits, and each link's visual and collision mesh references kept as file
references resolved relative to the URDF file without reading geometry (DES-051; a missing mesh file is an error
at import naming it, DES-027). `mechsim import-urdf <file.urdf> --out <design.yaml> [--material <name>]` writes a
design file that validates; bodies get the material given on the command line, and a body with no material is
rejected at load, not at import (DES-037: the CAD source does not supply it).

Rules, each with a test:
- Joint types: `fixed`, `revolute`, `continuous` (a revolute joint with no limits), `prismatic`, `floating` (free),
  `planar` map to the library's joint types; any other type, or a `mimic` element, is an error naming the joint
  (DES-024). A revolute or prismatic joint without `<limit>` is an error naming it (URDF requires it).
- Frames: URDF gives each joint's `origin` (xyz, rpy as fixed-axis roll, pitch, yaw: R = Rz(yaw) Ry(pitch)
  Rx(roll)) in the parent link frame and the inertial origin in the link frame; the inertia tensor is about the
  inertial origin in its own axes. State in the DES-021 row how each maps onto the design's placement and inertia
  conventions, and test the rotation with a non-trivial rpy against a hand-computed matrix (give the numbers in
  the test's comment block).
- Units: URDF is SI (m, kg, kg m^2, rad); the written design file carries explicit unit strings (invariant 3).
- Structure errors, each naming the element: no `<robot>` root; a link without `<inertial>` (rejected unless it
  is the root link used as the world, say which rule you take and put it in the row); non-finite or non-positive
  mass; an inertia tensor that is not positive definite or violates the triangle inequality (I_xx + I_yy >= I_zz
  and cyclic); duplicate link or joint names; a joint naming an unknown link; a kinematic loop or two roots (URDF
  is a tree); names that are not valid design names are mapped by a stated rule (lower case, non-alphanumerics to
  underscores) and a collision after mapping is an error.
- Determinism: importing the same file twice writes byte-identical output.

## Oracle (ACC-035: built from an imported URDF with no design-specific code)

Write `tests/fixtures/urdf/pendulum.urdf` by hand to describe the same mechanism as `designs/pendulum/design.yaml`
(read its bodies, joint and placement; do not generate the URDF from the design with code under test). Assert:
(1) the imported design builds with the shipped library; (2) its neutral model equals the shipped pendulum's in
every body mass, centre of mass, inertia and joint placement to 1e-12 relative (list any field URDF cannot carry,
such as the design's damping open parameter, and how the test supplies it); (3) a P1 run of the imported design
gives the period the shipped design gives, identical to the last printed digit, and within the shipped case's own
tolerance of the closed form 2 pi sqrt(I / (m g d)) evaluated from the URDF's numbers. Convert the ACC-035 stub on
that; its row says the import path is shown on the pendulum because no URDF of the gantry exists (Decisions log
row 21).

DES-022's second half (values recomputed from STEP compared with the declared ones) waits on the STEP decision:
leave that clause's stub in place and say so in the row; `cross_check_mass` already exists.

## Commands

Filtered: `uv run pytest tests/unit/test_urdf_import.py tests/unit/test_des_stubs.py tests/unit/test_cli.py -q`
and `uv run pytest tests/acceptance/test_acc_stubs.py -k "acc_035" -q`. At the end: `uv run ruff check .`,
`uv run ruff format --check .`, `uv run mypy`, `python3 tools/check_imports.py`, `python3 tools/traceability.py`.
No full suite here: CI runs it after the coordinator pushes (W-09).

## Report

The agent file's template, under 200 words.
