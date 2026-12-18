# M5-G1b: the gear and the angle switch, the tests and the oracles (G1's handoff)

Round 8, milestone 5. G1 (`m5-g1.md`, read it whole: the oracles are its) stopped at its call checkpoint with the code
and the spec rows in and no oracle written: e9ae0c4 on `wip/08-g1`. This brief writes the tests, runs them, fixes
what they find, and runs the full suite. Owner ruling 1 of round 8 (`docs/queue.md`, "Round 8 rulings").

Agent: module-writer (Opus), fresh, in the existing worktree `/home/user/MechatronicsSimulator-08-g1` on `wip/08-g1`
(e9ae0c4; G1's writer has finished; the environment is synced, use `uv run --no-sync`). `-n 2` (four shared cores).
Python and data only: if a fix needs `core/`, stop and report. Call cap 90; past 70 calls write a handoff note and stop
at a clean commit. Commits on `wip/08-g1`, no trailer, no push; check `git config user.name` gives Tex Bonham.

## What G1 built (its report, condensed; verify, do not trust)

- `gear_pair` type (`catalog/gear_pair.yaml`, plugin `cpp: gear_pair`, mounts `input` shaft and `output` clamp):
  `ratio` dimensionless in [-1000, 1000] and nonzero (a new `nonzero` flag on quantity parameters, checked in
  `check_bounds` for part values and overrides), `stiffness` N m/rad, `backlash` angle default 0, `damping_ratio`,
  `self_locking` false (true refused at build), `slip` 0, `mass`; part `gear_pair_generic_20to1` (20, 0.90,
  2000 N m/rad, placeholders).
- Builder: the gear branch writes `ratio` with its sign, stiffness N m/rad, backlash rad; BLD-041's D = 2 zeta sqrt(k I)
  with I = `driven.driven_inertia` (the driven subtree's inertia about the driven joint's axis, every joint at zero,
  member chains as uniform bars); `run_damping`'s gear line.
- Wiring: `_metres_per_radian` became `driven_per_shaft_radian` (1 / ratio for a gear); the brake's A0 through a gear
  1 / (J + I / N^2); a brake on the shaft holds T_b N at standstill and slips above T_b N / eta (the engine's
  efficiency convention; between them it creeps).
- `rotary_limit_switch` type (angle resolution and noise); `senses.position` a length or an angle by the joint, an
  angle stored as `AngleValue`; refusals naming component and joint (wrong dimension, no unit, wrong switch type for
  the joint, a joint neither revolute nor prismatic); the wiring adds the placement's twist about the axis to a switch
  on a revolute joint (`revolute_offset`), where it had added a linear offset.
- Test scaffolding: `tests/reference/gear_support.py` (fixtures; `physics_samples` for physics-only runs, a probe gave
  the shaft at 0.2 rad, 20 x 0.01; `layer_rows` for runs with the signal layer: kernel plus a null controller on the
  fixture's logic rail); `tests/unit/test_gear_pair.py` with three strict stubs.
- Run by G1: the filtered unit set and `tests/invariant`, 1729 passed, 3 xfailed; the byte-identity set
  (`test_gantry_integration`, `test_builder`, `test_damping_run`, `reference/test_transmission_damping`,
  `test_core_wiring_m2`), 141 passed; no neutral JSON or digest regenerated. The full suite not run.

## Write and pass (closed forms in the tests; never values read from the implementation)

1. Convert the three stubs in `tests/unit/test_gear_pair.py`.
2. Unit tests: the catalog values and the `nonzero` refusal (part and override); the builder writing `GearPair`,
   refusing a prismatic output and `self_locking: true`; D against 2 zeta sqrt(k I) with I = I_c + m c^2 for a link on
   its joint; `driven_inertia`'s closed forms (a box link, a two-body subtree, a member chain as a uniform bar m L^2 / 3);
   `revolute_offset` (0, a twist beta, and the degenerate placement refused); the brake's A0 through a gear; each
   DES-043 refusal with its message; the run-damping gear line.
3. `tests/reference/test_gear_pair.py`, G1's planned oracles:
   - the two modes: the linearised 2 x 2 eigenproblem written in the test (theta_s, theta_o; I_s, I_o, m g c; spring
     k (theta_s / N - theta_o)), each mode started on its closed-form shape, measured frequency within the tolerance the
     spec row in `bld.md` states, at x = omega h <= 0.025; N = 20 and N = -20;
   - sag delta = m g c / k with the shaft held at a joint limit (lower for N > 0, upper for N < 0);
   - damping: zeta 0.1 on the stiff mode, shaft held by a 1e9 kg m^2 shaft inertia, the decay measured as
     `tests/reference/test_member_damping.py` does;
   - brake: holds at 0.9 T_b N, slips at 1.1 T_b N / eta;
   - switch: a pendulum on a revolute joint released from -1.7 rad, the switch at -1.5 rad (`actuate_above: false`,
     resolution overridden to 0), its level changing at the crossing time t* from the closed-form swing (quadrature of
     the energy integral, in the test). The level is only readable through the archive's pin signals: give the fixture a
     chip and a pin binding for the switch (as the pendulum or gantry fixtures bind pins), so the level appears in
     `pin_signals`.
4. Fix what the tests find (each fix with its spec row if behaviour changes, R-18).

## Record, do not fix (core)

G1 found two reader limits in `core/signals` (`CoordinateReader`): a joint placed turned a half turn about an axis
normal to its own reads nothing (switches refuse that placement in the wiring; encoders are unguarded); the first
sample wraps into (-pi, pi], so a switch on a joint starting more than pi from its zero is off by 2 pi. Confirm each
with a test marked strict xfail citing its row, or with a probe if no row fits, and list them in the report; the
coordinator carries them.

## Run

While iterating: `uv run --no-sync pytest tests/unit/test_gear_pair.py tests/reference/test_gear_pair.py -n 2 -q`, then
G1's filtered set. At the end, once: `uv run --no-sync pytest -n 2 -m "not long_run"`. `python3 tools/traceability.py
--write`; ruff, `ruff format`, mypy.

## Report

Each oracle measured against its closed form (numbers); the unit tests; any fix and its row; the reader limits as
found; test counts (the full suite); commits; notes for A1.
