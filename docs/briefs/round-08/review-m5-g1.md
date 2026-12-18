# Review brief: M5-G1 and M5-G1b (the gear transmission and the angle position of a limit switch)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Subject: `wip/08-g1` at 3689d2f, cut from
`round/08-milestone-5` at 992d69d; two commits, e9ae0c4 (G1: code and spec rows) and 3689d2f (G1b: the tests and
oracles). Diff: `git -C /home/user/MechatronicsSimulator-08-g1 diff 992d69d 3689d2f` (19 files, about 1670
insertions). Briefs of record: `docs/briefs/round-08/m5-g1.md` (the oracles) and `m5-g1b.md`; the reason for the
work: `report-a0.md` answers 1 and 2; round 8 ruling 1 (`docs/queue.md`). The writers' reports are condensed in your
prompt.

Use the writers' worktree `/home/user/MechatronicsSimulator-08-g1` read-only (both writers have finished; its
environment is synced): no edits, no commits, no `uv sync`. Probes in `/home/user/scratch-08-g1-review/`, run with
that environment (`uv run --no-sync --project /home/user/MechatronicsSimulator-08-g1 python <probe>`). `-n 2`. Call
cap 50.

## Check, in this order

1. The builder's gear (`mechsim/builder/physics.py` `_transmission`, `run_damping.py`, `mechsim/physics/driven.py`
   `driven_inertia`): the ratio's sign and meaning against `GearPair` (shaft angle over driven angle) and the engine's
   gear coupling (`core/engine/CLAUDE.md` line 158, `transmission.hpp`); stiffness and backlash units; BLD-041's
   D = 2 zeta sqrt(k I) with I about the driven joint's axis (is the derivation right for a revolute output, and is I
   the inertia the engine's mode actually has: parallel axis, every joint at zero, member chains as uniform bars?);
   `self_locking: true` refused. Belt and lead screw byte-identical (neutral JSON, digests): show it.
2. The wiring (`mechsim/testing/core_wiring.py`): `driven_per_shaft_radian`; the brake's A0 through a gear,
   1 / (J + I / N^2); a stepper on a gear's shaft: is the load torque and the reflected inertia the stepper model sees
   right for a gear (no test drives a stepper through a gear; read the path and say whether A1's first run can trust
   it, with a probe if one is cheap); any remaining place that assumes a prismatic output.
3. The limit switch's angle (`mechsim/design/schema.py` `senses`, `rotary_limit_switch.yaml`, the wiring's
   `revolute_offset`): the dimension follows the joint; each refusal; the placement twist added on a revolute joint
   where a linear offset was added before (was the old behaviour wrong for any shipped design, and does any shipped
   design's recording change?); the `nonzero` flag on quantity parameters (`mechsim/library/schema.py`, part values
   and overrides).
4. The oracles (`tests/reference/test_gear_pair.py`, `tests/unit/test_gear_pair.py`): closed forms independent of the
   implementation; the "scheme-corrected" comparisons use the engine's stated scheme decay and frequency ratio
   (ruling 45, `scheme_mode`), not a fitted correction; tolerances as `bld.md`'s new row states them; can each test
   fail (try one probe: a wrong sign or a wrong N in the builder's gear entry in a scratch copy)?
5. The reader limits recorded as strict xfails (DES-043: the first sample wrapping into (-pi, pi]; SIG-001: a joint
   placed with a half turn about a normal axis reading 0): are the rows the right ones; should the wiring refuse an
   encoder at that placement as it refuses a switch (cheap), and is anything shipped placed so?
6. Spec and contracts (R-18): `lib.md`, `bld.md`, `des.md`, traceability; the generated `component.json` and
   `design.json`. No contract `CLAUDE.md` was updated by either writer (`library/CLAUDE.md` Rules and types,
   `builder/CLAUDE.md` transmission damping, `design/CLAUDE.md` `senses`, `testing/CLAUDE.md` if the wiring's
   functions are indexed there): list what each needs.
7. Anything A1 (the arm on this library) or the milestone 5 gate will trip on.

Run, in the worktree, once each: `uv run --no-sync pytest tests/unit/test_gear_pair.py tests/reference/test_gear_pair.py
-n 2 -q`; `uv run --no-sync pytest tests/unit/test_builder.py tests/unit/test_design_schema.py tests/invariant -n 2 -q`.

## Verdict

Accept, accept with fixes (each fix with file:line and why), or reject. Findings by severity (blocker, major, minor,
low), each with its evidence. Write the review to `/home/user/scratch-08-g1-review/review.md` and return it as your
final message.
