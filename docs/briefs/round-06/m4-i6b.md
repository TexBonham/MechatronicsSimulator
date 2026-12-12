# M4-I6b: tier 2 fix round (handoff: the first writer ended at 166 calls)

Agent: module-writer (Opus), fresh, in the existing worktree `../MechatronicsSimulator-06-i6` on `wip/06-i6` (tip
9379360). Read first: `git log --oneline -3` and `git show --stat` of the two commits there, the brief
`docs/briefs/round-06/m4-i6.md` (in the main checkout at `/home/user/MechatronicsSimulator`, read-only; this file
is there too), `core/integrity/CLAUDE.md`, `mechsim/integrity/CLAUDE.md`, `core/engine/CLAUDE.md` (payload welds:
section index), `core/physics/native/CLAUDE.md` (payloads), `mechsim/builder/breakable.py`,
`mechsim/integrity/tier1.py` (`break_lines`), the INT-029 and INT-030 rows and the two tier 2 check rule rows
(`docs/spec/int.md`), ENG-035 and ENG-042 (`eng.md`), the 2026-12-08 amendment in
`docs/adr/0010-mid-run-structural-failure.md`. The reviewer's probes are in `/home/user/scratch-06-ri6/`
(`probe.py`, `probeB.py`): read and reuse them. Same ownership as I6 and its follow-up, plus the weld attachment's
parameters in `core/engine/` (item 1 only, additive) with their tests and the engine contract's weld lines. Call
cap 110. One commit "M4-I6 fix round: review findings" (no trailer, no push). Builds: `MECHSIM_JOBS=4
tools/locked_build.sh core debug ...`; prefer foreground commands with generous timeouts (a container restart
loses background work).

The stage review accepted buckling collapse and the wiring, and found one blocker in the fastener break. The
invariant audit was clean.

1. BLOCKER: the weld's stiffness comes from the held body's own mass and inertia (`multibody_provider.cpp:693-696`:
   an implicit six-coordinate spring-damper critically damped at 1000 Hz, k = m w^2), and `breakable.py` does not
   refuse a held body with children. The reviewer's probe: a 7.85 g bracket holding a 7.85 kg block at 0.2 m
   drops the block 0.20 m in 0.3 s where the rigid joint holds it, while the run's line states 2.48e-7 m; without
   the lever arm the sag is 0.24 mm, underdamped, and the weld force peaks at 129 N against 77 N static, so a
   spurious break is possible. Fix: a breakable fastening's weld takes explicit stiffness and damping from the
   document, computed by the builder for what the fastening actually holds: the composite mass M and the
   composite inertia tensor I about the weld point of the held body's whole subtree at the reference
   configuration (every body below it through any joint, and any payload the design hangs there), translational
   k = M w^2 and c = 2 M w, rotational k = I w^2 and c = 2 I w (tensor-valued or its principal values with the
   axes: state which the engine takes), w = 2 pi 1000 Hz from one constant written into the document (remove the
   duplicate `WELD_FREQUENCY`). The engine's weld gains optional explicit parameters; without them it behaves
   exactly as today (the payload weld's bit-identity test must still pass, and add one if there is none). State
   in the row what is approximate: the composite is taken at the reference configuration, so a subtree that
   moves far changes the true inertia; the weld is a 1 kHz element at a 1 ms step (omega h = 6.3: the scheme
   damps it; its static deflection is the only resolved effect).
   Oracles (derive in the comment block): static: under the subtree's weight the translational sag is g / w^2 =
   2.4849e-7 m whatever the mass, and for a load at lever arm d the rotation is at most g / (d w^2) since I is at
   least M d^2 (derive the exact figure for the fixture); the reviewer's bracket-and-block probe holds the block
   within that static figure plus 1e-9 m over 0.3 s; the weld force settles to the static load with an overshoot
   no greater than the critically damped closed form allows (derive the bound for a load applied as a step) and
   never reaches the breaking load when the breaking load is 1.5 times static; a held body whose subtree is
   released by a payload change is handled or refused by name.
2. MAJOR: the lumped chain of N = 8 buckles at 0.9872 of Euler's load (ENG-042), and the collapse triggers at
   Euler's, so between the two a chain bows laterally and no collapse fires; the collapse oracle passes only
   because its column is perfectly straight. State this in the INT-029 row, the check rule row and both
   contracts, with the window's size per support condition from ENG-042's figures, and add a test with a small
   initial lateral imperfection showing what happens in the window (the member bows, tier 1's strength check
   sees the bending, the collapse fires at Euler's load): assert what the rule says, nothing fitted.
3. MAJOR: the end-to-end run (`tests/unit/test_integrity_break_run.py:26-29`) forces the break at the window's
   first tick (breaking load below the static weight). Make it the brief's oracle: a force ramp (or a payload
   mass change) that crosses the breaking load strictly between two ticks after the evaluation start, the
   release at the derived tick, nothing before it, the body free afterwards with the derived positions.
4. Minor: `integrity_party.cpp:351-353` returns silently when a breaking load has no weld: throw (`LimitsError`
   naming the fastening; invariant 7). The INT-030 row still says "disable that fastener's constraint": restate
   it to the weld release. `[ENG-033]` on `core/integrity/tests/test_integrity_tier2.cpp:413` mis-credits
   traceability: the test covers a load release (ENG-035). Rename `Tier1Setup.yield_offset` to
   `publishes_requests` (one consumer, `core_driver.py:515`). Commit a bit-identity test: the pendulum's archive
   hash is the same with the tier 2 code path present and no entry (assert equality against a run through the
   driver with the entries absent, not a stored literal).
5. The ADR 0010 amendment repeats the unconditional "critically damped at 1000 Hz" claim: rewrite it to item 1
   (composite stiffness, rotational stiffness, the reference-configuration approximation), and add what it
   omits: the tier 1 fastener load of a breakable fastening now reads the weld's force; held bodies appear as
   payload columns in the record; ENG-033 (constraint disable) stays unused until round 5 ruling 23's six-row
   fixed constraint exists, which would replace the weld. Flag it for the owner's review.

Commands. Filtered: `MECHSIM_JOBS=4 tools/locked_build.sh core debug -R 'integrity|native_adapter|model_changes|weld|payload'`;
`tools/locked_build.sh run uv run pytest tests/unit -k "integrity or tier1 or translate or builder or core_driver" -q -n 4`.
Once at the end: `MECHSIM_JOBS=4 tools/locked_build.sh core debug-sanitize -LE reference -R
'integrity|native_adapter|model_changes|weld|payload'`, schema staleness, G3 and P1 archives against 9379360
(every dataset and attribute), lint, format, types, traceability. No full suite here (W-09).

Report: the agent file's template, under 250 words, plus: the fixture's derived static deflections and the
measured ones; the collapse window per support condition.
