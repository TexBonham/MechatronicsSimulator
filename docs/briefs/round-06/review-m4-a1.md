# Review: M4-A1 (spec rows, stubs, milestone reassignments)

Reviewer: Fable (general-purpose), read-only. Review from the spec and the diff only, never the writer's summary.
Diff: `git -C /home/user/MechatronicsSimulator-06-a1 diff round/06-milestone-4..wip/06-a1`. The brief the diff
answers: `docs/briefs/round-06/m4-a1.md`. Also read: `docs/CLAUDE.md` (spec format), `docs/spec/0000-template.md`,
`tests/CLAUDE.md` (stub conventions), rulings M4-1 to M4-9 in `docs/queue.md` (search "M4-1"), the Rulings table of
`docs/briefs/round-06/plan.md`. Call cap 25. Change nothing.

Check, and report each finding with file:line and a severity (blocker, major, minor):
1. Every row of the brief's table exists once, with an ID that follows its module's sequence, the M4 tag, a tier,
   sources that exist, and the tolerance the brief gives (proposed ones marked proposed). Nothing in the brief's
   table is missing, merged or silently reworded into a different behaviour.
2. Each row is a testable "shall", states what happens when the feature is absent (existing designs unchanged
   where the brief says so), and contradicts no existing row. List every existing row a later behaviour brief
   must edit because the new row supersedes or conflicts with it (the writer named ENG-056 against the
   transmission out-of-scope row and LIB-036 against LIB-021; verify those and look for more).
3. Physics in the rows: re-derive the two ENG-053 oracles (terminal speed sqrt(2 m g / (rho C_d A)); a pendulum's
   1 / amplitude growing by (4 / 3) rho C_d A L / m per cycle for quadratic drag at small angle) and say whether
   the row states them correctly, including what "amplitude" and "cycle" mean. Check BLD-042's drag table values
   (sphere, cylinder in cross flow, box) against standard references and say whether each needs a Reynolds-number
   caveat for a payload moving at 0.1 to 1 m/s.
4. Stubs: one strict expected-failure stub per new row, in the right tier's file, in the file's pattern; no
   existing test altered; `python3 tools/traceability.py --root /home/user/MechatronicsSimulator-06-a1` exits 0.
5. `docs/milestones.md`: the M4 column says what M4-1 to M4-9 and the owner's rulings of 2026-12-08 say (two
   rounds; no direct Simscape or Fusion comparison; URDF now, STEP after a decision; air drag; the fidelity items
   moved after milestone 5); no fact invented; the gantry-team answers marked are the ones
   `docs/gantry-team-inputs.md` records.
6. Invariants and R-18: nothing design-specific in a general row (the gantry may appear only as the example or
   in ACC and FW rows); no row grants the controller true state.

Report: verdict (accept, accept with fixes, reject), then findings in the order above, under 400 words.
