# Gate review: round 8 (milestone 5; the milestone 5 gate)

Reviewer: Fable (general-purpose), fresh. Read-only; call cap 45. Worktree `/home/user/MechatronicsSimulator-08-coord`
on `round/08-milestone-5` at the gate head `090019d` (code of 6869547). This is the round and milestone gate, not a diff review: the stage
reviews of record are in scratch (`/home/user/scratch-08-*-review*/`) and summarised in `docs/queue.md`'s current
checkpoint; the cost log's rows are in `docs/cost-log.md`; the reference-validator's report and the Opus invariant audit
are given to you in the prompt. Read `docs/briefs/round-08/plan.md` (scope by requirement ID, briefs, waves, decisions
and assumptions, cost), `docs/queue.md` (the current checkpoint, round 8 rulings 1 to 15, the milestone 4 confirmations
still owed), `docs/milestones.md` (the M5 row: goal, scope, gate), `docs/adr/README.md` and ADR 0020 (proposed),
`docs/briefs/round-08/report-a0.md`, `designs/arm/README.md`, `test_cases/arm/{suite,baseline}.yaml` and `README.md`,
`docs/spec/traceability.md` (rows still strict-xfail stubs), `docs/gantry-team-inputs.md`.

Answer:
1. Scope: per area of the plan (the second design, STEP import, the firmware and emulated carry, the engine carry,
   docs), done, partly done or carried, with the IDs. Plan-scope rows still stubs or unproven; which block milestone 5's
   PR and which carry past it (list by ID).
2. The milestone 5 gate as `docs/milestones.md` states it ("the second design builds and tests with library and data
   files only"): does the arm meet it, read as round 8 ruling 1 and Decisions log row 57 have it (the library plus the
   generic parts the second design showed missing: `gear_pair`, `rotary_limit_switch`)? ACC-044's evidence, the nine arm
   cases, the baseline, the emulated stretch (ACC-048 on the H7, FW-070). Is any statement in the specs, READMEs or the
   milestones row stronger than the evidence (for example the arm's oracles and the stall bound, FW-070's measured and
   estimated ticks, the placeholder parts)?
3. STEP import as `mechsim[cad]` (ADR 0020): what ships, the builder reading the hull files without the extra (ruling
   9), the release refusal (10), the SHA-256 check (11), the proposed tolerances.
4. Rulings 1 to 15 of round 8: which change architecture, a contract or earlier behaviour and need the owner's explicit
   confirmation before the PR (for example 1 criterion 5's reading, 9 to 11 STEP into the build, 12 the brake override,
   13 one operator line a tick, 14 the stall judged as built, 15 m_eff with transmissions held rigid); which are
   placeholders; which are process. And the milestone 4 confirmations still owed (queue, "Owner confirmations for the
   milestone 4 gate").
5. Contracts and ADRs for the owner (W-02): every contract change of the round (the `gear_pair` and
   `rotary_limit_switch` types, the `nonzero` flag, the design schema's `position` and STEP fields, the facade's
   `import_step` and CLI, the `cad` extra and its import rule, `pins::BusImage::hold`, CTL-038's file, INV-022's
   digests, the `python-cad` and emulated jobs' changes, others you find) and the ADR edits proposed (ADR 0020; ADR
   0019's two sentences; ADR 0017's sentences from E17c and the E17 review).
6. Usage against the plan's estimate (central about 5.6M, low 4M, high 9M) from the cost log's round 8 rows, with the
   largest overruns against their brief's estimate named and their cause.

Report, under 900 words: gate verdict (pass, pass with owner confirmations, fail), the blocking items, the carry list
past milestone 5 by ID, the owner confirmation list grouped (architecture, contracts and ADRs, gantry team, process),
cost note.
