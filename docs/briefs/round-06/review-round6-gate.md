# Gate review: round 6 (milestone 4, first round)

Reviewer: Fable (general-purpose), fresh. Read-only; call cap 45. Checkout `/home/user/MechatronicsSimulator` on
`round/06-milestone-4` at the gate head `<HEAD>`. This is the round gate, not a diff review: the stage reviews of
record are in `docs/briefs/round-06/review-*.md` (briefs) and the cost log's rows (`docs/cost-log.md`, 2026-12-08
onward); the reference-validator's report (CI logs) and the Opus invariant audit are given to you in the prompt.
Read `docs/briefs/round-06/plan.md` (scope by requirement ID, the briefs table, waves, rulings 1 to 10,
assumptions), `docs/queue.md` (the current checkpoint, landings 1 to the last, round 6 rulings 1 to the last with
their planned defaults and status), `docs/milestones.md` (the M4 row), `docs/adr/README.md` and ADRs 0017, 0018,
0019 (Proposed), `test_cases/gantry/{suite,baseline}.yaml` and `README.md` (X1b's regeneration note),
`docs/spec/traceability.md` (which rows are still strict-xfail stubs), `docs/gantry-team-inputs.md`.

Answer:
1. Scope: per area of the plan's scope table, done, partly done, or carried, with the IDs. Round 6 owns the physics,
   CAD (URDF), FEA and integrity scope; the serial buses, IMU, anti-sway and emulated mode are round 7's and are not
   gaps. Which plan-scope rows remain stubs or unproven, and which of them block the round's PR versus carry to
   round 7 (list by ID).
2. Criteria 3 and 4 by feature equalisation (M4-1, assumption 4): the evidence table the coordinator gives you
   (seam, test, measured, tolerance, spec row): is each entry real (the test exists, runs in CI, asserts what the
   row says), and is the table honest about what it does not show (no Simscape or Fusion run; the matching
   tolerances owed by the team).
3. The parked work: E12b (the second-order tier's unilateral elements) waits on rulings 38 and 39; E12c (adapter)
   behind it. The plan's derived expectation said the drag result needs E12 (ruling 64's numerical loss larger than
   drag). State what round 6 ships without it (the default tier with drag; G12's settle still a strict expected
   failure, ACC-026) and whether any statement in the specs, the README or the milestones row claims more.
4. The gantry after X1: every case on the static start with its evaluation start at 2 ms; G15's rail_y target on
   the continuum with the couple's share fixed in the engine (ruling 42, E16); the hang point and the air density
   placeholders; is anything passing only through a placeholder that hides the behaviour; are the baseline's moved
   entries each attributed.
5. Rulings 1 to the last of round 6: which change earlier milestones' behaviour or the architecture (for example
   26 static start, 28 face-contact manifold, 29 and 35 tier Free joints, 32 frozen-rate contact friction, 33 the
   default tier's Free-joint update, 42 the couple's share) and so need the owner's explicit confirmation before the
   round's PR; which are placeholders the gantry team owes; which are process; which are OPEN (38, 39) and what each
   blocks.
6. Contracts and ADRs for the owner (W-02): list every contract change of the round (INV-020, INV-021, TST-049,
   TST-050, C2's `rope_payloads`, the protocol kinds, `set_weld_gains`, others you find) and the three ADRs with the
   amendment ruling 35 proposes for 0017.
7. Usage against the plan's estimate (round 6: 9M to 21M, central about 14M) from the cost log's round 6 rows, with
   the three largest overruns against their brief's estimate named.

Report, under 800 words: gate verdict (pass, pass with owner confirmations, fail), the blocking items, the round 7
carry list by ID, the owner confirmation list grouped (architecture, contracts and ADRs, gantry team, process),
cost note.
