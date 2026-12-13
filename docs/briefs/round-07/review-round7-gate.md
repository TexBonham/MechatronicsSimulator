# Gate review: round 7 (milestone 4, second round; the milestone 4 gate)

Reviewer: Fable (general-purpose), fresh. Read-only; call cap 45. Checkout `/home/user/MechatronicsSimulator` on
`round/07-milestone-4` at the gate head `ab1a629`. This is the round and milestone gate, not a diff review: the stage
reviews of record are in `docs/briefs/round-07/review-*.md` and the cost log's rows (`docs/cost-log.md`, 2026-12-10
onward); the reference-validator's report and the Opus invariant audit are given to you in the prompt. Read
`docs/briefs/round-06/plan.md` (scope by requirement ID for both rounds, the briefs table, waves, assumptions, the cost
table), `docs/queue.md` (the current checkpoint, round 7 landings, round 7 rulings 1 to 33 with their planned defaults and
status, the owner answers of 2026-12-12), `docs/milestones.md` (the M4 row: goal, test cases, scope, gate), the round 6
gate report in `docs/queue.md`, `docs/adr/README.md` and ADRs 0016 to 0019, `test_cases/gantry/{suite,baseline}.yaml` and
`README.md` (the regeneration notes of K3b, K3c, R2d, K4 to K4c and landing 8), `docs/spec/traceability.md` (which rows
are still strict-xfail stubs), `docs/gantry-team-inputs.md`.

Answer:
1. Scope: per area of the plan's round 7 scope (serial buses and the chip vocabulary, the IMU and the anti-sway policy,
   emulated mode on the H7, the second-order tier's remaining briefs E12b, E12b2, E12c), done, partly done or carried,
   with the IDs. Which plan-scope rows remain stubs or unproven, and which block milestone 4's PR versus carry to
   milestone 5 (list by ID).
2. The milestone 4 gate as `docs/milestones.md` states it, across both rounds: criteria 3 and 4 by the seams and the
   analytical checks (round 6's evidence stands unless round 7 moved it); the H7 tick budget (K4d: worst ticks per case
   against T/10 = 6400 cycles, printed by CTL-015); G12 with air drag and the anti-sway policy
   (what G12's criteria and ACC-026 show now, and what K4c's acceptance tests assert); emulated mode (CTL-015's table, G1
   to G4 in both modes, the cross-mode tolerance still the owner's; CTL-022). Is any statement in the specs, the README or
   the milestones row stronger than the evidence?
3. The tier: E12c made it selectable; only ACC-037 and the drag references run on it, G12 is refused (a carried joint on a
   moving parent). State what milestone 4 ships on the tier and what it does not.
4. Rulings 1 to 33 of round 7: which change earlier milestones' behaviour, the architecture or a contract (for example 4
   header 3.0's blocks, 12 the gantry on the H7, 17 the tier's rule changes, 19 and 26 the client's two local patches, 20
   the canonical digest, 21 ropes on the tier, 28 the notch tied to the payload, 31 where the tier is recorded, 32 the H7 kept at 64 MHz with the tick held under T/10, 33 the H7 chip data in `core_wiring.py`) and so need
   the owner's explicit confirmation before the PR; which are placeholders the gantry team owes; which are process.
5. Contracts and ADRs for the owner (W-02): every contract change of the round (board interface 3.0, the run
   configuration's `controller.renode` and `physics.*` fields, the archive's root attributes, the canonical digest's
   fields, `ControllerRuntime` and the Renode runtime's header, INV-020's emulated job, others you find) and the ADR edits
   proposed (0017's wording and amendments; 0019's decisions 2, 5, 6, 7 and the deviations the reviews list).
6. Usage against the plan's round 7 estimate (5M to 10M, central about 7M) from the cost log's round 7 rows, with the
   three largest overruns against their brief's estimate named and their cause.

Report, under 900 words: gate verdict (pass, pass with owner confirmations, fail), the blocking items, the milestone 5
carry list by ID, the owner confirmation list grouped (architecture, contracts and ADRs, gantry team, process), cost note.
