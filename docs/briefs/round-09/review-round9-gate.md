# Gate review: round 9 (milestone 6; the milestone 6 gate)

Reviewer: Fable (general-purpose), fresh. Read-only; call cap 45. Worktree `/home/user/MechatronicsSimulator-09-coord`
on `round/09-milestone-6`; the gate head is in the prompt. This is the round and milestone gate, not a diff review: the
stage reviews of record are in `/home/user/scratch-09-{s1,h1,d1,f1,d2}-review/review.md` and summarised in `docs/queue.md`'s
current checkpoint; the validator's report and the Opus audit are given in the prompt. Read
`docs/briefs/round-09/plan.md`, `docs/queue.md` (the current checkpoint), `docs/milestones.md`, `docs/adr/README.md`, the
round 9 amendments of ADR 0017 and ADR 0020, `docs/briefs/round-09/report-r1.md`, `docs/spec/traceability.md` (rows
still strict-xfail stubs).

Answer:
1. Scope: per row of the plan's scope table, done, partly done or carried, with the IDs. Which open rows block
   milestone 6's PR and which carry past it.
2. The milestone's claim, hardening: "recordings repeat across machines, the emulated chip is data, and the seams found
   in round 8 refuse what they cannot handle". Is each part true as the specs, READMEs and ADRs state it? Look for a
   statement stronger than its evidence: INV-023 and invariant 4 on a CPU without FMA or AVX2; "the chip is data" with
   the H7 assumptions left in C++; FW-070 and FW-035 as instruction counts; FW-062's bounds.
3. CTL-015, ruled by the owner 2026-12-22 ("Yes" to `home` 10 ms later in G2 to G4 and every recorded pin equal row for
   row), superseding plan decision 4's one-tick shift; applied on landing 5 and not stage-reviewed, so review it here:
   `git diff 3291e1d 05af801` (the cases, `emulated_support.py`, the converted stub, `ctl.md`, ADR 0019's note, the
   baseline and its README note). Does the test assert the ruling as the spec states it? What does the change stop
   testing, and is that covered elsewhere (CTL-029's Renode test sends `home` in the hold)? Judge the result.
4. The libm question's two options (one fixed math library, or row 55 narrowed with a warning or refusal below the
   feature level): the cost, the risk and your recommendation, with where a check would sit.
5. Contracts and ADRs for the owner (W-02): every contract change of the round (the hull entry and unit line,
   `fixed_payloads`, the chip `emulation` block, CTL-039's refusals, `core/structure`'s binding and a chain build needing
   the extension, INV-022's and INV-023's rows, workflow changes, others you find) and the two ADR amendments.
6. Cost against the plan's estimate (central 3.6M, low 2.8M, high 6M) from the cost log's round 9 rows.
7. Tolerance cells still "not set (owed by owner)" in `docs/spec/*.md` (about 25 rows; `grep -n "owed by owner"`). The
   owner confirmed only INT-013, INT-032, INT-034 and ACC-038 (2026-12-12), and INT-013's cell was never updated. For each
   row: the proposed value, the value its test asserts (or that it is a stub), and whether they agree. One table; this is
   for the owner to settle in one batch, and no cell is changed by you.

Report, under 900 words plus the table of 7: gate verdict (pass, pass with owner confirmations, fail), the blocking items, the carry list past
milestone 6 by ID, the owner confirmation list grouped (architecture, contracts and ADRs, process), cost note.
