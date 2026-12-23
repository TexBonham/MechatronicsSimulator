# Gate review: round 10 (milestone 7, version 1 finished)

Reviewer: Fable (general-purpose), fresh. Read-only; call cap 45. Worktree `/home/user/MechatronicsSimulator-10-coord` on
`round/10-milestone-7`; the gate head is in the prompt. This is the round and milestone gate, not a diff review: the stage
reviews of record are in the `/home/user/scratch-10-*-review/` folders and summarised in `docs/queue.md`'s current
checkpoint; the validator's report and the Opus audit are given in the prompt. Read `docs/briefs/round-10/plan.md`,
`docs/briefs/round-10/gate-decisions.md`, `docs/queue.md` (the current checkpoint), `docs/milestones.md`, ADR 0021, the ADR
0003 amendment, `docs/spec/traceability.md` (rows still strict-xfail stubs).

Answer:
1. Scope: per brief of the plan, and for V5 and V6 which it did not have: done, partly done or carried, with the IDs.
   Which open rows block milestone 7's PR and which carry past it.
2. The gate as the plan states it: "no version 1 requirement without a real test, a ruling, or a named debtor". Make the
   list yourself from the test files and the specs: every remaining stub and every strict expected failure, its row, and
   which of the three it has. Then sample ten rows converted this round: does the test assert the row, or something easier?
   Look for a statement stronger than its evidence in the specs, READMEs and ADRs.
3. What a user can do now with version 1 (`docs/Mechatronic Simulator — Requirements.md`, acceptance criteria): each
   criterion met, partly, or not, with the evidence. Try two things by hand that no test does: a small new design with a
   closed loop and a motor, written from the READMEs alone, through `mechsim validate`, `run` and `suite`; and one common
   mistake in it. Is the error a user can act on?
4. `gate-decisions.md`: is each question the right one, its numbers right, its recommendation sound? Name what is missing
   and what the owner need not see. Is anything there that blocks merging to main?
5. The coordinator's inline changes no stage reviewer saw, listed in the prompt.
6. Cost against the plan's estimate (central 4.2M, low 3.2M, high 6M) from the cost log's round 10 rows; what drove it.

Report, under 1000 words plus the list of 2: gate verdict (pass, pass with owner confirmations, fail), the blocking items,
the carry list past milestone 7 by ID, corrections to the decision list, cost note. Write the full text to
`/home/user/scratch-10-gate/review.md` too.
