# Gate review: round 11 (milestone 8, bring your own machine)

Reviewer: Fable (general-purpose), fresh. Read-only; call cap 45. Worktree `/home/user/MechatronicsSimulator-10-coord` on
`round/11-milestone-8`; the gate head is in the prompt. This is the round and milestone gate, not a diff review: the stage reviews of record are
`/home/user/coord-tools/review-m8-*.md` and `review-land3.md`, summarised in `docs/queue.md`'s current checkpoint; the validator's report, the Opus audit and P1's report are
given in the prompt. Read `docs/briefs/round-11/plan.md` with its two amendments, `gate-decisions.md` beside it, `docs/queue.md` (the current checkpoint),
`designs/GUIDE.md`, `docs/milestones.md`.

Answer:
1. Scope: per brief of the plan and its amendments (S1, V1, U1, U2, R1, F1, C1, E1, P1 and P1's fix brief): done, partly done or carried, with the IDs. What blocks milestone 8's PR,
   what carries past it.
2. The gate as the plan states it: "a fresh agent, given only the guide and the command line, builds a motorised machine outside the repository with a motor part of its own, runs it and
   scores it, with no shipped file edited". Judge from P1's report and files whether that was shown, whether P1 kept to its limits, and whether P1's fix brief closed what it found.
   ACC-055's test: does it hold that proof, or something easier?
3. By hand, once, what P1 did not do: a machine of another kind (a turning joint with a gear, a part type of your own in a file of your own, firmware of your own) in a folder of
   your own, from the guide alone, through `validate`, `run`, `suite`; then three mistakes of kinds P1 did not make. Is each told in words a user can act on?
4. The round's promises held against each other: `validate` says of a design what every run says (DES-058); one catalog everywhere (DES-060); an archive holds what ran (REC-030); a type
   is known by what it declares (LIB-008); a recorded reaction is the force the step applied, for ropes (ENG-047). Sample ten of the round's tests: does each assert its row?
   Look for a statement stronger than its evidence in the specs, the READMEs and the guide.
5. `gate-decisions.md`: is each question the right one, its numbers right, its recommendation sound? Name what is missing, what the owner need not see, and
   whether anything there blocks merging to main.
6. The coordinator's inline changes no stage reviewer saw, listed in the prompt.
7. Cost against the plan's estimate with its amendments (central 4.7M, and E1's 0.45M) from the cost log's round 11 rows; what drove it. A resumed run's row is its whole transcript.

Report, under 1000 words: gate verdict (pass, pass with owner confirmations, fail), the blocking items, the carry list past milestone 8 by ID, corrections to the decision list, cost
note. Write the full text to `/home/user/coord-tools/review-round11-gate.md` too. Scratch `/home/user/scratch-11-gate-review/`, removed at the end by its name.
