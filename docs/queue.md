# Dispatch queue

State for the coordinating session. A new session reads this, then `docs/rulings/`, then the two source docs.

## Current checkpoint

Round 12 (milestone 9, "what is recorded is what acted, and what is said can be acted on") STARTED 2026-12-24. PR #13 merged as ba37b9e after every job of d2ce633 passed ("Merge PR 13 when green");
`round/12-milestone-9` cut from it. The plan (`docs/briefs/round-12/plan.md`) signed off the same day with decisions 1 to 6 at their defaults ("yes"): start E2, V2 and R2 once PR #13 is merged.

- Wave 1: E2 (`m9-e2.md`, `wip/12-e2`, worktree `10-b1`), V2 (`m9-v2.md`, `wip/12-v2`, `10-land`), R2 (`m9-r2.md`, `wip/12-r2`, `09-h1`). "Before" for E2: `10-v1` at the round's base.
- R2 written (f77f273, 391K): G7 and G9 have two impact events each (the catch, and a second pull 38 ms later), no flag. Review (Fable): accept with fixes; G12 IS flagged (its E-stop, `rail_x_mount` 155.9 of 150 MPa at the placeholder factor 2, margin 0.96), which
  the writer's report denied; no status moves. Kept, named to the gantry team, the owner told 2026-12-24. Audit: four texts. Fix round 48f3c61: the first table's G12 to G14 had never been read (the writer's own word); 19 runs on the final code now. A fresh narrow re-check (Fable, 171K) ran G7, G12, G13 and G14 itself: accept; its two sentences on `wip/12-land1` (`09-h1`), CI of 48f3c61 all green; T2 with it, eleven jobs green; landed 2026-12-25 (cdaa97a, landing 1). E2 and V2 make landing 2, with both baselines. It saw the recorded force dip in the step the lift lands on its end stop (G12, 22.524 s: -9.4 N between 42.6 and 50.6): given to E2's writer, else E3.
- E3 (`m9-e3.md`, `wip/12-e3`, `09-s1`): part 1 done (77a184c, 346K): a rope snaps on the force its step applied. Part 2 traced and not built: the coordinator's guess holds (the arc; 30 of 30 failing steps have one set by the linear stretch), its rule leaves 29 of 400 random rigs of 224; the transverse term that flips with the set breaks the proof. Part 2 again with that term held (`m9-e3b.md`, within decision 5 (A): no step that settles today moves). Part 2 built (cdd5187): 224 of 400 random rigs stopped before, none now; one set exists and only one (without a damper), at least one with it; no shipped case reaches the new rules, all bit for bit. Review: part 1 accepted; part 2 not to land as it is: two of its random rigs that ended in an error now pass with 1e10 and 4e6 J from nothing at 1 ms (an old fault of the rope's step; the set's error had stopped them by accident). Fix round 23b3997 (`m9-e3-fix.md`): energy from nothing weighed per rope and step (`rope_energy_limit` 0.1), a run in which a set came back ends naming the rope, the others get a line. Re-check: a light rope on a heavy body still gained more than its own energy. Second fix round 7229132 (`m9-e3-fix2.md`): the share is of the rope's own motion and stretch; 143 of 360 random ropes end at 1 ms, one at 0.1 ms, no shipped case within a factor 1500.
- T2 written (2ba7499 on R2's head, 320K): the turntable native and emulated, 18 of 24 types through their reference tests on a user's copy. Review: accept with fixes (a homing step of 5 for 4 passes; the largest torque read back from the run). Audit: ACC-055 lacks the case's own bounds. Fix round 74ca46c: every tick's pulses held to the firmware's constants. Re-checked by the coordinator (tests only): three seeds of its own, all noticed. Accepted; it lands with wave 1. `RENODE_MARKED` is done in it. At its landing: two rows for `tests/CLAUDE.md`. For the owner: a welded payload of exactly the limit
  at rest reads a few 1e-10 above it and can fail its criterion; `safety_factor` takes statistics that mean nothing on one number.
- V2 written (36b624c, 499K): the run asks `design_problems` before it wires. Audit: no invariant broken, a corner where run and `validate` differ. Review (Fable, 233K): accept with fixes, 440 edited designs, none that ran is refused; the property test had become blind to that error.
  CI on it: nine of ten green, the long job red on one phrase in a comment ("two joints"). Fix round done (5dead81, f76999a): the property test judges by the run without the check, an open supply is tried with every source. Fresh narrow re-check: 394 edits by the oracle, none that runs is refused; accept with fixes. Second fix round 3f8b468 (`m9-v2-fix2.md`): the shared line taken out (the coordinator's own item, it told a sound design as refused), the rails in the property test. Re-checked by the coordinator with its own cases and seed (100 draws, no disagreement). Accepted.
- **Landing 2** (`wip/12-land2`, `09-h1`, 29de6d3): E2 and V2, the gantry's baseline regenerated (99 entries, one value of G15 in its last digit, no status; the arm unmoved, left). Unit tier 6664 passed, eleven jobs green; landed 2026-12-25 (6099db3).
- V3 written (`wip/12-v3`, `10-land`, 5abb334): twelve kinds of likely mistake warned of (DES-061), a baseline keeps a `pass` or `fail`; the only warnings on shipped files are the gantry's three upper switches, exactly at their joints' limits (gate list). Review: accept with fixes (a zone switch, an inverted switch and four-pin coils in an equal order were warned of). Fix round done (9f6a7f3). D1 written (`wip/12-d1`, 262897c): the archive holds `integrity.yaml`, overrides, STEP and hulls; `design_files_hash`; review: accept with fixes (repeated from the archive alone byte for byte; 104 edits during a run); fix round done (09a6446, f5a044b; CI's real-time step had failed on a stand-in archiver); audit: lands only with V3's fix round. One narrow re-check of both together (`recheck-v3-d1.md`) on **landing 3** (`wip/12-land3`, `09-h1`), with a rule of the coordinator's on it (no start line for a flag or a zone switch): both accepted, 60 edits of a design's files through a suite and no stored result lost; its small points mended there. Both baselines regenerated there (99 and 57 entries gain `design_files_hash`, nothing else moved). Eleven jobs green; landed 2026-12-25.
- L2 (`m9-l2.md`): the report's approximation lines in plain words, the detail in the archive (e5f48a8; G1 from 38 lines to 23; the table for the owner: `m9-l2-lines.md`). Review: accept with fixes ("nothing to do" was false on the turntable: the stepper's pull is renewed once per physics step, gate item 14). Fix round 7ad28c1.
- **Landing 4** (`wip/12-land4`, `10-land`, c068863): E3 and L2 joined by the coordinator, one line a rope. Check (Fable, 243K): no run of before moved by a bit; its fixes in. Eleven jobs green; landed 2026-12-25 (d8fe8a4).
- The reader trial (`m9-p-result.md`, four readers): the first built a jib arm from the guide alone, nothing in the repository touched, hand numbers within 2 %, but its report's advice ended the run. P1 (`m9-p1.md`, fa04505) and P2 (`m9-p2.md`, 05ca7f9, f0d4609), each reviewed (Fable: accept with fixes) and audited; the second reader found lines that were not true: P3 (`m9-p3.md`, d261967).
- The third reader and the re-check of P3 met a count "sure to run" that was refused: **the engine's check of a load on a flexible body (ENG-052) had been round-off**, its eigenvalues taken in mixed units. Corrected inline (M9-P4, 7dff401, e2e3c46), held to 60 digits; every refusal the readers met was false, no recording moves. The coordinator had taken the refusal for the machine's and spent two briefs around it. The fourth reader: every kind of line understood or half, 19 of 22 lines followed came true; what is left false is two verdicts of a flexible body after a blow (gate item 22: it does not swing with its load).
- **Landing 5** (`wip/12-land5`, `10-b1`, 0c59357): P1 to P4 and `run`/`suite` refusing another design's case. Reviews of record `/home/user/coord-tools/review-m9-{p1,p2,land5,p3,p4}.md`; audits without a blocker. Eleven jobs green on 0c59357. **The gate review FAILED it on one item**, the reader's proof (plan decision 6): on a carriage on a lead screw the advised `substeps` led to steps lost that are not real. Closed by P5 (`m9-p5.md`, 0e75c22, inline): the motor's line first, at a physics step of 0.2 ms, no number of `substeps` before it; and an older fault, the pulses of a tick all in the first finer step. The re-check (`review-m9-p5.md`) and its second pass: blocker closed, and a false pass of an undamped belt with little to spare closed too; 15 machines followed to the end. Audit: the step asked for did not fit every tick, fixed. Landing 5 is now 6ae71f7: eleven jobs green, landed 2026-12-25 (3de6c14). Left from the re-check: name the larger count at once (saves a run), the engine's error texts still say "more substeps" beside a motor, at 1 kHz with a step of 0.5 ms the line names 0.125 ms where 0.2 ms would do.
- **Gate: PASS with owner confirmations** (2026-12-25, `review-round12-gate-confirm.md`, a fresh Fable, three sleds of its own at 2 kHz). Reference tier read from CI of 6ae71f7: no miss, no failure; INV-022 cannot skip in the Linux and Windows python jobs. The one thing to mend, the guide's leave to stop early with torque to spare, is **landing 6** (`wip/12-land6`, `10-b1`; guide, SIG-033, section numbers). Landed 2026-12-26 (3edbb86), eleven jobs green. List for the owner: `gate-decisions.md`, 26 items, ruled 2026-12-26 (below).
- "Defaults, close and PR" (owner, 2026-12-26): the rulings recorded, the close (15944aa, ten jobs green) merged, PR #14 to main open. The merge to main is the owner's word, a merge commit.
  Next: the plan of round 13 (milestone 10) from the rulings below and `docs/milestones.md`, "After milestone 9"; no agent before its sign-off.
- E2 written (b0bbdfe, 876df18, 476K): weld, contact and drag recorded as the step applied them; no status, flag or bound moved, G1's digest unmoved. Review: accept with fixes, the forces right by its own derivation and oracle (drag not in it). Audit: ENG-030's row untrue. CI on it: the three known tests red, no fourth reader of the old timing. Fix round done (4e0c188, 5c159d1), a fresh narrow re-check: accept (drag by its own oracle to 7e-15 N); merged on `wip/12-land2` (`09-h1`), ENG-013's list of readers completed there; three tests outside its files at values the reviewer derived (`test_integrity_tier2.cpp`, `test_integrity_break_run.py`, `test_rated_load.py`); a
  breakable fastening lets go one step earlier. G12's dip at the lift's landing is the model's (the rails' recoil); the landing step's force is a hard stop's, about 0.4 kg x 38 mm/s over the step, 151 N at 0.1 ms: four readers, in the gate list.
- A fix round runs the `long_run` tests of what it touches (round 11's gate was red for want of them). Narrow re-checks: a fresh Fable with the first review's text.

### Owner answers, milestone 9 gate (2026-12-26)

"Defaults, close and PR": every recommendation of `docs/briefs/round-12/gate-decisions.md` taken, every item to confirm confirmed.

| # | Ruling | Where it is applied |
|---|---|---|
| 14, 15 | A motor's drive is renewed within the time step; the 0.2 ms line and the pulses spread over the tick stand until then. The static start's tolerance is never below one rounding of the position times its stiffness | Next milestone, first piece |
| 22 | A flexible body swings with a load that stays at one place of it; a load that slides along it stays as now | Next milestone, after 14 |
| 17 | A flexible body's section is weighed once, in the builder; the gantry's recordings, its baseline's values and G15's target move once | Next milestone, after 22 |
| 13 | A rope that turns too far in a step: the line alone; the force along the end's direction | The line stands; the force with 14 |
| 23 | A criterion on a rope's pull that the report calls wrong is an error | Next milestone |
| 7 | A joint on its hard end stop: left, and said in the spec | Stands |
| 8, 20 | The integrity table's `snap` reads the applied force; a rope that snaps has its line; a static start on a rope loaded past its breaking pull is one error that names the rope, its pull and what it holds | Next milestone |
| 16 | The arm's gears state a damping ratio and A6 runs at 7 `substeps`, its limit left at 1 cm | Next milestone |
| 4, 9, 24, 25 | One small brief: a run says the memory it needs and is refused above a limit; the `note:` lines in plain words; the lines the report lacks; `validate` tells a payload hung from another body | Next milestone |
| 11, 12 | A baseline entry is replaced by `error` when that is what the run gave; a switch pressed over 0.9 of the travel is warned of | Stand |
| 18 | A real driver of 3 A or more in the catalogue; the arm's design uses it, the gantry's is the gantry team's | Next milestone |
| 26 | The time step may be given as a part of the tick, so that a tick of 3 kHz can run | Next milestone |
| 2, 5, 6 | Confirmed as built: 1e-8 relative on a rated load's limit, a fastening that lets go on the applied force, the round's contracts; with them ADR 0016's amendment of 2026-12-25 | Done |

For the gantry team: items 1, 10 and the gantry's half of 18. The marks "proposed, brief M9-..." carry the owner's date from the close. A tolerance is a current value, changeable by a reviewed spec edit.
Items 15, 16, 17, 22 and 23 move stored values or can change a status: each brief lists what moved, and a status that changes beyond these comes back to the owner.

### Round 11, as it closed


Round 11 (milestone 8, "bring your own machine") STARTED 2026-12-23. The owner approved the merge of PR #12 and the plan
(`docs/briefs/round-11/plan.md`) with decisions 1 to 5 at their defaults ("Merge PR 12, start round"). PR #12 merged as
16cb607 after every job of 3702f13 passed; `round/11-milestone-8` cut from it with the briefs. The writers' base, 3d9aacd,
holds the same tree as that main plus the briefs.

- S1 (inline, `wip/11-s1`, b13d31b): the input files' texts out of INV-022's digest. Four new stored values; the arithmetic
  is the same, the old values held on the build the new were read from. Windows P1 read from CI on b5948aa.
- V1 (`m8-v1.md`, `wip/11-v1`, 09a3bc0; 286K, 82 calls): DES-058 new, FAC-010's `--design`, TST-027, the guide. Audit
  (Sonnet, 100K): invariants held, two findings reproduced by the coordinator: an open shaft joint on a gear makes `validate`
  refuse its motor; a target firmware build failing inside the run does not stop `--write-baseline`. Review (Fable, 231K, 29
  calls; 62 designs of its own): accept with fixes, the first a design that runs refused (an application added by a function
  named `mechsim_fw_...`). Fix round (`m8-v1-fix.md`) done at 8f92ea0. For the owner at the gate: a baseline entry `pass` or `fail` replaced by `not_run`
  when a case no longer fits its edited design (proposed: never); the rules `preflight.py` restates moved into a module the
  run shares (proposed: its own small brief).
- U1 (`m8-u1.md`, `wip/11-u1`, e7279dd; 252K, 86 calls): a parts-only catalog file, the run's catalog everywhere, built-ins by
  declaration with one table of what each reads (`BUILT_INS`); 14 of 24 types run under a user's name, the other 10 are U2's.
  Its five `test_joint_backlash.py` failures came from the worktree's stale extension (built 06:38, engine d83d933 08:35;
  the coordinator's miss), 22 passed on a current one. Audit (Sonnet, 96K): invariants held; a stale row in
  `sig.md`, and `validate` passes files of one folder that do not load together (reproduced). Review (Fable, 218K,
  35 calls): accept with fixes, no silent wrong result found; the guard test misses the table form the code uses. Fix
  round (`m8-u1-fix.md`) done at 9a3f673. For the owner at the gate: `types` left out of a parts-only file; a copy of a shipped
  catalog file no longer validates (its names are taken).
- Landing 1 MERGED 2026-12-24 (`wip/11-land1`, 11a3c0c, every job of the four workflows green: S1, V1 and U1 together; `review-land1.md`). The coordinator's own changes: `validate`,
  the run id and the seed and mode check read the run's catalog, so a case whose design names a user's part validates as it
  runs; the guard against a type's name learnt V1's `built_in(name)`. U1's re-check (Fable): closed, a user's part in each of the 12
  categories validated and ran alike. V1's: two items open, fixed there: a firmware tree that builds was refused when a
  path was changed by anything but `set`; a design whose state codes the firmware does not fit lost its baseline. Checked again:
  both closed, and two in the fix itself, a malformed `CMakePresets.json` a traceback and a file CMake reads by a preset, fixed
  at 6a13871 with the reviewer's cases as tests; that last commit is read by F1's stage review. The baseline rule goes by message
  text still: the wider rule is the owner's (above). `PORTS` beside `BUILT_INS` goes to U2.

- Wave 2, 2026-12-24: all three written, audited (Sonnet) and reviewed (Fable: each accept with fixes, no silent wrong result in what they
  add); each writer is on its one fix round. F1 (`wip/11-f1`, 6e3f35f; 225K, 84 calls; `m8-f1-fix.md`: the CMake reader of `preflight.py`
  goes, two tests that rest on gcc's words fail on Windows), U2 (`wip/11-u2`, a52e72f; 205K, 85 calls; `m8-u2-fix.md`: a self-locking belt is
  refused), R1 (`wip/11-r1`, 7ad834b; 250K, 79 calls; `m8-r1-fix.md`). Then landing 2 (`wip/11-land2`): the three together, four workflows.
  Fix rounds: U2 8d2d836, F1 16861e5 (its contract rows written by the coordinator on the landing), R1 4d1b8ee with one item more (the
  weld's settle time at the run's own step; at 25 / w a payload of exactly the capacity was flagged). done at a1d563f (`physics/steps` counts
  ticks, so finer substeps leave out 12.6 ms too: safe side, in the row). `wip/11-land2` in `10-b1`, b9799bb: all three merged, four
  workflows running; narrow re-checks by the same reviewers: all three accepted (F1's with a byte order mark that hid a stale
  header, fixed there). For landing 3: LIB-008's clause on `plugin.cpp` gets its own mark "proposed".
- The engine, found by R1's review: a joint's recorded reaction takes a rope's force at the step's start, so a rope that catches records a
  push for one tick (G7: 129.5 N where the payload pulls nothing; the true peak 72.6 N, 8.51 kg). Traced and tried; added
  by the owner 2026-12-24 ("Add engine fix") as amendment 2 of the plan (brief E1, `m8-e1.md`, ropes only, 0.45M), beside C1 after
  landing 2; approved ("yes, start the engine fix after the merge"): dispatch it with C1 when
  landing 2 has merged. The trial changed no criterion's status in G5, G6, G7, G9, G12, G15, G16 (table in `m8-e1.md`).
- Landing 2 merged 2026-12-24 as a9d4b6c (b9799bb, eleven jobs green on four workflows). Wave 3 dispatched on the owner's words of the day:
  E1 (`wip/11-e1`, worktree `10-land`) and C1 (`wip/11-c1`, worktree `10-b1`). "Keep going until the gate, then report" (owner,
  2026-12-24): P1 (`m8-p1.md`), its fix brief and the gate follow without a stop, unless something blocks or changes what is built.
- C1 (`wip/11-c1`, 59d1daa; 263K, 83 calls): DES-060 `catalog`, REC-030, one place that resolves a design's catalog. Audit (Sonnet, 114K): no major finding. Review
  (Fable, 246K): accept with fixes, no silent wrong catalog. Fix round 2a9b1fc (`m8-c1-fix.md`): a run loads its own copy of its firmware, since both runtimes
  read their file again at every reset. Re-check: accept; its two low faults fixed on `wip/11-land3` (`10-b1`), which waits for E1.
- E1 (`wip/11-e1`, ebfb417; 131K, 88 calls): the rope force in recorded reactions, no status changed in G5, G6, G7, G9, G12, G15, G16. Audit (Sonnet, 79K): three texts.
  Review (Fable, 242K): accept with fixes, own oracle to round-off; beside it a rope that snaps on a tension no step applied (older, for the gate) and
  G7's and G9's impact rows gone with the false peak. Fix round running (`m8-e1-fix.md`). The gantry's baseline regenerated whole on
  `wip/11-land3` (`10-b1`): six values of G15, no status.
  Fix round fd3a96e (299K, whole transcript): eight tests more, no arithmetic changed, the extra pass under 1 % of a step. Beside it a second older defect: a rope on a
  turning body can end a run with "taut set did not settle" (for the gate, 10).
- Landing 3 (`wip/11-land3`, af3a92b: C1, E1, the baseline, contract rows): four workflows and a narrow Fable review (`review-land3.md`) running. 054d759 failed two tests
  of the `python` jobs: the baseline joined by hand was not wrapped as its writer wraps it (the coordinator's; written by the writer now, same content).
  Review (Fable, 197K): accept; its four low items on `wip/11-land4` (`10-b1`).
- P1 (243K, 27 calls; `m8-p1-report.md`): THE PROOF HOLDS. A belt-driven lift with its own motor, belt, gripper and firmware, from the guide alone, no shipped file touched; ten
  stops, three of six mistakes told. Its fix brief in two halves side by side: P2 (`m8-p2.md`, messages and checks, `wip/11-p2`, `10-land`), P3 (`m8-p3.md`, the guide and ACC-055, `wip/11-p3`,
  `09-h1`). Then one review and one audit of both, landing 4, the gate (`gate-*.md`, `review-round11-gate.md`).
- Landing 3 MERGED 2026-12-24 (af3a92b, every job of the four workflows green).
- P2 (415a213; 367K) and P3 (9c65b16; 349K) written and joined on `wip/11-land4` (`10-b1`, 36dcf77; four workflows running). Audit (Sonnet, 104K): no major finding. Review (Fable, 224K): accept
  with fixes, three medium; fix round 3ddc40c (`m8-p2-fix.md`), re-checked: accept. Landing 4 = `wip/11-land4`, fbc3eee, four workflows running. Beside them the gate has begun on that
  head: Opus audit (`gate-invariant-audit.md`), then the Fable gate review (`review-round11-gate.md`), the reference tier from CI's logs (`gate-reference-validator.md`).
- The gate so far. Audit (Opus, 332K): no blocker, F1 (`validate` on emulated cases), F2 (the case file archived as it read after the run) and six texts. fbc3eee is RED: `python-long`, `test_acc_036` counted
  runs from the resolved case, which 3ddc40c empties of sweeps (the product right, the test not; the fix round ran no long tier). Review (Fable, 212K, `/home/user/coord-tools/review-round11-gate.md`):
  pass with owner confirmations once both are done. All repaired on `wip/11-land5` (`10-land`; re-checked by the gate reviewer: accept with one guard, added in its last commit; four workflows running). It holds landing 4: merge it, not
  fbc3eee. Then the validator on its logs, the Haiku close sweep, `gate-decisions.md` (reworked) to the owner.
- Landing 5 = `wip/11-land5`, 4333123 (landing 4 and the gate's repairs), every job of the four workflows green, MERGED 2026-12-24. Reference tier (Sonnet, 92K): no miss.
- MILESTONE 8 GATE 2026-12-24: pass with owner confirmations. For the owner: `docs/briefs/round-11/gate-decisions.md`, eight decisions with recommendations, contracts, tolerances. The close is a candidate on
  `wip/11-close` (tables, front page, Decisions row 60, contracts swept, cost log archived): merged, and the PR opened, only on the owner's word.
- "Defaults, close and PR" (owner, 2026-12-24): close merged, PR #13 to main open, the rulings in the specs (landing 6, e1e1ee9, every job green). The merge to main is the owner's word, a merge commit.
  Next: the plan of round 12 (milestone 9) from the eight rulings below and `docs/milestones.md`, "After milestone 8"; no agent before its sign-off.
- For the gate: `validate` passes a wrong rope beside an open value that every run refuses (U2's review, N2).
- For the gate: on the opt-in second-order tier at one step a tick a released payload of exactly the capacity still reads 1.0e-5 high and is
  flagged (INT-039's row states it).

Two pieces the plan missed, without which the goal's "no shipped file edited" cannot hold; the owner 2026-12-23: "Add both
pieces". Written up as amendment 1 of the plan (briefs F1 and C1, 1.3M, central 4.7M) and approved ("Start both in
turn"): F1 after V1 lands, C1 after U1, U2 and F1. Wave 2 runs from the merge of landing 1: F1 (`m8-f1.md`, `wip/11-f1`), U2 (`m8-u2.md`, `wip/11-u2`), R1
(`m8-r1.md`, `wip/11-r1`), started on the owner's word "merge when green, then start the next three pieces"; C1's brief
waits for what F1 leaves it. (1) `firmware.path` is relative to the repository and an application needs a line in
`firmware/CMakeLists.txt`; (2) no command takes a user's catalog folder and the archive does not record one. Both go in the design's
own folder, named by optional fields of the design file.

Round 10 CLOSED at the milestone 7 gate 2026-12-23: pass with owner confirmations, report below, "Milestone 7 gate report".
The close (55157b9, green on the cpp, python and firmware workflows) approved by the owner 2026-12-23 ("Defaults, close and
PR") and merged into `round/10-milestone-7` as 98d53c4; PR #12 of the round branch to main opened on the same word. Every
decision of `docs/briefs/round-10/gate-decisions.md` is ruled at its recommendation (record under "Owner answers,
milestone 7 gate (2026-12-23)"), applied on landing 7 (`wip/10-land7`, 6ae4215, four workflows green, reviewed) and merged.
Merged to main as 16cb607 (PR #12) on the owner's word, 2026-12-23.

Round 9 CLOSED at the milestone 6 gate 2026-12-22 (gate review at b953968, its fixes at 8614787: pass with owner
confirmations; report below, "Milestone 6 gate report"). The close (`wip/09-close`, 0f8b67a, green on the cpp, python and
firmware workflows; the emulated one does not run on that branch) approved by the owner 2026-12-23 ("Merge close and PR")
and merged into `round/09-milestone-6` as c4d8b6e; the PR of the round branch to main opened on the same word. The
owner confirmed the five items of the gate at their defaults 2026-12-23 ("Accept defaults, but make sure tolerances are
changeable if needed"; record under "Owner answers (2026-12-23)"), applied on landing 7 (`wip/09-land7`).

Round 9 (milestone 6) STARTED 2026-12-22. The owner answered the milestone 5 report and the round 9 plan on
2026-12-22 ("go with default for all, then continue"): every confirmation owed at the milestone 5 and milestone 4
gates confirmed at its planned default (round 8 rulings 1 to 17, round 7's rulings, the contracts, ADR 0020 accepted,
ADR 0017's round 7 and round 8 amendments and ADR 0019's round 7 amendment accepted, Decisions log rows 56 and 57
confirmed); the round 9 plan (`docs/briefs/round-09/plan.md`) signed off with decisions 1 to 5 at their defaults
(hardening; the calibration's linear algebra moved to C++; no second chip; CTL-015's tolerance: pin outputs equal
under a one-tick shift; m_eff with transmissions held rigid). `round/09-milestone-6` cut from main at 7bf7930 with
round 8's bookkeeping merged (323f07f). Wave 1 dispatched 2026-12-22 from e790e8d, three writers at once in their
own worktrees: D1 (`m6-d1.md`, `wip/09-d1`), H1 (`m6-h1.md`, `wip/09-h1`), S1 (`m6-s1.md`, `wip/09-s1`).
S1 done (247K, 110 calls, past its cap of 80; 9fdb791): hulls `{file, sha256}` with a required `# mechsim hull,
unit: m` header (the hash covers the file bytes), TST-052 a fixed payload's mass change (optional native key
`fixed_payloads`), the cad job's `-rP` step (INV-020); debug-sanitize not run. Audit (Sonnet, 46K): no
finding. Review (Fable, 181K, 26 calls): accept with fixes; F1 TST-052's step is one row after the fault's tick and
the test skips that row, F2 the moving carrier's rule and inertia untested, F3 ADR 0020 contradicted (amendment written,
proposed, for the owner at the gate), F4 one cad step (`-rsP`). Fix round on resume. Carried: build-time values that
count a fixed payload (a brake's `inverse_inertia`, `core_wiring.py:443`; BLD-041's report line) stay at m_1 after a
mass change, so the arm's brake would hold an overload step with a short inertia; the 32-hull half of DES-020 not
rechecked at build.
H1 done (203K, 66 calls; b962a13): the H7's facts in `chip.yaml`'s optional `emulation` block (DES-052), CTL-039 the
binding refused off its channel's pin (`emulated_refusals`), G1 and A3 digests unchanged native and emulated. Review
(Fable, `review-m6-h1.md`) running; audit (Sonnet, 40K): one minor, a stale contract row; four contract and README
files stale, for its fix round. S1's fix round done (22K, 14 calls; 79b17e6; the coordinator checked the diff). Landing 1:
S1 on `wip/09-land1` (37c3f89), CI running.
H1 review (Fable, 24 calls): accept with fixes; the pin table checked by hand against `board.c`, right in every row;
every runtime config field for G1 and A3 equal to the base. F1 a frame device on other pins still runs as if on PE2 and
PE3, F2 a counter outside every encoder timer reads zero with no error, F3 no test ties the pin table to `board.c`, F5
schema gaps. Fix round on resume. Carried from F4 (needed before a chip unlike the H7): the 16-bit encoder limits and
mid-scale start as constants (`renode_controller_runtime.cpp:59-64`), an error text and header comments naming the H7
preset and settings, the HX711 protocol, one I2C bus and one frame channel, exactly three build settings.
H1's fix round done (53K, 7 calls; 86a1035): `bus` and `frame_pins` in the block, a frame device, bus or counter off
the chip's lines refused, the pin table read from `board.c` by a test with 19 single edits each caught. Narrow re-check
(Fable, resumed, 24K): accept; low, left: the `board.c` tie reads the init code, not the per-tick loops' bounds. Landing
2: H1 stacked on landing 1, `wip/09-land2` (a70fa7f), CI running. Wave 2 dispatched from a70fa7f: F1 (`m6-f1.md`,
`wip/09-f1`) and R1 (`m6-r1.md`, `wip/09-r1`); CTL-015's and CTL-022's log lines moved from R1 to F1 (same file).
Landing 1's CI: emulated and firmware green, python red on Windows only (25 hull tests: fixtures written in text mode,
CRLF there, refused by the literal header; the product writes LF). Fixed in the fixtures on landing 2, which now carries
both S1 and H1 into the round branch; landing 1 is not merged on its own.
D1 done (285K, 88 calls; 8e03404, 6963873): the lumped chain's four solves were the only CPU-dependent paths on G1; they
run in `core/structure` (new binding), INV-023 new (one digest under every OpenBLAS kernel and numpy feature set, four on
the old code), the CI pin dropped, G1's Linux digest now 3443ae46...f7f4. Open: debug-sanitize (CI), the Windows digest,
and glibc's own FMA variants, which still move A3's digest on a CPU without FMA or AVX2 (for the owner: Decisions row
55). Audit (Sonnet, 47K): no invariant finding, the root suite row stale. Review (Fable, `review-m6-d1.md`) running.
Landing 3: D1 on landing 2, `wip/09-land3` (fa240cc), with the root row, the layout line and ADR 0017's round 9
amendment (proposed, for the owner); pushed before the review for the sanitizer build and the Windows digest, merged
only after both the review and CI.
D1 review (Fable, 36 calls): accept with fixes; the solver right (first frequency within 6e-15 of an exact check, the
old code up to 1e-9 off at 100 segments), the old code failing INV-023's test as claimed. F1 `mechsim validate` on a
gantry case crashes without the extension (a regression), F2 the weld gains' 3 x 3 products and the tier's `eigvals`
are kernel-dependent too, F3 the libm sentence incomplete, F4 the test does not prove a kernel applied, F5 and F6 low.
Fix round on resume. For the owner at the gate, libm: every case is exposed on a CPU without FMA or AVX2 (`sin`, `cos`,
`atan2`, `exp`, `log`, `pow` and others differ in the last bit). Options: (A) one fixed math library linked into the
core, the Python build's calls routed through it, digests move once; (B) row 55 narrowed to "one platform, build and
x86-64 feature level", a run warning or refusing below it (planned default: B). The Windows digest is stored only
after it repeats on two runner CPU types.
R1 done (114K, 27 calls; eb42400, `report-r1.md`): g++ and clang print the same values in all 870 C++ tests, both
presets; what differs is seeds, timings, source line numbers and one residual (9.9e-13 against 9.86e-13 rad/s, bound
1e-9). m_eff's closed forms printed by name (PHY-039). The coordinator recompared the logs and checked the diff is
prints only; no separate review.
D1's fix round done (60K, 34 calls; c24bf7a): validate on G1 without the core now ends in a named error, the weld gains
elementwise (one hash under every kernel, two before), digests unchanged, INV-023 states what is not covered. Narrow
re-check (Fable, resumed, 6 calls): accept, no open item. Landing 3's head now D1 with its fixes, R1 and ADR 0017's corrected figures
(fe002eb): python-windows failed on one test of the F1 fix (a path written with forward slashes), fixed on
`wip/09-land4`, which stacks on landing 3 so its sanitizer run finishes; landing 3 is not merged on its own. Windows
digests after D1: G1 3443ae46...f7f4 on fa240cc and fe002eb, equal to Linux gcc's; P1 854b0047...242c on every run since
round 8. Stored once seen on two CPU types; the job's warning now names the CPU. Third run (1c0bb95, python-windows green): the
same two values on Intel family 6 model 207.
Fourth to sixth: the same, and on AMD family 25 model 17 (16c7adc), the second CPU type: D2 stores both.
Landing 2 (S1, H1; fb3269d) green on all four workflows and merged into the round branch (8ee843d).
F1 done (307K, 59 calls; 054b52f, d1d6967): the cut line's tail discarded after rx_overflow, a stuck switch stopped after
0.17 and 0.12 rad, FW-070's worst path measured emulated at 3872 of 5120 cycles (Renode's fixed 0.64 cycles per
instruction: a count, not silicon timing), CTL-015 and CTL-022 one log line each. **CTL-015 stopped, for the owner:**
ruling 4A's rule (each pin's whole series equal, or one tick late) holds on G1 only; G2 misses 1 pin of 26, G3 10,
G4 2. `home` at 0 s falls in the startup hold and runs one tick late, the 15 s command does not, so one series holds
both shifts. Stub still xfail, tolerance not set, no rule widened. Probe running: `home` at 10 ms in copies of G2 to G4.
Audit (Sonnet): no finding. Review (Fable, 28 calls, `review-m6-f1.md`): accept with fixes, no defect in the firmware;
CTL-015's finding confirmed independently, and in G2 the odd pin is physics (the lift moves before either mode's brake
releases). M1: no run on the real engine exercises a back-off (all arm cases start above the switches); the reviewer's
native probe from the lower limits homes, 0.151 of 0.17 rad and 0.100 of 0.12 rad. Lows: FW-070's split not measured,
FW-035's row and the H7 README lack the instruction-count caveat, no compile-time tie of the bounds to the limits, the
CTL-015 log lines to say the finding is open. Fix round done (21 calls; dacae12; the coordinator checked the diff): two native
evidence cases, 1538 and 1019 microsteps from rest on the limits, 1622 and 1074 re-homed after a failed approach into
the stops, bounds 1732 and 1222; the bounds tied to the design's limits at compile time. Landing 4 (D1, R1, F1; 590fe99)
green on all four workflows and merged (16c7adc). **Milestone 6 gate running on 16c7adc** (code of 590fe99):
`gate-reference-validator.md` (Sonnet) and `gate-invariant-audit.md` (Opus), then `review-round9-gate.md` (Fable) with
both reports. Validator (86K, 16 calls): no miss, 0 failed; CTL-015's pin half open as known; about 25 spec
rows still say their tolerance is owed by the owner while tests assert a value (the gate review tables them for one
batch ruling; INT-013, confirmed 2026-12-12, needs its cell updated at the close). Audit (Opus, 199K, 20 calls): no
blocker, 1 major, 3 minor. Major: the archive's integrity text carries numbers from numpy's `@` and `pinv` (the bearing
check), which INV-023's test does not see; measured by the coordinator on G1, G3, G15 and A3, whole archives
byte-identical under Haswell and Prescott, so an exposure and not a shipped difference. All four to D2 (`m6-d2.md`,
`wip/09-d2`, module-writer Opus). The gate review waits for D2 and landing 5. D2 done (177K, 54 calls; ae451ec): the
bearing check, node angles, gravity norms and the tier's mode numbers off numpy's kernels, INV-023's test now on whole
archive bytes, a brake line after a payload's mass change, a chain with no bending mode a named build failure, the
Windows digests stored; G1, P1, G15 and A3 byte-identical before and after. Review (Fable, `review-m6-d2.md`) running;
on landing 6 (`wip/09-land6` 5fe976b, on landing 5), pushed, CI running; locally lint clean, 958 passed. All 16 gantry
cases rerun on it against the new baseline, as D2 did not compare with it. Review: accept with fixes (179K), no algorithm
defect. F1: INV-023's test hashes the archive only, and the bearing rows are in the files beside it (the archive has the
members table and the notes), so it never saw the numbers D2 moved: the fix round hashes those files too. F2 a neutral
chain headline, F3 `tier_mode` refuses a non-finite input, F4 every mass change listed. F5 ruled by the coordinator:
G1's four tied bearing peak times 0.020 -> 0.021 s accepted (values held, no status moved). Fix round done (baed720, 55K, 10
calls; diff read by the coordinator), merged on landing 6 (b953968), pushed, CI running; the Fable gate review runs beside it
on that head, in `MechatronicsSimulator-09-f1`. Landing 6's first head passed `python-windows` with its digests required.
Gate review (Fable, 185K, 35 calls; b953968): **pass with owner confirmations**, no code defect. Its document fixes and a
guard for archives without a pin are on landing 6's head 8614787, green on every job of the four workflows (cpp 50982204379,
python 50982204359, emulated 50982204390, firmware 50982204406); landings 5 and 6 merged into the round branch.
(b953968's browser job had failed on GitHub's 403 to a Catch2 download, not on a test.) The close is being prepared on `wip/09-close` (gate report, milestones, row 55's
limit), the contract sweep on `wip/09-sweep`; merged only after the owner's review.
D2 against the baseline (coordinator, all 16 gantry cases, 19 runs): 99 entries, no status, value or time moved; 6878
archived datasets and attributes equal but `repository_commit`, which is why every archive digest moves with every
commit (said in the gantry README). Beside the archives: 2244 integrity
numbers moved, at most 1.1e-13 relative, the four G1 times, no text. For the owner at the gate: every
T/10 check on Renode bounds instructions per tick (8000), not the H7's time; above 1.06 cycles per instruction the
worst path would pass the real 6400-cycle bound.
Probe done (22K, 7 calls): with `home` at 10 ms all 26 pins are equal row for row in both modes on G2, G3 and G4, every
criterion passes, measured values move by at most 3.5e-8 m. **For the owner:** (A, planned default) `home` at 10 ms in
G2 to G4, CTL-015's pin half becomes plain equality with no tick allowance, three baseline entries rewritten; (B) the
cases stay and the comparison goes per segment; (C) the tolerance stays not set. **Ruled A by the owner 2026-12-22**
("Yes"), superseding decision 4's one-tick shift; applied on landing 5 (`wip/09-land5`), judged by the gate review.
By the coordinator, in `MechatronicsSimulator-09-f1`: the three cases, the comparison and the converted stub, CTL-015's
row and tolerance, ADR 0019's open item, the README. Checked on Renode: G1 to G4, 26 of 26 pins equal row for row, every
criterion passing in both modes. The gantry baseline regenerated whole (99 entries, no status moved, G2 to G4 by at most
3.5e-8 m and 10 ms, three others by under 2e-7 relative from D1's solver). Pushed as 981248f with two unit tests still
red (they assumed G3's old time), fixed with a third in 05af801; CI running. D2 joins it.
Carry: `mechsim suite --write-baseline` on an invalid suite file ends in a `ScoringError` traceback, not the file's error.
`home` inside the hold stays covered by CTL-029's own Renode test, which sends it there.

Round 8 CLOSED at the milestone 5 gate 2026-12-18 (Fable gate review at 090019d, code of 6869547: pass with owner
confirmations; report below, "Milestone 5 gate report"). Every round 8 brief merged into `round/08-milestone-5`
(landings 1 to 6 and 8; landing 7 superseded by 8). The close (`wip/08-close`: the gate report, ADR 0017's round 8
amendment proposed, the milestones rows, the root `CLAUDE.md`, ACC-044's dead stub removed, the contract sweep, the cost
rows archived) approved by the owner 2026-12-18 ("Merge close and PR") and merged into `round/08-milestone-5` as
5b7871b; PR #10 of the round branch to main merged 2026-12-18 as 7bf7930 (merge commit, on the owner's go, every CI job
green on dfd5137).

Round 8 (milestone 5) STARTED 2026-12-18. The owner answered the milestone 4 report on 2026-12-18 ("yes, then go on
the plan defaults good"): the round 7 close approved and merged into `round/07-milestone-4` as 30bddfa (traceability
exit 0); PR #9 of `round/07-milestone-4` to main opened 2026-12-18 for the owner to merge (merge commit); the round 8
plan (`docs/briefs/round-08/plan.md`) signed off with decisions 1 to 6 at their defaults (vertical arm, design around
shipped parts, native first with one emulated arm case a stretch, U37 by iterating the smooth class, G12 on the tier
after milestone 5, CTL-010 converted in K5). The milestone 4 confirmations stay at their planned defaults (plan
assumption 2); none was ruled one by one. Deviation from plan assumption 1, process only: `round/08-milestone-5` is
cut from `round/07-milestone-4` at 30bddfa instead of waiting for PR #9 (the same history under a merge commit);
main is merged into it once the owner merges #9, before landing 1. Wave 1 dispatched: A0 (`m5-a0.md`, arm study,
read-only), C1 (`m5-c1.md`, `wip/08-c1`), K5 (`m5-k5.md`, `wip/08-k5`). K5's brief holds four items; the K4d and R3
low items of the carry list go to K5b (later, same files as K5). A0 done (`report-a0.md`, 223K, 56 calls): a
library gap; the owner chose G1 on 2026-12-18 (round 8 ruling 1), G1 dispatched (`m5-g1.md`, `wip/08-g1`), A1 after it. C1 done (312K, 110 calls; 1ec7555, 0bac1c6): review (Fable,
183K) accept with fixes: a partly unreadable STEP file accepted with the wrong mass (invariant 7), and no path from
the import to a build (ruling 9); audit (Sonnet, 36K): no blocker. C1b (fresh, `m5-c1b.md`) takes the fixes. G1
stopped at its checkpoint (336K, 117 calls; e9ae0c4: code and rows, no oracle); G1b (fresh, `m5-g1b.md`) writes the
tests. G1 found two `CoordinateReader` limits in `core/signals` (a joint turned a half turn about a normal axis reads
nothing; the first sample wraps into (-pi, pi]): carried, G1b records them. PR #9 merged to main 2026-12-18 as ef217e1 (merge commit, on the
owner's go, every CI job green on 30bddfa); main merged into `round/08-milestone-5` as 27ebd13. G1b done (256K, 77
calls; 3689d2f): every oracle within its closed form, full suite green; review (Fable) running, audit (Sonnet, 36K):
no finding. C1b done (260K, 76 calls; c26d2e0): the three partly unreadable files refused, hulls read from the
entry's files without the extra, the L-section at rest on its hulls at 1e-3; fresh re-review running. ID clash to
resolve at landing: G1 and C1b each added a BLD-044. G1 review (Fable, 181K): accept with fixes. F1 (major): a rotary switch
reads 2 pi off whenever its start plus the placement twist leaves (-pi, pi] (the wiring wraps the twist, the core
reader wraps the first sample); F2 an encoder at a half-turn placement not refused; F3 a citation; F4 the twist and
the brake's A0 held only by unit tests; F5 five contract files not updated. G1b resumed for the fixes (its BLD row
moves to BLD-045). Carried: the core reader fix (prime the first sample from the joint coordinate; closes both
reader limits), planned into E17; until then A1 places every switched revolute joint with zero twist about its axis
and starts it inside (-pi, pi]. C1b re-review (Fable, fresh, 133K): accept with fixes (two test texts); C1b resumed
with them and rulings 10 and 11 (`m5-c1b.md` fix round). E17's brief written (`m5-e17.md`: U37, the stored
bit-identity check, the engine's m_eff); dispatched once K5 frees the C++ build. G1 fix round on resume (51K; 80c92c1; BLD-045):
re-review (Fable, fresh, 137K) accept, one contract line fixed on landing. Landing 1 (`wip/08-land1` = round head +
G1, 8e2660f): lint set, mypy, the gear and invariant tests green locally; CI running. A1 dispatched (`m5-a1.md`,
`wip/08-a1` cut from landing 1). C1b fix rounds on resume (rulings 10, 11: a5403c2; two tests: 1c7bd73); the
re-reviewer resumed twice (157K in all): accept. Landing 2 (`wip/08-land2` = landing 1 + C1, 47a77a6; the BLD-044
and BLD-045 rows both kept, traceability regenerated, schemas regenerated unchanged): local checks running. Landing 2's
local checks green (mypy, 951 passed); CI running on 47a77a6. K5 done (259K, 99 calls; 87568e7): CTL-010 converted
(static native checks; the SysTick handler count on Renode), FW-051's timeout on Renode through a hold flag on the
overlay target (no Renode model replaced), G12 emulated in the job (worst tick 4400 of 5120 asserted), CTL-015's pin
differences printed (every one the one-tick startup hold). Review (Fable, 178K): accept with fixes, two medium
(`pins::BusImage::hold` a contract field with no producer and no spec clause; the `bus_stuck` refusal text and ADR
0019 stale) and eight low; audit (Sonnet, 40K): no finding. K5b (fresh, `m5-k5b.md`) takes them; K5c (later) the K4d
and R3 lows. E17 dispatched (`wip/08-e17`, cut from landing 2). For the owner (CTL-015's tolerance, plan assumption
8): the review proposes "equal under a one-tick shift", which would convert the pin half without a numeric band.
A1 done (374K, 99 calls; eca656c): the arm validates, homes, moves within 1 mm and holds within its oracles, nothing
under `core/`, `mechsim/` or `schemas/`. Review (Fable, 226K): accept with fixes, every oracle reproduced; F1 homing
from an active switch takes a wrong origin silently (57 mm low, no fault), F2 the traceability matrix stale, F3 the
command tick likely about 7000 cycles against 5120, F4 ACC-050's window fitted (derived: 10.5 s after arrival), F5 the
power-loss drop 9.8 mm against 1 cm; audit (Sonnet, 32K): the stale matrix only. A1b (fresh, `m5-a1b.md`, ruling 12)
takes them; A2 after A1b. Landing 2's Windows job failed on two STEP test fixtures written in text mode (CRLF); fixed
on the landing (45c1762: bytes), CI rerunning. K5b done (173K, 52 calls; 416e32e): the eleven review findings; G1 to G4
and G12 assert the tick budget (worst 2233, 2990, 4099, 2989, 4400 of 5120); two ADR 0019 sentences proposed (a held
read available, a write why `bus_stuck` stays refused). Re-review (Fable, fresh, 119K): accept; four low notes to K5c
(the header check's false alarms on parenthesised macros and `defined(`, backslash-newlines; more shim forms; a
history phrase in `tests/CLAUDE.md`; G12's end time equal to its max duration). Landing 3 (`wip/08-land3` = landing 2
+ K5, eee617c; INV-020's row merged from C1's and K5's edits; `tests/CLAUDE.md` merged): local checks green
(mypy, 343 passed), CI running. A1b done (250K, 47 calls; 0085797): homing backs off an active switch (R7 passes),
the IK spread over three ticks with a 32-bit CORDIC, ACC-050's window derived (S3 passes on it), the shoulder brake at
0.6 N m (R6's drop 8.36 mm peak from the pre-loss pose), the IK grid test, `firmware/CLAUDE.md` and `arm.c`'s
markers. Re-review (Fable, fresh, 157K): accept with one fix, FW-070's counted worst tick (4774, not 4057; the
one-line-per-tick assumption false at 115200 baud); ruling 13; A1b resumed for both. Landing 4 (`wip/08-land4` =
landing 3 + A1, 69b0ad5) staged locally, pushed after A1b's last round. A2 dispatched (`m5-a2.md`, `wip/08-a2` cut
from landing 4). Landings 1 and 2 green on every job and merged (f3e7dc8, bba2e97). A1b's last round on resume (46K;
cde9787): one operator line a tick, a 256-byte receive queue, `rx_overflow` (code 15) on overflow; FW-070's worst
4874 instructions. Re-check (the re-reviewer resumed, 26K): accept, FW-070's stream figure corrected on landing 4
(4684). Landing 4 (`wip/08-land4` = landing 3 + A1 + A1b, 1a73d23): lint, mypy, arm tests, invariant tier green;
CI running. Low, for the gate: after an overflow the next bytes can be the tail of a cut line (setting
`line_overflow` to 1 in the overflow branch would discard to the next newline); a stuck switch drives the whole travel
before faulting. D1 dispatched (`m5-d1.md`, `wip/08-d1`: ADR 0020, Decisions log rows 56 and
57, ACC-037's limit). A2 done (334K, 113 calls; d5b5d2d, b9e66c3): all nine arm cases pass natively against their
rows, ACC-044 converted (the arm suite passes, the design and cases validate, the firmware includes only its own
files, no file under `core/`, `mechsim/`, `schemas/` names the arm), reference tests within their closed forms, the
baseline (56 entries). Criterion 5 met in native mode. The emulated stretch stopped: on Renode the arm's heartbeat
output stays 0 and the first command latches estop (the gantry on the same pins works); FW-070 a stub. Found: the
static start cannot converge on an exact equilibrium (ENG-054's residual relative to a zero scale); a payload
attached at t = 0 refuses a mass change; the model's stall bound about 2.05 kg against ACC-054's 1.774 (the published
shaft load while lifting about tau / n, not tau / (n eta)). Review (Fable) and audit (Sonnet) running. D1 done (86a1dc3;
ADR 0020 proposed, Decisions log rows 56 and 57, ACC-037's row says the test adds the tier's 0.1 % to the case's 2 %);
lands with the next landing. For the gate: ACC-037's row tolerance cell (acc.md line 70) reads garbled; the hull files
and the flag are trusted at build (a per-hull hash would close it); the root and docs `CLAUDE.md` Decisions row counts
(now 1 to 57) at the close. A2 review (Fable, 200K): accept with fixes; F1 the payload's offset missing from
the oracles (ruling 14), F2 the stall reference test too loose, F3 two row clauses without a criterion (ACC-053's
deceleration stop, ACC-051's engagement), F4 the emulated failure's likely cause is data: the H7 board layer maps
channel i to pin i, the arm's pins have gaps (heartbeat on PJ4 not PJ6, E-stop read on PF2 not PF6); passed to K5c
(dispatched, `m5-k5c.md`, `wip/08-k5c` from landing 4); the general defect (generator and board layer agree only for
contiguous pins, unchecked) is simulator code, carried. Confirmed for E17b: the static start's residual scale on an
exact equilibrium (`static_start.cpp:527-539`); carried: a payload attached at t = 0 refusing a mass change
(`core_driver.py:977-985`). Audit (Sonnet, 37K): no finding. A2b (fresh, `m5-a2b.md`) takes F1 to F3, F6, F7. E17 done
(319K, 113 calls; 50275d6): U37 met (the smooth step iterated with Newton's method, a 50-iteration cap ending the run
by name; E - E_0 at most -4.5e-7 of E_0 at 1 ms; the snatch converging), INV-022's stored default-tier digests
(Linux-gcc; Windows recorded from CI at landing), the engine's m_eff for the contact line (closed forms to 1e-12).
Verification incomplete (two tier references at the iteration cap on an intermediate build, not rerun on the final;
no sanitizer or full Python run; G1's bodies not re-listed): E17c (fresh, `m5-e17c.md`) finishes it before review. Landing 3
green on every job (the emulated job 19 min with G12) and merged (20905ff). K5c done (254K, 83 calls; ca8b5c4,
c5ecaa5, d475861 merging `wip/08-a2`, a5af80c): the arm's emulated failure confirmed (channel n is PFn/PJn on the
board layer; the arm's pins had gaps), fixed by data (pins rebound contiguously, channel numbers unchanged, the
baseline unchanged); FW-070 converted (ACC-048 passes in both modes, worst tick 2586 cycles, 40.4 % of the bound);
the case in the emulated job (+53 s); the five lows done. The general defect (a non-contiguous binding silently on the
wrong pin) is unchecked: a refusal in `emulated_refusals` or chip data (ruling 33), carried. Review and audit running. A2b done (220K,
65 calls; f5af905): the payload offset in ACC-048 and ACC-054, the stall bound reconciled (1.835 kg: a periodic fifth
microstep raises the drive torque), the stall test bracketed within 5 %, A8's deceleration lower bound, ACC-051's
drop as the evidence, the search hardened; fresh re-review running. K5c audit (Sonnet, 41K): two minor (no CTL row
covers `worst-tick.txt`; its failed write now non-fatal without a spec record). Landing 4 green on every job and
merged (b73e259). Round cost so far about 6.1M (52 rows). E17b dispatched (`m5-e17b.md`: the reference gaps, the
reader's first sample, the static start's scale); the payload mass change after t = 0 stays carried. A2b re-review (Fable,
fresh, 154K): accept; three text fixes applied on landing 5 (ACC-054's stall angle held to its band, not to theta_s;
the margins to 2.5 kg, 36 % and 66 %; the README's pull-out margins under ruling 14: shoulder 2.00 and 2.09, elbow 3.05
and 3.81, so at the generic driver's 2 A the shoulder keeps about 1.6, above 1.5). Landing 5 (`wip/08-land5` = round
head + A2 + D1, b1ddfe7): local checks running. K5c review (Fable, 169K): accept with fixes; F1 blocks the landing
(the refusing runtime now built on Linux fails clang-tidy, 11 `readability-convert-member-functions-to-static`), F3
FW-070's row reads as measured while its worst path is not in the run, F4 no CTL row for `worst-tick.txt`; F2 carried
(a non-contiguous binding silently on the wrong pin in emulated mode: a refusal in `emulated_refusals`). K5c resumed
for the fixes. K5c fix round on resume (27K; 071923a): clang-tidy clean under `debug-sanitize`
(NOLINT with its reason), FW-070's cell says 2586 cycles is A3's worst tick and gives the counted path's estimate
(about 4460 cycles, not measured), CTL-038 for `worst-tick.txt`; re-check (the reviewer resumed, 14K): accept. Landing
6 (`wip/08-land6` = landing 5 + K5c, cc6e8e6; the arm test file's FW-070 test taken from K5c): local checks green, CI
running. E17c done (186K, 75 calls; 3cf0546, ec41f18): both tier references pass on the final build (at most 2 smooth
iterations a step, cap 50), INV-022's digests unchanged and a one-ulp scratch change failing them, G1's bodies: none
flagged with the engine's m_eff; clang-tidy fixes in ec41f18; its sanitizer chain rerunning in the background. E17
review (Fable) running; audit (Sonnet, 38K): the Windows digest not yet stored (by design: `wip/08-e17` pushed so the
`python-windows` job prints it). E17 review (Fable, 201K): accept with fixes, no algorithm defect (the tangent
the true derivative, U37 and the closed forms reproduced); F1 the cap's error path untested, F2 the contact line not
tested end to end, F3 the sanitizer suite unverified (E17c's build ended rc 1, rerunning), F4 ruling 15, low items.
The Windows digests read from `python-windows` on 3cf0546. E17d (fresh, `m5-e17d.md`) takes them. E17d done (218K, 68 calls;
09ed769): the Windows digests recorded, the cap's error path tested, the contact line tested end to end through the
driver, the message in scientific notation, a NaN J W J^T an error and a round-off floor (1e-10 of the scale) reading
infinite, the wording (U37 against E_0, Newton quadratic for undamped ropes, the shape frame's origin, ruling 15);
the sanitizer chain rebuilt clean on the code before 09ed769, landing 7's CI the full check. Landing 7
(`wip/08-land7` = landing 6 + E17, 035c6a4): lint, mypy, imports green; CI running. Re-review (Fable, fresh, 13 calls):
accept, every owned finding closed (the end-to-end line test fails under a mutation; the Windows digests match the job's
output; 1e-10 floor about 280 times the worst residue and seven orders clear of real reflected inertia); the sanitizer
`-LE reference` pass 780 of 780 on the code before 09ed769, the reference tier under the sanitizer left to landing 7's CI. Landing 5
green on every job and merged (34a0b0a). E17b done (module-writer, f8f3935, 4afcab0): the static start floored by a
per-kind gravity scale (an exact equilibrium static with 0 solves), the reader primed from the joint coordinate (G1's
two xfails converted, the half-turn refusals lifted, both paths), the U rows' tests printing and asserting their rows,
PHY-039's line prints; the prints reach CI's log only with `-V`/`-rP` (a workflow change, for the review). Review and
audit running. E17c's sanitizer chain on ec41f18: 780 of 780 and the
reference filter 17 of 17. Landing 7's `python-windows` failed on INV-022: G1's MSVC digest on landing 7 is
6e8f891a...0c08 against 44a70510...4199 recorded from E17's own head; the Linux-gcc digests and P1 on Windows match.
Something landed after E17's base (K5, A1, A2, D1, K5c) moved G1's MSVC recording only; bisect branches
`wip/08-bisect-l3`, `-l4`, `-l5` (E17 on landings 3, 4, 5) pushed to find which. All three match the stored Windows digest, so the
move came with landing 6 (K5c), which changed no numeric code (renode runtime and tests, the refusing build's CMake,
the arm's `channels.h`); landing 7's `python-windows` re-run to tell a run-to-run difference (a determinism defect on
Windows) from a build-to-build one (MSVC codegen). Landing 6 green on every job and merged (d1920a1). E17b review
(Fable, 211K): accept, text fixes (ENG-054's limit and band, a header clause) and the reference prints into CI (the
C++ `LastTest.log` artifact; a `-rP` reference step on the Linux python job); fix round on resume (13K; 816d072)
accepted on the review's text and the invariant tier. Landing 7's `python-windows` re-run on the same commit passed (44a70510...):
the Windows digest varies by runner (ruling 16); E17d's writer resumed to make INV-022 Linux-only. Landing 8
(`wip/08-land8` = landing 7 + E17b + E17's ruling 16 change 2c049ba, 5e3b829) pushed, CI running; it supersedes
landing 7 (never merged on its own). After it: the gate (briefs drafted in `docs/briefs/round-08/`). Landing 8's CI failed on
a G1 unit test still expecting the half-turn refusal E17b lifted (converted on the landing, 195817d) and on INV-022's
Linux G1 digest (a re-run passed: runner-dependent; ruling 17, 6869547); CI rerunning on 6869547. Landing 8 green on every job
at 6869547 (cpp 50291813143, python 50291813142, emulated 50291813186, firmware 50291813188; the Windows digest under the
pin: G1 6e8f891a...0c08, P1 854b0047...242c, printed, not stored) and merged as 090019d: every round 8 brief is on the
round branch. Next: the milestone 5 gate (reference validator, Opus audit, Fable gate review) at 090019d. No shipped part drives a revolute joint from data: a stepper shaft on the
joint is refused (0 transmissions on the shaft, `core_wiring.py:539`), a belt or screw must drive a prismatic joint
(`neutral.py:640`), `gear_pair` is no catalog type and the builder turns every non-belt transmission into a lead
screw (`builder/physics.py:844`); a closed linkage is a joint cycle, refused. Second gap: a limit switch's
`position` is a length, so on a revolute joint metres stand in for radians (`schema.py:953`, against invariant 3).
Recommended closure G1: a generic `gear_pair` catalog type and builder branch onto the engine's existing gear (no
C++), with an angle position for a switch on a revolute joint; one module-writer brief. The arm sized on it: links
0.30 and 0.25 m, NEMA 23 and NEMA 17 through 20:1 gears, rated 0.5 kg, oracles in the report; draft rows ACC-046
to ACC-054. Owner decisions raised: the gap's closure, homing, an elbow brake, rated load, the overload case, the
gear values, motion defaults, the design status, the driver current inherited from the gantry (2 A against the
NEMA 23's 2.8 A).

Round 7 CLOSED at the milestone 4 gate 2026-12-13 (Fable gate review at ab1a629: pass with owner confirmations; report below, "Milestone 4 gate report"). Every round 7 brief merged into `round/07-milestone-4` (landing 9, ab1a629, CI green on every job of the four workflows). The close (`wip/07-close`: the gate report, ADR 0017's and ADR 0019's amendments proposed for the owner, the milestones row, the CLAUDE.md sweep, the cost rows archived) comes back to the owner for review; then a PR of the round branch to main on the owner's ask. Milestone 5 (round 8): plan `docs/briefs/round-08/plan.md`, awaiting the owner's sign-off; no agent dispatched.

Round 6 CLOSED at its gate 2026-12-10 (Fable gate review: pass with owner confirmations; report below, "Round 6 gate
report"); the close commit 19e3000 merged as 9294643; PR #8 merged to main 2026-12-12 as cba35e0 (merge commit).
The owner answered the gate confirmations on 2026-12-12 ("Owner answers" below). Round 7 STARTED 2026-12-12 on the
owner's go ("go with your defaults, I will come with my rulings while it goes"): `round/07-milestone-4` cut from main
at cba35e0 (plan assumption 15), with `wip/07-coord` (this record, the wave 1 briefs) merged in. K1 done (b572fb8, `wip/07-k1`, 309K). K2 (`wip/07-k2`, cut from K1; 381K, cap): Part A 05a7c2c (board interface
3.0, the native shim, the controller party's bus rules; FW-040, CTL-025, CTL-026) and Part B1 c19ae4f (bus timing and
capacity, register-map device, frame channel; SIG-042 to SIG-044; every oracle as derived, first refusal at tick 20);
K2b (fresh, `m4-k2b.md`) finishes Part B and Part C. No recording or baseline moved.
R1 done (eab5631, ddd3001 on `wip/07-r1`, 317K): the overlay feasibility check of ADR 0019 decision 0 passes (both
models compiled C#, 1000 of 1000 periods each, about 3.6 s per 1000); the H7 board layer, the `stm32h7` preset and
its CI step, FW-034 to FW-039. Review (Fable, 180K): accept with fixes, no blocker; the reviewer's own rerun
passes every decision 0 criterion and a 64.5 s gantry run gives 64500 ticks exactly; audit (Sonnet): no finding. Fix
round on resume (7f1c8c9; re-review: accept): the five stock sensors on `i2c1` unregistered by the start-up script (a repl
cannot remove them; R2's script must do the same) (they blocked 0x10, 0x1E, 0x48, 0x5D,
0x6A), a separate UART overrun flag, boundary tests for the tick and burst flags, transaction framing in the I2C
model, eight minors. R2 (`wip/07-r2`, 384K, cap at 136 calls): Part A b6832a4 (measured on the pinned release: `run_for(1 ms)` 1.4 to 2.0 ms
wall, socket calls 25 to 120 microseconds, a full gantry tick 3.2 to 3.8 ms, the quantum without effect; G1 to G4
emulated predicted at 7.5 to 12.5 minutes against the 60-minute job, so no batching lever; the licence record (MIT,
Antmicro), the client vendored, the include rule) and Part B 851c285 (the runtime's lifecycle, start-up script with the
seed first, load checks, lockstep, the time, startup and one-tick checks, board flags, freeze, reset, brownout;
CTL-027 to CTL-033; virtual time does not go back on reset). R2b (fresh, 383K, cap): the client patched (ruling 19: errors returned, receive timeouts,
`MSG_NOSIGNAL`; killed, closed and stalled Renode each a `ControllerError` with the host alive and no orphan) and Part C,
the pin map with a callback barrier (CTL-034, CTL-035); found: the encoder wrap crash (ruling 22), the ADC at whole
millivolts (within 10 codes at 16 bits), UART receive paced by the baud rate; R2's Renode tests now skip without Renode.
R2c (fresh, 373K, cap; 67293b6, f6f2fea, 86fcb2e): ruling 22 (encoder timers at mid-scale; a count past
[-32768, 32767] from reset ends the run by name before Renode's timer throws), Part D (route 2, CTL-036: the signal
layer publishes the devices' register images and the frame word, the runtime writes them into the overlay models and
replays their logs; CTRL3_C now agrees across modes), the review's majors and most minors, Part E in part (the
run-configuration fields `controller.renode`, schema regenerated: a contract change for the owner; the wiring; the
refusals). R2d (fresh, 390K, 212 calls: past its cap; 98cedb3, 6dd3fde): the target image had been compiled for the default ARM
core (the `-D` flags replaced the preset's CPU flags; no emulated run could have started): fixed with cache variables;
the five new pin fields in both canonical forms (99 digests regenerated, no measured value moved); a startup hold (Renode's
USART drops bytes before the firmware enables it: the startup periods' UART bytes and counter deltas held until the
firmware's first tick, CTL-029); CTL-022 (G1 twice emulated, byte-identical); CTL-015's table: every criterion of G1 to G4
passes in both modes, the differences 1 ms (G2, G3, G4: the startup hold delays a command sent at 0 s by one tick) and
3.5e-8 m (G3's lift travel); the four emulated in 333 s against R2's predicted 450 to 750 s; the kernel time in
`ControllerError` (CTL-019). For the owner: CTL-015's tolerance; the one-tick startup hold; ADR 0019 edits (the startup
hold, the image settings as cache variables, the measured 333 s, Renode ignoring the USART FIFO enable). Review of R2c and R2d
(Fable, 220K): accept with fixes, no defect in the runtime, the signal layer or the wiring (28 of 28 Renode tests with
the images built; G2 emulated twice byte-identical); three text fixes applied by the coordinator on landing 6
(8062f3c: CTL-015's pin-output half a strict stub owed to the owner's tolerance; CTL-024 I2C only, SPI refused;
`frame_word` carries the pending HX711 word in a native run). Audit (Sonnet, 36K): no finding. Landing 6
(`wip/07-land6` = round head + R2 to R2d + the fixes): lint set, mypy, firmware host 140 of 140. CI at 8062f3c failed twice, fixed at 119d2dd: the clang job compiled the vendored C client with gcc (only `CXX` set), and gcc's ASan runtime in the clang link stopped test discovery, so the job now sets `CC` beside `CXX`; and MSVC's C4702 on the refusing constructor in `renode_unavailable.cpp` is disabled around that definition. Merged after all nine jobs green on 119d2dd. R3 (module-writer, 286K, 112 calls; 78b0a5c): workflow `emulated`, job `renode`; patch 0002 (CTL-037); G2 twice emulated; `check_archive_mode`; 32 of 32 Renode ctest cases, 4 of 4 `pytest -m renode`. Review (Fable, 168K): accept with one fix: `check_archive_mode` reads the mode the case file asked for, so a driver that ignored the mode would pass (shown by a probe); low: the two-thread test does not exercise the lock, release by the freed connection pointer, a bad cached archive never replaced. Landing 7 (`wip/07-land7` = landing 6 + R3, 2dc6874): the job's first run green in 13 min with a cold cache (C++ 32 of 32 in 165 s; pytest 4 of 4 in 349 s: CTL-015 242 s, G2 twice 100 s, G1 twice 24 s; checksum OK, both pairs identical). R3b (`m4-r3b.md`, fresh writer, 224K, 56 calls; 8cbac2e): an emulated run must leave exactly one new Renode session of this process (the reviewer's probe now fails the check), the latch in the two-thread test (TSan clean), release by owner handle (patch 0002 and `connection.c`), the cache re-fetched once on a bad checksum. The close test failed intermittently under load on an outcome its own comment names (Renode refusing while disposing); the coordinator added the two named outcomes (48a56c5). Re-review (the R3 reviewer resumed, 200K, 14 calls): accept; the job green again (16 min 42 s, cache hit, 32 of 32, CTL-015 304 s). For the gate: starting Renode is evidenced, not ticking it (a session-only check); the leftover sweep could remove this process's own first session; the lock's two-thread test is statistical (no TSan job); the close test's tick outcome accepts any jump, not only a standstill; three R2b wall-clock bounds (10 s, 5 s, 5 s) could flake under load. Landing 7 merged after all ten jobs green on c41e8cf. For R3 (done):
the ctest label `-L renode` (names do not contain it), a C++ `MECHSIM_REQUIRE_RENODE` or a fail-on-skip rule, the
`stm32h7` test preset missing for `locked_build.sh firmware stm32h7`, arm-none-eabi and ninja on the runner, G2 run
twice in the job, an assertion that the archive's `controller_mode` is emulated, the client's callback table. For the
owner: the chip-specific constants in `core_wiring.py` (Renode names, the H7 machine and vector offset, the `MECHSIM_H7_*`
settings): a second chip would need code, against invariant 3; acceptable for milestone 4 if recorded. Review of Parts A to C (Fable): accept with fixes; majors folded into R2c: encoder counts
wrong after a reset in two of four quadrature phases (fix: reset the phase), the Renode test target and the probe
firmware not building on Windows; the patch reverses byte for byte; ruling 18 holds with about four times headroom
(step callbacks cost nothing measurable). For R3 and the owner: the client's process-wide callback table (never
released, about 170 gantry loads per process, unsynchronised: a second patch or one process per emulated run); a
skipped Renode test counts as passed (R3's job must build the `stm32h7` image first and fail on a skip); ADR 0019
deviations to record (output levels read each period, the ADC within 10 codes, reset and UART receive through
`run_script`). For the owner: ADR 0019
decision 6's measured row (proposed by R2). Owner items from the review: ADR 0019 decision 2's text (W at least 2T/10 = 200 microseconds,
a burst of at least 40 kHz, margin 75 microseconds at 64 kHz; the reviewer confirms the writer); the copied MIT
platform file's notice at the licence gate; no SVD vendored (none ships with Renode, the one found has no licence
notice) against the root "Chip" row. For the owner: the
writer reports ADR 0019's step window arithmetic is wrong (W at least 2T/10, a burst of at least 40 kHz, not 27 kHz);
the harness refused the writer's report file `report-r1-feasibility.md`, which two R1 files cite; the coordinator
asked the owner before filing it on the writer's behalf. Landing 1 of round 7 (`wip/07-land1` = round head + R1, merged as 65a2cbb after CI green on 4cca5e2): CI red on 7ce8457 (ruff: four stub reasons over 120
characters; the coordinator's local check skipped lint), fixed on the integration head (4cca5e2), CI rerunning.
Coordinator's lesson: every landing's local check runs ruff, format, mypy, imports and traceability, whatever the
brief touched. Coordinator's lesson: resuming an agent on a long transcript cost
358K for 13 calls (R1's fix) and 203K for 4 (its re-review), against medians of 40K and 44K: above about 80 calls, a
fix round gets a fresh spawn with a written handoff. E12b: fix round 4 (238a815 merge of the round 6 head, d37299c the owner's bounds; 287K) reviewed by a fresh Fable
reviewer (238K): accept with fixes, two majors in fix round 3 (a false two-cycle declared after the correction; U19
cannot fail without fix round 3's code), minors; Sonnet audit (72K): three minors. Fix round 5 (fresh writer,
`m4-e12b-fix5.md`, b5613bd, 217K): the history reset, a counter of passes after the correction, U19's plate 18
(fails with fix round 3's re-read removed: -1.405e-2 N), the minors; re-review fresh and narrow (107K, cap 20): accept, each
major shown to fail on a mutant. Landing 2 (`wip/07-land2` f37391a = landing 1 + E12b): CI green on all nine jobs, merged.
E12b2 (`wip/07-e12b2` 1df7841, 437K, cap): Parts A (air drag) and B (ropes) on the tier, oracles met (the rope drop
gate's largest rise 4.9e-16 of E_0 over 24 runs; the taut swing's period error falling by 4 per halving; the default
tier bit-identical with a rope, drag, a lossy belt and a carried member); ruling 17. E12b2b (fresh, `m4-e12b2b.md`,
4736355 and c7f3789, 439K): Part C (E10's loss on the tier: a capped stop row, at most one re-solve per step, a
slip-offset defect in `evaluate_forces` fixed; tier bounds proposed for U29 to U33, T4) and Part D (carried joints on
fixed parents; moving parents refused by name: the lagged load is a negative damping the tier cannot offset), D3
handed off; oracle 8 bit-identical; core 676 of 676. Review (Fable, 249K): accept with fixes. Blocker:
an oblique slack-to-taut rope transition blows up on the tier with no error (U23's rope with 0.5 m/s sideways: 2e12 J
from 10 J; the ADR's oracle 7 is a vertical drop, met). Majors: a first step's efficiency re-solve reuses a stale start
(a permanent rate shortfall; the reviewer's three-line fix makes U29 exact), and no oracle can see Part D's momentum
form (D3 to build, sized to see it). The default tier confirmed bit-identical against f37391a's engine on four
fixtures. B3's 0.855 derived (the straight start's transverse modes). Audit (Sonnet, 64K): two minors. Fix round
(fresh, 448K, 219d66f to 6b7a5fc): the rope blocker diagnosed (a light node's axial mode unresolved, x about 113,
damped only 0.5 a step with alternating sign; a node turning within a step lengthens its segment by |d|^2 / (2 d), which
no start linearisation sees; five fixes tried, none under the bound) and ADR 0017's fallback applied: a segment changing
class on the tier ends the run by name, taut-throughout ropes carried; U23 (ADR oracle 7) is NOT met: for the owner.
The first step's start fixed (U29 exact again; the screw lift on the tier +9.4e-7). D3 built (U36): it detects the
momentum term off (169 bounds), but its residual falls only 1.7 and 2.1 per halving (an h-independent part not found).
Re-review (fresh, 207K): accept; the fallback has no silent path (both directions asserted, the error raised before
the step commits); M1 exact; the default tier bit-identical against f37391a on four fixtures; U36's floor is the
rig's start transient, not the model (the balance is second order with the seam off); taut ropes on the tier break
the energy class (ruling 21, U37). The coordinator applied the two spec corrections (ea67f0e). Landing 5
(`wip/07-land5` = landing 4 + E12b2): lint set and mypy clean; CI red on 19e1e4a in `cpp-windows` only (MSVC C4459,
warnings as errors: two test parameters named `gravity` hide `rope_helpers.hpp`'s; g++ and clang do not warn), renamed
on the integration head (bc0c6d8); CI green on all nine jobs; merged.
E12c (`m4-e12c.md`, `wip/07-e12c` from 98c80e5) in flight: `physics.integrator` and `physics.rho_inf`, the adapter
(PHY-038, ENG-055, ENG-003's sentence), the tier's approximation lines (with ruling 21's rope line, the class-change
line and the default tier's contact-activation line), ACC-037, the drag references and G12 on the tier or the refusal
that keeps it off. Done (module-writer, 428K, 182 calls; aef95b8, cb8e4eb, pushed): the fields in `RunIdentity` and the archive's root attributes on the tier only, run id unchanged; PHY-039's lines (smooth modes from the amplification matrix, the bias line pi/3 x_b^3 with a refusal above x_b 0.6547, class changes, U37's rope line, the default tier's contact line); ACC-037 on the tier at 1 ms (period +3.90e-5, amplitude +4.42e-5); drag references on both tiers; G12 refused by the tier at load (a carried joint whose member's parent moves) and kept on backward Euler; no baseline entry moves. Review (Fable, 232K): accept with fixes; the formulas re-derived independently (0.877 at x 1.30, pi/27 and 1/8, the bias loss, the stability bound 1.3093 and its half 0.6547: the refusal is ADR 0017's own rule), bit identity against the parent confirmed (G1 94 datasets, P1 47), G12's refusal a real limit (rail_y carries the trolley and travels on rail_x). Must fix: the sanitizer preset fails clang-tidy at `test_generalized_alpha.cpp:807`; PHY-039 cites a missing test file; four stated behaviours untested (the gravity-mode refusal, the spring extras on the tier, the carried-joint refusal through the adapter, the bias line's rate part); weak tests; the engine's "(E12b2)" text and the rope snatch line on the tier. Audit (Sonnet, 41K): two minors (the bias bound's two copies, TST-051 on the run id). Fix brief `m4-e12c-fix.md` (fresh writer, 263K, 93 calls; 693bb49 merge of landing 6, af17096): sanitizer clean (109 of 109), the four tests added, 5538 passed non-long; the coordinator dropped two more brief labels from engine text (c2703a8). Re-review (fresh, narrow, 126K, 22 calls): accept; every item closed, each new C++ test fails on its mutation, the merge lost nothing; nits for the round-close sweep (brief labels in the engine contract and test section names, a private-helper import in `test_native_tier.py`); two runtime texts fixed on landing 9. Rulings 30 and 31. Landing 9 (`wip/07-land9` d6b2f73 = round head with landings 6 and 7 + landing 8 + E12c): one integrated head so the emulated job runs with K4c's firmware. CI: nine jobs green, `renode` red: CTL-015's emulated G3 ends at 15.1 s on the H7 board layer's TICK_OVER_BOUND (a tick of 6846 cycles against T/10 = 6400 at 64 MHz; the K4 policy's per-tick int64 work on top of the move's planning); G1, G2, G4 pass, CTL-022 identical. Landing 9 held. K4d (`m4-k4d.md`, firmware-builder, `wip/07-k4d` from landing 9): measure the worst tick per case, exact rewrites to 80 % of the bound, the margin printed by CTL-015. Ruling 32. Done (firmware-builder, 299K, 107 calls; 0488ce2): `isqrt64` took about 7000 of the worst tick's 11200 instructions; by squares, and each cap's root only where it can bind; worst ticks G3 6846 -> 4099 (64.0 %), G12 7209 -> 4400 (68.8 %), G1, G2, G4 under 47 %; replay 46048 ticks byte for byte, native baseline equal, host 159 of 159, `pytest -m renode` 4 of 4. The runtime writes `<session>/worst-tick.txt` (the Python side cannot reach the runtime). Review (Fable, 137K, 20 calls): accept; both rewrites exact by proof and by an 80M-input differential probe; emulated G12's one failing criterion (`estop_settle_x`) is native's too; worst burst end 4897 against 19200. Low, for the gate: `mode_case` cannot copy G12 (no baseline line), so fw.md's G12 figure is ad hoc; no in-tree test pins the new root's boundaries; a failed write of the measurement file ends the run; a run that ends before any tick has no file; the period index read as seconds; no `worst_tick()` check on the refusing build. CI on 0488ce2: `renode` green, both Linux `cpp` jobs red on clang-tidy (`misc-const-correctness` at the new test's stream); fixed at 4d66ec2 (clang-tidy clean on the three changed files); CI on 4d66ec2 green on every job of the four workflows (`renode` included); landing 9 merged into the round branch as ab1a629. Every round 7 brief is now on the round branch; next: the milestone 4 gate (`gate-reference-validator.md`, `gate-invariant-audit.md`, `review-round7-gate.md`, diff `cba35e0..ab1a629`). Coordinator's lesson: a new parameter or local in an engine test that
shares a name with a test helper's global fails only the Windows job. Then E12c.
K2b done (`wip/07-k2` 63e687e, 9054473; fresh, 489K, 139 calls): the bindings and wiring, the C++ `serial_imu`,
the analog IMU withdrawn, the three bus faults with seeded corruption, events through the existing path (no archive
change), `MECHSIM_BOARD_FLAG_CONTRACT_ERROR` (ruling 11); no recording or baseline moved; SIG-040, SIG-041, LIB-036
converted. Group review of K1, K2, K2b (Fable, 245K): accept with fixes. Majors: a design with no bound bus swallows
requests (SIG-042 says ERROR); the hub trusts the firmware's byte counts (an AddressSanitizer overflow at
`write_count` 200, reachable through R2's runtime). The frame word bypasses the amplifier's model (offset, noise,
faults). Minors: the HX711's power-up selection is sourced (A/128 after reset or power-down), corruption windows
share a sequence, NACK timing, the LSM6DSO's CTRL3_C unmapped (0x00 native, 0x04 on the part and Renode), and six
more. Audit (Sonnet, 47K): no finding. Fix round K2c (fresh, `m4-k2c.md`, f921bb6, 302K): both majors fixed (the hub built whenever the controller rate
is usable, counts checked and named), the frame word through the amplifier's gain and offset, ten minors (NACK in
11 clocks, seeds per window, CTRL3_C reset 0x04, the selection 25 sourced); unit and invariant 5233 passed; re-review
(fresh, 138K): accept. Landing 3 (`wip/07-land3` e05fd99 = round head + the K group) does not build the H7
image: R1's `board_blocks.h` still declares the blocks the 3.0 header now declares; R1b removes them, so R1b lands
with the K group (ruling 10 amended: R1b reviewed alone, now, `review-m4-r1b.md`; K3 reviewed alone after it);
R1b review (Fable, 179K): accept with fixes; blocker: the preset-built image runs every tick over e = T/10
(9493 cycles against 6400; the writer's probe was built at -O2); majors: the contract-error flag (ruling 11), a bus
timeout ending an emulated run (ruling 15), and for R2 and the owner: emulated bus timing is the board layer's service
speed, not the SCL clock (Renode completes at the register write), so CTL-015 agrees with native only where native
replies at k + 1 within the window (the gantry's one 14-byte read at 400 kHz does). R1c (fresh, `m4-r1c.md`,
d758bf9, 197K; re-review 111K: accept): word-wise zero fill and the preset at -O2 -g (ruling 14): the preset gantry
image ticks in 1046 cycles against 6400, flags 0 over 202 ticks on Renode; the contract-error function (11 mutations
each caught); bus timeouts answer ERROR with no flag (ruling 15). Landing 3 (`wip/07-land3` 0918d41 = round head, the
K group, R1b, R1c): local lint set, firmware host 123 of 123, both presets 0 warnings; CI: the clang job failed in
`apt-get update` (packages.microsoft.com 403, an expired signature on the runner's Microsoft repository; no build ran),
one re-run green, all nine jobs green; merged. K3 holds its baseline
regeneration until K2c merges. For the owner from the review: the 3.0 header's bus and frame half matches ADR 0018
field for field; its block half states what no ADR does (debug-block fields beyond ADR 0019's list, magics and
layout version, a Cortex-M fault record (CFSR, HFSR, MMFAR, BFAR, stacked PC, LR, xPSR) in the general interface, the
six flags, the blocks' extern declarations in the header the application includes, `read_count` 0 unless OK): the
owner's yes is needed; the noise band (ideal Nyquist band against a first-order filter, about 25 percent apart). K3 (`wip/07-k3` c6cd0b1, 387K): items 1 to 4 and 6 (the gantry on
the H7 with every channel number kept, the LSM6DSO on I2C1 at 0x6A read each tick, the load amplifier on frame channel
0 at 80 Hz with 429497 counts per kilogram, the builder's bus and frame defines, FW-060, FW-061, BLD-043); suite status
unchanged; G6 under ruling 16. Landing 3 merged into it (36012d4); K3b (fresh, 0e53e04, 227K): the baseline regenerated once (99 entries, no
status change; only G6 `lift_stopped` 209.06 to 210.16 mm and `set_down` in the eighth digit, the 80 Hz conversions
and a one-tick delay), the run-twice test with two `bus_corrupt` windows (byte-identical archives, the windows'
patterns differ), archives +3.5 to +4.0 percent; one acceptance failure left, `test_phy_023` (G1's noisy slow-path
reference changes no dataset now that the load amplifier's noise no longer reaches a recorded ADC pin). K3 review (Fable,
203K): accept with fixes; K3's own diff checks out (pins, the IMU's registers and factors, 429496.73 counts per kilogram, the
builder macros, the baseline entry by entry). Majors, both older than K3: joint sensors (encoders, limit switches) never
receive noise, delay or sample rate (`core_wiring.py` never called `_fidelity` for them, so `test_phy_023`'s encoder and
switch noise was always dead); the coupling digest leaves out the bus and frame fields (ruling 20). Audit (Sonnet, 43K):
one style minor. For the owner on ruling 16: the 21.1 cm bound was itself rounded down from its own worst case 21.118 cm
(ruling 35), and K3's 21.25 cm counts two 80 Hz samplers where the HX711 is the only one (one sampler: 112.8 ms,
21.13 cm). K3c (fresh, 208K; a9d6820, 2e5859e, 8a308d3): joint sensors now receive noise, delay and rate (no shipped value
moves: G1 and G3 identical); `test_phy_023` passes with its assert naming the datasets that must differ, the two paths
equal on every dataset with noise on; the digest's bus and frame fields (ruling 20; the writer added `peripheral_epoch`
and `peripheral_reset_cause` too, for the owner), the 99 digests regenerated with 0 measured values moved; the
run-twice counts asserted within five sigma; minors. Re-review (fresh, 109K): accept. Landing 4 (`wip/07-land4` e2c76ef = round head +
K3, K3b, K3c): local lint set, mypy (CI scope), firmware host 139 of 139, both presets 0 warnings; CI green on all nine jobs; merged.
K4 done (`wip/07-k4` 747d318, 8f58383, 55cd45a; 417K): the prediction committed first (L 0.37 m, gain L omega_0 for
zeta 0.5, the Coulomb decrement and a linear tail; theta_0 measured on G12: x 0.0124, y 0.0052, E-stop 0.0477 rad; the
x settle predicted 0.145 s); measured: G12 `move_settle_x` 5.159 s (fail) to 0 s, back in the band about 0.2 s after
arrival (formula 0.21 s); ACC-026 split, the move half converted with FW-033, the E-stop half a strict expected failure
(the rail cut: the swing keeps only the scheme's loss, about 1232 s; a gantry-team row); two deviations recorded (rate
feedback only after each axis's profile ends; a hold hand-over for G16); the baseline regenerated, one status change.
One acceptance failure left: G7's efficiency-loss share now 0.0648 against ruling 20's recorded 0.052 plus or minus
0.01 (the policy moves the cart after G7's moves): to re-derive spec first. Review (Fable, 238K): accept with fixes, not to land before a fix
round; the prediction re-derives and nothing was tuned; G12's settle is real (0.206 s after arrival against 0.21 s);
majors: the policy excites the hook's 32.5 Hz mode, which swamps the gyroscope (the achieved damping falls to 0.12 to
0.14 of the gain; the tail misses the law: 1.3e-3 rad 5 s after arrival against at most 5.6e-4 within about 1 s); the
offset can carry the cart past the travel end (up to 0.59 mm, resting 0.2 mm past); no rejection of the gyroscope's
zero-rate offset (ruling 23); G7's cause misstated (rulings 24, 25). Audit (Sonnet, 59K): one minor. K4b (fresh,
332K; 9359f2c, d74d380): the saturated loop drove the hook's mode (0.004 rad/s without the rate feedback, up to 0.167
with it): two 32 ms low-pass stages, a dated re-prediction written before the filtered policy ran, the measured tail
following it (0.0125, 0.0060, 0.0007, 0.0003 rad against 0.0125, 0.0056, 0.0008, 0.0005); the travel ends capped
(offsets 0 to 13 mm both ends); a 1 dps offset learned (ruling 23, the catalog field default 0); G7's cause confirmed
(0.05197 with the policy compiled out), G7 scored at 34 s, its share 0.05962 plus or minus 0.01 in `phy.md`; the
baseline regenerated, no status moved. Re-review (Fable): the four majors fixed; a new major: the policy never
comes to rest in G12 (both axes still stepping 6 to 7.5 s after arrival; a 3.0 Hz component of the hook's rate the swing
angle lacks, inside the filter's pass band, and 32.5 Hz residual peaks of 4084 microrad/s keep the filtered rate past
the deadband on 41 to 66 percent of ticks; present in K4's record too; the fw.md row compared an rms with the deadband);
six minors. K4c (fresh, `m4-k4c.md`): diagnose the 3 Hz component with a gain-0 run, fix, each axis's time to rest
asserted, the minors. Done (firmware-builder, 293K, 85 calls; 76c4cba prediction alone, 5f0e3c0, 7c6031c, ab1149f; pushed): the 3 Hz is the payload box pitching on its rope attachment (two-link model 2.9552 Hz, measured 2.954), present with the rate gain at 0; a notch at 2.955 Hz ahead of the low-pass stages and the hold reading a third stage outside the loop; every axis of G12 and G16 at rest within the law's hold plus one period (acceptance tests); the pass rule 0.12; the offset limited to 3 dps with event 10; baseline 27 values moved, causes in the gantry README; G7's share 0.06267 re-recorded. Re-review (the K4b re-reviewer resumed, 237K, 18 calls): accept. The pitch reproduces on three records (2.951 to 2.961 Hz, hook over payload -0.17); rest inside the bound on fresh records; the rest test fails on K4b's firmware; notch off, gate off and limit off each fail their own host test; 26 baseline values moved, not 27, each caused as stated; the mypy errors are outside CI's scope and predate K4. Notes: the tail test's premise now asserted (landing fix); G7's share centre has drifted 0.052 -> 0.0627 in three re-recordings, more than its 0.01 half-width, and the stated cause is not probed apart; G12 y keeps 0.0007 rad of swing once held, by design. Rulings 28 and 29. Landing 8 (`wip/07-land8` = landing 6 + K4 to K4c) built: the baseline regenerated whole once on the merge (R2d's digests and K4c's values were regenerated on different bases; every status, value and worst time as K4c's, all 99 digests changed); K4b and K4c audited (Sonnet): no finding. CI on 364ef53: C++ and Python green, `firmware-windows` failed (`std::clamp` without `<algorithm>` in the sway host test, MSVC); fixed at 9585e52; there the python jobs failed on a stale traceability matrix (the include shifted the C++ test's lines; the coordinator did not re-run the check after a one-line test edit); landing 8 lands through landing 9, whose merge regenerated the matrix (its python jobs green). The K4 line has cost about 1.6M so far (K4, its review, K4b, the re-review). The plan's first estimate, as written: the anti-sway policy, predicted first (saturated rate feedback
acts as Coulomb friction on the swing, 4 a_max / g = 0.0204 rad per cycle at 0.05 m/s^2: about 1.7 cycles, 2.1 s from
0.045 rad into the 0.01 rad band); the E-stop half of ACC-026 cannot be met by any firmware (the motor rail is cut).
Disk: 6.3 GB free at one point (four worktrees building and 12 GB of finished probe runs in the coordinator's
scratchpad); cleaned to 25 GB.
R1b done (`wip/07-r1b` c49f19a, 308K): the blocks from the header, I2C1 through the mailbox (FW-050, FW-051), the
HX711 frames (FW-052, 27 pulses in 54 microseconds), `chips/stm32h7/chip.yaml` validated; a Renode probe shows the
mailbox and frames working on the overlay models. Reviewed with K3 (ruling 10); it lands after the K1, K2, K2b group.
For R2: the bus index, frame channel and I2C clock are compile-time settings (`MECHSIM_H7_I2C_BUS`,
`MECHSIM_H7_FRAME_CHANNEL`, `MECHSIM_H7_I2C_HZ`); the counter pins' Renode handle form to confirm; the brownout
threshold 1.58 V marked to check with the SVD item; the contract-error flag (ruling 11) once K2b adds it. Found and sized by the review, for E12c's approximation lines and the owner: the DEFAULT
tier's first-order contact activation gives a one-step energy rise on entry (points entering during a step carry
no force that step; at most w K_n (h u)^2 / 2 per point, K_n h^2 / m_eff of the approach energy: 3.86 of
K_n delta^2 / 2 on a 0.05 kg flush landing, none at 0.5 kg or at 0.25 ms; with the gantry's K_n 1e5 N/m and 1 ms it
matters for m_eff below about 0.1 kg; the rated payload about 2 percent of its impact energy for one step).
R1b after K2: I2C1 and the HX711 on the 3.0 fields, the
blocks' declarations from the header, `chips/stm32h7/chip.yaml` on K1's schema. The owner also asked for milestone 5's plan once milestone 4 finishes.

Round 6 (milestone 4, first of two rounds) ran on `round/06-milestone-4`, cut 2026-12-08 at bea459b (main at
d619725 plus the hands-on test branch's documentation commit and the plan commit). Plan of record
`docs/briefs/round-06/plan.md` (signed off 2026-12-08: milestone 4 over rounds 6 and 7; the owner's ten rulings are
in it; push permission for `round/**` and `wip/**`; no usage limit; implementation in cloud sessions with testing
through the GitHub workflows, W-09). The hands-on test (`wip/06-human-test`) is the owner's to order and gates
nothing. Briefs of record in `docs/briefs/round-06/`; worktrees `../MechatronicsSimulator-06-<letter>`.

Landed on the round branch: A1 (acacf91: 19 milestone 4 spec rows with strict stubs); C1 (c399e38: close-out,
Python); landing 1 (5a7b665, 2026-12-09: the integration branch `wip/06-land1`, verified at 6518ef0 by all three
workflows, every job green): V (CI short path for `wip/**`, superseded runs cancelled on `wip/**`, bookkeeping
pushes skip CI, ctest at four jobs, pytest-xdist on all three Python jobs, the host build cache lock, the
content-keyed run cache; TST-045 to 047), U (URDF import, ACC-035 converted), F (FEA load-case export and result
import, INT-032 to 035), A2 (ADR 0017 and ADR 0018, Proposed), B1 with B1b (bearing life, bearing and fastener grade
data, the ISO 281 and ISO 76 equivalent loads; LIB-038, 039, DES-054), C2 (stall on any loss of synchronism, the
payload named by the document), G with D1 (imports through the facade, FAC-021, 022; a run's files from the run's own
folders), B2 (build-time design rules, INT-014, 015, 017, 018, 038), L1 (integration fixes found by CI on the merged
head: one stale stall expectation, one tier 1 fixture, the facade's writes as bytes and path confinement on
Windows). Landing 2 (39cd9c2, 2026-12-09 04:05 UTC: `wip/06-land2` verified at
2c4b62d by all three workflows, every job green): P2a (payload digest in C++, block recording, the Windows debug
`long` label), I6 with I6b (tier 2 buckling collapse and fastener break, INT-029, INT-030; `set_weld_gains`), E10
with E10c (efficiency loss as a torque in one shared re-solve, ENG-056; the loss-energy bound line), and two
integration fixes (the tier 2 test documents' `rope_payloads` key; the traceability matrix). Measured on CI at
2c4b62d: Python fast 5 min (Linux) and 6 min (Windows), long tier 21 min, Windows C++ short path 17 min, clang 36
min, g++ 50 min. Landing 3 (2026-12-09 04:25 UTC: `wip/06-land3` verified at 4caca24 by all
three workflows, every job green, the new `python-browser` job among them): B3 with B3b and B3c (the clearance
design rule, INT-016; B2's five minors), W (the browser client driven by Chromium against `mechsim serve`, 20
tests; the pause readout and favicon fixes; INV-020 pins four jobs). Landing 4 (5f3f5e6, 2026-12-09 13:20 UTC: `wip/06-land4` verified at 79f1e3e
by all three workflows, every job green): Y with Yb and Yc (the Python slow path, LIB-009, KER-019, SIG-030;
signal-layer tier additivity, SIG-031; `signals.slow_path`), E12a with E12a2 (the generalized-alpha tier, smooth
part, ENG-055: the scheme, bilateral rows, Free joints by the SE(3) exponential; refuses every other element by
name), C4 with C4b and C4c (the carried-load check over the travel and through the moment channel, ENG-052), E14
with E14b and E14c (the face-contact manifold for boxes and hulls, ENG-016; contact friction with a frozen rate,
ENG-020; hulls capped at 64 vertices), E11 with E11b to E11e (the static start, ENG-054, TST-048: an opt-in
option, landed with its measured range and limits stated, ruling 34), and three integration fixes (two test
expectations; a compiler-dependent EPA test). Landing 5 (f8756df, 2026-12-09 17:05 UTC: `wip/06-land5` verified at 0f345fa by all three workflows,
every job green): E15 with E15b (a consistent Free-joint update on the default tier, ENG-011: the linear velocity
transported by the step's rotation, the position moved with the end rotation; shipped statuses unchanged), E11f
with E11g (the static start's neutrality in the constrained tangent, ENG-054: G16 from 1 to 20 kg in 9 to 14
solves with the undriven axes unmoved; fit for X1 at the rated and overload loads). Landing 6 (589f5cd, 2026-12-09 20:35 UTC: `wip/06-land6` verified at 561432e by all three workflows,
every job green): E13 with E13b and E13c (air drag, ENG-053, DES-048, DES-049, BLD-042, TST-050; every default
coefficient, Reynolds range and the rope diameter labelled placeholder, not sourced), M1 with M1b (line endings
in every file writer through one helper, INV-021; the `long` label rule, TST-049; the I6 tolerance's derivation),
A3 with A3b and A3c (ADR 0019, the Renode transport, Proposed), and two integration fixes. Landing 7 (2026-12-09 21:25 UTC: `wip/06-land7` verified at 4f1130b by all three workflows, every job
green): P2b with P2c (the default tier's step cost: kinematics, rows and H memoised per state, factorisations
reused when their matrix is unchanged, the adapter forwarding the factored solve; G3's step 4.69 M to 3.13 M
instructions, recordings byte-identical; three slow tests labelled `long`). Reports filed since: B4, `report-g16-light.md`. Reports filed: S, T, P1. Measured on the new CI at 6518ef0: Python fast tier 10 min (Linux) and 7 min
(Windows), long tier 47 min, Windows C++ on the short path 14 min, clang 35 min, g++ 43 min.

Landing 8 (2026-12-10 00:10 UTC, f2f9ecd; wip/06-land8 df7687b, all nine CI jobs green): E16 with E16b (a carried
couple split by the lever rule between the stations X_m = m l; integrity's carried-moment reads from the nearest
clean samples each side of the foot in both tiers; rulings 42, 43). Landing 9 (2026-12-10, bc1ab0f; wip/06-x1 ffd5514, all nine CI jobs
green, the round head differs from it only in docs): the X1 series (X1a, X1a2, X1b 245caa7, the review's spec fixes
3b34e62, three stale unit expectations ffd5514): every gantry case on the static start from 2 ms, air, the 3 cm
hang point, release reference designs, G15 on the continuum's peak (ruling 44), the mirror case, ACC-045 converted,
the baseline regenerated whole (30 entries moved, no status change). Coordinator's lesson: a brief that edits a
shipped design runs the whole unit tier once (three unit tests read the gantry design; the filtered runs missed
them). In flight: the round 6 gate (briefs `gate-*.md`, `review-round6-gate.md`, `evidence-criteria-3-4.md`). E12b with three fix
rounds (wip/06-e12b 980607f, pushed, PARKED: the tier's step frame for Free joints, positions over every active row,
the bias re-evaluated at the coupled end state on steps with an active row, the active set re-read after that
correction, the coupled factors reused; reviewed through 83c44cb, the last round unreviewed; about 5 times the
default tier's step cost with contacts active; one test red on purpose, U10, and one case without an upper bound at
1 ms: both wait for the owner, rulings 38 and 39; the branch does not land and E12b2 and E12c do not start before
they are ruled). Owed small items, for a follow-up: a closed-form sphere-drop oracle for the contact entry energy
(E15b re-review); the stepper reading a pose change without motion as speed (ruling 37); a cylinder-cap manifold;
the static start on side-loaded ropes; `-ffp-contract=off` stated as a compile option; the transmission tiers on the
builder side (ruling 27); a tip-over tilt-angle form (report B4); the line-ending sweep of test fixtures (M1). The
container restarted four times (about 23:15, 00:50, 02:27 and 04:31 UTC; running writers are resumed); files and
branches survived, background runs did not. Coordinator's lesson of record: after any edit on an integration head, run `python3
tools/traceability.py` and the C++ tests of the package touched before pushing (landing 2 lost two CI cycles to
that).

Results of record so far. E10: G7 `hook_held` and G9 `load_held` 1.847 to 2.2385 mm (predicted 2.25; the bridge held
2.177, a 3 percent difference recorded as open); 31 of 99 baseline entries moved, no status changed. B1 on G15:
rated lives x 7.37e9, y 6.88e12, lift 5.7e16 revolutions; static factors 10.2, 39.8, 1109; the x wheels carry about
85 N peak axial each. B2: tip-over reads -0.052 m on the gantry as modelled (two in-line posts, no feet), shipped at
`warn`; support spacing 12.5 against 20 on both rails; the four default rule limits are placeholders, not sourced.
C2: stall events now appear where steps are lost in motion (G16's undersized lift 58, G10 one); no baseline value
moved. P2a: G3 about 51 s to 14 to 20 s on the container, archives byte-identical; 17 engine tests labelled `long`
(left out on Windows debug only). I6: the bracket-and-block sag 2.4849e-7 and 4.8704e-7 m match the derivation; the
collapse window is pinned at 0.98721 (pinned), 0.99679 (cantilever) and 0.94964 (clamped, N = 8) of the Euler load.
B3 (not yet reviewed): the gantry's least clearances are frame/lift_carriage 0.0100 m, rail_x/y_motor_shaft 0.0284 m,
frame/y_motor_shaft 0.0291 m, rail_x/lift_carriage 0.0447 m, frame/rail_y 0.0539 m, none flagged at 0 m; the hook's
seven pairs are not judged (its swing joint has no limit); accepted after two fix rounds (the cylinder's support
function was wrong off-axis; near-contact stalls now read as overlap below about 1e-6 of the pair's size; not-judged
pairs print a line; contact exclusions are read; world shapes are not judged, stated). W: 20 browser tests in about
35 s against a real `mechsim serve`; two client defects found and fixed (the readout said "playing" after Pause; a
favicon 404 logged a console error every session); the `python-browser` job passed on GitHub in 3 minutes. B4
(read-only research, `report-b4.md`): only the 10 degree tilt stability test and the ISO 13854 gaps were read at
source; span and cantilever ratios are citable from a concrete code only; no V-wheel misalignment source; no design
clearance source.

Waiting for the owner (planned default applies meanwhile): the STM32 part (default the H7 reference platform; the
team's NUCLEO-G474RE has no Renode platform); STEP import (default: out until ruled; the spike recommends an optional
extra); ADR 0017 and ADR 0018 (Proposed; look first at the energy oracle by force class, `rho_inf` fixed at 0.5, and
TR-BDF2 as the alternative at fair rules); the contract changes of C2 (neutral `Rope.payload`, the engine document's
required `rope_payloads`), G (two protocol request kinds, version kept at 1, one sentence added to ADR 0015) and V
(INV-020's pinned pytest lines), I6 (the engine's `set_weld_gains`; an amendment to ADR 0010 for the two tier 2
modes); W (INV-020 pins a fourth job); the gantry findings (anchored or free-standing frame; the x wheels' axial load; a
swing limit for the hook; the 0.0100 m gap between the frame and the lift carriage against a 25 mm finger gap;
the belts at tier `rigid` with a compliant-tier override, ruling 27).
Rows a later brief must edit, from A1's review: ENG-003 and PHY-031 for ENG-055 (E12); `lib.md` "IMU interface",
`sig.md` "IMU model", `des.md` peripheral-mode note and DES-029 for LIB-036, DES-052, DES-053 (K1, K2); ACC-026's
tolerance text for ENG-053 (X1); LIB-020 rope diameter for BLD-042 (E13). Round 5's record follows.

Round 5 (milestone 3) ran on `round/05-milestone-3`, cut from main at cf5c74f on 2026-11-11 (round 4 merged by
PR #6). Plan of record `docs/briefs/round-05/plan.md` (signed off 2026-11-11, with the owner's amendment: milestone
3 retires MuJoCo in favour of the own C++ engine). Landed on the round branch: A (ADR 0016), M+D (f85803d), R
(163ad24), I1 (dafaa6c), E3 (bef4841: engine contact, members, ropes, mid-run changes, bindings, clamped far end;
ctest debug-sanitize 426, Python 4252 passed and 130 xfail), N with its fix rounds N2 and N2b (30e8fd9: the native
adapter over the own engine, opt-in through the run-configuration field `physics.adapter`, default `mujoco`; G3
and P1 pass on it with flexible rails, beam references within 2 percent; ctest debug-sanitize 454, Python 4320
passed and 117 xfail). E4 (a04a371: engine joint limits, joint friction, additive
per-step joint drive, zero-stretch coupling fix; ctest debug-sanitize 491, Python 4325 passed and 115 xfail). N3 (the adapter on the engine's limits, friction and drive; Python
4340 passed), I2 with its fix round I2b (bb27093: tier 1 integrity party, tier 2 yield and rope snap, end reason
`integrity_halt`; ctest debug-sanitize 526, Python 4377 passed and 107 xfail). E5 (regularised efficiency switch, screw lock
row), N4 (17f3d18: adapter follow-up, run-time mode lines, substep rest interpolation, node pose series; ctest
debug-sanitize 545, Python 4387 passed and 107 xfail). X1b with its fix round X1c (e83666a: structural acceptance
on native, node-pose deflection; ctest debug-sanitize 546, Python 4461 passed and 100 xfail). The integration branch `wip/05-x1a` landed (66ffb18, 2026-11-14;
verified there at ctest debug-sanitize 613, Python 4698 passed and 100 xfail, lint, format, types and imports
clean): the gantry on native with flexible rails that carry their carriages, the payload on its rope, G12 and G15
(recorded, not passed: rulings 64, 81, 82); the lift jump fix (E6, ruling 66); the moving load on a flexible member
(E7 to E7g, ENG-052; rulings 63, 65, 67 to 70, 73, 74, 76, 77); integrity from node springs with the exact carried
moment, case fields for the design load and the evaluation start, not-valid results, fatigue by damage (I3 to I5d;
rulings 71, 72, 75, 79); structural damping as design data (D2 to D2d, X1h; rulings 78, 80). X2 (the suite on native by default, G16, one batch, the retirement check; X2 to X2h, N5, B3, E8; rulings 83 to 97)
landed at 66d8b26 on 2026-11-14: verified on the branch at ctest debug-sanitize 622 of 622, Python 4722 passed and 89
xfail in the fast tier (874 s), 36 passed and 4 xfail in the long-run tier (3558 s), lint, format, types and imports
clean; invariant audit clean. The native adapter is the default; the rope taut-set rule (E8) is in the engine; the
misses of record against the bridge are the four G10 entries; G12 and G15 are recorded, not passed (rulings 64, 81,
82). The gate passed with owner confirmations on 2026-11-15 (gate report below; decisions 1b, 2a, batch confirmed,
decision 4 on gantry placeholders). X2i landed at 04df6df (G10 explained from both archives, E9 bounded and
published; rulings 100, 101; verified: ctest debug-sanitize 625 of 625, Python 4723 passed and 89 xfail fast, 37
passed and 4 xfail long, lints clean). GV with GV2 landed at 08cc419 (real, datasheet-backed components in the gantry's slots; rulings 98, 99, 102,
103; verified on the branch: ctest debug-sanitize 622 of 622, Python 4723 passed and 89 xfail fast after the two round-trip
fixes, 38 passed and 2 xfail long, lints clean). RM landed at 29a41d0 on 2026-11-16: MuJoCo retired (ADR 0004 close, owner decision 1b; rulings 104, 105); the final
verification on the merged head: ctest debug-sanitize 525 of 525 (without the reference label, W-08), firmware host 92, Python
4630 passed and 88 xfail fast, 38 passed and 2 xfail long, lints and the import checker clean. Round 5's briefs are all landed.
CI on the landing commit 3e1cd90: green on all three workflows and every job, confirmed 2026-11-17 (the cpp run took
2 h 37 min, the Windows debug test step 2 h 18 min; noted under Next item 2). Round closed at d7c4c5f (cost rows
archived: 150 rows, about 19.9M tokens; contract files swept; this queue); the owner confirmed every close item on
2026-11-17 and ruled the milestone 4 questions (M4-1 to M4-9, below the gate report).
PR #7 merged 2026-11-18 at d619725 (merge commit). The owner's hands-on test runs on `wip/06-human-test`, cut from
that head, with `docs/human-test.md` as the instructions; its findings feed the round 6 plan. Briefs of record
in `docs/briefs/round-05/`; worktrees `../MechatronicsSimulator-05-<letter>`. Round 4's rulings and gate report
are below for reference; round 4's cost rows are in `docs/cost-log-archive.md`.

## Milestone 7 gate report (round 10, coordinator, 2026-12-23)

Fable gate review at a723669 (the code of 304790c; `docs/briefs/round-10/review-round10-gate.md`): **pass with owner
confirmations**, nothing in the code blocks the merge. CI green on every job of the four workflows at 304790c (cpp
51292310996, python 51292311055, emulated 51292310951, firmware 51292310985). Reference tier (reference-validator, from CI's
logs and artifacts): no failure; C++ 910 of 910 on g++ and clang under the sanitizers and release, 875 of 875 on Windows;
Python 7077 passed on Linux and on Windows, long tier 80, reference step 375, `python-cad` 48; Renode 35 C++ and 13 Python,
CTL-015 26 of 26 pins equal on each of G1 to G4, the worst tick G12 4400 of 5120 cycles. Misses, all recorded and on the
decision list: ENG-029 on G15 and S1_settle, LIB-022 at each curve's last speed. The four-bar meets its closed form to 1.4e-15 rad;
the stepper is within 6.6 % and 0.23 % of its two curves at the other speeds. Not printed by CI, so shown only by the tests
passing: the INV-022 digests, REC-029's level.
Opus invariant audit of the round (`git diff b5f3993 a723669`): every invariant holds, invariant tier 734 passed; findings: eight
rows without their "proposed" mark, a report test counted as ENG-029's evidence, three stale texts, all fixed on the close.

What version 1 can do, as shown and no further:
- A design file describes open chains and closed loops (one closure per loop, ADR 0021), belts, screws, gears, ropes and
  flexible members, and free play in a revolute, prismatic or planar joint.
- The gantry (G1 to G16) and the arm (A1 to A9) run as batches with a report; the gantry's G12 settle and swing rows
  (ACC-025, ACC-026) fail by record until the gantry team sets limits.
- The same design, case, seed and mode give the same recording on one platform and build among x86-64 CPUs with FMA and AVX2;
  a run records its CPU level (REC-029).
- The gate reviewer built a new motorised design by hand outside the repository: it validated, ran and scored. Common mistakes
  are found late and in words a user cannot act on (decision 4).
- Acceptance criteria: 1, 2, 5 and 6 met; 4 as rewritten; 3 in part (ACC-038 open).

The gate's rule, "a real test, a ruling, or a named debtor", holds once the owner answers decisions 1, 2, 3, 9, 10 and C2.
Without a passing test then: ACC-025, ACC-026 (gantry team), PHY-024 (ruling 83), CTL-023, VIE-013, VIE-018, VIE-019
(roadmap), and what those answers leave open.

Two errors of the coordinator's, both found by review: B1's brief let a joint's damper pull its flank back (up to 5.7 times too
fast on the second-order tier), and BLD-047's first test broke another test's count. Both fixed before landing 6.

Cost: about 7.2M tokens over 45 rows, the close included, against the plan's 3.2M to 6M, central 4.2M: 1.7 times the central.
Fresh writers cost what was planned (median 217K against 247K); the overrun is reviews (six fresh Fable reviews, median 252K
against 181K), fix rounds (about 100K against 54K) and Sonnet audits (96K against 43K), plus V5, V6 and the second review of
B1, none of them in the plan.

### Owner answers, milestone 8 gate (2026-12-24)

"Defaults, close and PR": every recommendation of `docs/briefs/round-11/gate-decisions.md` taken, every item to confirm confirmed.

| # | Ruling | Where it is applied |
|---|---|---|
| 1 | One rule for post-run checks stays; a criterion can read a tool's rated load (`rated_load:<tool>`) | Next milestone |
| 2 | `validate` warns of the silent mistakes the files show, and does not refuse | Next milestone |
| 3 | One module for the rules `validate` and the run share, the include rule and the rope beside an open value with it; a type's mistakes in one pass; no baseline `pass` or `fail` replaced by `not_run` | Next milestone, one brief |
| 4 | The report's approximation lines in plain words, the detail kept in the archive | Next milestone |
| 5 | A second digest over everything beside the design, in report and baseline; `integrity.yaml`, overrides, STEP files and hulls in the archive | Next milestone |
| 6 | The forces of welds, contacts and drag in recorded reactions corrected, stored recordings re-recorded once | Next milestone, engine |
| 7 | The false rope snap, and the taut set on a turning body | Next milestone, engine, beside 6 |
| 8 | The impact check judges the rise over a time, not over one step | Next milestone, with 6. Done in round 12 (brief M9-R2, cdaa97a): `rise_time`, the gantry's 20 ms a placeholder; G7's and G9's catches judged, G12's E-stop flagged |

The contracts (ACC-055, DES-058 to DES-060, FAC-010, FAC-024, FW-072, LIB-007, LIB-008, LIB-034, REC-030, SCO-008, TST-009, TST-027, TST-030, TST-045), the changed behaviours
and the tolerances C1 to C3 are accepted. The marks "proposed, brief M8-..." carry the owner's date from landing 6. A tolerance is a current value, changeable by a reviewed spec edit.

### Owner answers, milestone 7 gate (2026-12-23)

"Defaults, close and PR": every recommendation of `gate-decisions.md` taken, every item to confirm confirmed.

| # | Ruling | Where it is applied |
|---|---|---|
| 1 | ENG-029's floor of 1 holds for a case at the 1 ms step whose payload does not hang on a rope; the others are reported | ENG-029, `test_eng_stubs.py` (the case files say which); the rope's speed a candidate, carried |
| 2 | The stepper model's range: 16 microsteps or finer, below the curve's last speed | LIB-022, lib.md rows; the last-speed tests now state the limit; the report line outside the range is round 11's |
| 3 | LIB-008 stands and is fixed | Round 11 |
| 4 | The checks at `validate` and a design guide | Round 11, first |
| 5 | A component's mass is in no body's | BLD-047; the tool test now holds it |
| 6 | The gantry team names the hook; a rating check is added | `docs/gantry-team-inputs.md`; the check round 11 |
| 7 | `--write-baseline` refuses a design that does not load | Round 11 |
| 8 | The design file's text out of INV-022's digest | Round 11 |
| 9 | INV-010 and INV-016 withdrawn, in force as rulings R-18 and T3; INV-018 reworded | inv.md; the three stubs gone |
| 10 | LIB-021 asks a test of the types a run reads | lib.md, `test_lib_stubs.py` |

Joint backlash (ADR 0003 and ADR 0017 amendments, row 59), ADR 0021 (row 58), the contracts and C1 to C6 accepted. C1 is
asserted now (ACC-034: at most 0.15 % against 2 %, `ACC_034`). C2, ACC-038, stays an expected failure. As in the milestone 6
gate, a tolerance is a current value, changeable by a reviewed spec edit (`docs/spec/README.md`, "Changing a tolerance").

The simple beam's case (0.25 ms step) held the floor before the ruling and is now reported only, by the ruling's words; the
decision list did not name it, the owner was told on 2026-12-23. The items listed there "for information" carry the owner's
date as well. Stage review of the landing (Fable, 026c5f1): accept with wording fixes, applied.

## Milestone 6 gate report (round 9, coordinator, 2026-12-22)

Fable gate review at b953968 (`docs/briefs/round-09/review-round9-gate.md`): **pass with owner confirmations**, no code
defect. Its fixes are at 8614787, green on every job of the four workflows (cpp 50982204379, python 50982204359, emulated
50982204390, firmware 50982204406): C++ 881 of 881 on g++ and clang under the sanitizers and release, 846 of 846 on
Windows; Python fast tier 6093 passed on Linux and on Windows, long tier 56, `python-cad` 48; Renode 35 C++ and 7 Python,
CTL-015 26 of 26 pins equal on each of G1 to G4. Reference tier (reference-validator, on the code of 16c7adc): no miss; g++ and clang print the same
values but for one round-off difference (`report-r1.md`). Opus invariant audit of the round: every invariant holds, 1 major and 3 minor findings, all
fixed by M6-D2 (review: accept with fixes; fixed).

The claim, as shown and no further:
- Recordings repeat across the kernels numpy and OpenBLAS pick by CPU, on one platform, build and commit, among x86-64
  CPUs with FMA and AVX2 (INV-023: the archive and every file beside it). Not shown: a CPU without them (glibc's own
  variants, about 7 calls in 10,000 differ in the last bit; the arm's A3 moves), the MSVC runtime, the engine's Eigen
  solves from 32 allowed angles.
- The emulated chip's facts are data (DES-052) and a binding off its pin's line is refused (CTL-039). Assumptions of the
  H7 are left in C++ (carry list).
- Native and emulated runs of G1 to G4 record equal pins row for row (CTL-015), with `home` past the startup hold.
- FW-035 and FW-070 are instruction counts on Renode: 3872 cycles stand for 6050 instructions, so above 1.06 real cycles
  per instruction the arm's worst path would exceed the 6400-cycle bound of a real H7. Only the board can settle it.

Blocking items of the review: CI green on the final head; the libm limit stated (Decisions row 55, invariant 4 in the root
`CLAUDE.md`, the M6 row) until the owner rules; ADR 0017's round 9 amendment brought up to M6-D2; `docs/milestones.md`.
All done on landing 6 and the close, CI as above. Also done: FW-062's back-off sentence (the lower stop's case), CTL-015
refusing archives without a pin, the cells of INT-013, INT-032, INT-034 (confirmed 2026-12-12), DES-018 and DES-022 (with
ADR 0020).

Scope: every row of the plan's table done (determinism, chip as data, STEP hulls, the runner's mass change, the arm
firmware's lows and FW-070, the reference evidence). Carry: `docs/milestones.md`, "After milestone 6".

Cost: about 3.8M over 31 rows, the close included (one fix round's tokens not known), against the plan's 2.8M to 6M,
central 3.6M: 1.1 times the central. Unplanned: M6-D2 with its review (411K), from the gate audit.

### Owner confirmations for the milestone 6 gate (all confirmed at the default 2026-12-23)

1. Identical recordings on older CPUs (Decisions row 55): (A) one fixed math library linked into the core and used by the
   Python build, 0.6M to 0.9M tokens, every digest and the baselines move once, the only option that makes row 55 true on
   every x86-64 CPU and across a C library update; (B) row 55 narrowed to "platform, build and x86-64 feature level", about
   0.15M: the run records the level and warns below it, and a stored digest is not compared there (planned default,
   recommended by the reviewer and the coordinator).
2. ADR 0017's round 9 amendment (no kernel pin; M6-D1, M6-D2) and ADR 0020's round 9 amendment (hulls hashed, unit
   required).
3. Contracts: hull entries `{file, sha256}` and the `# mechsim hull, unit: m` line (old entries refused); the native
   document's `fixed_payloads`; the chip `emulation` block and `schemas/chip.json`; CTL-039's refusals;
   `mechsim._core.constrained_deflection` and `constrained_lowest_eigenvalue`, and a build that solves a chain needing the
   extension; INV-022 requiring its digest on Windows too, INV-023; the workflows (the OpenBLAS pin dropped,
   `MECHSIM_REQUIRE_DEFAULT_TIER_DIGEST` on `python-windows`, `-rsP` on the cad job).
4. Tolerances (T4). No cell below is changed until ruled; planned default: every value as listed.

   | Rows | Value to confirm | What the tests assert today |
   |---|---|---|
   | INT-005, INT-007, INT-008, INT-010, INT-011, INT-012 | 1e-9 relative | the same (INT-007's effective length factor 1e-4 absolute) |
   | INT-004 | the rows of INT-005 to INT-012 | those rows' tests |
   | ENG-019 | 1e-9 m depth, 1e-6 rad normal, 1e-12 for closed forms | the same |
   | ENG-021 | 1 % penetration and slide acceleration, no motion above 1e-6 m after 1 s | the same |
   | ENG-024 | drift threshold 1e-6 m and 1e-6 rad | the same, the engine's defaults |
   | ENG-042 | 5 % of the critical load | tighter: 1e-6 of the discrete chain's load, 2 % of Euler's |
   | BLD-015, BLD-016, LIB-032 | 2 % of the closed form at 8 segments | the same (BLD-017 states it already) |
   | BLD-019 | 2 % on frequency, 1e-6 on deflection | the same (measured -0.55 %, 1e-9) |
   | INT-009, PHY-009, SCO-023 | "n/a": withdrawn, behaviour only, case data | no number |
   | ACC-034, ENG-029, LIB-022 | stay open: no test asserts a number | printed only; stubs |

5. Process: the gantry baseline regenerated whole (no status moved); four of G1's bearing peak times, tied, read 1 ms
   later (coordinator's ruling); the CTL-015 change reviewed at the gate, not at a stage review; landings 1 and 3 superseded;
   the `wip/09-*` branches left on GitHub (this environment cannot delete remote branches).

### Owner answers (2026-12-23)

"Accept defaults, but make sure tolerances are changeable if needed." Items 1 to 5 confirmed at their defaults: 1 option B
(row 55 narrowed; the warning is the next round's), 2 both amendments accepted, 3 the contracts, 4 every value of the table,
5 the process items.

The condition on item 4: the values are current, not frozen. Each accepted number is now one named constant, by row
(`tests/reference/spec_tolerances.py`, `core/engine/tests/spec_tolerances.hpp`), `tests/invariant/test_spec_tolerances.py`
fails while a constant and its spec cell differ, and `docs/spec/README.md`, "Changing a tolerance", gives the steps. No
value moved but one: INT-007's effective length factor was compared with a rounded 0.6992 within 1e-4, and is now compared
with the root of tan(x) = x within the row's 1e-9. The test of ENG-042 now also asserts the row's 5 %.

Not in the table given to the owner, found while recording it: the cells of INT-006, ENG-020, ACC-037, ACC-039 to ACC-043,
PHY-021 and PHY-024 still read "proposed". They stay so until the owner rules on them. Every other row's number is still
written in its own tests, not in the two files.

## Milestone 5 gate report (round 8, coordinator, 2026-12-18)

Fable gate review at 090019d (code of 6869547; CI green on every job of the four workflows: cpp 50291813143, python
50291813142, emulated 50291813186, firmware 50291813188; `docs/briefs/round-08/review-round8-gate.md`): **pass with
owner confirmations**, no code blocker. Reference tier (reference-validator, from CI's logs and the new `LastTest.log`
artifacts and `-rP` step): no miss; C++ 870 of 870 on g++ and clang under the sanitizer preset and release (77
labelled `reference`); Python fast tier 5874 passed, long tier 56 passed, `python-cad` 48 passed; emulated: C++ Renode
35 of 35, `pytest -m renode` 6 of 6; the worst ticks A3 2586, G12 4400, G1 2233, G2 2990, G3 4099, G4 2989 cycles of
the 5120 budget; printed values within their closed forms (the gear's modes, sag, hold band, switch crossing; the arm's
shaft torques worst 0.665 %, gear twist, FK, ACC-054's stall bands; U37's snatch; PHY-039's lines). Not checkable from
the logs: the STEP values (the cad job prints none), the g++ against clang print differences (unclassified), the
m_eff closed forms by name. Opus invariant audit of the whole round (`git diff ef217e1 090019d`): every invariant
holds; findings: ACC-044's dead stub (removed on the close), the STEP hull files' unit a comment and unhashed (carried),
K5c's F2 (carried), invariant 4 across machines only with OpenBLAS pinned (rulings 16, 17).

The gate's blocking items, done on the close: ADR 0017's round 8 amendment (U37 met by iteration, the cap, the bound
against E_0; the engine's m_eff with transmissions held rigid; INV-022 on Linux gcc under the pinned kernels; the static
start); the milestones M5 row (criterion 5 read as ruling 1: the library plus `gear_pair` and `rotary_limit_switch`;
the gate passed with confirmations); ACC-044's dead stub; stale text (the arm README's reader note, the root
`CLAUDE.md`, ACC-037's tolerance cell). The review's notes on statements to temper: FW-070 is converted for A3's run
(2586 cycles measured), the counted worst path estimated at about 4460; ACC-054's bound moved 1.774, 2.05, 1.835 kg and
rests on ruling 14; the arm's gear, brakes, override and driver current are placeholders and the design draft, so
"general" means one planar arm native plus one emulated case; ACC-051 passes only measured from the pre-loss pose
(ruling 13).

Scope (the review, by area): the second design done (ACC-044 converted, A1 to A9 natively, the baseline, FW-062 to
FW-071; ACC-048 emulated); STEP import done (DES-017 to DES-020, DES-022, DES-023, LIB-028, FAC-023, BLD-044); the
firmware and emulated carry partly done (CTL-010, FW-051 on Renode, G12 emulated, the K4d and R3 lows done; CTL-015's
pin half a strict stub on the owner's tolerance); the engine carry done (U37, INV-022, m_eff, the reference prints in
CI; the static start and the joint reader fixed); docs done on the close (ADR 0020 and rows 56, 57 in D1; ADR 0017's
amendment on the close).

Carry past milestone 5 (also in `docs/milestones.md`, "After milestone 5"): CTL-015's pin half (the owner's tolerance;
the K5 review proposes "equal under a one-tick shift"); CTL-024 SPI emulated; ACC-026's E-stop half, ACC-038 and
SIG-033 (gantry team or owner); K5c's F2, an emulated binding refused unless channel equals its pin's line (with
ruling 33's chip data move, before a third emulated design); FW-070's worst path measured emulated; INV-022's Windows
digest stored; a build independent of OpenBLAS's kernels or the pin inside mechsim (ruling 17); STEP hulls hashed and
their unit required; STEP values printed in CI; a payload attached at t = 0 accepting a mass change; G12 on the tier;
m_eff bounded by a transmission's stiffness if the owner rules so (ruling 15); the arm firmware's lows (`line_overflow`
after `rx_overflow`; a stuck switch driving the whole travel); the g++ against clang print differences classified; the
CTL-022 and CTL-015 table lines surfaced for the gate's validator.

Cost: round 8 logged about 8.6M over 82 rows, the close included, against the plan's 4M to 9M (central 5.6M),
about 1.5 times the central and inside the high bound. Largest lines: E17 with E17b about 1.7M (verification split
into E17c and E17d, the arm-found static start and reader fixes, the digest chase), K5 about 1.3M (K5c took the arm's
emulated failure and FW-070), G1 about 1.0M (unplanned: the library gap). The pattern: writers stopping at their
checkpoint and fresh hand-offs (G1b, C1b, E17c, E17d), each paying orientation again.

### Owner confirmations for the milestone 5 gate (planned defaults apply until ruled)

- Architecture and behaviour: round 8 rulings 1 (criterion 5's reading, superseding plan assumption 4), 9 to 11 (STEP
  into the build), 13 (one operator line a tick; ACC-051's drop from the pre-loss pose), 14 (the stall judged as built),
  15 (m_eff with transmissions held rigid), 16 and 17 (the weightiest: invariant 4 and Decisions row 55 hold across
  machines only with OpenBLAS pinned; CI pins it, mechsim does not, so a user's G1 recording differs by CPU; INV-022
  guards invariant 6 on Linux gcc only: reword row 55, or date the carry); E17b's static-start scale (ENG-054) and the
  reader's first sample (SIG-030, BLD-035), changing earlier behaviour; U37 by iteration with a 50-iteration cap; CTL-015's
  cross-mode tolerance. The milestone 4 list stays owed ("Owner confirmations for the milestone 4 gate").
- Contracts and ADRs (W-02): ADR 0020 (proposed) and Decisions log rows 56, 57; ADR 0017's round 8 amendment
  (proposed); ADR 0019's two sentences (in the file); the library types `gear_pair` and `rotary_limit_switch`, the
  `nonzero` flag (`schemas/component.json`); `schemas/design.json` (the switch's angle `position`, the STEP fields);
  `Facade.import_step`, the `import-step` CLI and `python -m mechsim.design.step`; the `cad` extra and its import rule;
  `pins::BusImage::hold` and `MechsimI2CTarget.cs`'s hold flag; CTL-038's `worst-tick.txt`; INV-022's digests and its
  failure without the pin; the workflows (the `python-cad` job, the `-rP` reference step, the OpenBLAS pin, cpp's
  `LastTest.log` artifact, the arm's case in the emulated job; INV-020); the arm's `rx_overflow` code 15.
- Gantry team: unchanged from milestone 4 (G12's limits, ACC-026, ACC-038, the gyroscope offset, the notch geometry,
  G6, G7, the G474RE against the H7); the driver current (2 A against 2.8 A), now shared with the arm (rulings 8, 12).
- Placeholders: rulings 2 to 8 and 12 (no team owns the arm; its criteria are coordinator defaults, plan assumption 6).
- Process: the round cut ahead of PR #9; the G1, K5 and E17 splits; landing 7 superseded by landing 8; rulings 16 and 17
  made mid-landing; the three `wip/08-bisect-*` branches left on GitHub (this environment cannot delete remote branches).

## Round 8 rulings (owner where marked; coordinator defaults for the owner's confirmation at the gate)

1. (Owner, 2026-12-18) The arm's library gap is closed by G1 (`m5-g1.md`): a generic `gear_pair` transmission onto
   the engine's existing gear, and an angle position for a limit switch on a revolute joint. Criterion 5 then reads
   "the library plus the generic parts the second design showed missing" (two types: `gear_pair`,
   `rotary_limit_switch`; Decisions log row 57); ACC-044's text unchanged.
2. The elbow carries a second shipped brake (data only), so the forearm holds on power loss.
3. Rated load 0.5 kg (design load 0.575 kg); the shoulder brake's margin 1.74 accepted against the 1.5 minimum.
4. The overload case: a 2.5 kg payload, the firmware detecting the stall from the encoders (no new sensor).
5. The gear part's values are placeholders, marked as such (20:1, 0.90, 2000 N m/rad, no backlash).
6. The arm's design status is draft while placeholders remain, as the gantry's.
7. A0's motion defaults: 0.4 rad/s cruise, 1 rad/s^2, both joints moved together, one elbow-up solution, a joint-angle
   command for the extended pose.
8. The driver current: the arm inherits the gantry's generic driver (at most 2 A against the NEMA 23's 2.8 A),
   flagged as an open item, as on the gantry.
9. STEP into the build (C1's review, finding 2): the build takes an imported body's collision geometry from the hull
   files the import wrote, listed as data in the body's `step` geometry with the seed, the threshold and the file's
   unit; a core install without the extra builds and runs an imported body; the build never decomposes again. The
   mass cross-check is the import's (DES-022, reported); the builder's re-import path (Python API) sizes the body by
   the bounding box as the import does; a flagged body (DES-020) imports with its flag and the build refuses it
   (BLD-012). Brief `m5-c1b.md`.
10. STEP entries without collision geometry (C1b re-review): a STEP body with neither hull files nor an importer is a
    build failure on a release design, a note on a draft. The reader's model check refuses a file with any load
    failure, geometry-related or not (DES-017 as written; real exports with defective styling entities are refused
    until cleaned): kept strict, for the owner.
11. The entry records the SHA-256 of the STEP file it was imported from; the build refuses a mismatch (stale hulls
    after an edited STEP file); STEP and hull errors name files relative to the design, not by absolute path.
12. The arm's shoulder brake: `brake_torque` overridden to 0.6 N m (LIB-016; margin 1.73 against the 1.5 minimum,
    ruling 3's level, once the elbow brake and encoder are counted: 1.44 with the part's 0.5 N m). A placeholder, as
    the part. The driver current (ruling 8) now matters: at the generic driver's 2 A the shoulder pull-out margin
    scales to about 1.39 to 1.44, under 1.5 (the run does not derate, no code reads the driver's current); for the
    owner: a higher-current driver part, a larger shoulder reduction, or the margin accepted as a placeholder. Under
    ruling 14 (the curve net of the motor's viscous torque) the shoulder's margins are 2.00 and 2.09, about 1.6 at
    2 A: above 1.5, so the driver current is a placeholder note, not a failing margin.
13. The arm firmware handles at most one completed operator line per tick (further lines wait in the receive buffer,
    a full buffer a reported fault), so FW-070's tick budget holds whatever the link delivers (A1b re-review: six
    malformed lines on a solve tick counted 5241 instructions against 5120; the worst valid input at 115200 baud 4774).
    ACC-051's drop is measured from the pre-loss pose (the static sag is not a drop): from the reference pose the same
    run peaks at about 10.5 mm and would fail; for the owner.
14. The stepper's stall is judged as built: the drive torque read back against the part's pull-out curve, with no
    separate viscous subtraction (the catalog curve taken as net; SIG-033 the owner's to revisit). The arm's oracles
    carry the case payload's offset (the box's centre 0.0773 m from the wrist, BLD-036), which A0's and A1's forms
    omitted (zero at the extended pose); A2's "the engine drops eta" diagnosis was wrong (the A2 review).
15. The engine's m_eff for the contact line holds every transmission rigid (the energy reading: the rotor moves with
    the carriage on approach), as built in E17; on G1 no body is flagged with it (lift_carriage and hook 1.147 kg
    against the 1 kg limit), while a compliant belt would read about 0.51 kg (the E17 review's estimate) and flag both.
    For the owner: keep the hold, or bound it by the transmission's stiffness.
16. INV-022's stored default-tier digests are required on Linux-gcc only. On Windows-msvc the digest varies across CI
    runners: one build (landing 7, 035c6a4) gave G1 6e8f891a...0c08 on one run and 44a70510...4199 on its re-run, while
    the test's two runs within a job agree and Linux-gcc matched on every run (most likely the MSVC runtime's math
    dispatching on CPU features). The Windows job prints its digest for information. For the owner: Decisions row 55's
    "one platform" then means one machine on Windows.
17. The cause of the varying digests, found on landing 8 (G1's Linux digest also moved between two runs of one build): numpy's
    OpenBLAS picks its kernels by CPU at run time (`DYNAMIC_ARCH`), and G1's build, the lumped members' calibration, moves
    in the last bits with them. Measured on one build: SkylakeX 479efcc7...87d5 (the value first stored), Haswell and Zen
    92730140...1a30 (the CI runner's), Sandybridge and Prescott two others; P1, with no member, never moves. The `python`
    and `python-windows` jobs set `OPENBLAS_CORETYPE=Haswell`, INV-022 stores the Haswell digest and fails a requiring job
    that does not pin it. Invariant 4 holds across machines only with the kernels pinned: for the owner (Decisions row 55);
    a calibration independent of BLAS kernels (or pinned inside mechsim) is carried past milestone 5. Ruling 16's Windows
    case is very likely the same cause; the Windows digest is printed under the pin for a later store.

## Milestone 4 gate report (round 7, coordinator, 2026-12-13)

Fable gate review at ab1a629 (code of 4d66ec2; CI green on every job of the four workflows: cpp 49062589808, python
49062589732, emulated 49062589775, firmware 49062589822; `docs/briefs/round-07/review-round7-gate.md`): **pass with
owner confirmations**, no code blocker. Reference tier (reference-validator, from CI's logs): no miss; C++ 853 of 853
on g++ and clang under the sanitizer preset (75 labelled `reference`), Python fast tier 5582 passed and long tier 47
passed, 0 failed; emulated: `ctest -L renode` 32 of 32, `pytest -m renode` 4 of 4, CTL-022's G1 and G2 identical, CTL-015's
G1 to G4 every criterion passing in both modes, the four emulated in 186.6 s. CI prints no values for passing C++
tests, so per-test reference values, g++ against clang values and PHY-039's line formulas were not checkable from the
logs. Opus invariant audit of the whole round (`git diff cba35e0 ab1a629`): eight invariants hold; one blocker, F1
(invariant 3): the H7's chip facts in `mechsim/testing/core_wiring.py`, recorded only in this queue; recorded as
round 7 ruling 33 and a row in `docs/milestones.md`, which the review accepts as closing F1 for the gate, given the
owner's yes on ruling 33.

Documentation fixes the review asked for before the PR, on the close (`wip/07-close`), both ADR amendments proposed
for the owner: ADR 0017 (ruling 31's wording; G12 refused by the tier; rope transitions refused, oracle 7 failed on an
oblique transition; U37 not met; what milestone 4 ships on the tier), ADR 0019 (decision 2's window W >= 2T/10 and
the 40 kHz burst rate, first written 3T/10 and 27 kHz; the client's two local patches; licences read; measured
performance; the workflow's branches; the deviations of record; F1's line), the milestones M4 row (G12's round 7
outcome, the gate).

Scope (the review, by area): serial buses and the chip vocabulary done, SPI refused in emulated mode (CTL-024) and
FW-051's I2C timeout on Renode still a strict stub, so ruling 15's "both modes alike" is not shown emulated; the IMU
and the anti-sway policy done (FW-033, LIB-036), ACC-026 split (the move half converted, the E-stop half a strict
expected failure no firmware meets: the gantry team's damping or brake); emulated mode on the H7 done for CTL-008,
009, 016, 017, 019, 022 and CTL-015's criteria half; the H7 tick budget held (worst ticks G1 34.9 %, G2 46.7 %, G3
64.0 %, G4 46.7 % of 6400 cycles, printed by CTL-015; G12 68.8 % measured once); the tier selectable (ENG-055, PHY-038,
PHY-039), ACC-037 and E13's drag references on it, no gantry case. Statements stronger than the evidence, fixed on the
close: ADR 0017's G12 on the tier and "determinism key", ADR 0019 decisions 5 and 7 and its open items; fw.md's G12
figure is one ad hoc measurement (carried).

Milestone 5 carry list: CTL-010 (a bare stub, plan scope, carry or convert: the owner); CTL-015's pin-output half (the
owner's cross-mode tolerance); CTL-024 SPI emulated; FW-051's timeout on Renode; ACC-026's E-stop half and ACC-038
(gantry team); U37 and ropes on the tier, G12 on the tier (carried joints on a moving parent), ruling 30's m_eff, a
stored bit-identity check of the default tier (invariant 6); ruling 33's chip data move (before a second emulated
chip); G12 emulated in CI (`mode_case` cannot copy it); K4d's lows (a test of the root's boundaries, the measurement
file's failure modes, the period index read as seconds, `worst_tick()` on the refusing build); the reference gaps
(PHY-039's line formulas printed, U21 to U37 asserts each against their spec rows); the R3 lows (session-only evidence,
the sweep deleting its own session, the statistical lock test, the close test accepting any tick jump, R2b's wall-clock
bounds); E12c's nits (brief labels in test section names, a private-helper import in `tests/unit/test_native_tier.py`);
acc.md's ACC-037 amplitude limit stated as 2 % beside the asserted 0.1 %.

Cost: round 7 logged about 15.1M over 111 rows, the close included, against the plan's 5M to 10M (central 7M). The largest overruns: the
E12 line about 4.0M over 28 rows, carried from round 6 and not in round 7's estimate; the K4 line about 2.3M against a
220K to 300K brief (the reviews found the gyroscope offset, the payload's pitch and the tick budget); the R1 line about
1.95M against 220K to 300K (the 3.0 header move, the -O2 preset, the I2C timeout). Without E12 the round is about
10.7M.

### Owner confirmations for the milestone 4 gate (planned defaults apply until ruled)

- Architecture and behaviour: round 7 rulings 12 (the gantry on the H7 in both modes), 17 (the tier's three
  active-set rules), 21 (ropes on the tier: a stated bound, iterating the smooth class, or every rope on the default
  tier), 23, 28 (the notch tied to the payload), 29 (past the offset limit the policy keeps driving), 30, 32 (the H7
  at 64 MHz, a tick over T/10 a firmware defect), 33 (F1), 9, 13, 15, 22; the one-tick startup hold (CTL-029); CTL-010
  carried or converted.
- Contracts and ADRs (W-02): board interface 3.0 (ruling 4; the contract-error flag of ruling 11); the run
  configuration's `controller.renode`, `physics.integrator` and `physics.rho_inf`; the chip, component, design and test
  case schemas; the archive's root attributes and `RunIdentity` (31); the canonical digest's fields (20; the 99 digests
  regenerated twice); `ControllerRuntime` and the controller party's headers; the vendored `renode_api.h` with local
  patches 0001 and 0002 (19, 26); the `emulated` workflow, its branches (27) and INV-020; the serial device's read
  convention and unmapped reads (5, 8); ADR 0017's and ADR 0019's amendments of 2026-12-13; CTL-015's cross-mode
  tolerance; the emulated job's limit (60 minutes, measured 186.6 s).
- Gantry team: G12's limits and the E-stop swing (damping or a brake, ACC-026); the gyroscope's zero-rate offset (23);
  the payload geometry the notch follows (28); G6's stop bound (21.25 cm derived against 21.1 cm, 16); ruling 29's
  alternative (an IMU fault past the offset limit); G7's share centre drift (24); the G474RE against the H7; ACC-038.
- Process: rulings 1, 2, 3, 6, 7, 10, 14, 18, 24, 25, 27.

## Round 6 gate report (coordinator, 2026-12-10)

Fable gate review at b2c308b (code of ffd5514, all nine CI jobs green; `docs/briefs/round-06/review-round6-gate.md`,
inputs in `gate-inputs.md`, criteria 3 and 4 in `evidence-criteria-3-4.md`): **pass with owner confirmations**, no
code blocker. Reference tier: 73 of 73 labelled C++ tests on both compilers, debug-sanitize and release, Python
reference 168 passed; printed values in the inputs. Opus invariant audit of the whole round (373 files): no blocker,
every invariant holds on what was checked. The review's three documentation fixes before the PR were applied
(16cc0ab: ENG-003 names the engine's step configuration, the run configuration's field is E12c's; the milestones M4
row: criteria 3 and 4 rewritten as analytical checks, drag does not settle G12; the evidence table's URDF row and its
"not shown" list).

Scope: done: URDF import, FEA handoff, integrity (INT-013 to 018, 038, 029, 030), the close-out, the Python slow
path, E9 proper (ENG-056), the static start (ENG-054), air drag (ENG-053), step performance, and the unplanned E14
(face-contact manifold), E15 (consistent Free update), E16 (the carried couple's share), C4 (carried-load check).
Partly done: the second-order tier is E12a only, engine-level (refuses contacts, limits, ropes, drag, friction,
efficiency loss and carried joints); plan ruling 5's "used by the rope, belt and drag cases" is not delivered. The
gantry after X1: all 16 cases static from 2 ms; G15 rail_y on the continuum's peak, +1.15 % of its 2 % band (a
first-order node term, ruling 44); baseline 99 entries, 97 pass, 2 fail (G12's settle times); the 3 cm hang point
removes every frame-payload contact, so no shipped case exercises the rub any more (unit and reference tests do).

Round 7 carry: E12b, E12b2, E12c (ENG-055 and PHY-038 stubs; rulings 38, 39); ACC-026 (K4), ACC-038 and SIG-033 at
900 rpm (ruling 37); DES-052, DES-053, LIB-036, CTL-008, 009, 010, 015, 016, 017, 019, 022; STEP (DES-017 to 020,
022's STEP half, 023, LIB-028) on the owner's decision; ruling 43's stub narrowing; INV-004 and INV-014 (run-twice on
every design); small items: cylinder-cap manifold, static start on side-loaded ropes, tip-over tilt form, fixture
line-ending sweep, builder-side tier additivity (ruling 27), `mechsim/builder/drag.py:41`'s TypeError, the two
untagged reference tests, the invariant-tier staleness checks for `fea_result.json`, `integrity.json` and
`integrity.yaml`, an `xdist_group` mark in place of the fixture-name grouping (`tests/conftest.py:163`).

### Owner confirmations for the round 6 gate (planned defaults apply until ruled)

- Architecture (changes earlier behaviour): rulings 26 (static start with a held first step), 28 (face-contact
  manifold), 32 (frozen-rate contact friction; moves every sliding contact), 33 and 36 (the default tier's Free-joint
  update, rope-payload baselines moved; the explicit gyroscopic term open), 29 and 35 (the tier's Free joints), 42,
  43, 44 (the couple's share, integrity's reads, G15's target), 12 and 20 (the efficiency re-solve, the 0.05 line), 41
  (implicit payload drag), 27 (belts rigid with a compliant override). OPEN 38 and 39 block E12b's landing and
  through it E12c and any use of the tier on contact, rope or drag cases.
- Contracts and ADRs: ADRs 0017, 0018, 0019 (Proposed); 0017's amendment "onto every active row" (ruling 35, not yet in
  its text); the ADR 0010 amendment (2026-12-08); the ADR 0015 version sentence; ADR 0016 still Proposed. Engine and
  protocol: `rope_payloads` without a format bump (ruling 11); `import_urdf`, `fea_import`; `set_weld_gains`. Test and
  CI rows: INV-020 (four jobs), INV-021, TST-045 to 050. Run configuration: `physics.static_start`,
  `signals.slow_path`; archive root attributes `physics_static_start`, `signals_slow_path`. Schemas: design
  `air_density`, `wind`, drag, `bearings`; new `fea_result.json` and `integrity.json`. Proposed tolerances: INT-013,
  INT-032, INT-034, ACC-038. Waiting: the STM32 part (planned default the H7, report S); STEP (planned default out of
  both rounds, report T).
- Gantry team: the hang point and the upright; air density and ambient temperature; every drag coefficient and the
  rope diameter; the four rule limits (ruling 25); the hook swing limit; anchoring (tip-over -0.0565 m); the x-wheel
  axial load; G12's limits; the stepper curve's end at 900 rpm; the Simscape and Fusion matching tolerances.
- Process: rulings 6, 7, 19, 23; the cloud landing practice (W-09 as run: local verification, then all nine CI jobs
  on the pushed integration head); whether invariant 4 is per platform (the static start promises agreement across
  platforms within tolerance, not bit identity).

### Owner answers (2026-12-12)

- Ruling 38: the reviewer's replacement bounds, all three. Ruling 39: option A with the fraction 1e-5 (coordinator's
  default). E12b finishes in round 7 on these bounds (brief E12b-fix4), then E12b2 and E12c.
- The STM32 part: the H7 Renode reference platform (ADR 0019, milestones M4 row). R1 builds for it.
- STEP import: milestone 5, as the optional extra `mechsim[cad]` (report T); DES-017 to DES-020, DES-023 and LIB-028
  moved to M5; DES-022's STEP half with them.
- The confirmation batch: "good". Confirmed at their planned defaults: rulings 6, 7, 12, 19, 20, 23, 26, 27 (belts rigid
  unless a case asks for compliance), 28, 29, 32, 33, 35, 36, 41, 42, 43, 44; ADRs 0016, 0017 (with the ruling 35
  amendment, now in its text), 0018, 0019 Accepted; the ADR 0010 amendment and the ADR 0015 sentence; the engine,
  protocol, run-configuration, archive and schema contracts listed above; the CI rows; the proposed tolerances INT-013,
  INT-032, INT-034, ACC-038; invariant 4 per platform (Decisions log row 55; the invariant's text and `CLAUDE.md`).
  Still open: the explicit gyroscopic term (ruling 36); the gantry team's items are theirs.

Usage: 159 rows, about 22.7M with the close (archived in `docs/cost-log-archive.md`) against the plan's 9M to 21M, central 14M:
above the ceiling, mainly the four unplanned engine briefs (about 3.5M) and the E11 series (1.83M against at most
1.1M); E12 used 1.91M with its unilateral half parked.

## Round 7 rulings (coordinator, for the owner's confirmation at the milestone 4 gate; planned defaults apply)

Briefs of record in `docs/briefs/round-07/`.

| # | Question | Ruling | Status |
|---|---|---|---|
| 1 | ADR 0019 has R2 create `tools/renode.lock`, but R1's feasibility check (decision 0) must run on the pinned release | R1 pins a tagged Renode release and creates the lock; R2 reruns S's smoke test on it and owns the file from then on | planned default |
| 2 | LIB-036 withdraws the IMU's analog stand-in, but the C++ `Imu` component reads its analog parameters | K1 adds the serial IMU part (ST LSM6DSO) beside the analog type; the withdrawal is K2's, with the `SerialDevice` facet; LIB-036's stub stays strict for that clause | planned default |
| 3 | The chip file's emulated-mode fields (`chips/README.md`) and the bus modes both live in `mechsim/design/chip.py` | K1 owns `chip.py` for both; R1 writes the H7 pin table in `chips/stm32h7/README.md` and `chip.yaml` against K1's schema once K1 lands | planned default |
| 4 | The constant and debug blocks belong in `board_interface/mechsim_board.h` 3.0, which K2 owns | R1 defines them in `firmware/board/stm32h7/` with ADR 0019's names; K2 moves the declarations into the header (one contract change for the owner); the bus and frame fields over the HAL follow K2 as R1b | planned default |
| 5 | K1: the LSM6DSO's 14-byte burst of ADR 0018 is 0x20 to 0x2D (temperature, unmapped, then the outputs), not from the status register | A read over an unmapped or reserved address of a mapped device is acknowledged and returns 0x00 for those bytes, auto-increment continuing; an unmapped write follows `write_policy`; no device at the address is a NACK (ADR 0018) | planned default |
| 6 | K1 sourced the HX711's settling (4 conversions) and power-down (PD_SCK high 60 microseconds); native frame fields cannot hold PD_SCK | Native mode does not represent power-down (emulated mode does, R2); settling modelled as the datasheet states, or else conversions delivered at the new selection with one approximation line in the report | planned default |
| 7 | K1's "within one LSB" check (from the K1 brief) is false for the datasheet's printed sensitivities | K1's tests check the accelerometer within the printing tolerance and the gyroscope register spanning at least its range; the brief's check was the coordinator's error | planned default |
| 8 | K2 assumed the LSM6DSO's SPI convention (bit 7 of the first byte set means read) in code; ADR 0018 states none | The read convention is part data on the serial device (K1's `serial_device`), the LSM6DSO's bit 7; a part declaring none is refused for SPI at load (K2b) | planned default |
| 9 | K2: devices latch their register image and execute transactions on controller-tick boundaries | Exact when the signal layer runs at the controller rate; coarser when faster: stated in the SIG row, with one approximation line in the run's report when the layer's rate exceeds the controller's on a design with a bound bus | planned default |
| 10 | Plan: K1 to K3 reviewed as one group; K2 needed a handoff (K2b) and K3 and R1b both build on the 3.0 header | K1, K2 and K2b reviewed as one group when K2b ends, then landed; K3 and R1b reviewed with each other after them. The 3.0 header (05a7c2c) goes to the owner with that review | planned default |
| 11 | R1b: the target cannot report a broken output contract (ADR 0018's sizes); native ends the run (CTL-025) | K2b adds `MECHSIM_BOARD_FLAG_CONTRACT_ERROR` 0x20 to the debug block's flags; R1b's board layer sets it; R2 ends the run on any nonzero board flag | planned default |
| 12 | R3 runs G1 to G4 emulated on the H7 with the same design and firmware (CTL-015); the gantry design names `chips/stm32_placeholder` (the G474RE stand-in) | The gantry design's `firmware.chip` becomes `chips/stm32h7` in both modes (K3), its pins moved per R1b's table; `stm32_part`'s note records the owner's H7 ruling and that the team's board is the NUCLEO-G474RE; going back is a data change | planned default; flagged to the owner |
| 13 | Review of K1, K2, K2b: a `frame_read` on a channel the design does not bind is ignored with no answer; the frame fields carry no status | The run ends naming the channel (invariant 7), as a request to an unbound bus index answers ERROR (SIG-042) | planned default |
| 14 | R1b review: the `stm32h7` preset compiles unoptimised; with 3.0's larger structs the tick takes 9493 cycles against the 6400-cycle bound | The preset builds at `-O2 -g` (FW-008 fixes the warning flags, not optimisation) and the zero fill is word-wise (R1c); probes of record use the preset's flags | planned default |
| 15 | R1b review: an I2C timeout sets `PERIPHERAL_TIMEOUT`, which ends an emulated run, while native answers ERROR to a stuck bus and continues | A bus timeout answers ERROR and resets the controller with no board flag, in both modes alike (R1c) | planned default |
| 16 | K3: with the load amplifier on an 80 Hz HX711 frame channel, G6's worst-case stop distance derives to 21.25 cm against its 21.1 cm bound (measured 210.16 mm, passing) | The bound stays (no bound is loosened without the owner); the case's note and README record the measured value, the worst case, and the options: a wider bound from the new derivation, or a faster load path | planned default; for the owner and the gantry team |
| 17 | E12b2 changed three rules of the tier's active-set loop, written in the spec: a revisited set closes a cycle (a rope chain cycled through three sets to the cap); an empty set is the smooth step (factoring zero rows was undefined behaviour); a step whose smooth class changed takes the start rule's `a` (counted in `StepHealth::class_changes`; with the carried `a` the default chain's drop rose 0.19 of E_0) | As written, reviewed with E12b2's group | planned default; for the owner |
| 18 | ADR 0019 decision 6: R2 measures first and the owner sets the CI job limit from it | R2 continues whatever the prediction; if G1 to G4 emulated would exceed 60 minutes, its report says by how much and which batching lever closes it | planned default |
| 19 | R2: the pinned External Control socket client calls `exit(EXIT_FAILURE)` on a socket error, blocks forever on a clean close and sends without `MSG_NOSIGNAL`, so a lost Renode kills or hangs the host process (invariant 7); options: patch the client, or a helper process per run | Patch the vendored client locally, minimally (an error return, receive timeouts, `MSG_NOSIGNAL`), the patch file and each change listed beside the licence record; each failure mode tested as a `ControllerError` (R2b) | planned default; the owner confirms the deviation from ADR 0019 decision 5 (vendored unchanged) at the gate |
| 20 | K3 review: the canonical coupling digest (`canonical.cpp`, the Python oracle) leaves out every bus and frame field of the pin inputs and outputs, so REC-028's run-twice coverage of the co-simulation traffic is not met for buses and frames | Add the fields to both canonical forms now (K3c), regenerating the 99 gantry baseline digests with no measured value moving; the canonical form's change goes to the owner at the gate | planned default; for the owner |
| 21 | E12b2 re-review: taut-throughout ropes on the tier break ADR 0017's elastic energy class when a light node turns within a step (6.5e-7 of E_0 at 1 ms on a kicked swing against 1e-9; one committed taut-to-taut step of 1.5 to 2.0 percent of E_0 before the refusal) | Taut-throughout ropes stay carried on the tier with the finding recorded (U37, not met, open); E12c publishes an approximation line for a rope on the tier; the owner chooses at the gate: a stated bound, iterating the smooth class (removes the rise in the writer's probe), or every rope on the default tier until E12's gate. No case runs on the tier until E12c | planned default; for the owner |
| 22 | R2b: Renode 1.17.1's STM32 timer throws when an encoder count goes below 0 or past the auto-reload, ending Renode and the run; the H7 board layer starts its counters at 0, so the gantry's first homing move would end an emulated run | The board layer starts its encoder timers at mid-scale (0x8000): the deltas it reports are unchanged; +-32767 counts is +-0.55 m at 60000 counts per metre against 0.5 m of travel; a count past the range still ends the run by name (R2c) | planned default |
| 23 | K4 review: the anti-sway policy has no rejection of the gyroscope's zero-rate offset (0.5 dps leaves the cart 11 mm off target, 1 dps 27.7 mm; the hold never engages), and the catalog part has no offset field to show it | The catalog's serial device gains a zero-rate offset per axis (sourced; the shipped part keeps 0, so no baseline moves; the gantry team owns the real value), applied by the C++ `serial_imu`; the firmware learns and removes the offset while the axis is held and quiet; a 1 dps test ends within 1 cm (K4b) | planned default; for the owner |
| 24 | K4 review: G7's efficiency-share window (0.052 plus or minus 0.01, round 6 ruling 20) is in no spec row, and K4 moved the share to 0.0648 | The window moves into `docs/spec/phy.md` with its motion named; after K4b's firmware the measured share is recorded once as its centre, the firmware and the cause named (the rise is in READY after the homings, not after G7's moves) | planned default |
| 25 | K4 review: G7's `resumed_x` is baselined mid-return (4.4 mm/s at 30 s) | After K4b's fix, if the cart is still returning at 30 s, G7's end is extended by the derived return time (test-case data, stated in its note); otherwise left | planned default |
| 26 | R2 review: the vendored client's callback table is process-wide (1024), never released on disconnect and unsynchronised: about 170 gantry loads per process, parallel loads race | A second local patch (0002) releases a connection's callbacks on disconnect and guards the table with a mutex; tested with 300 loads and parallel loads (R3) | planned default; the owner confirms with ruling 19 |
| 27 | ADR 0019 decision 7 puts the Renode job on `round/**`, main and pull requests; the landing practice verifies each landing on its `wip/**-land*` head | The Renode job also runs on `wip/**-land*` and `claude/**` pushes, as the other workflows' integration heads (R3) | planned default |
| 28 | K4c: the payload box pitches on its rope attachment at 2.955 Hz (two-link model from the case payload's geometry), and the anti-sway policy chattered on it | A notch at 2.955 Hz in the gantry firmware (`GANTRY_SWAY_NOTCH_MHZ`), derived from the test case's payload: a cube of side 0.08 to 0.12 m stays within 10 percent (all host sway cases pass detuned 10 percent); a payload far outside dithers a step and does not hold (K4b's behaviour, not a safety issue); a gantry-team row records the dependence | planned default; flagged to the owner |
| 29 | K4c: a stuck or offset gyroscope reading past the learned offset's 3 dps limit (three times DS12140's typical 1 dps) | Event 10 `sway_offset_limit`, logged once until back inside, and the policy keeps driving with the limited offset (the cart can rest more than ten hold bands off at 5 dps stuck); the alternative, a reading at the limit as an IMU fault with the policy off, is the gantry team's or the owner's | planned default; flagged to the owner |
| 30 | E12c review: the default tier's contact activation line uses each body's own mass for m_eff; on G1 it flags eight bodies, the motor shafts at 32.6, and own mass over- or under-states m_eff | The line stays as built in milestone 4, its rule stated in the line and in PHY-039; the engine's m_eff (1/lambda_max(J H^-1 J^T) at the shape's reference point) or a run-time line on an actual entering contact is milestone 5's | planned default; flagged to the owner |
| 31 | E12c: ADR 0017 asks for the tier in "the recording header and the run's determinism key" | The tier is in `RunIdentity` and the archive's root attributes (on the tier only); the run id carries no tier, as for `substeps` and `static_start`; TST-046's cache keys on the case file's bytes, and neither field is reachable by `--set`; ADR 0017's wording follows at the gate | planned default; the owner confirms (a run-configuration and archive contract change) |
| 32 | Landing 9: the K4 policy's tick on the H7 runs 7 % over ADR 0019 decision 2's T/10 budget at the board layer's 64 MHz reset clock | A tick over T/10 is a firmware defect; the H7 stays at 64 MHz in milestone 4; K4d makes the tick cheaper with exact rewrites, outputs bit for bit; raising the core clock (chip data and an ADR 0019 edit) is the fallback | planned default; flagged to the owner |
| 33 | Gate audit F1 (invariant 3): the H7's chip facts are in `mechsim/testing/core_wiring.py` (the overlay peripheral names `mechsimI2CTarget` and `mechsimHx711`, the stock `sysbus.i2c1` sensors removed, machine `h7`, vector table offset 0x08000000, the preset `stm32h7`, the `MECHSIM_H7_I2C_BUS`, `_I2C_HZ` and `_FRAME_CHANNEL` settings, the encoder timers' channels 2i and 2i+1); R2's review flagged them, recorded until now only in this queue | Accepted for milestone 4 with one emulated chip; recorded in `docs/milestones.md` ("After milestone 5" table); they move into `chips/stm32h7/chip.yaml` with schema fields before a second emulated chip, which needs no code then; ADR 0019's open items gain the line at the gate with the owner's other ADR 0019 edits | planned default; the owner confirms |

## Round 6 rulings (coordinator rulings for the owner's confirmation at the gate; the owner's ten rulings of 2026-12-08 are in the plan)

| # | Question | Ruling | Status |
|---|---|---|---|
| 1 | A1 review: ENG-053's implicit drag form and what the pendulum oracle measures. | The frozen-magnitude form F = -c abs(v_start) v_end (dissipative for any end velocity, exact for drag alone); the oracle is a point bob on a rigid drag-free link, amplitude the swing angle at the turning points, asserted with the scheme's own loss accounted for or on the second-order tier. | planned default |
| 2 | A1 review: BLD-042's box area was the largest face, which overstates drag and favours G12. | Drag data is a coefficient with a scalar area or a shape whose projected area follows the motion (sphere, box by face areas, cylinder by angle to its axis); default coefficients proposed with their caveats in the row; the case payload gets drag from its shape the same way. | planned default; coefficients proposed for the gate |
| 3 | C1: a record with one sample has no interval, so ruling 95's rest test could not be formed. | A lone sample is at rest when its step pin is idle and its speed is exactly 0 (the strictest reading of ruling 95); in the SCO-031 row. No shipped case records one sample. | planned default |
| 4 | C1 review: the MuJoCo include check is a prefix match (`mujocolike.h` fires; bare `mj*.h` and path-prefixed includes do not). | The PHY-026 row says so, on purpose; widening the regex is the owner's call. | planned default; owner's call recorded |
| 5 | C1 review: `--write-baseline` keeps a note's text, not its bytes (a block scalar is rewritten in the writer's style); an invalid existing target is refused before any case runs. | As the TST-027 row now states. | planned default |
| 6 | Plan: the clearance rule INT-016 needs a distance query the other build-time rules do not. | Split from B2 into its own brief B3. | coordinator |
| 7 | U: the CLI may import only facade modules (FAC-001, TST-034), so `import-urdf` could not be wired as a subcommand; brief F's `fea-import` has the same constraint. | One follow-up brief after U and F land adds both as facade methods with their CLI subcommands; a protocol addition, so it comes back to the owner as a contract change. Until then `python -m mechsim.design.urdf`. | planned default |
| 8 | U: the design model has no mesh geometry kind. | Mesh references are kept in the import result and a header comment (DES-051); a link without collision primitives gets an open geometry, so the imported design is a draft until its geometry is stated. Mesh geometry stays out of milestone 4 (ADR 0002's later tier). | planned default |
| 9 | A2 review of ADR 0017 (blocker and majors): the limit rule rebounds on the tier; contact read at the step's start gains energy; the Newton step's evaluation point; E10's re-solve; the constraint solve with a non-symmetric matrix; the start rule. | Fix round with these constraints: impulsive reactions are end-of-step velocity corrections that never enter the carried acceleration (ruling 43's inelastic landing on both tiers); unilateral elements are first order and L-stable at the step's end; ruling 66's energy oracle holds on the tier with no allowance; the residual at the predictor with the evaluation count stated; a symmetric system matrix preferred if it meets every oracle; a bounded start, the static start not required. | planned default; the owner reviews the ADR |
| 10 | A2 review of ADR 0018 (majors): zero-fill against held values; eight reply slots against 32 outstanding; behaviour that differs from a real bus. | Fix round: the runtime holds what must persist and the firmware marks a write; one capacity invariant with a refused status, never silence; an unbound address is a no-acknowledge, read-only writes follow the part, and the sensor honours the control registers that gate its output from reset (so firmware that never configures the part reads no data in both modes). | planned default; the owner reviews the ADR |
| 11 | C2 review: the engine document gained a required key (`rope_payloads`) under the unchanged format string `mechsim-native-1`. | No bump: no archive stores the engine document and nothing re-loads one (it is rebuilt from the neutral model on every run), so no reader can meet an older document, and a missing key is refused by name; the string is bumped when a stored document first exists. In the PHY row. | planned default; owner's call |
| 12 | E10: the brief's candidate rule needed a second re-solve and left a slow tail on coast-down. | As implemented and re-derived by the review: pass 1 is the frozen damping; every transmission whose pass-1 end rate is at least the slip threshold and whose ratio is not within 1e-9 of 1 joins one shared re-solve with its loss as a torque against the pass-1 direction and a one-sided stop row capped at L h; ENG-056 stays in the unit tier with ENG-043 to 048; the loss uses the start-of-step coupling force and the largest change within a step is published per transmission above 0.1. | planned default |
| 13 | G: two protocol request kinds added (`import_urdf`, `fea_import`); ADR 0015 has one exact-match integer version. | The version stays 1: it changes only when a message an existing client sends or receives changes (sentence added to ADR 0015); the imports write under the files root over the socket, refused for an existing file that is not a design file. | planned default; contract change for the owner |
| 14 | B2 and G reviews: services were built once with default roots, so a design outside the default root got the shipped design's `integrity.yaml`, and `load_case` answered `not_found` for a case outside `test_cases/`. | Everything a run reads beside its design file comes from that file's folder, and what it records about its case from the case file the runner ran (brief D1). Archives written before the fix for cases outside `test_cases/` still answer `not_found` (stated in FAC-013). | planned default |
| 15 | B1 review: drive force was counted as bearing load when the bearings' centroid is off the joint axis; the gantry's lives ignored the wheels' axial load. | Free components are removed at the joint origin before the transfer to the centroid; P = X F_r + Y F_a from a sourced factor table (Schaeffler TPI 165) and the static factor from P0 = max(F_r, 0.6 F_r + 0.5 F_a); a part without a table carries `axial_load_not_counted`. | planned default |
| 16 | B2 review: tip-over sampled joint limits only; the default limits had no cited source. | Rotary joints are sampled on a grid with the between-samples bound subtracted; depth is judged in the member's bending plane with the other plane reported; the four default limits are labelled placeholders, not sourced (owed: M4-5 asks for sourced stand-ins). The gantry's tip-over finding is worded as a question of anchoring. | planned default; limits owed |
| 17 | A2 reviews of ADR 0017 (three rounds). | Generalized-alpha stays the recommendation, on cost (about 2 evaluations a step against about 5 for TR-BDF2 at fair rules, which is as accurate or better on smooth motion and is the documented alternative); bilateral rows inside the solve, unilateral rows and events as end-of-step backward-Euler corrections; a backward-Euler-filtered start; `rho_inf` accepted only at 0.5; the energy oracle by force class (bias-driven motion: rise at most (omega h)^2 of the swing energy with no secular growth; elastic and unilateral classes 1e-9); rope-transition cases stay on the default tier until E12's gate oracle passes. | planned default; the owner reviews the ADR |
| 18 | Windows CI found text-mode writes changing line endings (the FEA write-back rewrote a design file as CRLF). | A file the tool writes fresh uses LF on every platform; a write-back preserves the file's own line endings byte for byte; test fixtures are written as bytes. In INT-034 and DES-021. | planned default |
| 19 | Landing practice under W-09. | Accepted branches are merged on an integration branch (`wip/06-land<n>`), which is pushed; the three workflows green on that head land the batch on the round branch by fast-forward; writers whose base must contain an accepted brief are cut from the integration branch. | coordinator |
| 20 | E10 reviews: the published per-step force-change line fired on sensor noise; G7's `y_belt` reads 0.052 against the 0.05 limit; 31 baseline entries moved. | The line is an energy bound (loss energy B against the coupling's elastic energy E, published above B > 0.05 E); the limit stays 0.05, never tuned to a case, and G7's one `y_belt` line is accepted and asserted as such; no baseline regeneration: `archive_sha256` is identity information that nothing compares, and no status changed. | planned default |
| 21 | I6 reviews: a broken fastening's weld took its stiffness from the held body alone; the force bound of the break test. | A breakable fastening is a free body behind a releasable weld whose explicit gains come from the composite of the whole held subtree, lumped members and rope-hung loads included (`set_weld_gains`); the bracket-and-block force bound is 1.208 M g, derived in the row; the buckling collapse window is stated per end condition. The two modes are an amendment to ADR 0010 for the owner. | planned default; the owner reviews the amendment |
| 22 | B3 and its reviews: the hook hangs on a spherical joint without limits, which the clearance rule cannot sample; near-contact queries stalled; ignored pairs were silent. | The hook's seven pairs are listed under `ignore` with the owed swing limit recorded for the gantry team, and every not-judged pair prints a line in the run's report; `contacts.exclusions` pairs are intended contacts and are not judged; world shapes are not judged (open: body against world clearance); a stalled query whose bound is at or below zero reads as overlap when within 1e-6 of the pair's size, so an unresolvable gap (up to about 3e-9 m on 10 m shapes) flags and never passes; a flag that comes from the between-samples bound alone says to sample finer. | planned default |
| 23 | Landing practice, amended. | The round branch takes bookkeeping commits while an integration branch is in CI, so a landing is a merge commit of the verified integration head, not a fast-forward; a writer whose base must hold an accepted brief is cut from the integration head before its workflows finish when the head is verified on the container. | coordinator |
| 24 | W: the browser job needed INV-020's pinned job set extended; the test found two client defects. | INV-020 pins four jobs (`python-browser` added, its three steps pinned); the browser test skips where no browser is installed and fails under `MECHSIM_REQUIRE_BROWSER=1`; the pause readout and the late-pause guard are in the "Replay cursor" note, `/favicon.ico` answers 204. The manual checklist stays for what a person must judge (looks, colours, the camera). | planned default; INV-020 is a contract change for the owner |
| 25 | B4: sourced stand-ins for the five rule limits (ruling M4-5). | Span 20 and cantilever 8 keep their values, cited from EN 1992-1-1 with the caveat that it is a concrete code; misalignment keeps 2 arcmin with the NSK ball-rail figure (0.69 arcmin as twist over 500 mm) recorded as the tighter reference, no V-wheel source found; clearance stays a placeholder (ISO 13854 gaps fit an optional reachable-gap rule only); tip-over gains a tilt-angle form, default 10 degrees (IEC 60950-1 clause 4.1), in a follow-up brief. | planned default; the owner decides at the gate |
| 26 | E11: the static solve ran before the first control tick, when no drive is energised, so the gantry's lift settled onto its lower bound. | With `physics.static_start` the adapter's first step is a held step (the start pose at rest, time advancing); the solve runs at the start of the second step with the drives published at tick 0 as springs about their rests; a joint with a drive declared and none published is solved free and named in the report line; a coordinate on an active limit lands on the bound exactly; the first recorded row holds the start pose. A kernel-level initial exchange before t = 0 is the alternative, a kernel contract change, not taken. | planned default; the owner confirms at the gate |
| 27 | Y and its reviews: a part at a lower tier that listed a higher tier's values changed the lower tier's results (SIG-031); three higher tiers are accepted and evaluated as the lower one; an instance override of an out-of-tier parameter was silently dropped. | Signal-layer components are built from their part's own tier only; an instance override of a parameter above the instance's tier is a validation error, on signal-layer types only; an instance at a tier the component does not evaluate (power supply resistive, step and direction driver timing, stepper electrical) gets one approximation line in the report, no refusal; the `bounce` and `nonlinear` tiers need a user part until a sourced catalog part exists. Open for the owner and a later brief: the shipped gantry's three belts are at tier `rigid` and override `damping_ratio`, a compliant-tier parameter the builder reads (tier additivity on the builder side); three `rigid` transmission parts list `stiffness` or `backlash`. Also `signals.slow_path` is a run-configuration field recorded in the run identity and the archive. | planned default; the belt case is the owner's |
| 28 | Diagnosis `report-g16-light.md`: G16 with a payload below about 0.5 to 1 kg ends non-finite; the payload box sits flush against the frame upright at home and rubs it through the lift at the rated load too (6054 contact rows on G16, up to about 14.5 N). | Engine: box-box and hull-hull face contact becomes a manifold (the clipped face polygon, the pair's K_n shared by area), brief E14, which closes round 5 ruling 23's one-point limit; the adapter's contact approximation line goes to E12c. Gantry: the placeholder geometry is corrected in X1 with the one baseline regeneration, after the measured effect on each case is in hand; which part moves (the upright, the home position, the hang point) is the gantry team's. Open: after a rope snap the freed payload's speed grows with nothing touching it (omega h 0.41): a brief after E14. | planned default; the geometry is the gantry team's |
| 29 | E12a review: Free joints are first order on the tier and gain energy (the position moves with the start rotation for the whole step); the ADR's moving-start number was right and the test's fixture wrong; carried joints were accepted on the tier unexamined. Also explained: the diagnosis's free payload whose speed grew after the rope snapped. | On the tier a Free joint's configuration update is the SE(3) exponential of the body twist increment, behind a defaulted hook; the default tier is untouched (invariant 6). Carrying members and (unless tested) joint friction are refused on the tier until E12b. On the default tier a free body's body-frame velocity is advanced with the explicit bias -omega x v, amplification sqrt(1 + (omega h)^2) per step (29 to 2e7 m/s at 411 rad/s over 16000 substeps: exp(13.5)); known first-order behaviour, stated in the spec section and measured in a test; changing the default tier's Free update would move every baseline with a rope-hung payload, so it is the owner's call. The rub's measured effect on six shipped cases: no status changes (ruling 28's follow-up in the report). | planned default; the default tier's Free update is the owner's |
| 30 | E11 re-review: the static solve stalls on the gantry and fails above about 7 kg; its matrix held the springs' stiffness but not the geometric stiffness of gravity and loaded elements. | The solve is Newton on the full tangent of the static residual (K plus the missing part by central differences, fixed step, deterministic), the existing acceptance test as its line search; it must converge on G16 from 1 to 20 kg with a solve count independent of the mass (fix round E11d). | planned default |
| 31 | C4 review: the single-mode bound does not bound the coupled radius; a turning parent was sampled at the nodes only (a peak of 1.0044 between nodes at 0.9999 and 0.9988); joints that move the foot without a bounded range were checked at the load position only. | The decision is the sampled coupled radius alone, stated as a guard, not a proof: every load node, both ends, 16 samples per node interval and a golden-section refinement to 1e-6 of the length; a carried joint that can move the foot without a bounded range is sampled over the whole span; several carried joints are sampled independently; no pinned state hash (the bits differ between platforms): identity with the base rests on the untouched step code, the writer's recorded comparison and CI's baselines; the run-time validity record of ENG-052 is the backstop for what the search can miss. | planned default |
| 32 | E14 and its review: the manifold is correct (400 random pairs against a brute-force overlap polygon to 9e-16) but G16 at 0.05 kg still ended non-finite; the cause is the Coulomb branch of contact friction above the slip speed, explicit along the slip with mu lambda taken at the step's start (mu 0, or a slip speed high enough to keep the implicit branch, runs clean; an end-state active set with the friction unchanged still diverges). | Contact friction takes ENG-014's form at every contact point: an implicit damper mu lambda / max(abs(u_t), v_s) frozen at the step's start rate over the whole tangent plane (brief E14b); dissipative for any end velocity, exact in steady sliding. It moves every sliding contact's bits, planes included: the writer lists the shipped cases' changes for the landing. The face-contact threshold phi / 4 is a convention with a stated force jump at the threshold. Open: a cylinder cap on a box face keeps one point (shipped cylinders: the three motor shafts). | planned default |
| 33 | E14b and its re-review: a sphere rolling down a slope at 0.97 m/s reads a normal force of 28 N against m g cos a = 9.2 N; the default tier moves a Free joint's position with the start rotation while the velocity lives in the rotating body frame, and a contact must cancel the mismatch each step with a force m omega x v that does not shrink with the step (engine probe: 19.4 mm sideways drift and 0.97 to 1.171 m/s in 1 s of free flight at 19.4 rad/s). | Supersedes ruling 29's "the default tier is not changed": this is a defect, fixed on the default tier in brief E15 (the velocity transported by the step's rotation, the position moved with the end rotation and end velocity; the SE(3) exponential alone leaves half the force). Every baseline with a moving Free body (every rope-hung payload) moves; E15 lists the shipped cases' changes and X1's regeneration absorbs them. E12b checks the same oracle on the tier. Also from the re-review: a cylinder cap on a box face needs its own manifold brief (not urgent for the shipped shafts); hull face building is capped by vertex count with an error; the one-point threshold weight is considered and not taken. | planned default; the owner may overrule (baselines move) |
| 34 | E11 after five fix rounds (review of e948f3b): the Newton solve is real, but the rule that keeps force-free coordinates still is a proxy; on G16 it takes 176 solves at the rated load, errors at 7 kg, and the y axis moves 0.24 micrometres. | The static start lands in landing 4 as the opt-in option it is, with the measured range and limits stated in ENG-054 (the row's claim of 1 to 20 kg was the previous commit's measurement and is corrected on the integration head); no shipped case requests it, and X1 does not switch the gantry to it before brief E11f lands (neutrality judged per iterate in the null space of the active rows: reduce the tangent with Z spanning null(J), eigen-decompose, a direction within the measured difference noise takes no step or is the unsupported error). | planned default |
| 35 | E12b review (ceb2915: accept with fixes, do not land until green): on the tier a Free body's linear velocity mixes frames within a step (a resting sphere spinning at 50 rad/s gains h omega g t / 6 = 0.0245 m/s in 0.3 s; the rolling sphere is 1.5 to 14.5 percent fast; a tumbling box gains 1.2e-5 of its energy in free flight), and a friction-held body drifts in position by -h a / 2 per step because only normal rows take the backward Euler position. | Fix round E12b-fix: a Free joint's linear velocity is carried in the step frame (the body frame at t_n) for the whole step, with the transport term added to the force and one configuration update from q_n (the reviewer's working script, second order kept); the position projection runs over every active row, friction rows included. The second is an amendment to ADR 0017's "Coupled solve" row ("onto the active normals" becomes "onto every active row") for the owner. Oracle 10's bound is the default tier's tail on the same fixture, not 1e-5. | planned default; the ADR amendment is the owner's |
| 36 | E15 and its review (717bc2f: accept with fixes): the default tier's Free update is fixed (free flight at 19.4 rad/s: 19.37 mm and +20.7 percent in speed before, 1.2e-15 m and 2.1e-14 after; the rolling sphere 28 N at 0.97 m/s and 209.7 N at 3.16 m/s before against m g cos a = 9.2 N, 1.4e-5 relative after); shipped statuses unchanged, G3 byte-identical, criteria moving in the sixth to ninth digit. One test of E14b's is phase-dependent (it counts a contact spring's energy at the entry step). The angular part keeps its explicit gyroscopic term. | Fix round E15b: the tumbling tests bound each step's rise by the entered points' spring energy and assert the mechanical energy alone never exceeds its start; the transport is kept out of the bias (no extra factorisation); the Free root's recorded reaction is formed before the carry. Open for the owner: the explicit gyroscopic torque gains (1/2) h^2 g^T I^-1 g per step (1.25 percent a second on a tumbling box; divergent at 411 rad/s and 1 ms): the second-order tier is the remedy; an implicit gyroscopic term on the default tier would be its own brief. | planned default; the gyroscopic item is the owner's |
| 37 | E11f and its review (87cb724: accept with minor fixes; fit for X1 at the gantry's rated and overload loads): neutrality is judged per iterate in the null space of the active rows, block by block in dependency order; G16 from 1 to 20 kg converges in 9 to 14 solves with the undriven axes and shafts exactly unmoved and the x and y belts at round-off; the boom and link solve. Above the rated load the first tick after the solve shows a drop in the lift belt (0.9 percent at 10 kg) that is the stepper model reading the held-to-solved jump of the shaft as a speed, not the solve. | Closes ruling 34's limits once E11g's four minors land (an SVD for the neutrality test, the threshold's meaning stated, bit identity promised per platform, the stepper limit stated). X1 may switch gantry cases to the static start at the rated and overload loads. Open for the signal layer: the stepper taking its rate from the difference of shaft angles sees a pose change without motion as speed; a note for X1 and a later brief. | planned default |
| 38 | Owner 2026-12-12 (was open): oracle 10 of brief E12b (the box held flush against a wall on the tier). The fix brief's two bounds are ill-posed: a two-sided 5 percent band on the rocking tail against the default tier's fails the tier for a lower tail (1.036e-4, 1.059e-4, 2.188e-4 rad/s against 1.044e-4, 1.359e-4, 6.889e-4 at 4.536, 0.5, 0.05 kg); the rotation gap against the vector sum of h omega cannot resolve 1e-9 rad (the default tier's own gap is 2.7e-8 to 2.7e-6 rad). The writer's edit to replacement bounds was blocked by the session's permission check; not worked around; the test is committed red as specified (ee9f14e) and the branch does not land. | The reviewer's independent statement, offered as the replacement: both tiers damp the tail with the same element (the stick-regime friction damper against the contact's restoring moment), so the tail's size is the landing transient's leftover rotation times that rate and no ratio of tails is physical; assert instead the decay rate over [1.8, 2] s within 5 percent of the default tier's (measured 0.504, 0.496, 0.507 1/s against 0.504, 0.493, 0.511), the rate falling monotonically, the tail below v_s / a = 2e-3 rad/s and the per-step energy non-increasing; and for the rotation, the gap against the rotation composed step by step from exp(h omega^) (default tier 3e-18 to 4e-17 rad; tier 2.4e-9, 1.9e-8, 2.6e-6 rad and falling: corrected 2026-12-12 from a misquote, the reviewer's own binary prints these), its growth over [1, 2] s at most 1e-7 rad (the drift before the fix was 3.8e-3 rad). | OWNER 2026-12-12: the reviewer's replacement bounds, all three (decay rate within 5 percent and falling, tail and energy bounds, rotation against the step-composed reference with growth at most 1e-7 rad) |
| 39 | Owner 2026-12-12 (was open), second part: the bound on the tier's residual swing for a light box held by frictionless contact (brief E12b-fix2, 83c44cb). The two-solve rule (the bias re-evaluated at the coupled end state on steps with an active row) removed the wrong tilt (0.052 rad to about 1e-7 rad at 1, 0.5, 0.25 ms). What remains is a pendulum swing about the wall normal, excited by the rule's residual in the landing transient: 3.48e-3, 2.60e-4, 2.45e-5 rad/s at 1, 0.5, 0.25 ms (order 3 or better), decaying 2.8 percent a period (the default tier 3.2 percent: neither damps it away); and an energy rise of 1.84e-12 J per step at 1 ms against a 1.1e-12 J bound (real, falling 370 times to 0.5 ms). The coordinator's bound (within a factor of 2 of the default tier's 3.6e-5 rad/s) compared two artefacts: the exact tail is zero. The writer met it only at 0.25 ms and left 1 ms with an order check alone; no bound was changed after that was found. | The reviewer's proposal: assert the amplitude not growing (3.82e-3 at 1 s, 3.02e-3 at 4 s), the swing's energy below a ruled fraction of the contact's elastic scale K_n delta^2 / 2 (measured 1.1e-6 of it at 1 ms), and order at least 3 in the step. The owner rules the fraction, or asks for the excitation to be removed first. | OWNER 2026-12-12: A, the reviewer's three checks; the fraction 1e-5 of K_n delta^2 / 2 (the coordinator's recommendation, taken under "go with your defaults"); the per-step energy bound at 1 ms is dropped |
| 40 | M1 review (369a97f: accept with minor fixes): two writers were unclassified under ruling 18. | `Facade.write_file` writes the client's text verbatim (the client owns the file's bytes; the facade neither normalises nor preserves, so an LF save over a CRLF design makes it LF); CSV exports are LF like every fresh file (both writers set the csv module's line terminator to a newline; the coordinator's first reading, CRLF by the csv default, was wrong and the writer corrected it from the code). INV-021's scan is the first line and the per-writer unit cases the second; ruling 18's fixtures clause is not enforced in `tests/` (194 of 197 `write_text` calls pass no newline): a later sweep. New rows: INV-021, TST-049. | planned default; INV-021 and TST-049 are new rows for the owner |
| 41 | E13 review (4e5553a: accept with fixes, three majors): the force law and every oracle were confirmed independently; G3 is byte-identical. The static start refuses a rope under any side load (a wind, or a dead 0.63 N push on the base commit too: the limit is the static start's, not drag's); the builder discarded a payload rope's drag failures and notes; the case payload's drag is implicit; no drag value is sourced; a recorded state hash would differ between compilers. | Fix round E13b: ENG-053 and ENG-054 state the static start's limit and rope drag in a wind under a static start is refused by name; the payload keeps its drag whenever the model states an air density (a payload is a body like any other), made visible by a report line and controllable by an explicit form in the case; `wind` without an air density is a build error; every default coefficient, Reynolds range and the rope diameter is labelled "placeholder, not sourced", with candidate sources listed for the gantry team as not read; the hash is replaced by a side-by-side comparison. Owed, its own brief under E11: the static start on side-loaded stiff ropes. | planned default; the payload's implicit drag is the owner's |
| 42 | X1a2 and its re-review: G15's deflection is continuous in the carried foot's position (the hinges sit at (j + 1/2) l; the first review misplaced them), but ENG-052 puts a carried couple's share w_k C on the segment after node k, so the couple enters about half a segment past the foot: on rail_y with the payload hung 3 cm off the joint the engine reads 5.0864e-5 m, 4.0 percent below the same chain with the couple in the foot's own segment and 2.7 percent below the continuum, and a mirrored hang point gives 5.458e-5 m against 5.089e-5 m. | Fix the engine, do not record the bias as G15's target: brief E16 gives the couple a share that is continuous in s, mirror-symmetric and convergent to the continuum, with the force's lever rule unchanged; G15's target stays the continuum's closed form within its 2 percent band. X1b holds G15's rail_y entry out of the baseline until E16 lands. Also from the re-review: one evaluation start for every gantry case (2 ms, before the lift brake's handover at 33 ms, which is judged); ACC-038 stays open (the test checks the stepper model against its own table; it now cites SIG-033); TST-048 to say a later start is only for a named warm-up, never straddling a designed event. | planned default |
| 43 | E16 with E16b and the re-review (ce2d8d9: accept): the couple is split by the lever rule between the stations X_m = m l; integrity reads the carried moment from the nearest clean samples each side of the foot in both tiers (one sample is off, o = c + 1; lines o - 2, o - 1 and o + 1, o + 2), equal to the continuum to 3e-15 on the reviewer's chain in both half-segments, at a hinge and at a station; the old lower-half line read 0.43 to 0.83 N m off. Two side effects: the longer lines over-read own weight by up to 15 w l^2 / 8 (rail_y 0.0551 N m, 0.13 to 0.94 percent above true, conservative in sagging; rail_x 0.0138 N m, possibly low by that much in its hogging ends, inside the 3 w l^2 line of record); the clamped-root stub bound covers the whole first segment (G8 2.64 to 5.74 N m), since station 0 is the parent. G16 rail_y safety factor 30.294 (before E16) to 30.118. | Land E16 with E16b (landing 8). X1b records G8's rail_x safety factor under the widened stub and G16's governing row (foot, couple, half-segment). Owed, optional: add the known v_0 C back to sample 0 so the root keeps a clean line and the stub narrows again. | planned default |
| 44 | X1b and its review (245caa7, accept with fixes; 3b34e62 the coordinator's spec fixes): G15's rail_y target is the continuum's peak under own weight, F and C at the foot, 5.2378018e-5 m at 0.25 m (mid-span 5.2287e-5 m); the chain's largest node reads +1.13 % above it, a first-order term (the segment holding the foot tilts by the continuum's slope, 2.21e-5 rad, and the node sits l / 2 from the station, 6.9e-7 m), measured 5.29801e-5 m, +1.150 %, 0.85 % of the band left; the mirror case 2.48e-8 m against a 1.91e-7 m bound (the copy also moves the frame's end posts 6 cm, else BLD-022); the baseline regenerated whole, 99 entries, 30 moved, no status change, each predicted; ACC-045 converted (G1 twice, identical; the seed leg shows only that the seed is recorded, start_x is the sensitivity check). G8's rail_x safety factor 88.01 to 30.81 under E16b's widened root stub (the minimum with the foot at 0.0252 m): conservative, a factor of about 2.9, no verdict near 1.5. | The first-order node term is stated in INT-006 and ENG-052. Round 7 owes ruling 43's narrowing (v_0 C added back to sample 0), since a design near its limit would fail on the stub bound alone. | planned default |

## Round 5 rulings (owner answers when available; the planned default applies until then)

| # | Question | Planned default | Status |
|---|---|---|---|
| 1 | Milestone 3 retires MuJoCo: every case on the native adapter, PHY-025 baselines, PHY-026 MuJoCo out of runtime and CI; fallback per ADR 0004 only if the contact solver or the differential check fails by the gate | retire | owner 2026-11-11 (amendment); owner confirmed 2026-11-15 |
| 2 | Rope model: lumped chain of point masses, unilateral tension springs with damping, slack below rest length, driven-end length change; the gantry payload hangs on one rope from the hook; a rope pendulum joins the rigid one (ACC-037) | ADR 0016 | open (owner reviews the ADR); owner confirmed 2026-11-15 |
| 3 | Tier 2 split (ADR 0010): M3 yield offset and rope snap; M4 buckling collapse and fastener break | as stated | open; owner confirmed 2026-11-15 |
| 4 | Halt on a tier 1 crossing: test-case field, default false | as stated | open; owner confirmed 2026-11-15 |
| 5 | Tier 1 integrity party in C++ (`core/integrity/`); tier 2 checks as Python plugins over the recording | as stated | open; owner confirmed 2026-11-15 |
| 6 | Gantry structural placeholders: PETG printed 0.5 m rails with a placeholder rectangular section, static 1 cm target with dynamic reported, safety factor 1.5, swing limit 0.1 rad, settle 5 s, four segments per rail | as listed | open, gantry team |
| 7 | Materials: conservative printed defaults with wide spreads; tabulated temperature dependence, out-of-range lookups are errors; overrides in a design-referenced file; printed strength axes in-layer across the build direction, interlayer along it, cosine-squared blend | as stated | open (strength axes model owed by the owner) |
| 8 | G16 sweeps the two shipped stepper parts; LIB-017 end to end with it | as stated | open |
| 9 | Milestone 2 cases stay on the bridge until X2 switches the suite in one commit | as stated | open |
| 10 | Belt compliance in the own engine; the bridge keeps rigid belts | as stated | open |
| 11 | Models and reviewers as round 4 | as stated | open |
| 12 | Windows: a native-adapter test MSVC blocks is Linux-only, recorded | as stated | open |
| 13 | Differential tolerance (PHY-021): 1e-6 relative for drive-free references; one step angle times the ratio per tick of commanded speed for driven cases | proposed | open, owner at the gate; owner confirmed 2026-11-15 |
| 14 | ADR 0016 (A's open issue): the rope damps only along its length, so swing decay for G12 comes from rotational damping at the hook attachment: the rope's top end hangs from the hook through a damped spherical joint whose damping is the design's `hook_damping` open parameter (and `hook_friction`), so the swing settle time is a design input, not a numerical artefact. E2 implements the attachment; the ADR gains the sentence. | as stated | coordinator ruling, for confirmation; owner confirmed 2026-11-15 |
| 15 | ADR 0016: snatch peaks are underestimated at 1 ms when the segment frequency times the step exceeds 0.2; recorded as an approximation line by the adapter when a rope's segment frequency crosses it. | record | coordinator ruling, for confirmation |
| 16 | D: the gantry's X rail is clamped at both ends and the engine's lumped beam supports only a clamped or pinned root with a free or roller end. The lumped beam gains a clamped far end (end rotation locked, translation constrained), with the clamped-clamped closed forms as references (midspan deflection P L^3 / (192 E I), first frequency 22.37 / (2 pi) sqrt(E I / (rho A L^4))); implemented in the native-adapter wave (brief N or a short E3). | add | coordinator ruling, for confirmation |
| 17 | D: lumped beam segment count stays the engine's default of eight per member (ruling 6's "four per rail" withdrawn; ENG-040's convergence sets eight); a design may override per member (BLD-018). | eight | coordinator ruling, for confirmation |
| 18 | D: design ropes have no DES requirement row; DES-046 "a design file shall declare ropes with their attachments, part and rest length (ADR 0016)" is added at merge-back and cited by D's existing schema tests. | add | coordinator ruling, for confirmation |
| 19 | D review: `breaking_tension` is optional on ropes; absent means the rope never snaps (ADR 0016); BLD-032 and LIB-020 rows say so. | optional | coordinator ruling, for confirmation |
| 20 | D review: lumped-beam calibration scales E to the recorded deflection and density to the recorded frequency (exact on the chain); a scale factor outside [0.5, 2] is recorded as an approximation line naming the member and the factor (the section or material is probably wrong); the lumped member's mass then differs from the real one, recorded. The 2 percent tolerance (T4) holds for eight or more segments; fewer segments are refused for a calibrated member. | as stated | coordinator ruling, for confirmation |
| 21 | Integrator (E1 and E2 review derivation): backward Euler on the springs loses amplitude (1 + x^2)^(-pi / atan x), about e^(-pi x) per period with x = omega h, and runs x^2 / 3 low in frequency; a midpoint rule on K and D alone cannot remove it, a global trapezoidal update destabilises the explicit bias terms (gravity, Coriolis: the rigid pendulum references), and it is not L-stable for contact. Ruled: keep backward Euler in milestone 3; rope and belt cases run at a smaller physics step (ACC-037 at 50 microseconds with the step stated in its row; G12 at 100 microseconds, 0.1 percent per period at 1 m); every rope swing and belt mode publishes pi omega h as an approximation line; ADR 0013's reserved second-order tier (Newmark average acceleration or generalized-alpha with a bias Jacobian, contact dissipation by rho_inf) is opened as a scoped milestone 4 item. Fidelity statement for the owner: belt and beam first modes stay over-damped under backward Euler at any practical step (10 percent per period at 100 microseconds). | as stated | coordinator ruling on the review's recommendation, for confirmation; owner confirmed 2026-11-15 |
| 22 | E2 review (ruling 15 reworded): the snatch flag compares the rope's fundamental sqrt(EA / (L M)) times the step with 0.2 (the segment wave frequency would flag every run); at that threshold the first snatch peak reads about 15 percent low, which the approximation line states. ADR 0016 amendment. | as stated | coordinator ruling, for confirmation |
| 23 | E1 and E2 review: ENG-019's oracle is the closed-form contact set (no reference library installed); ENG-042 asserts 2 percent (the N = 8 lumped critical load is 0.9872 of Euler's); the payload weld stays a penalty spring in milestone 3 and becomes a six-row fixed loop constraint with disable when the clamped far end lands (ruling 16); box-box and hull-hull contact keep one witness point in milestone 3 (payload-on-floor uses the per-corner plane form), noted in ENG-016. | as stated | coordinator ruling, for confirmation |
| 24 | R review: member end-loads (ENG-030, REC-004) are published in the member frame: x from the start to the end node, y and z the section's principal axes; the native adapter publishes that frame; the bridge's world-axis wrenches are rotated into it. | member frame | coordinator ruling, for confirmation; owner confirmed 2026-11-15 |
| 25 | R review: a section carries both bending axes: `I_y`, `I_z`, `c_y`, `c_z` (extreme fibres) beside area, torsion constant and shear areas; bending stress is abs(M_y) c_z / I_y + abs(M_z) c_y / I_z (plus axial); the rectangular, circular and tube placeholders fill all of them from their dimensions. | as stated | coordinator ruling, for confirmation |
| 26 | R review: only tier 1 crossings emit events of kind `integrity`; tier 2 model changes (yield offset, rope snap) emit `model_change` events naming the change; scoring fails a case on `integrity` events only. | as stated | coordinator ruling, for confirmation |
| 27 | Integrity configuration lives in `integrity.yaml` beside the design file (no design field); absent file means no tier 2 checks and no table for that run, so every existing run is unchanged. X1 ships `designs/gantry/integrity.yaml`. Fastener grade ratings in the catalog and mount plate theory are owed rows (gantry team, M4). | as stated | planned default |
| 28 | I1 review: milestone 3 reports the static deflection from the recorded end-loads with E I per support condition (resolving the interior load to one point reads low for a cantilever under a distributed load, 5/48 against 1/8; the clamped-clamped case is a least-squares fit), flagged `approximation: static deflection from end loads`; deflection from the recorded chain node poses is an X1 item on the native adapter. Tolerances 1e-9 relative (strength, buckling, fatigue, fastener, impact, resonance, rope) and 1e-3 (deflection) as proposed (T4). | as stated | planned default |
| 29 | I1 review: `core_builder` keeps `rigid_members=True` on the bridge until X2 (ruling 9), so a design with members and an `integrity.yaml` has no member series on the bridge today; the FAC-013 conformance test uses a flexible bridge build; the native adapter builds lumped members per the design. | as stated | planned default |
| 30 | I1 review: impact rows carry their own flag `impact_margin_below_minimum`; the fastener check reads ratings from configuration only (catalog grade ratings owed); the member axis for direction-dependent strength is the member frame x of ruling 24. | as stated | planned default |
| 31 | E3 review (rewords ruling 17): the lumped chain's clamped-clamped deflection error is exactly -4/N^2 (first frequency +2.49 percent at N = 8, +0.61 percent at 16), so the segment default is eight per member and sixteen for a clamped-clamped member; the engine refuses a clamped far end below N = 8. | as stated | planned default |
| 32 | E3 review (rewords ruling 20): the 2 percent tolerance holds from N >= 8 for cantilever and pinned-pinned members and from N >= 16 for clamped-clamped; calibrating a clamped N = 8 member would scale E by 1.067 and density by 1.120 (12 percent mass), so a calibrated clamped-clamped member below 16 segments is a build error. The builder rows (BLD-017 support conditions, BLD-018 defaults) move with brief N. | as stated | planned default |
| 33 | E3 review: at a clamped far end the twist about the member axis and the axial slide stay free in milestone 3 (planar bending tier; a fixed slide locks the inextensible chain); the torsion lock lands with the six-row constraint of ruling 23 in milestone 4. A payload release is `release_load(Payload)` emitting `LoadReleased` with source Payload (no `PayloadReleased` event); a second release throws. | as stated | planned default |
| 34 | I2 brief: a tier 1 crossing raises one event per (member or fastening, quantity) per run, at the first tick strictly over the limit, with no re-arm; tier 1 runs on the native adapter only (lumped members), and a bridge run with an `integrity.yaml` carries an approximation line saying tier 1 was not evaluated. | as stated | planned default |
| 35 | I2 brief: milestone 3 tier 2 yield is a placeholder plasticity rule: at the member end with the larger moment, the nearest node spring takes a permanent offset (peak |M| - M_y) / k with M_y = sigma_y I / c and k = E I / l, growing only when the peak grows; each change is a `model_change` event and the run names the rule as an approximation. | as stated | planned default |
| 36 | CI after the E3 landing: the Windows debug test step took 57 minutes (unoptimised MSVC on the 50 microsecond rope reference; the release test step takes 32 seconds), so Windows debug runs `ctest -LE reference` and the reference tier runs on windows-release only. Linux keeps both tiers on both compilers under sanitizers (about 20 minutes). | as stated | planned default |
| 37 | N review: joint travel limits, joint friction and the per-step joint drive belong in the engine, not the adapter (ADR 0013: limits are solved at the velocity level with position stabilization; ENG-013, ENG-014 and ENG-051 are the rows of record). Brief E4 adds them to the engine; brief N3 then removes the adapter's penalty limit, damper stick and drive terms. This also answers the owner's 2026-11-05 note that the stepper hold is re-decided when the native adapter replaces the bridge: the hold is the engine's implicit joint spring, set per step. | as stated | planned default; owner re-decision owed at the gate; owner confirmed 2026-11-15 |
| 38 | N review: joint friction stays regularised in milestone 3, the same law as the rope attachment and contact friction (rulings 14, 23): a joint loaded below its friction force L < F creeps at v_s L / F with v_s the slip threshold (1e-4 by default), published as an approximation per run; a true stick state is a milestone 4 item with the second-order tier (ruling 21). | as stated | planned default |
| 39 | N review: a joint drive acts through its transmission's efficiency by power direction on the native adapter, lossless at zero shaft speed so the static sag K q = tau stays exact; the bridge's lossless drive (PHY-034 row) is a stated bridge approximation. | as stated | planned default |
| 40 | N review: `RopeTension` across the kernel carries both values, `tension` at the load end and `max_tension` over the segments, with `slack`; `PhysicsOutputs` gains the step's model-change events, accumulated across engine steps within a tick and delivered once. Kernel contract change, owner-reviewed at the gate. | as stated | planned default; owner confirmed 2026-11-15 |
| 41 | N review (rewords ruling 13 for driven cases): native against bridge on G3 differs by exactly three quanta of 12.5 micrometres in x (a homing-latch shift of two ticks) and 1.4e-5 m on the lift; the differential tolerance for a driven case is one full motor step times the axis ratio in position, three control ticks in time, plus the computed coupling sag; drive-free references keep 1e-6 relative. The bridge deviates from the kernel contract in two places (joint positions from the start coordinate, linear velocity at the centre of mass); X2 converts both before comparing. The adapter is selected by the run-configuration field `physics.adapter` (case or `--set`), recorded in the run identity and the archive, never by the environment. | as stated | planned default; owner confirmed 2026-11-15 |
| 42 | E4 review: the engine's per-step joint drive is additive: it adds a spring-damper on top of the joint's model stiffness, damping and rest and never overwrites them; `clear_joint_drive` removes it; the rest passed is the end-of-step rest. | as stated | planned default |
| 43 | E4 review: a joint limit is an anticipatory velocity row s v >= -gap / h that lands the step on the bound with no position projection, so the crossing step adds no energy (the overshoot-then-clamp form could add up to (omega h)^2 of a coupled inertia's kinetic energy once per engagement); a start coordinate outside its limits is a model error. | as stated | planned default |
| 44 | E4 review: `scheme_decay` is published for driven joint DOFs only, each step, with omega from the total stiffness and the effective inertia; a DOF coupled through a compliant transmission uses the lower root of the two-DOF pair; beam nodes and undriven sprung joints publish nothing. Per-joint friction, damping, limit and drive values are model values under ENG-049 (`InvalidModelError`). | as stated | planned default |
| 45 | N re-review (rewords the published line of ruling 21): a run's approximation line for an oscillatory mode publishes x = omega h, the amplitude kept per period (1 + x^2)^(-pi / atan x) and the frequency ratio atan(x) / x, never the small-x form pi omega h (a gantry flexible rail at 1 ms has x = 1.30: 3.4 percent of the amplitude kept per period, frequency 30 percent low); a mode with x above 0.2 is flagged unresolved at this step. | as stated | planned default |
| 46 | N re-review: the contact rest penetration and friction stop references (PHY-029, PHY-030) hold on the native adapter only; the bridge differs by its model (its normal stiffness is not a spring, its friction loss is a soft constraint), recorded as a bridge approximation, with the adapter-neutral assertions (rest, drift, summed force m g) still run on the bridge. | as stated | planned default |
| 47 | N3 review: ruling 39 is unachievable as worded (the engine switches the transmission gain on the sign of the power, so a settling shaft never sits at exactly zero speed and every sag in [n eta, n / eta] F / K is an equilibrium; measured +3.2 % belt, +0.28 % gear). Options: reword ruling 39 to the band and publish it, or regularise the switch. | Regularise: the gain passes linearly through n inside a threshold shaft speed (the engine's `friction_slip_threshold`, frozen at the step's start rate, as ruling 38 does for friction), so the static sag is exactly n F / K and the approach creep is published; brief E5 | planned default |
| 48 | N3 review: the self-locking lead screw holds only while the shaft velocity stays bitwise zero (inertia condition J > n (h^2 k + h c)); a realistic rotor coasts once round-off moves it: an engine defect against ENG-044. | The engine holds a self-locking screw by a one-sided velocity row on the shaft (no motion in the back-driving direction unless the shaft's own drive or applied torque pushes that way); lowering under a drive stays unresisted in this tier (ENG-044 as written); brief E5 | planned default |
| 49 | N3 review: the adapter's `substeps` has a producer and a test but no run-configuration field sets it; with substeps above one every substep gets the tick-end drive rest, so steady lag is not exact. | `substeps` stays (the small-step rope and belt cases of ruling 21 use it); the rest is interpolated per substep; a run-configuration field for it is X1's when a case needs it; brief N4 | planned default |
| 50 | I2 review: the writer let the `integrity.yaml` halt value apply when a case leaves `integrity.halt_on_crossing` unset, so a case can halt without saying so. | Ruling 4 stands: halt is the test case's field, default false; no fallback to `integrity.yaml`; brief I2b | planned default |
| 51 | I2 review: a halted run reports end reason `end_time` with the halt line among the approximations. | A real end reason `integrity_halt` through the driver, archive, facade and scoring; the halt line is a report line, not an approximation (INT-026, invariant 7); brief I2b | planned default |
| 52 | I2 review: tier 1 evaluates live loads with no design-load factor. | As INT-023 to 025 are written: no factor in the party; a case that tests the design load carries it (rated load + 15 % on the gantry is the case's data) | planned default |
| 53 | I2 review: rope snap is not gated by `integrity.yaml`. | Rope snap is a tier 2 entry of `integrity.yaml` like yield: absent = no snap (ruling 27); brief I2b | planned default |
| 54 | I2 review: the yield oracle is asserted at 1e-3 against a derived bound of 2.3e-4 and no spec row carries it. | The INT tolerance row carries the derived bound 2.3e-4 (measured 8.1e-5), the crossing ticks exact, the cross-check and free fall 1e-9 (T4); the yield offset follows the running peak (sign of the peak; a larger reversed peak replaces it), stated in the row as the ruling 35 placeholder; brief I2b | planned default |
| 55 | E5 review: the writer made the screw's lock row two-sided when the output force and the shaft torque are both zero (needed to hold from an unloaded start), with no rest condition, so a moving unloaded screw is stopped dead and a body-wrench torque on an unloaded shaft is blocked. | The two-sided row exists only at exactly zero start-of-step shaft rate with zero output force and zero own torque; own torque counts the applied generalized force, body wrenches, the joint drive and the model joint spring and damping; at zero speed the implicit damping takes the larger loss of the two sides (dissipative, no shift of the equilibrium); E5 fix round | planned default |
| 56 | Pace (owner question 2026-11-12): the briefs are sequential by dependency and the wall-clock goes to the build lock (one build at two jobs; each writer ended with a full sanitizer and Python run that the coordinator repeats at landing). | Owner: do both: writers keep filtered runs only and the coordinator's landing verification is the one full run; `tools/locked_build.sh` runs builds and ctest at eight jobs (`MECHSIM_JOBS`), still one build at a time; the presets keep two jobs for CI | owner ruling 2026-11-12 |
| 57 | X1b review: node-pose deflection is asserted against the continuum closed forms within the lumped chain's 2 percent and against the chain's own value within 1e-6; ruling 28 had 1e-3 for the end-load formula. | INT-006 tolerance: 2 percent against the continuum (rulings 31, 32) plus 1e-6 against the chain value; supersedes ruling 28's 1e-3 for deflection | planned default |
| 58 | X1b review: the `second_moment` shorthand leaves the fibre distances optional (the brief said required); strength then uses c = sqrt(3 I / A) with the flag `approximation: single-axis section` (exact for a rectangle, 13 percent unconservative for a solid circle). | Optional with the flag, never silent; a design that wants a strength result of record states the fibres (the gantry's rails do, brief X1a) | planned default |
| 59 | X1b review: the ACC-039 fixture matches the scheme-corrected settle time, 9 percent under the continuous closed form. | The acceptance fixture runs at a step where the scheme's correction is inside the tolerance, so the case is judged against the continuous closed form; the corrected value stays as a published line (ruling 45) | planned default |
| 60 | X1b review: the acceptance cases' own criteria are one-sided (a wrong period, decay, settle time, a zero deflection or a wrong frequency passes the case; only pytest fails). | The oracle lives in the case: two-sided criteria for period, decay, settle time, settled deflection and frequency, with the scoring statistics they need (a period about the mean of a pose-derived series, a settled final-window value); pytest asserts the score and that a perturbed model fails; a NaN or not-evaluated quantity is an unevaluable error, never pass or plain fail (invariant 7); brief X1c | planned default |
| 61 | X1b review: ACC-037's 2 percent amplitude tolerance over 20 periods is half consumed by the scheme's known loss at 50 microseconds (measured -0.98 percent). | Kept as ADR 0016 proposes; the owner confirms the ACC-037 to 043 tolerance rows at the gate | planned default |
| 62 | X1b re-review (accept): the reference designs (rope pendulum, rope spring, cantilever, simple beam) are drafts with open parameters so a perturbed run can be made with `--set`; they validate (every parameter has a default) but the release guards no longer cover them and the oracle constants become settable against fixed criteria. Reviewer suggests release designs with the perturbed copies made in the test's temporary folder. Also carried, low: the S1 perturbed run fails on the target band, not the settle time; the tier 1 limits table still indexes nodes by layout; perturbed runs do not exercise the frequency criteria or R1's amplitude; no shipped design uses the catalog section `steel_bar_10mm_1m` now (LIB-030 lost its acceptance coverage); a structural steel material is owed before a fixture safety factor is quoted (the bars use the placeholder bolt steel, E and density only). | Keep the drafts for milestone 3; the conversion to release designs with temporary perturbed copies and the low items go to the round's close-out list for the owner | planned default, owner decides at gate |
| 63 | X1a finding: a carriage joint on a flexible rail loads the rail's parent body, not the beam: the engine has no way to put a moving load on a lumped member, so the gantry's rails carry only their own weight and G15's stress and deflection do not see the payload. Options: (A) load-path coupling: the design names the joints a member carries; each step the engine reroutes the carried joint's reaction onto the two adjacent beam nodes (lever rule) and takes it off the parent, so end loads, stress, deflection and tier 1 see the moving load, while the carriage's own motion ignores the rail's deflection (published as an approximation with the measured deflection); (B) full coupling: the carriage rides the deflected beam through a sliding constraint between node bodies (a new constraint type; milestone 4 size); (C) leave it and state that G15 covers self-weight only. | A, as brief E7 after E6: it needs a neutral-model field (which joints a member carries), an engine change and an ADR 0010 note; B recorded for milestone 4 | planned default, dispatched after E6 landed; the owner's ruling 69 (A1) builds on it; owner confirms at gate; owner confirmed 2026-11-15 |
| 64 | X1a finding: the gantry's payload swing has almost no physical damping in the model (rope and attachment damping placeholders give at most 1e-4 of the energy per period), so the derived settle time is about 882 s against the 5 s placeholder limit; the numerical loss at 100 microseconds (0.18 percent per period) is larger than the physical loss, so ruling 21's one-tenth rule cannot be met at a runnable step. Peak swing passes its bounds. | ACC-026 (G12 settle time) stays a strict expected failure with the finding recorded; neither the physics nor the limit is tuned; the swing damping, the settle limit and whether the firmware gets a settling or anti-sway policy are owed by the gantry team (`docs/gantry-team-inputs.md`); the case states its numerical loss | planned default, owner decides at gate |
| 65 | I3 review: G15's rail_x reads a node-pose deflection of exactly zero. The lumped chain bends in one plane only (about the member frame's z; two-axis bending and torsion are the engine's next tier), and the gantry's rail frames put gravity along the frame's z, out of that plane, so the rails cannot sag at all. | Milestone 3: the design states each flexible member's frame so that the load of interest lies in its bending plane (the gantry's rails: vertical bending, frame y vertical); bending in the other plane is rigid and published as an approximation line per member; a build warning when gravity is entirely out of a horizontal member's bending plane; two-axis bending stays milestone 4. Brief X1d sets the gantry's frames; E7 reroutes only in-plane components | planned default |
| 66 | E6 (the lift jumping upward on an emergency stop at its lower limit; review: accept). Two causes: (a) adapter: with substeps above one, a drive whose spring law changes between ticks (a brake going from slipping to gripping) had its old rest interpolated under the new stiffness, a 405 N m kick; the adapter now blends the two ticks' spring laws per substep (stiffness and damping linear, stiffness times rest linear), identical to ruling 49 at equal stiffness; (b) engine: above the threshold speed the efficiency gain multiplied the end-of-step force, a non-symmetric coupling that adds energy when the power flow reverses within a step; the loss is now an implicit shaft damping c = alpha n F / max(omega, omega_s) with the lossless gain n in the stiffness term. | Amends ruling 47: the gains n / eta and n eta_back hold exactly for steady motion and the explicit torque; transients follow ruling 38's frozen-rate form (start-up from rest is slowed while c exceeds J / h); static sag, creep and the lock row are unchanged. An energy oracle (no drive, no input: kinetic plus gravitational plus elastic energy never increases) now covers limits, transmissions, the screw lock and a rope load | planned default (engine behaviour, owner confirms at gate); owner confirmed 2026-11-15 |
| 67 | E7 review (accept after a small fix round): the rerouted pair is explicit and lags one step; it is pure feed-forward when the rail's parent cannot move in the bending plane (the gantry's case), but on a parent free in that plane the lag is a negative damping in the member's mode and an undamped member grows when the carried mass exceeds the parent's. Also: at eight segments an off-centre carried load reads low by L^2 / (4 N^2 a b) (2 percent holds within about 0.27 L to 0.73 L); the carriage does not descend with the beam, so the beam's elastic energy P u is not taken from the carriage. | The engine refuses, at load, a carried joint whose parent is free in the bending plane beyond the derived stability boundary (an error naming member, joint and mass ratio; no clamp, no filter), and publishes the ratio below it; implicit (full) coupling is milestone 4; the position-dependent error is stated in the ENG-052 row; brief E7b | planned default |
| 68 | E7b confirmation (accept). Derived: an undamped member mode under the lagged pair grows exactly when r > (1 + x^2) / 2, r the carried share of the mass moving in the bending plane, x = omega h; the engine refuses on the full coupled spectral radius. Open, none blocking the gantry (its rail parents are fixed in the bending plane): the check is made once at the start position although r varies with the carriage's position along the span; the moment channel (a parent free in rotation about the bending axis) is not checked and can be unstable by the same recursion; the ENG-052 row's wording on mode coupling; an end-to-end `CoreDriver` test with a carrying member (comes with G15). | Close-out list for the gate: evaluate the check over the carried joint's travel and cover the moment channel before any design with a free-parent rail ships; until then the row states both limits | planned default, owner decides at gate |
| 69 | X1d finding on G15 (gantry on native, carried rails): the static checks hold (rail deflections under own weight, carriage and payload within 1.6 percent of the closed forms; end loads equal the weights carried), and after E6 the fastening forces at the stop are 1.39 and 1.34 kN against the 1.33 kN placeholder limit. But at the emergency stop rail_y, ringing at 50 Hz, drives rail_x, at 49.7 Hz, through the one-way coupling of ruling 63: rail_x stores 10.7 J where about 0.06 J is available (peak deflection 16.8 mm, safety factor 0.11). The one-way pair does work on the carrying member that the source never loses, and at matched frequencies it pumps without bound other than damping; the placeholder rails have equal sections, no stated damping and by accident nearly equal frequencies. Options: (A1) keep one-way coupling in milestone 3, publish the pair's work per member and flag the run unresolved when it is not small against the system's energy; G15's stop part stays an expected failure marked not valid until full coupling (milestone 4); (A2) pull two-way coupling into milestone 3; (A3) change the placeholder rails so the frequencies differ (rejected as tuning). Separate integrity defects found by the same run (design factor applied twice, strength from end moments only, no fastener rows, no window for the start transient) are fixed either way. | A1; brief E7c (work figure and flag) and brief I4 (integrity fixes) | **owner ruling 2026-11-13: A1; continue, the token budget is not a constraint for this round**; owner confirmed 2026-11-15 |
| 70 | Gantry review (X1a and X1d; land as the integration state after a fix round). The static oracles re-derive. The stop's pumping is confirmed as step-dependent, not physics: a decaying force at the member's own frequency gives a peak of (F0 / k) / (e x), x = omega h, about 12 times static here; two-way coupling would cap rail_x near the 0.06 J available. The coincidence of frequencies is itself an artefact: the one-way pair puts the carried body's weight and inertial reaction on the beam but not its mass, so the loaded rail rings at its unloaded frequency (about 50 Hz) where it would sit near 15 Hz. Integrity findings confirmed: the design factor applied twice, strength from end moments only (tier 1 over-reads from one interior point), mounts skipped by the post-run fastener check, no evaluation window. | (a) Brief I4 fixes the integrity findings: a case field stating the run carries the design load; the peak moment from node springs in both tiers; one fastener rule; a case field for the evaluation start. (b) Brief E7d after E7c: the carried body's mass is added to the member's node inertia for the deflection motion (lever weights, no added weight), which is the inertial part of the missing back-reaction and puts the loaded member at its loaded frequency; the position coupling stays one-way (ruling 63). (c) A flagged member's results are recorded as not valid, not fail (brief after E7c). (d) The rope's end-fitting mass becomes catalog data | planned default; (b) is new engine behaviour under the owner's A1, owner confirms at gate; owner confirmed 2026-11-15 |
| 71 | I4 finding: with strength now read from the node springs (exact against P L / 4, P a b / L, P L at a cantilever root; clamped ends within 0.4 percent), a carried load between two nodes is under-read, because the engine splits it onto the two nodes: low by at most F l / 4, 11 percent on the gantry's rail_y at mid-span. | Both tiers recover the peak without needing the force: the node moments are exact, the moment is linear on each side of the load, so the moment under the load is the intersection of the neighbouring segments' moment lines (exact for one point load in a segment, conservative for a load distributed within it); brief I4b. Also there: a yielded spring's moment uses its elastic rotation only; ACC-025's first-ramp bound becomes a-priori | planned default |
| 72 | Integrity review of I4 and I4b (accept, with follow-ups). Open: yield requests are issued before the evaluation start, so the release transient can leave a permanent offset; fatigue, impact and buckling still read the end sections only (a pinned rail's fatigue sees no bending); a carried couple (a force offset from the member axis) or opposite-sign loads in one segment can read low with nothing in the run saying so; exact closed forms asserted at 2 percent; a load inside a clamped root's half-segment stub under-reads the clamp by at most F l / 8. | No tier 2 change before the evaluation start; fatigue and impact read the same peak along the member as strength (buckling stays axial); a member whose carried joint reroutes a couple, or whose segment holds opposite-sign loads, gets a line and its strength row is marked with the bound of what is not resolved (C b / L for a couple), never silently low; exact oracles asserted exact; the stub bound and the eight-segment own-weight figure go into the INT row; a flagged member (ruling 69) is recorded not valid, not fail. Brief I5 | planned default; owner confirmed 2026-11-15 |
| 73 | Paired review of E7c and E7d (accept both). Derived and right: the pair's work, the factor 2, the added block B = m_c G^T G (no weight, nothing double counted, the reaction counted once), every loaded mode has abs(r) <= 1/2 so the lag cannot destabilise a loaded member. Findings: (1) the flag's base is the running peak of the quasi-static deflection, so one impulse desensitises it for the rest of the run; (2) the frozen added-mass block carries velocity, not momentum, so the ringing amplitude scales the wrong way as a carriage moves along the span (standing carriages are right); minor: rotary inertia of a rigidly offset carriage omitted, loaded frequency stated without "parent fixed in plane". G15 can stand as a one-way result of record when unflagged, on three conditions: the verdicts hold with deflection and stress scaled by 2.04 / 1.24 = 1.65 (all that "no flag" bounds), a second step size reproduces the ratio, and finding 1 is stated in the row. | Brief E7e: a windowed base for the flag; the step carries the added mass's momentum, with an adiabatic-invariant oracle for a moving carriage; the rows state the limits. The three conditions go into the final gantry brief X1f | planned default |
| 74 | Review of E7e: the momentum form for a moving carried mass is accepted (the mode's action is conserved to 0.3 to 0.5 percent as a carriage moves; a standing carriage is bit-identical). The windowed base is not yet a usable gate: on the gantry it flags settled rails whose deflection is near static, and the ratio differs between 10 and 20 substeps; the window length used the scheme's own decay, and no test had gravity on. | The flag's definition (brief E7f): a window in physical time from the member's node damping only, with a fixed cap; the ratio formed relative to the member's own static shape; the base floored by the static deflection of the carried weight at the current foot point; evaluation from a stated start time (the case's evaluation start) so a release from straight is not judged; gated by a test of a settled loaded member under gravity at two step sizes | planned default |
| 75 | Review of I5 (not accepted: one fix round). Sound: yield gated by the evaluation start; fatigue and impact oracles; the not-valid state is an error with its reason, deterministic. To fix: the carried couple was covered by a blanket bound abs(C) that nearly doubles a reading (15.9 against a true 8.4) and only in tier 2; a not-valid crossing still halts and scores a plain fail under halt; fatigue picks its section by peak stress, not damage; rope snap is not gated by the evaluation start. | The exact rule in both tiers: with the foot point s known from the carried body's pose, the moment just left and right of the load is read from the two neighbouring pairs of clean spring samples, exact for a force and a couple, so no bound; a bound stays only for couples inside a cluster of loads, too few clean samples near an end, and own weight within the loaded span (conservative). A not-valid crossing neither halts nor fails. Fatigue governs by damage. Rope snap waits for the evaluation start. `RecordView.validity` and the archive's `carried_validity` are contract surface for the owner's review. Brief I5b | planned default; owner confirmed 2026-11-15 |
| 76 | E7f (the flag redefined per ruling 74; diagnosis on G15). The reroute is sound: on a settled rail the quasi-static sum equals the foot deflection (ratio 0.998). The remaining flags are a ratio of two tiny numbers: with a carriage near a support the quasi-static deflection falls as s^2 while a 15 micrometre ring falls as s; the ring comes from the y belt's undamped drive mode at 50.8 Hz beside rail_y's 50 Hz mode, whose amplitude depends on the step (an unresolved mode by ruling 45). | The base's floor is the static deflection of the carried weight at the worst foot position over the carried joint's travel, not at the current foot: a ring small against the member's legitimate carried deflection cannot flag wherever the carriage stands, and a member pumped to several times that scale still does. "No flag" bounds the deflection relative to the static shape within 2.04 times the larger of the windowed quasi-static peak and that worst-case static value. The belt mode beside the rail mode goes to the gantry team's list (belt damping is a placeholder) | planned default |
| 77 | Review of E7f (accepted as implementing rulings 74 and 76; G15 not yet a result of record). The flag samples the deflection at the foot but floors it on the member's scale, so with a carriage near a support the member's peak elsewhere could reach many times the scale unflagged; the dynamic ratio rises as the step is refined on both rails, so only the verdict reproduces, and the 30 percent agreement figure is fitted, not derived; the driver does not yet pass the evaluation start. | The flag is member-wide: the largest nodal deflection relative to the static shape against the larger of the windowed largest nodal quasi-static deflection and the worst-case static carried deflection (brief E7g). Reproduction: a result of record needs the verdict to reproduce at three step sizes and states that the dynamic ratio does not converge while the placeholder rails and belt are undamped (their ringing is set by the scheme's damping; ruling 45's unresolved modes); no agreement tolerance goes into the row. The driver wiring is in brief I5b | planned default; the undamped placeholders are the gantry team's |
| 78 | Review of E7g (accept): the member-wide flag is right and G15's rails are flagged by it legitimately: with the carriage 6 mm from a support rail_y rings at 4 to 5 times its legitimate carried response. The placeholder rails and belts have zero damping, so ringing is removed only by the scheme's own decay and the levels do not converge as the step is refined. Options: (a) physical damping in the design data; (b) a static start in the engine; (c) both. Reviewer: (a); a static start removes only the release transient, which the evaluation start already excludes, and leaves rings excited by the move; zero loss is unphysical, not neutral. | (a), brief D2: a modal damping ratio as design data for flexible members and compliant transmissions, converted by the builder; an undamped member or transmission always gets a line. The gantry's placeholders are fixed in advance at the low end of the published range, not adjusted afterwards: rails 0.01 (loss factor 0.02 for printed PETG), belts and the lift screw 0.01; each flagged as owed by the gantry team. If a rail is still flagged at three step sizes it stands as not valid (ruling 69). Static start stays milestone 4. The flag's limit stays 2.04 with the stated conservative cases (the sharp nodal bound is 2.09 on a pinned span, about 2.5 for a cantilever loaded near its root) | planned default; the damping values are the gantry team's to replace |
| 79 | Re-review of I5 after I5b and I5c: accept, on the condition that the stale Strength rule row is rewritten in the same stage commit. Closed: the exact carried moment in both tiers, not valid neither halts nor fails, fatigue by damage, the engine-set flag end to end. Open: the row still describes the superseded rule (R-18); a hogging under-read of at most 3 w l^2 where a couple's step sits on a hogging extremum is stated in the row only; the integrity binding includes the native adapter's header to read the live flag (invariant 5) and reads an out-of-range member as valid; fatigue histories can mix positions under a moving load (over-count only). | Brief I5d: the rows rewritten to the code; a run line wherever the under-read can occur (a curvature term from three clean samples a side, which would remove it, is recorded for milestone 4); the party takes the validity from a neutral source the physics binding fills, with a typed error for a bad index; the limits keys `carried`, `member`, `bodies` are additive with no format bump (owner's contract review) | planned default; owner confirmed 2026-11-15 |
| 80 | Review of D2 (no algorithm defect; one small fix round): the conversions derive (stiffness-proportional damping gives every mode beta omega / 2; the measured +0.5 percent in the decrement is the scheme's x / (2 zeta)). Questions for a ruling before the cases run: the ratio is anchored at the member's unloaded first mode and the belt's build-time mass, so the loaded gantry realises 0.0054 (rail_x) and 0.0072 (rail_y), below the 0.01 stated; the rope's before-evaluation line reads the recorded per-step maximum, not the engine's held value. | The anchor stays where it is (unloaded mode, build-time mass): that is the definition in the rows, it is the conservative side (less damping when loaded), and moving it after seeing the numbers would be tuning; every run prints the realised ratios, and the gantry team's list gives stated and realised values. The recorded maximum is accepted for the rope line, with the row saying a substep-only exceedance gets none. Decrement tolerances: closed form 2 percent, scheme-corrected 0.2 percent. Brief D2b | planned default; owner confirmed 2026-11-15 |
| 81 | X1f (the gantry's G12 and G15 run for results of record at 10, 20 and 40 substeps, no tuning). G12: peak swing passes its limit and its derived bounds (0.013 and 0.011 rad on the move against 0.038 and 0.036; 0.045 at the stop against 0.068); the lift stays on its limit through the stop; the settle time is an expected failure (derived 1135 s against 5 s, ruling 64). G15: settled deflections and rail_y's settled stress match the hand oracles (1.0806 mm against 1.0977; 8.77 MPa against 8.78); the fastening forces are far inside their ratings (at most 490 N against 2 kN); rail_x's deflection passes (1.13 mm) but its safety factor is 1.42, 1.41, 1.28 at the three step sizes against the 1.5 placeholder, the peak at the lift landing in the stop; rail_y is flagged not valid from 8.3 s at all three step sizes with a ratio that grows as the step is refined (2.76, 3.63, 4.11). The hook's recorded acceleration is 3.3 m/s^2 in y where the smooth ramp allows 0.099: the firmware's step train rings the lightly damped belt mode. The loaded rail frequencies are above the rigid-payload estimate because a payload hung on a rope is not in the carried mass (it reaches the rail through the rope's tension only). | Milestone 3 records G15 as not established: ACC-029 and ACC-030 stay strict expected failures whose reasons name rail_y's not-valid flag under one-way coupling, rail_x's safety factor against the placeholder, and the placeholder values owed; ACC-026 as ruling 64; ACC-025 passes with its a-priori swing bound, and the hook-acceleration allowance is a new expected failure naming the step train. No further engine work on G15 in this milestone: two-way coupling and a rope-hung payload's effect on the rail are milestone 4; belt and rail damping, rail sections, the settle limit and the minimum safety factor are the gantry team's. The gate reports this plainly | planned default; **the owner decides at the gate whether milestone 3 passes with G12's settle time and G15 recorded this way** |
| 82 | Review of X1f (accept after a text-only fix round; no tuning found; the bounds, the 8.78 MPa oracle and the 1135 s settle time re-derive). Corrections: the "engine defect" about rope-hung mass is not one (a payload on a rope is not a rigid mass on the rail; the one-way oracle with tree-carried bodies gives 36.23 Hz against the measured 36.25); rail_x's 22.7 Hz matches no estimate yet (open, to be settled against the model's own eigenfrequency before the gate); the acceptance stubs must not be convertible by a 10-substep pass alone; G12 should carry the same evaluation start as G15; the baseline's one-tick change on the bridge's G6 needs its cause confirmed; the gantry team's list understates the static factor a rail needs under the validity bound (about 2.1 times, 3.06 at a ratio of 1) and does not say the rail section placeholder is inconsistent. What milestone 3 can claim: G12's swing peaks within limit and bounds, not its settle time; G15's static deflection and stress against hand oracles, rail_x's deflection and the fastenings; no safety-factor verdict and nothing on rail_y. | Brief X1g. A not-valid flag makes not valid only the criteria and crossings that read the flagged member; a case with no criterion on it is not an error by the flag alone, and the run notes carry the line | planned default |
| 83 | X2 (the suite on the native adapter by default; stopped at its cap, continued as X2b). On native: G1 to G4, G8, G11, G13, G14 pass within the differential tolerance; G7 and G9 pass but a held position differs from the bridge by about 1 mm (the rope payload and the compliant lift belt against the bridge's fixed payload and rigid drive); G10 passes with its stall, re-home and slip events 8 to 20 ms earlier (compliant belts); G5 and G6 error because the adapter refuses a mass change on a rope-hung payload; P1 and P2 are identical on both adapters. The reference tier passes on native (PHY-023). The evaluation start for the gantry suite is derived once as 9 s (five loaded time constants of rail_x). | Brief N5 fixes the mass change; G5 and G6 return to the default adapter when it lands. One evaluation start for the suite; G1, which ends at 2 s, carries none and is reported as it comes out. PHY-024 (native matches the bridge baselines within the differential tolerance) stays a strict expected failure listing the misses and their causes: whether explained model differences satisfy the retirement criterion is the owner's decision at the gate (ADR 0004) | planned default; **owner decision at gate**; owner confirmed 2026-11-15 |
| 84 | N5 (a mass change on a rope-hung payload; review: accept). The adapter's payload list held only welded bodies; a free body at a rope's load end is now a payload for mass change and release (tension 9.8222625 to 19.6322625 N for 1 to 2 kg, the closed form within 1e-9). Open, latent: the payload is identified from topology, not from a document field, so a counterweight or hook block would also match; with two ropes ending at one body a release frees the first only. First native results: G6's criteria pass; G5 fails two criteria on native (the lift ends at 0.40 m where the case expects 10 cm). | Merge N5 into the X2 branch when X2b reports and chase G5 there. The payload's identity as a document field and the two-rope release go to the close-out list for the owner | planned default |
| 85 | X2b (X2 continued; five commits). The native adapter is the default; the acceptance tier on native has 60 passed, 16 expected failures and no new finding with G5 and G6 still on the bridge; G16 passes (every torque margin positive: lift NEMA 17 +0.053 N m, NEMA 23 +0.877; x and y NEMA 17 +0.344; the lift's cruise torque 0.325677 N m against the derived 0.325666); the one-batch run takes 1254 s for 19 runs (15 pass, G12 fails its settle criteria, G15 is not valid, G5 and G6 errored before N5); CI runs the long acceptance cases in their own job; the retirement table and the written removal plan are in. Open: G5 fails two criteria on native after N5; ACC-032 (missed steps per motor) was left an expected failure; ACC-038 not converted; the baseline lacks G16; CI times were estimates. | Brief X2c closes these: G5's cause found before anything else and recorded as a finding or reported as a defect; missed steps from what the recording already carries if it does; the baseline regenerated once and compared entry by entry; the batch and the two CI sets timed | planned default |
| 86 | Review of X2, X2b, X2c (accept after a fix round; no tuning found; nothing of MuJoCo deleted). Three majors: (1) the suite's evaluation start hides a start-up blow that is not a load case and not physics: G5's 1 kg payload puts 6011 N in its rope at 12 ms (peak 26229 N) where an unstretched release gives about 20 N; (2) the only lost steps G16 reports (NEMA 17 lift, 2) come from that blow, and the report's margins and missed steps are printed by the test, not carried by the simulator's report; (3) the PHY-024 comparison pools one tolerance (0.783 mm, the lift's sag under 5.5 kg) onto every axis, so G10's `slip_carriage_stopped` (0.73 mm, 295 ms) and G6's `lift_stopped` pass only through it, unlisted; the causes given for G7 and G9 are asserted, not shown (native holds tighter than the bridge, which added compliance does not predict). What the evidence shows: the reference tier on native, the pendulum at 1e-6, most gantry criteria inside the pooled tolerance. Not shown: the second retirement criterion, any multi-body differential, or why the rope start overloads. | Brief B3 finds and fixes the rope payload's start (a statically consistent start for the rope, generic); brief X2d then: per-axis differential tolerances with every miss listed and the exact list asserted; margins and missed steps in the simulator's report with a motor that must lose steps losing them in motion; the batch test tied to its cases; G7's and G9's difference explained with numbers; the retirement table restated. The rails still start straight (static start is milestone 4): the evaluation start stays for them | planned default; the retirement criteria remain the owner's decision at the gate; owner confirmed 2026-11-15 |
| 87 | B3 (the rope payload's start; part fixed). Cause found: the engine decides each rope segment slack or taut at the start of the step and holds it, and a segment exactly at rest length counts as slack, so a rope at rest length holds nothing in the first step, tightens one segment per step, and the load falls onto it (3750 N for 1 kg where the physics gives at most 20 N). B3 starts a hanging payload at its static stretch (peak 9.90659 N against a static 9.90657 for 1 kg; G5's start-up tension 9939 N to 16.4 N with no snap and no rail crossing, G7's 1995 N to 33.7 N). G16 still gets the blow: the lift belt starts unstretched, the hook dips, the rope goes slack and the slack rule repeats it. | Brief E8, engine: a rope segment's state within a step is consistent with the step's end state (taut at and above rest length), by an active-set iteration inside the step, deterministic, capped, non-convergence an error; oracles for a release at rest length (at most 2 m g) and a drop onto a slack rope (m g (1 + sqrt(1 + 2 d k / (m g)))); a rope that stays taut is bit-identical. Belts and rails starting unloaded is the static start of milestone 4 and stays behind the evaluation start | planned default (engine behaviour and possibly one ADR 0016 sentence: owner confirms at gate); owner confirmed 2026-11-15 |
| 88 | The X2 fix round (ruling 86) is split in two. X2d, now: differential tolerances per axis and per dimension, derived per criterion from the axis the quantity reads and the load that axis carries in that case (no pooled or borrowed tolerance); PHY-024 stays a strict expected failure and a companion test asserts the exact sorted miss list of record with each miss's cause; G7's and G9's held position (1.03 mm) and G10's event times (8 to 20 ms) predicted from the model (brake stop distance with a rigid drive against the belt's stretch and the rope; the belt's stretch under the stall torque against the mismatch threshold), within 30 percent an explanation, otherwise a finding; ACC-036 and the shipped-case unit test read `suite.yaml`; the `not long_run` tier from 29 minutes to under 15 on this machine with every CI job under 30, by a session run cache first, then moving full-length milestone 2 case runs behind the long-run marker with G1 and the pendulum still end to end on every platform, no new test dependency, no case shortened. X2e, after E8 lands on `wip/05-x2`: `missed_steps:<motor>` and `torque_margin:<motor>` as scoring quantities from the record and the library, G16 criteria on them so the simulator's report carries the sizing result, a motor that must lose steps shown losing them during the move. E8's first run died in an API outage at its final build (231K, 102 calls, work committed); a handoff run finishes it; B3 and E8 are reviewed together. | as stated | planned default |
| 89 | Review of B3 with E8 (accept both after a wording-only fix round, applied by the coordinator; wip/05-e8, the fix-round commit). Checked and right: the one-segment solves and the two-cycle that defers a damper to a step that starts taut; I + h^2 W K an M-matrix under 90 degrees so the primal-dual active set iteration converges monotonically within n + 2 solves; the backward Euler map and the 1e-9 one-segment oracle; the 2 M g, drop, lift and speed brackets; the cap honestly exercised; a payload at static stretch on the new rule takes one pass with no transient. Minor: the static-start justification stated the retired rule in the present tense (reworded to a statically consistent start, an unstretched release at most 2 M g); ADR 0016's Consequences bullet and options row said no iteration (amended); the eight-segment brackets' 2 mu L g margin is scheme-dependent, not a bound (labelled so in the test header and the ENG-047 tolerance cell; re-derived with any change of integrator). The ADR 0016 Slack rule sentence is right as committed; the owner confirms it with the Consequences and options amendments at the gate. | B3 and E8 land into wip/05-x2 when X2d reports; X2e follows | planned default (ADR 0016 wording: owner at gate); owner confirmed 2026-11-15 |
| 90 | X2d (the X2 fix round, part one; wip/05-x2 3c06a8e; B3 and E8 merged at 8803705). Tolerances per axis: one full step 0.2 mm on every axis; the lift adds its belt stretch under the case's payload plus the 0.4064 kg driven mass (0.240 mm empty, 0.436 mm for G7 and G9, 0.779 mm for G5 and G6); x and y add nothing (level rails, no load at rest); event times 3 ms; counts exact. Six misses of record: G7 `hook_held` and G9 `load_held` (1.03 mm) are EXPLAINED: predicted 2.180 mm on the bridge and 1.153 mm on native against 2.177 and 1.146 observed, the cause the stepper's damping on the unpowered rotor on native, not belt compliance; G10 `stall_fault` and `slip_fault` 8 and 20 ms early where the x belt's stretch under the drive torque predicts 3.4 and 9.4 ms: a FINDING (unexplained model difference), with `stall_rehomed` and `slip_carriage_stopped` its consequences. Only `slip_carriage_stopped` passed before through the pooled tolerance; G6 `lift_stopped` is inside its own. Fast tier 37.6 to 21.6 minutes (18 whole-case runs to 6) by a session run cache and the long-run marker for the acceptance checks of G2 to G11, G13, G14; the long-run set 62 minutes; every platform still runs G1, G3, G8 on native, G7 on the bridge and the pendulum end to end. | The 15-minute target is relaxed to under 20 on this machine with every CI job under 30: X2e moves `test_phy_023` behind the long-run marker (it re-runs the reference tier the same job has run); the G3 determinism test, ACC-039 and the wiring G3 run stay. The G10 finding goes to the retirement table and the close-out list: the encoder-mismatch crossing's other contributors (stepper lag under load, the frame-side encoder's sampling) are for the owner's decision at the gate, a follow-up brief if the owner wants it closed before retirement. X2d is reviewed with X2e. | planned default; **owner at gate** (fast-tier target, G10); owner confirmed 2026-11-15 |
| 91 | X2e (margins and missed steps in the report; wip/05-x2 49e6bc7). `missed_steps:<motor>` (SCO-031) and `torque_margin:<motor>` (SCO-032) are scoring quantities from the record and the library (`stepper_drives(build)`: part, step angle, holding torque, microsteps, transmission; the catalog has placeholder holding torques and curves only). G16's report: nominal NEMA 23 lift 0 lost steps, least margin +0.741 N m; the NEMA 17 lift sweep loses 1 step at 0.065 s with least margin -0.123 N m at 0.022 s, the release transient (the lift belt starts unstretched, the hook dips, the rope snatches to 79 N against 44.5 N static), still present after E8 because E8 fixed the slack rule, not the belt's start. X2e could not build the overloaded run from a payload mass (load-cell overload limit 5.216 kg; a held lift exceeds its cruise curve by at most 10.7 percent). | Ruling: the sizing criteria judge the evaluation window (ruling 87: belts and rails starting unloaded are milestone 4's static start, behind the 9 s evaluation start): missed steps within the window and the least margin within it, with the steps lost and the least margin BEFORE the start reported as a before-evaluation line per motor, so the transient is visible, not hidden. The overloaded run is a lift-motor parameter override (`instance:lift_motor.holding_torque`, LIB-016; the curve scaled by the same ratio if the catalog does not expose it), chosen so the cruise demand exceeds the available torque by at least 20 percent, the payload the case's. Brief X2f. X2e's schema change (quantity refs in `testing/schema.py` and `schemas/test_case.json`) was outside its ownership and goes to the review. | planned default; **owner at gate** (the windowed sizing rule) |
| 92 | Review of X2d with X2e (X2d accept with a fix round, one major; X2e accept, one minor and one observation). Major: the G7 and G9 explanation (2.180 and 1.153 mm predicted against 2.177 and 1.146 observed) names the stepper's viscous damping on the unpowered rotor on native, but `stepper.cpp` publishes a disabled drive with zero damping when the supply is 0 or enable is low and the native adapter clears disabled drives (SIG-033): a fit, not an explanation; something native-only applies about 197 N s/m for 20 ms (candidates: the belt's regularised efficiency switch, ruling 47; the belt's modal damping, D2). Until named, G7 and G9 are findings and the retirement decision waits. G10: the model is incomplete, not wrong (crossing shift 2 and 5 ms predicted; the remainder in the firmware's stop phase and the carriage's coast). Minor: 0.4064 against 0.4074 kg driven mass, a test literal that belongs to BLD-041; conftest docstring; `missed_steps` subtracts the current lead but not the first sample's (0 today only because the belt starts unloaded); the windowed count must difference at the window start. Checked and right: the per-axis tolerances, the six misses equal the retirement table, the companion test fails on any change, the run cache, the schema change minimal, G16's criteria physics, the baseline G16-only (three values moved at most 2.5 um after E8, expected), invariants 2, 3, 5, 9, R-18. | Brief X2g (own worktree `wip/05-x2g`, concurrent with X2f): the real mechanism from the G7 archives or a unit experiment, G10's remainder from both archives' detection, commanded speed and fault ticks, the driven mass from BLD-041; the `missed_steps` items sent to X2f. For the owner: the comparison is disciplined (every miss listed, 13 of 15 baselines inside their own tolerances) but criterion 2 is not shown until X2g names the mechanism. | planned default; **owner at gate** (retirement); owner confirmed 2026-11-15 |
| 93 | X2f at its handoff (item 1 committed: both stepper quantities from the case's evaluation start with a before-evaluation line; the count relative to the first sample). Blocker A: at 9 s G16's lift is still moving (slow zone), the count differenced there is 0.5668 steps (the at-rest lead model does not hold in motion) and the nominal case fails. Blocker B: a 20 percent cruise shortfall on the lift needs a holding torque below the 0.294 N m static hold, so the motor fails at rest (67 stalls from 0.055 s, 470 steps before 9 s, none in the window), and `instance:lift_motor.holding_torque` is refused by LIB-034 because the part's curve starts at its catalog holding torque; a test-local registry part is blocked because the builder re-checks the design against the shipped registry (`mechsim/builder/build.py:89`). | Ruling A: a cumulative stepper quantity is judged between rest samples: from the last rest sample at or before the evaluation start (rest: the motor's step pin idle over the previous control tick and the shaft speed below a stated threshold, read from the record) to the final sample, which must be at rest (else unevaluable); the margin's minimum over the same span; the before-evaluation line covers what precedes that rest sample. For G16 that is the rest before the first move, so a move in progress at 9 s is judged whole. Ruling B: the lift cannot be under-sized in motion without failing its hold (recorded in the ACC-032 row as a property of a gravity-loaded axis); the demonstration uses the x axis, which carries no gravity load: a test-local weaker stepper part (holding torque and curve scaled so the x motor's cruise demand exceeds the curve by at least 20 percent while its hold is ample) through the registry the run is prepared with (`Services.registry`, LIB-016), which requires the builder's design re-check to use that registry rather than the shipped one (a small change in `mechsim/builder/build.py`, its BLD row saying the registry of the run; no patching inside a test); the stall must fall inside the x move within the window. G10's stall-fault archive is a second in-motion check: the stalled motor's windowed count at least one in the report. The shipped catalog is unchanged. | planned default; **owner at gate** (rest-sample rule); owner confirmed 2026-11-15 |
| 94 | X2g (wip/05-x2g c8a1587; items 1, 3, 4 done, item 2 at the cap). G7 and G9 EXPLAINED by two engine mechanisms, no rotor damping involved (the drive is cleared from 12.022 s): (a) the belt's efficiency loss acts as shaft damping frozen at the step's start rate (ruling 47), 79 N m s/rad at rest, so the released rotor is held back about 2 ms (recorded 0.002, 0.038, 0.655, 3.86 rad/s against about 5 rad/s after one step at 0.95); (b) the rope rule before E8: the rope went slack at 12.030 s and did not take up again, so the brake stopped the 0.4074 kg carriage alone. A three-mass backward Euler model gives 2.180 mm (bridge) and 1.140 mm (native before E8) against 2.177 and 1.146 observed; with E8 in the tree native G7 records 1.821 mm (model 1.811), 0.357 mm from the bridge, inside the 0.436 mm tolerance. The native `baseline.yaml` was written before E8 and is stale for every rope case. Driven mass of record 0.4064 kg from the build plus the rope's 0.001 kg end fitting; the PHY-024 tolerance row said 0.44 kg and is corrected. G10 (item 2): both adapters reproduce the event times of record (native 9.153 and 31.407 s, bridge 9.161 and 31.427 s); the firmware's mismatch was not rebuilt from the archives: still a finding. Possible engine artefact: on a release from rest the frozen-rate efficiency damping removes far more than the 5 percent loss it stands for in the first steps (reproduce: G7 on native, `lift_motor_spin` from 12.022 to 12.025 s). | Brief X2h after X2f lands: merge X2g into wip/05-x2, regenerate the native baseline once for the whole suite after E8 (entry by entry, every change listed with cause; bridge baselines untouched), the companion miss list and the retirement table restated (expected: four misses, all G10), the README. The efficiency-damping release artefact is recorded as a finding for the owner at the gate (an approximation line and a bounded form are a milestone 4 engine item, E9, unless the owner wants it before retirement); G10's remainder stays a finding with X2g's measurements, closed by a follow-up only if the owner asks. | planned default; **owner at gate** (E9, G10); owner confirmed 2026-11-15 |
| 95 | X2f after ruling 93 (wip/05-x2 1244b9b; items 1, 3, 4, 5 done). Span rule in place with no new statistic: a sample is at rest when its step pin reads 0 and abs(speed) times the sample interval is under a tenth of a microstep; the count is differenced at the last rest at or before the evaluation start; a final sample not at rest is an error; the builder re-checks the design against the run's registry (BLD-027, `core_services(registry=)`). G16 of record: nominal margins lift NEMA 23 +0.873 N m, x and y +1.163; lift NEMA 17 +0.0499 at 7.792 s, x +0.337, y +0.339; missed steps over the span 0 for every motor; the before-span note for the NEMA 17 lift reports 1.00117 steps (first beyond half a step at 0.067 s) and -0.1229 N m at 0.022 s. Item 2 blocked again: with the 9 s start, the weak x part (factor 0.05) stalls in homing from 0.109 s (friction dominates, so 20 percent short at cruise is 10 percent short in homing; no single factor stalls at cruise and not in homing) and G10's 48.3 lost steps also fall before the 9 s rest. | Ruling: the in-motion demonstration runs with the evaluation start at 0 (a test-local copy of G16 and of G10 with `integrity.evaluate_from: 0 s`, data only; the x axis carries no gravity load so the release transient does not touch it): the weak x part's stall during homing and the move is the in-motion loss (homing is motion), asserted as span count at least one, windowed margin negative, stall events inside motion; G10's stalled motor likewise at least one. The 9 s start stays for the suite's cases. Folded into X2h with the G16 header fix (one baseline regeneration) and one ACC-032 run to confirm its result. | planned default |
| 96 | X2h (wip/05-x2 1e614d5; X2g merged; items 0 to 6 done). Native baseline regenerated after E8: 99 entries, none added or removed, no status changed; 15 values moved, all in rope cases, cause E8 (G7 `hook_held` 1.146 to 1.821 mm, G9 `load_held` 1.146 to 1.821 mm; G5, G6, G7 resume positions under 5 um; G12 swings up to 1e-4 rad and one settle 1 ms; G15 rail_x safety factor 1.424 to 1.436, still failing its placeholder). Misses of record now four, all G10: `slip_carriage_stopped` 21.16 against 20.43 mm (0.2 mm), `stall_fault` 9.161 against 9.153 s, `slip_fault` 31.427 against 31.407 s, `stall_rehomed` 12.044 against 12.030 s (3 ms); PHY-024 a strict expected failure; criterion 2 of the retirement table: not met, the owner decides whether the G10 finding and E9 stand in the way. In-motion demonstration (ruling 95): weak x part at factor 0.05, homing demand 0.0335 N m against 0.0198 available, 499 whole steps lost from 0.109 to 5.203 s while stepping, report missed -498.89 and margin -0.0008 N m (both fail as intended); G10's stalled motor 48.35 steps. ACC-032 confirmed: every span count 0; the NEMA 17 lift's one step and -0.1229 N m before the 6.048 s rest in the before-span note. Three findings: (1) an evaluation start of 0 s has no rest sample at or before it (the first record sample is at 1 ms), so the test copies use 1 ms; (2) `stepper.cpp` sets `stalled` only on a tick with no commanded microstep, so a pull-out while stepping raises no stall event (SIG-033; the record's count shows it); (3) `--write-baseline` drops the file's `note:` (put back by hand). | (1) and (3) to the re-review as minors (a start of 0 should take the first sample; the writer keeps the note); (2) to the owner's close-out list with E9 (the stall event's definition is a signal-layer behaviour change). X2 is re-reviewed on resume for X2f, X2g, X2h, then verified whole and landed. | planned default |
| 97 | Re-review of X2f, X2g, X2h (accept all three; nothing blocks landing). Checked and right: the span rule as coded against SCO-031 and SCO-032 (rest, last rest at or before the start, the final-sample error, the before-span line); the builder re-check passes the run's registry to a validator that already accepted it, shipped registry the default; mechanism (a) is ruling 47's frozen-rate efficiency, c = 0.0526 x 0.151 / 1e-4 = 79 N m s/rad, the reduced model 1.140 against 1.146 before E8 and 1.811 against 1.821 at the head, 0.357 mm inside 0.436; the baseline 99 entries before and after, 19 values moved (15 rope entries by E8, 4 G16 by the span rule), the companion list the four G10 misses; the weak part in a tmp catalog through `core_services(registry=)`; R-18 and invariants 2, 3, 4. Minors for the close-out list: `_span_start` with a start at or before the first sample (0 s, or a case without an `integrity` block) finds no sample and every stepper quantity is unevaluable, where it should take the first sample when at rest (SCO-031); `torque_margin` now requires a step and direction driver without SCO-032 saying so; `mechsim suite --write-baseline` drops the file's `note:` (TST-027, code outside X2h). For the owner: `stepper.cpp` raises `stalled` only on a tick with no commanded microstep, so a pull-out while stepping loses whole steps the count shows but no event flags (SIG-033). | The three minors and the stall-event definition go to the milestone 3 close-out list (a short brief after the gate or in milestone 4, owner's call). X2 lands after the invariant audit and the full verification. | planned default; owner confirmed 2026-11-15 |
| 98 | Owner decision 4 (2026-11-15) and plan sign-off for brief GV: real, datasheet-backed components, materials and sections into the gantry's open slots (2040 aluminium extrusion rails with per-rail calibration and sourced damping; two real stepper parts with published pull-out curves; GT2 belt data; 7x19 stainless cable and a real hook mass; a 5 kg cell with an HX711-class amplifier and its filter; a real linear encoder strip; M5 8.8 fastener ratings), all flagged replaceable with their sources in `gantry-team-inputs.md`; the evaluation start and G6's bound re-derived; one baseline regeneration with every change listed; expected failures that flip for a physical reason converted. Not replaced: requirement values (SF 1.5, 1 cm, 0.1 rad, 5 s, 10 lb, 5.216 kg), swing damping stays physical, CAD import stays milestone 4 (sections stand in for geometry), firmware timing defaults. The overload detection question is answered for now by the cell and amplifier. Runs after X2i lands, inside round 5. | as stated | owner 2026-11-15 (go) |
| 99 | GV (wip/05-gv 8f4cb9f; every sourceable slot filled, wide run 4702 passed and 20 failed). Sourced: Alux 2040 extrusion rails on 6063 (mass 0.384 kg, calibration rail_x 0.0209 mm and 907.6 Hz, rail_y 0.0836 mm and 400.4 Hz; damping 0.02 from a secondary source, placeholder grade), StepperOnline 23HS22-2804S on the design and 17HS19-2004S1 in G16's sweep (curves read from the published graphs, anchored at holding torque), Gates GT2 6 mm (124.07 kN/m, efficiency 0.98, working tension 26.2 N), 1/16 in 7x19 304 cable (2135 N, 11.2 g/m, EA 107.3 kN), TAL220B 5 kg cell with an HX711-class front end (gain 483.398 keeps 600 counts/kg), M5 8.8 mounts 8.23 kN. Not sourced, placeholders kept: encoder, rope end fitting, the HX711 filter (2 Hz), stepper damping and max voltage, impact, firmware timing. Re-derived: evaluation start 1 s (rail_y now the slowest rail, tau 0.117 s); G6's bound unchanged at 21.1 cm. Baseline: 5 statuses changed, all G15 (both safety factors pass, rail_x 37.96 and rail_y 24.04; rail_y's peak deflection passes; both settled deflections now FAIL because their targets are the old section's closed form, 1.4556e-5 and 5.2347e-5 m on the 2040 within 0.2 percent of measured); 46 values moved. Results of record: the NEMA 17 lift sweep fails at 7.43 s with margin -0.308 N m on the curve's 60 rpm point (0.30 N m): the real NEMA 17 is undersized for the lift, the sizing answer; the lift belt carries about 63 N at the design load against the GT2 6 mm working tension 26.2 N: a design finding for the gantry team. Eighteen tests fail because they pin the old values (9 s start, part counts, efficiency 0.95, damping 0.01, rotor inertia, the misses of record); HX711's digital output has no schema field; three design comments left stale to hold the design hash. | Ruling: (a) tests that assert a gantry value read it from the data files (design, catalog, case), never a literal; (b) G15's settled-deflection targets are the closed form for the rail's section and support (a derivation stated in the README, not tuning): GV2 recomputes them for the 2040 and records the method so a section change re-derives them; (c) the comparison of record against the bridge is FROZEN at the retirement design: the pre-GV native baseline (the landing's `baseline.yaml` at 66d8b26) is kept as a fixed file beside the bridge baselines, PHY-024 and the companion test compare those two fixed files, and the live `baseline.yaml` tracks the design; (d) ACC-031 and ACC-032 assert what the derivation predicts from the real curves (the NEMA 17 lift's negative margin and its lost steps in motion are the result of record, the NEMA 23's positive margins), re-recorded; (e) the lift belt's overload is recorded as a design finding in `gantry-team-inputs.md` and the milestones (a 9 mm or wider belt is the team's call; GV2 may source a GT2 9 mm part for the lift only if Gates' allowable tension covers 63 N, else the finding stands); (f) the stale comments are fixed and the baseline regenerated once more. Brief GV2 on resume. | planned default; owner confirmed (b, c) 2026-11-17 |
| 100 | X2i (wip/05-x2i 5a0aef9). G10 EXPLAINED: the firmware's mismatch rebuilt from both archives (floor counts since the homing latch less steps times 0.75, fault over 120 counts); native's lead is (1) the homing settle, a term X2d missed by using a rest reference: the counts zero at the latch and the compliant belt then lets go of the homing tension (native settles 71 and 73 um, bridge 23 and 26 um: 2.9 and 2.8 counts), (2) the drive belt's stretch 3.0 counts, (3) the coast about 0, (4) the stop phase shortened by the same offset; predicted 6.9 and 19.9 ms against 8 and 20 observed (86 and 99 percent). The four misses stay the list of record as modelling differences, every one explained. E9 bounded: the released rotor's lag in steps is bounded in the `transmission.hpp` header as a function of threshold, step and acceleration (G7: bound 4.6 steps, recurrence 3.2 to 3.6); the approximation line fires at ratio above 2 (a constant-acceleration ramp from rest gives at most 2 from its first moving step, so above 2 picks out a shaft leaving rest), one line per transmission per run with the worst ratio and time; G7 publishes 19.97 for the lift belt at 15.033 s; the x and y belts publish about 1.2e4 at 0.024 s (the unloaded-belt start, ruling 87). Tests: three adapter tests (release predicted 18.9816, measured 18.9804), two Python unit tests, one long-run G7 test; sanitize 59 of 59; lints clean (mypy clean on re-check). Plumbing needed `bind_physics.cpp`, `translate.py`, `core_driver.py` outside the ownership list. | Review on the diff; the owner's condition for retirement (decision 1b) is met if the review accepts: brief RM follows the landing. The proper E9 fix (loss at the step's end rate by one re-solve) stays milestone 4. | planned default |
| 101 | Review of X2i (accept after a wording-only fix round, applied by the coordinator at wip/05-x2i b6df0c7; retirement condition 1b met). Checked and right: the mismatch rebuild faithful to `gantry.c` (counts zeroed at the latch, expected = steps x 60000/80000, fault strictly over 120 counts, stop at the profile's acceleration, fault at zero velocity); the terms re-added (5.91 and 6.11 counts, 3.4 ms, the stop phase shortened equally); E9's ratio and the ramp argument; the physics unchanged (outputs added after the step, no baseline in the diff); the plumbing minimal with contracts updated. Fixed: the bound's tail is ln(1 + K (1 - beta) / (2 beta)) (G7 4.7 steps); the approximation line and PHY-031 say a time before the evaluation start is the unloaded start (ruling 87), since the x and y belts publish about 1.2e4 at 0.024 s on every run and the per-run worst ratio can mask a later release (E9 proper keeps the worst at or after the start); the test comment separates the predicted 9.5 ms from the measured 9.93 ms crossing. For the owner: G10 is a compliant-against-rigid x belt difference at the homing latch, not an engine fault. | X2i lands after its verification; brief RM (the removal commit) follows. | planned default |
| 102 | GV2 (wip/05-gv 6ce7221; green). The eighteen tests read their values from the design's open parameters, the catalog part the design names, the build or the run, or the catalog file contents. G15's settled-deflection targets derived for the 2040 section (rail_x 1.0977e-3 to 1.4541e-5 m, rail_y 7.3849e-4 to 5.2288e-5 m; README derivation from E I, rho A g, the design load with rope and fitting, the engine's carried mass); ACC-029 and ACC-030 pass and convert (safety factors 37.96 and 24.04, neither rail flagged); the 20 and 40 substep rows of the record belonged to the placeholder rails. The comparison of record frozen: `bridge_baselines/native_at_retirement.yaml` (the 66d8b26 baseline, design hash b3572b70), read by both PHY-024 tests, four G10 misses unchanged; PHY-024 and PHY-025 say so. ACC-031 and ACC-032 of record: 23HS22 lift +0.4385 N m, x and y +0.718, 17HS19 x and y +0.260, all 0 steps lost; 17HS19 lift -0.308 N m and 91.6 steps lost in the span: the sizing result, G16's criteria untouched. Belt: Gates allows 39.3 N at 9 mm, 52.4 at 12 mm, 65.6 at 15 mm against 55.5 to 63.5 N needed: the finding stands, nothing substituted (a 15 mm GT2 lift belt is the gantry team's call). Baseline: two status changes (G15 settled deflections to pass), no value moved. Lints and traceability clean; the last ACC-032 fix (a hard-coded 9 s pattern; in-move losses counted, not stall events) passed filtered after the wide run. Open: the HX711's digital output has no schema field (milestone 4); the 6063 material file says 'no source'. | Review on the diff e97eeb0..6ce7221, then landing with the full verification. | planned default |
| 103 | Review of GV with GV2 (accept after a wording-only fix round, applied by the coordinator on wip/05-gv). Every derivation re-done and matching (rail calibrations, settled targets, mass and inertias, EA, belt stiffness and tension, rope, gain, G6 bound, tau_y and the 1 s start, lift belt load, M5 proof load); SI with explicit units; no code outside catalog YAML; nothing gantry-specific in `mechsim/`; the eighteen rewritten tests are tests, not tautologies; the frozen comparison file is the 66d8b26 baseline plus a sufficient header. Five sources spot-checked (Alux 2040, TAL220B, M5 8.8, Gates summary: match; the 23HS22 drawing is an image-only PDF, unverifiable). Mediums for the record: (1) ruling 73 (b)'s three-step-size reproduction of G15 is gone with the placeholder rails: ACC-029 and ACC-030 are converted on the 10-substep record alone, and ruling 73 (b) is AMENDED so: the step-size study was a property of the undamped placeholder rails; on the sourced rails neither is flagged and the record is the suite's baseline; (2) the sizing result of record (the 17HS19 lift's -0.308 N m) rests on a 60 rpm point of 0.30 N m read by eye from the published graph image, flagged in the inputs doc for the manufacturer's table to confirm. Lows fixed: Gates' note 4 (18 percent reduction under 1/4 in: 1034 N ultimate at 6 mm) noted; README and milestones say the settled deflections pass since GV2; the 6063 material cites the Gabrian sheet. Results of record changed by real data: G15 safety factors pass (37.96, 24.04), settled deflections pass against the derived targets, the evaluation start 1 s, G16 NEMA 23 margins 0.4385 and 0.718 N m, the real NEMA 17 lift fails (sizing answer), the lift belt overloaded (no GT2 width to 12 mm covers it; 15 mm would), the comparison frozen, G6 unchanged, G12 settle still fails. | GV lands after its verification. | planned default; owner confirmed (73 b amendment) 2026-11-17 |
| 104 | RM (wip/05-rm eeb681d; the MuJoCo removal, ADR 0004 close). Inventory 158 files: 25 deleted (`core/physics/mujoco/**`, `core/cmake/MuJoCo.cmake`, `mechsim/physics/mujoco/**`, the MJCF translation test; the adapter's history to `core/physics/HISTORY.md`), 61 restated (code, CI, tests, contracts, READMEs, specs), 72 kept (47 history files, 15 fixed baselines, 10 ADRs; 0004 and 0014 gained status lines for the owner's review; Decisions log row 51 added). `physics.adapter: mujoco` from a case or `--set` is refused with an error naming the retired adapter from the runner, the driver, `core_builder` and the facade; the extension registers `native` and `null`; old archives without an adapter attribute still read as bridge runs. Verified on the branch before the merge: ctest debug 574 of 574, debug-sanitize 574, firmware host 92, Python 4629 passed and 88 xfail fast, 36 and 4 long, lints and the import checker clean (MuJoCo forbidden anywhere), traceability clean. Residue of `git grep -i mujoco`: history, fixed baselines, ADRs, the refusal and its tests, the enforcement, the archive reader's legacy default, withdrawn rows. Open: the builder's `rigid_members` option kept (many builder and integrity tests use it; BLD-033 restated as 'no run selects it'; removal is the owner's call); two integrity docstrings still name the bridge (outside RM's ownership); PHY-006 covered by the native C++ tests, PHY-021 and PHY-013 to PHY-017 withdrawn. | RM merges the round head (GV, X2i) on resume, then review, final verification, landing; the `rigid_members` option and the two docstrings go to the close-out list. | planned default; owner reviews ADR 0004 and 0014 status and Decisions row 51 |
| 105 | Review of RM at the merged head (wip/05-rm de38e39; accept, two wording minors folded in at landing). Checked and right: PHY-024 and its companion read the fixed bridge baselines and `native_at_retirement.yaml`; PHY-013 to 017 and PHY-021 withdrawn with their tests; TST-040's suffix rule kept for a future adapter; `mujoco` refused by name at the schema validator, runner, driver, `core_builder` and facade with tests; the import checker forbids `mujoco` and `mechsim.physics.mujoco` anywhere with a firing case; the CI step restated; `make_physics_adapter` registers `native` and `null`; CMake and `pyproject.toml` clean; no native physics source touched; ADR 0004 and 0014 status edits and Decisions row 51 flagged for the owner; `rigid_members` honest (only `build(..., rigid_members=False)` reaches it; no run, design or case selects it). Minors: the native contract's Members row in `phy.md` and INV-005 in `inv.md` still name the bridge in the present tense; the retirement table records an intermediate commit (the landing hash goes in); the C++ include regex lacks a positive firing case (the Python side has one). Residue of `git grep -i mujoco`: history, fixed baselines' provenance, the refusal, the enforcement, the archive reader's legacy default, withdrawn rows; nothing live. | RM lands after the final verification with the minors and the landing hash; the C++ include regex's positive case goes to the close-out list. | planned default; owner reviews ADR 0004 and 0014 status and Decisions row 51 |

## Milestone 3 gate report (coordinator, 2026-11-14)

Fable gate review at 66d8b26 (the X2 landing; `docs/briefs/round-05/review-m3-gate.md`, inputs in `gate-inputs.md`):
**pass with owner confirmations**. The gate as `docs/milestones.md` states it is met: G12, G15 and G16 run in the
16-case suite on the native adapter (the default), with G12's limits and the minimum safety factor still the gantry
team's placeholders. The statement is honest: the baseline records G12's settle times as fail (derived 1135 s against
the 5 s placeholder, ruling 64), G15's rail_x safety factor 1.436 against 1.5 as fail and every rail_y criterion as
error (not valid under one-way coupling, rulings 69, 81, 82); ACC-026, 029 and 030 stay strict expected failures
carrying the three-step-size record. No case passes through a hidden placeholder: G12's swing peaks pass their a-priori
bounds (0.045 against 0.068 rad), not only the 0.1 rad limit. G16 passes against the placeholder torque tables, so its
sizing result is against placeholder data, flagged.

Numbers of record at the landing: reference tier C++ 61 of 61 under the sanitizers, Python 105 passed and 4 strict
stubs, the pendulum period identical on both adapters (1.159849 s against 1.1596536 closed form); ctest debug-sanitize
622 of 622; Python 4722 passed and 89 xfail (fast tier, 874 s) and 36 passed and 4 xfail (long tier, 3558 s); lint,
format, types, imports clean; Opus invariant audit of the round clean (two optional minors); pre-landing Sonnet audit
clean. CI on the round branch at 66d8b26: green on all three workflows and every job (firmware and firmware-windows; python,
python-windows and python-long; cpp g++, cpp clang++ and cpp-windows), confirmed 2026-11-14 evening. The gate's CI
condition is met.

Retirement (ADR 0004), for the owner's decision. Criterion 1 met: PHY-023 on native, PHY-021 passes, native against
bridge pose 0.0 and reaction 2e-4 N under 1.9e-3. Criterion 2 not met: four misses of record, all G10, asserted exactly
by the companion test: `stall_fault` 8 ms and `slip_fault` 20 ms early on native where the belt's stretch predicts 3.4
and 9.4 ms (a finding; the firmware's mismatch was not rebuilt from the archives), `stall_rehomed` and
`slip_carriage_stopped` its consequences. G7 and G9 are explained by two named engine mechanisms (the frozen-rate
efficiency damping of ruling 47 and the pre-E8 slack rule), reduced model 1.811 against 1.821 mm, inside 0.436 mm.
E9: that frozen-rate damping (79 N m s/rad at rest) removes most of a released rotor's momentum in the first steps, an
engine fidelity artefact with no bound and no approximation line yet, which today shrinks a native-only difference.
What the evidence shows: 13 of 15 bridge baselines inside their own per-axis tolerances, every miss listed with its
cause. Not shown: G10's remainder, E9's bound, any differential beyond the gantry cases. The ADR 0004 fallback is not
needed (contact and reference hold). The removal plan (`mujoco-removal.md`) executes as one commit after the decision;
the review adds to it: `engine_artifact` in `core/kernel` `physics_adapter.hpp:32`, the `<mujoco/>` literals in the
kernel and native adapter tests, `mechsim/physics/__init__.py`, `core_wiring.py:824`, the determinism test's
docstrings, the README build notes (MuJoCo 3.9.0 pin), `core/physics/README.md`, the `CLAUDE.md` files naming the
bridge, the invariant auditor's agent file, `designs/gantry/design.yaml:1085`, the PHY-015 stub.

Silent dependency: the 9 s evaluation start derives from the placeholder damping 0.01 and the 50 Hz calibration and
must be re-derived when the gantry team's values land; `docs/gantry-team-inputs.md` still says 8 s.

Owner confirmations needed (change milestone 1 or 2 behaviour, or the architecture): rulings 2 (ADR 0016 as amended
by 14, 15, 22, 87, 89), 3, 4, 5, 13, 14, 21, 24, 37, 40, 41, 63, 66, 69, 70, 72, 75, 79, 80, 87, 89, 93. Batch and
retirement: 1, 83, 86, 90, 92, 94, 97, the ADR 0004 close. Gantry team: 6, 64, 78, the rail section and calibration
inconsistency, belt damping, the torque curves, the rope's 5 kN and 1 g fitting, the 2 mm mismatch threshold (which
drives G10's timing), the settle limit and band, a section meeting SF 1.5. Process: 11, 12, 36, 56, 62, 88.

Carry to milestone 4 by ID: ACC-025's step-train companion, ACC-026, ACC-029, ACC-030, ACC-038, PHY-024 (until the
decision), PHY-015 (retires), LIB-009, SIG-031, SIG-033 (the stall event raised only on a tick with no commanded
microstep), SCO-031 (`_span_start` at or before the first sample), SCO-032 wording, TST-027 (`--write-baseline` drops
the note), ENG-052's moment channel and travel check (ruling 68), E9, the static start (87), two-axis bending (65),
full coupling (69), the second-order integrator tier (21), true stick (38), INT-005 plate theory, release designs
(62), the payload's identity as a document field and the two-rope release (84), the run-cache content hash (97).

Cost: round 5 is about 17.1M tokens against 6.0M to 6.8M planned and an 8.0M budget (the owner lifted the constraint
at ruling 69). The three largest overruns: the X1 gantry wave with its engine and integrity follow-ups (X1a to X1h,
E6 to E7g, I3 to I5d, D2 to D2d and their reviews) about 7.9M against 0.35M planned; the X2 wave (X2 to X2h, N5, B3,
E8) about 3.1M against 0.35M; the N wave (N to N4, E5) about 2.3M against 0.4M. The pattern: each integration wave
found engine and integrity physics the plan had not scoped (moving loads on flexible members, not-valid results,
damping as data, the rope slack rule) and fixed it in the round rather than carrying it.

Round close (W-07) after the owner's review: archive the round 5 cost rows, sweep the contract `CLAUDE.md` files,
retire the gate briefs' placeholders, and the MuJoCo removal commit if the owner retires the bridge.


### Owner decisions at the gate (2026-11-15)

1. Retirement: (b), retire after one short brief (X2i) closes G10's remainder from both archives and bounds the E9
   release artefact with an approximation line; the MuJoCo removal commit follows X2i's landing.
2. Milestone 3 passes with G12 and G15 recorded as strict expected failures against placeholder values.
3. The confirmation batch is confirmed (rulings 1 to 5, 13, 14, 21, 24, 37, 40, 41, 63, 66, 69, 70, 72, 75, 79, 80, 83, 86,
   87, 89, 90, 92, 93, 94, 97; ADR 0016 as amended).
4. Gantry team placeholders: where the team has not supplied a value, a component, a section or a geometry, the
   coordinator may choose a real, datasheet-backed component or geometry that fits the use case and put it in the
   data files, flagged replaceable, so every case is testable; only where the data can be obtained without the team.
   Scope and plan presented for sign-off before dispatch (brief GV).

### Owner decisions at the round 5 close (2026-11-17)

Confirmed as written: ADR 0004 status (retired), ADR 0014 status, Decisions log row 51, ruling 73 (b) as amended by
ruling 103, rulings 99 (b) and (c), W-08 (a to d), and the PR text. Order ruled 2026-11-17: the PR to main opens now;
after it is approved and merged, a branch off main carries the owner's hands-on test with its instructions
(`docs/human-test.md`); the owner's findings (bugs, adjustments) feed the round 6 plan.

Milestone 4 rulings, recorded now, in force when milestone 4 starts:

| # | Question | Owner decision |
|---|---|---|
| M4-1 | Acceptance criteria 3 and 4 (Simscape and Fusion cross-checks) | No direct comparison; feature equalisation: the import and export seams (URDF import, FEA load-case export, MAT export) and the analytical checks are the evidence; the matching tolerances stay owed by the team |
| M4-2 | CAD import scope | URDF (bodies, joints, mass properties, mesh references); STEP is a separate decision after a dependency spike |
| M4-3 | Emulated mode: part and transport (C6) | An STM32 H7 Nucleo with Antmicro's Renode reference platform; the External Control C client called from the core runtime; a read-only peripheral smoke-test brief first, then the transport ADR |
| M4-4 | I2C and SPI peripheral modes | The IMU stays in the gantry design as the serial-sensor exemplar: the gyroscopic sensor's role is to detect load swing so the controller can act against swing-induced stress while moving; the analog stand-in goes |
| M4-5 | Integrity scope values (bearings, fasteners, clearances) | Gate decision 4 extends to them: sourced, datasheet-backed stand-ins, flagged replaceable |
| M4-6 | Engine carry items | In milestone 4: E9 proper, the static start (ruling 87), engine step performance, the second-order integrator tier (ruling 21); two-axis bending with the torsion lock only if a milestone 4 case needs it. Full two-way coupling (69, 70), true stick (38) and INT-005 plate theory are assigned to the next relevant milestone in `docs/milestones.md`, not dropped |
| M4-7 | G12 swing damping | Realistic air drag on the payload and rope (drag coefficient and reference area from the payload's geometry, quadratic in the relative velocity, air density as environment data), not a lumped stand-in; rope hysteresis stays open |
| M4-8 | Round 6 budget | No budget cap; estimate each wave from round 5's measured cost per brief and wave (`docs/cost-log-archive.md`, round 5) and report the plan at that rate |
| M4-9 | Close-out list (Next item 3) | One small brief at the start of round 6 |

## Round 4 rulings, reference (owner 2026-11-11: every ruling confirmed at its planned default; ruling 2 stays a placeholder with I2C and SPI peripheral modes added to the milestone 4 scope)

| # | Question | Planned default | Status |
|---|---|---|---|
| 1 | G9 hold on the bridge: the self-locking screw is refused by the bridge, so a de-energised lift falls. Brake on the lift as the `power_loss_hold` placeholder (a), a bridge self-locking approximation (b), or both (c)? E's firmware now turns the lift driver off in NOT_HOMED, so the hold rests on the brake output (reviewer: (a) or (c) needed for ACC-018). | (a) brake | confirmed 2026-11-11 |
| 2 | IMU electrical interface: the chip vocabulary has no I2C or SPI mode. Model the IMU with analog outputs (accel x, y, z; gyro x, y, z) until a serial peripheral mode exists? | analog outputs, placeholder | confirmed 2026-11-11 as a placeholder; I2C and SPI peripheral modes (chip vocabulary, signal layer, emulated peripherals) added to milestone 4 |
| 3 | FW-008 identical warning flags: on MSVC the host preset cannot share GCC flags. Read FW-008 as GCC host versus arm-none-eabi only, with the closest MSVC equivalent (`/W4 /WX`) on Windows? | yes | confirmed 2026-11-11 |
| 4 | Re-tag ENG-016 to 021 (own-engine collision and contact) and LIB-009 (Python slow-path plugin) from M2 to M3? | re-tag | confirmed 2026-11-11 |
| 5 | macOS stays out of the CI matrix for milestone 2 (R1 names Windows; the MuJoCo dmg cannot be extracted by CMake)? | out | confirmed 2026-11-11 |
| 7 | After an E-stop `reset` the firmware returns to NOT_HOMED (steps may be lost while power was cut), not READY? | NOT_HOMED | confirmed 2026-11-11 |
| 8 | Lift operator message is `lift <z>`, z in metres from the lift home switch; lowering is a lower z? | yes | confirmed 2026-11-11 |
| 9 | C review: for a drive-driven shaft under slip, only the explicit-torque path is scaled by (1 - s); the reported transmission force is the force actually applied. Recorded as an approximation. | as stated | confirmed 2026-11-11 |
| 10 | C review: a drive disabled then re-enabled under slip or backlash resets the slip and play references to the new rest, counting no increment. | as stated | confirmed 2026-11-11 |
| 11 | A1 review (high): the stepper detent tangent is taken at the predicted lead delta_p = theta_cmd - (theta + omega h), rest theta + omega h + tau(delta_p) / K_t(delta_p), pull-out on delta_p; exact in steady tracking, identical to milestone 1 at rest. SIG-033 row edited. | adopted | confirmed 2026-11-11 |
| 12 | A1 review (low): encoder noise and noisy-fault magnitude are in radians of shaft angle (the sensed quantity), not counts; alters the M1-D reading. | radians | confirmed 2026-11-11 |
| 13 | A1 review (low): debounce passes a pulse of N = periods_ceil(debounce_time) samples (the brief's rule), although an N-sample pulse is only known to have held (N - 1) periods. | N samples | confirmed 2026-11-11 |
| 14 | E review: FW-021 trips on any end switch active outside its own slow zone while READY or MOVING (wider than "moving away"); consistent with G11 "position tracking treated as wrong". | accept, row edited | confirmed 2026-11-11 |
| 15 | F1: `mechsim.viewer` may be imported under `mechsim/facade/` (the facade serves the viewer's probes, timeline and geometry, VIE-014); invariant 9 keeps display code inside `mechsim/viewer/` and that package still imports no Qt or OpenGL. `tools/check_imports.py` rule and its test updated. | allowed | confirmed 2026-11-11 |
| 16 | F1 review: series decimation is nearest-centre per equal bucket (the first sample when points >= samples); accepted as the ADR 0015 algorithm and written into FAC-018. | accept | confirmed 2026-11-11 |
| 17 | F1 review: the archive reader (`Kinematics`, `RecordingView`, `RecordArchiveReader`) moves under `mechsim/record/` with no import of `mechsim._core`, re-exported by `core_driver`; replay runs without the extension (VIE-016, REC-024). `run_suite` drops its seed and mode fields. | as stated | confirmed 2026-11-11 |
| 18 | B review (REC-018): index-column series for joints, transmissions and payloads carry per-column `names` and `units` group attrs supplied by the driver from the neutral model; archive format version 2, reader accepts 1 and 2. | as stated | confirmed 2026-11-11 |
| 19 | B: CTL-020 latency counts whole control ticks; CTL-021 slow-down ticks the controller once per `factor` periods (tick skipping), outputs hold between. | as stated | confirmed 2026-11-11 |
| 20 | A2 review: SCO-013 widens to layer `approximation` events (the load cell's saturation line) so they reach the score report; spec edit and scoring change in X2. | widen | confirmed 2026-11-11 |
| 21 | F2: the browser client is verified without a browser (protocol-kind scan against the schema, same-origin check, vendored three.js hash, a coarse domain-logic screen) plus a manual checklist the owner runs once at the gate; a playwright-driven test and its dependency are deferred to M3 unless the owner wants them now. | deferred | confirmed 2026-11-11 |
| 22 | F2 review: `list_runs` and `advance` are added as request kinds in X2 (additive); until then the client plays back on its own clock issuing `scrub` per frame, and lists only runs it started. The X2 client fix also keeps the cursor's own sample in the decimated window. | X2 | confirmed 2026-11-11 |
| 23 | X1 blocker: the bridge refuses a drive on a transmission's driven joint, so the lift brake was not applied. The brake acts on the motor shaft joint (a motor brake), and the signal layer combines drives published on one joint as parallel springs (K = sum K_i, rest = sum K_i r_i / K, D = sum D_i; exact for linear springs) before publishing, so KER-027's one-drive-per-joint rule holds at the kernel. | as stated | confirmed 2026-11-11 |
| 24 | X1 blocker: a payload attached in the case's initial state is built as a fixed child body of its carrier (rigid, no equality); the weld equality is used only for a mid-run attach or release (`set_payload_attachment`). BLD-036 row as X1 wrote it, amended. | as stated | confirmed 2026-11-11 |
| 25 | G7: the gantry's `estop_relay` instance runs `manual_reset: false` as the placeholder (the motor rail returns when the E-stop loop closes); the firmware's `reset` message gates motion after an E-stop (FW-024), which is what ACC-015 observes. Gantry team owes the real relay's reset arrangement. | as stated | confirmed 2026-11-11 |
| 26 | X2: with the catalog 8 mm lift lead the lift parked on its lower joint limit under the stepper's hold diverges on the bridge (K A0 h^2 = 2.94; soft limit against a stiff implicit drive at 1 ms). The design keeps a 40 mm lead placeholder (K A0 h^2 = 0.50) until the limit handling is fixed (bridge limit softness, or the own engine). The gantry team's real lead needs that fix. | 40 mm placeholder | confirmed 2026-11-11 |
| 27 | X2: pass criteria gain a `rail:<name>` ref (the archive's `signals/rails/<name>` series) so G7 and G8 can assert the motor rail off within the cutoff delay (ACC-013, ACC-016) instead of the weaker "no step pulses". | add in X3 | confirmed 2026-11-11 |
| 28 | X review and gate audit (DES-045): `firmware.event_codes` entries carry an argument kind (`axis`, `fault`, `state`, `number`, `none`); the decoder labels an axis argument with the step channel's instance, a fault or state argument with the design's code name, a number verbatim. | as stated | confirmed 2026-11-11 |
| 29 | X review (invariant 7): a brake the physics carrier cannot apply ends the build with an error naming the brake and the joint, never an approximation. | error | confirmed 2026-11-11 |
| 30 | X review (ACC-020, ACC-023): pass criteria gain a `fault:<name>` ref (the controller's fault code by name at a time or over a window) beside `state:` so a case asserts the fault kind itself. | add in X4 | confirmed 2026-11-11 |
| 31 | X review: the placeholder NEMA 17 on the 40 mm lead cannot lower a 4 kg overload or take a 1 to 4 kg step (G5, G6 use 3.6 kg in 1 kg steps); recorded in `docs/gantry-team-inputs.md` as an owed motor and lead sizing item. The 5 N axis friction placeholder keeps the coasting carriage inside G7's homing window (the alternative is a longer window). | recorded | confirmed 2026-11-11 |
| 32 | C2 and G10: the gantry's encoders sense the axis joints (frame side; the inputs record says so), not the motor shafts, so belt slip and stall both show as a step-count versus encoder mismatch. Design change in X4. | frame side | confirmed 2026-11-11 |
| 33 | C2 (PHY-034): the bridge applies each joint drive as exact backward Euler (`eq_data = rest c - qvel h`, `d = Z / (1 + Z)`, `Z = (K_d h^2 + D_d h) A0`), consistent with the stepper's end-of-tick rests; this changes milestone 1 drive behaviour (the reference tier and the G1 to G4 baselines are re-validated at the gate). The brake slip phase is a soft slip drive (`K_s = 1e-5 K_b`). | adopted | confirmed 2026-11-11 |
| 34 | Gate review: ACC-038 (stepper pull-out versus the published curve) is M2-tagged but was not in the plan's scope and stays a strict-xfail stub; re-tag to M3 with brief P's engine work, or keep and note the omission. | re-tag M3 | confirmed 2026-11-11 |
| 35 | X7 (G6): with the 10 lb rated load and the NEMA 23-class placeholder motor on a rigid belt, the load cell overshoots about 20 percent at the start of a lift and trips the two-tick overload filter before the real mass step. The amplifier's placeholder bandwidth is 2 Hz (gantry team owes the real filter or overload rule), the firmware filter stays, and G6's bound is derived with the detection latency included. | as stated | confirmed 2026-11-11 (option 1 now; belt compliance in the model in milestone 3, G6 re-derived then) |
| 6 | Placeholders set by the coordinator for the gantry team's slots: overload limit rated + 15 percent (3.45 kg), heartbeat period 10 ms, watchdog timeout 50 ms, brownout threshold 2.0 V, encoder mismatch threshold 2 mm, ADC 12 bits at 3.3 V | as listed | confirmed 2026-11-11 |## Milestone 2 gate report (coordinator, 2026-11-11)

Fable gate review at f01c3a7: pass with owner confirmations. Reference tier 27 of 27 C++ and 9 Python, no
tolerance miss; the 13-case suite passes with a 74-entry baseline; G3 byte-identical on a rerun; debug-sanitize 347
ctest cases; firmware host 92; Python 3707 passed, 191 xfailed. Round cost about 6.0M tokens against the 5.5M to
6.1M estimate (the integration wave cost 2.5M against a planned 1.0M: the drive-mapping and payload rework).

CI on the merged round branch: green on all three workflows, both runners, at feb19dd (2026-11-11) after three
Windows-only fixes in the facade's file handling and its tests (path form and line endings). The gate's CI condition is met.

Owner confirmations needed (change milestone 1 behaviour or the architecture): rulings 33, 23, 11, 24, 25, 29, 12,
15, 17, 18, 32. Confirm in a batch: 9, 10, 13, 14, 16, 19, 20, 22, 27, 28, 30. Gantry team placeholders: 1, 2, 6, 7,
8, 26, 31. Process: 3, 4, 5, 21, 34.

Carry to milestone 4: I2C and SPI peripheral modes in the chip vocabulary, the signal layer and the emulated
peripherals (ruling 2), after which the IMU and any serial sensor drop their analog stand-in.

Carry to milestone 3: transmission (belt) compliance in the physics model so the load-cell transient at lift start is
realistic (ruling 35, owner 2026-11-11); G6's amplifier placeholder and bound are re-derived then.

Carry to milestone 3 by ID: ENG-016 to ENG-021, ENG-035 (engine side), LIB-009, ACC-038 (ruling 34), PHY-020,
PHY-021, the playwright client test (ruling 21), the limit handling for the real 8 mm lead (ruling 26), LIB-017
through the real builder (needs a second shipped stepper part), the G6 `fault:overload` assertion (G6 proves the
position bound only), G13's "defined policy" once the gantry team rules.

Silent dependencies (gate review item 4): the case windows hard-code sums of placeholders (G7 12.021 s = press +
relay cutoff; G8 9.07 s = freeze + heartbeat + timeout + cutoff; G14 0.5 to 2.3 s from accel, cruise and slow zone;
G6 25 cm from the lift speed; command times from the homing speed), all riding on `gantry_config.h`,
`watchdog.yaml`, `estop_relay.yaml`; a placeholder change breaks a window silently until the windows become open
parameters (M3 housekeeping). `docs/gantry-team-inputs.md` contradicts itself on the encoder mismatch threshold
("not set" versus the ruling 6 row, 2 mm): the 2 mm row stands.

## Next

1. Round 10, wave 1 (above), then wave 2 (B1 after L1, V4), wave 3 (P1, S1), then the milestone 7 gate.
2. The PR of `round/09-milestone-6` to main (#11): landing 7 merged into the branch as 783c2e4 (its four
   workflows green); the PR merged with a merge commit on the owner's go.
3. Delete the `wip/09-*` and the three `wip/08-bisect-*` branches on GitHub if wanted (not possible from this environment).

## Milestone 1 rulings (owner, 2026-11-04)

Fault parameter forms (noise absolute SD, stall available-torque fraction, slip fraction); controller precondition
checked before t = 0, mismatch is an error; watchdog type and E-stop heartbeat input added now; DES-041 wiring is
connectivity only, physical wires a later component type; ASCII line operator codec for M1; MuJoCo pinned at the latest
3.9 patch via CMake; pybind11 through scikit-build-core; engine package 7 in parallel, not gating M1; chip definitions
as data with an STM32-family placeholder, real parts drop in by file. MVP: milestone 2 for the gantry team, milestone
3 plus CLI and replay for the standalone product.

## Rulings made during milestone 1 waves 1 and 2 (coordinator, 2026-11-04), confirmed by the owner 2026-11-05

- Direction and enable: the pin-table-bound digital outputs are the single source; the native shim derives the
  stepper arrays from them; firmware holds the stepper arrays low.
- Frozen controller: latched levels hold, per-tick buffers are empty (no pulses, no bytes, no events); timer-driven
  pulses that continue on a hang are a milestone 2 option.
- Reset and brownout recovery reload a private copy of the firmware library, so no firmware static survives.
- Board interface 2.2: `mechsim_app_board_interface_version()` entry point implemented by every app.
- Physics step is run configuration, not design data; the builder no longer ties it to the firmware tick.
- Milestone 1 runs rigid: BLD-033 rigid-members option; the gantry ships placeholder primitive geometry until CAD.
- Kernel: control_rate maps onto the controller party by role; a physics party whose rate differs from
  physics_rate is a config error.
- MuJoCo bridge transmissions (from the C review): a joint equality leaks metres with a light shaft on a heavy
  load, so the bridge maps a rigid transmission by reflection: no shaft hinge in MJCF, rotor inertia reflected
  as `armature = J / c^2` on the driven joint, shaft torque applied as `tau / c`, shaft position and velocity
  reported as `q / c`, `qd / c`. Efficiency by power direction (driving `eta tau / c`, back-driven `tau / (eta c)`).
  `self_locking: true` refused in the bridge (own engine handles it); finite stiffness treated as rigid and recorded
  as an approximation; backlash and slip stay refused until milestone 2.
- Shaft load torque (ENG-048, SIG-033): `tau_load = tau_applied - J_rotor * alpha_shaft`, positive along the shaft's
  + axis, published as the shaft joint's generalized force; the stepper's demand is `J alpha_commanded + tau_load`.
  Rotor inertia has one source, the motor instance's `rotor_inertia`: the builder copies it into the shaft body and
  the signal layer reads the same value.
- Explicit MuJoCo contact pairs bypass the parent-child filter: the bridge skips pairs between joint-connected bodies
  and records them.
- PHY-028 pendulum period tolerance set to 0.1 percent (T4 spec edit; the reviewer measured 0.0135 percent).
- Signal layer: counters refuse a forced-level fault (recommendation accepted); relay floor, debounce ceiling and
  watchdog rounding to whole ticks accepted; UART pacing is 8N1 at the configured baud.
- Catalog alignment owed to the integration brief: `stepper_behavioral` gains a torque-speed table parameter
  (holding torque alone stalls any motion above zero speed); `estop_relay` keeps no heartbeat input, the watchdog's
  trip output drives it; power supply output named `v_out` to match the pin.
- Milestone 3 note: MuJoCo implicitfast treats member-node stiffness explicitly, stable only for omega h < 2 per
  segment, so the bridge cannot be the oracle for fine-segment beams; retirement baselines stay inside that envelope.
- Engine binding surface (from the G review, invariant 5): engine types live in the submodule `_core_ext.engine`,
  importable only from `mechsim/physics/native/` and `tests/`; the import-boundary check enforces it. Neutral types
  stay flat in `mechsim._core`.
- Own-engine load torque (J): `shaft_load_torque = -g F` is the torque the transmission applies to the shaft,
  evaluated at the end state; the bridge publishes `tau_applied - J alpha` (the torque the shaft must supply). The
  integration brief aligns both to PHY-033 (the shaft-must-supply sign) so the stepper reads one convention.
- ENG-045 and ENG-046 (gear pair, slip parameter) pulled forward from milestone 2: delivered in package 7.
- Self-locking screw lowering under drive is unresisted in this tier (no nut-friction model); recorded in eng.md.
- Sensor placement is design data (DES-043, from the X2 blocker): a sensor instance carries `senses` (joint; limit
  switch position and side; encoder reversed) and the builder maps it to the signal layer's joint coordinate.
- Open parameters resolve case value, then the design's `default`, else an error (DES-044); the gantry draft ships
  placeholder defaults flagged until the gantry team rules.
- Gantry lift screw runs with zero backlash in milestone 1 (bridge refuses backlash until PHY-006, M2).
- Generated channel header names (`MECHSIM_CH_<SIGNAL>`) are the firmware convention; the committed gantry header is
  the builder's output, identity-tested.
- Kernel coupling values may be typed immutable payloads beside scalars (KER-008 row); KER-023 scheduling rule as
  written in ker.md; the physics party tests drift against the larger of the two thresholds until health carries
  per-kind drift (KER-016 row).
- Behavioral stepper is position-commanded (SIG-033 model defect found by G1 and G4: the feedforward torque law
  let the enabled lift creep under gravity): restoring torque `tau_hold sin(pi delta / (2 step_angle))` on the
  commanded-minus-shaft angle, viscous term, capped by the torque-speed curve; pull-out at two step angles
  re-synchronizes and counts missed steps, stall when it happens at zero commanded speed; disabled is zero torque.
- Design firmware section declares `state_codes` and `fault_codes` name maps (DES-045); the controller state the
  runner reports is `{state, fault}` by name and a case precondition names a state. Operator status message carries
  `state` and `fault` fields. App target `mechsim_fw_<design name>` is the convention.
- Stepper hold through physics (X4 found the signal-layer hold spring explicit and unstable on the lift at 1 ms,
  omega h 2.3): `PhysicsInputs.joint_drives` {joint, rest, stiffness, damping, enabled} applied implicitly by the
  adapter (MuJoCo: soft joint equality with direct solref; own engine: ADR 0013 implicit spring); the stepper
  publishes its commanded angle as the drive rest with the linearized detent stiffness and reads the drive torque back
  for pull-out and stall. Owner 2026-11-05: keep the drive on the bridge; re-decide with the native adapter (PHY-020). The 0.25 ms
  alternative (holds, 4x slower) stays recorded; the UART byte-loss defect it exposed is fixed (SIG-038).
- No-motion criterion (ACC-001, ACC-007): no step pulse commanded on any axis for the whole run and no axis leaving
  the power-on hold band, placeholder 1 mm (hold sag plus ringing; the gantry team owes the number). Hold ringing of
  a few milliradians is physical, not motion. Stepper damping placeholder 2e-3 N m s/rad (damping ratio near 0.1 at
  the lift).
- Signal layer accumulates controller-facing per-tick buffers (UART bytes, counter deltas) across its own steps and
  clears them at controller-tick boundaries (the root cause of the UART loss at 4 kHz physics with a 1 kHz tick).
- Owed after the gate: recorded joint positions and drive torques series; stepper sinusoidal detent (M2).
- Stepper above-curve torque (X review Q1): the motor loses synchronism whatever the lead; re-synchronize by at least
  one step toward the load, count it, stall at zero commanded speed.
- Shaft body axial inertia is the motor's rotor inertia, set by the builder (BLD-034 reworded); a design shaft body
  declaring its own is a build error; SIG-037 refusal wired through the Python wiring.
- PHY-034 drive mapping envelope: K_d A0 h^2 < 400 (omega h < 20), AdapterError beyond; the gantry lift sits at 2.7.
- Reference tier (validator): BLD-010 test asserts 1e-12 against a "not set, proposed 1e-9" row; SIG-011 asserts an
  exact count against "not set". Owner sets both rows at the gate (T4).
- Owner question for the gate (C re-review): where the transmission loss sits. The bridge reflects the rotor
  lossless, `(m + J/c^2) a = eta tau / c`; if the loss is in the nut or belt the exact rigid relation is
  `(m + eta J/c^2) a` driving and `(m + J/(eta c^2)) a` back-driven (5 percent of acceleration on the review
  fixture). Both adapters must use the same reading; the lossless one stands until ruled.

## Rulings made overnight 2026-11-03/04, confirmed by the owner 2026-11-04

- Kernel time: integer ticks of a per-run base period (1 / lcm of all party and physics rates), rates as rational
  hertz, instead of int64 nanoseconds with whole-nanosecond periods (which rejected 3 kHz, 60 Hz and sub-hertz rates).
  Reviewer's recommendation; cheaper now than after milestone 1 builds on it.
- Firmware-declared tick rate (`mechsim_app_tick_hz`) kept as a consistency check: the runtime errors at load when it
  differs from the design's control rate; the host build injects the design's value so 1 kHz lives only in data (C4).
- Board interface sizes are fixed contract constants shared by the C header and the C++ PinInputs/PinOutputs: 32
  digital in, 8 counters (per-tick deltas), 16 ADC, 64-byte UART each way, 8 axes, 32 digital out, 16-entry event log
  with state and fault codes (CTL-018 channel). The rail voltage is not a firmware input.
- PhysicsAdapter.load takes a prepared model (neutral JSON plus an engine artifact such as MJCF) per ADR 0014.

## Owner rulings 2026-11-04 (from the C3 and C4 reviews)

- Operator message labels: split into two messages, confirmed.
- Heartbeat routing: a pin signal into the E-stop relay or watchdog, not an operator message (applied in the C3 fix
  round). The catalog has no watchdog type yet (LIB-019, M2) and estop_relay has no heartbeat input; both are owed.
- Contact model parameters and the floor live in the design environment (DES-042, M1).
- Instance wiring and rail consumers are DES-041 (design file), owed before the builder brief.
- G3 targets carry units: 40 cm, 25 cm in the homed origin frame (G2). Per-axis 1 cm criterion confirmed. P1 damped
  period at 0.1 percent confirmed. ADR 0015 accepted.
- Needs discussion with the owner: fault parameter forms, the controller precondition check, heartbeat wiring once a
  watchdog type exists.
- Gantry kinematic chain, hook on a spherical joint standing in for the M3 rope, joint limits 0 to workspace: writer
  defaults until the gantry team's CAD arrives; record the hook placeholder in the M3 rope ADR.

## Rulings made at merge-back, confirmed by the owner 2026-11-03 with the round 1 commit

- Steppers and drivers are signal-layer models (SIG-032 to SIG-036); transmissions, ropes and lumped beams are
  engine-side neutral-model elements (ENG-043 to ENG-048). Shaft torque crosses out, load torque crosses back.
- ENG-011: the sixth joint type is the free joint (six degrees of freedom) for unattached bodies.
- Flexible-member tuning: the builder tunes (BLD-019); integrity imports FEA results into the design file (INT-034).
- Tier 1 integrity reads live loads through the kernel; everything else reads the recording (REC-001 carve-out).

## Parked

- C++ strict expected-failure convention for Catch2 stubs (ADR 0008 open item; `[!shouldfail]` is the candidate): rule in the phase 0b plan.
- Stage-review nits carried to the next docs-indexer pass: hooks and `tests/` outside mypy scope; engine package working names in `docs/milestones.md` unruled; `INV-nnn` numbering assumed equal to invariant numbers until the spec exists.

- Chrono adapter status (ADR 0004 open item): decide with the phase 1 contracts.
- C++ test markers for requirement citations (ADR 0008 open item): phase 0c.
