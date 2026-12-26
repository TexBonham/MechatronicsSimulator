# Session Cost Log

One row per main task and one row per agent run. Agent tokens come from the task notification. Inline estimates are
from file reads. Archived rounds move to `docs/cost-log-archive.md` at round close. Reference per-run sizes by agent
type live in the root `CLAUDE.md` dispatch table once measured.

| Date | Task | Mode | Tokens (est.) | Notes |
|------|------|------|:-------------:|-------|
| 2026-12-24 | Round 11 close merged, rulings recorded (landing 6), PR #13 merged, round 12 plan and briefs | inline | ~260K | `docs/briefs/round-12/` |
| 2026-12-24 | M9-R2: a criterion on a rated load, the impact check's rise time | module-writer | 391K | 64 calls; f77f273 |
| 2026-12-24 | Invariant audit of M9-R2 | invariant-auditor (Sonnet) | 76K | no major finding, four texts |
| 2026-12-24 | Stage review of M9-R2 | Fable (general-purpose) | 196K | accept with fixes; G12's new impact flag, which the writer had missed |
| 2026-12-24 | M9-V2: one set of rules for validate and the run | module-writer | 499K | 76 calls; 36b624c, twice a median writer |
| 2026-12-24 | Invariant audit of M9-V2 | invariant-auditor (Sonnet) | 108K | no invariant broken; two texts stronger than the code, one corner where run and validate differ |
| 2026-12-24 | Stage review of M9-V2 | Fable (general-purpose) | 233K | accept with fixes; 440 edited designs, none that ran is refused; the property test had become blind |
| 2026-12-24 | M9-R2 fix round | module-writer (resumed) | 509K | 26 calls (whole transcript); 48f3c61; five items, 19 gantry runs on the final code |
| 2026-12-24 | Narrow re-check of M9-R2 | Fable (general-purpose, fresh) | 171K | 17 calls; accept, own runs of G7, G12, G13, G14; a dip in the recorded force as the lift lands on its stop |
| 2026-12-24 | M9-T2: a second user machine, reference tests on user copies | module-writer | 320K | 40 calls; 2ba7499 |
| 2026-12-24 | Invariant audit of M9-T2 | invariant-auditor (Sonnet) | 76K | no product rule broken; ACC-055 lacks the turntable's own bounds, a mistake test that swaps lines and not pins |
| 2026-12-24 | M9-E2: forces recorded as the step applied them, and a landing on a travel limit | module-writer | 476K | 104 calls; b0bbdfe, 876df18; three tests outside its files left red for a ruling |
| 2026-12-24 | Invariant audit of M9-E2 | invariant-auditor (Sonnet) | 100K | 22 calls; one row now untrue (ENG-030), tolerances without a reason |
| 2026-12-24 | M9-V2 fix round | module-writer (resumed) | 616K | 30 calls (whole transcript); 5dead81, f76999a; eleven items |
| 2026-12-25 | Stage review of M9-T2 | Fable (general-purpose) | 185K | 23 calls; accept with fixes; 17 seeds, the homing step not held |
| 2026-12-25 | Stage review of M9-E2 | Fable (general-purpose) | 228K | 47 calls; accept with fixes; the three red tests derived, a landing's force depends on the step |
| 2026-12-25 | M9-T2 fix round | module-writer (resumed) | 385K | 10 calls (whole transcript); 74ca46c; eleven items |
| 2026-12-25 | Re-check of M9-T2: three seeds of the coordinator's | inline | ~15K | all noticed; tests only, no agent spent |
| 2026-12-25 | Narrow re-check of M9-V2 | Fable (general-purpose, fresh) | 225K | 24 calls; accept with fixes; 394 edits by the oracle, none that runs is refused; a sound design told as refused by its cases' values |
| 2026-12-25 | M9-E2 fix round | module-writer (resumed) | 574K | 28 calls (whole transcript); 4e0c188, 5c159d1; eight items, three red tests on derived values |
| 2026-12-25 | Narrow re-check of M9-E2 | Fable (general-purpose, fresh) | 220K | 22 calls; accept; drag by its own oracle (7e-15 N), the Python tests fail on the old engine |
| 2026-12-25 | M9-V2 second fix round | module-writer (resumed) | 734K | 28 calls (whole transcript); 3f8b468; six items |
| 2026-12-25 | Landings 1 and 2: merges, gantry baseline, own re-check of V2, briefs M9-L2 and the fix briefs | inline | ~300K | cdaa97a; `wip/12-land2` 29de6d3 |
| 2026-12-25 | M9-E3 part 1: a snap on the applied force; the taut set traced | module-writer | 346K | 76 calls; 77a184c; part 2 stopped as the brief says, with a cause and a proposal |
| 2026-12-25 | M9-D1: the archive repeats its run, a digest over a design's files | schema-author | 374K | 262897c; the gantry suite run whole in scratch, nothing moved |
| 2026-12-25 | Invariant audit of M9-D1 | invariant-auditor (Sonnet) | 90K | a run ended by a changed file could replace a good baseline entry (V3's file) |
| 2026-12-25 | M9-V3: validate warns; a baseline keeps its results | module-writer | 490K, 93 calls | 5abb334; twelve kinds of mistake, three warnings on shipped files (the gantry's upper switches) |
| 2026-12-25 | Stage review of M9-D1 | Fable (general-purpose) | 219K | 26 calls; accept with fixes; 104 edits at six moments of a run, no archive that is not what ran |
| 2026-12-25 | Invariant audit of M9-V3 | invariant-auditor (Sonnet) | 82K | no invariant broken; the list of what no run reads can fall behind |
| 2026-12-25 | Stage review of M9-V3 | Fable (general-purpose) | 252K | 31 calls; accept with fixes; two warnings on sound designs |
| 2026-12-25 | M9-D1 fix round | schema-author (resumed) | 474K | 22 calls (whole transcript); 09a6446, f5a044b; the real-time step of CI had failed on a stand-in |
| 2026-12-25 | M9-V3 fix round | module-writer (resumed) | 600K | 30 calls (whole transcript); cae5eeb, 9f6a7f3; seven items |
| 2026-12-25 | Narrow re-check of M9-V3 and M9-D1 together | Fable (general-purpose, fresh) | 205K | 24 calls; both accepted; 60 edits through `suite --write-baseline`, no result lost |
| 2026-12-25 | M9-E3 part 2: a taut set that always settles | module-writer (resumed) | 531K, 58 calls (whole transcript) | cdd5187; 224 of 400 random rigs stopped before, none now |
| 2026-12-25 | Invariant audit of M9-E3 | invariant-auditor (Sonnet) | 106K | no user told of a settled step; a test's bound wider than its row |
| 2026-12-25 | Stage review of M9-E3 | Fable (general-purpose) | 311K | 43 calls; part 1 accepted; part 2: runs that ended in an error now pass with energy from nothing |
| 2026-12-25 | M9-E3 fix round: a rope's energy from nothing weighed, the run ended or the line written | module-writer (resumed) | 747K, 49 calls (whole transcript) | 23b3997; the stop reaches ordinary steps of a run whose set came back |
| 2026-12-25 | M9-L2: the approximation lines in plain words, the detail in the archive | module-writer | 468K, 90 calls | e5f48a8; G1 from 38 lines to 23; table `docs/briefs/round-12/m9-l2-lines.md` |
| 2026-12-25 | Invariant audit before landing 4 (E3's fix round, L2) | invariant-auditor (Sonnet) | 124K, 25 calls | no blocker; what the merge joins by hand |
| 2026-12-25 | Re-check of M9-E3's fix round | Fable (general-purpose) | 259K, 32 calls | accept with fixes; a light rope on a heavy body gains more than its own energy under the limit |
| 2026-12-25 | Stage review of M9-L2 | Fable (general-purpose) | 264K, 36 calls | accept with fixes; "nothing to do" was false on the turntable |
| 2026-12-25 | The turntable at finer steps: cause traced, independent integration | inline | ~60K | a tick's pulses come in one bunch: gate item 14 |
| 2026-12-25 | M9-L2 fix round | module-writer (resumed) | 599K, 32 calls (whole transcript) | 7ad28c1; the coordinator's cause for the turntable's lost steps was wrong, found by it |
| 2026-12-25 | Own check of M9-L2's fix round; every shipped case at the substeps its report advises | inline | ~60K | A6 fails at 7, no gantry verdict moves: gate item 16 |
| 2026-12-25 | M9-E3 second fix round: the share is of the rope's own motion and stretch | module-writer | 400K, 66 calls | 7229132; 143 of 360 random ropes end at 1 ms, one at 0.1 ms |
| 2026-12-25 | E3 and L2 joined, the rope lines' plain texts, the fixes of the check before landing 4 | inline | ~150K | `wip/12-land4` c068863 |
| 2026-12-25 | Check before landing 4: E3's second fix round, L2's, the join | Fable (general-purpose) | 243K, 34 calls | accept, accept with fixes, accept with fixes; no run of before moved by a bit |
| 2026-12-25 | M9-P: the reader trial, a jib arm | general-purpose (Opus) | 298K, 44 calls | both cases pass; the report's advice ends the run: `m9-p-result.md` |
| 2026-12-25 | Trial follow-up: the jib at 1 to 28 substeps, the rails' weight, the gantry with lighter rails; landing 4 merged | inline | ~80K | two briefs, gate items 17 and 18 |
| 2026-12-25 | M9-P2: a flexible body's weight, three warnings, the comparison with values, the guide | module-writer | 526K, 97 calls | 05ca7f9; the gantry from 3 warnings to 10, no status moves |
| 2026-12-25 | Stage review of M9-P2 | Fable (general-purpose) | 213K, 39 calls | accept with fixes; two warnings on sound designs |
| 2026-12-25 | M9-P1: advice the engine takes, errors that say what to do, the jib as a fixture | module-writer | 555K, 121 calls | fa04505; the check is not monotone in the count; a static start on a stiff wire cured |
| 2026-12-25 | M9-P2's fixes after its review, `run --design` refuses another design's case, landing 5 joined | inline | ~140K | f0d4609, `wip/12-land5` |
| 2026-12-25 | Invariant audit of M9-P1 and M9-P2 | invariant-auditor (Sonnet) | 123K, 21 calls | no blocker; the guide's sentence on the largest number, at the join |
| 2026-12-25 | Stage review of M9-P1 | Fable (general-purpose) | 222K, 40 calls | accept with fixes; every number named runs on 12 machines, 200 hangings |
| 2026-12-25 | M9-P1's fixes after its review: the start's error says what is left, names ropes and slack ones | inline | ~90K | `wip/12-land5` |
| 2026-12-25 | Re-check before landing 5: the coordinator's fixes and the join | Fable (general-purpose) | 208K, 40 calls | accept with fixes; a supply at exactly half or double was not told |
| 2026-12-25 | M9-P repeat: a second reader acts on the report | general-purpose (Opus) | 225K, 23 calls | no error on the way, but lines that are not true: `m9-p-result.md`, second table |
| 2026-12-25 | M9-P3: report lines that are true and can be used | module-writer | 510K, 124 calls | d261967; the brief's reading of the shaking factor was wrong, found by it |
| 2026-12-25 | Invariant audit of landing 5's last part | invariant-auditor (Sonnet) | 81K, 13 calls | no blocker |
| 2026-12-25 | Re-check of M9-P3 | Fable (general-purpose) | 262K, 34 calls | accept with fixes; a count called sure is refused: led to the engine's round-off |
| 2026-12-25 | M9-P, the third reader | general-purpose (Opus) | 256K, 21 calls | `m9-p-result.md`, third table |
| 2026-12-25 | M9-P4: the check of a carried load in one unit, the lines the third reader proved false | inline | ~300K | `lag_spectral_radius`; two briefs had worked around it |
| 2026-12-25 | Invariant audit of M9-P4 | invariant-auditor (Sonnet) | 75K, 13 calls | no blocker; two sentences claimed more than was checked |
| 2026-12-25 | Re-check of M9-P4 | Fable (general-purpose) | 189K, 36 calls | accept with fixes; the engine's number right on 394 matrices, 143 wrong before |
| 2026-12-25 | M9-P, the fourth reader | general-purpose (Opus) | 241K, 19 calls | 19 of 22 lines followed came true; `m9-p-result.md` |
| 2026-12-25 | Texts after the fourth reader, landing 5 joined, the gate's briefs | inline | ~100K | `wip/12-land5` 0c59357 |
| 2026-12-25 | Gate: invariant audit of round 12 | invariant-auditor (Opus) | 228K, 25 calls | no blocker, no major, six minor |
| 2026-12-25 | Gate: review of round 12 | Fable (general-purpose) | 235K, 37 calls | FAIL on one item, the reader's proof on a screw carriage; `review-round12-gate.md` |
| 2026-12-25 | M9-P5: a motor's report leads to the right answer; the pulses of a tick even | inline | ~350K | 108 random screw drives; `m9-p5.md`, 0e75c22 |
| 2026-12-25 | Re-check of M9-P5 | Fable (general-purpose) | 228K, 35 calls | blocker closed; one false pass left (an undamped belt, 0.025 N m to spare) |
| 2026-12-25 | M9-P5, after its re-check | inline | ~120K | f1914a3 |
| 2026-12-25 | Second pass of the re-check of M9-P5 | Fable, resumed | 268K whole transcript, 10 calls | blocker and false pass closed; 15 machines followed to the end |
| 2026-12-25 | Invariant audit of M9-P5 | invariant-auditor (Sonnet) | 82K, 14 calls | one major: 0.2 ms is refused beside a tick of 2 kHz or 400 Hz; fixed in d45f9a1 |
| 2026-12-25 | Close sweep of the round's contracts | docs-indexer (Haiku) | 122K, 29 calls | local on `wip/12-close` |
| 2026-12-25 | Gate: reference tier of round 12, read from CI | reference-validator (Sonnet) | 93K, 18 calls | no miss |
| 2026-12-25 | Gate: the verdict confirmed | Fable (general-purpose, fresh) | 158K, 27 calls | pass with owner confirmations; the guide's early stop was wrong; `review-round12-gate-confirm.md` |
| 2026-12-25 | Landings 5 and 6, the decision list corrected, the gate report | inline | ~100K | 3de6c14; `wip/12-land6` |
