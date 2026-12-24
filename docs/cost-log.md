# Session Cost Log

One row per main task and one row per agent run. Agent tokens come from the task notification. Inline estimates are
from file reads. Archived rounds move to `docs/cost-log-archive.md` at round close. Reference per-run sizes by agent
type live in the root `CLAUDE.md` dispatch table once measured.

| Date | Task | Mode | Tokens (est.) | Notes |
|------|------|------|:-------------:|-------|
| 2026-12-23 | Round 10 close merged, PR #12, landing 7 (the owner's rulings recorded), round 11 plan | inline | ~150K | `docs/briefs/round-11/plan.md` |
| 2026-12-23 | Stage review of landing 7 | Fable (general-purpose) | 124K | 16 calls; accept with wording fixes |
| 2026-12-23 | Round 11 start: PR #12 merged, S1 (INV-022's digest), briefs V1 and U1, review brief | inline | ~140K | `docs/briefs/round-11/` |
| 2026-12-23 | M8-V1: validate's checks, the guide | module-writer | 286K | 82 calls; `wip/11-v1` |
| 2026-12-23 | Invariant audit of M8-V1 | invariant-auditor (Sonnet) | 100K | 18 calls; two findings |
| 2026-12-23 | Stage review of M8-V1 | Fable (general-purpose) | 231K | 29 calls; accept with fixes |
| 2026-12-23 | M8-U1: a user's parts, types by built-in | module-writer | 252K | 86 calls; `wip/11-u1` |
| 2026-12-23 | Invariant audit of M8-U1 | invariant-auditor (Sonnet) | 96K | 12 calls; one stale spec row, two minor |
| 2026-12-23 | Stage review of M8-U1 | Fable (general-purpose) | 218K | 35 calls; accept with fixes |
| 2026-12-23 | M8-U1 fix round (transcript total) | module-writer | 313K | 18 calls; seven items |
| 2026-12-23 | M8-V1 fix round (transcript total) | module-writer | 227K | 40 calls; eight items |
| 2026-12-23 | Re-check of M8-U1 and landing 1 (transcript total) | Fable (general-purpose) | 265K | 12 calls; closed, two test failures found that the landing had fixed |
| 2026-12-23 | Re-check of M8-V1's fixes, twice (transcript total) | Fable (general-purpose) | 296K | 14 calls; two items open, then two in their fix, all fixed at the landing |
| 2026-12-24 | Landing 1 merged, briefs F1, U2, R1 written and started, a ruling on `acts_on` | inline | ~120K | `docs/briefs/round-11/` |
| 2026-12-24 | M8-R1: rated load, stepper range | module-writer | 250K | 79 calls; `wip/11-r1` |
| 2026-12-24 | Invariant audit of M8-R1 | invariant-auditor (Sonnet) | 80K | 14 calls; two silent paths, one constant not tied to the spec |
| 2026-12-24 | M8-F1: firmware beside the design | module-writer | 225K | 84 calls; `wip/11-f1` |
| 2026-12-24 | M8-U2: types that say what they are | schema-author | 205K | 85 calls; `wip/11-u2` |
| 2026-12-24 | Invariant audit of M8-F1 | invariant-auditor (Sonnet) | 77K | 16 calls; stale rows, one bare error |
| 2026-12-24 | Invariant audit of M8-U2 | invariant-auditor (Sonnet) | 90K | 17 calls; a transmission on a signal built-in loads, stale rows |
| 2026-12-24 | Stage review of M8-R1 | Fable (general-purpose) | 213K | 38 calls; accept with fixes; a slack rope pushes for one tick (engine) |
| 2026-12-24 | Stage review of M8-U2 | Fable (general-purpose) | 215K | 39 calls; accept with fixes, no silent wrong result |
| 2026-12-24 | Stage review of M8-F1 | Fable (general-purpose) | 215K | 39 calls; accept with fixes; a stale header in a subfolder passes |
| 2026-12-24 | M8-R1 fix round | module-writer (resumed twice) | 194K | 37 calls (whole transcript); 4d1b8ee nine items, a1d563f the settle time |
| 2026-12-24 | M8-U2 fix round | module-writer (resumed) | 268K | 12 calls (whole transcript); 8d2d836, nine items |
| 2026-12-24 | M8-F1 fix round | module-writer (resumed) | 298K | 15 calls (whole transcript); 16861e5, ten of eleven items |
| 2026-12-24 | Re-check of M8-F1's fixes | Fable (resumed) | 236K | 5 calls (whole transcript); accept with one fix, a byte order mark hid a stale header |
| 2026-12-24 | Re-check of M8-U2's fixes | Fable (resumed) | 248K | 8 calls (whole transcript); accept |
| 2026-12-24 | Re-check of M8-R1's fixes | Fable (resumed) | 246K | 8 calls (whole transcript); accept |
| 2026-12-24 | M8-C1: a design's own parts folder, and its files in the archive | module-writer | 263K | 83 calls; 59d1daa, 1296 added |
| 2026-12-24 | Invariant audit of M8-C1 | invariant-auditor (Sonnet) | 114K | 16 calls; no major finding, four minor |
| 2026-12-24 | Stage review of M8-C1 | Fable (general-purpose) | 246K | 34 calls; accept with fixes, no silent wrong catalog |
| 2026-12-24 | M8-C1 fix round | module-writer (resumed) | 389K | 21 calls (whole transcript); 2a9b1fc, eight items, a run loads its own copy of the firmware |
| 2026-12-24 | Re-check of M8-C1's fixes | Fable (resumed) | 288K | 9 calls (whole transcript); accept, two low faults fixed on landing 3 |
| 2026-12-24 | Invariant audit of M8-E1 | invariant-auditor (Sonnet) | 79K | 10 calls; invariants hold, three texts |
| 2026-12-24 | M8-E1: the rope force in recorded reactions | module-writer | 131K | 88 calls; ebfb417, six oracles, seven gantry cases |
| 2026-12-24 | Stage review of M8-E1 | Fable (general-purpose) | 242K | 43 calls; accept with fixes; own oracle to round-off; a false rope snap found beside it |
| 2026-12-24 | M8-E1 fix round | module-writer (resumed) | 299K | 43 calls (whole transcript); fd3a96e, eight tests, cost under 1 % |
| 2026-12-24 | M8-P1: a machine by someone with only the guide | general-purpose (Opus) | 243K | 27 calls; `/home/user/my-slide/`, the lift passes, ten stops, `m8-p1-report.md` |
| 2026-12-24 | Narrow review of landing 3 | Fable (general-purpose, fresh) | 197K | 28 calls; accept, four low texts and tests |
| 2026-12-24 | M8-P3: the guide completed, ACC-055 | module-writer | 349K | 56 calls; a520c22, 9c65b16, about 30 runs of the lift |
| 2026-12-24 | M8-P2: words a newcomer can act on | module-writer | 367K | 63 calls; five commits to 415a213, six items and `state:` as a quantity |
| 2026-12-24 | Invariant audit of M8-P2 and P3 | invariant-auditor (Sonnet) | 104K | 23 calls; no major finding, two minor |
| 2026-12-24 | Stage review of M8-P2 and P3 | Fable (general-purpose) | 224K | 40 calls; accept with fixes, three medium |
| 2026-12-24 | M8-P2 and P3 fix round | module-writer (resumed) | 493K | 30 calls (whole transcript); 3ddc40c, seven items, a sweep over a case's open parameter repaired |
| 2026-12-24 | Re-check of M8-P2 and P3's fixes | Fable (resumed) | 276K | 12 calls (whole transcript); accept, no new fault |
| 2026-12-24 | Gate audit of round 11 | invariant-auditor (Opus) | 332K | 35 calls; no blocker, F1 to F8, repaired inline on `wip/11-land5` |
| 2026-12-24 | Gate review of round 11 | Fable (general-purpose) | 212K | 33 calls; pass with owner confirmations after two items; a turntable by hand |
| 2026-12-24 | Re-check of the gate repairs | Fable (resumed) | 247K | 13 calls (whole transcript); accept with one guard, added |
| 2026-12-24 | Round 11 close sweep | docs-indexer (Haiku) | 192K | 31 calls; five contracts trimmed, 27 index paths corrected |
| 2026-12-24 | Reference tier of the round 11 gate | reference-validator (Sonnet) | 92K | 14 calls; no miss; g++, clang, renode logs |
