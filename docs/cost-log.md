# Session Cost Log

One row per main task and one row per agent run. Agent tokens come from the task notification. Inline estimates are
from file reads. Archived rounds move to `docs/cost-log-archive.md` at round close. Reference per-run sizes by agent
type live in the root `CLAUDE.md` dispatch table once measured.

| Date | Task | Mode | Tokens (est.) | Notes |
|------|------|------|:-------------:|-------|
| 2026-12-23 | Round 10 plan, wave 1 and 2 briefs, dispatch | inline | ~120K | `docs/briefs/round-10/` |
| 2026-12-23 | M7-V1 CPU level (REC-029), accepted tolerances named | inline | ~130K | f4c6964 |
| 2026-12-23 | M7-L1 closed loops in a design file | module-writer | 180K | 80 calls; 764b470 |
| 2026-12-23 | M7-V3 firmware and kernel rows | firmware-builder | 354K | 55 calls; 3230f5d |
| 2026-12-23 | M7-L1 stage review | general-purpose (Fable) | 201K | 30 calls; accept with fixes |
| 2026-12-23 | M7-L1 invariant audit | invariant-auditor | 81K | 14 calls; 0 blockers, 1 major (load case export silent on the closing pin) |
| 2026-12-23 | M7-V2 invariant rows | module-writer | 207K | 80 calls; ab294f4; INV-003 and INV-006 do not hold (V5) |
| 2026-12-23 | M7-V3 fix round (FW-006, KER-016, KER-023) | firmware-builder | 236K | 81 calls in all; b10d9ec |
| 2026-12-23 | Landing 1 (V1 to V3) assembled, V5 brief, review briefs | inline | ~45K | `wip/10-land1` ee499ba |
| 2026-12-23 | Landing 1 invariant audit | invariant-auditor | 144K | 23 calls; 0 blockers, 0 major, 2 minor; far above its peers (43K): 4,300-line diff of tests |
| 2026-12-23 | M7-L1 fix round (review and audit) | module-writer | 279K | 103 calls in all; dfeb361 |
| 2026-12-23 | M7-V4 library and data rows | module-writer | 197K | 77 calls; 7d892ed; LIB-006, LIB-008, LIB-021 do not hold in full |
| 2026-12-23 | Landing 2 (L1, V4) assembled, V6 and S1 briefs | inline | ~35K | `wip/10-land2` 6dd42d9 |
| 2026-12-23 | M7-L1 re-check of the fix round | general-purpose (Fable) | 24K | 12 calls; resumed (225K in all); accept |
| 2026-12-23 | Landing 1 stage review | general-purpose (Fable) | 250K | 35 calls; accept with fixes: 1 high, 6 medium, 6 low |
| 2026-12-23 | M7-V3 second fix round (FW-006 again, KER-023, KER-026, FW-008) | firmware-builder | 357K | 20 calls on resume; a982374 |
| 2026-12-23 | P1 brief, PR 11 merged to main | inline | ~40K | `m7-p1.md`; main b5f3993 |
| 2026-12-23 | M7-V2 fix round (scans, notes below the CPU level) | module-writer | 314K | 20 calls on resume; 578fec1 |
| 2026-12-23 | M7-V6 reference test per shipped type (LIB-021) | module-writer | 217K | 58 calls; 894ef8d; hook and end effector left, two proof loads wrong |
| 2026-12-23 | Landing 1 fixes re-checked, V4 stage review | general-purpose (Fable) | 376K | 26 calls on resume; fixes accepted; V4 accept with fixes (3 medium, 4 low) |
| 2026-12-23 | M7-V5 units and part tiers | module-writer | 195K | 96 calls; 766443a; 42 neutral models identical, G1's digest re-recorded (design bytes) |
| 2026-12-23 | Landings 2 and 3 assembled, INV-007 drift case, proof loads | inline | ~70K | `wip/10-land3` |
| 2026-12-23 | M7-P1 engine speed and stepper pull-out torque | module-writer | 335K | 49 calls; 6bab9e1; CI numbers pending; both rows back to the owner in part |
| 2026-12-23 | M7-V4 fix round (every type copied, LIB-008 extent) | module-writer | 360K | 31 calls on resume; 10ccae8; 20 of 24 types refused as a user's copy |
| 2026-12-23 | Invariant audit of V5 and V6 | invariant-auditor | 85K | 14 calls; 2 spec-marking findings, applied on landing 4 |
| 2026-12-23 | Landing 4 assembled (V4 fixes, P1), stale constructor call in V6's test bench fixed | inline | ~40K | `wip/10-land4`; replaces landing 3 |
| 2026-12-23 | Stage review of V5, V6 and V4's fixes | general-purpose (Fable) | 285K | 57 calls; 1 blocker (already fixed on landing 4), 4 medium, 6 low |
| 2026-12-23 | M7-S1 test runner carry | module-writer | 353K | 61 calls; 9881d6b |
| 2026-12-23 | Review fixes, two baseline crashes, landing 5 | inline | ~110K | 0a3b5f4, 6c2afde; `lib-008-user-types.md` |
| 2026-12-23 | Invariant audit of S1, P1 and the review fixes | invariant-auditor | 96K | 19 calls; 3 minor, applied |
| 2026-12-23 | Stage review of S1, P1 and the last review's fixes | general-purpose (Fable) | 241K | 42 calls; brake accepted; G9 not to be judged; 3 medium, 7 low |
| 2026-12-23 | Fixes of that review, unwritable files, landing 5 pushed | inline | ~90K | `wip/10-land5` |
| 2026-12-23 | M7-B1 joint backlash in the engine | module-writer | 305K | 109 calls; 2e911df, 2f78b8f; found a transmission's backlash gaining energy on the second-order tier |
| 2026-12-23 | Landing 6 assembled, BLD-047 (component masses) | inline | ~60K | `wip/10-land6`, 29584c1 |
| 2026-12-23 | Joint backlash and coordinator commits: invariant audit | invariant-auditor (Sonnet) | 109K | 15 calls; 7 findings, all marks, tests and wording |
| 2026-12-23 | Review: joint backlash and coordinator commits | general-purpose (Fable) | 254K | 51 calls; damper wrong on both tiers, transmission backlash on the tier confirmed; `m7-b1-fix.md` |
| 2026-12-23 | Audit and review fixes on landing 6 (marks, BLD-047, suite command) | inline | ~70K | 82f4d0e, db7cef6 and the commit after it |
| 2026-12-23 | M7-B1 fix round (one law on both tiers, refusals) | module-writer | 340K | 59 calls on resume; d83d933; corrects the review's reference |
| 2026-12-23 | Second review: joint backlash fix round, suite command | general-purpose (Fable) | 262K | 27 calls; accept with fixes, wording and two edges |
| 2026-12-23 | Its fixes, landing 6 pushed, gate briefs | inline | ~90K | 304790c |
| 2026-12-23 | Round 10 gate review: pass with owner confirmations | general-purpose (Fable) | 193K | 39 calls; hand trial of a new design; `gate-decisions.md` reworked |
| 2026-12-23 | Round 10 contract sweep | docs-indexer (Haiku) | 211K | 21 calls; index lines only, its source markers not taken |
| 2026-12-23 | Round 10 gate invariant audit: no blocker, two marking findings, three minor (applied on `wip/10-close`) | invariant-auditor (Opus) | 191K | 24 calls; its invariant-tier run: 734 passed, 3 skipped, 4 expected failures |
