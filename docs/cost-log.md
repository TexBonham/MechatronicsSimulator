# Session Cost Log

One row per main task and one row per agent run. Agent tokens come from the task notification. Inline estimates are
from file reads. Archived rounds move to `docs/cost-log-archive.md` at round close. Reference per-run sizes by agent
type live in the root `CLAUDE.md` dispatch table once measured.

| Date | Task | Mode | Tokens (est.) | Notes |
|------|------|------|:-------------:|-------|
| 2026-12-19 | PR #10 merged, round 9 plan draft `docs/briefs/round-09/plan.md`, rulings list | inline | ~25K | ~10 calls |
| 2026-12-22 | Round 9 start: owner's answer recorded, round cut, wave 1 briefs (`m6-d1.md`, `m6-h1.md`, `m6-s1.md`) | inline | ~70K | ~30 calls |
| 2026-12-22 | M6-S1 writer (9fdb791 on `wip/09-s1`) | module-writer | 247K | 110 calls (cap 80) |
| 2026-12-22 | M6-S1 invariant audit (no finding) | invariant-auditor (Sonnet) | 46K | 9 calls |
| 2026-12-22 | M6-S1 stage review `review-m6-s1.md` | general-purpose (Fable) | 181K | 26 calls |
| 2026-12-22 | M6-H1 writer (b962a13 on `wip/09-h1`) | firmware-builder (Opus) | 203K | 66 calls |
| 2026-12-22 | M6-S1 fix round (79b17e6), on resume | module-writer | 22K | 14 calls |
| 2026-12-22 | M6-H1 invariant audit (one minor: a stale contract row) | invariant-auditor (Sonnet) | 40K | 6 calls |
| 2026-12-22 | M6-H1 stage review `review-m6-h1.md` | general-purpose (Fable) | 192K | 29 calls |
| 2026-12-22 | M6-H1 fix round (86a1035), on resume | firmware-builder (Opus) | 53K | 7 calls |
| 2026-12-22 | M6-H1 narrow re-check (accept), on resume | general-purpose (Fable) | 24K | 6 calls |
| 2026-12-22 | Reviews, landings 1 and 2, ADR 0020 amendment, wave 2 briefs (`m6-f1.md`, `m6-r1.md`) | inline | ~90K | ~25 calls |
| 2026-12-22 | M6-D1 writer (8e03404, 6963873 on `wip/09-d1`) | module-writer | 285K | 88 calls |
| 2026-12-22 | M6-D1 invariant audit (one minor: the root suite row) | invariant-auditor (Sonnet) | 47K | 8 calls |
| 2026-12-22 | M6-D1 stage review `review-m6-d1.md` | general-purpose (Fable) | 186K | 36 calls |
| 2026-12-22 | M6-R1 (eb42400 on `wip/09-r1`, `report-r1.md`) | general-purpose (Sonnet) | 114K | 27 calls |
| 2026-12-22 | M6-D1 fix round (c24bf7a), on resume | module-writer | 60K | 34 calls |
| 2026-12-22 | M6-D1 narrow re-check (accept), on resume | general-purpose (Fable) | 23K | 6 calls |
| 2026-12-22 | M6-F1 writer (054b52f, d1d6967 on `wip/09-f1`) | firmware-builder (Opus) | 307K | 59 calls |
| 2026-12-22 | M6-F1 invariant audit (no finding) | invariant-auditor (Sonnet) | 35K | 7 calls |
| 2026-12-22 | M6-F1 stage review `review-m6-f1.md` | general-purpose (Fable) | 176K | 28 calls |
| 2026-12-22 | M6-F1 probe (`home` at 10 ms, G2 to G4), on resume | firmware-builder (Opus) | 22K | 7 calls |
| 2026-12-22 | M6-F1 fix round (dacae12), on resume | firmware-builder (Opus) | not known (the agent's counter reset, 329K to 169K) | 21 calls |
| 2026-12-22 | Gate reference validator, round 9 | reference-validator (Sonnet) | 86K | 16 calls |
| 2026-12-22 | Gate invariant audit, round 9 (whole round) | invariant-auditor (Opus) | 199K | 20 calls |
| 2026-12-22 | M6-D2 writer (3df48e7, 612f808, ae451ec on `wip/09-d2`) | module-writer (Opus) | 177K | 54 calls |
| 2026-12-22 | M6-D2 stage review: accept with fixes | general-purpose (Fable) | 179K | 25 calls |
| 2026-12-22 | M6-D2 fix round on resume (baed720) | module-writer (Opus) | 55K | 10 calls |
| 2026-12-22 | Milestone 6 gate review: pass with owner confirmations (`/home/user/scratch-09-gate/gate-review.md`) | general-purpose (Fable) | 185K | 35 calls |
