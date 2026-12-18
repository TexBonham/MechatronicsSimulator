# Session Cost Log

One row per main task and one row per agent run. Agent tokens come from the task notification. Inline estimates are
from file reads. Archived rounds move to `docs/cost-log-archive.md` at round close. Reference per-run sizes by agent
type live in the root `CLAUDE.md` dispatch table once measured.

| Date | Task | Mode | Tokens (est.) | Notes |
|------|------|------|:-------------:|-------|
| 2026-12-18 | Round 7 close merged (30bddfa), PR #9, round 8 cut, briefs `m5-a0.md`, `m5-c1.md`, `m5-k5.md` | inline | ~70K | ~40 calls |
| 2026-12-18 | M5-A0 arm study, `report-a0.md` | general-purpose (Opus) | 223K | 56 calls |
| 2026-12-18 | M5-C1 STEP import, `wip/08-c1` 1ec7555, 0bac1c6 | module-writer (Opus) | 312K | 110 calls |
| 2026-12-18 | G1 brief `m5-g1.md`, PR #9 merge wait, C1 review brief `review-m5-c1.md` | inline | ~35K | ~20 calls |
