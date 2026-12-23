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
