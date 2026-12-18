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
| 2026-12-18 | M5-G1 gear and angle switch (stopped at checkpoint), `wip/08-g1` e9ae0c4 | module-writer (Opus) | 336K | 117 calls |
| 2026-12-18 | Review of M5-C1, `review-m5-c1.md` | general-purpose (Fable) | 183K | 18 calls |
| 2026-12-18 | Audit of M5-C1 | invariant-auditor (Sonnet) | 36K | 6 calls |
| 2026-12-18 | Briefs `m5-g1b.md`, `m5-c1b.md`, ruling 9 | inline | ~25K | ~10 calls |
| 2026-12-18 | M5-G1b gear and switch oracles, `wip/08-g1` 3689d2f | module-writer (Opus) | 256K | 77 calls |
| 2026-12-18 | G1 review brief `review-m5-g1.md` | inline | ~10K | ~5 calls |
| 2026-12-18 | Audit of M5-G1 and G1b | invariant-auditor (Sonnet) | 36K | 4 calls |
| 2026-12-18 | M5-C1b review fixes and ruling 9, `wip/08-c1` c26d2e0 | module-writer (Opus) | 260K | 76 calls |
| 2026-12-18 | PR #9 merge, main into round 8, re-review brief `rereview-m5-c1b.md` | inline | ~15K | ~8 calls |
| 2026-12-18 | Review of M5-G1 and G1b, `review-m5-g1.md` | general-purpose (Fable) | 181K | 33 calls |
| 2026-12-18 | Re-review of M5-C1b, `rereview-m5-c1b.md` | general-purpose (Fable) | 133K | 22 calls |
| 2026-12-18 | Brief `m5-e17.md`, rulings 10 and 11, fix rounds sent | inline | ~30K | ~12 calls |
| 2026-12-18 | M5-G1 fix round on resume, `wip/08-g1` 80c92c1 | module-writer (Opus) | 51K | 34 calls |
| 2026-12-18 | Re-review of M5-G1 fix round, `rereview-m5-g1.md` | general-purpose (Fable) | 137K | 11 calls |
| 2026-12-18 | M5-C1b fix round on resume (rulings 10, 11), `wip/08-c1` a5403c2 | module-writer (Opus) | 38K | 17 calls |
| 2026-12-18 | Landing 1 (G1) local checks and push, brief `m5-a1.md` | inline | ~30K | ~15 calls |
| 2026-12-18 | Re-review follow-ups of M5-C1b (resumed twice) | general-purpose (Fable) | 24K | 5 calls |
| 2026-12-18 | M5-C1b last tests on resume, `wip/08-c1` 1c7bd73 | module-writer (Opus) | 6K | 4 calls |
| 2026-12-18 | Landing 2 (C1) merge, conflict, checks | inline | ~20K | ~10 calls |
| 2026-12-18 | M5-K5 firmware and emulated carry, `wip/08-k5` 87568e7 | firmware-builder (Opus) | 259K | 99 calls |
| 2026-12-18 | Review of M5-K5, `review-m5-k5.md` | general-purpose (Fable) | 178K | 32 calls |
| 2026-12-18 | Audit of M5-K5 | invariant-auditor (Sonnet) | 40K | 6 calls |
| 2026-12-18 | Brief `m5-k5b.md`, E17 dispatch | inline | ~15K | ~6 calls |
| 2026-12-18 | M5-A1 the arm's design and firmware, `wip/08-a1` eca656c | firmware-builder (Opus) | 374K | 99 calls |
| 2026-12-18 | Review of M5-A1, `review-m5-a1.md` | general-purpose (Fable) | 226K | 35 calls |
| 2026-12-18 | Audit of M5-A1 | invariant-auditor (Sonnet) | 32K | 5 calls |
| 2026-12-18 | Landing 2 Windows fixture fix, brief `m5-a1b.md`, ruling 12 | inline | ~25K | ~12 calls |
| 2026-12-18 | M5-K5b review fixes, `wip/08-k5` 416e32e | firmware-builder (Opus) | 173K | 52 calls |
| 2026-12-18 | Re-review of M5-K5b, `rereview-m5-k5b.md` | general-purpose (Fable) | 119K | 13 calls |
| 2026-12-18 | Landing 3 (K5) merge, three conflicts | inline | ~20K | ~8 calls |
| 2026-12-18 | M5-A1b arm review fixes, `wip/08-a1` 0085797 | firmware-builder (Opus) | 250K | 47 calls |
| 2026-12-18 | Re-review of M5-A1b, `rereview-m5-a1b.md` | general-purpose (Fable) | 157K | 20 calls |
| 2026-12-18 | Landing 4 staged, briefs `m5-a2.md`, rulings 13, A2 dispatch | inline | ~30K | ~12 calls |
| 2026-12-18 | M5-A1b last round on resume (ruling 13, FW-070), `wip/08-a1` cde9787 | firmware-builder (Opus) | 46K | 16 calls |
| 2026-12-18 | Re-check of A1b's last round (resumed) | general-purpose (Fable) | 26K | 7 calls |
| 2026-12-18 | Landings 1 and 2 merged, landing 4 built and pushed | inline | ~20K | ~10 calls |
| 2026-12-18 | M5-A2 the arm's cases, references, baseline, ACC-044, `wip/08-a2` d5b5d2d, b9e66c3 | module-writer (Opus) | 334K | 113 calls |
| 2026-12-18 | Brief `m5-d1.md`, A2 review brief | inline | ~15K | ~6 calls |
| 2026-12-18 | M5-D1 ADR 0020, Decisions log rows 56 and 57, `wip/08-d1` 86a1dc3 | general-purpose (Opus) | 175K | 36 calls |
| 2026-12-18 | Audit of M5-A2 | invariant-auditor (Sonnet) | 37K | 4 calls |
| 2026-12-18 | Brief `m5-k5c.md` | inline | ~12K | ~5 calls |
| 2026-12-18 | Review of M5-A2, `review-m5-a2.md` | general-purpose (Fable) | 200K | 38 calls |
| 2026-12-18 | Brief `m5-a2b.md`, ruling 14, F4 to K5c | inline | ~15K | ~5 calls |
| 2026-12-18 | M5-E17 engine carry (U37, INV-022, m_eff), `wip/08-e17` 50275d6 | module-writer (Opus) | 319K | 113 calls |
| 2026-12-18 | M5-K5c the arm emulated, the lows, `wip/08-k5c` a5af80c | firmware-builder (Opus) | 254K | 83 calls |
| 2026-12-18 | Brief `m5-e17c.md`, landing 3 merge, K5c review brief | inline | ~20K | ~8 calls |
| 2026-12-18 | M5-A2b arm suite fixes (ruling 14), `wip/08-a2` f5af905 | module-writer (Opus) | 220K | 65 calls |
| 2026-12-18 | Audit of M5-K5c | invariant-auditor (Sonnet) | 41K | 7 calls |
| 2026-12-18 | Re-review of M5-A2b, `rereview-m5-a2b.md` | general-purpose (Fable) | 154K | 17 calls |
| 2026-12-18 | Review of M5-K5c, `review-m5-k5c.md` | general-purpose (Fable) | 169K | 26 calls |
| 2026-12-18 | Brief `m5-e17b.md`, landing 4 merge, landing 5 build and text fixes | inline | ~35K | ~15 calls |
| 2026-12-18 | M5-E17c E17's verification, `wip/08-e17` 3cf0546 (sanitizer pending in its driver) | module-writer (Opus) | 178K | 67 calls |
| 2026-12-18 | Audit of M5-E17 and E17c | invariant-auditor (Sonnet) | 38K | 6 calls |
| 2026-12-18 | M5-K5c fix round on resume, `wip/08-k5c` 071923a | firmware-builder (Opus) | 27K | 17 calls |
| 2026-12-18 | Re-check of K5c's fix round (resumed) | general-purpose (Fable) | 14K | 3 calls |
| 2026-12-18 | M5-E17c follow-up (clang-tidy fixes, ec41f18) | module-writer (Opus) | 8K | 8 calls |
| 2026-12-18 | Landing 6 (K5c) merge and conflict, E17 review brief, E17 push for the Windows digest | inline | ~25K | ~12 calls |
| 2026-12-18 | Review of M5-E17 and E17c, `review-m5-e17.md` | general-purpose (Fable) | 201K | 35 calls |
| 2026-12-18 | Brief `m5-e17d.md`, ruling 15, the Windows digests read | inline | ~15K | ~5 calls |
| 2026-12-18 | M5-E17d E17 review fixes, `wip/08-e17` 09ed769 | module-writer (Opus) | 218K | 68 calls |
| 2026-12-18 | Landing 7 (E17) build and push, re-review brief | inline | ~15K | ~6 calls |
| 2026-12-18 | Re-review of M5-E17d, `rereview-m5-e17d.md` | general-purpose (Fable) | 118K | 15 calls |
| 2026-12-18 | M5-E17b static start, reader, reference gaps, `wip/08-e17b` f8f3935, 4afcab0 | module-writer (Opus) | 348K | 103 calls |
| 2026-12-18 | Gate briefs, landing 5 merge, E17b review brief | inline | ~25K | ~8 calls |
| 2026-12-18 | Audit of M5-E17b | invariant-auditor (Sonnet) | 37K | 8 calls |
| 2026-12-18 | M5-E17c's sanitizer chain read (780 of 780, reference 17 of 17) | module-writer (Opus) | 2K | 2 calls |
| 2026-12-18 | Review of M5-E17b, `review-m5-e17b.md` | general-purpose (Fable) | 211K | 45 calls |
| 2026-12-18 | Landing 7 Windows digest diagnosis, three bisect branches | inline | ~20K | ~10 calls |
| 2026-12-18 | M5-E17b fix round on resume (text, CI prints), `wip/08-e17b` 816d072 | module-writer (Opus) | 13K | 7 calls |
| 2026-12-18 | M5-E17d ruling 16 change on resume, `wip/08-e17` 2c049ba | module-writer (Opus) | 16K | 11 calls |
| 2026-12-18 | Windows digest re-run and diagnosis, landing 8 build and push | inline | ~25K | ~12 calls |
| 2026-12-18 | Landing 8 failures diagnosed (OpenBLAS kernels), ruling 17, the unit test converted | inline | ~35K | ~15 calls |
| 2026-12-18 | Gate reference tier, `gate-reference-validator.md` | reference-validator (Sonnet) | 60K | 17 calls |
| 2026-12-18 | Gate invariant audit, `gate-invariant-audit.md` | invariant-auditor (Opus) | 87K | 22 calls |
| 2026-12-18 | Landing 8 merge, gate briefs filled, worktrees removed | inline | ~15K | ~8 calls |
| 2026-12-18 | Gate review (Fable), `review-round8-gate.md` | general-purpose (Fable) | 145K | 24 calls |
| 2026-12-18 | Round close: ADR 0017 amendment, milestones, root CLAUDE.md, ACC-044 stub, README and acc.md fixes | inline | ~45K | ~25 calls |
