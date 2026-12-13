# Session Cost Log

One row per main task and one row per agent run. Agent tokens come from the task notification. Inline estimates are
from file reads. Archived rounds move to `docs/cost-log-archive.md` at round close. Reference per-run sizes by agent
type live in the root `CLAUDE.md` dispatch table once measured.

| Date | Task | Mode | Tokens (est.) | Notes |
|------|------|------|:-------------:|-------|
| 2026-12-12 | Owner answers recorded, round 7 cut, wave 1 briefs `round-07/m4-e12b-fix4.md`, `m4-k1.md`, `m4-r1.md` | inline | ~90K | ADRs, queue, milestones |
| 2026-12-12 | K1 serial bus vocabulary (`m4-k1.md`, b572fb8) | schema-author | 309K | 74 calls |
| 2026-12-12 | K2 brief (`round-07/m4-k2.md`) | inline | ~25K | bus oracles checked by script |
| 2026-12-12 | R1 STM32 H7 chip and target build (`m4-r1.md`, eab5631, ddd3001) | firmware-builder (Opus) | 317K | 88 calls |
| 2026-12-12 | R1 review brief (`round-07/review-m4-r1.md`) | inline | ~10K | |
| 2026-12-12 | R1 stage review (`review-m4-r1.md`): accept with fixes | Fable review | 180K | 25 calls |
| 2026-12-12 | R1 invariant audit: no finding | invariant-auditor (Sonnet) | 38K | 5 calls |
| 2026-12-12 | R1 fix round on resume (7f1c8c9) | firmware-builder (Opus) | 358K | 13 calls; resumed on an 88-call transcript |
| 2026-12-12 | R1 re-review on resume: accept | Fable review | 203K | 4 calls; resumed |
| 2026-12-12 | E12b fix round 4 (`m4-e12b-fix4.md`; 238a815 merge, d37299c) | module-writer | 287K | 85 calls |
| 2026-12-12 | E12b fix 3 and 4 review brief (`round-07/review-m4-e12b-fix34.md`) | inline | ~8K | fresh reviewer per the resume lesson |
| 2026-12-12 | E12b fix 3 and 4 review: accept with fixes (two majors in fix 3) | Fable review | 238K | 30 calls |
| 2026-12-12 | E12b series invariant audit: three minors | invariant-auditor (Sonnet) | 72K | 16 calls |
| 2026-12-12 | E12b fix 5 brief (`round-07/m4-e12b-fix5.md`) | inline | ~10K | fresh writer per the resume lesson |
| 2026-12-12 | K2 buses, board interface 3.0, native shim (`m4-k2.md`; 05a7c2c, c19ae4f) | module-writer | 381K | 120 calls; cap reached, handoff to K2b |
| 2026-12-12 | K2b brief (`round-07/m4-k2b.md`) | inline | ~10K | fresh writer |
| 2026-12-12 | E12b fix round 5 (`m4-e12b-fix5.md`, b5613bd) | module-writer (fresh) | 217K | 56 calls |
| 2026-12-12 | Landing 1 (round 7): R1's stub file lint fix on the integration head | inline | ~5K | |
| 2026-12-12 | E12b fix 5 re-review, fresh and narrow: accept | Fable review | 107K | 15 calls (a resumed re-review cost 203K for 4) |
| 2026-12-12 | Landing 2 (round 7) built on landing 1: E12b merged, local lint set clean | inline | ~5K | |
| 2026-12-12 | E12b2 brief (`round-07/m4-e12b2.md`) | inline | ~20K | ADR 0017 rows read |
| 2026-12-12 | R1b brief (`round-07/m4-r1b.md`) | inline | ~10K | |
| 2026-12-12 | R1b H7 board layer on header 3.0 (`m4-r1b.md`, c49f19a) | firmware-builder (Opus) | 308K | 73 calls |
| 2026-12-12 | K2b buses wired, serial IMU, faults (`m4-k2b.md`; 63e687e, 9054473) | module-writer (fresh) | 489K | 139 calls |
| 2026-12-12 | K1/K2/K2b group review brief, K3 brief (`review-m4-k1-k2.md`, `m4-k3.md`), K3 worktree merge | inline | ~20K | |
| 2026-12-12 | K1/K2/K2b group review: accept with fixes (two majors) | Fable review | 245K | 47 calls |
| 2026-12-12 | K1/K2/K2b invariant audit: no finding | invariant-auditor (Sonnet) | 47K | 8 calls |
| 2026-12-12 | K2c brief (`round-07/m4-k2c.md`) | inline | ~10K | fresh writer |
| 2026-12-12 | K2c review fixes (`m4-k2c.md`, f921bb6) | module-writer (fresh) | 302K | 97 calls |
| 2026-12-12 | K2c re-review, fresh and narrow: accept | Fable review | 138K | 20 calls; the build lock held by E12b2's sanitizer build |
| 2026-12-12 | Landing 3 built (K group), H7 build fails without R1b; R1b review brief (`review-m4-r1b.md`) | inline | ~15K | |
| 2026-12-12 | R1b review: accept with fixes, one blocker (the preset image over its tick bound) | Fable review | 179K | 26 calls |
| 2026-12-12 | R1c brief (`round-07/m4-r1c.md`), worktree from landing 3 + R1b | inline | ~15K | |
| 2026-12-12 | R1c review fixes (`m4-r1c.md`, d758bf9) | firmware-builder (fresh, Opus) | 197K | 36 calls |
| 2026-12-12 | R1c re-review, fresh and narrow: accept | Fable review | 111K | 10 calls |
| 2026-12-12 | K3 gantry on the buses, items 1 to 4 and 6 (`m4-k3.md`, c6cd0b1) | firmware-builder (Opus) | 387K | 134 calls |
| 2026-12-12 | E12b2 Parts A and B, drag and ropes on the tier (`m4-e12b2.md`, 1df7841) | module-writer | 437K | 124 calls; cap, handoff |
| 2026-12-12 | K3 merge of landing 3; briefs K3b, E12b2b | inline | ~15K | |
| 2026-12-12 | R2 brief (`round-07/m4-r2.md`), ADR 0019 decisions read | inline | ~30K | |
| 2026-12-12 | E12b2b Parts C and D, loss and carried joints on the tier (`m4-e12b2b.md`; 4736355, c7f3789) | module-writer (fresh) | 439K | 123 calls; D3 handed off |
| 2026-12-12 | E12b2 review brief (`round-07/review-m4-e12b2.md`) | inline | ~8K | |
| 2026-12-12 | E12b2 review: accept with fixes; blocker, the oblique rope transition | Fable review | 249K | 33 calls |
| 2026-12-12 | E12b2 invariant audit: two minors | invariant-auditor (Sonnet) | 64K | 12 calls |
| 2026-12-12 | E12b2 fix brief (`round-07/m4-e12b2-fix.md`) | inline | ~12K | fresh writer |
| 2026-12-12 | R2 Renode runtime Parts A and B (`m4-r2.md`; b6832a4, 851c285) | module-writer | 384K | 130 calls; cap, handoff; ~50 min waiting on the build lock |
| 2026-12-12 | R2b brief (`round-07/m4-r2b.md`) | inline | ~10K | fresh writer |
| 2026-12-12 | K3b gantry baseline on the buses, run-twice with corruption (`m4-k3b.md`, 0e53e04) | module-writer (fresh) | 227K | 100 calls; acceptance at -n 2 after -n 4 was killed for memory |
| 2026-12-12 | K3 review brief (`round-07/review-m4-k3.md`) | inline | ~8K | |
| 2026-12-12 | K3 and K3b review: accept with fixes (two majors predating K3) | Fable review | 203K | 49 calls |
| 2026-12-12 | K3 and K3b invariant audit: one style minor | invariant-auditor (Sonnet) | 43K | 7 calls |
| 2026-12-12 | K3c brief (`round-07/m4-k3c.md`) | inline | ~10K | fresh writer |
| 2026-12-12 | E12b2 fix round (`m4-e12b2-fix.md`; 219d66f to 6b7a5fc, f334a61 traceability by the coordinator) | module-writer (fresh) | 448K | 141 calls |
| 2026-12-12 | K3c review fixes (`m4-k3c.md`; a9d6820, 2e5859e, 8a308d3) | module-writer (fresh) | 208K | 100 calls |
| 2026-12-12 | K3c re-review, fresh and narrow: accept | Fable review | 109K | 8 calls |
| 2026-12-12 | Landing 4 built (K3 group), local lint set and firmware clean | inline | ~5K | |
| 2026-12-12 | K4 brief (`round-07/m4-k4.md`): the settle-time prediction derived | inline | ~12K | |
| 2026-12-12 | E12b2 fix re-review, fresh and narrow: accept with two spec corrections | Fable review | 207K | 33 calls |
| 2026-12-12 | E12b2 re-review wording (ea67f0e: U37, U36), landing 5 built on landing 4 | inline | ~10K | |
| 2026-12-12 | R2b client patch and pin map (`m4-r2b.md`; 4a82d5e, 9fa4c82, e0bc414) | module-writer (fresh) | 383K | 148 calls; cap |
| 2026-12-12 | R2c brief, R2 review brief, R2 branch merge of landing 4 | inline | ~15K | |
| 2026-12-12 | Landing 5: Windows C4459 fix (bc0c6d8) | inline | ~5K | MSVC flags a parameter hiding a global; g++ and clang do not |
| 2026-12-12 | R2 Parts A to C review: accept with fixes (three majors folded into R2c) | Fable review | 247K | 46 calls |
| 2026-12-12 | K4 anti-sway policy (`m4-k4.md`; 747d318, 8f58383, 55cd45a) | firmware-builder (Opus) | 417K | 124 calls |
| 2026-12-12 | K4 review brief (`round-07/review-m4-k4.md`) | inline | ~8K | |
| 2026-12-12 | K4 invariant audit: one minor | invariant-auditor (Sonnet) | 59K | 10 calls |
| 2026-12-12 | R2c encoder wrap, Part D, review fixes, Part E in part (`m4-r2c.md`; 67293b6, f6f2fea, 86fcb2e) | module-writer (fresh) | 373K | 149 calls; cap |
| 2026-12-12 | R2d brief (`round-07/m4-r2d.md`) | inline | ~8K | fresh writer |
| 2026-12-12 | K4 review: accept with fixes, four majors | Fable review | 238K | 41 calls |
| 2026-12-12 | K4b brief (`round-07/m4-k4b.md`) | inline | ~10K | fresh writer |
| 2026-12-12 | E12c brief (`round-07/m4-e12c.md`) | inline | ~10K | |
| 2026-12-12 | R2d the gantry emulated, CTL-022, CTL-015 (`m4-r2d.md`; 98cedb3, 6dd3fde) | module-writer (fresh) | 390K | 212 calls; past the 150 cap |
| 2026-12-12 | R2c and R2d review brief (`round-07/review-m4-r2cd.md`) | inline | ~8K | |
| 2026-12-12 | R2c and R2d review: accept with fixes (three texts) | Fable review | 220K | 49 calls |
| 2026-12-12 | R2 series invariant audit: no finding | invariant-auditor (Sonnet) | 36K | 5 calls |
| 2026-12-12 | Landing 6 built (R2 to R2d) with the review's three fixes (8062f3c) | inline | ~15K | |
| 2026-12-12 | R3 brief (`round-07/m4-r3.md`) | inline | ~8K | |
| 2026-12-12 | K4b review fixes (`m4-k4b.md`; 9359f2c, d74d380) | firmware-builder (fresh, Opus) | 332K | 122 calls |
| 2026-12-12 | K4b re-review: accept with fixes, one new major (the policy never rests) | Fable review | 174K | 24 calls |
| 2026-12-12 | K4c brief (`round-07/m4-k4c.md`) | inline | ~8K | fresh writer |
| 2026-12-12 | R3: emulated mode in CI, client patch 0002, the R2 reviews' R3 items (78b0a5c) | module-writer (Opus) | 286K | 112 calls |
| 2026-12-12 | R3 review brief (`round-07/review-m4-r3.md`) | inline | ~6K | |
| 2026-12-12 | Landing 6 CI fix (clang job's C compiler; MSVC C4702) and landing 7 built (2dc6874) | inline | ~25K | |
| 2026-12-12 | R3 review: accept with one fix (the mode check), four low | Fable review | 168K | 39 calls |
| 2026-12-12 | E12c: the tier selectable per run, approximation lines, cases on the tier (aef95b8, cb8e4eb) | module-writer (Opus) | 428K | 182 calls |
| 2026-12-12 | E12c review brief (`round-07/review-m4-e12c.md`) | inline | ~6K | |
| 2026-12-12 | E12c invariant audit: two minor | invariant-auditor (Sonnet) | 41K | 9 calls |
| 2026-12-12 | R3b brief (`round-07/m4-r3b.md`) | inline | ~8K | fresh writer |
| 2026-12-12 | K4c: the policy at rest (the payload pitch notch), the minors, the baseline (76c4cba..ab1149f) | firmware-builder (fresh, Opus) | 293K | 85 calls |
| 2026-12-12 | K4c re-review (resumed): accept, two rulings | Fable review | 237K | 18 calls; resume of a probe-heavy transcript |
| 2026-12-12 | Landing 8 built (K4 series on landing 6; README and baseline conflicts) | inline | ~20K | |
| 2026-12-12 | K4b and K4c invariant audit: no finding | invariant-auditor (Sonnet) | 39K | 8 calls |
| 2026-12-12 | E12c review: accept with fixes (sanitizer build, four untested behaviours) | Fable review | 232K | 70 calls |
| 2026-12-12 | E12c fix brief (`round-07/m4-e12c-fix.md`) | inline | ~8K | fresh writer |
| 2026-12-12 | R3b: the R3 review's fixes (8cbac2e) | module-writer (fresh, Opus) | 224K | 56 calls |
| 2026-12-12 | R3b close-test fix (48a56c5), landing 7 rebuilt (c41e8cf) | inline | ~10K | |
| 2026-12-13 | R3b re-review (resumed): accept | Fable review | 200K | 14 calls |
| 2026-12-13 | E12c fix round (693bb49, af17096) | module-writer (fresh, Opus) | 263K | 93 calls |
| 2026-12-13 | E12c stale texts (c2703a8), landing 8 MSVC include fix (9585e52), re-review brief | inline | ~15K | |
| 2026-12-13 | E12c fix re-review: accept | Fable review | 126K | 22 calls |
| 2026-12-13 | Landing 9 built (landing 8 and E12c on the round head; two text fixes) | inline | ~10K | |
| 2026-12-13 | Landing 9 renode failure diagnosed (G3 TICK_OVER_BOUND), K4d brief (`round-07/m4-k4d.md`), disk cleanup | inline | ~25K | |
| 2026-12-13 | Milestone 5 draft plan (plan-brief, in chat) | inline | ~30K | |
| 2026-12-13 | K4d: the gantry tick within 80 % of the H7's T/10 (0488ce2) | firmware-builder (fresh, Opus) | 299K | 107 calls |
| 2026-12-13 | K4d review brief, landing 9 fast-forwarded | inline | ~6K | |
| 2026-12-13 | K4d review: accept, six low | Fable review | 137K | 20 calls |
| 2026-12-13 | Landing 9 merged (ab1a629), gate briefs filled | inline | ~5K | |
| 2026-12-13 | Gate: reference tier from CI (no miss) | reference-validator (Sonnet) | 51K | 13 calls |
| 2026-12-13 | Gate: invariant audit (one docs blocker, F1, recorded as ruling 33) | invariant-auditor (Opus) | 57K | 19 calls |
