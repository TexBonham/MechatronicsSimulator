# M9-E2, fix round

On `wip/12-e2` from 876df18. From the invariant audit (items 1 to 3) and the stage review (`/home/user/coord-tools/review-m9-e2.md`, the rest).

1. **ENG-030, "Member end-load convention"** (`eng.md:508`) still says "from the step's start state, but for a rope's force": the forces of ropes, contacts, welds and the air are the ones the step applied (audit 1).
2. **The tolerance cells** of ENG-013, 020, 035 and 053 give 1e-9 and its scale without a reason (audit 3): say what the bound is for (the round-off of the balance's sum at the largest term, with its count of terms, or a margin named as such).
3. **INV-022 and the brief's digests** (audit 4): the brief expected G1's digest to move and it did not, since G1 carries nothing: the commit's message or `core/engine/CLAUDE.md` says so.
4. **The three red tests** (review 1; they are yours for this round; the reviewer derived each value before running). `test_integrity_tier2.cpp:500`: 403, and the comment at 482 to 488 with its reference to `core/engine/CLAUDE.md` (audit 2). `test_integrity_break_run.py:196-235`: rows 120, 121 and 122 ms, the release listed at 0.122 s, F_0 and F_1 to the same 1e-9, the docstring of
   `first_loaded_force`. `test_rated_load.py:258-276`: not `> 10.0`, which is read from the result: `pulls[22]` against W = mu (v / h + g (1 + m / M)) c / (1 + c), 14.5935 kg with mu = 1.8608 kg and v = 0.051666 m/s, at the row's own `INT_039`, the derivation in the comment; `min(pulls[22:24]) > 5.0`, two samples over the capacity and why two; the settling mask and
   `flags == ()` stay. Derive c yourself; if you come to another formula, stop at that item and say so.
5. **A landing on a travel limit** (review 2): ENG-013 or "What is recorded when" says that a joint is stopped in two steps, that their limit forces are the stop's impulse over the step, so that together they grow as 1 / h and one alone depends on where the bound falls in the step, and names the readers: impact, tier 1 strength peaks, a fastening and a load cell on a joint's
   reaction. No check is changed: whether one should filter it goes to the owner.
6. **ENG-020** (review 3): a point with lambda 0 records a zero force, not nothing.
7. **Drag in one place** (review 4, `multibody_provider.cpp:3086`, `:3122`): the step's terms are built from `DragForce`, bit for bit the same motion.
8. **The bit-for-bit test** (review 5, `test_applied_reaction.cpp:931`) compares two models on one build: its text says that; "as before" rests on the stored digests of G1 and P1.

Run: the three files of item 4; the C++ tests of `core/engine` and `core/integrity` in `debug-sanitize` through `tools/locked_build.sh`; the extension sync and `test_default_tier_digest.py`; `tests/reference` without `long_run`; the `long_run` tests `g7 or g9 or acc_013 or acc_029`; the invariant tier's fast part. No conditional expressions.

Report per item: done or not, the values against their derivation; commands and counts, and what you did not run; commit and whether pushed.
