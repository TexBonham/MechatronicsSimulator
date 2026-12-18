# Review brief: M5-E17b (the static start's scale, the joint reader's first sample, the reference gaps)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Subject: `wip/08-e17b` at 4afcab0, cut from
the round branch at ac3be37 (landings 1 to 4); commits f8f3935, 4afcab0. Diff: `git -C
/home/user/MechatronicsSimulator-08-e17b diff ac3be37 4afcab0`. Brief of record: `docs/briefs/round-08/m5-e17b.md`. The
writer's report is condensed in your prompt. E17 (on `wip/08-e17`, landing 7) touched some of the same test files and
`eng.md`; review E17b alone and list the overlaps the landing must merge.

Use the worktree `/home/user/MechatronicsSimulator-08-e17b` read-only (builds in `build/debug`; no edits, no commits,
no `uv sync`). Probes in `/home/user/scratch-08-e17b-review/`. `MECHSIM_JOBS=2`, `-n 2`. Call cap 45.

## Check, in this order

1. **The static start (ENG-054).** The per-kind gravity scale (W = |g| sum m for translation, M = |g| sum m |c_k - p_b|
   for rotation over the kind's subtree), "nothing acts" when the applied force is at most 1e4 eps (2.2e-12) of it, the
   scale floored at 1e-4 of it: derived in `static_start.hpp`? Can a real, small load now be mistaken for none (a
   1e-9 N m torque on the writer's rod is solved, 1e-12 is not: is 2.2e-12 of the gravity scale safe for a light
   mechanism on a heavy one)? A model without gravity keeps the exact-zero test: is that stated? The static-start
   references and the gantry's static cases (G2 to G5, G7 to G10, G13) unchanged (the writer's digests).
2. **The reader (SIG-030, BLD-035).** The first sample takes the 2 pi multiple nearest the published q0 + phi; a
   half-turn placement reads joint_positions + phi on every sample; the C++ reader and the Python slow path identical
   (show a case on both paths); G1's two strict xfails converted and the cases at -4.0 and -3.5 rad; the wiring's
   refusals lifted (`core_wiring.py`), replaced by reading tests. Is "published q0" available before the first sample on
   every path (the native run, the slow path, the emulated runtime's pin map)? Any recording that moves (the arm's,
   whose joints start inside (-pi, pi] with no twist; the gantry's prismatic sensors)?
3. **The reference gaps.** The U-row table (U21 to U37: each test asserts its row's bound and prints the measured value;
   U37 not on this branch). PHY-039 (1) and (3)'s prints. The writer notes the prints reach CI's log only with `-V`
   (ctest) or `-rP` (pytest): say what workflow change would make the gate's reference validator able to read them
   (the `cpp` workflow's reference step, the `python` reference run), its log cost, and whether INV-020's exact strings
   must change with it.
4. **Spec and tests (R-18).** ENG-054, SIG-030's operation-order row, BLD-035; traceability; the contract `CLAUDE.md`
   files (`core/engine`, `core/signals`, `mechsim/testing`). clang-tidy clean (run it on the changed `.cpp` files from
   `build/debug`'s compile commands).
5. **Overlaps with E17** (`wip/08-e17` at 09ed769): `test_generalized_alpha_elements.cpp` (B5, oracle 8),
   `tests/unit/test_native_tier.py`, `docs/spec/eng.md`, others: what the landing must merge by hand.

Run, in the worktree, once each: `ctest --test-dir build/debug -R "static start|reader|coordinate|encoder|limit switch"`
(find the names); `uv run --no-sync pytest tests/reference/test_gear_pair.py tests/unit/test_native_tier.py -n 2 -q`.

## Verdict

Accept, accept with fixes (each with file:line and why), or reject. Findings by severity, each with its evidence.
Write the review to `/home/user/scratch-08-e17b-review/review.md` and return it as your final message.
