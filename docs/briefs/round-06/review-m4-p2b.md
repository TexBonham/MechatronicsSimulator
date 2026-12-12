# Review: M4-P2b (the default tier's step cost; recordings byte-identical)

Reviewer: Fable (general-purpose), read-only. Review from the brief's contract and the diff, never the writer's
summary. Commit dc3e995 on `wip/06-p2b` in `/home/user/MechatronicsSimulator-06-p2b` (`git show --stat HEAD`;
base 4e5553a, air drag's first commit). The brief: `docs/briefs/round-06/m4-p2b.md`. The writer's scratch, with
the parent's library, its driver and the before and after state streams and archives, is
`/home/user/scratch-06-p2b/` (read-only for you). Call cap 30. Change nothing; your scratch under
`/home/user/scratch-06-p2b-review/`. Builds exist in the worktree (`debug`; `release` may have been deleted); do
not start a full build.

The contract: every recording byte-identical; every change a reuse of something already computed with the same
arithmetic in the same order. A cache is a correctness risk exactly where it can return a stale value. Check,
with file:line and severity (blocker, major, minor):
1. The kinematics memo (kinematics, constraint rows and H kept for the 16 most recent states, across steps, keyed
   by bitwise state equality, the tier's `same_state` idiom; cleared by `set_body_mass`, `disable_constraint` and
   a constraint's `release_load`). List every input those quantities depend on besides (q, v) and check each one
   either is part of the key or clears the memo when it changes: every ModelChange kind (ENG-031 to ENG-034:
   spring offsets, stiffness changes, constraint removal, load release, payload mass, payload attach and
   release, weld gains (I6), rope snap), drive rests and joint limits if any feed the rows, the contact model, the
   static start's hold, member node positions, carried-load state (ENG-052: the lagged pair), drag data. Is the
   key the whole state (q, v and anything else the functions read: time? substep index?) and is a 16-entry cache
   with bitwise keys deterministic (eviction order fixed; no pointer or hash-order dependence)? Does the memo
   survive into the generalized-alpha tier's calls (`generalized_alpha.cpp` reads kinematics at q_p, q_n): is the
   tier's behaviour unchanged (the writer: its 24 tests pass)?
2. The scheme-decay LLT kept while H at the end state is unchanged (how compared: bitwise on the whole matrix?),
   with a new test that a mid-run mass change refreshes it.
3. The integrator: skipping the positive-definiteness LLT on an unchanged H ("same outcome": an unchanged H
   cannot change the check's verdict: true; but is the error path, a non-positive-definite H, still reached on
   the first step and after any change?); reusing the LU of an unchanged system matrix (bitwise compare of the
   matrix; the factorisation object's lifetime and what invalidates it); the new hook `solve_constraints_factored`
   (default behaviour for providers that do not override it: identical to `solve_constraints`?).
4. The byte-identity evidence: four state streams over 5000 steps equal under `cmp` (members with a carried joint,
   a drive and mid-run stiffness and mass changes; a four-bar; ropes with an efficiency-0.8 belt whose re-solve
   fires on 4928 steps; a box tumbling on a box with friction) and G3, G16, P1 archives equal data set by data set.
   Reproduce one: pick the fixture with the most ModelChanges and compare the two streams yourself with the
   writer's driver binaries, if they run; and choose one case the writer's fixtures do not cover where a stale
   cache would bite (a contact appearing mid-run; a payload released and re-attached; a static start's held step
   followed by the solve; a substepped run), and either build a small probe against both libraries or point to
   the existing repository test that covers it with a bit comparison.
5. The labels: three tests newly labelled `long` (one native, two integrity). TST-049 and
   `tests/invariant/test_ci_long_label.py` (brief M1, not in this branch's base) pin which CMake lists carry the
   label: read that test in `/home/user/MechatronicsSimulator-06-m1/tests/invariant/test_ci_long_label.py` and say
   whether the new labels in `core/physics/native/CMakeLists.txt` and `core/integrity/CMakeLists.txt` will pass it
   or need its list extended at the merge.
6. The failing fast-tier test the writer reports, `native adapter: calls before load throw and outputs are
   empty` (22 supported elements against 21), comes from the air drag commit, not this one: confirm, and confirm
   nothing else in the fast tier fails on this commit that passes on its parent.
7. The gains left on the table: the adapter's `ExtendedProvider` does not forward `solve_constraints_factored`, so
   G3 still factors twice per pass (about 5.5 percent of its step): a five-line edit in
   `core/physics/native/src/native_adapter.cpp`: is it safe under the same contract (the adapter's provider wraps
   the engine's: does forwarding change any arithmetic)? The bit-changing ones (a low-rank LU update for the
   efficiency re-solve, LDLT for the definiteness check, merged kinematics passes): estimated gains plausible?
8. The measurements (G3's step instructions 4.69 M to 3.32 M, -29 percent; `kernel.run` 13.2 to 9.8 s; G16 27.5 to
   24.0 s): plausible for the reuses made; the "Step cost" note in `docs/spec/eng.md`: measurements only, no
   requirement.

Report: verdict (accept, accept with fixes, reject), findings in the order above with what a fix must do. Under
400 words.
