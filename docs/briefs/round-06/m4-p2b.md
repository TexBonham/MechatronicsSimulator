# M4-P2b: the default tier's step cost (no requirement IDs; recordings byte-identical)

Agent: module-writer (Opus). Worktree `../MechatronicsSimulator-06-p2b` on branch `wip/06-p2b`, cut from the head
that holds brief E13 (air drag edits the provider's `evaluate`). Read first: root `CLAUDE.md` (tables),
`core/engine/CLAUDE.md` (Step order, MultibodyProvider, the section index), `docs/briefs/round-06/report-p1.md`
(the profile: sections 2 and 5 are this brief's starting point; its line numbers are from an older head),
`core/engine/src/semi_implicit_euler.cpp`, the step, `solve_constraints`, `record_outputs`,
`record_members_and_ropes`, `record_scheme_decay` and the efficiency re-solve (ENG-056) in
`core/engine/src/multibody_provider.cpp`, `core/engine/CMakeLists.txt` (the `long` label, TST-049). Call cap 130;
at the cap stop and report. Commit once ("M4-P2b: default tier step cost"), no trailer, no push.

You own: the default tier's step path in `core/engine/src/` (`semi_implicit_euler.cpp`, the provider's step,
constraint solve and recording functions), `core/engine/CMakeLists.txt`, `core/physics/native/CMakeLists.txt` and
`core/integrity/CMakeLists.txt` (labels only), `core/engine/CLAUDE.md`, a short "Step cost" note in
`docs/spec/eng.md` (measurements, no requirement). Not yours: the generalized-alpha tier
(`generalized_alpha.cpp`, the tier's sections at the end of the provider: another brief is parked on them), the
static start, any result.

## The contract

Every recording is byte-identical before and after: the state the engine steps through, every published output,
every archive. So every change here is a reuse of something already computed with the same arithmetic in the
same order (a cached factorisation of an unchanged matrix, a kinematics pass not repeated at the same state), or
the removal of a computation whose result is not used. A different factorisation type, a different summation
order, a merged loop that changes the order of floating-point operations, or a "mathematically equal" rewrite
changes bits and is out of scope. Where a reuse is correct but changes bits, do not do it: list it in the report
with its estimated gain for the owner.

Prove it: (1) a state-stream comparison of the old and new engine over the first 5000 steps of four fixtures
(one with members and carried joints, one with a loop closure, one with ropes and a transmission with efficiency
below one so the re-solve fires, one with contact and friction), done once by building the parent commit's
engine library beside yours and running both from a small driver in your scratch folder (report the method and
that every state compared equal); (2) through the adapter: G3, G16 and P1 archives from the parent and from your
commit compared data set by data set (all numeric data sets byte-equal; the identity attributes that differ
listed); (3) in the repository, the existing bit-identity and determinism tests stay green.

## Where the time goes (profile P1, release build, G3: 2.94 M instructions per step; re-measure first: several
briefs have changed the step since: the efficiency re-solve, the contact manifold and friction, the Free-joint
transport)

1. The system matrix is factorised more than once per step with the same contents (in the integrator and again
   in the constraint solve; the Free-joint brief removed a third): factor once per pass, hand the factorisation
   to `solve_constraints`.
2. `record_scheme_decay` builds an LLT every step: cache it until the model or the matrix it factors changes
   (state the invalidation rule and test it: a mid-run model change must refresh it).
3. `record_outputs` recomputes kinematics and all rows at the state the step already evaluated: reuse.
4. `kinematics` and `mass_matrix` are each computed several times per step at the same state (24.5 and 21.2
   percent of the step, all callers): compute once per state per step, keyed by a state the code can prove
   unchanged (not by comparing vectors each call unless that is the existing idiom: say how).
5. An LLT of the mass matrix is built only as a positive-definiteness check: keep the check's outcome and error
   (invariant 7) at a lower cost if one exists with identical behaviour, else leave it and say so.
6. The efficiency re-solve (ENG-056) fires on 51.7 percent of G3's steps (any loaded shaft above the slip
   threshold whose rate changes by more than 1e-9) and costs a second solve: reuse the first pass's
   factorisation where the matrix is unchanged between the passes; where the re-solve changes the matrix, say
   what changes and whether a low-rank update is available without changing bits (it is not, by the contract:
   report it).
7. `solve_constraints`: one LU solve per constraint block and per scalar row and one complete orthogonal
   decomposition per block per step: reuse within a step where the inputs are identical.

Measure before and after, release build, on this machine (state the load at the time; repeat three times and
give the median): wall time per step and instructions per step if `valgrind --tool=callgrind` is available on
G3 shortened to 2000 steps; G3 and G16 end to end; the engine's share of a G3 run. Target: the step at least 25
percent cheaper on G3 with identical bytes; say what you reached and what blocked more.

## Labels (TST-049: tests labelled `long` are left out of the Windows debug test step only)

Three slow tests are still unlabelled for Windows debug (the profile's list: 284, 98 and 97 s there): the
`physics_native` test "a drive vanishing on a carried carriage at ten substeps adds no energy" and the two
`integrity_tests` native runs (find them: the two that run the native adapter end to end). Label them `long` in
their CMake lists as the engine's are, update the comment at `core/engine/CMakeLists.txt:105` (it says no TST row
states the rule: TST-049 does now), and keep `tests/invariant/test_ci_long_label.py` green (read it: it pins
which lists carry the label).

## Commands

`MECHSIM_JOBS=4 tools/locked_build.sh core release` for the measurements (a second build tree: the disk is
limited: delete your own `build/release` when done if it is over 2 GB); `MECHSIM_JOBS=4 tools/locked_build.sh
core debug -LE 'reference|long'` once at the end (the fast C++ tier, all of it: this brief touches the hot path
of everything; about 5 minutes of tests after the build); `tools/locked_build.sh sync` and `uv run pytest
tests/invariant -q -n 4 -m "not long_run"`; the adapter comparison runs. No full suite (W-09).

## Report

The agent file's template, under 250 words, plus: the before and after table (per step, G3, G16), the
byte-identity evidence, each reuse made with its gain, and the list of gains left on the table because they
would change bits.
