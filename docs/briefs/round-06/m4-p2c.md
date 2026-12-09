# M4-P2c: step cost follow-up (review of dc3e995: accept; three minors and the adapter forwarding)

Agent: module-writer (Opus), fresh, in the P2b worktree `/home/user/MechatronicsSimulator-06-p2b` on `wip/06-p2b`
(tip dc3e995; a `debug` build exists). Read first: the brief `docs/briefs/round-06/m4-p2b.md` (the contract: every
recording byte-identical), the commit (`git show --stat HEAD`), `core/engine/src/multibody_provider.cpp` (the
kinematics memo and its clears near lines 2785, 2804, 3353; the provider's copy at
`include/mechsim/engine/multibody_provider.hpp:234-245`), `core/engine/src/semi_implicit_euler.cpp`,
`core/physics/native/src/native_adapter.cpp` (`ExtendedProvider`, near lines 325-328). The previous writer's
scratch with its driver against the parent library is `/home/user/scratch-06-p2b/` and the reviewer's probe
`/home/user/scratch-06-p2b-review/probe.cpp` (read-only for you; your own scratch under
`/home/user/scratch-06-p2c/`). Call cap 50. One new commit ("M4-P2c: step cost follow-up"), no trailer, no push.

1. The adapter's `ExtendedProvider` does not forward `solve_constraints_factored`, so G3 still factors the system
   matrix twice per pass (about 5.5 percent of its step). The reviewer confirmed the wrapper passes `system`
   through unmodified, so the forwarded LU is of the same matrix. Forward it. Prove bytes: G3, G16 and P1
   archives data set by data set against the archives of dc3e995 (make those first, before the edit, into your
   scratch); report the step's instructions or wall time on G3 before and after.
2. Tests that pin the memo's other two clears, like the mass test (`test_model_changes.cpp:246`):
   `disable_constraint` and a constraint's `release_load` each refresh the memo (compare against a fresh provider
   bit for bit after the change).
3. Copies of a provider share lazily filled memo entries (`multibody_provider.hpp:234-245`): correct
   single-threaded because every divergence clears, but surprising: deep-copy the memo on copy (or clear it), and
   say which and why it changes no bits.
4. The bitwise-compare helper is duplicated in two source files: one definition in an internal header both use.

Commands: `MECHSIM_JOBS=4 tools/locked_build.sh core debug -LE 'reference|long'` once at the end (the fast C++
tier; one failure is expected and not yours: `native adapter: calls before load throw and outputs are empty`
asserts 21 supported elements where air drag made it 22; the coordinator fixes it at the merge; report any other
failure), `tools/locked_build.sh sync` and the archive comparison, `python3 tools/traceability.py --write` after
a test edit and the check. Report in under 120 words with the commit hash, the comparison's result and the G3
cost before and after.
