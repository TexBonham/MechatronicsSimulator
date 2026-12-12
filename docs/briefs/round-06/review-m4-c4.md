# Review: M4-C4 (carried-load stability check over the travel and through the moment channel; ENG-052, ruling 68)

Reviewer: Fable (general-purpose), read-only. Review from the spec and the diff only, never the writer's summary.
Commit 96dd405 on `wip/06-c4` in `/home/user/MechatronicsSimulator-06-c4` (`git show --stat HEAD`; parent a122a41,
the static start, not under review). The brief:
`/home/user/MechatronicsSimulator/docs/briefs/round-06/m4-c4.md`. Spec: row ENG-052 as edited
(`docs/spec/eng.md`), the derivation comment in `core/engine/include/mechsim/engine/member_loads.hpp`, round 5
rulings 63, 65, 67, 68, 70, 73 in `/home/user/MechatronicsSimulator/docs/queue.md`. Call cap 30. Change nothing;
scratch under `/home/user/scratch-06-c4-review/`. The worktree's `debug` build exists: `cd
/home/user/MechatronicsSimulator-06-c4 && MECHSIM_JOBS=4 tools/locked_build.sh core debug -R 'carried_stab|carried
stab'` re-runs the tests (a machine-wide build lock may make it wait; do not start other builds). Independent
checks of the recurrences are best done in your own numpy script.

Known and not a finding: the sanitizer run's one failure, `integrity.no collapse before the evaluation start`
("no 'rope_payloads' key"), is an integration fix that is already on the round branch and not in this branch's
base.

Check, with file:line and severity (blocker, major, minor):
1. A (i): the claim that with the carried mass in H the translational channel is stable at every foot point:
   "the bound abs(r) <= 1/2 uses no lever weight, so it holds between nodes too" (measured 0.085 at most over
   101 points; worst radius 0.99911 at s = 0.5625 m). Re-derive the bound from the row's definitions (r on the
   modes of K and H + B with B = m_c G^T G) and say whether the proof in the header is complete: for several
   carried joints on one member, for a parent that can move across the member, and with the momentum form of
   brief M3-E7e (B' at the previous position).
2. A (ii) and C: the moment channel. The writer says the old check had the parent's rotation in its modes but
   dropped the moment pair; one mode plus one parent rotation gives the same cubic with r = lambda c / (I_th mu
   - c^2), lambda = m_c d psi(s) + I_c psi'(s), and "the moment part can cross (limit 0.86 on the test rig)".
   Build that recurrence yourself from the row's rule for the rerouted pair (F . y and M_p . z to the two load
   nodes by the lever rule, the opposite on the parent, one step lagged) for a member on a parent that pivots
   about the bending axis with a carried body at offset d, and compare its spectral radius with the writer's
   three parameter sets (0.999162602853, 0.999834611952, 1.000200036713) and its closed form. Is the pair's
   moment part in the engine's linearised step now exactly what the step itself applies (the check must analyse
   the step that runs, not a model of it: compare the helper that builds the lag matrix with the code that
   applies the pair in `evaluate`)? The measured growth 1.000200036660 against the radius: over how many steps,
   and is 1 percent the right tolerance for agreement that tight?
3. B: travel. What is sampled (every load node inside the reached interval and both ends?), and the proof that
   it is enough between nodes. The writer could not build the brief's oracle 1 as written ("the 0.9 / 1.1 split
   is impossible near a support: r(s) is proportional to the mode shape there, so the start is s = 0.2995 m"):
   is the replacement still a case where the start position is stable and another reachable position is not,
   and does the refusal name the worst foot point? Oracle 1's numbers: measured growth 1.005165823 per step,
   coupled radius 1.005165826, the single-mode cubic 1.004676: the brief asked for agreement with the cubic's
   root within 1 percent: the cubic is 0.05 percent off the coupled radius: which is the right reference and is
   the row clear on it? Joint types: the writer says foot points are not sampled for planar, free and
   translation joints: can such a carried joint move the foot point along the member, and if so is it refused
   or stated?
4. Several carried joints on one member: the combination rule over their travels (jointly or independently
   sampled) and its bound, as the brief's item D asked.
5. No trajectory change (oracle 6): the three state-stream hashes equal on base and this build: how is that
   asserted in the repository (or only in the report)? The writer changed two lines outside its function in the
   output-recording block: what are they, and can they change a recorded value?
6. The published record: the worst s and its radius beside the start values; "the adapter does not publish the
   travel record yet": where should that go (a follow-up line for E12c or P2b)? The refusal message's fields.
7. The row: "Not covered by the check (ruling 68)" replaced by what is covered and what remains; tolerances
   (T4); the derivation comment.

Report: verdict (accept, accept with fixes, reject), findings in the order above with what a fix must do. Under
450 words.
