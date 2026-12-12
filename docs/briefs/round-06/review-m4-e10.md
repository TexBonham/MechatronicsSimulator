# Review: M4-E10 (transmission efficiency loss at the step's end rate; ENG-056)

Reviewer: Fable (general-purpose), read-only. Review from the spec and the diff only, never the writer's summary.
The commit under review is the tip of `wip/06-e10` in `/home/user/MechatronicsSimulator-06-e10` (`git show HEAD`;
it branched from the round head before other briefs landed: review the commit, not a diff against the current
round head). The brief: `docs/briefs/round-06/m4-e10.md` (its "rule to implement" was a candidate; the oracles are
the contract). Spec rows: ENG-043 to ENG-046, ENG-048, ENG-056 and the "Transmission coupling model" tolerance row
(`docs/spec/eng.md`), PHY-031 (`phy.md`); round 5 rulings 38, 47, 48, 55, 66, 94, 100, 101 in `docs/queue.md`;
`core/engine/CLAUDE.md` (step order, efficiency lines); `test_cases/gantry/README.md` (the three-mass model and
the writer's table of moved baseline entries). Numerical checks go in `/home/user/scratch-06-re10/`. Call cap 30.
Change nothing in the repository.

The writer implemented a different rule from the brief's candidate: pass 1 is the old frozen damping; every
transmission whose pass-1 end rate is at least omega_s and whose ratio is not within 1e-9 of 1 joins ONE shared
re-solve in which its loss is a torque L against the pass-1 direction, and "a stop row with its impulse capped at
L h stops a shaft the loss alone would reverse at exactly zero". Check, with file:line and severity (blocker,
major, minor):

1. The rule, re-derived independently (a short script of the scalar and two-coordinate cases): leaving rest
   under tau > L gives omega_k = k h (tau - L) / J exactly; tau < L creeps as before; steady cruise is
   bit-identical to before (the band test) with power tau omega = n F omega / eta_f; coast-down falls by h L / J
   per step and stops without reversing; a drive reversal with abs(tau) > L reverses and dissipates L abs(omega)
   h per step. Is the stop row's impulse cap right (the loss can at most stop the shaft within the step: the
   impulse needed to bring it to zero, capped at L h), is it one-sided, and can it add energy? Is the result
   independent of the order of transmissions (one shared re-solve: what if two coupled transmissions disagree
   after it; is there any loop or data-dependent iteration; invariant 4)? Is L frozen at the start-of-step
   coupling force, and is that a stated approximation?
2. What the old rule guaranteed that must still hold, by test: the static sag n F / K exactly (ruling 47); the
   self-locking screw's lock row (rulings 48, 55); the energy oracle of ruling 66 on limits, transmissions, the
   screw lock and a rope load; the explicit gains n / eta_f and n eta_b in steady motion. Was any existing test
   edited, weakened or deleted (the writer says the adapter's "reload clears the record" check was dropped
   because the record never fills now: is dropping it right, or should the record and its approximation line be
   removed outright with their rows)?
3. The brief's six oracles: each exists, asserts the raw quantity with its derivation, and would fail on the old
   code where it should. ENG-056 was put in the unit tier, the row said reference: which is right (T1), and is
   the row's tolerance cell filled from the oracles?
4. The baseline: 31 entries moved (G7 and G9 holds and resumes; G5, G6 lift; G12 swings and settle; G16 missed
   steps and margins; G15 deflections and safety factors; G1, G3, G10 sub-micron), no status changed, two
   pre-existing fails. G7 `hook_held` predicted 2.25 mm (model 2.247) and recorded 2.2385 mm, where the bridge
   held 2.177 mm and the old rule 1.821 mm: re-derive the three-mass prediction with the efficiency loss as a
   constant torque and say whether "within 30 percent is an explanation" is honestly met and whether the
   remaining 3 percent against the bridge is explained. Read the README's table: is every moved entry given a
   cause, is any move large (G15 safety factors, G16 margins, G12 settle) or of a sign the mechanism does not
   predict, and were the frozen comparison files under `test_cases/gantry/bridge_baselines/` left untouched
   (ruling 99 c)? Was the baseline's `note:` kept?
5. PHY-031 and the E9 approximation line: retired consistently (rows, translate.py, adapter outputs, contract
   files); the x and y belts publish nothing at 0.024 s now: is that because the defect is gone or because the
   line was removed (the unloaded start of ruling 87 is still there until brief E11)?
6. Cost: a re-solve doubles the factorisation work on steps where it fires: when does it fire on the gantry
   (every acceleration step?), and is that stated for brief P2b.
7. Invariants 4, 6, 7 and R-18; C++ rules (no ternary, braces, no raw owning pointers).

Report: verdict (accept, accept with fixes, reject), findings in the order above, then one paragraph for the
owner on what changed in results of record. Under 450 words.
