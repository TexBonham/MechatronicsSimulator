# Review: M4-C2 (stall event on any loss of synchronism; the payload named by the document)

Reviewer: Fable (general-purpose), read-only. Review from the spec and the diff only, never the writer's summary.
The work is the two commits on `wip/06-c2` in `/home/user/MechatronicsSimulator-06-c2`
(`git diff round/06-milestone-4...wip/06-c2`, three dots). The brief: `docs/briefs/round-06/m4-c2.md` (and the
follow-up that extended ownership to `mechsim/builder/structure.py` `payload_rope_element` and the integrity
test fixture). Spec rows: SIG-033 (`docs/spec/sig.md`), DES-050 (`des.md`), PHY-006, PHY-008 (`phy.md`), BLD-036,
BLD-039 (`bld.md`), ACC-032 (`acc.md`); round 5 rulings 84, 95, 96, 97 in `docs/queue.md`; ruling 6 in
`docs/briefs/round-06/plan.md`. Call cap 25. Change nothing.

Check, with file:line and severity (blocker, major, minor):
1. SIG-033 as coded (`core/signals/src/stepper.cpp`): `stalled` is high on every tick in which the motor
   re-synchronizes and loses at least one whole step, stepping or not; unchanged in the brief's listed cases (a
   tick out of synchronism losing no step; an injected slip fault's fractional loss; the disabled or unpowered
   branch); the drive published in each branch is byte-for-byte what it was (so no pose, torque or missed-step
   count can move): verify from the diff, not the report. Each of the brief's six test cases exists and would
   fail on the old code where it should. The row's wording matches.
2. The writer reports new stall events in shipped cases (G16's undersized lift 58 from 6.648 s, the weak x motor
   249, G10 one at 8.5 s) and no baseline value changed. Does any shipped case's criterion, the firmware, or
   scoring read `<motor>.stalled` or count stall events, so that a verdict could change? Is the ACC-032 bound
   (events at most stall ticks at most whole steps lost at most abs(count) + 1) derived correctly, given the
   record holds rising edges only?
3. DES-050 end to end: `Rope.payload` in the neutral model (schema regenerated), set by the builder for a rope
   whose end names the case payload, written by `translate.py` as `rope_payloads`, and the adapter taking its
   payload set from that list only. A document without the key is refused at load: is that the right call for
   older archives and for `replay` (does anything re-load a stored engine document), and is the format version
   string still `mechsim-native-1` although a required key was added (should it be bumped, and what do the PHY
   rows say about the format)? Mass change, attachment and release on a body not in the list are `AdapterError`
   naming it; releasing a payload releases every rope ending on it in one step; a second release ends the run.
4. The oracles, re-derived: two symmetric vertical ropes at static stretch (each tension, with the rope's own
   hanging share as the one-rope oracle counts it); the free-fall positions after release, g h^2 n (n + 1) / 2
   to 1e-12; the counterweight case; the one-rope mass change of brief M3-N5 (9.8222625 to 19.6322625 N) still
   asserted.
5. Contracts touched: the neutral model and the engine document format are contracts the owner reviews: list
   exactly what changed in each (fields, required or optional, defaults) for the owner.
6. Invariants 2, 4, 5, 7; R-18 (SIG-033, PHY-006, PHY-008, BLD-036, BLD-039, DES-050 rows say what the code
   does); no test weakened.

Report: verdict (accept, accept with fixes, reject), findings in the order above, then the contract changes for
the owner in three lines. Under 400 words.
