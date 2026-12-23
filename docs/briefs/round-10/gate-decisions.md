# Milestone 7 gate: decisions for the owner

**Ruled 2026-12-23: "Defaults", every recommendation below.** Record: `docs/queue.md`, "Owner answers, milestone 7 gate".

"Defaults" takes every recommendation. The gate's own rule is "no version 1 requirement without a real test, a ruling or a
named debtor": answers 1, 2, 3, 9, 10 and tolerance C2 are the rulings that nine rows still lack. Numbers are of the runs
named in the specs.

## Needs your choice

| # | Decision | Choices | Recommendation |
|---|---|---|---|
| 1 | Engine speed, ENG-029. Your rule: a floor of 1 on the CI machine if met, else back to you. CI's machines differ by about 40 % between runs, so the figures are ranges over four runs. The gantry with a load on the rope (G9) 1.13 to 1.58, and 0.86 to 0.90 on a slower machine; G5 to G7 carry a load too and are not timed in CI. Every other case at the 1 ms step 4.6 or more (the gantry without a load 4.6 to 7.0, the arm 39 to 107, the pendulum 213 to 394). Finer steps: G15 0.12 to 0.17, the rope spring 0.12 to 0.24; G12 about as slow as G15 | (a) a floor of 1 for 1 ms cases without a load on the rope, the others reported; (b) also a brief to speed up the rope; (c) a floor on the whole run, which is what you wait for (G1 1.5 to 2.4, G9 0.78 to 1.08) | (a) now, (b) a candidate for the next milestone: the load on the rope makes a gantry step three times dearer |
| 2 | The stepper model's edges, LIB-022, LIB-034, SIG-033. At 16 microsteps both sourced motors match their published curves within 10 % at every speed but the last, where the motor is lost from about 1 % below it. At half step, low-speed torque reads up to 18 % low; at full step the motors cannot run | (a) state the model's range: 16 microsteps or finer, below the curve's last speed, with a report line outside it; (b) carry the curve past its last point; (c) model a full step's torque | (a); (b) invents data |
| 3 | A user's own part types, LIB-008: 20 of the 24 shipped types refuse a renamed copy, and a user cannot add a part of a shipped type in a file of their own (`lib-008-user-types.md`) | (a) fix in the next milestone, two small briefs; (b) narrow the requirement to what works | (a) |
| 4 | Common mistakes in a new design pass `mechsim validate` and fail at the run with words a user cannot act on: a motor without firmware, a driver not wired to its motor, a design named other than its firmware target, a motor straight on a joint. There is no guide to writing a design (found by the gate review's hand trial) | (a) one small brief: these checks at `validate`, and a guide; (b) leave | (a), first in the next milestone |
| 5 | A component's mass (motor, sensor, supply) is not added to the body it sits on. The build and every run's report now say so and name them: gantry 4.43 kg in 27 components, arm 3.64 kg in 17 | (a) keep: a body's stated mass is all it carries; (b) add them, which counts twice where a body already includes them | (a) |
| 6 | The gantry's placeholder hook is rated 5 kg, below the 5.216 kg overload limit, and nothing checks a hook's rating | (a) the gantry team names the hook, and a rating check is added; (b) leave | (a) |
| 7 | `suite --write-baseline` with a design that does not load replaces a good baseline by "not run" entries | (a) refuse to overwrite; (b) keep | (a), with 4 |
| 8 | INV-022's stored digest covers the design file's text, so a comment moves it (it moved this round; the other 93 datasets were equal) | (a) leave the text out of the digest; (b) keep | (a), with 4 |
| 9 | INV-010 (a change cites its rows) and INV-016 (a stub before code) are rules for people and cannot be tested; INV-018 (every tolerance stated in a spec, changed only by a reviewed edit) can in part | withdraw the first two and keep them as process rules; INV-018 becomes "the tolerances the tests name shall equal their spec cell", which is tested, its second half a process rule | as stated |
| 10 | LIB-021 wants a reference test per shipped type. Three have none because no run reads their data: `end_effector`, `hook`, `payload` (the payload in a case is a body of its own) | (a) say "every type a run reads"; (b) make runs read them (6 does for the hook) | (a) |

## Confirm: joint backlash (new, built in the engine)

ADR 0003's amendment, Decisions row 59, ENG-015, PHY-040, BLD-046. Free play between a joint's drive or transmission and its
body; a design without it is unchanged bit for bit. A flank only pushes: F = max(0, K d - D v).

- Exact while a flank holds or presses a load. Once a flank lets go at a speed v the body runs ahead of a real one by up
  to about D v / K, for a moment (0.2 to 1.9 mm in a 5 mm move over 2 mm of play). Every run's report says so.
  Recommendation: keep; the exact form needs one more state per such joint. No shipped design has one.
- Refused by name: spherical and free joints, two holders of one joint, a joint a brake holds, and any transmission with
  backlash on the second-order solver, where it gained energy unseen (older than this round; no shipped case has both).
- LIB-023 narrowed: travel limits for revolute and prismatic joints only, which the Requirements doc's Joints row lists for
  all five kinds.

## Confirm: contracts

| What | Where |
|---|---|
| Closed loops, the design file's `closures` | ADR 0021 (proposed), Decisions row 58, DES-056, DES-057, BLD-004 |
| Units: angle, ratio, angular speed and frequency told apart; noise and spread units checked | INV-003, DES-013, DES-038, LIB-012 |
| A part is read at its tier; an override above it is refused; six parts relabelled to the tier they always ran at | LIB-006, LIB-016, BLD-005 |
| The CPU feature level recorded, a warning below FMA and AVX2 | REC-029 |
| A brake follows a payload's mass change | TST-052 |
| What the suite command refuses before running, and says on errors | TST-027, SCO-012, REC-012 |

## Confirm: tolerances

| # | Row | Proposed |
|---|---|---|
| C1 | ACC-034 swing decay | 2 % of the envelope over 20 periods |
| C2 | ACC-038 stepper pull-out in the acceptance suite | 0.01 N m; stays an expected failure until a motor model with electrical detail is planned |
| C3 | ENG-053 air drag | 1 % and 5 % |
| C4 | ENG-054 static start | 1e-9 of scale |
| C5 | Reference tests of the shipped types | the row "Shipped type reference tolerances" |
| C6 | DES-057, BLD-004 closed loops; ENG-015 joint backlash | as in the rows |

## For information, nothing to decide

- Known limits now stated, older than the round: a belt's, screw's or gear's own damper can pull for a moment before its
  flank lets go (at most 1 N of 20 and 10 micrometres on a 5 kg axis); on the second-order solver a damped contact rebounds
  too fast (0.15 against 0.07 m/s at damping ratio 1; no shipped case has one; fix carried).
- The two placeholder motors cannot reach their own curves (58 to 100 % short at the top speed); their source text will say
  so.
- Wording made to match what is built: FW-008, KER-023, LIB-006, LIB-018, LIB-029, INV-014. Two proof loads of class 4.8
  bolts corrected against the source page (LIB-039).
