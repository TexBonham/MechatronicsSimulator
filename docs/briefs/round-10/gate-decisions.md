# Milestone 7 gate: decisions for the owner (draft, kept current until the gate)

Each has a recommendation; "default" applies if the owner says "defaults". Numbers are of the runs named in the specs.

## A. Changes what the tool does

| # | Decision | Choices | Recommendation |
|---|---|---|---|
| A1 | Engine speed, ENG-029 (your rule: floor 1 if met, else back to you). CI machine: every timed case at the 1 ms step is above 1 (gantry with a load on the rope 1.14, other gantry 5, small designs 50 to 300); G15 at a 100 us step 0.12, the rope spring at 1 us 0.17 | (a) floor 1 for the 1 ms step, finer steps reported; (b) also an engine speed brief; (c) a floor on the whole run, which is what a user waits for (G1 1.8, G9 0.81) | (a) now, G9 reported and not judged (0.89 to 1.14 by machine); (b) as a candidate for the next milestone, since the load on the rope makes a gantry step three times dearer |
| A2 | Stepper above its curve's last speed, LIB-034 and SIG-033: the motor is lost from about 1 % below that speed | (a) carry the curve flat a stated margin past its last point; (b) judge at the commanded rate; (c) leave it | (c), with a report line when a run comes within 5 % of a curve's end; (a) invents data |
| A3 | Stepper at half step or full step: low-speed torque reads up to 18 % low at half step, a motor at full step cannot run | (a) state 16 microsteps or finer as the model's range and warn below it; (b) model the step's torque as a mean | (a) |
| A4 | The two placeholder motors cannot reach their own curves (58 to 100 % short at the top) | (a) leave; (b) say so in their source text; (c) change the damping, which changes every gantry and arm recording | (b) |
| A5 | User types and parts, LIB-008: 20 of 24 shipped types refuse a renamed copy, and a user cannot add a part of a shipped type (`lib-008-user-types.md`) | per kind, fix or narrow the wording | Fix the shipped-catalog lookups, the by-name wiring and parts of shipped types in the next milestone (two small briefs); `senses` in the catalog with them; no new ratio laws |
| A6 | Component masses are not added to the bodies they sit on (a motor's mass is catalog data only) | (a) keep, state the rule and name each part's mass in the report (built, BLD-047: gantry 4.43 kg in 27 components, arm 3.64 kg in 17); (b) add them, which changes every design with a mass in its body already | (a) |
| A7 | The gantry's placeholder hook is rated 5 kg, below the 5.216 kg overload limit, and nothing checks `capacity` | (a) gantry team gives the hook; add a check; (b) leave | (a) |
| A9 | A transmission's own backlash gains energy on the second-order tier, silently (worst ratio 1.14 at omega h 0.5, 2.7 at 2, 3.9e10 at 5; with damping worse; older than this round; no shipped case selects both) | (a) refuse the pair by name; (b) make its flanks unilateral rows, a brief of its own with a review | (a), built on landing 6, so a run cannot gain energy unseen; (b) when a design needs both |
| A10 | The law at a joint's free play: a flank only pushes, F = max(0, K d - D v). It is exact while a flank holds or presses a load; once the flank lets go at a speed v the body runs ahead of a real one by up to about D v / K, for a moment (at damping ratio 0.3 to 3, in a 5 mm move over 2 mm of play: 0.2 to 1.9 mm) | (a) keep, stated in every run's report; (b) give the part between a coordinate of its own, one more state per such joint, a small brief | (a): no shipped design has such a joint |
| A11 | A belt's, screw's or gear's own damper can pull for a moment before its flank lets go (older). Small: at most 1 N of 20 and 10 micrometres at damping ratio 0.5 on a 5 kg axis | (a) stated in the spec; (b) fix, which changes every recording of such an axis | (a) |
| A12 | On the second-order solver a damped contact rebounds too fast (0.15 against 0.07 m/s at damping ratio 1), at any step size (older; no shipped case has one) | (a) stated in the spec and in the run's report, fixed by a small brief next milestone; (b) refuse it now; (c) fix before merging | (a) |
| A8 | `suite --write-baseline` with a design that does not load replaces a good baseline by `not_run` entries (as before this round) | (a) refuse to overwrite; (b) keep | (a) |

## B. Contracts and ADRs to confirm

| # | What | Where |
|---|---|---|
| B1 | ADR 0021, closed loops, and the design file's `closures` | `docs/adr/0021-*`, DES-056, DES-057, BLD-004 |
| B2 | Joint backlash in the engine: free play between a joint's drive or transmission and its body. Refused by name: spherical and free joints, two holders, a joint a brake holds, behind a transmission on the second-order tier | ADR 0003's amendment, Decisions row 59, ENG-015, PHY-040, BLD-046 |
| B3 | Units: angle, ratio, angular speed and frequency told apart; `[angle]` as a dimension; noise and spread units | INV-003, DES-013, DES-038, LIB-012, tst.md |
| B4 | A part is read at its tier; an override above it is refused; six parts relabelled to the tier they always ran at | LIB-006, LIB-016, BLD-005 |
| B5 | The CPU feature level recorded, a warning below FMA and AVX2 | REC-029 |
| B6 | A brake follows a payload's mass change; what `--write-baseline` and `--report` do on errors | TST-052, TST-027, SCO-012 |
| B7 | INV-022's G1 digest re-recorded: the archive holds the design file's text, which now states its units; the other 93 datasets equal. Leave the text out of the digest? Recommendation: yes, so a comment does not move it | INV-022 |

## C. Tolerances still proposed

| # | Row | Proposed |
|---|---|---|
| C1 | ACC-034 swing decay | 2 % of the envelope over 20 periods |
| C2 | ACC-038 stepper pull-out in the acceptance suite | 0.01 N m, open until the electrical tier |
| C3 | ENG-053 air drag | 1 % and 5 % |
| C4 | ENG-054 static start | 1e-9 of scale |
| C5 | Reference tests of the shipped types (LIB-021) | the row "Shipped type reference tolerances" |
| C6 | DES-057, BLD-004 closed loops | as in the rows |

## D. Wording only

LIB-023 (travel limits only for revolute and prismatic joints: narrower than the Requirements doc's Joints row), FW-008,
KER-023, LIB-006, LIB-018, LIB-021 (three types owed a reference test because no run reads them: `end_effector`,
`hook`, `payload`), LIB-023, LIB-029, INV-014, INV-018; INV-010 and INV-016 (withdraw as requirements, keep as process
rules). Two proof loads of bolts, class 4.8, corrected against the source page (LIB-039).
