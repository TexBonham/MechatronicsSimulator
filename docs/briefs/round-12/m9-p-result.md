# M9-P: the reader trial's result (2026-12-25, `wip/12-land4` c068863)

A fresh reader with only the guide built the jib arm (`/home/user/my-arm/jib/`: 181 lines of design, 93 of parts, 221 of C, two cases). Both cases pass, no shipped file touched, hand numbers within 2 percent (torque level 6.387 against 6.386 N m, stress at the wall 8.29 against 8.29 MPa). **The proof does not hold yet:** of the report's lines it could say what each means but for one, and the one advice that mattered most ends the run.

| # | Found by the reader | Checked by the coordinator | Where it goes |
|---|---|---|---|
| 1 | The report says `substeps: 28` for the tube; at 14 and more the run ends in "the one-step-lagged load path grows ... ENG-052", printed once per criterion, with nothing to do | yes: 1 and 10 run, 14 and 28 end at step 0; at 10 the report still says 28 | P1 |
| 2 | A body with `flexible` weighs its section on top of its `mass_properties`; nothing says so | yes; and the gantry's rails do the same: 0.755 and 0.765 kg on their joints for 0.384 kg stated | the line and the guide: P2; the rule: owner, gate item 17 |
| 3 | The guide shows no `flexible` block | yes | P2 |
| 4 | The guide has no power failure and not the statistic `amplitude` | yes | P2 |
| 5 | "asks whether the controller was in it" is false: the check looks for the moment of entering | by the guide's text (330) | P2 |
| 6 | A payload is fixed to its body and touches nothing (the bucket stood 36 mm inside the tube) | not run | P2, the guide |
| 7 | Static start on a machine hung on a wire: "no stiffness, support or limit holds it", beside a tangent stiffness of 5.3e5 N m/rad | yes | P1, the words and what to do |
| 8 | `validate` silent on 24 V parts on 3.3 V, a 2 A driver on a 2.8 A motor, encoder lines A and B changed over (the advice then given, to write `channels.h` again, hides the mistake) | the files hold the numbers and the chip's lines A and B | P2 |
| 9 | "unchanged: J1/torque_to_spare (pass -> pass)" where 0.609 became 0.556 N m; at the second run after the change the file is no longer named | by the message | P2 |
| 10 | The strength note is printed twice and not understood; the evaluation start is told twice; a case id's form is said nowhere; limits in degrees, results in radians | the notes are gate list | P2 for the id and the repeat; notes: owner |
| 11 | Limits of -20 to 60 rad, a switch wired the other way than the code reads it, a hook too short: silent | a design cannot know | not taken |

Numbers that hang on the time step: the hook's peak at the power cut 3.93, 3.27, 3.12 kg at 1, 5, 10 `substeps`.

## The second reader (2026-12-25, `wip/12-land5` 5a3ecc0, `m9-p-repeat.md`)

Given the first reader's arm and the guide. No line led into an error on the arm; every line was followed until none asked for more but the masses line; the guide's rule (take the largest number) led to a run that stands. **The proof still does not hold:** lines were followed that are not true, and three notes were not understood.

| # | Found by the reader | Checked by the coordinator | Where it goes |
|---|---|---|---|
| 1 | On the wire (power failure) "14, the most that runs" is false: 28, 56 and 82 run, 83 ends with "the most that runs is 14" | yes: taken 1 to 14, 16, 19 to 82, then mixed; one number refused (460, the shaft's) took the tube's 28, which runs, down to 14 | P3 |
| 2 | The snatch "about 15 % low" was 45 and 61 % low; at the 4 `substeps` its line asks for still 37 % and both lines gone | by the reader's runs (3.63, 4.08, 6.91, 6.79, 6.44 kg at 1, 4, 14, 28, 56); 15 % holds for a rope on something stiff | P3, the words |
| 3 | "No sign of that. Nothing to do" at a dynamic ratio of 2.0089 against a limit of 2.04 that only the archive has | yes; J1 1.13, W1 1.06, the gantry's G15 under 0.7 | P3 |
| 4 | The tube's stress in the power failure is about twice what the gear carries (23.8 against 13.0 N m) | follows from 3: the carried load acts as a force, the tube rings alone, a real one swings with its load | P3 the line; the coupling: owner, gate item 22 |
| 5 | "May still peak too low" beside a hook load and a drop that were too high | yes (3.93 to 3.09 kg, 0.71 to 0.34 degrees) | P3, the guide |
| 6 | "Not valid after that, and nothing judges them": no word what to do; the case is ERROR, which the guide calls "could not run" | yes | P3 |
| 7 | The masses line asks again after it was done | yes | P3 |
| 8 | Notes not understood: the own-weight note (as the first reader), "m or rad", "dof 0", the motor's before its rest, "load factor 1", "measured 0 1" | yes | P3 |
| 9 | A `pass` on a hook load in a run whose rope the report calls wrong | yes, by design (E3) | owner, gate item 23 |
| 10 | The report does not name the fault or the lost steps' event, `replay` does; a tube loaded past yield has no line of its own without a criterion | yes | owner, gate item 24 |
| 11 | `validate` tells the errors alone and the warnings only once they are repaired; not in the guide | as the row says (DES-061) | P3, the guide |
| 12 | The motor's peak pull goes on rising with `substeps` | known, gate item 14 | - |

## The third reader and the re-check of P3 (2026-12-25, `wip/12-land5` f499a0e, `m9-p-third.md`)

Five variants of the arm, eight cases, with the reader's own calculation beside them (`/home/user/my-arm-3/`). Most lines came true to the digit. What did not:

| # | Found | Cause | Where it went |
|---|---|---|---|
| 1 | "Run again with 11, the most that is sure to run" ends the run at its first step (also the re-check, on a machine of its own) | **The engine's check itself.** Its eigenvalues were taken on (u, v, a), whose entries span 1e10, and came out as round-off: 1.21 where 60 digits give 0.99995, another answer for a step that differs in its last bit. Every refusal the readers met, 13, 14 and 11, and every gap was a false alarm | the engine, computed in one unit (`lag_spectral_radius`), held to 60 digits; the arm, its wire and the re-check's machine now run at 1 to 1000 |
| 2 | `long` J2 passes "drops 3 degrees at most" at 1.2 degrees where the reader's calculation gives 4.1 and the rigid tube on a softened gear 4.5 | the load does not swing with the flexible body (ENG-052, one way) | the line on the bend and the guide say it; the coupling: owner, gate item 22 |
| 3 | More `substeps` take the tube's stress after a blow away from the truth | as 2: the chain rings alone | no finer step is advised for it after a blow |
| 4 | "Divide by the section's modulus" holds only for a cantilever on the joint that turns it (the re-check, on the gantry's rails) | the text | said of such a member alone |
| 5 | `static_start`: "Nothing to do", and the firmware reports a lost position at once | the encoder counts the sag | the note says so |
| 6 | "Peaks may stay too low" where they were too high; "the bending follows the load" where it read 26 % above | the texts | reworded |
| 7 | `torque_margin` above 0 and 23 steps lost | the guide | the guide |
| 8 | Not named in the report: which fault, that the rope went slack and when, units on a crossing; two files of one case id write one recording | - | owner, gate item 24 |

**The coordinator's miss:** the first reader's refusal was taken for a property of the machine. Brief P1 asked whether the check is monotone in the count, its writer found that it is not, and two briefs (P1, P3) were spent on advice around the gaps before anybody asked why a finer step should be refused at all.

## The fourth reader (2026-12-25, `wip/12-land5` 12255c5) and the re-check of P4

The same five machines and the same words to them, another fresh reader, again with a calculation of their own. Every kind of line understood but seven understood by half ("(fail)" under PASS, "LIB-020", whether the rope went slack, "tier 1" and no unit on a crossing, the motor's range line while the power is off, "vibration", the hook's encoder). No count of `substeps` was refused. Of 22 lines followed 19 came true, most within a few percent of the reader's own numbers, among them the hand rule for the stress (J2 21.2, J3 23.3, long J2 90.6 MPa) and the bend put into the gear (long J2 falls 4.36 degrees, not 0.94).

| Found | What was done |
|---|---|
| The archive's own text still said the snatch reads "about 15 % low" | reworded in the archive too |
| "Nothing to do" of a gear that is followed, while other numbers move with the step | "Nothing to do for the ringing" |
| J3 at the 3 `substeps` its gear asks for ends in ERROR | the line on the tube says that more may lead there; the cause is gate item 22 |
| "FLAGGED (fail)" under PASS | the printed line drops the severity and says which criterion makes the case fail |
| The motor shaft's line reads "too quick" at one step a tick and "94 %" at two | traced: right both times, the shaft alone in the gear's play against the shaft with the arm on it |
| Fault and stall stand only in `replay` | the report's last line and the guide say so; the report itself: gate item 24 |
| A verdict on the tube's stress (J3 fails at 2.7 where 4.7 is right) and the crossing beside it are wrong, though the report says how far to trust them | gate item 22 |

The re-check (Fable): the engine's number right to 1.9e-12 on 394 matrices against its own derivation at 60 digits, no stable machine refused, 143 wrong before; the old refusals false in whole runs; G15 and B1 bit for bit. Two lines that claimed more than was checked (the joint's torque for the stress where another axis or a counterweight takes it; an encoder where there is none) were corrected.

**The proof, as the coordinator reads it:** it holds for what the report says: a reader with the guide alone could say of every kind of line what it means and act on it, and the lines that led wrong are corrected. It does not hold for two verdicts of a machine whose flexible body takes a blow, which the report now warns of and gate item 22 would cure.
