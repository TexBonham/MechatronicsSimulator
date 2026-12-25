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
