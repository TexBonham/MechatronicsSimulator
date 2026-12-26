# M9-P3: the reports as a reader gets them

As of d261967. The counts of 13 and 14 `substeps` below were the engine's round-off (brief M9-P4, `m9-p-result.md`, third table): the arm runs at any number since, and the lines on bending, ringing and the start read otherwise.

The second reader's machines (`my-arm-2/jib`, `my-arm-2/wire/jib`), copied; the changed sentences first, each with the run it stands in, then J1,
J2, W1 and W2 at the count their lines lead to, in full.

## The sentences

| Item | Run | As printed |
|---|---|---|
| 1 | J1 at 10 (the fixture) | approximation: Flexible body 'tube' (75 %): ringing dies out too soon: a full swing keeps the share in brackets. Run again with `physics: {substeps: 13}`, the most that is sure to run: bending and stress may peak low. |
| 1 | J1 at 10 (the fixture) | Time goes in steps of 0.1 ms, and what is quicker than a few of them comes out smoothed. To see whether a number depends on it, run again with `physics: {substeps: 13}`, the most that is sure to run. |
| 1 | J1 at 13 | approximation: Flexible body 'tube' (80 %): ringing dies out too soon: a full swing keeps the share in brackets. More `substeps` can end the run, so this is as fine as it surely goes: bending and stress may peak low. |
| 1 | J1 at 13 | Time goes in steps of 0.0769 ms, and what is quicker than a few of them comes out smoothed. More `substeps` can end the run: to see whether a number depends on the step, compare with a run at fewer. |
| 1 | W2 at 1 | approximation: Flexible body 'tube' (7.7 %): ringing dies out too soon: at this time step a full swing keeps the share in brackets. Run again with `physics: {substeps: 28}` and trust what stays. |
| 1 | W2 at 1 | approximation: Motor shaft 'motor_spin': any ringing is too quick for this time step and dies at once. Nothing to do unless vibration matters: 14 `substeps` surely run, more may not; peaks may stay too low. |
| 1 | W2 at 28 | approximation: Motor shaft 'motor_spin' (19 %): ringing against motor or brake keeps the share in brackets of a full swing. Nothing to do unless vibration matters: more `substeps` can end the run, and peak torque reads low. |
| 1 | W2 at 83 | error: physics: physics at step 0: engine: flexible body 'tube', which carries joint 'hook_pivot': the time step of 0.012 ms is too short for how this body carries its load. Every number up to `physics: {substeps: 14}` runs (member 0: ...) |
| 2 | W2 at 1 | approximation: Rope 'wire': after slack the first pull reads too low, by 15 % on a stiff machine and far more on one that gives. If that happens, take the most `substeps` a line names, at least `physics: {substeps: 4}`. |
| 2 | W2 at 1 | note: rated load of 'bucket_hook': FLAGGED (fail): at 4.063 s the payload pulls as hard as 3.6317 kg at rest (35.627 N), above the capacity of 3 kg (part jib_hook_3kg); should its rope go slack, the first pull after that reads too low: the rope's line says what to do. |
| 3 | J1 at 13 | approximation: Flexible body 'tube' (1.13): the body bent at most the number in brackets times as far as the load's hardest pull, held steady, would bend it; up to 1.2 the bending follows the load. Nothing to do. |
| 3 | G1 | approximation: Flexible bodies 'rail_x' (0.383), 'rail_y' (0.656): the body bent at most the number in brackets times as far as the load's hardest pull, held steady, would bend it; up to 1.2 the bending follows the load. Nothing to do. |
| 3 | W2 at 28 | approximation: Flexible body 'tube' (1.38): the body rang and bent the number in brackets times as far as the load's pull, held steady, would. Take bending and stress as right to that factor at best, too high or too low. |
| 3 | J2 at 13 | approximation: Flexible body 'tube' (2.01): the body rang and bent the number in brackets times as far as the load's pull, held steady, would. Take bending and stress as right to that factor at best, too high or too low. |
| 3 | J3 (power failure at 1.2 s) at 13 | approximation: Flexible body 'tube': from 1.248 s on the load shakes the body near the body's own frequency, up to 3.29 times as far as a steady pull. Bending and stress are not valid after that, and nothing judges them. |
| 3 | J3 (power failure at 1.2 s) at 13 | approximation: Flexible body 'tube': for the stress divide the torque of the joint that holds the body by the section's modulus. Or leave `flexible` out and put the body's softness into that joint (designs/GUIDE.md). |
| 3 | W2 at 83 | approximation: Flexible body 'tube': this run judged no bending under a load, so it does not say whether the load shakes the body. If the run ended in an error, repair that first. |
| 4 | J2 at 13 | note: As `static_start` asks, the machine is at rest from the start: for that 'tube' moved most from where the case puts it, by 0.005934 rad. Nothing to do. |
| 4 | W2 at 28 | note: As `static_start` asks, the machine is at rest from the start: for that 'hook' moved most from where the case puts it, by 0.005947 rad. Nothing to do. |
| 4 | G1 | note: As `static_start` asks, the machine is at rest from the start: for that a piece of 'rail_y' moved most from where the case puts it, by 5.164e-05 rad; no motor or brake held 'y_motor_shaft', 'x_motor_shaft' yet. Nothing to do. |
| 4 | G7 | note: As `static_start` asks, the machine is at rest from the start: for that a piece of rope 'payload_rope' moved most from where the case puts it, by 0.0001908 m; no motor or brake held 'y_motor_shaft', 'x_motor_shaft' yet. Nothing to do. |
| 4 | J2 at 13 | note: Flexible body 'tube': beside a joint it carries the bending moment may read up to 0.0286 N m too low, more while it rings. Nothing to do unless that is much against the largest in the body, 23.82 N m. |
| 4 | J1 at 13 | note: Motor 'arm_motor': `missed_steps` and `torque_margin` are judged from 0.002 s on, when it stood still. Before that no step was lost and the least margin was 1.26 N m: nothing to do. |
| 4 | J1 at 13 | note: rated load of 'bucket_hook': at most 1.61 kg, at 0.319 s, within the capacity of 3 kg (part jib_hook_3kg). |
| 4 | J2 at 13 | note: rated load of 'bucket_hook': FLAGGED (fail): at 4.056 s the payload pulls as hard as 3.0917 kg at rest (30.33 N), above the capacity of 3 kg (part jib_hook_3kg). |
| 4 | J2 at 13 | pass  the_power_is_off: measured 0; limit maximum at_most 0; worst at 4.001 s |
| 4 | J2 at 13 | these lines in full, with formulas: the archive's attribute `meta_approximations`, the notes it holds: `meta_notes`; those of a sensor or amplifier: `mechsim replay` (designs/GUIDE.md) |
| 5 | J1 at 13 | approximation: The components' own masses, 2.8 kg in 8 of them, weigh nothing here unless you counted them into a body's `mass_properties`. If they matter, put them there; this line stays when you have. |

From tests alone, for no run of these machines has them: "Not even `substeps: 1` runs" and "`physics: {substeps: 1}` runs"
(`test_native_adapter.cpp`), a rope too fast for its step, a strike, a lossy gear and a slow mode where the count they want is refused
(`test_run_lines.py`), and a motor that lost steps before its rest (`test_scoring_steppers.py`).

## J1 at 13 (at 1 its lines name 13 and 3, at 10 13)

```text
Suite J1_s13 (jib 0.1.0): PASS
1 runs: 1 passed, 0 failed, 0 errored

Case J1: PASS
  seed 1, design jib 0.1.0, controller mode native
  ended: end_time at 10 s
  note: As `static_start` asks, the machine is at rest from the start: for that 'tube' moved most from where the case puts it, by 0.005934 rad. Nothing to do.
  note: Flexible body 'tube': beside a joint it carries the bending moment may read up to 0.0286 N m too low, more while it rings. Nothing to do unless that is much against the largest in the body, 7.251 N m.
  note: rated load of 'bucket_hook': at most 1.61 kg, at 0.319 s, within the capacity of 3 kg (part jib_hook_3kg).
  note: Motor 'arm_motor': `missed_steps` and `torque_margin` are judged from 0.002 s on, when it stood still. Before that no step was lost and the least margin was 1.26 N m: nothing to do.
  approximation: Flexible body 'tube' (80 %): ringing dies out too soon: a full swing keeps the share in brackets. More `substeps` can end the run, so this is as fine as it surely goes: bending and stress may peak low.
  approximation: Flexible body 'tube': bending is simulated in one plane, twist and bending sideways are not and read as none. If a load pushes sideways or twists, check that by hand.
  approximation: Flexible body 'tube' (0.57 mm): in brackets how far the body bent at most under what rides on it; that load's recorded position leaves the bend out. If that matters, add it by hand.
  approximation: Gear 'arm_gear' (98 %): this time step leaves the share in brackets of each full swing of the ringing, besides what the part's own damping takes. Nothing to do.
  approximation: The components' own masses, 2.8 kg in 8 of them, weigh nothing here unless you counted them into a body's `mass_properties`. If they matter, put them there; this line stays when you have.
  approximation: Strength, bending and loads are judged from 0.002 s on; what they were before is recorded and fails nothing. Nothing to do: `evaluate_from` under the case's `integrity` sets the time.
  approximation: Motor shaft 'motor_spin' (98 %): this time step leaves the share in brackets of each full swing of the ringing, besides what the part's own damping takes. Nothing to do.
  approximation: Flexible body 'tube' (1.13): the body bent at most the number in brackets times as far as the load's hardest pull, held steady, would bend it; up to 1.2 the bending follows the load. Nothing to do.
  approximation: Flexible body 'tube' (0.1459 kg: 0.1458 and 0.0001): in brackets the weight: `section` plus `mass_properties`, or plus the shapes without them. State in `mass_properties` only what the section leaves out.
  approximation: Flexible body 'tube' (0.02, 0.0031): in brackets the damping ratio you stated, then what that is with this run's load (one on a rope not counted); smaller means longer ringing. Nothing to do.
  approximation: Gear 'arm_gear' (0.02, 0.0048): in brackets the damping ratio you stated, then what that is with this run's load (one on a rope not counted); smaller means longer ringing. Nothing to do.
  so in every run of a machine with these parts:
    Time goes in steps of 0.0769 ms, and what is quicker than a few of them comes out smoothed. More `substeps` can end the run: to see whether a number depends on the step, compare with a run at fewer.
    Joint 'shoulder': driven to the end of travel, a joint stops dead, with no bounce and no give. Nothing to do as long as the machine stays off those ends.
    Motor shaft 'motor_spin': a motor or brake holds a joint as a spring with a damper would. Nothing to do: where one rang in this run, a line above says how.
    Gear 'arm_gear': the `efficiency` acts only in motion: a load that is held creeps onto the exact place, where a real one may stick just short of that. Nothing to do.
  these lines in full, with formulas: the archive's attribute `meta_approximations`, the notes it holds: `meta_notes`; those of a sensor or amplifier: `mechsim replay` (designs/GUIDE.md)
  pass  went_down_to_the_switch: measured -0.306142601585 rad; limit minimum at_most -17 deg; worst at 1.795 s
  pass  ends_at_45: measured 0.786186243231 rad; limit final within 0.5 deg of 45 deg; worst at 10 s
  pass  holding_within_8_s: measured 1; limit state:holding present; worst at 6.385 s
  pass  held_from_8_s_low: measured 0.786141305614 rad; limit minimum at_least 44.5 deg; worst at 8.042 s
  pass  held_from_8_s_high: measured 0.786201877431 rad; limit maximum at_most 45.5 deg; worst at 8.45 s
  pass  never_past_48: measured 0.788126617505 rad; limit maximum at_most 48 deg; worst at 6.064 s
  pass  clear_of_the_lower_end: measured -0.306142601585 rad; limit minimum at_least -19.5 deg; worst at 1.795 s
  pass  clear_of_the_upper_end: measured 0.788126617505 rad; limit maximum at_most 59.5 deg; worst at 6.064 s
  pass  no_lost_steps: measured -0.000134834535578; limit final within 0.25 of 0; worst at 10 s (part jib_stepper_1n26)
  pass  torque_to_spare: measured 0.609225654926 N m; limit minimum above 0 N*m; worst at 2.832 s (part jib_stepper_1n26)
  pass  hook_holds_it: measured 1.60697666273 kg; limit maximum at_most 3 kg; worst at 0.319 s
  pass  tube_three_times_strong: measured 11.6827055172; limit minimum at_least 3; worst at 0.076 s
  pass  no_fault: measured 0; limit final at_most 0; worst at 10 s
archive: runs/J1-s13/J1-seed1.h5
```

## J2 at 13 (at 1 its lines name 13 and 3)

```text
Suite J2_s13 (jib 0.1.0): PASS
1 runs: 1 passed, 0 failed, 0 errored

Case J2: PASS
  seed 1, design jib 0.1.0, controller mode native
  ended: end_time at 7 s
  note: As `static_start` asks, the machine is at rest from the start: for that 'tube' moved most from where the case puts it, by 0.005934 rad. Nothing to do.
  note: rated load of 'bucket_hook': FLAGGED (fail): at 4.056 s the payload pulls as hard as 3.0917 kg at rest (30.33 N), above the capacity of 3 kg (part jib_hook_3kg).
  note: Flexible body 'tube': beside a joint it carries the bending moment may read up to 0.0286 N m too low, more while it rings. Nothing to do unless that is much against the largest in the body, 23.82 N m.
  approximation: Flexible body 'tube' (80 %): ringing dies out too soon: a full swing keeps the share in brackets. More `substeps` can end the run, so this is as fine as it surely goes: bending and stress may peak low.
  approximation: Flexible body 'tube': bending is simulated in one plane, twist and bending sideways are not and read as none. If a load pushes sideways or twists, check that by hand.
  approximation: Flexible body 'tube' (1.9 mm): in brackets how far the body bent at most under what rides on it; that load's recorded position leaves the bend out. If that matters, add it by hand.
  approximation: Gear 'arm_gear' (98 %): this time step leaves the share in brackets of each full swing of the ringing, besides what the part's own damping takes. Nothing to do.
  approximation: The components' own masses, 2.8 kg in 8 of them, weigh nothing here unless you counted them into a body's `mass_properties`. If they matter, put them there; this line stays when you have.
  approximation: Strength, bending and loads are judged from 0.002 s on; what they were before is recorded and fails nothing. Nothing to do: `evaluate_from` under the case's `integrity` sets the time.
  approximation: Motor shaft 'motor_spin': any ringing is too quick for this time step and dies at once. Nothing to do unless vibration matters: more `substeps` can end the run, and peaks may stay too low.
  approximation: Flexible body 'tube' (2.01): the body rang and bent the number in brackets times as far as the load's pull, held steady, would. Take bending and stress as right to that factor at best, too high or too low.
  approximation: Flexible body 'tube' (0.1459 kg: 0.1458 and 0.0001): in brackets the weight: `section` plus `mass_properties`, or plus the shapes without them. State in `mass_properties` only what the section leaves out.
  approximation: Flexible body 'tube' (0.02, 0.0031): in brackets the damping ratio you stated, then what that is with this run's load (one on a rope not counted); smaller means longer ringing. Nothing to do.
  approximation: Gear 'arm_gear' (0.02, 0.0048): in brackets the damping ratio you stated, then what that is with this run's load (one on a rope not counted); smaller means longer ringing. Nothing to do.
  so in every run of a machine with these parts:
    Time goes in steps of 0.0769 ms, and what is quicker than a few of them comes out smoothed. More `substeps` can end the run: to see whether a number depends on the step, compare with a run at fewer.
    Joint 'shoulder': driven to the end of travel, a joint stops dead, with no bounce and no give. Nothing to do as long as the machine stays off those ends.
    Motor shaft 'motor_spin': a motor or brake holds a joint as a spring with a damper would. Nothing to do: where one rang in this run, a line above says how.
    Gear 'arm_gear': the `efficiency` acts only in motion: a load that is held creeps onto the exact place, where a real one may stick just short of that. Nothing to do.
  these lines in full, with formulas: the archive's attribute `meta_approximations`, the notes it holds: `meta_notes`; those of a sensor or amplifier: `mechsim replay` (designs/GUIDE.md)
  pass  it_was_raising: measured 1; limit state:raising present; worst at 1.948 s
  pass  half_way_up: measured 0.234944013821 rad; limit maximum within 2 deg of 14 deg; worst at 4 s
  pass  the_power_is_off: measured 0; limit maximum at_most 0; worst at 4.001 s
  pass  drops_3_degrees_at_most: measured 0.00462260703714 rad; limit amplitude at_most 1.5 deg; worst at 4.055 s
  pass  clear_of_the_lower_end: measured -0.306142601585 rad; limit minimum at_least -19.5 deg; worst at 1.795 s
  pass  tube_three_times_strong: measured 3.5567626251; limit minimum at_least 3; worst at 4.051 s
archive: runs/J2-s13/J2-seed1.h5
```

## W1 at 28 (at 1 its lines name 28, 9 and 4)

```text
Suite W1_s28 (jib 0.1.0): PASS
1 runs: 1 passed, 0 failed, 0 errored

Case W1: PASS
  seed 1, design jib 0.1.0, controller mode native
  ended: end_time at 10 s
  note: rope 'wire': payload 'payload' hangs from the end fitting 'payload_shackle' of 0.001 kg (part 'jib_wire_2mm' end_fitting_mass, LIB-020)
  note: As `static_start` asks, the machine is at rest from the start: for that 'hook' moved most from where the case puts it, by 0.005947 rad. Nothing to do.
  note: Flexible body 'tube': beside a joint it carries the bending moment may read up to 0.0286 N m too low, more while it rings. Nothing to do unless that is much against the largest in the body, 7.257 N m.
  note: rated load of 'bucket_hook': at most 1.79 kg, at 5.519 s, within the capacity of 3 kg (part jib_hook_3kg).
  note: Motor 'arm_motor': `missed_steps` and `torque_margin` are judged from 0.002 s on, when it stood still. Before that no step was lost and the least margin was 1.26 N m: nothing to do.
  approximation: Flexible body 'tube' (90 %): this time step leaves the share in brackets of each full swing of the ringing, besides what the part's own damping takes. Nothing to do.
  approximation: Flexible body 'tube': bending is simulated in one plane, twist and bending sideways are not and read as none. If a load pushes sideways or twists, check that by hand.
  approximation: Flexible body 'tube' (0.57 mm): in brackets how far the body bent at most under what rides on it; that load's recorded position leaves the bend out. If that matters, add it by hand.
  approximation: Rope 'wire' (99.93 %): nothing in the rope brakes a load's swing, and this time step leaves the share in brackets of each full one. Nothing to do unless the case asks how long the load swings.
  approximation: Gear 'arm_gear' (97 %): this time step leaves the share in brackets of each full swing of the ringing, besides what the part's own damping takes. Nothing to do.
  approximation: The components' own masses, 2.8 kg in 8 of them, weigh nothing here unless you counted them into a body's `mass_properties`. If they matter, put them there; this line stays when you have.
  approximation: Strength, bending and loads are judged from 0.002 s on; what they were before is recorded and fails nothing. Nothing to do: `evaluate_from` under the case's `integrity` sets the time.
  approximation: Motor shaft 'motor_spin' (97 %): this time step leaves the share in brackets of each full swing of the ringing, besides what the part's own damping takes. Nothing to do.
  approximation: Flexible body 'tube' (1.06): the body bent at most the number in brackets times as far as the load's hardest pull, held steady, would bend it; up to 1.2 the bending follows the load. Nothing to do.
  approximation: Flexible body 'tube' (0.1459 kg: 0.1458 and 0.0001): in brackets the weight: `section` plus `mass_properties`, or plus the shapes without them. State in `mass_properties` only what the section leaves out.
  approximation: Flexible body 'tube' (0.02, 0.013): in brackets the damping ratio you stated, then what that is with this run's load (one on a rope not counted); smaller means longer ringing. Nothing to do.
  approximation: Gear 'arm_gear' (0.02, 0.02): in brackets the damping ratio you stated, then what that is with this run's load (one on a rope not counted); smaller means longer ringing. Nothing to do.
  so in every run of a machine with these parts:
    Time goes in steps of 0.0357 ms, and what is quicker than a few of them comes out smoothed. Nothing to do unless a line above says so.
    Joint 'shoulder': driven to the end of travel, a joint stops dead, with no bounce and no give. Nothing to do as long as the machine stays off those ends.
    Motor shaft 'motor_spin': a motor or brake holds a joint as a spring with a damper would. Nothing to do: where one rang in this run, a line above says how.
    Gear 'arm_gear': the `efficiency` acts only in motion: a load that is held creeps onto the exact place, where a real one may stick just short of that. Nothing to do.
  these lines in full, with formulas: the archive's attribute `meta_approximations`, the notes it holds: `meta_notes`; those of a sensor or amplifier: `mechsim replay` (designs/GUIDE.md)
  pass  went_down_to_the_switch: measured -0.306202905331 rad; limit minimum at_most -17 deg; worst at 1.725 s
  pass  ends_at_45: measured 0.788795057663 rad; limit final within 0.5 deg of 45 deg; worst at 10 s
  pass  holding_within_8_s: measured 1; limit state:holding present; worst at 6.284 s
  pass  held_from_8_s_low: measured 0.78875097299 rad; limit minimum at_least 44.5 deg; worst at 8 s
  pass  held_from_8_s_high: measured 0.788812107886 rad; limit maximum at_most 45.5 deg; worst at 8.512 s
  pass  never_past_48: measured 0.78886956368 rad; limit maximum at_most 48 deg; worst at 6.316 s
  pass  clear_of_the_lower_end: measured -0.306202905331 rad; limit minimum at_least -19.5 deg; worst at 1.725 s
  pass  clear_of_the_upper_end: measured 0.78886956368 rad; limit maximum at_most 59.5 deg; worst at 6.316 s
  pass  no_lost_steps: measured -0.00140512935654; limit final within 0.25 of 0; worst at 10 s (part jib_stepper_1n26)
  pass  torque_to_spare: measured 0.609418519878 N m; limit minimum above 0 N*m; worst at 2.75 s (part jib_stepper_1n26)
  pass  hook_holds_it: measured 1.78109531553 kg; limit maximum at_most 3 kg; worst at 5.519 s
  pass  tube_three_times_strong: measured 11.6726944064; limit minimum at_least 3; worst at 0.32 s
  pass  no_fault: measured 0; limit final at_most 0; worst at 10 s
  pass  swing_while_moving: measured 0.0154234666155 rad; limit maximum at_most 5 deg; worst at 5.664 s
  pass  swing_while_holding: measured 0.00999713017226 rad; limit maximum at_most 5 deg; worst at 6.556 s
archive: runs/W1-s28/W1-seed1.h5
```

## W2 at 28 (at 1 its lines name 28, 9 and 4, and 14 as sure)

```text
Suite W2_s28 (jib 0.1.0): FAIL
1 runs: 0 passed, 1 failed, 0 errored

Case W2: FAIL
  seed 1, design jib 0.1.0, controller mode native
  ended: end_time at 7 s
  note: rope 'wire': payload 'payload' hangs from the end fitting 'payload_shackle' of 0.001 kg (part 'jib_wire_2mm' end_fitting_mass, LIB-020)
  note: As `static_start` asks, the machine is at rest from the start: for that 'hook' moved most from where the case puts it, by 0.005947 rad. Nothing to do.
  note: rated load of 'bucket_hook': FLAGGED (fail): at 4.035 s the payload pulls as hard as 6.794 kg at rest (66.649 N), above the capacity of 3 kg (part jib_hook_3kg).
  note: Flexible body 'tube': beside a joint it carries the bending moment may read up to 0.0286 N m too low, more while it rings. Nothing to do unless that is much against the largest in the body, 18.98 N m.
  approximation: Flexible body 'tube' (90 %): this time step leaves the share in brackets of each full swing of the ringing, besides what the part's own damping takes. Nothing to do.
  approximation: Flexible body 'tube': bending is simulated in one plane, twist and bending sideways are not and read as none. If a load pushes sideways or twists, check that by hand.
  approximation: Flexible body 'tube' (1.5 mm): in brackets how far the body bent at most under what rides on it; that load's recorded position leaves the bend out. If that matters, add it by hand.
  approximation: Rope 'wire' (99.93 %): nothing in the rope brakes a load's swing, and this time step leaves the share in brackets of each full one. Nothing to do unless the case asks how long the load swings.
  approximation: Gear 'arm_gear' (97 %): this time step leaves the share in brackets of each full swing of the ringing, besides what the part's own damping takes. Nothing to do.
  approximation: The components' own masses, 2.8 kg in 8 of them, weigh nothing here unless you counted them into a body's `mass_properties`. If they matter, put them there; this line stays when you have.
  approximation: Strength, bending and loads are judged from 0.002 s on; what they were before is recorded and fails nothing. Nothing to do: `evaluate_from` under the case's `integrity` sets the time.
  approximation: Motor shaft 'motor_spin' (19 %): ringing against motor or brake keeps the share in brackets of a full swing. Nothing to do unless vibration matters: more `substeps` can end the run, and peak torque reads low.
  approximation: Flexible body 'tube' (1.38): the body rang and bent the number in brackets times as far as the load's pull, held steady, would. Take bending and stress as right to that factor at best, too high or too low.
  approximation: Flexible body 'tube' (0.1459 kg: 0.1458 and 0.0001): in brackets the weight: `section` plus `mass_properties`, or plus the shapes without them. State in `mass_properties` only what the section leaves out.
  approximation: Flexible body 'tube' (0.02, 0.013): in brackets the damping ratio you stated, then what that is with this run's load (one on a rope not counted); smaller means longer ringing. Nothing to do.
  approximation: Gear 'arm_gear' (0.02, 0.02): in brackets the damping ratio you stated, then what that is with this run's load (one on a rope not counted); smaller means longer ringing. Nothing to do.
  so in every run of a machine with these parts:
    Time goes in steps of 0.0357 ms, and what is quicker than a few of them comes out smoothed. Nothing to do unless a line above says so.
    Joint 'shoulder': driven to the end of travel, a joint stops dead, with no bounce and no give. Nothing to do as long as the machine stays off those ends.
    Motor shaft 'motor_spin': a motor or brake holds a joint as a spring with a damper would. Nothing to do: where one rang in this run, a line above says how.
    Gear 'arm_gear': the `efficiency` acts only in motion: a load that is held creeps onto the exact place, where a real one may stick just short of that. Nothing to do.
  these lines in full, with formulas: the archive's attribute `meta_approximations`, the notes it holds: `meta_notes`; those of a sensor or amplifier: `mechsim replay` (designs/GUIDE.md)
  pass  drops_3_degrees_at_most: measured 0.00873138372887 rad; limit amplitude at_most 1.5 deg; worst at 4.069 s
  fail  hook_holds_it: measured 6.79401110776 kg; limit maximum at_most 3 kg; worst at 4.035 s
  pass  tube_three_times_strong: measured 4.46442064618; limit minimum at_least 3; worst at 4.069 s
archive: runs/W2-s28/W2-seed1.h5
```
