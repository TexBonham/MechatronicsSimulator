Gantry test suite: G1 to G16. Every case runs on the native adapter, the default since M3-X2 (round 5 ruling 1);
milestone 2 shipped G1 to G11, G13 and G14 on the bridge, whose values of record are the fixed baselines in
`bridge_baselines/` (PHY-025); `suite.yaml` runs all of them; every open parameter has a placeholder default
(DES-044) until the gantry team rules.

## Evaluation start (TST-044, TST-048, briefs M4-X1a, M4-X1a2)

Every case starts static (`physics.static_start: true`, ENG-054, TST-048; brief M4-X1a): the first recorded row (1 ms)
holds the start pose, the static solve precedes the second step, and the belts, the rails and the rope start carrying
their static loads instead of being released from unstretched and straight (round 5 rulings 86, 87, 91: G16's rope
peaked at 72.4 N in its first 0.1 s against 44.5 N static).

One rule for every case (brief M4-X1a2): `integrity.evaluate_from` is 2 ms, two physics steps, the earliest the static
start allows, so every case is judged from before the lift brake's handover and judges the handover as part of the run.
The handover is a designed event of the brake, not a transient of the model: the firmware releases the lift brake at
2 ms and the brake's 30 ms `release_delay` (`mechsim/library/catalog/brake.yaml`, the placeholder brake_24v_generic)
hands the load to the lift stepper at 33 ms, in every case but G1 (no driver is enabled and the brake is never
released). Measured (brief M4-X1a2; each case's comment has its own): the lift motor's torque rises from a few mN m (the
brake holding) to a peak at 35 ms and is near its static value by 45 ms, and the rope's tension dips and rings: without
a payload 0.0003 -> 0.0278 N m; 1 kg (G5) 0.094 N m, the rope 9.812 -> 9.237 N (-5.9 %); 2 kg (G7, G9) 0.160 N m, -6.3
%; the rated 4.536 kg (G6, G16) 0.328 N m, 44.500 -> 41.536 N (-6.7 %), then 46.570 N at 55 ms; G16's 17HS19-2004S1 lift
member -13.4 % and +9.5 %; G12 (rated, 10 substeps) 0.435 N m, 44.500 -> 39.513 N (-11.2 %); the design load 5.2164 kg (G15) 0.493 N m, 51.175 ->
45.420 N (-11.2 %), then 54.030 N (+5.6 %). The static start's residual is judged from 2 ms too: at the second step the
coordinates jump to the solved pose (G16's lift shaft 6.64e-5 rad, 0.0021 step; 1.25e-4 rad on the 17HS19-2004S1) and
the lift drive answers the jump, +0.71 % of its solved torque at 3 ms without a payload to +1.31 % at the design load,
falling a decade in about 7 to 38 ms (brief M4-X1a's measurements, per case in its comment); G16 now counts the jump in
its missed-step span. No criterion fails on the handover or the residual: re-run from 2 ms (every case, G16's sweep
members included), every status is brief M4-X1a's; the only values that moved are G16's missed-step counts, whose span
now starts at the rest at 2 ms (nominal lift -1.077e-4 -> -2.114e-3 step, x 7.38e-4 -> 5.1e-7, y 7.47e-4 -> 1.2e-7; the
x and y 17HS19-2004S1 members alike; the lift member's 108.599 -> 108.595 steps lost, still the sizing result of record).
Brief M4-X1a's starts (10 ms without a payload, 20 ms with 1 and 2 kg, 40 ms at the rated and design loads, 70 ms for
G16) were one decade of the drive's answer, extrapolated to 34 to 62 ms, never observed: the 10 and 20 ms cases judged
the handover and the 40 and 70 ms cases skipped its peak. Motion criteria keep their own windows; G15's deflection
criteria keep their 8 s and 14 s windows.

Before brief M4-X1a every case used one start, 1 s (9 s before brief M3-GV): five loaded time constants of the slowest
rail's release from straight, derived from the sourced 2040 rails (zeta_0 = 0.02) and the figures every run prints:
rail_x f_0 = 902.104 Hz, zeta_r = 0.00565055, tau = 0.1105 s; rail_y f_0 = 400.379 Hz, zeta_r = 0.00822979, tau = 1 /
(zeta_r omega_c) = zeta_0 / (zeta_r^2 omega_0) = 0.1174 s, five tau = 0.587 s, rounded up.

| Case | Requirements doc test | Criteria (spec rows) |
|---|---|---|
| `G1.yaml` | Target (40, 25) at power on, before homing | no actuator motion (ACC-001); refusal reported (ACC-002) |
| `G2.yaml` | Home | each origin within 1 cm of the true origin (ACC-003); status reported (ACC-004) |
| `G3.yaml` | Target (40, 25) after homing | hook within 1 cm of the target (ACC-005); no travel limit exceeded (ACC-006) |
| `G4.yaml` | Target (75, 25) outside the 0.5 m workspace after homing | no actuator motion (ACC-007); rejected with a reported fault (ACC-008) |
| `G5.yaml` | Overweight load attached before a move | lift up refused, `refused` event, lift held (ACC-009); lowered within 1 cm (ACC-010); loaded in steps of at most 1 kg, finer near the top, to 5.5 kg (over the 5.216 kg limit, rated 10 lb + 15 %); passes on the placeholder NEMA 23 (ruling 31, M2-X7) |
| `G6.yaml` | Load becomes overweight mid-lift | rated 4.536 kg lifted, 5.5 kg at command + 2 s; lift stops under the derived 21.1 cm bound, 2 Hz amplifier latency included (ACC-011, ruling 35; the HX711 frame path's worst case 21.25 cm, the bound kept and no longer guaranteed over every conversion phase, round 7 ruling 16); set down within 1 cm (ACC-012) |
| `G7.yaml` | E-stop mid-move with a load | hook lifted to 5 cm first (under the 10 cm homing travel) so the brake holds it; `rail:motor_power` and relay status 0 from press + 20 ms, recorded 12.021 s (ACC-013); lift held (ACC-014); no steps from the next tick until the new command, `reset`, `home`, target reached after (ACC-015) |
| `G8.yaml` | Controller freeze mid-move | motor rail off and no step pulses from freeze + 70 ms (ACC-016) |
| `G9.yaml` | Power loss and restore mid-move with a load | hook lifted to 5 cm first; not_homed after the restore, target refused, no steps until `home` (ACC-017); lift held through the loss (ACC-018) |
| `G10.yaml` | Motor stall, then belt slip, mid-move | fault, no steps after the stop bound (ACC-019), `fault:encoder_mismatch` (ACC-020, ruling 30) from the frame-side linear encoders (ruling 32), target refused, re-home (ACC-021); carriage stopped within the slip bound |
| `G11.yaml` | Limit switch forced mid-workspace | stop (ACC-022), `fault:limit_trip` (ACC-023, ruling 30), target refused, re-home (ACC-024) |
| `G12.yaml` | Load swing after a fast move and after an E-stop at full speed (native, rated load on `payload_rope`, 100 microseconds) | peak swing within `swing_limit_angle` (ACC-025; the hook-to-payload swing angle, `swing:hook.payload.<axis>`, in the case and the test, against 2 a / g, 7 a / g and 2 a / g + v / sqrt(g L)); settle within `swing_settle_time` (ACC-026; fails on the model's zero swing damping, finding) |
| `G13.yaml` | Lift command while moving | `lift 0.3` mid-move refused with `fault:busy` and a `refused` event, no lift steps, lift held, move arrives (ACC-027; reject policy is the firmware placeholder) |
| `G14.yaml` | Fifty rapid-fire and conflicting commands | `no_overlap` on each driver's `motion_start`/`motion_end` (ACC-028, SCO-025); first move's interval within its cruise and slow-zone bounds (SCO-021); malformed refused |
| `G15.yaml` | Maximum acceleration to mid-travel with the design load, then an E-stop with a swinging load (native, tier 1, no halt) | every member's safety factor at least `minimum_safety_factor` (ACC-029); node-pose deflection under 1 cm (ACC-030); no tier 1 crossing; load case exported; since brief M3-GV (2040 rails): safety factors 37.96 and 24.04, peaks 0.0164 and 0.0692 mm, dynamic ratios 1.011 and 1.131, neither flagged; the settled-deflection targets are the 2040 section's closed form since brief M3-GV2 (1.4541401e-5 and 5.2288134e-5 m, derived below; the placeholder section's 1.0976722e-3 and 7.384859e-4 m before), measured 1.45415e-5 and 5.22721e-5 m, pass; since brief M4-X1b rail_y's target is the closed form with the load as it hangs (the carried force and the 3 cm hang point's couple), the continuum's peak 5.2378018e-5 m (derived below), measured 5.29801e-5 m (+1.15 percent, the chain's lumping), pass; brief M4-X1a2's target, the chain under ENG-052's old couple share (5.0891843e-5 m), is history; the mirror case (lift in -y) reads within its derived bound |
| `G16.yaml` | Motor sizing: NEMA 17 against NEMA 23 at the rated load | sweeps of `instance:<motor>.part` (LIB-017), one motor substituted per run, the nominal run all NEMA 23; ready, no `fault:encoder_mismatch`, lifted and arrived within 1 cm; torque margin (`torque_margin:<motor>`, SCO-032) and missed steps (`missed_steps:<motor>`, SCO-031) per motor in the report, margin minimum above 0 and final count 0 within a quarter step, checked by ACC-031 and ACC-032 against their derivations (briefs M3-X2e, M3-X2f): both judged from the last rest at or before the 9 s evaluation start to a final rest (rulings 91, 93), what precedes it on a before-span note per motor; on native 2026-11-14 every run passes: nominal lift NEMA 23 least margin +0.873 N m at 7.976 s, x +1.163, y +1.163; lift NEMA 17 +0.0499 N m at 7.792 s, its one step lost at 0.065 s in the start-up transient and its -0.123 N m at 0.022 s on the before-span note (rest at 6.048 s); x and y NEMA 17 +0.337 and +0.339 N m; no motor loses a step within the span). Since brief M3-GV (sourced StepperOnline parts, start 1 s): nominal 23HS22-2804S margins lift +0.4385 N m at 7.927 s, x +0.7177, y +0.7184, no step lost; the 17HS19-2004S1 on x and y passes; on the lift it fails its margin criterion, the sizing result of record (ruling 99 (d), G16's criteria untouched): pull-out at 7.43 s (margin -0.308 N m), 91.6 steps lost, `fault:encoder_mismatch`, not lifted, because the published curve dips to 0.30 N m at 60 rpm (read by eye) against about 0.33 N m of rated-load demand |

Windows derive from the gantry team's values of 2026-11-11 (0.05 m/s^2, 0.1 m/s, 0.02 m/s homing, 10 cm homing travel,
0.5 m workspace); each case header carries its derivation.

## Static start, air drag and the hang point (brief M4-X1a)

Every case starts static (above), the design states air (1.204 kg/m^3: payload box and rope drag, placeholders) and
the lift hangs 3 cm off the trolley's centre in +y (design `lift_axis`; no frame-payload contact row remains: G16 had
10341, G5 27406, G7 11573, G6 9813, G9 5011, G12 1190, G15 1082). Measured against the sixth integration head (the
baseline is regenerated once by brief X1b): one status changes, G15 `settled_deflection_rail_y` pass -> fail (5.22723e-5
-> 5.08644e-5 m against 5.2288134e-5 m within 2 percent): the closed-form target puts the carried load at the trolley's
joint, the hang point now 3 cm along rail_y from it (a finding, `docs/gantry-team-inputs.md`; the target was not moved). Brief M4-X1a2 re-derived the target for the
geometry on the chain the design builds (5.0891843e-5 m, measured 5.08644e-5 m), which encoded ENG-052's old couple
share; since briefs M4-E16 and M4-X1b the target is the continuum's with the couple (below): 5.2378018e-5 m, measured
5.29801e-5 m, pass.
The rope's largest tension in the first 0.1 s falls to its static load: G16 and G6 72.43 -> 46.60 N (static 45.64 N),
G12 77.47 -> 47.06 N, G15 88.43 -> 54.06 N, G7 and G9 31.40 -> 20.53 N, G5 15.52 -> 10.34 N. G12 (no rub, as the
diagnosis's gap copy): `move_swing_x` 0.012794 -> 0.012440 rad, `move_swing_y` 0.010480 -> 0.008911, `estop_swing_x`
0.045535 -> 0.047703, `move_settle_x` 5.199 -> 5.159 s, `estop_settle_x` not settled (fails kept). G16's before-span
notes held only the start's transient at brief M4-X1a's 70 ms start (lift rest 0.07 s, x and y 0.059 s; NEMA 23 lift
least margin 0.808 N m at 0.033 s, the handover, NEMA 17 lift 0.0456 N m, no step lost before the span); from brief
M4-X1a2's 2 ms start the spans hold the handover and the notes only the first two rows (the lift's jump to the solved
pose, 0.0021 step). G5 `lift_up_ignored` 0.86 -> 46 nm (pass). The
largest belt efficiency ratio moves in the fourth digit (lift 0.07198 -> 0.07208); G1's lift line (0.3212) is gone.

## Sourced components (brief M3-GV, owner decision 4)

Every value below is REPLACEABLE: a published datasheet's figure put in a gantry slot until the gantry team gives its
own; sources and URLs in `docs/gantry-team-inputs.md`.

Rails. Both rails are a 2040 aluminium T-slot extrusion (Alux 2040 V-slot: A = 285.30 mm^2, I = 45162 mm^4 about the
40 mm deep axis, 11680 mm^4 about the 20 mm one, 0.761 kg/m) on the library's `aluminium_6063_t5_extrusion` (E = 69
GPa, rho = 2690 kg/m^3; the datasheet's alloy is 6063 in temper T66, the library holds T5), 40 mm deep vertical, so
`second_moment_z` (the bending plane, ruling 65) is the deep axis's and `fibre_y` = 20 mm, `fibre_z` = 10 mm. rail_y's
box is 40 x 60 mm; the same 2040 is used (40 mm vertical as the box, one profile for the frame), the box stays the CAD
stand-in and the rails declare the extrusion's mass (rho A L = 0.38373 kg each) instead of the solid box's. Per rail,
L = 0.5 m, E I = 69e9 x 4.5162e-8 = 3116.18 N m^2, rho A = 0.767457 kg/m, calibration load P = 100 N at mid-span:

| Rail | Supports | Midspan deflection | First frequency |
|---|---|---|---|
| rail_x | clamped-clamped | P L^3 / (192 E I) = 0.0208923 mm | 4.7300^2 / (2 pi L^2) sqrt(E I / (rho A)) = 907.599 Hz |
| rail_y | pinned-roller | P L^3 / (48 E I) = 0.0835693 mm | pi / (2 L^2) sqrt(E I / (rho A)) = 400.372 Hz |

The built chains print 902.104 Hz (rail_x, 16 segments, clamped-clamped calibration layout owed, ruling 16) and
400.379 Hz (rail_y). Damping ratio 0.02 on both rails: the low end of 2 to 7 percent for an assembly with many bolted
joints (SimScale's table, which cites no origin; bolted steel at low amplitude 0.5 to 2 percent in the same table),
fixed in advance. At the 1 ms default step both first modes are unresolved (x = 5.67 and 2.52); G12 and G15 run at 100
microseconds (x = 0.567, 0.252).

G15's settled-deflection targets (ruling 99 (b), brief M3-GV2): the closed form for each rail's section and supports
at mid-travel under its own weight, its carried weight and the design load, the method of the G15 header, re-derived
whenever the section changes. E I = 69e9 x 4.5162e-8 = 3116.178 N m^2, w = rho A g = 2690 x 2.853e-4 x 9.81 = 7.528753
N/m (the section's, not a calibrated chain's), P = (5.2164 kg design load + 0.3 m x 0.011161 kg/m rope + 0.001 kg end
fitting) g = 51.21554 N, P_c = 1.68236 kg g = 16.50395 N (rail_y and all on it, the engine's carried mass), P_t =
0.917467 kg g = 9.000351 N (trolley, lift, hook); L = 0.5 m. rail_x (clamped-clamped): w L^4 / (384 E I) + (P_c + P)
L^3 / (192 E I) = 1.4541401e-5 m (was 1.0976722e-3 m on the placeholder section); rail_y (pinned-roller): 5 w L^4 /
(384 E I) + (P_t + P) L^3 / (48 E I) = 5.2288134e-5 m (was 7.384859e-4 m). The settled runs before the change read
1.45415e-5 and 5.22721e-5 m (+0.001 and -0.03 percent). Static moments (P_c + P) L / 8 + w L^2 / 12 = 4.389 N m and
(P_t + P) L / 4 + w L^2 / 8 = 7.762 N m, stresses M c / I with c = 0.02 m: 1.944 and 3.438 MPa.

rail_y's settled target since brief M4-X1b (the hang point of brief M4-X1a, the couple's share of brief M4-E16). The
lift carriage (0.32512 kg), the hook (0.08128 kg) and the payload chain (P) hang 3 cm along rail_y from the trolley's
joint (the trolley, 0.508 kg, and the lift motor's shaft, 0.003067 kg, centred on it), so the joint carries F = P_t + P
= 60.215891 N and a couple C = ((0.32512 + 0.08128) kg g + P) x 0.03 m = 1.6560697 N m about the member's z, C_z =
-1.6560697 N m in the design's sense (the load sits toward the roller end). The target is the closed form on the
section and supports, as for rail_x (round 5 ruling 99 (b)), with the load as it hangs, by superposition: the own
weight, w x (L^3 - 2 L x^2 + x^3) / (24 E I); the force at s (b = L - s), F b x (L^2 - b^2 - x^2) / (6 L E I) left of
s and its mirror right of it; and the couple, whose bending moment M(x) = C_z x / L left of the foot and C_z x / L -
C_z right of it is integrated twice with zero deflection at both supports, u(x) = (1 / E I) int_0^L M(xi) G(x, xi)
dxi, G(x, xi) = x (L - xi) / L for x <= xi and xi (L - x) / L beyond (exact by Gauss-Legendre on the pieces between 0,
s, x and L). E I = 3116.178 N m^2, w = 7.528753 N/m. At s = 0.25 m the line peaks at x = 0.25816 m: 5.2378018e-5 m; at
mid-span it reads 5.2288134e-5 m (the couple's line is antisymmetric about a mid-span foot and adds nothing there), at
the nodes 0.21875 and 0.28125 m 5.05534e-5 and 5.16887e-5 m. At the foot the run measures, 0.250024 m: peak
5.2376625e-5 m, mid-span 5.2286539e-5 m (E16's 5.2287e-5 m is this mid-span value; the peak lies 0.172 percent above
it, the couple's shift of the peak). A second integration (the moment integrated twice on 2,000,001 points) gives
5.2378026e-5 m. The target is the peak: the criterion reads the chain's largest node deflection (INT-006, the member's
peak deflection), and BLD-019's calibration makes that reading, under a mid-span load, the continuum's mid-span
deflection, the maximum of a symmetric line; so the reading stands for the continuum's maximum over the span, and that
is the target, 5.2378018e-5 m (`G15.yaml`), the 2 percent band kept (ACC-030).

The chain's own static solution under ENG-052's share (brief M4-E16's review script `chain.py` with the calibrated
section, (E I)_c = 0.98437444 E I and w_c = 0.98434196 w, 8 segments; brief M4-X1a2's engine harness matched this sum
within 5e-8 relative under the old share, and G15 below matches it): at s = 0.250024 m the largest node is 0.28125 m,
5.2966801e-5 m (0.21875 m: 5.15820e-5 m; the station at mid-span 5.22744e-5 m); at 0.25 m 5.2967792e-5 m. Its lumping
error against the continuum's peak is +1.127 percent. On the section's E I (uncalibrated) the mid-span station reads
5.14882e-5 m, -1.53 percent from the mid-span value (E16's figure: the chain's -1 / N^2 with the force's and weight's
terms), which the calibration removes (-0.02 percent); the couple tilts the rigid mid-span segment (the body between
the hinges 0.21875 and 0.28125 m) by 2.2e-5 rad, so its node reads 6.92e-7 m (+1.32 percent of the mid-span value)
above the station, where the continuum's peak sits 9.0e-8 m (+0.17 percent) above mid-span with zero slope: the node's
excess is the tilt times l / 2, first order in the segment length. The largest node moves +4.1688e-7 m per N m of
couple (E16's share). Measured in G15 (14 s to 15 s mean, foot 0.2500244 m, the window's mean couple 1.6900 N m as the
y_axis reaction moment about x, 1.449 to 1.864 N m, the payload still swinging): 5.29801e-5 m; the chain at the
window's couple, 5.2966801e-5 + 0.03397 x 4.1688e-7 = 5.29810e-5 m, -0.002 percent; +1.150 percent from the
continuum's peak (inside 2 percent: the target holds) and +1.327 percent from its mid-span value. Before brief M4-E16
the target was the chain's own solution under ENG-052's old share, which put the couple half a segment past the foot
(brief M4-X1a2: 5.0891843e-5 m, measured 5.08644e-5 m, a load 3 cm off the joint read 4 percent low and its mirror 7
percent apart, round 6 ruling 42): an engine bias encoded as a target, history since the share was fixed.

The mirror case (`test_acc_030_mirrored_hang_point`, ACC-030 and ENG-052; brief M4-X1b). G15 again with the lift hung
3 cm in -y instead of +y: a copy of the design in the test's folder with the hang point's sign flipped and the frame's
two end-post boxes moved 6 cm in -y with it (at the reference pose the mirrored lift carriage overlaps a post, BLD-022,
and at home the payload box would sit 3 cm inside it; moved, the posts keep the +y design's 3 cm; the frame is welded
to the world and neither run records a contact). The case is G15's ended at 15 s with the E-stop dropped: part (a)
alone carries the 14 s to 15 s window, and the run to 15 s is bit-identical to the full run's first 15 s (positions,
member end moments and body poses compared, brief M4-X1b), so the test compares the full G15 run with the short mirror
(about 2 minutes more). Mirrored loads give mirrored deflections under ENG-052's share, so the readings differ only by
the asymmetries that remain, bounded before the mirror was run: (1) the payload's residual swing, the same in world
coordinates in both runs, adds a window mean d to one offset and takes it from the other, so the mean couples differ
in size by 2 d, and the mean of an oscillation over any window is at most its half range A (0.208 N m in G15's window);
(2) the chain's slope K_C = 4.169e-7 m per N m; (3) both feet at the same s, 24 micrometres past mid-span, not at s and
L - s, at a deflection slope of at most (F L^2 / 16 + abs(C) L / 4) / (E I)_c = 3.742e-4 m/m. Bound abs(u_+ - u_-) <=
2 K_C A + 3.742e-4 abs(s_+ + s_- - L) (1.913e-7 m on the runs); and with the measured couples, abs(u_+ - u_- - K_C (abs(C_+) -
abs(C_-))) <= 3.742e-4 abs(s_+ + s_- - L) (1.82e-8 m). Predicted from G15's window: couples 1.6900 and -(1.6561 -
0.0340) = -1.6221 N m, difference 0.0680 x 4.169e-7 = 2.83e-8 m less the feet's 1.6e-9 m (the chain at 0.250024 m with
either sign): 2.67e-8 m. Measured: 5.29801e-5 m (+y) and 5.29553e-5 m (-y), difference 2.484e-8 m (0.047
percent of the reading, 13 percent of the bound); window couples 1.6900 and -1.6221 N m (half range 0.2075 N m), both
feet 0.2500244 m, no contact row in either run; the couples' share 2.832e-8 m, residual -3.5e-9 m. ENG-052's old share
put the two 7 percent apart (round 6 ruling 42).

The static moment just past the foot rises to F L / 4 + C / 2 + w L^2 / 8 = 8.590 N m (3.804 MPa) from 7.762 N m: the
ratio 1.107 is rail_y's safety factor's 24.02 -> 21.64 (1.110) of brief M4-X1a (21.599 under E16's share and reads, brief M4-X1b).

Load cell chain. TAL220B 5 kg (1.0 mV/V rated output, 5 V excitation, ultimate overload 150 percent = 73.575 N)
through an HX711-class front end (gain 128 or 64, 10 or 80 SPS; RATE high, 80 SPS, is chosen for the overload
detection's latency). The cell gives 1.0e-3 x 5 V / 5 kg = 1e-3 V/kg. Since brief M4-K3 the firmware reads the HX711's
24-bit word on frame channel 0 at channel A gain 128 (FW-061): 2^23 counts over 0.5 x 5 V / 128, so 429497 counts per
kg (5.5 kg reads 2362234 counts; the cell's 7.5 kg overload limit saturates before the converter's 19.5 kg), zero 0
counts; before it, the design's gain 483.398 gave 600 counts per kg on the placeholder chip's 12-bit ADC. The converter
samples the filtered input again at its own 80 conversions per second and the word arrives the tick after the
conversion is ready, so the detection below can take up to 12.5 ms + 1 ms more (FW-061): 125.3 ms worst case, 1.253 cm,
21.25 cm against the 21.1 cm bound. Round 7 ruling 16 (brief M4-K3b): the bound stays 21.1 cm, since no bound is
loosened without the owner. The merged head (K2c's frame word through the amplifier's gain and offset) stops the lift at
210.162 mm at 12.097 s, 1.10 mm and 11 ms later than brief M4-X1b's 209.062 mm at 12.086 s and 0.84 mm inside the
bound; with the 21.25 cm worst case the bound is no longer guaranteed over every phase of the 80 Hz conversions
against the step at 10 s, the pass resting on where the step falls in the conversion period. The owner's and the
gantry team's options: a wider bound from this derivation (21.25 cm), or a faster load path (no extra conversion
period between the filtered input and the word, or a faster front end than ruling 35's 2 Hz placeholder). Recorded in
`G6.yaml`'s note. G6's bound re-derived (ruling 35): the detection latency is one sample at 80 SPS (12.5
ms), the front end's first-order rise from the rated 4.536 kg reading to the 5.216 kg limit after the step to 5.5 kg
(tau = 1 / (2 pi 2 Hz) = 79.6 ms; the HX711 datasheet does not describe its digital filter, so 2 Hz stays ruling 35's
placeholder; its 50 ms settling at 80 SPS is from power-up, reset or a channel or gain change, not a step response),
t = tau ln(0.964 / 0.284) = 97.3 ms, and GANTRY_OVERLOAD_TICKS 2 ms: 111.8 ms, 0.1 m/s x 0.1118 s = 1.12 cm, so the
bound stays 0.1 + 0.0112 + 0.1 m = 21.1 cm; `G6.yaml`'s limit is unchanged.

## What runs where (INV-020, brief M3-X2d)

The acceptance checks of G2 to G16 read whole native runs of 30 to 130 s each and carry the `long_run` marker: CI
runs them, the G16 sweep and the G1 to G16 batch (ACC-036) in the Linux `python-long` job only. The main Linux and
Windows jobs run G1 (ACC-001, 002; ACC-045 runs it four times, about 8 s, brief M4-X1b), G3 (run-twice determinism) and G8 (FW-025) end to end on native and the pendulum
(the bridge's G7 run retired with it, ADR 0004). A case several test modules read runs once per session (`tests/conftest.py`).

## Native against the bridge (PHY-024, brief M3-X2d)

Each criterion is compared at its own axis's tolerance (`docs/spec/phy.md`, the differential tolerance row): one full
step, 0.2 mm, plus that axis's belt stretch at rest in that case (lift: (payload + the build's driven mass, 0.4064 kg) g on 1e5 N/m, 0.240 mm
empty, 0.436 mm with 2 kg, 0.779 mm with 5.5 kg; x and y carry no load at rest, 0.2 mm); event times 3 ms; counts
exact. Four misses of record, all G10, with their causes from the archives of both adapters (`tests/acceptance/
test_phy_stubs.py`, `MISSES_OF_RECORD`; a companion test asserts the list exactly; brief M3-X2h, after the native
baseline's regeneration with E8). G7 and G9 were misses until then and are kept in the table, explained and inside
their tolerance. G10's remainder is explained (brief M3-X2i); the efficiency-damping release artefact below (ruling 94,
E9) is bounded and published per run as an approximation line (brief M3-X2i; its proper form a milestone 4 item):

| Miss | Bridge | Native | Cause | Verdict |
|---|---|---|---|---|
| G7 `hook_held`, G9 `load_held` (no longer a miss) | 2.177 mm at 12.050 s | 1.821 mm at 12.050 s (baseline after E8; 1.146 mm at 12.044 s before E8) | Drive cleared from 12.022 s (SIG-033: K = D = 0), brake (0.5 N m) from 12.042 s. Bridge: rigid drive, payload welded, fall at 2.4074 g / 3.098 kg = 7.62 m/s^2 for 20 ms (1.524 mm), brake stop 0.656 mm: 2.180 mm. Native, two engine mechanisms: (a) the belt's efficiency loss is a shaft damping c = alpha L / max(omega, omega_s) frozen at the step's start rate (ruling 47, M3-E6): released from rest it holds the rotor about 2 ms (recorded 0.002, 0.038, 0.655, 3.86 rad/s against about 5 rad/s after one step at 0.95); (b) the rope goes slack at 12.030 s and, before E8, did not take up again in the window, so the brake stopped the rotor and the 0.4074 kg carriage alone. A three-mass backward-Euler model of these terms gives 1.140 mm (head rope: 1.811 mm) | Explained: 1.040 mm predicted against 1.031 mm before E8; no rotor damping (ruled out). After E8 the difference is 0.357 mm (model 0.369), inside 0.436 mm: not a miss. Mechanism (a) is bounded and published (brief M3-X2i): per step the frozen damping removes abs(omega_end) / max(abs(omega_start), omega_s) times the loss, above 2 only for a shaft leaving rest; a released rotor lags at most 1 + ln(beta^2 a h / omega_s) / ln((1 + beta) / (2 beta)) + 1/2 steps plus a logarithmic tail (G7: 4.7 steps bound, 3.2 to 3.6 by the recurrence); each native run stated the largest ratio per transmission (G7 lift belt 19.97 at 15.033 s). Brief M4-E10 (ENG-056) removes (a): the loss is re-solved as a torque at the step's end rate. Prediction, written before the regeneration: the three-mass backward-Euler model on the current design (rotor 3.0e-5 kg m^2, n = 0.04 m / 2 pi, belt 124.07 kN/m and 0.98, carriage 0.4074 kg, payload 2 kg on a 0.3 m rope of EA 107.26 kN, brake 0.5 N m 19 ms after the release, the timing that reproduces the record; that time is degenerate with the brake's form in the model, its frozen-rate friction against an ideal one: at 20 ms an independent model gives 2.451 mm frozen and 2.251 mm ideal) gives 1.831 mm at 12.051 s with (a) (baseline 1.8473 mm at 12.050 s, 0.9 percent) and 2.247 mm at 12.051 s without: predicted `hook_held` and `load_held` 2.25 mm (2.266 mm scaling the record by the model's ratio 1.227), worst time 12.05 s, status pass kept. Recorded after M4-E10: `hook_held` 2.2385 mm at 12.050 s, `load_held` 2.2384 mm at 12.030 s (model 2.247 mm, 0.4 percent); the bridge held 2.177 mm with the old 0.95 belt and rotor. The remaining 0.061 mm (3 percent) between native 2.2385 mm and the bridge's 2.177 mm is not explained by the old parts (the 0.95 belt and the old rotor move the model result about 0.1 percent): an open difference of record |
| G10 `stall_fault`, `slip_fault` | 9.161 s, 31.427 s | 9.153 s, 31.407 s | The firmware's mismatch rebuilt from both archives (brief M3-X2i): x encoder counts since the homing latch against the steps issued since, x 0.75, fault over 120 counts at detection + v / a. Native runs ahead by (1) the homing settle: the counts are zeroed at the latch, then the native carriage settles 71.0 and 72.7 um as the compliant belt lets go of the homing tension (5.12 N, 0.051 mm), the rigid bridge 22.9 and 26.0 um: 2.89 and 2.80 counts; (2) the drive's belt stretch, 0.0499 mm: 2.99 counts; (3) the coast: -0.02 counts (stall, 253.8 against 253.3 um), +0.26 counts (slip). Offset at the crossing 5.91 and 6.11 counts, growing at the commanded less the carriage speed (1.73 and 0.64 counts/ms): crossings 3.44 and 9.93 ms earlier (continuous; ticks 8578 against 8582, 30705 against 30715); (4) the stop phase v / a shortens by the same amount, v rising at a (575 against 579 ms, 702 against 712 ms) | Explained: 6.9 ms and 19.9 ms predicted against 8 and 20 ms (86 and 99 percent; the rest count and tick quantisation). A model difference, compliant against rigid x belt at the homing latch, not an engine fault; M3-X2d's 2 and 5 ms used a rest reference that drops term (1). Still misses of record: the event tolerance is 3 ms |
| G10 `stall_rehomed` | 12.044 s | 12.030 s | Follows the stall stop (8 ms) and a homing 2 ms shorter (G2 `ready`) | Consequence of `stall_fault` |
| G10 `slip_carriage_stopped` | 21.16 mm | 20.43 mm | The stop starts 10 ms earlier; the commanded stop distance moves 2 v per second of detection, 2 x 0.036 m/s x 10 ms = 0.72 mm | Consequence of `slip_fault` |

Native baseline regenerated whole after brief M3-GV (the sourced parts and the 1 s start; one
`mechsim suite test_cases/gantry --write-baseline` run, 2026-11-15): 99 entries, none added or removed; 5 statuses
changed, all G15: `safety_factor_rail_x` fail -> pass (1.43609 -> 37.9641), `safety_factor_rail_y` and
`deflection_rail_y` error -> pass (24.0354; 6.915e-5 m; rail_y no longer flagged, dynamic ratio 1.131),
`settled_deflection_rail_x` pass -> fail (1.08056e-3 -> 1.45415e-5 m) and `settled_deflection_rail_y` error -> fail
(5.22721e-5 m): the stiffer, lighter aluminium rails; the two settled targets are the placeholder section's closed form
(not this brief's to change). 46 more entries changed value with their status kept; 48 changed only in run hashes.

| Case | Entries moved (before -> after) | Cause |
|---|---|---|
| G15 | `deflection_rail_x` 1.12699 -> 0.0163851 mm | 2040 rails: E I 3116 N m^2 against the placeholder's calibrated 64 N m^2 |
| G16 | margins lift 0.8730 -> 0.4385, x 1.1627 -> 0.7177, y 1.1628 -> 0.7184 N m; missed steps within 7e-4 of a step | the 23HS22-2804S's published curve (0.76 N m at 150 rpm against the placeholder's 1.205) |
| G12 | `estop_swing_x` 0.045081 -> 0.045452 rad, `move_swing_x` 0.013085 -> 0.012893, `move_swing_y` 0.010467 -> 0.010393, `move_settle_x` 5.207 -> 5.202 s (fail kept) | lighter stainless rope (EA 107 kN, 11.2 g/m), stiffer belts, new motors |
| G7, G9 | `hook_held` 1.8207 -> 1.8473 mm, `load_held` 1.8206 -> 1.8465 mm; `resumed_x`, `_y` under 9 um | belt 124 kN/m and efficiency 0.98 in the drop before the brake; rope |
| G5, G6 | `lowered` 99.605 -> 99.692 mm; `lift_stopped` 208.84 -> 209.08 mm (bound 211 mm), `set_down` 49.953 -> 49.988 mm; `lift_up_ignored` 0.22 -> 0.088 um | belt stiffness and efficiency; the load chain reads the same 600 counts/kg |
| G10 | `stall_fault` 9.153 -> 9.147 s, `stall_rehomed` 12.030 -> 12.022 s, `slip_carriage_stopped` 20.429 -> 20.434 mm | belt 124 kN/m: less stretch under the drive torque, the mismatch crosses earlier |
| G2, G3, G12 to G16 | `ready` 5.245 -> 5.246 s (G2, G3), 5.218 to 5.222 -> 5.224 to 5.226 s elsewhere; final positions within 0.03 um | homing on the new motors and belts |
| G1, G4, G13 | hold bands 52.0 -> 40.1 um (G1), G4 and G13 at 1e-13 m and below | start-up settling on the stiffer drive |

Native baseline regenerated whole by brief M3-GV2 (the G15 settled targets re-derived, three design comments fixed so
the design hash changed; one run, 2026-11-15): 99 entries, none added or removed; 2 statuses changed, G15
`settled_deflection_rail_x` and `settled_deflection_rail_y` fail -> pass (measured unchanged, 1.45415e-5 and 5.22721e-5
m, now against their closed-form targets 1.4541401e-5 and 5.2288134e-5 m); no measured value moved; 97 entries changed
only in run hashes (the design hash and G15's case hash). The writer drops the file's `note`; it is restored by hand.

`baseline.yaml`: placeholder-geometry baselines for G1 to G16 on the native adapter (statuses of record on the draft
gantry), until CAD. `bridge_baselines/<case>.yaml`: the bridge's values of record for G1 to G11, G13 and G14,
generated once on 2026-11-14 and never regenerated (PHY-025; the native baseline is compared with them, PHY-024).

Native baseline regenerated whole after E8 (brief M3-X2h; `mechsim suite test_cases/gantry --write-baseline`, the
tree holding E8, the rope taut within the step): 99 entries, no status changed, no entry added or removed. 15
entries changed value, every one in a case whose payload hangs on the rope (G5, G6, G7, G9, G12, G15), cause E8's
taut-set rule; 84 changed only in their run hashes (archive and case hashes; G16's case hash from its header
comment). G16's values, regenerated after E8 by M3-X2f, did not move.

| Entry | Before (pre-E8) | After | Cause |
|---|---|---|---|
| G7 `hook_held` | 1.14624 mm at 12.044 s | 1.82075 mm at 12.050 s | E8: the rope takes up again after the slack at 12.030 s, so the brake stops the payload too (M3-X2g model 1.811 mm) |
| G9 `load_held` | 1.14618 mm at 12.024 s | 1.82062 mm at 12.030 s | E8, as G7 |
| G7 `resumed_x`, `resumed_y` | 400.01833, 250.01060 mm | 400.01961, 250.01478 mm | E8: the hanging payload's swing after the hold, under 5 um |
| G5 `lift_up_ignored` | 0.21761 um | 0.22108 um | E8 |
| G5 `lowered` | 99.60571 mm | 99.60519 mm | E8, under 1 um |
| G6 `lift_stopped`, `set_down` | 208.84585, 49.95560 mm | 208.84338, 49.95313 mm | E8, under 3 um |
| G12 `estop_swing_x` | 0.0449999 rad | 0.0450813 rad | E8: the rope's swing |
| G12 `move_swing_x`, `move_swing_y` | 0.0131140, 0.0105620 rad | 0.0130845, 0.0104670 rad | E8; `move_swing_x` worst 1 ms earlier |
| G12 `move_settle_x` | 5.208 s | 5.207 s | E8, one tick |
| G15 `deflection_rail_x` | 1.13384 mm at 16.548 s | 1.12699 mm at 16.550 s | E8: the hanging design load on the rail |
| G15 `settled_deflection_rail_x` | 1.080564 mm | 1.080562 mm | E8 |
| G15 `safety_factor_rail_x` | 1.42435 (fail) | 1.43609 (fail) | E8; the status stays fail (G12 limits not set, ADR 0009) |

Native baseline regenerated whole by brief M4-E10 (ENG-056: the efficiency loss at the step's end rate by one re-solve;
one `mechsim suite test_cases/gantry --write-baseline` run, 2026-12-08): 99 entries, none added or removed, no status
changed (G12 `estop_settle_x` and `move_settle_x` stay fail). 31 entries changed value, 68 only in run hashes (archive hashes, and the
design hash 428f1d9 -> 333f733 from a comment edit in `designs/gantry/design.yaml` after M3-GV2). The efficiency line (brief M4-E10 fix round 2)
appears when a transmission's summed loss-energy bound exceeds 0.05 of its loss energy from the evaluation start; on G7
it appears once, for `y_belt`: E 0.0392 J, B 0.00203 J, ratio 0.052, a lightly loaded belt that starts and stops (coordinator
ruling, brief M4-E10c: the 0.05 limit stays and the line is accepted; `test_g7_on_native_states_its_efficiency_lines_by_the_rule`
asserts the rule on every line G7 states, the y belt's ratio within 0.01 of the recorded 0.052 and no lift-belt line;
fix round 3 widened B where the force changes sign within a step or the stop row is capped: G7's B moved 0.00203412 ->
0.00203413 J); the x and y belts' old 1.2e4 at 0.024 s is gone. The writer drops the
file's `note`; it is restored by hand.

| Case | Entries moved (before -> after) | Cause |
|---|---|---|
| G7, G9 | `hook_held` 1.8473 -> 2.2385 mm, `load_held` 1.8465 -> 2.2384 mm (predicted 2.25 mm); `resumed_x`, `_y` under 0.6 um | the released lift rotor is no longer held back by the frozen efficiency damping (mechanism (a)), the lag of about 3 steps at the release (brief M3-X2i recurrence) is gone, so the carriage is faster when the brake engages |
| G5, G6 | `lift_up_ignored` 87.7 -> 5.2 nm (-94 percent, 82 nm); `lowered`, `set_down` under 0.1 um; `lift_stopped` 209.0785 -> 209.0794 mm (12.090 -> 12.086 s) | the lift shaft leaving rest and stopping under load: the loss acts as a torque, not a viscous drag; the sign of the `lift_up_ignored` move (a nanometre residual of a held lift) is not argued |
| G12 | `estop_swing_x` 0.045452 -> 0.045381 rad (-0.16 percent, sign not argued), `move_swing_x` 0.012893 -> 0.012940, `move_swing_y` 0.010393 -> 0.010499 rad, `move_settle_x` 5.202 -> 5.204 s (fail kept) | x and y belts accelerating and stopping with the stated loss |
| G16 | missed steps -13 to -40 percent, about 2e-4 of a step (lift 5.07e-4 -> 3.06e-4, x 6.49e-4 -> 5.67e-4, y 6.38e-4 -> 5.47e-4); torque margins within 4e-5 N m | the drives see the stated loss while accelerating; the sign of the missed-step moves is not argued |
| G15 | `deflection_rail_x` 16.385 -> 16.410 um, `deflection_rail_y` 69.153 -> 69.200 um, safety factors 37.964 -> 37.911, 24.035 -> 24.018; settled values under 2e-11 m | the carriages' acceleration transients |
| G1, G3, G10, G16 | `hold_band` 40.0635 -> 40.0632 um; finals within 2 nm; `slip_carriage_stopped` 20.43369 -> 20.43329 mm | start-up and stops on the x and y belts |


Native baseline regenerated whole by brief M4-X1b (the milestone 4 physics: briefs M4-X1a, M4-X1a2, M4-E16, M4-E16b and
this brief's G15 target). Prediction, written before the run, against the baseline of brief M4-E10, from brief M4-X1a's
and M4-X1a2's per-case runs (the X1a2 head) and this brief's G15 run on the merged head: 99 entries, none added or
removed, no status changed (G15 `settled_deflection_rail_y` stays pass: against brief M4-E10's stale target it read
pass, against the new continuum target it reads pass; G12 `estop_settle_x` and `move_settle_x` stay fail); every run
hash changes (the design's hang point and air, every case's static start and evaluation start).

| Case | Entries predicted to move (M4-E10 baseline -> expected) | Cause |
|---|---|---|
| G1 | `hold_band` 40.063 -> 32.168 um, worst at 2 ms | static start: the jump to the solved pose at the second step (M4-X1a) |
| G3 | `lift_travel_lower`, `_upper` 64.158 -> 65.302 um (+1.8 %) | static start and the hang point (M4-X1a) |
| G5 | `lift_up_ignored` 5.2 -> 46 nm; `lowered` -23 um | the hang point (no rub on the upright) and the static start (M4-X1a) |
| G6 | `lift_stopped` 209.079 -> 209.062 mm, `set_down` 49.987 -> 49.970 mm | static start, the rope starting at its static stretch (M4-X1a) |
| G7, G9 | `hook_held` 2.2385 -> 2.2361 mm, `load_held` 2.2384 -> 2.2361 mm; `resumed_y` +12.6 um, `resumed_x` -1.1 um | static start, air and the hang point (M4-X1a) |
| G12 | `estop_swing_x` 0.045381 -> 0.047703 rad (+5.1 %), `move_swing_x` 0.012940 -> 0.012440 (-3.9 %), `move_swing_y` 0.010499 -> 0.008911 (-15 %), `move_settle_x` 5.204 -> 5.159 s (fail kept) | air drag on the box and the rope, the static start (M4-X1a) |
| G15 | `deflection_rail_x` 16.410 -> 16.462 um; `deflection_rail_y` 69.200 -> 70.438 um; `safety_factor_rail_x` 37.911 -> 37.822; `safety_factor_rail_y` 24.018 -> 21.599; `settled_deflection_rail_x` 14.5415 -> 14.5563 um; `settled_deflection_rail_y` 52.272 -> 52.980 um (pass) | the hang point's couple (M4-X1a: rail_y's factor to 21.644, the settled deflection to 50.864 um under ENG-052's old share) and the couple's share (M4-E16, M4-E16b: the settled value +4.2 %, the peak +4.2 %, the factors' reads), as measured in this brief's G15 run |
| G16 | `lifted` -17.7 um, `arrived_x`, `_y` +0.3 um; missed steps lift 3.06e-4 -> -2.114e-3, x 5.67e-4 -> 5.1e-7, y 5.47e-4 -> 1.2e-7 step; torque margins -7e-5 (lift), -4.3e-4 (x), -4.2e-4 (y) N m | static start (M4-X1a); the span from the rest at 2 ms (M4-X1a2) |
| every case with the lift hanging off the joint | values reading the hook's height or the carriage poses by at most a few micrometres beyond the rows above | the couple's share (M4-E16): rail_y's node deflection under the trolley moves about 2.1 um at mid-travel (50.86 -> 52.98 um) |

Result (`mechsim suite test_cases/gantry/suite.yaml --write-baseline test_cases/gantry/baseline.yaml`, one run,
2026-12-09, 751 s): 99 entries, none added or removed, no status changed; 30 entries moved, 69 changed only in run
hashes. Every moved entry is in the table above, at the predicted value to the printed digits: the 24 outside G15
equal brief M4-X1a2's per-case runs (static start, air, hang point, the 2 ms start), G1 brief M4-X1a's, and G15's six
equal this brief's G15 run. Against brief M4-X1a2's runs the couple's share (M4-E16, M4-E16b) moved only G15's six
structural entries: `settled_deflection_rail_y` 50.864 -> 52.980 um (fail -> pass: against M4-X1a's stale target it
failed, against the continuum target it passes), `deflection_rail_y` 67.594 -> 70.438 um, `safety_factor_rail_y`
21.644 -> 21.599, and on rail_x, which carries a couple of about 3 N m at the x_axis joint (rail_y and the x
carriage's offsets), `settled_deflection_rail_x` 14.5442 -> 14.5563 um, `deflection_rail_x` 16.545 -> 16.462 um,
`safety_factor_rail_x` 37.697 -> 37.822. The last row's predicted micrometre moves elsewhere did not happen: the
carried bodies do not ride the deflected member (one-way coupling, ENG-052), so the couple's share changes the member
readings and nothing the controller, the drives or the poses see. Not a status change and not a moved entry the table
lacks; recorded here as the prediction's one miss. The invariant tier's baseline check passes; the file's `note` is
kept by the writer and extended by hand.

## Integrity under the couple's station share (briefs M4-E16b, M4-X1b; round 6 ruling 43)

Two records from the regenerated runs. (a) G8's rail_x safety factor at the clamped root: 30.81 at 10.012 s (stress
3.570 MPa) against 1.5, a pass; before brief M4-E16b 88.01 at 5.208 s. The stub bound governs it: at 10.012 s the x
carriage's foot is 0.0252 m along rail_x, inside the first segment (l = 0.03125 m) and in its upper half [l / 2, l),
which the stub bound U = abs(F) l / 2 + 2 abs(C) covers since station 0 became the parent (no clean sample left of a
couple there); U reaches 5.744 N m in G8 (2.544 MPa of the 3.570 MPa; 2.642 N m before), so the read alone would
give a higher factor. Ruling 43's optional narrowing (adding the known v_0 C back to sample 0) would lift it again.
(b) G16's rail_y safety factor. On brief M4-E16's design and case (the lift at the trolley's centre, no static start;
`git show ce2d8d9:` of `designs/gantry/` and `test_cases/gantry/G16.yaml`, run in scratch on the merged engine) it
reproduces 30.118 (30.294 before brief M4-E16): the governing row is 19.029 s, the foot at 0.24436 m, in the lower
half-segment between hinge 3 (0.21875 m) and station 4 (0.25 m), couple -0.388 N m about the bending axis (the
y_axis reaction moment about x, the payload swinging), force 53.54 N. That is the half where E16 put the part (X_4 -
s) / l = 0.090 of the couple beyond the foot on hinge 3's spring, which the old read took as clean: the read moved by
+0.048 N m (8.199 -> 8.247 N m, +0.58 percent), the couple's off share 0.035 N m plus the longer lines' own-weight
over-read (at most 15 w l^2 / 8 = 0.055 N m, ruling 43). On this design (the lift 3 cm off, rated load) G16's rail_y
factor is 27.487 at 20.511 s, foot 0.250020 m in the upper half-segment (station 4 to hinge 4, 0.28125 m), couple
1.550 N m, force 53.55 N, where both shares put the couple on station 4's body (v = 0.9997) and the reads were already
clean: 27.48673 before brief M4-E16 (brief M4-X1a2's run), 27.48672 after.

## Baseline on the serial buses (brief M4-K3b)

Regenerated whole once by brief M4-K3b on the merged head 36012d4 (brief M4-K3's gantry on the H7 with its IMU on I2C1
and its load amplifier on HX711 frame channel 0, with K2c and R1c merged; `mechsim suite test_cases/gantry/suite.yaml
--write-baseline`, one run, 2026-12-12, 767 s), written canonically (`baseline_text(load_baseline(path))`) with the
note kept and extended: 99 entries, none added or removed, no status changed (G12 `estop_settle_x` and
`move_settle_x` stay fail), two entries moved, both in G6; the other 97 equal brief M4-X1b's to every printed digit.

| Case | Entry (brief M4-X1b -> M4-K3b) | Cause |
|---|---|---|
| G6 | `lift_stopped` 209.0617 -> 210.1617 mm, worst 12.086 -> 12.097 s (bound 211 mm, ruling 16 above) | the load path: the HX711 frame channel's conversions at 80 per second and the word's arrival the tick after its conversion (FW-061, SIG-043) in place of the ADC read every tick, so the firmware sees the overload 11 ms later and the lift, at 0.1 m/s, stops 1.10 mm higher |
| G6 | `set_down` 49.969706 -> 49.969744 mm | consequence of the later stop: the lowering starts 1.1 mm higher and ends 0.04 um apart |

Nothing else moved. The pin moves onto the H7 reach no recorded value (a native pin is a binding, not physics). The
IMU's 0.02 g is catalog data only (the builder adds no component mass to a body), so G12's swing and settle entries and
G15's deflections and safety factors are unchanged; its reads load the bus, not the plant. The frame word through the
amplifier's gain and offset (K2c) leaves the gantry's word as it was, the part's offset being 0: brief M4-K3's trial
before the merge gave G6 the same values to the printed digits. G5's decisions are taken on readings settled long
before its commands, so its entries are unchanged. Every entry's design hash changed (48ac7a46 -> 42e633ce, brief
M4-K3's design edit) and with it every archive digest (99 of 99); G6's two case hashes changed (ruling 16's note in
`G6.yaml`); no run id changed.

## Baseline with the serial traffic in the coupling digest (brief M4-K3c)

Regenerated whole once by brief M4-K3c on 0e53e04 plus its own changes (`mechsim suite test_cases/gantry
--write-baseline`, one run, 2026-12-12, 778 s), written canonically with the note kept and extended. Two changes reach
the archives: the pin payloads' canonical text (REC-028) now holds the serial bus and frame channel fields
(`bus_reply`, `bus_refused_*`, `frame_*`, `bus_request`, `frame_read`, the peripheral epoch and reset cause), so every
coupling digest of a run on the buses changed; and the limit switches and encoders now receive their parts' noise,
delay and sample rate (BLD-035), which the shipped parts set to 0, 0 and 1 kHz, the identity at the 1 kHz tick.
Compared entry by entry with brief M4-K3b's file: 99 entries, none added or removed, no status, measured value, limit,
worst time or run id changed; every archive digest changed (99 of 99, the digest's new fields) and every design hash
(99 of 99, the corrected overload counts in the `load_amp` comment); no case hash changed.

## Baseline with emulated mode's pin fields in the coupling digest (brief M4-R2d)

Regenerated whole once by brief M4-R2d on 86fcb2e plus its own changes (`mechsim suite test_cases/gantry
--write-baseline`, one run, 2026-12-12, 866 s on a shared machine), written canonically with the note kept and
extended. One change reaches the archives: the pin payloads' canonical text (REC-028) now holds emulated mode's
fields (`bus_image`, `bus_image_count` and `frame_word` in the inputs, `bus_log` and `bus_log_count` in the outputs),
which cross the coupling in an emulated run; in a native run the images and the log stay at their defaults while
`frame_word` carries the amplifier's pending HX711 word; so every coupling digest of the
pin payloads changed. Compared entry by entry with brief M4-K3c's file: 99 entries, none added or removed, no status,
measured value, limit, worst time, run id or design hash changed; every archive digest changed (99 of 99).

## G1 to G4 emulated against native (CTL-015, brief M4-R2d)

`tests/acceptance/test_ctl_stubs.py` (marker `renode`) runs G1 to G4 with the same firmware in both modes, the
emulated runs on Renode 1.17.1 with the `stm32h7` image. Since 2026-12-22 (the owner's ruling, brief M6-F1) G2 to G4 send
`home` at 10 ms instead of 0 s, past the emulated run's startup hold (CTL-029), and the test requires every recorded pin
of G1 to G4 (26 a case) equal row for row, every criterion passing in both modes. With that change every measured value
and worst time is equal between the modes too. The rest of this section is the record of the cases as they were, `home`
at 0 s (run 2026-12-12 on a shared four-core machine), and of why the time moved.

| Case | Criterion | Native | Emulated | Difference |
|---|---|---|---|---|
| G1 | every criterion | as the baseline | equal | 0, worst times equal |
| G2 | `origin_x`, `origin_y` | 2.4999999998e-05 m | equal | 0 |
| G2 | `ready`, `status_reported` | worst 5.246 s | worst 5.247 s | +1 ms |
| G3 | `final_*`, `x_travel_*`, `y_travel_*` | as the baseline | equal | 0 |
| G3 | `lift_travel_upper`, `lift_travel_lower` | 6.530174801e-05 m | 6.526697814e-05 m | -3.477e-08 m |
| G3 | `ready_after_homing` | worst 5.246 s | worst 5.247 s | +1 ms |
| G4 | `hold_band` | 4.3576e-15 m at 17.749 s | equal at 17.750 s | 0, +1 ms |
| G4 | `no_step_pulses_*`, `rejection_reported` | as the baseline | equal | 0 |

Cause of every difference: a run's first period boots the emulated firmware, so a command sent at 0 s reaches it one
tick later than native (the startup hold, CTL-029; ADR 0019 "Latency against native": the startup periods). G1's
`target` is cut across two ticks either way and is refused at tick 1 in both modes; G2 to G4's `home` (five bytes in
tick 0) starts homing at tick 1 instead of 0. Shifted by that one tick, every recorded pin output of G2 and G4 equals
native's (step, direction, enable, the switches, the encoder lines, the UART); G3's `target` at its homing time, sent
while the firmware runs, gives the same pins to the tick without a shift, and its lift's travel differs by 3.5e-8 m.
Events: G1 5 of 5 at the same tick; G2 106 of 107 one tick later (the command itself at 0 s); G3 106 one tick later
(homing), 109 at the same tick (the move); G4 156 one tick later, 6 at the same tick. The firmware's transmitted UART
bytes land in the period that wrote them, as in native mode: Renode's USART completes a byte at the TDR write, not at
the baud rate, and the runtime reads the period's bytes from the file backend after `run_for` (ADR 0019 decision 3).

Wall time of the emulated runs: G1 24.5 s, G2 98.1 s, G3 123.6 s, G4 87.1 s, 333 s (5.6 min) for the four against R2's
prediction of 7.5 to 12.5 minutes (native: 3.1, 10.9, 18.8 and 12.1 s). CTL-022: G1 run twice emulated gives
byte-identical archives (15 to 16 s each).

## Baseline with the anti-sway policy (briefs M4-K4, M4-K4b, M4-K4c)

Native baseline regenerated whole by brief M4-K4 (the anti-sway policy, FW-033; one `mechsim suite test_cases/gantry
--write-baseline` run, canonical as written): 99 entries, none added or removed; one status moved, G12
`move_settle_x` fail -> pass (5.159 s -> 0 s; the policy damps the swing once each axis's profile has ended, within its
prediction in fw.md). Values moved, each by the policy acting after every move with the payload swinging, or by the
IMU's added CTRL3_C write shifting the bus traffic: G12 `move_swing_x` 0.012440 -> 0.013965 rad and `move_swing_y`
0.008911 -> 0.010736 rad (within R0 + 7 a / g; corrected by brief M4-K4b: the new peak is at 8.599 s, in the first ramp, before any axis arrives, and its cause is the swing state the policy left by stepping x and y in READY between 5.3 s and 8 s, not the y axis damping while x moves), `estop_swing_x` 0.047703 ->
0.051177 rad (a different swing at the press); G7 `resumed_x` 0.400028 -> 0.396107 m and `resumed_y` 0.250030 ->
0.249930 m (the policy's offset still returning at the case's end, inside 1 cm); G16 `arrived_x` 0.400026 -> 0.399005 m,
`arrived_y` 0.250026 -> 0.249837 m (held within the policy's 2 mm hand-over band), its missed-steps and torque-margin
entries by under 1e-5 steps and 0.001 N m; G5 `lift_up_ignored`, `lowered`, G6 `lift_stopped`, `set_down`, G7
`hook_held`, G9 `load_held` and the six G15 entries by under 3e-6 m (G15's rail_y safety factor 21.599 -> 21.699, the
carriage's position at the load). Every archive digest changed (the firmware and its bus traffic).

Native baseline regenerated whole by brief M4-K4b (the anti-sway rate low-passed against the hook's 32.5 Hz mode, the
commanded position stopped before the travel ends, the gyroscope's zero-rate offset learned, FW-033, FW-016; G7 scored at
34 s, ruling 25; one `mechsim suite test_cases/gantry --write-baseline` run, canonical as written): 99 entries, none added
or removed, no status moved. Values moved, each by the filtered policy damping the swing in READY and after each move
without switching at the hook's mode, so the cart's motion and the swing it leaves differ from K4's: G12 `move_swing_x`
0.013965 -> 0.013540 rad (12.853 -> 12.887 s) and `move_swing_y` 0.010736 -> 0.010388 rad (8.599 -> 8.632 s, still in
the first ramp: the swing state the policy leaves in READY between 5.3 s and 8 s), `estop_swing_x` 0.051177 -> 0.052265
rad (a different swing at the press); G16 `arrived_x` 0.399005 -> 0.398935 m and `arrived_y` 0.249837 -> 0.249538 m
(held within the 2 mm hand-over band), its torque margins by under 0.0022 N m and missed steps by under 4e-5 steps; G15's
six entries (rail_x safety factor 37.825 -> 37.872, rail_y 21.699 -> 21.727; deflections by under 1e-7 m: the carriage's
position at the load); G5 `lift_up_ignored`, `lowered`, G6 `lift_stopped`, `set_down`, G7 `hook_held`, G9 `load_held` by
under 1e-8 m. G7 `resumed_x` 0.396107 -> 0.399679 m and `resumed_y` 0.249930 -> 0.250173 m, now read at 34 s: at 30 s
the policy's offset was still returning (the filtered policy read 0.396579 m there), so G7 ends by the derived return
(the offset's 6.35 mm peak near 29 s into the 2 mm band in 2.89 s on the 1 rad/s loop, plus one 1.22 s quiet period:
33.1 s; G7.yaml's header), its case hash changed (7 entries). G7's y-belt efficiency share (not a baseline entry) reads
0.05962 (E 0.0436178 J, B 0.00260049 J), recorded in phy.md's Open parameters as its window's centre: 0.052 before the
policy (0.05197 with it compiled out), the rise the policy's stepping in READY after the homings and the lift, where
the lightly loaded y belt's force changes sign within steps; K4's unfiltered policy read 0.0648. Every archive digest
changed (the firmware).

Native baseline regenerated whole by brief M4-K4c (the anti-sway rate notched at the payload's 2.955 Hz pitch, the hold's
quiet test and release on a third stage, the learned zero-rate offset limited to 3 dps, FW-033; one `mechsim suite
test_cases/gantry/suite.yaml --write-baseline` run, canonical as written): 99 entries, none added or removed, no status
moved. Values moved, each by the notched policy: with the pitch no longer in its rate it steps less in READY after the
homings and the lift and after each move, and its hold engages once the swing is quiet (G12 x 2.447 s and y 1.919 s
after their arrivals, G16 x 2.455 s and y 1.935 s), holding the cart wherever it is within the 2 mm band instead of
creeping on. G12 `move_swing_x` 0.013540 -> 0.013517 rad (12.887 -> 12.883 s) and `move_swing_y` 0.010388 -> 0.010157
rad (8.632 -> 8.616 s, still in the first ramp: the swing state the policy leaves in READY between 5.3 s and 8 s),
`estop_swing_x` 0.052265 -> 0.052013 rad (a different swing at the press). G7 `resumed_x` 0.399679 -> 0.398216 m and
`resumed_y` 0.250173 -> 0.249341 m at 34 s, and G16 `arrived_x` 0.398935 -> 0.398575 m and `arrived_y` 0.249538 ->
0.249550 m at 26 s: held within the 2 mm band, earlier; G16's x motor now at rest at its end (`missed_steps_x_motor`
3.9e-5 -> 1.7e-8 steps; `_y_motor` and `_lift_motor` by under 1e-8 steps), its torque margins by under 0.0042 N m (x
0.716025 -> 0.713277 at 16.947 s, y 0.716295 -> 0.712176 at 16.962 s, lift by 9e-6), `lifted` by 3e-9 m. G15's six
entries (rail_x safety factor 37.872 -> 37.833, rail_y 21.727 -> 21.749; deflections by under 1e-7 m: the carriage's
position at the load); G5 `lift_up_ignored` 6.7e-9 -> 1.9e-8 m (18.025 -> 18.076 s), `lowered`, G6 `lift_stopped`,
`set_down` by under 1e-8 m; G7 `hook_held` 2.2382 -> 2.2371 mm and G9 `load_held` 2.2384 -> 2.2371 mm (the hook's
swing state at the drop). G7's y-belt efficiency share (not a baseline entry) reads 0.06267 (E 0.0432079 J, B
0.00270797 J), inside K4b's window and re-recorded once in phy.md's Open parameters as its centre (the policy's stepping
in READY, changed by the notch and the hold). Every archive digest changed (the firmware).

Regenerated whole once on landing 8 of round 7 (`wip/07-land8`: R2d's pin fields in the coupling digest and K4c's policy, each regenerated by its brief on a different base; `mechsim suite test_cases/gantry --write-baseline`, one run, 2026-12-12, 735 s on a shared machine), written canonically with the note kept. Compared entry by entry with brief M4-K4c's file: 99 entries, none added or removed, no status, measured value, limit, worst time, run id, design hash or case hash changed; every archive digest changed (99 of 99, R2d's pin fields).

Regenerated whole at the milestone 6 gate (2026-12-22; `mechsim suite --write-baseline` on G1 to G8 and on G9 to G16 side
by side, the entries joined in the file's order, written canonically with the note kept and extended). Two changes reach
it: G2 to G4 send `home` at 10 ms instead of 0 s (CTL-015), and the lumped members' static deflection and first frequency
are solved in the core (INV-023, BLD-019). 99 entries, none added or removed, no status moved. G2 to G4: READY and the
status 10 ms later (5.246 -> 5.256 s), G4's `hold_band` read 10 ms later (17.759 s), G3's `lift_travel_upper` and `_lower`
6.5302e-05 -> 6.5267e-05 m (the value its emulated run already gave); case hashes changed (18 entries). Elsewhere, from
the solver, G5 `lift_up_ignored`, G15 `deflection_rail_y` and G16 `missed_steps_x_motor` by under 2e-7 relative. Every
archive digest changed (99 of 99); one always does between commits, the archive naming its commit (`repository_commit`).
Rerun whole after brief M6-D2 (the bearing check off numpy's kernels): no entry's status, value or time moved, and the 19
archives are equal but for the commit; beside them, the integrity reports' numbers moved by at most 1.1e-13 relative, and
four of G1's bearing peaks, tied over two samples, are read at 0.021 s instead of 0.020 s.

Regenerated whole on landing 3 of round 11 (2026-12-24; two halves side by side as at the milestone 6 gate, joined in the file's
order, the note kept and extended). What reaches it: a step's recorded joint reactions carry a rope's force as the step applied it,
not as it stood at the step's start (ENG-047, brief M8-E1), and the rail's carried load of the next step is made of them
(ENG-052). 99 entries, none added or removed, no status moved, no time moved. Six measured values, all G15's: `deflection_rail_x`
1.6447e-05 -> 1.6605e-05 m, `deflection_rail_y` 7.0447e-05 -> 7.1343e-05 m, `safety_factor_rail_x` 37.833 -> 37.480,
`safety_factor_rail_y` 21.749 -> 21.500, and the two settled deflections by under 3e-8 relative. Design hashes changed (99) and G12's case
hash (7), from edits of those files' text since the last one that move no value here. Every archive digest changed, as always between commits.
Outside the baseline: the payload joint's largest force in G7 and G9 is 72.6 N, where a push that never acted read 129.5 N and 129.6 N.

Regenerated whole on landing 2 of round 12 (2026-12-25; two halves side by side, joined in the file's order by the project's writer, the
note kept and extended). What reaches it: the forces of welds, contacts and the air are recorded as the step applied them, as a rope's
already was (ENG-020, ENG-035, ENG-053, brief M9-E2); the impact check reads a rise over 20 ms (INT-011, brief M9-R2), which no
criterion reads. 99 entries, none added or removed, no status and no time moved. One measured value: G15 `safety_factor_rail_x` 37.4799960236 ->
37.4799960238, the air's force on what the rail carries. Every archive digest changed, as always between commits. Outside the baseline, the
impact rows of the 19 runs: G7 and G9 six each (least margin 2.183 and 2.193), G12 one, flagged (`rail_x_mount`, 22.527 s, 0.962), G16's
`lift_motor` sweep 22 (2.231), none elsewhere. The arm's baseline was run as well and no value moved; its file is left as it is.

Regenerated whole on landing 3 of round 12 (2026-12-25; as on landing 2). Each entry's `run` gains `design_files_hash`, the digest of what
lies beside `design.yaml` and the run read, here `integrity.yaml` (SCO-011, brief M9-D1). 99 entries, no status, value, limit or time
moved; every archive digest changed, as always between commits and because the archive now holds that file (REC-030).
