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
| `G6.yaml` | Load becomes overweight mid-lift | rated 4.536 kg lifted, 5.5 kg at command + 2 s; lift stops under the derived 21.1 cm bound, 2 Hz amplifier latency included (ACC-011, ruling 35); set down within 1 cm (ACC-012) |
| `G7.yaml` | E-stop mid-move with a load | hook lifted to 5 cm first (under the 10 cm homing travel) so the brake holds it; `rail:motor_power` and relay status 0 from press + 20 ms, recorded 12.021 s (ACC-013); lift held (ACC-014); no steps from the next tick until the new command, `reset`, `home`, target reached after (ACC-015) |
| `G8.yaml` | Controller freeze mid-move | motor rail off and no step pulses from freeze + 70 ms (ACC-016) |
| `G9.yaml` | Power loss and restore mid-move with a load | hook lifted to 5 cm first; not_homed after the restore, target refused, no steps until `home` (ACC-017); lift held through the loss (ACC-018) |
| `G10.yaml` | Motor stall, then belt slip, mid-move | fault, no steps after the stop bound (ACC-019), `fault:encoder_mismatch` (ACC-020, ruling 30) from the frame-side linear encoders (ruling 32), target refused, re-home (ACC-021); carriage stopped within the slip bound |
| `G11.yaml` | Limit switch forced mid-workspace | stop (ACC-022), `fault:limit_trip` (ACC-023, ruling 30), target refused, re-home (ACC-024) |
| `G12.yaml` | Load swing after a fast move and after an E-stop at full speed (native, rated load on `payload_rope`, 100 microseconds) | peak swing within `swing_limit_angle` (ACC-025; the hook-to-payload swing angle, `swing:hook.payload.<axis>`, in the case and the test, against 2 a / g, 7 a / g and 2 a / g + v / sqrt(g L)); settle within `swing_settle_time` (ACC-026; fails on the model's zero swing damping, finding) |
| `G13.yaml` | Lift command while moving | `lift 0.3` mid-move refused with `fault:busy` and a `refused` event, no lift steps, lift held, move arrives (ACC-027; reject policy is the firmware placeholder) |
| `G14.yaml` | Fifty rapid-fire and conflicting commands | `no_overlap` on each driver's `motion_start`/`motion_end` (ACC-028, SCO-025); first move's interval within its cruise and slow-zone bounds (SCO-021); malformed refused |
| `G15.yaml` | Maximum acceleration to mid-travel with the design load, then an E-stop with a swinging load (native, tier 1, no halt) | every member's safety factor at least `minimum_safety_factor` (ACC-029); node-pose deflection under 1 cm (ACC-030); no tier 1 crossing; load case exported; since brief M3-GV (2040 rails): safety factors 37.96 and 24.04, peaks 0.0164 and 0.0692 mm, dynamic ratios 1.011 and 1.131, neither flagged; the settled-deflection targets are the 2040 section's closed form since brief M3-GV2 (1.4541401e-5 and 5.2288134e-5 m, derived below; the placeholder section's 1.0976722e-3 and 7.384859e-4 m before), measured 1.45415e-5 and 5.22721e-5 m, pass; since brief M4-X1a2 rail_y's target is the calibrated chain's static solution under the carried force and the 3 cm hang point's couple, 5.0891843e-5 m (derived below), measured 5.08644e-5 m, pass |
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
geometry on the chain the design builds (below): 5.0891843e-5 m, measured 5.08644e-5 m, pass.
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

rail_y's settled target since brief M4-X1a2 (the hang point of brief M4-X1a). The lift carriage (0.32512 kg), the hook
(0.08128 kg) and the payload chain (P) hang 3 cm along rail_y from the trolley's joint (the trolley, 0.508 kg, and the
lift motor's shaft, 0.003067 kg, centred on it), so the joint carries F = P_t + P = 60.215891 N and a couple C =
((0.32512 + 0.08128) kg g + P) x 0.03 m = 1.6560697 N m about the member's z. ENG-052 reroutes F by the lever rule onto
the chain's nodes (the pin at 0, the hinges at (j + 1/2) l, l = L / 8, the tip at L) and C as w_k C on node k's segment
and w_{k+1} C on node k + 1's, so the target is the chain's own static solution, as the cantilever and beam references
take theirs, not the continuum's (whose couple would sit at the foot). The chain is statically determinate: each hinge's
moment M_j is the moment at x_j of its own weight (exact at a segment boundary), of F at the two nodes and of the couple
shares on the segments left of x_j, and the deflection at node b is sum_j M_j m_b(x_j) l / (E I)_c with m_b the moment
of a unit load at b. The chain is the calibrated one the design builds (BLD-019, rail_y's calibration): (E I)_c =
0.98437444 E I, so its midspan reading under 100 N is 0.0835693 mm, and w_c = 0.98434196 w, so its first mode is
400.372 Hz. At s = 0.25 m (w = 1/2 on the nodes 0.21875 and 0.28125 m) the hinge moments are 0.8916, 2.6532, 4.3859,
6.0896, 6.7106, 5.4209, 3.2743 and 1.0987 N m and the largest node deflection is at 0.28125 m: 5.0891843e-5 m (0.21875
m: 4.9969199e-5 m; at the measured foot 0.250024 m, 5.0890838e-5 m). Without the couple the same chain reads
5.2275809e-5 m at both nodes, which the calibration makes the closed form's midspan within 0.03 percent: the couple
lowers the larger node by 2.65 percent, and 5.2288134e-5 m was a stale target, not a physics change. The 2 percent band
stays. Checked through the engine (brief M4-X1a2, a harness on the engine library in scratch, no engine edit: an
8-segment pinned-roller chain carrying a fixed body whose weight is F and whose centre lies C / F along the member,
settled): 5.0890836e-5 m at s = 0.250024351 m on the calibrated section against the sum's 5.0890838e-5 m; on the
section's E I and w, with the foot at 51 positions from 0.15625 to 0.34375 m (the segments either side of the nodes
0.21875 and 0.28125 m, and 24 micrometres either side of each node and of 0.25 m) the largest node deflection is
continuous in s (slope at most 1.7e-4 m/m, at most 4e-9 m across 48 micrometres at a node, no jump) and equal to the sum
within 5e-8 relative. Measured in G15 (14 s to 15 s mean, the foot at 0.250024 m): 5.08644e-5 m, -0.054 percent; the
window's mean couple is 1.688 N m (1.449 to 1.864 N m, the payload still swinging; -8.4e-7 m per N m at the node).
The static moment just past the foot rises to F L / 4 + C / 2 + w L^2 / 8 = 8.590 N m (3.804 MPa) from 7.762 N m: the
ratio 1.107 is rail_y's safety factor's 24.02 -> 21.64 (1.110) of brief M4-X1a.

Load cell chain. TAL220B 5 kg (1.0 mV/V rated output, 5 V excitation, ultimate overload 150 percent = 73.575 N)
through an HX711-class front end (gain 128 or 64, 10 or 80 SPS; RATE high, 80 SPS, is chosen for the overload
detection's latency). The cell gives 1.0e-3 x 5 V / 5 kg = 1e-3 V/kg; the firmware's 600 counts per kg on the
placeholder chip's 12-bit, 3.3 V ADC needs a gain of 600 x 3.3 / 4096 / 1e-3 = 483.398 (5.5 kg reads 3300 counts, full
scale 4096 / 600 = 6.83 kg), zero 0 counts. The HX711's own 24-bit digital path (where its gain of 128 would apply) is
not in the schema, a finding. G6's bound re-derived (ruling 35): the detection latency is one sample at 80 SPS (12.5
ms), the front end's first-order rise from the rated 4.536 kg reading to the 5.216 kg limit after the step to 5.5 kg
(tau = 1 / (2 pi 2 Hz) = 79.6 ms; the HX711 datasheet does not describe its digital filter, so 2 Hz stays ruling 35's
placeholder; its 50 ms settling at 80 SPS is from power-up, reset or a channel or gain change, not a step response),
t = tau ln(0.964 / 0.284) = 97.3 ms, and GANTRY_OVERLOAD_TICKS 2 ms: 111.8 ms, 0.1 m/s x 0.1118 s = 1.12 cm, so the
bound stays 0.1 + 0.0112 + 0.1 m = 21.1 cm; `G6.yaml` is unchanged.

## What runs where (INV-020, brief M3-X2d)

The acceptance checks of G2 to G16 read whole native runs of 30 to 130 s each and carry the `long_run` marker: CI
runs them, the G16 sweep and the G1 to G16 batch (ACC-036) in the Linux `python-long` job only. The main Linux and
Windows jobs run G1 (ACC-001, 002), G3 (run-twice determinism) and G8 (FW-025) end to end on native and the pendulum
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

