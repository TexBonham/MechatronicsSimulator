# Inputs owed by the gantry team

Every item is a placeholder or an open ruling the simulator ran with at the milestone 1 gate (2026-11-05); rows marked
"answered" carry the gantry team's value of 2026-11-11 (PR #5 document), applied in brief M2-X6. Each has a
slot in a data file; a value drops in by editing the file named, never code. Placeholders are flagged in place.

| Area | Item | Placeholder today | Where it lives |
|---|---|---|---|
| Geometry | Fusion 360 model: bodies, mass properties, joint placements, motor shaft axes | primitive solids | `designs/gantry/design.yaml` (`cad_model`) |
| Geometry | Workspace X and Y travel, lift travel | answered: 0.5 m, 0.5 m, 0.5 m (gantry team 2026-11-11) | design open parameters; `GANTRY_WORKSPACE_*`, `GANTRY_LIFT_TRAVEL_UM` |
| Geometry | Lift carriage hang below the trolley (lift travel fits under rail_x) | 0.65 m (0.3 m struck rail_x at 0.21 m of travel, M2-X3) | `designs/gantry/design.yaml` `lift_axis` placement |
| Geometry | Payload clearance from the frame upright at home (round 6 ruling 28, brief M4-X1a) | PLACEHOLDER: the lift hangs 3 cm off the trolley's centre in +y. Flush (box face at y 0.05 m, the upright's face plane) the payload rubbed the upright through the lift (G16 6054 contact rows, G5, G6, G7) and struck it after G7's re-home (84.6 N). 3 cm = G7's worst swing at home after the re-home (rope angle 0.0327 rad, box edge 0.42 m below the hook: 13.7 mm) times 2; no frame-payload contact row remains in any case. Moving the home position would shift every case's coordinates and shrink the 0.5 m workspace on 0.5 m rails, so the hang point moved. QUESTION: which part moves (the upright, the home position or the hang point)? The hang point puts the lift (carriage 0.32512 kg, hook 0.08128 kg) and the payload chain 3 cm along rail_y from the trolley's joint, so rail_y carries a couple of 1.656 N m beside its 60.216 N ((0.4064 kg g + 51.216 N) x 0.03 m, static; G15's 14 s to 15 s window reads 1.690 N m mean as the y_axis reaction moment about the trolley's joint, 1.449 to 1.864 N m, the payload still swinging). G15's `settled_deflection_rail_y` target is the closed form with the couple (brief M4-X1b: the continuum's largest deflection 5.2378018e-5 m, measured 5.29801e-5 m, +1.15 %, the 8-segment chain's lumping, pass; brief M4-X1a2's target, the chain under ENG-052's old couple share, 5.0891843e-5 m, encoded an engine bias fixed by brief M4-E16; the mirror case, the lift hung in -y, reads within its derived bound). Sensitivity for the choice: the deflection is continuous in the load's position along the rail (ENG-052); each centimetre of hang offset adds 0.552 N m of couple; the continuum's largest deflection rises with its square (+0.17 % at 3 cm), the chain's largest node by +4.17e-7 m per N m (+0.43 % per cm, the tilt of its mid-span segment), and the static moment past the load by +0.28 N m (+3.6 %) | `designs/gantry/design.yaml` `lift_axis` placement |
| Environment | Air density for drag (DES-048) | 1.204 kg/m^3, dry air at 20 degrees C and 101.325 kPa (Wikipedia, "Density of air", table of dry air, read 2026-12-09, brief M4-X1a). QUESTION: the design's ambient_temperature placeholder is 25 degrees C, where the same table gives 1.1839 kg/m^3 (1.7 percent less drag); which holds? | `designs/gantry/design.yaml` `environment.air_density` |
| Mechanics | Joint friction on the X and Y axes | 5 N Coulomb each (M2-X3: without it an E-stopped axis coasts to its far limit) | `designs/gantry/design.yaml` `x_axis`, `y_axis` |
| Loads | Overweight payload in G5 and G6, and the loading steps | 5.5 kg (over the 5.216 kg limit); G5 loads 1, 2, 3, 4, 4.5, 5, 5.25, 5.5 kg while standing (undamped step bound on the hold); G6 lifts the rated 4.536 kg and steps to 5.5 kg mid-lift. On the placeholder NEMA 23 (M2-X7) G5 passes; G6 passes with the 2 Hz amplifier placeholder and the latency-derived 21.1 cm bound (ruling 35; belt compliance in milestone 3) | `overweight_mass` in `test_cases/gantry/G5.yaml`, `G6.yaml` |
| Structure | Rail length; rail section area and second moment; rail end conditions | length answered: 0.5 m per rail (gantry team 2026-11-11); section REPLACEABLE (sourced, brief M3-GV; see "Sourced values" below): 2040 extrusion, 2.853e-4 m², 4.5162e-8 m⁴ (deep axis); end conditions row 17 placeholders (clamped-clamped rail_x, pinned-roller rail_y) | design bodies `rail_x`, `rail_y` (geometry, `flexible.section.length`), open parameters |
| Structure | Rail calibration: known deflection and first natural frequency per rail | REPLACEABLE (sourced, brief M3-GV; see "Sourced values" below): closed form on the sourced section, per rail (README): rail_x 0.0208923 mm under 100 N, 907.599 Hz; rail_y 0.0835693 mm, 400.372 Hz; computed, not measured | `rail_calibration` |
| Structure | Rail section on both bending axes and the fibre distances (ruling 58) | REPLACEABLE (sourced, brief M3-GV; see "Sourced values" below): 2040 extrusion on both rails, 40 mm vertical: `second_moment_z` 4.5162e-8 m⁴, `second_moment_y` 1.168e-8 m⁴, `fibre_y` 0.02 m, `fibre_z` 0.01 m; rail_y's 40 x 60 mm box stays the CAD stand-in (README); segments 16 clamped-clamped `rail_x`, 8 pinned-roller `rail_y` (rulings 31, 32) | `designs/gantry/design.yaml` `rail_x`, `rail_y` `flexible.section` |
| Geometry | Rail height above the floor | 1.2 m placeholder (1.0 m until M3-X1a): the rated payload on its 0.3 m rope clears the floor by 12 cm at the lift's home | `designs/gantry/design.yaml` `frame` posts, `rail_x_mount`, `x_motor_spin` |
| Structure | Rail member frames and bending plane (rulings 63, 65): vertical bending modelled, horizontal bending and torsion rigid; which rail carries which carriage | frame y vertical on both rails; `rail_x` carries `x_axis`, `rail_y` carries `y_axis` (M3-X1d) | `designs/gantry/design.yaml` `rail_x_mount`, `x_axis`, `y_axis` placements, `flexible.carries` |
| Structure | Each rail's own calibration (deflection and first frequency): both rails share the 50 Hz placeholder (M3-X1d: undamped, rail_y drove rail_x at resonance at G15's stop). Now damped 0.01 (ruling 78): rail_x is not flagged at 10, 20 or 40 substeps; rail_y is flagged at all three (dynamic ratio 2.76 / 3.63 / 4.11, G15; 2.86 at 10 substeps in G12). The calibrations also imply the section is inconsistent: 100 N for 1 mm at 50 Hz gives E of 3.2 GPa on rail_x and 12.8 GPa on rail_y with the stated 2e-8 m⁴, while a solid 40 x 40 mm square has I = 2.13e-7 m⁴ (see the section row below) | REPLACEABLE (sourced, brief M3-GV; see "Sourced values" below): each rail states its own (rail_x through `rail_calibration`, rail_y inline); the 50 Hz shared placeholder and its section inconsistency are gone. Calibration is computed from the datasheet section, not measured: a measured deflection and frequency per rail stay owed | `rail_calibration` |
| Structure | Rail structural damping: modal damping ratio of each rail's first bending mode (ruling 78) | REPLACEABLE (sourced, brief M3-GV; see "Sourced values" below): 0.02 on both rails, the low end of 2 to 7 percent for an assembly with many bolted joints (SimScale table, no origin cited: a weak source); stated 0.02, realised at build time rail_x 0.00565 (carried 1.682 kg), rail_y 0.00823 (0.917 kg); time constants 0.111 s and 0.117 s; the evaluation start is 1 s (README). Measured damping stays owed | `designs/gantry/design.yaml` `rail_x`, `rail_y` `flexible.damping_ratio` |
| Mechanics | Belt and lift damping: damping ratio of each compliant transmission's driven mode (ruling 78) | 0.01 on the x, y and lift belts, PLACEHOLDER: fixed by ruling 78 as the same low figure as the rails', in advance and not adjusted to any result; there is no sourced range for it in this repository, and no published range is cited for a fibre-reinforced timing belt; applied (BLD-041): x_belt D = 13.3724 N s/m on 4.471 kg (the x carriage's tree 2.445 kg and rail_y's 2.026 kg beam chain riding it; 23.8 Hz, time constant 0.669 s), y_belt 6.05794 N s/m on 0.917 kg (52.5 Hz, 0.303 s), lift_belt 4.03187 N s/m on 0.406 kg without the payload (78.9 Hz, 0.202 s); the ratio is anchored at the driven mass at build time, the driven subtree's bodies and the member chains rooted in it (ruling 80, brief M3-X1h); stated / at build time / in G15, counting what the engine moves (the driven tree with the member chains on it, the rope's 1 g end fitting; the design load on payload_rope is a pendulum to the belt's mode, not counted, brief M3-X1g): x_belt 0.01 / 0.01 / 0.0100 (until brief M3-X1h the anchor left rail_y's beam chain out, 2.44 kg, and the x belt realised 0.0074; the one-mode estimate on 4.471 kg is 23.8 Hz against the 22.6 Hz measured before, not reconciled here), y_belt 0.01 / 0.01 / 0.0100, lift_belt 0.01 / 0.01 / 0.0100; every native run prints the three figures (BLD-041, PHY-037). The value and its source are both OWED by the gantry team (no range or citation is invented here) | design `x_belt`, `y_belt`, `lift_belt` `overrides.damping_ratio`; catalog `belt_pulley` |
| Structure | rail_y section and material at the design load: static stress 8.78 MPa against 9.14 MPa (PETG placeholder strength / 1.5), safety factor 1.56 (M3-X1d) | REPLACEABLE (sourced, brief M3-GV; see "Sourced values" below): 2040 aluminium extrusion on `aluminium_6063_t5_extrusion` (library values, typ yield 145 MPa, E 69 GPa; Gabrian 6063-T5 sheet: 145 MPa, 186 MPa, 68.9 GPa); the PETG figures here are history | `designs/gantry/design.yaml` `rail_y` section; `petg_printed` |
| Structure | The rope's top end fitting mass (the shackle a case payload hangs from; enters G15's design load P) | 1 g, PLACEHOLDER: no stainless swivel snap hook or shackle datasheet with a mass could be fetched (brief M3-GV); kept on the new rope part `rope_1_16in_7x19_304` | `mechsim/library/catalog/rope.yaml` part `rope_3mm_steel_generic` |
| Structure | Fastener grades and load ratings of the mounts (ruling 27) | REPLACEABLE (sourced, brief M3-GV; see "Sourced values" below): 8.23 kN on `frame_mount` and `rail_x_mount`, the proof load of one M5 x 0.8 class 8.8 bolt (ISO 898-1); bolt count per mount still owed | `designs/gantry/integrity.yaml` `fastener.ratings` |
| Structure | Impact check parameters | impact factor 2.0, step threshold 50 N, window 20 ms, PLACEHOLDER | `designs/gantry/integrity.yaml` `impact` |
| Structure | Fatigue data (S-N) of printed PETG; drive excitation table for the resonance check | none: fatigue and resonance not listed | `designs/gantry/integrity.yaml`; `mechsim/materials/data/petg_printed.yaml` |
| Loads | Swing damping: hook suspension and rope (G12) | none in the model: `hook_swing` 0 friction and damping, `payload_rope` axial damping only (ADR 0016); the swing then loses only the scheme's 0.16 percent per period at 100 microseconds (L = 0.37 m to the payload's centre; 0.18 at the rope's 0.3 m), a derived settle of about 1135 s from G12's E-stop swing, so no settle limit of seconds can pass (findings, M3-X1a, M3-X1f) | `designs/gantry/design.yaml` `hook_swing`; `rope_3mm_steel_generic` |
| Loads | Swing settle band (G12) | 0.01 rad, PLACEHOLDER (a tenth of the swing limit) | `swing_settle_band` in `test_cases/gantry/G12.yaml` |
| Loads | Design load carried in G15 (rated + 15 percent) | 5.2164 kg (4.536 kg x 1.15), with the rated load | `design_load_mass` in `test_cases/gantry/G15.yaml` |
| Controller | Lowering waits for the swing to settle | not set: the firmware has no such policy | fw.md; G12 header |
| Structure | Body materials and process | answered: PETG, 3D printed lengthwise, print direction along the rail (gantry team 2026-11-11); the rails are now a REPLACEABLE sourced 2040 aluminium extrusion (owner decision 4, brief M3-GV); the other printed bodies keep `petg_printed` (placeholder datasheet values, wide spread); motor shafts stay PLACEHOLDER machined steel (`bearing_steel_52100`), pulleys are catalog parts | `body_materials`; every printed design body; `mechsim/materials/data/petg_printed.yaml` |
| Structure | Deflection target static or dynamic (1 cm) | static, dynamic reported | `deflection_target_mode` |
| Loads | Rated load and overload limit (design-load rule: rated + 15 %) | answered: 10 lb = 4.536 kg; overload 5.216 kg (gantry team 2026-11-11) | `rated_load`; `GANTRY_OVERLOAD_LIMIT_MILLIKG` 5216; fw.md FW-018, FW-019 |
| Loads | Overload filter: how many consecutive load conversions (80 per second) over the limit stop a lift (FW-019) | not set: the firmware counts 2 ticks of the last conversion read, and a conversion is held between reads, so one over-limit conversion stops the lift | fw.md open parameters (rated load and overload limit); `GANTRY_OVERLOAD_TICKS` |
| Loads | Minimum safety factor, and whether it lives in the design or the case | answered: 1.5, in the design (gantry team 2026-11-11) | `minimum_safety_factor`, ADR 0009 |
| Loads | Swing angle limit and settle time (G12) | 0.1 rad, 5 s | `swing_limit_angle`, `swing_settle_time` |
| Loads | Power-loss hold: brake or self-locking screw | answered: brake (gantry team 2026-11-11; round 4 ruling 1 confirmed): `lift_brake`, brake_24v_generic on the motor rail on the lift motor shaft | `power_loss_hold`; `designs/gantry/design.yaml` `lift_brake` |
| Controller | New-target-during-move policy; lift-while-moving policy | new target: answered, operator choice, reject or queue, default reject (gantry team 2026-11-11); lift-while-moving: reject, still open | `new_target_policy`, `lift_while_moving_policy`; fw.md FW-026, FW-027 |
| Controller | Acceleration and deceleration limits, cruise and homing speeds | answered: 0.05 m/s², 0.1 m/s, 0.02 m/s (gantry team 2026-11-11) | fw.md FW-022; `firmware/app/gantry/gantry_config.h` |
| Controller | Slow-down zones near targets and travel ends | answered: 50 mm at 0.05 m/s (gantry team 2026-11-11) | fw.md FW-023 |
| Controller | Encoder mismatch threshold; homing maximum travel | threshold not given, 2 mm placeholder; homing travel answered: 10 cm (gantry team 2026-11-11); a 0.1 m start still homes (G2), so the lift is raised only 5 cm in G7 and G9 to keep the re-home inside 10 cm | fw.md FW-020, FW-014 |
| Controller | Heartbeat period and watchdog timeout; position status period | heartbeat and timeout not given: 10 ms, 50 ms placeholders; status period answered: 100 ticks (gantry team 2026-11-11) | fw.md FW-025, FW-029; catalog watchdog |
| Controller | Limit switch active level; driver direction and enable levels | high; high, high | fw.md open parameters |
| Controller | Lift commands (milestone 1 firmware never moves the lift) | held enabled, no steps | fw.md, milestone 2 |
| Sensors | Encoder placement (motor shaft or axis side); counts per metre; steps per metre | placement answered: axis side, frame (gantry team 2026-11-11, ruling 32 confirmed); 60 000 counts/m and 80 000 steps/m per axis stay placeholders (lift on a 40 mm/rev belt now) | `encoder_placement`; fw.md |
| Motors | Stepper datasheet: holding torque, torque-speed curve, rotor inertia, viscous damping, rated current, max voltage, phase R and L | REPLACEABLE (sourced, brief M3-GV; see "Sourced values" below): `stepperonline_23hs22_2804s` on X, Y and the lift (1.26 N m hold, 300 g cm², 0.9 Ω, 2.5 mH, 2.8 A, 0.70 kg, curve read from the published 2.5 A / 24 V graph: 0.81/0.76/0.70/0.43/0.215 N m at 75/150/300/600/900 rpm, holding torque at 0 rpm per LIB-034); `stepperonline_17hs19_2004s1` in G16's sweep (0.59 N m, 82 g cm², 1.6 Ω, 3.0 mH, 2.0 A, 0.39 kg, curve to 750 rpm); viscous damping and max voltage stay PLACEHOLDER (not published); the generic parts are kept | `mechsim/library/catalog/stepper_behavioral.yaml`; design `x_motor`, `y_motor`, `lift_motor` The 60 rpm point (0.30 N m) that decides the lift's sizing result (ACC-031: margin -0.308 N m) is read by eye from the published graph image; the manufacturer's tabulated curve should confirm it before the result is quoted beyond this record (review of M3-GV, ruling 103). |
| Transmissions | Lead screw: none, every axis is belt-driven, the lift included (gantry team 2026-11-11; `lift_belt` replaces `lift_screw`, ruling 26 moot for the gantry); belt efficiency, stiffness, max tension not given | REPLACEABLE (sourced, brief M3-GV; see "Sourced values" below): `gates_gt2_2mr_6mm_20t` on the three belts: efficiency 0.98, stiffness 124.07 kN/m (EA 15.51 kN, mid-travel of a 0.5 m loop), max tension 26.22 N (Gates recommended working tension for 6 mm), 40 mm/turn; belt mass PLACEHOLDER. Finding: the lift belt carries about 63 N at the design load, above the 26 N recommended working tension (ultimate 1261 N) | `belt_pulley.yaml` |
| Components | Limit switch, driver, supply, relay, watchdog, UART link ratings | catalog placeholders | each catalog file's `placeholders` list |
| Components | Load cell type, if a weight sensor exists | none declared by the gantry team (2026-11-11); REPLACEABLE (sourced, brief M3-GV; see "Sourced values" below): TAL220B 5 kg (`tal220b_5kg`: 1.0 mV/V, 5 V, ultimate overload 150 percent, safe 120 percent); mass and resolution PLACEHOLDER | `load_cell_type`; `designs/gantry/design.yaml` `load_cell` |
| Components | Load cell amplifier part and gain; load scale and zero in counts | REPLACEABLE (sourced, brief M3-GV; see "Sourced values" below): HX711-class `avia_hx711_class` (gain 128 or 64, 80 SPS chosen), read on frame channel 0 at channel A gain 128 since brief M4-K3: 1.0e-3 V/kg x 2^23 counts / (0.5 x 5 V / 128) = 429497 counts/kg (fw.md Open parameters), zero 0; bandwidth 2 Hz stays ruling 35's PLACEHOLDER (filter not in the datasheet) | design `frame_devices`; `gantry_config.h` `GANTRY_LOAD_COUNTS_PER_KG`, `GANTRY_LOAD_ZERO_COUNTS` |
| Sensors | IMU part, mounting and bus (M4-4, brief M4-K3) | PLACEHOLDER, to confirm: LSM6DSO (`st_lsm6dso`) on the hook body sensing the hook, axes along the hook's frame, on I2C1 at 0x6A (SA0 low) and 400 kHz, powered from the logic rail; 416 Hz, plus or minus 250 dps and plus or minus 4 g set by the firmware; the part mass 0.02 g is a placeholder | design `imu`, `buses`; fw.md FW-060 |
| Controller | Heartbeat period, watchdog timeout, encoder mismatch threshold (round 4 ruling 6) | 10 ms, 50 ms, 2 mm placeholders (not given, gantry team 2026-11-11); overload limit answered above | `gantry_config.h`; catalog watchdog |
| Controller | Lift wait after the brake release output goes high (brief M2-X2) | 50 ms | `gantry_config.h` `GANTRY_BRAKE_RELEASE_WAIT_MS` |
| Electronics | MCU pins of the load amplifier, E-stop status input, brake release output and IMU bus | the STM32 H7's (round 7 ruling 12, brief M4-K3): HX711 PE2 PD_SCK and PE3 DOUT (frame channel 0), PF6 digital_input, PJ7 digital_output, I2C1 PB8 SCL and PB9 SDA; every other pin as `chips/stm32h7/README.md` assigns it; the NUCLEO-G474RE's pins are owed if the design goes back to it | `chips/stm32h7/chip.yaml`; design `pin_bindings`, `buses`, `frame_devices` |
| Motors | Lift motor sizing (round 4 ruling 31, re-checked gantry team 2026-11-11 on the 40 mm/rev lift belt) | sized in M2-X7: design load 5.216 kg x 1.15 + 0.44 kg stack = 6.438 kg at (9.81 + 0.05) m/s² on c = 40 mm / 2π = 6.366 mm through η 0.95 is 0.425 N m, plus damping 8e-3 x 15.71 rad/s (0.1 m/s, 150 rpm) 0.126 N m = 0.551 N m; pull-out margin 2 asks 1.10 N m of the curve at 150 rpm, the NEMA 23 placeholder gives 1.205 N m (hold 1.26 N m). G5 passes (lowers 5.5 kg). With the 10 Hz amplifier G6 failed before its step (microstep jitter on the rigid-belt lift read the rated 4.536 kg as 5.22 kg); coordinator ruling 35 sets the amplifier placeholder to 2 Hz and re-derives G6's bound to 21.1 cm with the 111.8 ms detection latency. Owed: the amplifier bandwidth and the overload filtering the team wants | `designs/gantry/design.yaml` lift motor; `G5.yaml`, `G6.yaml` |
| Mechanics | Axis friction (round 4 ruling 31): keeps a coasting carriage inside G7's homing window | 5 N per axis placeholder | `axis_friction` open parameter; `G7.yaml` `homing_time` |
| Sensors | Encoder counts per metre on the frame side (round 4 ruling 32: the encoders sense x_axis, y_axis, lift_axis so belt slip and a stall both show as a step-count versus encoder mismatch) | 60 000 counts/m PLACEHOLDER kept (brief M3-GV): no magnetic encoder datasheet could be fetched, and a real strip's resolution would need `GANTRY_COUNTS_PER_M_*` in the firmware (not data) changed with it; `linear_encoder_generic` stays | `designs/gantry/design.yaml` `x_encoder`, `y_encoder`, `lift_encoder` `senses.joint`; `gantry_config.h` |
| Cases | G5 to G8 payload masses, fault times, hold band and stop margins | see each case's `open_parameters` | `test_cases/gantry/G5.yaml` to `G8.yaml` |
| Electronics | STM32 part and target flags, after the peripheral smoke test | part answered: NUCLEO-G474RE, STM32G474RE (gantry team 2026-11-11); the owner ruled the STM32 H7 for simulation (2026-12-12): `firmware.chip` is `chips/stm32h7` in native and emulated mode (round 7 ruling 12), `chips/stm32_placeholder` stays for the tests; going back is a data change in the design; flags open | `stm32_part`; `chips/README.md`, ADR 0011 |
| Electronics | Logic supply arrangement; ambient temperature; contact parameters | placeholders accepted (gantry team 2026-11-11): logic_psu; 298.15 K; 1e5 N/m, 1e3 N s/m, 0.5 | design open parameters |
| Acceptance | No-motion hold band (G1, G4) | 1 mm | `test_cases/gantry/G1.yaml`, `G4.yaml`; acc.md |
| Acceptance | Wording of "not homed" and "ready" on the operator link | codes exist, words to confirm | acc.md ACC-002, ACC-004; design `firmware.state_codes` |
| Acceptance | Travel-limit margin (G3); homing time budget (G2) | not set; case default | acc.md ACC-006; `G2.yaml` `homing_time` |

## Sourced values (brief M3-GV, owner decision 4, 2026-11-15)

Every value here is REPLACEABLE: a published figure put in a gantry slot so each case is testable, until the gantry
team gives its own. Derivations in `test_cases/gantry/README.md`; the catalog's generic parts keep their values.

| Slot | Value | Source (URL, figure) | Flag |
|---|---|---|---|
| Rail section (both rails) | A 2.853e-4 m², I 4.5162e-8 m⁴ (deep axis) and 1.168e-8 m⁴, 0.761 kg/m, 20 x 40 mm | Alux 2040 V-slot, https://www.aluxprofile.com/aluminium-slot-profile-2040-v-slot/a3664: "285.30 mm²", "Iy 45162", "Ix 11680 mm⁴", "0,761 kg/m", EN-AW 6063 T66 (cross-check: TNUTZ EXM-2040, https://www.tnutz.com/product/exm-2040/, 2.864 cm², 4.62 and 1.21 cm⁴) | replaceable |
| Rail material | library `aluminium_6063_t5_extrusion` (E 69 GPa, rho 2690, yield 145 MPa typ) | Gabrian 6063 sheet, https://www.gabrian.com/wp-content/uploads/2018/09/6063-Aluminum-Alloy-Properties.pdf: 6063-T5 tensile 186 MPa, yield 145 MPa, modulus 68.9 GPa, 2.70 g/cc; the library file itself still says "placeholder, no source assigned" (not edited) | replaceable |
| Rail calibration | rail_x 0.0208923 mm / 100 N, 907.599 Hz; rail_y 0.0835693 mm, 400.372 Hz | closed form on the section above (README) | replaceable, computed |
| Rail damping ratio | 0.02 both rails | SimScale, https://www.simscale.com/blog/damping-structural-dynamics/: "Assembly with many bolted joints: 2% to 7%" (the table cites no origin: weak) | replaceable |
| NEMA 23 stepper | `stepperonline_23hs22_2804s` | drawing https://www.oyostepper.com/images/upload/File/23HS22-2804S.pdf (1.26 N m, 2.80 A, 0.90 Ω, 2.50 mH, 300 g cm², 0.70 kg); curve https://www.oyostepper.com/images/upload/File/23HS22-2804S_Torque_Curve.pdf (2.5 A, 24 V, half step; read by eye) | replaceable; damping, max voltage placeholder |
| NEMA 17 stepper (G16) | `stepperonline_17hs19_2004s1` | drawing https://static.maritex.eu/file/display/5sXxpHH1SP-JwnhJEZ0lhfX-xdYKZRi3/17HS19-2004S1_Full_Datasheet.pdf (0.59 N m, 2.00 A, 1.60 Ω, 3.00 mH, 82 g cm²); mass 390 g https://www.oyostepper.com/goods-50-Nema-17-Stepper-Motor-Bipolar-59Ncm-84ozin-2A-42x48mm-4-Wires-w-1m-Cable-Connector.html (which gives 1.4 Ω); curve https://www.oyostepper.com/images/upload/File/17HS19-2004S1_Torque_Curve.pdf (2 A, 24 V, half step) | replaceable; damping, max voltage placeholder |
| Belt | `gates_gt2_2mr_6mm_20t`: EA 15.51 kN, 124.07 kN/m, 26.22 N working tension | Gates Synchronous Belt Data Summary, https://fab.cba.mit.edu/classes/865.21/topics/mechanical_design/reference/BeltTensileProperties.pdf: 2M PowerGrip GT2 per inch "Min. Total Ult. Strength 5338 N", "Rec. Working Tension 111 N", "Avg. Belt Tensile Modulus 18,000 lb/in/in", below 1/4 in reduce by 18 percent | replaceable; mass placeholder |
| Belt efficiency | 0.98 | US DOE Motor Systems Tip Sheet 5, https://www1.eere.energy.gov/manufacturing/tech_assistance/pdfs/replace_vbelts_motor_systemts5.pdf: synchronous belts "operate with a consistent efficiency of 98%" (citing Gates) | replaceable |
| Pulley | 20 teeth, 2 mm pitch, 40 mm/turn | https://miniaturebearings.com.au/products/20x100x12-70-pulleys-timing-2-000mm-pitch-gt-stock-aluminiumpulleys-p020g020100a/data?view=data: "Pitch Diameter (PD) 12.70 mm" | replaceable |
| Rope | `rope_1_16in_7x19_304`: 2135 N, 0.011161 kg/m, EA 107.26 kN | 7x19 stainless table, https://cdn11.bigcommerce.com/s-11cqjpjngs/content/files/WireRopeStainless.pdf: 1/16 in, 480 lb (302/304), 0.75 lb/100 ft (publisher not named); Lexco stretch guide, https://www.lexcocable.com/resources/downloads/wire-rope-stretch-guide/: "E = (W x G) / D2", 7x19 302/304 SST G = .0000162 | replaceable; damping, length, end fitting placeholder |
| Load cell | `tal220b_5kg`: 1.0 mV/V, 5 V, overload 73.575 N | TAL220B, https://cdn.sparkfun.com/assets/e/5/f/5/6/TAL220B.pdf: "rated output mV/V 1.0 ± 0.1", "excitation voltage 3~10", "safe overload 120", "ultimate overload 150" | replaceable; mass, resolution placeholder |
| Load amplifier | `avia_hx711_class`: gain 128 (read on its frame channel, brief M4-K3), 80 SPS, 5 V | HX711, https://e2e.ti.com/cfs-file/__key/communityserver-discussions-components-files/73/HX711.pdf: "gain of 128 or 64 ... ±20mV or ±40mV ... 5V", "Selectable 10SPS or 80SPS", settling 400 / 50 ms | replaceable; bandwidth, output full scale, mass, current placeholder |
| Fasteners | 8.23 kN per mount (one M5 8.8) | Engineering ToolBox ISO 898-1, https://www.engineeringtoolbox.com/metric-bolts-minimum-ultimate-tensile-proof-loads-d_2026.html: M5, 14.2 mm², proof 8230 N, ultimate 11350 N | replaceable; count owed; the same row is now catalog part `iso898_8_8_m5` of the ISO 898-1 table (M3 to M10, classes 4.6 to 12.9, `mechsim/library/catalog/fastener_grade.yaml`, brief M4-B1); `integrity.yaml` keeps the explicit 8.23 kN |
| Carriage bearings (x_axis, y_axis, lift_axis) | `ooznest_vslot_wheel_625_2rs`: C 1472.36 N, C0 542.68 N, two per V-slot wheel, four wheels per axis (24 bearings) | Ooznest wheel bearing (625-2RS), https://ooznest.co.uk/wheel-bearing: "Static radial load rating 542.68 N", "Dynamic radial load rating 1472.36 N"; wheel drawing (VSW), https://plytix-files.com/api/v1.1/file/public_files/pim/assets/8f/b1/02/66/6602b18f974b5800018ecc4d/texts/a1/dd/35/68/6835dda1689258bfa46eca47/V-Slot%20Wheel%20-%20Drawing.pdf: crest 23.9 mm, chamfer root 19.6 mm, width 10.2 mm | replaceable; rolling diameter 21.75 mm (chamfer mid diameter, not stated) placeholder; ISO 281 factors e, X, Y from Schaeffler's deep groove ball bearing table with the 625-2Z's f0 12.4 (placeholder: Ooznest gives none); see "Bearings" |
| Carriage bearing layout | four wheels straddling the 2040's 40 mm face, centres 61.75 mm apart across the rail (40 mm + 21.75 mm), 100 mm along it on x_axis and y_axis (trolley box), 80 mm on lift_axis (lift carriage box); each wheel's two bearings 2.5 mm either side of its mid-plane | design geometry where stated (the trolley and lift carriage boxes); the carriage plates, the x carriage and the lift rail are not in the design | PLACEHOLDER layout, replaceable |
| Alternative parts (not used by the gantry) | `schaeffler_625_2z` C 1735 N, C0 671 N; `hiwin_mgn12h` guide C 3720 N, C0 5880 N, rated for 50 km | https://docs.rs-online.com/adf5/A700000009422811.pdf; https://damencnc.com/userdata/file/3455-3_HIWIN_MGN_and_MGW_Product_Catalog_2023.pdf | catalog only |

Design finding, lift belt (ruling 99 (e), brief M3-GV2): the lift belt carries (5.2207 kg design load with rope and end
fitting + 0.4064 kg carriage, hook and cell) x (9.81 + 0.05) m/s^2 = 55.5 N at G15's design load, 63.5 N on the lift
sizing rule (6.438 kg, Motors row), against the Gates GT2 6 mm recommended working tension of 26.22 N (111 N per inch
of 2M PowerGrip GT2, proportioned directly, the Gates summary's note 6). The same Gates figure gives 39.3 N at 9 mm,
52.4 N at 12 mm and 65.6 N at 15 mm (3 percent over 63.5 N): no GT2 width up to 12 mm covers it and 15 mm has no
margin, so no part is substituted; the 6 mm belt stays, flagged, and the belt width or a multi-fall lift is the gantry
team's call. The ultimate strength (1261 N at 6 mm before Gates' note 4, 1034 N after its 18 percent reduction for widths under 1/4 in) is far above it: a working-life finding, not a breakage.

Not sourced, kept as flagged placeholders: the linear encoder (no magnetic strip datasheet could be fetched; the
firmware's 60 000 counts/m would change with it), the rope end fitting mass, rope damping, belt and part masses not
published, the steppers' viscous damping, the amplifier's filter, the impact check parameters, the encoder mismatch
threshold, heartbeat and watchdog (firmware defaults), the belt damping ratio (0.01, ruling 78).

## Bearings

The carriage wheels' bearings (rows "Carriage bearings" and "Carriage bearing layout" above; declarations in
`designs/gantry/design.yaml` `x_axis`, `y_axis`, `lift_axis` `bearings`, part in
`mechsim/library/catalog/bearing.yaml`). Each wheel's axle is the child body's x, normal to its joint's travel
(the two bearings of a wheel sit 2.5 mm either side of its mid-plane along x), declared on every bearing: a rolling
bearing on a prismatic joint must now declare its axis (DES-054).

Equivalent load (brief M4-B1b, INT-013): the wheel bearings are deep groove ball bearings, so P = Fr at Fa / Fr <= e,
else X Fr + Y Fa, with e, X, Y at f0 Fa / C0r from Schaeffler TPI 165 (Deep Groove Ball Bearings, FAG Generation C,
page 7, "Factors e, X and Y", clearance CN, normal fits), https://docs.rs-online.com/fb28/A700000015028021.pdf:
f0 Fa / C0r 0.3, 0.5, 0.9, 1.6, 3, 6; e 0.22, 0.24, 0.28, 0.32, 0.36, 0.43; X 0.56; Y 2, 1.8, 1.58, 1.4, 1.2, 1;
linear between rows, held at the end rows. f0 12.4 is the Schaeffler 625-2Z datasheet's
(https://docs.rs-online.com/adf5/A700000009422811.pdf), borrowed for the Ooznest bearing of the same size:
PLACEHOLDER until Ooznest or the gantry team gives the wheel bearing's own. Before this the axial factor was a
placeholder 0, which left the axial share out of P. The joint's free component (the drive force along a prismatic
axis) is now removed at the joint origin before the reaction is shared.
The static safety factor uses the ISO 76 static equivalent load P0 = max(Fr, 0.6 Fr + 0.5 Fa) (the same Schaeffler
TPI 165, page 8, "Equivalent static bearing load": P0 = F0r, or 0.6 F0r + 0.5 F0a), no longer the dynamic P.

Wheel axial loading at G15 (this round's run, per bearing, design load carried): x_axis about 85 N peak and 43 N mean
axial against 13 to 18 N peak and 5 to 12 N mean radial (the wheels on the 2040's face carry the x carriage's side
load along their axles); y_axis 5.8 to 6.3 N peak, 1.4 to 1.5 N mean axial against 13 to 14 N peak radial; lift_axis
under 0.9 N axial and 0.5 N radial.

Bearing life at G15 (INT-013; the case carries the design load, factor 1; evaluated from 1 s): the governing bearing
per axis, L10 in revolutions of the wheel, and the axis's least static safety factor s0 = C0 / max P0 (before:
C0 / max P, the dynamic load):

| Axis | Before (axial share not counted, drive force shared) | After (ISO 281 factors, free component removed, ISO 76 P0) |
|---|---|---|
| x_axis | 1.87e12 (x_wheel_1b, P_eq 11.94 N), s0 29.9 | 7.37e9 (x_wheel_2b, P_eq 75.7 N, 1.3e9 repetitions of G15), s0 10.2 (x_wheel_2b, P0 53.1 N) |
| y_axis | 7.12e12 (y_wheel_3b, P_eq 7.65 N), s0 39.8 | 6.88e12 (y_wheel_3b, P_eq 7.74 N, 1.4e12 repetitions), s0 39.8 (y_wheel_1a, P0 13.7 N) |
| lift_axis | 8.5e17 (lift_wheel_1b, P_eq 0.155 N), s0 1109 | 5.7e16 (lift_wheel_1b, P_eq 0.382 N, 4.5e16 repetitions), s0 1109 (lift_wheel_1a, P0 0.489 N) |

The x axis's life falls by a factor of about 250 and its static factor to 10.2, above the default minimum of 1.
No repetition target is set (owed by the gantry team). The numbers rest on the placeholder layout, rolling diameter
and f0 above.

## Design rules (briefs M4-B2, M4-B3, INT-014 to INT-018, INT-038)

Build-time design rules in `designs/gantry/integrity.yaml` `rules:`, evaluated on every run's build before the first
step and by `mechsim validate` on a case. Every limit below is the rule's default and a placeholder, not sourced:
the gantry team owes its own.

| Rule | Limit (default) | Label | Gantry value | Flag |
|---|---|---|---|---|
| support_spacing | span / depth 20 | placeholder, not sourced | rail_x 12.5, rail_y 12.5 in the bending plane (0.5 m over the 2040's 40 mm vertical depth); 25 in the other plane (20 mm), not judged | within, severity fail |
| cantilever_ratio | overhang / depth 8 | placeholder, not sourced | no row: neither rail has a free end | none, severity fail |
| misalignment | 2 arcmin | placeholder, not sourced | not listed: the design declares no guide pair (one prismatic joint per axis) | none |
| clearance | min_clearance 0 m (bare interference) | placeholder, not sourced | 21 pairs judged, none flagged; least five: rail_x/y_motor_shaft 0.0284 m, frame/y_motor_shaft 0.0291 m, frame/lift_carriage 0.0400 m (0.0100 m before the 3 cm hang point, brief M4-X1a), frame/rail_y 0.0539 m, rail_x/trolley 0.0583 m (configurations in the rule's detail) | none, severity fail |
| tip_over | margin 0 m | placeholder, not sourced | -0.0565 m at x_axis 0, y_axis 0.5 m, lift_axis 0 since the 3 cm hang point (brief M4-X1a; -0.0520 m before: design load 5.2164 kg at the hook's rope point; centre of mass sum(m y) / sum(m) = (0.684 + 3.130) / 37.387 = 0.1020 m against the 0.05 m edge) | FLAGGED, shipped at warn |

Tip-over footprint: the design states no base, so the footprint is the frame posts' base corners (two 0.1 m square
posts at x 0 to 0.1 m and 0.6 to 0.7 m, y -0.05 to 0.05 m, z 0 in the frame's frame). FINDING (brief M4-B2):
free-standing as modelled (two in-line posts, no feet, a 30.5 kg stand-in frame) the gantry overturns beyond a
y_axis travel of about 0.18 m of its 0.5 m at the design load, about 19 N m at full travel; is the frame anchored (give the anchor pattern) or
free-standing (give the feet)? The rule stays at `warn` with its margin unchanged; the run bolts the frame to the
world through `frame_mount`, so no run tips.

Clearance pairs (brief M4-B3): the hook hangs on `hook_swing`, a spherical joint without limits, which the rule
cannot sample, so the hook's seven pairs (frame, rail_x, rail_y, trolley and the three motor shafts) are listed under
`ignore`. OWED: a swing limit (cone angle) for the hook, so its clearance can be judged; the G12 swing limit is a
placeholder too. Pairs joined directly by a joint (frame and rail_x, the carriages on their rails, the hook on the
lift carriage, each shaft on its mount) are not judged, by the rule.

## Round 5 (milestone 3): placeholders added, with their files

| Placeholder | Value | File |
|---|---|---|
| Rail damping ratio, both rails | 0.02, sourced since brief M3-GV (was 0.01, ruling 78) | `designs/gantry/design.yaml` `rail_x`, `rail_y` `flexible.damping_ratio` |
| Belt damping ratio, x, y and lift belts | 0.01 (ruling 78) | `designs/gantry/design.yaml` `x_belt`, `y_belt`, `lift_belt` `overrides.damping_ratio` |
| Rail calibration, per rail | computed from the sourced section since brief M3-GV (was 100 N for 1 mm, 50 Hz) | `designs/gantry/design.yaml` `rail_calibration` |
| Rail sections and fibre distances | 2040 extrusion since brief M3-GV (was 40 x 40 mm, 2e-8 m⁴, 0.02 m) | `designs/gantry/design.yaml` `rail_x`, `rail_y` `flexible.section` |
| Rail height | 1.2 m | `designs/gantry/design.yaml` `frame` posts, `rail_x_mount` |
| Fastener ratings | 8.23 kN, one M5 8.8 bolt, since brief M3-GV (was 2 kN) | `designs/gantry/integrity.yaml` `fastener.ratings` |
| Carriage bearing layout and wheel rolling diameter (round 6) | four V-wheels per axis, 61.75 mm by 100 mm (80 mm on the lift); 21.75 mm | `designs/gantry/design.yaml` `x_axis`, `y_axis`, `lift_axis` `bearings`; `mechsim/library/catalog/bearing.yaml` |
| Impact check parameters | factor 2.0, 50 N, 20 ms | `designs/gantry/integrity.yaml` `impact` |
| Rope end fitting mass | 1 g | `mechsim/library/catalog/rope.yaml` `rope_3mm_steel_generic` |
| Swing settle band (G12) | 0.01 rad | `test_cases/gantry/G12.yaml` `swing_settle_band` |
| Design load (G15) | 5.2164 kg, rated 4.536 kg x 1.15 | `test_cases/gantry/G15.yaml` `design_load_mass` |

## Round 5 findings the gantry team must answer (brief M3-X1f)

| Finding | Value against limit | What the team would have to give or change |
|---|---|---|
| Swing damping and settle limit (G12, ACC-026) | derived settle 1135 s from the E-stop's 0.0450 rad into the 0.01 rad band (the scheme's 0.16 percent per period is the only loss) against the 5 s placeholder; measured move_settle_x 5.208 s, estop_settle_x not settled by 30 s | The hook suspension's and rope's swing damping (and whether the firmware gets a settling or anti-sway policy), the settle time and the band |
| Rail section and strength: safety factor (G15, ACC-029) | rail_x 1.424 / 1.414 / 1.280 at 10 / 20 / 40 substeps (at 16.549 s when the E-stop drops the lift onto its lower limit; at 9.616 s, the move's start, at 40) against the 1.5 minimum; static (settled) 13.71 / 7.02 = 1.95; scaled by 2.04 over the peak dynamic ratio (ruling 73) 0.72 / 0.84 / 0.98 | A rail section modulus large enough for the verdict to hold under the validity bound (ruling 73 (a)): scaled by 2.04 over the peak dynamic ratio, rail_x needs about 1.5 / 0.72 = 2.1 times the placeholder's at the same strength (1.17 times only unscaled, which ignores ruling 73 (a)); in general, with a dynamic ratio of 1 any rail needs a static safety factor of 1.5 x 2.04 = 3.06 under this bound; or the printed PETG's real strength, or a lift hold that does not drop onto the limit at a stop |
| Rail damping and calibration: rail_y not valid (G15, ACC-029, ACC-030) | rail_y flagged from 8.31 s at every step size run: dynamic ratio 2.76 (10 substeps), 3.63 (20), 4.11 (40) against 2.04; the trolley starts the move 24 mm from rail_y's support, where its legitimate carried deflection is small | Each rail's measured damping and calibration (deflection and first frequency); with them the flag is re-judged; full coupling is milestone 4 (ruling 69) |
| Rail section placeholder inconsistent (G15, G12) | the stated second moment 2e-8 m⁴ is not the 40 x 40 mm square's: a solid 40 x 40 mm section has I = b h³ / 12 = 2.13e-7 m⁴; and the two rails' shared calibration (100 N for 1 mm at mid-span, 50 Hz) implies E = 3.2 GPa on rail_x (clamped-clamped) and 12.8 GPa on rail_y (pinned-roller) on that 2e-8 m⁴, one material at two moduli | The rails' real sections (shape, wall, second moments, fibre distances) and their measured calibration; the inconsistency is the team's to resolve, the simulator does not choose |
| Step train excites the belt mode (G12, ACC-025) | the firmware's whole steps of 12.5 micrometres (80 000 steps/m) ring each belt mode by q omega^2: the hook's acceleration over the first ramp reaches 3.32 m/s² in y (8.777 s, where the per-tick step-count beat crosses the 52.5 Hz y belt mode) and 0.56 in x, against about 0.099 m/s² for a smooth ramp; the swing stays within its bound | The drive's step size or microstepping, and the belts' measured damping |
| Fastening ratings (G15) | peak fastening loads 462 N (`frame_mount`) and 163 N (`rail_x_mount`) at 8.98 s against the 2 kN placeholder (479 N and 180 N at 20 substeps, 490 N and 191 N at 40): pass, also scaled by 2.04 over rail_x's ratio | Fastener grades, counts and ratings |
| Mount section (G15) | the strength row of `rail_x_mount` reads 53.6 MPa (safety factor 0.37) by putting the whole rail's reaction moment about the mount (46.8 N m settled) on the rail's own section, because no mount section exists (INT-005: plate theory owed); not a verdict on the mount | The mount's geometry and section (and the owner's plate-theory rule) |

The G1 to G4 runs at the gate used the placeholders above, so values can be replaced one at a time and re-run with
`uv run mechsim suite test_cases/gantry --design designs/gantry/design.yaml`.

## Air drag values (briefs M4-E13, M4-E13b; owner ruling M4-5)

Proposed; the owner confirms at the gate. None of these values has been checked against a source in this repository:
the sources named are candidates, not read.

| Value | Where | Candidate sources (not read) |
|---|---|---|
| Sphere C_d 0.47, Reynolds number 1e3 to 2e5 | `mechsim/builder/drag.py` `DEFAULT_COEFFICIENTS`, `REYNOLDS_RANGES`; BLD-042 | Hoerner, Fluid-Dynamic Drag, chapter 3; White, Fluid Mechanics, table 7.3 |
| Box C_d 1.05 (face-on cube, used for every direction), Reynolds number 1e4 to 1e6 | same; BLD-042; the case payload (BLD-036) | Hoerner, chapter 3; White, table 7.3 |
| Cylinder C_d 1.2 (long cylinder in cross flow), Reynolds number 1e3 to 2e5 | same; BLD-042 | White, table 7.3; Schlichting |
| Rope segment C_d 1.2 (default), Reynolds number 1e3 to 2e5; a thin rope at Reynolds number 20 to 200 reads 1.3 to above 2 | `ROPE_COEFFICIENT`; BLD-042 | Tritton 1959 (cylinders at Reynolds numbers 20 to 200); Schlichting |
| Air kinematic viscosity nu 1.5e-5 m^2/s (near 20 C) | `AIR_KINEMATIC_VISCOSITY`; BLD-042 | White, Fluid Mechanics (property tables) |
| Rope diameters 3 mm (`rope_3mm_steel_generic`), 1.5875 mm (`rope_1_16in_7x19_304`) | `mechsim/library/catalog/rope.yaml`; LIB-020 | the parts' nominal sizes |

The gantry states air since brief M4-X1a (`environment.air_density` 1.204 kg/m^3, sourced above): every case payload carries its box's drag (C_d 1.05, BLD-036) and `payload_rope` its segments' cross flow (`drag: {}`: the part's sourced 1.5875 mm, C_d 1.2), both coefficients placeholders, not sourced. OWED by the gantry team: the payload's real shape and drag coefficient (or `drag: none` on the cases' payloads), the rope's coefficient at its Reynolds number (about 1 to 10 at the gantry's 0.1 m/s, below the table's range), and the air density or ambient temperature (main table). Drag does not settle G12's swing (ACC-026: a settle limit or anti-sway policy stays owed, round 5 ruling 64).
