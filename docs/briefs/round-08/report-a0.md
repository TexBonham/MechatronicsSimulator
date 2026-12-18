# M5-A0 report: the two-joint arm, design study

Brief `docs/briefs/round-08/m5-a0.md`. Read-only study, 2026-12-18, branch `round/08-milestone-5`. Scratch files are
under `/home/user/scratch-08-a0/`. Commands ran from the repository root as `uv run --no-sync mechsim ...`.

Short answer: **no shipped data path puts motor torque on a revolute joint today.** Each path is refused, at
validation, at build or when the run is assembled. The smallest generic closure is a `gear_pair` transmission type.
The engine and the native translation already carry a gear pair; only a catalog type, a builder branch and one wiring
helper are missing. A second, smaller gap concerns homing: a limit switch on a revolute joint can only be given its
position as a length.

## 1. Can a shipped part drive a revolute joint from data?

No. Every route was tried:

| Route | Scratch design | Validate | Build or run | Refused by |
|---|---|---|---|---|
| Stepper `shaft` mount bound directly to the revolute arm joint (direct drive) | `arm_a/design.yaml`, case `arm_a/hold.yaml` | `valid design` | run: `run error: actuator 'shoulder_motor': 0 transmissions on shaft 'shoulder'` | `mechsim/testing/core_wiring.py:539-543` (a stepper needs exactly one transmission on its shaft joint). The C++ stepper also requires one: `core/signals/src/stepper.cpp:119-122`, contract at `core/signals/include/mechsim/signals/stepper.hpp:56` ("checked to exist") |
| Stepper on its own motor shaft joint, `belt_pulley` from that shaft to a body on the revolute shoulder | `arm_b/design.yaml`, case `arm_b/hold.yaml` | `valid design` | build: `physics model: transmission 'shoulder_belt': driven joint 'shoulder' must be prismatic, is revolute` | `mechsim/physics/neutral.py:640` (`DRIVEN_JOINT_TYPES`: belt_pulley and lead_screw drive prismatic joints only), message at `:905` |
| A gear named from data (`type: gear_pair`) | `arm_c_gear/design.yaml` | `components[2].type: unknown component type 'gear_pair'` | not reached | No catalog type. The builder would not emit one anyway: `mechsim/builder/physics.py:844-848` turns `belt_pulley` into `pulley_radius` and every other transmission into a lead-screw `lead` |
| A closed linkage (a slider on a belt or lead screw pushing a link) | not run | refused by design | | `mechsim/design/schema.py:1665` ("is in a joint cycle"). `mechsim/builder/CLAUDE.md` "Later: loops as constraints (BLD-004)" |
| `lead_screw` to a revolute joint | not run (same check as the belt) | | build refusal as for the belt | `neutral.py:640` |

What exists below the missing layer:

- The engine couples "Revolute shaft to Prismatic or (gear) Revolute output" (`core/engine/CLAUDE.md:158`). It is
  tested in `core/engine/tests/test_transmissions.cpp`, section "Gear pair" at line 329.
- The neutral model has `GearPair` (`neutral.py:628`): ratio = shaft angle / driven angle, rotational stiffness,
  angular backlash, rotational damping.
- The native adapter translates it (`mechsim/physics/native/translate.py:926`, element kind
  `transmission.gear_pair` at `:63`).
- What is missing is everything above the neutral model: a catalog type, a builder branch, and the brake wiring
  helper (`core_wiring.py:380-385`, `_metres_per_radian`). That helper raises "a gear_pair drives no prismatic joint"
  for any brake on a gear's shaft.

Related findings from the same runs:

- **A brake directly on a revolute joint that no transmission drives is supported.** The code path is
  `core_wiring.py:22-23` and `brake_parameters` at `:388-401`. Scratch `arm_d/design.yaml` (a brake `acts_on` the
  shoulder, no motor) validates. Its run stops at `KernelConfigError: party 'signals' consumes
  'controller.pin_outputs', which no party publishes`. Any design whose components need the signal layer needs a
  firmware controller, and the native run builds `mechsim_fw_<design name>` on demand
  (`core_wiring.py:876-877`). I started no firmware build, as the brief asks, so this path rests on code, not on a run.
- **Direct drive is wrong even where it builds.** The builder sets the shaft body's axial inertia to the rotor
  inertia (`physics.py:921`, `with_rotor`). It also refuses declared mass properties on a shaft body (`:906`). On a
  direct-drive link, this would replace the link's own centroidal inertia about the axis with the 3e-5 kg m^2 rotor.
- **Limit switch on a revolute joint (a homing gap).** In `arm_c`, `senses.position: -1.5 rad` is refused:
  `components.3.senses.position: quantity '-1.5 rad' has no unit; expected [length]` (`schema.py:953`,
  `position: Length`). The same switch written as `-1.5 m` on the revolute joint validates. The signal layer then
  compares the raw angle against the number (`core/signals/src/sensors.cpp:234`, `toward = x - params_.position`),
  so a metre value would silently stand in for radians, against invariant 3. The `limit_switch` type's `resolution`
  is also a length (`limit_switch.yaml:12`). A rotary `incremental_encoder` on a revolute joint is supported
  (`core_wiring.py:330-337`).

## 2. The library gap and the options

### G1: `gear_pair` transmission (smallest closure; engine, neutral model and translation exist)

- Catalog: `mechsim/library/catalog/gear_pair.yaml`, category `transmission`. Parameters:
  - `ratio`: dimensionless, shaft over driven angle, sign for direction.
  - `efficiency`.
  - `stiffness`: N m/rad at the output.
  - `backlash`: an angle.
  - `self_locking`: false. The category requires the flag (`mechsim/library/schema.py:88`); the neutral `GearPair`
    has no lock.
  - `slip`: default 0.
  - `damping_ratio`.
  - mounts `input` (shaft) and `output` (body).
  - one placeholder part, `planetary_20_1_generic`: ratio 20, efficiency 0.90, 2000 N m/rad, backlash 0.
- Builder (`mechsim/builder/physics.py:794` `_transmission`): a `gear_pair` branch writing `ratio`, stiffness
  `N*m/rad` and backlash `rad`. The damping `D = 2 zeta sqrt(k I)` needs the driven subtree's inertia about the
  driven axis, not the subtree mass `_damped` uses today. Either add that, or refuse `damping_ratio > 0` on a gear
  for now.
- Wiring (`mechsim/testing/core_wiring.py:380-413`): the brake's A0 on a gear's shaft becomes
  `1 / (J + I_driven / n^2)`.
- Specs and tests: LIB and BLD rows, and a unit test that the build emits `GearPair` and refuses a prismatic output.
  Add a reference test of a geared link: static shaft torque `m g c / n` at standstill, `m g c / (n eta)` while
  lifting (engine gain n at zero speed, n / eta driving, `core/engine/CLAUDE.md:159-161`), and the brake holding
  `m g c / n`.
- Size: about 60 YAML lines, 40-60 lines across the builder and wiring, 150-250 test lines, three spec rows. That is
  one module-writer brief (round-7 median about 317K) plus a stage review. No C++ change.
- Proves: criterion 5 as written, a driven two-joint arm, with the gear as a general addition.

### G2: direct drive (larger)

- `core_wiring.py:541-543` would accept zero transmissions. The C++ stepper's `transmission` becomes optional
  (`stepper.hpp:67`, `stepper.cpp:119`). The rotor-inertia rule changes for a link body (`physics.py:921`), or a hub
  body is required.
- The torque would come from a geared-stepper part of the existing type, as data. An ideal gearbox of ratio n is
  exactly a stepper with step angle / n, torques x n, rotor inertia and viscous damping x n^2, and curve speeds / n.
  The type's `step_angle` minimum of 0.1 deg caps n at 18.
- This touches `core/` (C++), and the gearbox's compliance, backlash and efficiency go unmodelled. Not recommended.

### Rotary homing switch (separate, small)

Following the encoder precedent (ruling 32, `incremental_encoder` / `linear_encoder` split by dimension):

- a `rotary_limit_switch` catalog type with an angle `resolution` and the existing `limit_switch` plugin;
- `Senses.position` accepting an angle for it (`schema.py:953` and `SENSES_FIELDS` at `:958`, `schemas/design.json`
  regenerated);
- the wiring building it from its plugin.

About 40 code lines plus tests. A data-only alternative is hard-stop homing (see 3 and 6).

### Shipped-parts designs that show criterion 5 without G1

ACC-044's text names "the two-joint arm" (`docs/spec/acc.md:77`), so any of these needs a requirement edit:

- **Horizontal arm:** the same gap. The drive is missing, not the gravity load, so it proves nothing more.
- **Linkage through a lead screw or belt:** refused, because a closed loop is a joint cycle (above).
- **Crane jib:** slewing or luffing is a revolute drive, the gap again. A fixed flexible jib with a belt trolley and a
  belt hoist on a rope builds from data (`carries`, ropes, belts). It proves a second topology built from data, but
  the axes are the gantry's prismatic pattern.
- **Cart and pendulum:** a belt cart with a passive pole on a revolute joint read by the rotary encoder. It builds
  from data and proves gravity on a sensed revolute joint and an underactuated controller. It does not prove a driven
  revolute joint.

## 3. The arm, sized on the G1 closure (marked: needs `gear_pair`)

**Frames.** As the pendulum: world y up, gravity `[0, -9.81, 0] m/s**2`, every joint axis z. theta_1 is the
shoulder angle from +x toward +y. theta_2 is the elbow angle relative to link 1. The brief's vertical z is the design's
y. The shoulder is at world (0, 0.8 m, 0) on a `base` body fixed to world, so the hanging arm (0.55 m) clears y = 0.

**Bodies.** Primitive boxes. Masses are closed forms from the material records. The builder adds no catalog mass for
mounted components: grep found none, the gantry's motors add none, and `primitive_mass` takes only shapes.

| Body | Shape, material | Mass | com from its joint |
|---|---|---|---|
| link1 | box 0.300 x 0.030 x 0.010 m, `aluminium_6063_t5_extrusion` (typ 2690 kg/m^3) | m_1 = 0.242100 kg | c_1 = 0.150 m |
| elbow_drive | fixed to link1 at x = l_1; declared mass (NEMA 17 0.39 kg + gearhead 0.11 kg, placeholder) | 0.500 kg | on the elbow axis |
| elbow_motor_shaft | cylinder r 2.5 mm, l 20 mm, `bearing_steel_52100` (7810), on `elbow_motor_spin` coaxial with the elbow | 0.003067 kg | on the elbow axis |
| link2 | box 0.250 x 0.025 x 0.010 m, 6063-T5 | m_2 = 0.168125 kg | c_2 = 0.125 m |
| wrist | 20 mm cube, 6063-T5, fixed to link2 at x = l_2; carrier of the case payload; an `end_effector` instance (`hook_generic` or a gripper part of that type) | m_w = 0.021520 kg | at l_2 |
| shoulder_motor_shaft | as the elbow shaft, on `shoulder_motor_spin`, parent `base` (does not ride the arm) | 0.003067 kg | |

- l_1 = 0.300 m, l_2 = 0.250 m. Reach is 0.05 m to 0.55 m.
- m_E = 0.503067 kg (elbow drive plus shaft) at l_1.
- The case payload is fixed to the wrist at t = 0 (ruling 24). `with_payload` puts its box below the carrier at the
  reference pose, so with the arm horizontal its moment arm is l_2. A1 should confirm this in
  `mechsim/builder/payload.py`.

**Joints.**

- `shoulder`: revolute, base to link1, limits [-1.75, 1.75] rad.
- `elbow`: revolute, link1 to link2, limits [-2.5, 2.5] rad.
- Two motor spin joints.
- Friction, damping and backlash all 0 on the arm joints (the pendulum's form), unless the owner gives values.

**Drives.**

| Joint | Motor | Driver | Reduction | Brake |
|---|---|---|---|---|
| shoulder | `stepperonline_23hs22_2804s` (NEMA 23, 1.26 N m, rotor 3.0e-5 kg m^2) | `step_dir_driver_generic` (16 microsteps) | `gear_pair` 20:1, eta 0.90 (G1 placeholder) | `brake_24v_generic` (0.5 N m, placeholder) `acts_on: shoulder_motor_spin` (a brake on a transmission sits on its shaft, `schema.py:973`, ruling 29) |
| elbow | `stepperonline_17hs19_2004s1` (NEMA 17, 0.59 N m, rotor 8.2e-6) | same | 20:1 | owner decision 3: a second `brake_24v_generic` on `elbow_motor_spin` |

**Sensing.**

- `incremental_encoder` / `encoder_600ppr_generic` (0.15 deg, 2400 counts/rev) on each arm joint (output side), so
  gear slip and lost steps show.
- Homing per owner decision 2: a rotary switch (needs the closure), or hard-stop homing at the lower joint limit
  detected by the encoder.

**Power and E-stop chain** (the gantry's, `designs/gantry/design.yaml:1023-1032` and `:1189-1197`):

- `motor_supply` (`psu_24v_10a_generic`) feeds `estop` (`estop_relay_24v_generic`, `manual_reset: false`), then
  `watchdog` (`watchdog_24v_generic`), then both drivers' `vmot` and the brakes' `vcc`.
- Rail `motor_power` is gated by [estop, watchdog].
- `logic_psu` (3.3 V override) feeds the encoders. `controller_rail: logic`.
- `operator_link` is `uart_link_115200_generic`.

**Pins** (H7 as shipped, `chips/stm32h7/chip.yaml`). The gantry's X and Y pins are reused, so native and emulated
use the same board blocks:

| Signal | Pin | Mode |
|---|---|---|
| shoulder_driver.step / .dir / .enable | PK0 / PJ0 / PJ1 | pulse_output / digital_output |
| elbow_driver.step / .dir / .enable | PK1 / PJ2 / PJ3 | same |
| shoulder_encoder.channel_a / _b | PA15 / PB3 | counter_input |
| elbow_encoder.channel_a / _b | PA6 / PA7 | counter_input |
| shoulder_home.out, elbow_home.out (switch option only) | PF0, PF2 | digital_input |
| estop.status | PF6 | digital_input |
| watchdog.heartbeat | PJ6 | digital_output |
| shoulder_brake.release, elbow_brake.release | PJ7, PJ8 | digital_output (channels 5, 6 < 16, FW-035) |
| operator_link.uart_tx / uart_rx | PA9 / PA10 | uart_tx / uart_rx |

**Design-load rule** (a design choice, stated in the design as the gantry states `rated_load`):

- Rated load m_r = 0.500 kg (coordinator default, owner decision 4).
- Design load = rated + 15 % = 0.575 kg, used for hoist and joint sizing.
- No overload limit unless the owner adds a weight sensor (decision 5).

## 4. Oracles

Constants: g = 9.81 m/s^2, n = 20, eta = 0.90, m_p = 0.575 kg (design load).

**Static joint torques at the worst pose** (theta_1 = theta_2 = 0, arm horizontal). These are the brief's formulas,
with the elbow-drive and wrist masses added as explicit terms:

    tau_1 = g [m_1 c_1 + m_E l_1 + (m_2 + m_w + m_p) l_1 + m_2 c_2 + (m_w + m_p) l_2] cos(theta_1)   (extended arm)
          = 9.81 x [0.036315 + 0.150920 + 0.229394 + 0.021016 + 0.149130] = 9.81 x 0.586774 = 5.7563 N m
    tau_2 = g (m_2 c_2 + (m_w + m_p) l_2) cos(theta_1 + theta_2) = 9.81 x 0.170146 = 1.6691 N m

At the rated 0.5 kg: tau_1 = 5.3516 N m, tau_2 = 1.4852 N m.

The general pose form is:

    tau_1 = g [(m_1 c_1 + m_E l_1 + (m_2 + m_w + m_p) l_1) cos theta_1 + (m_2 c_2 + (m_w + m_p) l_2) cos(theta_1 + theta_2)]

**Forward kinematics** of the end point (the wrist origin) relative to the shoulder, in the design's x-y plane:

    x = l_1 cos theta_1 + l_2 cos(theta_1 + theta_2),   y = l_1 sin theta_1 + l_2 sin(theta_1 + theta_2)

**Inverse kinematics** (the firmware's, elbow-up branch):

    D = (x^2 + y^2 - l_1^2 - l_2^2) / (2 l_1 l_2),   theta_2 = -acos D
    theta_1 = atan2(y, x) - atan2(l_2 sin theta_2, l_1 + l_2 cos theta_2)

Worked target (0.40, 0.10) m: D = 0.116667, theta_1 = 0.891231 rad, theta_2 = -1.453863 rad, and the FK returns
(0.400000, 0.100000). At that pose the static torques are tau_1 = 3.9804 N m and tau_2 = 1.4118 N m.

**Torque margins** against the shipped pull-out curves:

- Joint cruise is 0.4 rad/s and acceleration 1 rad/s^2 (coordinator defaults, decision 7). The motor then runs at
  8 rad/s = 76.39 rpm. Curves are interpolated linearly between catalog points.
- The engine gain at zero speed is n, so holding takes tau / n. Lifting takes tau / (n eta).
- Inertias about the joints at the extended pose: I_1 = 0.264403 kg m^2, I_2 = 0.040794 kg m^2.

Shoulder:

- Standstill torque is 0.28781 N m, against 1.26 N m holding torque: margin 4.38.
- Lifting through horizontal:
  - gravity 5.7563 / 18 = 0.31979 N m;
  - viscous damping 8e-3 x 8 = 0.064 N m;
  - acceleration (I_1 / n^2) a n / eta + J a n = 0.01529 N m;
  - total 0.39908 N m.
- Pull-out at 76.39 rpm is 0.80907 N m (between 0.81 at 75 and 0.76 at 150). Margin 2.03 at the end of the ramp, 2.11
  at cruise.

Elbow:

- Standstill torque is 0.08346 N m, against 0.59 N m holding torque: margin 7.07.
- Lifting needs 0.09273 + 2e-3 omega + 0.00243 N m.
- The curve's dip of 0.30 N m at 60 rpm is the worst point of the ramp. The demand there is 0.10773 N m, margin 2.79.
- At cruise the pull-out is 0.36558 N m against 0.10873 N m demand, margin 3.36.

Brake holding with power cut, at the design load and standstill (shaft torque tau / n, no efficiency credit):

- shoulder 0.5 / 0.28781 = 1.74, above the design's 1.5 minimum safety factor and below the gantry's pull-out margin
  of 2;
- elbow (if braked) 0.5 / 0.08346 = 5.99.
- Without an elbow brake the forearm back-drives: the gear has no lock, and the stepper's `detent_torque` defaults
  to 0.

Overload bounds (for case 5):

- The shoulder stalls lifting at cruise above a payload of (((0.80907 - 0.064) x 18) / 9.81 - 0.270524) / 0.55
  = 1.994 kg.
- The shoulder brake slips above (0.5 x 20 / 9.81 - 0.270524) / 0.55 = 1.362 kg.
- 0.270524 kg m is the arm's moment without the payload.

**End-point resolution.**

- Step: 1.8 deg / 16 = 1.963495e-3 rad at the motor, 9.817477e-5 rad at the joint. Worst end-point increment is
  9.817e-5 x (0.55 + 0.25) = 7.85e-5 m (0.079 mm), 127 times inside the 1 cm criterion.
- Encoder: 0.15 deg = 2.618e-3 rad at the joint. Worst error is one count on each joint: 2.618e-3 x 0.55 +
  2.618e-3 x 0.25 = 2.09 mm, 4.8 times inside 1 cm.

Static error budget at the design load, arm horizontal:

- Gear compliance at the 2000 N m/rad placeholder: (5.7563 x 0.55 + 1.6691 x 0.25) / 2000 = 1.79 mm.
- Motor lag at K = T_h pi / (2 step): shoulder 63 N m/rad, elbow 29.5 N m/rad. This gives 0.13 mm + 0.04 mm.
- Total about 2.0 mm, inside 1 cm.
- Gear backlash adds up to its angle times the radius: 15 arcmin is 2.4 mm at 0.55 m. Gravity preloads it on one
  side.

**Step rate at cruise**: 4.07 microsteps per tick per axis, below the H7 board's cap of 64 per tick (FW-035).

## 5. The arm's test cases (draft rows for `docs/spec/acc.md`, after ACC-045)

| ID | Requirement | Source | Milestone | Tier | Tolerance |
|---|---|---|---|---|---|
| ACC-046 | Second design (arm), A1: for an end-point target sent at power on before homing, no actuator shall move and the refusal shall be reported (fault not_homed). | ACC-044; G1 pattern (ACC-001, ACC-002) | M5 | acceptance | 1 mm end-point hold band (coordinator default, the gantry's band) |
| ACC-047 | Second design (arm), A2: after `home`, each joint's origin shall lie within the tolerance of its true origin. | ACC-044; G2 pattern (ACC-003) | M5 | acceptance | 1 cm at the end point: abs(d theta_1)(l_1 + l_2) + abs(d theta_2) l_2 <= 1 cm (FK oracle) |
| ACC-048 | Second design (arm), A3: after homing, with the design load attached, the end point's final position for target (0.40, 0.10) m shall lie within the tolerance of the target. | ACC-044; G3 pattern (ACC-005) | M5 | acceptance | 1 cm (oracle: theta_1 0.891231 rad, theta_2 -1.453863 rad, elbow-up) |
| ACC-049 | Second design (arm), A4: a target outside the reach (r > 0.55 m or r < 0.05 m) or needing a joint beyond its limits shall be rejected with a reported fault, and no actuator shall move. | ACC-044; G4 pattern (ACC-007, ACC-008) | M5 | acceptance | 1 mm hold band |
| ACC-050 | Second design (arm), A5: holding the extended horizontal pose at the design load (0.575 kg), the end point shall stay within the tolerance and each shaft's load torque shall match the static oracle. | ACC-044; oracle 4 | M5 | acceptance | 1 cm drift over 5 s; shaft load torque within 2 % (coordinator default) of 0.28781 N m (shoulder) and 0.08346 N m (elbow) |
| ACC-051 | Second design (arm), A6: on motor power loss at the A5 pose, the brakes shall engage and the end point shall not drop beyond the tolerance. | ACC-044; G9 pattern | M5 | acceptance | engage within 20 ms (`engage_delay`); drop 1 cm (brake margins 1.74 / 5.99; needs decision 3) |
| ACC-052 | Second design (arm), A7: when the E-stop is pressed mid-move with the design load, motor power shall be cut within the relay delay, fault estop latched, and the end point shall not drop beyond the tolerance. | ACC-044; G7 pattern (ACC-013, ACC-014) | M5 | acceptance | 20 ms (`cutoff_delay`); drop 1 cm |
| ACC-053 | Second design (arm), A8: with the shoulder encoder stuck mid-move, the controller shall latch encoder_mismatch, stop at the deceleration limit and engage the brakes. | ACC-044; G10 pattern | M5 | acceptance | not set (coordinator default for the owner: mismatch threshold 0.02 rad = 11 mm at full reach) |
| ACC-054 | Second design (arm), A9: overload. Option (a), a wrist load cell (shipped TAL220B + HX711 chain): with a payload over the overload limit, a move shall be refused. Option (b), no weight sensor: with a 2.5 kg payload (above the 1.994 kg stall bound), a lift through horizontal shall end in encoder_mismatch. | ACC-044; G5 pattern; oracle 4 | M5 | acceptance | owner decision 5 |

**Mode.**

- ACC-046 to ACC-049 can run emulated on the H7: no fault injection, and the same as the gantry's G1-G4 emulated set
  (`docs/spec/fw.md:97`). The stretch is one of them, ACC-048 recommended.
- ACC-050 to ACC-054 run native only (power loss, E-stop, sensor faults, torque records).
- The run-twice criterion (ACC-045) needs no new row.

## 6. Firmware outline: `firmware/app/arm/`

**Files.**

- `arm.c`, `arm_config.h`.
- `channels.h`, generated by the builder for `designs/arm`. A unit test asserts it matches the builder, as
  `tests/unit/test_gantry_integration.py` does for the gantry (FW-031).
- A `mechsim_fw_add_app(mechsim_fw_arm ...)` line in `firmware/CMakeLists.txt` (beside `:73`). The runtime loads
  `mechsim_fw_<design name>` (`core_wiring.py:876-877`).
- `firmware/tests/test_arm.cpp` over an arm plant (the `test_gantry_plant.cpp` pattern).
- Nothing is included from `app/gantry/`; the arm copies its patterns.

**Reused as pattern.**

- The state machine NOT_HOMED, HOMING, READY, MOVING, FAULT, with the same codes and the design's
  `state_codes`/`fault_codes`.
- The ASCII line codec (`target x y`, `home`, `reset`; optionally `joints t1 t2` for the A5 pose, which sits on the
  reach boundary, D = 1).
- UART and event queues, the event codes (state_change, refused, fault_latched, motion_start, motion_end per axis).
- The heartbeat, E-stop handling and the brake release wait (`GANTRY_BRAKE_RELEASE_WAIT_MS` 50 ms).
- The encoder-mismatch supervisor.

**Channels.** `MECHSIM_CH_SHOULDER_DRIVER_STEP` and so on: two step/dir/enable sets, two A/B encoder pairs, estop
status, heartbeat, one or two brake releases, the UART, and two home switches if the switch closure lands.

**Control law.**

- At the command: the workspace check (0.05 <= r <= 0.55 m, joint limits), then IK as in 4, elbow-up.
- Each joint gets a Q16 trapezoid in microsteps, as the gantry does per axis. STEPS_PER_RAD = 3200 x 20 / 2 pi =
  10185.92, which is not an integer, so keep it as a Q16 scale.
- The two profiles are synchronised: the longer move sets the duration, and the other joint's speed and acceleration
  scale down.
- COUNTS_PER_RAD = 2400 / 2 pi = 381.97.
- No gravity feed-forward is needed: the stepper holds position.

**Homing.**

- Option (a), with the switch closure: each joint drives to its switch.
- Option (b), data-only hard stop: drive slowly toward the lower joint limit. Home is found when the encoder stops
  advancing while steps continue (N ticks with no count change). The engine's limit is a rigid row
  (`core/engine/CLAUDE.md:119`), so the origin is exact to the stall-detection lag plus the gear wind-up at stall.

**Tick budget** (H7, e = 6400 cycles at 64 MHz, held to 5120 by ruling 32).

- The gantry's worst ticks are G3 4099 cycles (three axes) and G12 4400 cycles (anti-sway) (`docs/spec/fw.md:97`).
- Estimate for the arm, two axes with no IMU, HX711 or anti-sway: 2800 to 3300 cycles per motion tick (44 to 52 %).
- Risk: a double-precision IK through newlib (two atan2, one acos, one sqrt) costs an estimated 1000 to 2500 cycles.
  On the command tick on top of a motion tick, that could pass 5120. Either solve the IK in fixed point
  (CORDIC plus `isqrt64`, a few hundred cycles), or solve it on the command tick and start the profiles on the next.
  A2 measures it.
- Straight-line Cartesian moves (IK every tick) are not recommended on the budget.

## 7. What "no new code" means here: files A1 and A2 would add or change

**Data (allowed).**

- `designs/arm/design.yaml`, `designs/arm/README.md`.
- `test_cases/arm/A1.yaml` to `A9.yaml`, `suite.yaml`, `README.md`, and a baseline if a G15-type check is wanted.
- New parts of existing types: an `end_effector` gripper part if wanted, and brake overrides (LIB-016).
- Spec rows: ACC-046 to ACC-054 in `docs/spec/acc.md`, an arm DES row (as the gantry's in
  `tests/acceptance/test_des_stubs.py:9`), FW rows for the arm firmware.

**Firmware (allowed, under `firmware/`).** `firmware/app/arm/*`, the `firmware/CMakeLists.txt` app line, and
`firmware/tests/test_arm*.cpp`.

**Test code (allowed; generalise, do not fork).**

- `tests/acceptance/emulated_support.py:26` hard-codes `GANTRY = test_cases/gantry` and `GANTRY_TICK_HZ`. Make the
  folder a parameter for the arm's emulated case.
- `tests/acceptance/test_acc_stubs.py:35` (`GANTRY_CASES`) and the other gantry paths in that file stay; the arm adds
  its own stubs.
- A `channels.h` equality test for the arm.
- These are test code, not simulator code.

**Gaps (`core/`, `mechsim/`, `schemas/`; plan assumption 4).**

- G1, for any driven arm:
  - `mechsim/library/catalog/gear_pair.yaml`. A new type, although its file is YAML, because it needs the code below.
  - `mechsim/builder/physics.py` (`_transmission` :794, `_damped`).
  - `mechsim/testing/core_wiring.py` (`_metres_per_radian` :380, brake A0).
  - Unit and reference tests, LIB and BLD rows.
- Only with switch homing: `mechsim/design/schema.py` (`Senses.position` :953, `SENSES_FIELDS` :958),
  `schemas/design.json` regenerated, a `rotary_limit_switch` catalog type, and its wiring in `core_wiring.py`.
- Simulator code that names the gantry: none found. The app target is generic (`core_wiring.py:876`, DES-040), and
  `designs/README.md` names the gantry only in prose.
- Not checked: whether an integrity check iterates transmissions assuming belts (for example belt tension). A1 should
  grep `mechsim/integrity/` before adding a gear.

## Recommendation for A1

- Take G1 first, as a small gap brief ahead of the arm. Its pieces:
  - a `gear_pair` catalog type with one placeholder part;
  - the builder branch emitting the neutral `GearPair`, whose engine and native translation are already tested;
  - the brake A0 helper generalised to a reflected inertia;
  - a reference test of a geared link against `m g c / n`.
- Then build the arm in section 3:
  - links 0.30 m and 0.25 m of 6063-T5 box, a 0.5 kg elbow drive, a NEMA 23 shoulder and a NEMA 17 elbow, each
    through 20:1;
  - rotary encoders on the joints, the gantry's power, E-stop and watchdog chain, and the gantry's X and Y pins;
  - rated load 0.5 kg, design load 0.575 kg;
  - held to the oracles in section 4: tau_1 = 5.7563 N m, tau_2 = 1.6691 N m, pull-out margins 2.03 and 2.79, brake
    margin 1.74, end-point resolution 0.079 mm (steps) and 2.09 mm (encoder).
- Home on the hard stop with the encoder, unless the owner wants the rotary-switch closure as well.
- Put a brake on both motor shafts, so the power-loss case holds the whole arm.
- Run ACC-046 to ACC-049 native, with ACC-048 the emulated stretch. Run ACC-050 to ACC-054 native.
- Keep moves joint-interpolated, with the IK in fixed point, inside the tick budget.

## Owner decisions raised

1. **Revolute drive gap.**
   - (a) G1 `gear_pair` closure: recommended as the smallest, with no C++ change.
   - (b) G2 direct drive with a geared-stepper part: touches `core/signals` C++, and leaves the gearbox unmodelled.
   - (c) A substitute shipped-parts design: needs ACC-044's text changed, since it names the arm, and proves less.
2. **Homing.**
   - (a) A rotary limit-switch closure: schema, a catalog type, wiring.
   - (b) Hard-stop homing with the encoder: data and firmware only.
   - Writing an angle as a length is not an option (invariant 3).
3. **Elbow brake.** A shoulder-only brake (the default) lets the forearm fall on power loss. Either add a second
   shipped brake on the elbow shaft (data), or accept the drop in ACC-051 and ACC-052.
4. **Rated load and margins.**
   - Rated 0.5 kg, design load 0.575 kg (coordinator default).
   - The placeholder 0.5 N m brake holds the shoulder at 1.74, against the 1.5 minimum and a margin of 2 if wanted. A
     `brake_torque` override is data.
5. **Overload case.** (a) The shipped wrist load-cell chain for a G5-style refusal; (b) stall detection with a 2.5 kg
   payload; (c) drop the case.
6. **Gear part values.** Placeholders (20:1, eta 0.90, 2000 N m/rad, backlash 0), or a sourced planetary datasheet.
   The values set the 1.79 mm compliance term and any backlash term.
7. **Motion defaults.** Joint cruise 0.4 rad/s and 1 rad/s^2, joint-interpolated moves, elbow-up IK, and a `joints`
   message for the boundary pose.
8. **Design status.** Release with every value stated, or draft with open parameters as the gantry.
9. **Inherited from the gantry.** The NEMA 23 part is rated 2.8 A, and its curve was taken at 2.5 A, but
   `step_dir_driver_generic` gives at most 2 A. The arm would inherit this; confirm or source a driver part.

## Scratch files

All validated with `uv run --no-sync mechsim validate <file>`. Runs used `uv run --no-sync mechsim run --design <file>
--out /home/user/scratch-08-a0/runs <case>`.

- `/home/user/scratch-08-a0/arm_a/design.yaml`, `arm_a/hold.yaml`: direct drive. Valid, then the run error in 1.
- `/home/user/scratch-08-a0/arm_b/design.yaml`, `arm_b/hold.yaml`: belt to revolute. Valid, then the build error
  in 1.
- `/home/user/scratch-08-a0/arm_c_gear/design.yaml`: refused, unknown type `gear_pair`.
- `/home/user/scratch-08-a0/arm_c/design.yaml`: a switch at `-1.5 rad` is refused (needs a length). At `-1.5 m` the
  design validates, the unit-blind case.
- `/home/user/scratch-08-a0/arm_d/design.yaml`, `arm_d/hold.yaml`: a brake on the revolute shoulder, no motor.
  Valid; the run needs a firmware controller (`KernelConfigError`, see 1).
