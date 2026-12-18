# The two-joint arm (DES-055)

The second reference design (acceptance criterion 5, ACC-044): a shoulder and an elbow in the vertical x-y plane,
built from the shipped library and data only, the generic `gear_pair` and `rotary_limit_switch` of round 8 ruling 1
included. Status draft while placeholders remain (round 8 ruling 6). Sizing: `docs/briefs/round-08/report-a0.md`
sections 3 and 4; oracles of record: `docs/spec/acc.md` ACC-046 to ACC-054; firmware: `firmware/app/arm/`, FW-062 to
FW-071 in `docs/spec/fw.md`.

| Item | Value |
|---|---|
| Frames | world y up, gravity -9.81 m/s^2 along y, every joint axis z; shoulder axis at world (0, 0.8 m, 0) |
| Angles | theta_1 (shoulder) link 1 from +x toward +y; theta_2 (elbow) link 2 relative to link 1; elbow-up = theta_2 <= 0 |
| Links | link 1 box 0.300 x 0.030 x 0.010 m, link 2 box 0.250 x 0.025 x 0.010 m, 6063-T5 (0.242100 kg, 0.168125 kg); wrist 20 mm cube (0.021520 kg), the case payload's carrier |
| Elbow drive | body on link 1 at the elbow, declared 0.902 kg: elbow motor 0.39, gear 0.11, brake 0.30, encoder 0.10, switch 0.002 kg (catalog values; the builder adds no catalog mass for a mounted part) |
| Drives | shoulder NEMA 23 `stepperonline_23hs22_2804s`, elbow NEMA 17 `stepperonline_17hs19_2004s1`, both on `step_dir_driver_generic` (16 microsteps) through `gear_pair_generic_20to1` |
| Brakes | `brake_24v_generic` on both motor shafts (round 8 ruling 2), vcc on the gated motor rail |
| Homing | `rotary_microswitch_generic` per joint, active below shoulder -1.6 rad and elbow -2.4 rad |
| Encoders | `encoder_600ppr_generic` per joint on the output side, 2400 counts per joint turn |
| Power | the gantry's chain: `motor_supply`, `estop` (no manual reset), `watchdog`, rail `motor_power` gated by both; `logic_psu` 3.3 V for the encoders |
| Pins | the STM32 H7's (`chips/stm32h7/chip.yaml`): the gantry's X and Y driver and encoder pins reused for the shoulder and the elbow; digital inputs PF0 shoulder switch, PF1 elbow switch, PF2 E-stop status; digital outputs PJ0 to PJ3 the drivers' direction and enable, PJ4 heartbeat, PJ5 and PJ6 the brake releases. The H7 board layer takes `digital_in[n]` from PFn and drives `digital_out[n]` on PJn, and a channel is its binding's index within its mode, so each mode's digital pins are bound in line order from line 0 (brief M5-K5c) |
| Loads | rated 0.5 kg, design load 0.575 kg (round 8 ruling 3) |
| Operator lines | `target <x> <y>` (metres from the shoulder axis), `joints <t1> <t2>` (radians), `home`, `reset`; out `status <state> <fault>`, `current_joints <t1> <t2>` |

## Oracles (closed form, from the data, before any run; ACC-048, ACC-050, ACC-054)

| Oracle | Value |
|---|---|
| Worst-pose torques, extended arm, design load | tau_1 = g [m_1 c_1 + m_E l_1 + (m_2 + m_w + m_p) l_1 + m_2 c_2 + (m_w + m_p) l_2] = 6.9393 N m; tau_2 = g [m_2 c_2 + (m_w + m_p) l_2] = 1.6691 N m |
| Shaft load torques at standstill (tau / n) | shoulder 0.34697 N m, elbow 0.08346 N m (rated load: 0.32673, 0.07426) |
| Holding margins (T_h n / tau) | shoulder 3.63, elbow 7.07 |
| Brake margins (T_b n / tau, no efficiency credit) | shoulder 0.6 / 0.34697 = 1.73 with its `brake_torque` overridden to 0.6 N m (round 8 ruling 12, a placeholder; the catalog's 0.5 N m gave 1.44, below the 1.5 minimum), elbow 5.99 |
| Pull-out margins lifting through horizontal at 0.4 rad/s, 1 rad/s^2 (76.39 rpm at the motor) | the curve taken as net of the motor's viscous torque (round 8 ruling 14), the payload's offset counted: shoulder 0.80907 / 0.40376 = 2.00 at the ramp's end, 2.09 at cruise (as built the fifth microstep's step stalls it at 1.99 times the design-load demand); elbow 3.05 at the curve's 60 rpm dip, 3.81 at cruise |
| Overload bounds (ACC-054, the payload's offset counted, round 8 ruling 14) | the shoulder stalls lifting at cruise above 1.835 kg (1.974 kg steady, less the fifth microstep's drive-torque step); its brake (0.6 N m) slips above 1.503 kg; the A9 payload is 2.5 kg |
| IK, (0.40, 0.10) m, elbow-up | theta_1 = 0.891231 rad, theta_2 = -1.453863 rad; FK (0.400000, 0.100000) m |
| Resolution | step 9.817e-5 rad at the joint (7.9e-5 m at the end point); encoder count 2.618e-3 rad (2.09 mm worst at the end point) |
| Static sag, extended, design load | gear (tau_1 (l_1 + l_2) + tau_2 l_2) / k = 2.117 mm; motor lag 0.187 mm |

A case reads the end point as `pose:wrist.x` and `.y`, the displacement from the reference configuration (both joints
at zero, the arm along +x): a target (x, y) from the shoulder axis is `pose:wrist.x` = x - 0.55 m, `pose:wrist.y` = y.

## Placeholders

The gear part (20:1, efficiency 0.90, 2000 N m/rad, no backlash; round 8 ruling 5), every body's geometry and the
elbow drive's mass budget, joint friction, damping and backlash (zero), the joint limits and the home switches' angles,
the brake (0.5 N m, 20 ms engage, 30 ms release, 0.3 kg; the shoulder's `brake_torque` overridden to 0.6 N m, round 8 ruling 12), the encoder's mass, and the driver's current: the arm inherits
`step_dir_driver_generic` at most 2 A against the NEMA 23's 2.8 A rating (round 8 ruling 8, open as on the gantry).

## Constraints carried from brief M5-G1

- Each gear's `input` mount is on the motor's spin joint, `output` on the link body; positive N turns the shaft N times
  the link's angle in the same direction.
- Every switched or encoded revolute joint is placed with zero twist about its own axis and starts inside (-pi, pi];
  the core's angle reader no longer needs it (it primes from the joint coordinate, SIG-030, BLD-035), so this is a
  convention of the design, not a limit.
- A brake's drive reaches physics one tick late: a held link starts on its static gear stretch (`physics.static_start`)
  or expects a brief initial slip. Both brakes have vcc on the motor rail and a bound release pin.
- At 1 ms the elbow gear's stiff mode is unresolved (x = 0.21 on the output inertia) and numerically damped: expected.
- At rest the gear's efficiency switch is regularised (ruling 47): the shaft load torque creeps to tau / n with a time
  constant of seconds (about 6 s on the shoulder at the design load), so a hold judges it after a settle.
