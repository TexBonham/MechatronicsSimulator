/* Gantry controller parameters. Every value marked PLACEHOLDER belongs to an open parameter of the gantry design
 * (docs/spec/fw.md, Open parameters; designs/gantry/design.yaml open_parameters) and is overridable at build time;
 * values marked "gantry team 2026-11-11" are the team's answers (docs/gantry-team-inputs.md).
 * Lengths in micrometres, speeds in micrometres per second, accelerations in micrometres per second squared.
 */
#ifndef GANTRY_CONFIG_H
#define GANTRY_CONFIG_H

#include "mechsim_board.h"
#include "channels.h"

/* Gantry team 2026-11-11: workspace_x, workspace_y 0.5 m each (FW-016). Targets in [0, limit] inclusive are accepted. */
#ifndef GANTRY_WORKSPACE_X_UM
#define GANTRY_WORKSPACE_X_UM 500000
#endif
#ifndef GANTRY_WORKSPACE_Y_UM
#define GANTRY_WORKSPACE_Y_UM 500000
#endif

/* PLACEHOLDER: per-axis step scale, 200 full steps at 16 microsteps on every axis, every axis belt-driven (gantry team
 * 2026-11-11, no lead screw): GT2 20-tooth pulley, 40 mm/rev, so 3200 / 0.04 m = 80000 steps/m on X, Y and the lift.
 * The step angle and pulley stay placeholders. */
#ifndef GANTRY_STEPS_PER_M_X
#define GANTRY_STEPS_PER_M_X 80000
#endif
#ifndef GANTRY_STEPS_PER_M_Y
#define GANTRY_STEPS_PER_M_Y 80000
#endif
#ifndef GANTRY_STEPS_PER_M_LIFT
#define GANTRY_STEPS_PER_M_LIFT 80000
#endif
/* PLACEHOLDER: counts per metre of the frame-side linear encoders (encoder_placement axis side, gantry team
 * 2026-11-11, ruling 32). */
#ifndef GANTRY_COUNTS_PER_M_X
#define GANTRY_COUNTS_PER_M_X 60000
#endif
#ifndef GANTRY_COUNTS_PER_M_Y
#define GANTRY_COUNTS_PER_M_Y 60000
#endif
#ifndef GANTRY_COUNTS_PER_M_LIFT
#define GANTRY_COUNTS_PER_M_LIFT 60000
#endif

/* PLACEHOLDER: after the brake release output goes high the lift issues no steps for this long, so it never steps
 * against a brake still engaged (the catalog brake's release delay 30 ms, plus margin) (FW-018, FW-024). */
#ifndef GANTRY_BRAKE_RELEASE_WAIT_MS
#define GANTRY_BRAKE_RELEASE_WAIT_MS 50
#endif

/* Gantry team 2026-11-11: acceleration and deceleration limit 0.05 m/s^2 (FW-022), cruise speed 0.1 m/s. */
#ifndef GANTRY_MAX_ACCEL_UM_S2
#define GANTRY_MAX_ACCEL_UM_S2 50000
#endif
#ifndef GANTRY_MAX_SPEED_UM_S
#define GANTRY_MAX_SPEED_UM_S 100000
#endif
/* Gantry team 2026-11-11: slow-down zone at each travel end, 50 mm, and its speed cap 0.05 m/s (FW-023). */
#ifndef GANTRY_SLOW_ZONE_UM
#define GANTRY_SLOW_ZONE_UM 50000
#endif
#ifndef GANTRY_SLOW_SPEED_UM_S
#define GANTRY_SLOW_SPEED_UM_S 50000
#endif
/* Gantry team 2026-11-11: homing approach speed 0.02 m/s, and the travel after which a missing switch faults the
 * homing, 10 cm (FW-014). */
#ifndef GANTRY_HOMING_SPEED_UM_S
#define GANTRY_HOMING_SPEED_UM_S 20000
#endif
#ifndef GANTRY_HOMING_MAX_TRAVEL_UM
#define GANTRY_HOMING_MAX_TRAVEL_UM 100000
#endif

/* PLACEHOLDER: electrical levels of the switches and drivers. */
#ifndef GANTRY_SWITCH_ACTIVE_LEVEL
#define GANTRY_SWITCH_ACTIVE_LEVEL MECHSIM_LEVEL_HIGH
#endif
#ifndef GANTRY_DIR_POSITIVE_LEVEL
#define GANTRY_DIR_POSITIVE_LEVEL MECHSIM_LEVEL_HIGH
#endif
#ifndef GANTRY_DIR_NEGATIVE_LEVEL
#define GANTRY_DIR_NEGATIVE_LEVEL MECHSIM_LEVEL_LOW
#endif
#ifndef GANTRY_ENABLE_ACTIVE_LEVEL
#define GANTRY_ENABLE_ACTIVE_LEVEL MECHSIM_LEVEL_HIGH
#endif
#ifndef GANTRY_ENABLE_INACTIVE_LEVEL
#define GANTRY_ENABLE_INACTIVE_LEVEL MECHSIM_LEVEL_LOW
#endif

/* Gantry team 2026-11-11: ticks between `position x y` status lines in READY and MOVING (FW-029). */
#ifndef GANTRY_STATUS_PERIOD_TICKS
#define GANTRY_STATUS_PERIOD_TICKS 100u
#endif

/* Operator choice (gantry team 2026-11-11): new target while MOVING (FW-026), reject or hold one queued target;
 * default reject. */
#define GANTRY_POLICY_REJECT 0
#define GANTRY_POLICY_QUEUE 1
#ifndef GANTRY_NEW_TARGET_POLICY
#define GANTRY_NEW_TARGET_POLICY GANTRY_POLICY_REJECT
#endif

/* PLACEHOLDER: lift while X or Y (or the lift) is MOVING (FW-027 owed by the gantry team), same shape as FW-026. It
 * follows the new-target policy unless set on its own; both share the one queue slot. */
#ifndef GANTRY_LIFT_WHILE_MOVING_POLICY
#define GANTRY_LIFT_WHILE_MOVING_POLICY GANTRY_NEW_TARGET_POLICY
#endif

/* Gantry team 2026-11-11: lift travel 0.5 m from the lift home (min) switch, positive up. */
#ifndef GANTRY_LIFT_TRAVEL_UM
#define GANTRY_LIFT_TRAVEL_UM 500000
#endif

/* The load amplifier's frame channel, the E-stop status input (1 = motor rail live) and the brake release output
 * (1 = released), each the generated macro of the design's binding. */
#ifndef GANTRY_FRAME_LOAD
#define GANTRY_FRAME_LOAD MECHSIM_CH_LOAD_AMP_FRAME
#endif
#ifndef GANTRY_CH_ESTOP_STATUS_IN
#define GANTRY_CH_ESTOP_STATUS_IN MECHSIM_CH_ESTOP_STATUS
#endif
#ifndef GANTRY_CH_BRAKE_RELEASE_OUT
#define GANTRY_CH_BRAKE_RELEASE_OUT MECHSIM_CH_LIFT_BRAKE_RELEASE
#endif
/* The design already binds the watchdog heartbeat, so this aliases the generated channel. */
#ifndef GANTRY_CH_HEARTBEAT_OUT
#define GANTRY_CH_HEARTBEAT_OUT MECHSIM_CH_WATCHDOG_HEARTBEAT
#endif

/* Load cell scale in HX711 counts (FW-061), from the REPLACEABLE sourced parts (no weight sensor declared by the gantry
 * team, 2026-11-11): TAL220B 1.0e-3 V/V x 5 V over 5 kg = 1.0e-3 V/kg; HX711 channel A gain 128, 2^23 counts over
 * 0.5 x 5 V / 128, so 429496.73 counts per kg (docs/spec/fw.md Open parameters). Gantry team 2026-11-11: overload
 * limit = rated 10 lb (4.536 kg) + 15 percent = 5.216 kg (FW-018, FW-019), 2240254.94 counts at the exact scale. Over
 * the limit means strictly above it: counts x 1000 > 5216 x 429497 puts the threshold at 2240256.35 counts, so the
 * trip is at 2240257 counts or more (5.216005 kg). Mid-lift it must hold for GANTRY_OVERLOAD_TICKS ticks of the last
 * conversion read; one over-limit conversion is held between reads, so it counts for both ticks. */
#ifndef GANTRY_LOAD_COUNTS_PER_KG
#define GANTRY_LOAD_COUNTS_PER_KG 429497
#endif
/* The frame_read code of each load read: 25 pulses, channel A at gain 128 for the next conversion (FW-061). */
#ifndef GANTRY_LOAD_FRAME_SELECT
#define GANTRY_LOAD_FRAME_SELECT 25u
#endif
#ifndef GANTRY_LOAD_ZERO_COUNTS
#define GANTRY_LOAD_ZERO_COUNTS 0
#endif
#ifndef GANTRY_OVERLOAD_LIMIT_MILLIKG
#define GANTRY_OVERLOAD_LIMIT_MILLIKG 5216

#endif
#ifndef GANTRY_OVERLOAD_TICKS
#define GANTRY_OVERLOAD_TICKS 2u
#endif

/* The IMU on the design's I2C bus (FW-060): the generated bus index and 7-bit address of the design's binding. */
#ifndef GANTRY_IMU_BUS
#define GANTRY_IMU_BUS MECHSIM_CH_IMU_BUS
#endif
#ifndef GANTRY_IMU_ADDRESS
#define GANTRY_IMU_ADDRESS MECHSIM_CH_IMU_ADDRESS
#endif
/* LSM6DSO registers (DS12140 Table 20): CTRL1_XL, CTRL2_G, and OUTX_L_G, the first of the 12 output bytes (gyroscope
 * x, y, z then accelerometer x, y, z, each 16-bit two's complement, low byte first). */
#define GANTRY_IMU_REG_CTRL1_XL 0x10u
#define GANTRY_IMU_REG_CTRL2_G 0x11u
#define GANTRY_IMU_REG_BURST 0x22u
/* CTRL3_C 0x44: BDU (bit 6), so an output word's two bytes always come from one sample and a burst never mixes two,
 * with IF_INC (bit 2, its reset value) kept for the burst's auto-increment; written first (FW-060). */
#define GANTRY_IMU_REG_CTRL3_C 0x12u
#ifndef GANTRY_IMU_CTRL3_C
#define GANTRY_IMU_CTRL3_C 0x44u
#endif
/* CTRL2_G 0x60: ODR_G 0110 = 416 Hz, FS_G 00 and FS_125 0 = +-250 dps (8.75 mdps/LSB). CTRL1_XL 0x68: ODR_XL 0110 =
 * 416 Hz, FS_XL 10 = +-4 g (0.122 mg/LSB). The swing at sqrt(g / L) = 5.15 rad/s (0.82 Hz) and 0.1 rad peaks at
 * 0.515 rad/s (29.5 dps), so +-250 dps leaves 8.5 times margin at 1.53e-4 rad/s per LSB; 416 Hz samples every 2.4 ms,
 * at most 0.012 rad of swing phase old (FW-060). */
#ifndef GANTRY_IMU_CTRL2_G
#define GANTRY_IMU_CTRL2_G 0x60u
#endif
#ifndef GANTRY_IMU_CTRL1_XL
#define GANTRY_IMU_CTRL1_XL 0x68u
#endif
/* Conversions at those full scales: 8.75e-3 deg/s = 152.7163 urad/s per LSB; 0.122e-3 x 9.80665 m/s^2 = 1196.4113
 * um/s^2 per LSB. */
#define GANTRY_IMU_GYRO_SCALE_NUM 1527163
#define GANTRY_IMU_GYRO_SCALE_DEN 10000
#define GANTRY_IMU_ACCEL_SCALE_NUM 11964113
#define GANTRY_IMU_ACCEL_SCALE_DEN 10000
/* PLACEHOLDER: consecutive failed IMU transactions (NACK, ERROR or refused) that fault the sensor (FW-060). */
#ifndef GANTRY_IMU_FAULT_REPLIES
#define GANTRY_IMU_FAULT_REPLIES 3u
#endif
/* Bus request tags of the IMU's transactions. */
#define GANTRY_IMU_TAG_CTRL1_XL 1u
#define GANTRY_IMU_TAG_CTRL2_G 2u
#define GANTRY_IMU_TAG_READ 3u
#define GANTRY_IMU_TAG_CTRL3_C 4u

/* Anti-sway policy (FW-033; the derivation and the prediction in docs/spec/fw.md, Open parameters, anti-sway). The
 * swing is a pendulum of L = 0.37 m (the rope fitting 0.02 m below the hook_swing pivot, the 0.3 m rope, half the
 * 0.1 m payload box), omega_0 = sqrt(g / L) = 5.149 rad/s, period 1.220 s: theta'' + omega_0^2 theta = -a / L.
 * Rate feedback a = c theta' damps it at zeta = c / (2 L omega_0); c = L omega_0 = 1.905 m/s^2 per rad/s gives
 * zeta 0.5. Saturated at the axis limit a_max (FW-022) it is Coulomb friction on the swing, 4 a_max / g = 0.0204 rad
 * less amplitude per period, down to a_max / (c omega_0) = a_max / g = 0.0051 rad, then exp(-zeta omega_0 t) (0.39 s
 * time constant). Acceleration in um/s^2 = rate in urad/s x GANTRY_SWAY_RATE_GAIN_MILLI / 1000. */
#ifndef GANTRY_SWAY_RATE_GAIN_MILLI
#define GANTRY_SWAY_RATE_GAIN_MILLI 1905
#endif
/* Rates within three standard deviations of the gyroscope's noise count as no swing: 3.8e-3 dps/sqrt(Hz) x
 * sqrt(416 Hz / 2) = 0.0548 dps = 957 urad/s (SIG-045), 3 sigma 2870 urad/s; the swing it leaves is at most
 * 2870e-6 / omega_0 = 5.6e-4 rad, inside the 0.01 rad band. The rate beyond it drives the feedback. */
#ifndef GANTRY_SWAY_DEADBAND_URAD_S
#define GANTRY_SWAY_DEADBAND_URAD_S 2870
#endif
/* The outer position loop returns the cart's offset from its target critically damped at omega_p (milli rad/s):
 * 1 rad/s, a fifth of omega_0, so it barely forces the swing (9e-3 m/s^2 at a 9 mm offset, under 2 x 9e-3 / g =
 * 1.8e-3 rad); with the rate feedback the linear loop s^4 + (2 omega_p + c / L) s^3 + (omega_p^2 + omega_0^2) s^2
 * + 2 omega_p omega_0^2 s + omega_p^2 omega_0^2 is Hurwitz. */
#ifndef GANTRY_SWAY_POSITION_RATE_MILLI
#define GANTRY_SWAY_POSITION_RATE_MILLI 1000
#endif
/* Hand-over: once the swing rate has stayed within twice the deadband (6 sigma, a swing under 1.1e-3 rad) for one swing
 * period and the offset is within a fifth of the 1 cm position accuracy (G2, G3), the policy brakes its speed to zero
 * and holds, so the cart comes to rest instead of creeping home on the slow loop (G16 read the x motor still moving
 * 1 mm from its target 5 s after arrival, brief M4-K4); a new move or a swing past 6 sigma releases it. */
#ifndef GANTRY_SWAY_QUIET_MS
#define GANTRY_SWAY_QUIET_MS 1220
#endif
#ifndef GANTRY_SWAY_HOLD_UM
#define GANTRY_SWAY_HOLD_UM 2000
#endif
/* PLACEHOLDER (the IMU mounting, gantry team): the IMU's axes are the hook's, world-aligned at rest, so a swing
 * toward +x (SCO-030) turns the hook about -y (theta_x' = -gyro_y) and one toward +y about +x (theta_y' = gyro_x). */
#ifndef GANTRY_SWAY_GYRO_AXIS_X
#define GANTRY_SWAY_GYRO_AXIS_X 1u
#endif
#ifndef GANTRY_SWAY_GYRO_SIGN_X
#define GANTRY_SWAY_GYRO_SIGN_X (-1)
#endif
#ifndef GANTRY_SWAY_GYRO_AXIS_Y
#define GANTRY_SWAY_GYRO_AXIS_Y 0u
#endif
#ifndef GANTRY_SWAY_GYRO_SIGN_Y
#define GANTRY_SWAY_GYRO_SIGN_Y 1
#endif
#if ((GANTRY_SWAY_GYRO_SIGN_X != 1) && (GANTRY_SWAY_GYRO_SIGN_X != -1)) \
    || ((GANTRY_SWAY_GYRO_SIGN_Y != 1) && (GANTRY_SWAY_GYRO_SIGN_Y != -1))
#error "GANTRY_SWAY_GYRO_SIGN_X and GANTRY_SWAY_GYRO_SIGN_Y must be 1 or -1 (FW-033)"
#endif
#if (GANTRY_SWAY_GYRO_AXIS_X > 2u) || (GANTRY_SWAY_GYRO_AXIS_Y > 2u)
#error "GANTRY_SWAY_GYRO_AXIS_X and GANTRY_SWAY_GYRO_AXIS_Y must name a gyroscope axis, 0 to 2 (FW-033)"
#endif
/* The hook rocks on its 0.02 m fitting against the payload's inertia at 32.5 Hz (G12's record, brief M4-K4b), which
 * the gyroscope on the hook sees and the swing does not: two first-order low-pass stages of GANTRY_SWAY_FILTER_MS each
 * (31.5 ms at 1 kHz, corner 5.05 Hz) pass 0.0236 of that mode's rate and lag the swing by 2 atan(omega_0 tau) =
 * 0.322 rad (0.339 rad with the 3.4 ms of sensing), the Coulomb decrement times cos(0.339) = 0.943. */
#ifndef GANTRY_SWAY_FILTER_MS
#define GANTRY_SWAY_FILTER_MS 32
#endif
/* The payload box pitches on its rope at 2.955 Hz (brief M4-K4c: the rope from the pivot l1 = 0.32 m, the box's centre
 * a = 0.05 m below its top, k^2 = 1.667e-3 m^2; l1 k^2 w^4 - g (a^2 + k^2 + l1 a) w^2 + g^2 a = 0; measured 2.954 Hz),
 * which the hook's gyroscope sees at 0.17 of the box's rate and the swing angle at 0.013: a state-variable notch at
 * GANTRY_SWAY_NOTCH_MHZ with damping GANTRY_SWAY_NOTCH_ZETA_MILLI ahead of the low-pass stages, 0.03 of the pitch at
 * 1.5 percent detuning, lagging the swing by atan(2 zeta_n w_n w_0 / (w_n^2 - w_0^2)) = 0.292 rad (0.631 rad in all,
 * the Coulomb decrement times cos(0.631) = 0.807). The hold's quiet test reads one more GANTRY_SWAY_FILTER_MS stage,
 * outside the loop: the 32.5 Hz residual at 0.0036 of the mode's rate. */
#ifndef GANTRY_SWAY_NOTCH_MHZ
#define GANTRY_SWAY_NOTCH_MHZ 2955
#endif
#ifndef GANTRY_SWAY_NOTCH_ZETA_MILLI
#define GANTRY_SWAY_NOTCH_ZETA_MILLI 500
#endif
/* Zero-rate offset (FW-033, ruling 23 of round 7): after an axis's profile has ended, each window of one swing period
 * (GANTRY_SWAY_QUIET_MS) whose filtered rate stays within GANTRY_SWAY_BIAS_SPREAD_URAD_S peak to peak (12 sigma of the
 * raw noise, a swing under 2 x 2870e-6 / omega_0 = 1.1e-3 rad, the hold's quiet level) moves the learned offset by
 * 1 / GANTRY_SWAY_BIAS_DIVISOR of the way to the window's mean: a time constant of 1.22 s / ln(4 / 3) = 4.2 s. A
 * swing inside that spread biases a window's mean by at most 2 x 1.1e-3 rad / 1.22 s = 1.8e-3 rad/s, 450 urad/s after
 * the 1 / 4, and the noise by 957 / sqrt(507 samples) = 42 urad/s, 16 urad/s after the averaging: both inside the
 * 2870 urad/s deadband, so the residual offset moves the cart by nothing. */
#ifndef GANTRY_SWAY_BIAS_SPREAD_URAD_S
#define GANTRY_SWAY_BIAS_SPREAD_URAD_S 11480
#endif
#ifndef GANTRY_SWAY_BIAS_DIVISOR
#define GANTRY_SWAY_BIAS_DIVISOR 4
#endif
/* The learned offset's limit, 3 dps: three times DS12140's typical zero-rate level (G_TyOff, plus or minus 1 dps; the
 * datasheet gives no maximum), so a stuck or constant reading (zero spread) cannot be learned as an offset past it and
 * silence the policy; reaching it logs GANTRY_EVENT_SWAY_OFFSET_LIMIT (brief M4-K4c). */
#ifndef GANTRY_SWAY_BIAS_LIMIT_URAD_S
#define GANTRY_SWAY_BIAS_LIMIT_URAD_S 52360
#endif
/* PLACEHOLDER (ruling 6): heartbeat toggle period, 10 ms at 1 kHz (FW-025). */
#ifndef GANTRY_HEARTBEAT_PERIOD_TICKS
#define GANTRY_HEARTBEAT_PERIOD_TICKS 10u
#endif

/* PLACEHOLDER (ruling 6): encoder against commanded position, 2 mm (FW-020), in counts per axis at its scale; over it
 * faults. */
#ifndef GANTRY_ENCODER_MISMATCH_UM
#define GANTRY_ENCODER_MISMATCH_UM 2000
#endif

/* Buffer sizes: longest accepted command line, queued transmit bytes and queued events across ticks. */
#ifndef GANTRY_LINE_MAX
#define GANTRY_LINE_MAX 48u
#endif
#ifndef GANTRY_TX_QUEUE_BYTES
#define GANTRY_TX_QUEUE_BYTES 512u
#endif
#ifndef GANTRY_EVENT_QUEUE_COUNT
#define GANTRY_EVENT_QUEUE_COUNT 64u
#endif

/* State codes (state_code), fault codes (fault_code and `fault <code>` lines), event codes (event_log). */
#define GANTRY_STATE_NOT_HOMED 1u
#define GANTRY_STATE_HOMING 2u
#define GANTRY_STATE_READY 3u
#define GANTRY_STATE_MOVING 4u
#define GANTRY_STATE_FAULT 5u

#define GANTRY_FAULT_NONE 0u
#define GANTRY_FAULT_NOT_HOMED 1u
#define GANTRY_FAULT_OUTSIDE_WORKSPACE 2u
#define GANTRY_FAULT_BUSY 3u
#define GANTRY_FAULT_MALFORMED 4u
#define GANTRY_FAULT_QUEUE_FULL 5u
#define GANTRY_FAULT_IN_FAULT 6u
#define GANTRY_FAULT_HOMING_FAILED 7u
#define GANTRY_FAULT_EVENT_OVERFLOW 8u
#define GANTRY_FAULT_TX_OVERFLOW 9u
#define GANTRY_FAULT_OVERLOAD 10u         /* refusal: lift up over the load limit (FW-018, FW-019) */
#define GANTRY_FAULT_ESTOP 11u            /* latched until `reset` with the rail live; refusal while it is not */
#define GANTRY_FAULT_ENCODER_MISMATCH 12u /* latched until `home` (FW-020) */
#define GANTRY_FAULT_LIMIT_TRIP 13u       /* latched until `home` (FW-021) */
#define GANTRY_FAULT_NOTHING_TO_RESET 14u /* refusal: `reset` outside FAULT */

#define GANTRY_EVENT_STATE 1u   /* arg: (from << 8) | to */
#define GANTRY_EVENT_COMMAND 2u /* arg: GANTRY_COMMAND_* */
#define GANTRY_EVENT_REFUSED 3u /* arg: fault code of the refusal */
#define GANTRY_EVENT_FAULT 4u   /* arg: latched fault code */
#define GANTRY_EVENT_ORIGIN 5u  /* arg: GANTRY_AXIS_* whose origin was set */
#define GANTRY_EVENT_MOTION_START 6u /* arg: GANTRY_AXIS_* whose profile started (FW-028) */
#define GANTRY_EVENT_MOTION_END 7u   /* arg: GANTRY_AXIS_* whose profile reached zero velocity (FW-028) */
#define GANTRY_EVENT_IMU_FAULT 8u    /* arg: the failing transaction's MECHSIM_BUS_* status (FW-060) */
#define GANTRY_EVENT_IMU_RECOVERED 9u /* arg: 0; the first success after an IMU fault (FW-060) */
#define GANTRY_EVENT_SWAY_OFFSET_LIMIT 10u /* arg: GANTRY_AXIS_* whose learned zero-rate offset reached its limit (FW-033) */

#define GANTRY_COMMAND_TARGET 1u
#define GANTRY_COMMAND_HOME 2u
#define GANTRY_COMMAND_UNKNOWN 3u
#define GANTRY_COMMAND_LIFT 4u
#define GANTRY_COMMAND_RESET 5u

#define GANTRY_AXIS_X 0u
#define GANTRY_AXIS_Y 1u
#define GANTRY_AXIS_LIFT 2u
#define GANTRY_AXIS_COUNT 3u

#endif
