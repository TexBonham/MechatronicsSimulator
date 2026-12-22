/* Two-joint arm controller parameters (FW-062 to FW-070; docs/spec/fw.md, Open parameters, arm). Every value marked
 * PLACEHOLDER belongs to a placeholder of designs/arm/design.yaml or a coordinator default and is overridable at build
 * time; values marked "round 8 ruling N" are the owner's or the coordinator's rulings (docs/queue.md).
 * Angles in microradians, lengths in micrometres, angular speeds in microradians per second, angular accelerations in
 * microradians per second squared. Joint 0 is the shoulder, joint 1 the elbow; theta_2 is relative to link 1.
 */
#ifndef ARM_CONFIG_H
#define ARM_CONFIG_H

#include "mechsim_board.h"
#include "channels.h"

/* PLACEHOLDER: microsteps per joint turn, 200 full steps x 16 microsteps (step_dir_driver_generic) x the 20:1 gear
 * (gear_pair_generic_20to1, round 8 ruling 5) on both joints. */
#ifndef ARM_STEPS_PER_JOINT_REV
#define ARM_STEPS_PER_JOINT_REV 64000
#endif
/* Encoder counts per joint turn: encoder_600ppr_generic in quadrature on the joint (output) side. */
#ifndef ARM_COUNTS_PER_JOINT_REV
#define ARM_COUNTS_PER_JOINT_REV 2400
#endif
#define ARM_TWO_PI_NRAD 6283185307
#define ARM_PI_NRAD 3141592654

/* PLACEHOLDER GEOMETRY: link lengths, shoulder axis to elbow axis and elbow axis to the wrist origin. */
#ifndef ARM_L1_UM
#define ARM_L1_UM 300000
#endif
#ifndef ARM_L2_UM
#define ARM_L2_UM 250000
#endif
/* Reach from the shoulder axis, bounds inclusive (FW-064): l1 - l2 to l1 + l2. */
#ifndef ARM_REACH_MIN_UM
#define ARM_REACH_MIN_UM 50000
#endif
#ifndef ARM_REACH_MAX_UM
#define ARM_REACH_MAX_UM 550000
#endif
/* PLACEHOLDER: each joint's commandable range, bounds inclusive (FW-064); the lower bound is the home switch's angle
 * (designs/arm/design.yaml: shoulder_home -1.6 rad, elbow_home -2.4 rad), inside the joint limits of -1.75 and
 * -2.5 rad; the upper bounds keep 0.05 rad and 0.1 rad from the joint limits of 1.75 and 2.5 rad. */
#ifndef ARM_SHOULDER_MIN_URAD
#define ARM_SHOULDER_MIN_URAD (-1600000)
#endif
#ifndef ARM_SHOULDER_MAX_URAD
#define ARM_SHOULDER_MAX_URAD 1700000
#endif
#ifndef ARM_ELBOW_MIN_URAD
#define ARM_ELBOW_MIN_URAD (-2400000)
#endif
#ifndef ARM_ELBOW_MAX_URAD
#define ARM_ELBOW_MAX_URAD 2400000
#endif
/* PLACEHOLDER: the angle each home switch reads as its origin (FW-062), the switches' design angles. */
#ifndef ARM_SHOULDER_HOME_URAD
#define ARM_SHOULDER_HOME_URAD (-1600000)
#endif
#ifndef ARM_ELBOW_HOME_URAD
#define ARM_ELBOW_HOME_URAD (-2400000)
#endif
/* PLACEHOLDER: the joints' lower limits (designs/arm/design.yaml), from which a homing back-off may start (FW-062). */
#ifndef ARM_SHOULDER_LOWER_LIMIT_URAD
#define ARM_SHOULDER_LOWER_LIMIT_URAD (-1750000)
#endif
#ifndef ARM_ELBOW_LOWER_LIMIT_URAD
#define ARM_ELBOW_LOWER_LIMIT_URAD (-2500000)
#endif
/* Round 8 ruling 7: joint cruise 0.4 rad/s and acceleration 1 rad/s^2 (FW-066); the shorter joint's profile is
 * scaled down so both joints start and end together. */
#ifndef ARM_MAX_SPEED_URAD_S
#define ARM_MAX_SPEED_URAD_S 400000
#endif
#ifndef ARM_MAX_ACCEL_URAD_S2
#define ARM_MAX_ACCEL_URAD_S2 1000000
#endif
/* PLACEHOLDER: homing speed, and each joint's approach travel after which a missing switch faults the homing (the
 * joint's whole range between its limits: 3.5 rad and 5 rad) (FW-062). */
#ifndef ARM_HOMING_SPEED_URAD_S
#define ARM_HOMING_SPEED_URAD_S 200000
#endif
#ifndef ARM_HOMING_MAX_SHOULDER_URAD
#define ARM_HOMING_MAX_SHOULDER_URAD 3500000
#endif
#ifndef ARM_HOMING_MAX_ELBOW_URAD
#define ARM_HOMING_MAX_ELBOW_URAD 5000000
#endif
/* PLACEHOLDER: the back-off's travel after which a switch still active faults the homing (FW-062): the span from the
 * joint's lower limit to its switch (designs/arm/design.yaml: 0.15 rad and 0.10 rad) plus 0.02 rad. The margin is the
 * homing ramp's length, 0.2^2 / (2 x 1) rad, above what a joint's angle may lag the steps issued to it: the switch's
 * resolution 0.1 deg (0.0017 rad), a tick at the homing speed (0.0002 rad), a motor settling onto its steps when enabled
 * (2 full steps through the gear, 0.0031 rad) and the gear's stretch and motor's lag at the design load (0.0038 rad). */
#ifndef ARM_HOMING_BACKOFF_SHOULDER_URAD
#define ARM_HOMING_BACKOFF_SHOULDER_URAD 170000
#endif
#ifndef ARM_HOMING_BACKOFF_ELBOW_URAD
#define ARM_HOMING_BACKOFF_ELBOW_URAD 120000
#endif
/* PLACEHOLDER (coordinator default, ACC-053): encoder mismatch threshold per joint, 0.02 rad (11 mm at full reach);
 * in counts floor(0.02 x 2400 / 2 pi) = 7, a mismatch above 7 counts trips (FW-069). */
#ifndef ARM_ENCODER_MISMATCH_URAD
#define ARM_ENCODER_MISMATCH_URAD 20000
#endif
/* PLACEHOLDER: after the brake release outputs go high no joint steps for this long, so neither steps against a brake
 * still engaged (the catalog brake's release delay 30 ms, plus margin; the gantry's value) (FW-067). */
#ifndef ARM_BRAKE_RELEASE_WAIT_MS
#define ARM_BRAKE_RELEASE_WAIT_MS 50
#endif
/* PLACEHOLDER: heartbeat toggle period (FW-068, the gantry's 10 ticks) and the status period (the gantry's 100). */
#ifndef ARM_HEARTBEAT_PERIOD_TICKS
#define ARM_HEARTBEAT_PERIOD_TICKS 10u
#endif
#ifndef ARM_STATUS_PERIOD_TICKS
#define ARM_STATUS_PERIOD_TICKS 100u
#endif
/* Receive queue (round 8 ruling 13, FW-063): bytes held in order while one line a tick is handled; the depth's argument
 * against the 115200 baud link is FW-063's tolerance. */
#ifndef ARM_RX_QUEUE_BYTES
#define ARM_RX_QUEUE_BYTES 256u
#endif
/* PLACEHOLDER: electrical levels of the switches and drivers (the gantry's). */
#ifndef ARM_SWITCH_ACTIVE_LEVEL
#define ARM_SWITCH_ACTIVE_LEVEL MECHSIM_LEVEL_HIGH
#endif
#ifndef ARM_DIR_POSITIVE_LEVEL
#define ARM_DIR_POSITIVE_LEVEL MECHSIM_LEVEL_HIGH
#endif
#ifndef ARM_DIR_NEGATIVE_LEVEL
#define ARM_DIR_NEGATIVE_LEVEL MECHSIM_LEVEL_LOW
#endif
#ifndef ARM_ENABLE_ACTIVE_LEVEL
#define ARM_ENABLE_ACTIVE_LEVEL MECHSIM_LEVEL_HIGH
#endif
#ifndef ARM_ENABLE_INACTIVE_LEVEL
#define ARM_ENABLE_INACTIVE_LEVEL MECHSIM_LEVEL_LOW
#endif
/* Firmware placeholders: the longest operator line, the TX queue (drained 64 bytes per tick) and the event queue
 * (drained 16 per tick); an overflow latches a fault (FW-063). */
#ifndef ARM_LINE_MAX
#define ARM_LINE_MAX 48u
#endif
#ifndef ARM_TX_QUEUE_BYTES
#define ARM_TX_QUEUE_BYTES 512u
#endif
#ifndef ARM_EVENT_QUEUE_COUNT
#define ARM_EVENT_QUEUE_COUNT 64u
#endif

/* The E-stop status input (1 = motor rail live), the brake release outputs (1 = released) and the heartbeat, each the
 * generated macro of the design's binding. */
#ifndef ARM_CH_ESTOP_STATUS_IN
#define ARM_CH_ESTOP_STATUS_IN MECHSIM_CH_ESTOP_STATUS
#endif
#ifndef ARM_CH_SHOULDER_BRAKE_OUT
#define ARM_CH_SHOULDER_BRAKE_OUT MECHSIM_CH_SHOULDER_BRAKE_RELEASE
#endif
#ifndef ARM_CH_ELBOW_BRAKE_OUT
#define ARM_CH_ELBOW_BRAKE_OUT MECHSIM_CH_ELBOW_BRAKE_RELEASE
#endif
#ifndef ARM_CH_HEARTBEAT_OUT
#define ARM_CH_HEARTBEAT_OUT MECHSIM_CH_WATCHDOG_HEARTBEAT
#endif

/* State, fault, event and command codes, named in the design's firmware tables (DES-045); the numbering is the
 * gantry's for the meanings both share. */
#define ARM_STATE_NOT_HOMED 1u
#define ARM_STATE_HOMING 2u
#define ARM_STATE_READY 3u
#define ARM_STATE_MOVING 4u
#define ARM_STATE_FAULT 5u

#define ARM_FAULT_NONE 0u
#define ARM_FAULT_NOT_HOMED 1u
#define ARM_FAULT_OUTSIDE_WORKSPACE 2u
#define ARM_FAULT_BUSY 3u
#define ARM_FAULT_MALFORMED 4u
#define ARM_FAULT_IN_FAULT 6u
#define ARM_FAULT_HOMING_FAILED 7u
#define ARM_FAULT_EVENT_OVERFLOW 8u
#define ARM_FAULT_TX_OVERFLOW 9u
#define ARM_FAULT_ESTOP 11u            /* latched until `reset` with the rail live; refusal while it is not */
#define ARM_FAULT_ENCODER_MISMATCH 12u /* latched until `home`; also the stall (FW-069, round 8 ruling 4) */
#define ARM_FAULT_NOTHING_TO_RESET 14u /* refusal: `reset` outside FAULT */
#define ARM_FAULT_RX_OVERFLOW 15u      /* latched until `home`: a tick's bytes did not fit the receive queue */

#define ARM_EVENT_STATE 1u        /* arg: (from << 8) | to */
#define ARM_EVENT_COMMAND 2u      /* arg: ARM_COMMAND_* */
#define ARM_EVENT_REFUSED 3u      /* arg: fault code of the refusal */
#define ARM_EVENT_FAULT 4u        /* arg: latched fault code */
#define ARM_EVENT_ORIGIN 5u       /* arg: ARM_JOINT_* whose origin was set */
#define ARM_EVENT_MOTION_START 6u /* arg: ARM_JOINT_* whose profile started */
#define ARM_EVENT_MOTION_END 7u   /* arg: ARM_JOINT_* whose profile ended */

#define ARM_COMMAND_TARGET 1u
#define ARM_COMMAND_HOME 2u
#define ARM_COMMAND_UNKNOWN 3u
#define ARM_COMMAND_JOINTS 4u
#define ARM_COMMAND_RESET 5u

#define ARM_JOINT_SHOULDER 0u
#define ARM_JOINT_ELBOW 1u
#define ARM_JOINT_COUNT 2u

#endif
