#include "mechsim_board.h"
#include "channels.h"

/* Positions are in pulses, speeds in pulses per tick, accelerations in pulses per tick squared, all times 65536.
 * 200 full steps x 16 microsteps x 20 of the gearbox = 64000 pulses a turn of the arm, 177.78 a degree. */
#define Q16 65536
#define PULSES_PER_TURN 64000
#define COUNTS_PER_TURN 2400
#define DEGREES_Q16(degrees) ((int64_t)((((double)(degrees)) * PULSES_PER_TURN / 360.0) * Q16))
#define SPEED_Q16(degrees_per_s) (DEGREES_Q16(degrees_per_s) / 1000)
#define ACCEL_Q16(degrees_per_s2) (DEGREES_Q16(degrees_per_s2) / 1000000)

#define SWITCH_DEGREES (-17.0)
#define TARGET_DEGREES 45.0
/* A dead switch must not drive the arm into its end, 10 degrees below the start. */
#define HOMING_LIMIT_Q16 DEGREES_Q16(9.0)
#define HOMING_SPEED_Q16 SPEED_Q16(5.0)
#define RAISE_SPEED_Q16 SPEED_Q16(20.0)
#define RAMP_Q16 ACCEL_Q16(20.0)
#define TRIM_SPEED_Q16 ((int64_t)Q16 / 4)
/* The encoder may differ from the pulses by the gearbox's play and stretch, not by this. */
#define LOST_Q16 DEGREES_Q16(2.0)
/* The brake lets go 30 ms after it gets its voltage. */
#define RELEASE_TICKS 60u
#define PAUSE_TICKS 200u

#define STATE_RELEASING 1u
#define STATE_HOMING 2u
#define STATE_RAISING 3u
#define STATE_TRIMMING 4u
#define STATE_HOLDING 5u
#define STATE_FAULT 6u
#define FAULT_NONE 0u
#define FAULT_NO_SWITCH 1u
#define FAULT_POSITION_LOST 2u

typedef struct jib {
    int64_t position_q16;
    int64_t speed_q16;
    int64_t target_q16;
    int64_t zero_q16;
    int32_t pulses;
    int32_t counts;
    int32_t zero_counts;
    uint32_t wait;
    uint8_t state;
    uint8_t fault;
    uint8_t switch_seen;
} jib;

static jib g_jib;

static void enter(uint8_t state)
{
    g_jib.state = state;
    g_jib.wait = 0u;
    g_jib.speed_q16 = 0;
}

static void fail(uint8_t fault)
{
    g_jib.fault = fault;
    enter(STATE_FAULT);
}

void mechsim_app_init(void)
{
    g_jib = (jib){0};
    g_jib.state = STATE_RELEASING;
}

static int64_t counts_to_q16(int32_t counts)
{
    return ((int64_t)counts * PULSES_PER_TURN * Q16) / COUNTS_PER_TURN;
}

/* What the encoder has seen since the reference less what the pulses asked for. */
static int64_t encoder_error_q16(void)
{
    return counts_to_q16(g_jib.counts - g_jib.zero_counts) - (g_jib.position_q16 - g_jib.zero_q16);
}

static int64_t magnitude(int64_t value)
{
    if (value < 0) {
        return -value;
    }
    return value;
}

/* One tick towards the target: the speed ramps up, and down in time to stop there. */
static void move_to_target(int64_t speed_limit_q16)
{
    int64_t remaining = magnitude(g_jib.target_q16 - g_jib.position_q16);
    int64_t stopping = ((g_jib.speed_q16 * g_jib.speed_q16) / (2 * RAMP_Q16)) + g_jib.speed_q16;
    if (stopping >= remaining) {
        g_jib.speed_q16 -= RAMP_Q16;
    } else {
        g_jib.speed_q16 += RAMP_Q16;
    }
    if (g_jib.speed_q16 > speed_limit_q16) {
        g_jib.speed_q16 = speed_limit_q16;
    }
    if (g_jib.speed_q16 < RAMP_Q16) {
        g_jib.speed_q16 = RAMP_Q16;
    }
    if (g_jib.speed_q16 >= remaining) {
        g_jib.position_q16 = g_jib.target_q16;
        g_jib.speed_q16 = 0;
    } else if (g_jib.target_q16 > g_jib.position_q16) {
        g_jib.position_q16 += g_jib.speed_q16;
    } else {
        g_jib.position_q16 -= g_jib.speed_q16;
    }
}

static void run_homing(const mechsim_board_inputs *inputs)
{
    if ((g_jib.switch_seen == 0u) && (inputs->digital_in[MECHSIM_CH_HOME_SWITCH_OUT] == MECHSIM_LEVEL_HIGH)) {
        g_jib.switch_seen = 1u;
        g_jib.zero_q16 = g_jib.position_q16;
        g_jib.zero_counts = g_jib.counts;
        g_jib.target_q16 = g_jib.position_q16 + DEGREES_Q16(TARGET_DEGREES - SWITCH_DEGREES);
    }
    if ((g_jib.switch_seen == 0u) && (g_jib.position_q16 > -HOMING_LIMIT_Q16)) {
        g_jib.speed_q16 += RAMP_Q16;
        if (g_jib.speed_q16 > HOMING_SPEED_Q16) {
            g_jib.speed_q16 = HOMING_SPEED_Q16;
        }
    } else {
        g_jib.speed_q16 -= RAMP_Q16;
        if (g_jib.speed_q16 < 0) {
            g_jib.speed_q16 = 0;
        }
    }
    g_jib.position_q16 -= g_jib.speed_q16;
    if (g_jib.speed_q16 == 0) {
        g_jib.wait += 1u;
        if (g_jib.wait >= PAUSE_TICKS) {
            if (g_jib.switch_seen != 0u) {
                enter(STATE_RAISING);
            } else {
                fail(FAULT_NO_SWITCH);
            }
        }
    }
}

static void run_raising(void)
{
    move_to_target(RAISE_SPEED_Q16);
    if (g_jib.position_q16 == g_jib.target_q16) {
        g_jib.wait += 1u;
        if (g_jib.wait >= PAUSE_TICKS) {
            /* Take out what the encoder says is missing: play, stretch of the gears. */
            g_jib.target_q16 -= encoder_error_q16();
            enter(STATE_TRIMMING);
        }
    }
}

static void run_trimming(void)
{
    move_to_target(TRIM_SPEED_Q16);
    if (g_jib.position_q16 == g_jib.target_q16) {
        enter(STATE_HOLDING);
    }
}

static void write_step(mechsim_board_outputs *outputs)
{
    int32_t pulses = (int32_t)(g_jib.position_q16 / Q16);
    int32_t change = pulses - g_jib.pulses;
    uint8_t dir = MECHSIM_LEVEL_HIGH;
    if (change < 0) {
        change = -change;
        dir = MECHSIM_LEVEL_LOW;
    }
    outputs->digital_out[MECHSIM_CH_ARM_DRIVER_DIR] = dir;
    outputs->step_count[MECHSIM_CH_ARM_DRIVER_STEP] = (uint32_t)change;
    g_jib.pulses = pulses;
}

void mechsim_app_tick(const mechsim_board_inputs *inputs, mechsim_board_outputs *outputs)
{
    g_jib.counts += inputs->counter_delta[MECHSIM_CH_ARM_ENCODER_CHANNEL_A]
        + inputs->counter_delta[MECHSIM_CH_ARM_ENCODER_CHANNEL_B];
    if ((g_jib.state != STATE_FAULT) && (magnitude(encoder_error_q16()) > LOST_Q16)) {
        fail(FAULT_POSITION_LOST);
    }
    if (g_jib.state == STATE_RELEASING) {
        g_jib.wait += 1u;
        if (g_jib.wait >= RELEASE_TICKS) {
            enter(STATE_HOMING);
        }
    } else if (g_jib.state == STATE_HOMING) {
        run_homing(inputs);
    } else if (g_jib.state == STATE_RAISING) {
        run_raising();
    } else if (g_jib.state == STATE_TRIMMING) {
        run_trimming();
    }
    write_step(outputs);
    outputs->digital_out[MECHSIM_CH_ARM_DRIVER_ENABLE] = MECHSIM_LEVEL_HIGH;
    /* In a fault the brake grips; the motor stays on, so that nothing falls while it does. */
    if (g_jib.state != STATE_FAULT) {
        outputs->digital_out[MECHSIM_CH_ARM_BRAKE_RELEASE] = MECHSIM_LEVEL_HIGH;
    }
    outputs->state_code = g_jib.state;
    outputs->fault_code = g_jib.fault;
}

uint32_t mechsim_app_tick_hz(void)
{
    return (uint32_t)MECHSIM_APP_TICK_HZ;
}

uint32_t mechsim_app_board_interface_version(void)
{
    return (uint32_t)MECHSIM_BOARD_INTERFACE_VERSION;
}
