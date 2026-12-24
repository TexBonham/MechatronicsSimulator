#include "mechsim_board.h"
#include "channels.h"

/* Speeds and accelerations are in pulses per tick and per tick squared, times 65536. */
#define Q16 65536
#define PULSES_PER_MM 80
#define TARGET_PULSES (200 * PULSES_PER_MM)
/* Twice the 20 mm start height: a dead switch must not drive the carriage on for ever. */
#define HOMING_LIMIT_PULSES (40 * PULSES_PER_MM)
/* 20 mm/s, 100 mm/s and 400 mm/s^2 at a 1 kHz tick. */
#define HOMING_SPEED_Q16 ((int64_t)(1.6 * Q16))
#define LIFT_SPEED_Q16 ((int64_t)8 * Q16)
#define ACCEL_Q16 ((int64_t)(0.032 * Q16))
#define PAUSE_TICKS 100u
#define SWITCH_PRESSED_LEVEL MECHSIM_LEVEL_HIGH

#define STATE_HOMING 1u
#define STATE_LIFTING 2u
#define STATE_HOLDING 3u

typedef struct lift_axis {
    int64_t position_q16;
    int64_t speed_q16;
    int32_t pulses;
} lift_axis;

static lift_axis g_axis;
static uint8_t g_state;
static uint8_t g_switch_seen;
static uint32_t g_pause;
static int64_t g_target_q16;

void mechsim_app_init(void)
{
    g_axis.position_q16 = 0;
    g_axis.speed_q16 = 0;
    g_axis.pulses = 0;
    g_state = STATE_HOMING;
    g_switch_seen = 0u;
    g_pause = 0u;
    g_target_q16 = 0;
}

/* The way needed to stop from this speed: v^2 / 2a, plus the tick under way. */
static int64_t stopping_way(int64_t speed_q16)
{
    return ((speed_q16 * speed_q16) / (2 * ACCEL_Q16)) + speed_q16;
}

static void set_step_and_direction(mechsim_board_outputs *outputs)
{
    int32_t pulses = (int32_t)(g_axis.position_q16 / Q16);
    int32_t change = pulses - g_axis.pulses;
    outputs->digital_out[MECHSIM_CH_LIFT_DRIVER_DIR] = MECHSIM_LEVEL_HIGH;
    if (g_state == STATE_HOMING) {
        outputs->digital_out[MECHSIM_CH_LIFT_DRIVER_DIR] = MECHSIM_LEVEL_LOW;
    }
    if (change < 0) {
        change = -change;
    }
    outputs->step_count[MECHSIM_CH_LIFT_DRIVER_STEP] = (uint32_t)change;
    g_axis.pulses = pulses;
}

static void run_homing(const mechsim_board_inputs *inputs)
{
    if ((g_switch_seen == 0u) && (inputs->digital_in[MECHSIM_CH_HOME_SWITCH_OUT] == SWITCH_PRESSED_LEVEL)) {
        g_switch_seen = 1u;
        g_target_q16 = g_axis.position_q16 + ((int64_t)TARGET_PULSES * Q16);
    }
    if ((g_switch_seen == 0u) && (g_axis.position_q16 > -((int64_t)HOMING_LIMIT_PULSES * Q16))) {
        g_axis.speed_q16 += ACCEL_Q16;
        if (g_axis.speed_q16 > HOMING_SPEED_Q16) {
            g_axis.speed_q16 = HOMING_SPEED_Q16;
        }
    } else {
        g_axis.speed_q16 -= ACCEL_Q16;
        if (g_axis.speed_q16 < 0) {
            g_axis.speed_q16 = 0;
        }
    }
    g_axis.position_q16 -= g_axis.speed_q16;
    if ((g_switch_seen != 0u) && (g_axis.speed_q16 == 0)) {
        g_pause += 1u;
        if (g_pause >= PAUSE_TICKS) {
            g_state = STATE_LIFTING;
        }
    }
}

static void run_lifting(void)
{
    int64_t remaining = g_target_q16 - g_axis.position_q16;
    if (stopping_way(g_axis.speed_q16) >= remaining) {
        g_axis.speed_q16 -= ACCEL_Q16;
    } else {
        g_axis.speed_q16 += ACCEL_Q16;
    }
    if (g_axis.speed_q16 > LIFT_SPEED_Q16) {
        g_axis.speed_q16 = LIFT_SPEED_Q16;
    }
    if (g_axis.speed_q16 < ACCEL_Q16) {
        g_axis.speed_q16 = ACCEL_Q16;
    }
    if (g_axis.speed_q16 >= remaining) {
        g_axis.position_q16 = g_target_q16;
        g_axis.speed_q16 = 0;
        g_state = STATE_HOLDING;
        return;
    }
    g_axis.position_q16 += g_axis.speed_q16;
}

void mechsim_app_tick(const mechsim_board_inputs *inputs, mechsim_board_outputs *outputs)
{
    if (g_state == STATE_HOMING) {
        run_homing(inputs);
    } else if (g_state == STATE_LIFTING) {
        run_lifting();
    }
    outputs->digital_out[MECHSIM_CH_LIFT_DRIVER_ENABLE] = MECHSIM_LEVEL_HIGH;
    set_step_and_direction(outputs);
    outputs->state_code = g_state;
}

uint32_t mechsim_app_tick_hz(void)
{
    return (uint32_t)MECHSIM_APP_TICK_HZ;
}

uint32_t mechsim_app_board_interface_version(void)
{
    return (uint32_t)MECHSIM_BOARD_INTERFACE_VERSION;
}
