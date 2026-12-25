#include "mechsim_board.h"
#include "channels.h"

/* 16 microsteps of 1.8 degrees on a screw of 8 mm a turn: 400 pulses a millimetre. */
#define TARGET_PULSES (30u * 400u)
#define PULSES_PER_TICK 8u
#define WAIT_TICKS 100u

#define STATE_WAITING 1u
#define STATE_MOVING 2u
#define STATE_ARRIVED 3u

static uint32_t g_waited;
static uint32_t g_sent;

void mechsim_app_init(void)
{
    g_waited = 0u;
    g_sent = 0u;
}

void mechsim_app_tick(const mechsim_board_inputs *inputs, mechsim_board_outputs *outputs)
{
    (void)inputs;
    outputs->digital_out[MECHSIM_CH_SCREW_DRIVER_DIR] = MECHSIM_LEVEL_HIGH;
    outputs->digital_out[MECHSIM_CH_SCREW_DRIVER_ENABLE] = MECHSIM_LEVEL_HIGH;
    outputs->state_code = STATE_ARRIVED;
    if (g_waited < WAIT_TICKS) {
        g_waited += 1u;
        outputs->state_code = STATE_WAITING;
    } else if (g_sent < TARGET_PULSES) {
        outputs->step_count[MECHSIM_CH_SCREW_DRIVER_STEP] = PULSES_PER_TICK;
        g_sent += PULSES_PER_TICK;
        outputs->state_code = STATE_MOVING;
    }
}

uint32_t mechsim_app_tick_hz(void)
{
    return (uint32_t)MECHSIM_APP_TICK_HZ;
}

uint32_t mechsim_app_board_interface_version(void)
{
    return (uint32_t)MECHSIM_BOARD_INTERFACE_VERSION;
}
