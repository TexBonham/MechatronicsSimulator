#include "mechsim_board.h"
#include "channels.h"

#define PULSES_INDEX 10664u
#define HOME_PULSES_PER_TICK 4u
#define INDEX_PULSES_PER_TICK 8u
#define STATE_HOMING 1u
#define STATE_INDEXING 2u
#define STATE_DONE 3u

static uint32_t g_state;
static uint32_t g_pulses_sent;

void mechsim_app_init(void)
{
    g_state = STATE_HOMING;
    g_pulses_sent = 0u;
}

void mechsim_app_tick(const mechsim_board_inputs *inputs, mechsim_board_outputs *outputs)
{
    outputs->digital_out[MECHSIM_CH_TABLE_DRIVER_ENABLE] = MECHSIM_LEVEL_HIGH;
    if (g_state == STATE_HOMING) {
        if (inputs->digital_in[MECHSIM_CH_HOME_SENSOR_OUT] == MECHSIM_LEVEL_HIGH) {
            g_state = STATE_INDEXING;
        } else {
            outputs->digital_out[MECHSIM_CH_TABLE_DRIVER_DIR] = MECHSIM_LEVEL_LOW;
            outputs->step_count[MECHSIM_CH_TABLE_DRIVER_STEP] = HOME_PULSES_PER_TICK;
        }
    } else if (g_state == STATE_INDEXING) {
        outputs->digital_out[MECHSIM_CH_TABLE_DRIVER_DIR] = MECHSIM_LEVEL_HIGH;
        if (g_pulses_sent < PULSES_INDEX) {
            outputs->step_count[MECHSIM_CH_TABLE_DRIVER_STEP] = INDEX_PULSES_PER_TICK;
            g_pulses_sent += INDEX_PULSES_PER_TICK;
        } else {
            g_state = STATE_DONE;
        }
    }
    outputs->state_code = (uint8_t)g_state;
}

uint32_t mechsim_app_tick_hz(void)
{
    return (uint32_t)MECHSIM_APP_TICK_HZ;
}

uint32_t mechsim_app_board_interface_version(void)
{
    return (uint32_t)MECHSIM_BOARD_INTERFACE_VERSION;
}
