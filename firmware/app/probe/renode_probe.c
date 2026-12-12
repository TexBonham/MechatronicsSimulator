/* Probe application for the emulated runtime's pin map tests (core/controller/renode/tests): it maps inputs to
 * outputs one to one so a test can check each path through Renode, and drives no design. */
#include "mechsim_board.h"

#define PROBE_EVENT_TICK 1u
#define PROBE_EVENT_COUNTER 2u
#define PROBE_EVENT_ADC0 3u
#define PROBE_EVENT_ADC1 4u
#define PROBE_EVENT_RX 5u

static uint32_t probe_ticks;

static void probe_event(mechsim_board_outputs *outputs, uint8_t code, uint16_t arg)
{
    if (outputs->event_count < MECHSIM_EVENT_LOG_COUNT) {
        outputs->event_log[outputs->event_count].code = code;
        outputs->event_log[outputs->event_count].arg = arg;
        outputs->event_count++;
    }
}

void mechsim_app_init(void)
{
    probe_ticks = 0u;
}

/* digital_out[0]: tick parity; axis 0: digital_in[1..3] as a 3-bit pulse count, direction digital_out[1] from
 * digital_in[4]; axis 1: digital_in[6..7] as a 2-bit count, direction digital_out[2] from digital_in[5]; events: the
 * tick count, counter_delta[0] (low 16 bits), adc_sample[0] and [1], the received byte count; UART echo. */
void mechsim_app_tick(const mechsim_board_inputs *inputs, mechsim_board_outputs *outputs)
{
    probe_ticks++;
    /* digital_in[8]: an undefined instruction, for the board layer's fault record (FW-038, CTL-031). */
    if (inputs->digital_in[8] != MECHSIM_LEVEL_LOW) {
        __builtin_trap();
    }
    outputs->digital_out[0] = (uint8_t)(probe_ticks & 1u);
    outputs->step_count[0] = (uint32_t)inputs->digital_in[1] | ((uint32_t)inputs->digital_in[2] << 1u) |
                             ((uint32_t)inputs->digital_in[3] << 2u);
    outputs->digital_out[1] = inputs->digital_in[4];
    outputs->step_count[1] = (uint32_t)inputs->digital_in[6] | ((uint32_t)inputs->digital_in[7] << 1u);
    outputs->digital_out[2] = inputs->digital_in[5];
    probe_event(outputs, PROBE_EVENT_TICK, (uint16_t)probe_ticks);
    probe_event(outputs, PROBE_EVENT_COUNTER, (uint16_t)(uint32_t)inputs->counter_delta[0]);
    probe_event(outputs, PROBE_EVENT_ADC0, inputs->adc_sample[0]);
    probe_event(outputs, PROBE_EVENT_ADC1, inputs->adc_sample[1]);
    probe_event(outputs, PROBE_EVENT_RX, inputs->uart_rx_count);
    for (uint16_t index = 0u; index < inputs->uart_rx_count && index < MECHSIM_UART_TX_BYTES; index++) {
        outputs->uart_tx[index] = inputs->uart_rx[index];
        outputs->uart_tx_count = (uint16_t)(index + 1u);
    }
    outputs->state_code = 1u;
}

uint32_t mechsim_app_tick_hz(void)
{
    return (uint32_t)MECHSIM_APP_TICK_HZ;
}

uint32_t mechsim_app_board_interface_version(void)
{
    return MECHSIM_BOARD_INTERFACE_VERSION;
}
