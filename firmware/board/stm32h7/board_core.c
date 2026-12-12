/* Portable part of the STM32 H7 board layer (ADR 0019 decision 2, ADR 0018 "Outputs are per tick"); also built into
 * the host tests (FW-035, FW-036). */
#include "board_blocks.h"

uint32_t mechsim_h7_step_window(uint32_t period, uint32_t quantum, uint32_t tick_time)
{
    uint32_t used = (2u * quantum) + tick_time;
    uint32_t half = period / 2u;
    if (used >= half) {
        return 0u;
    }
    return half - used;
}

uint32_t mechsim_h7_burst_deadline(uint32_t period, uint32_t quantum)
{
    return mechsim_h7_step_window(period, quantum, 0u);
}

uint32_t mechsim_h7_pulses_for(uint32_t requested, uint8_t *capped)
{
    if (requested > MECHSIM_H7_MAX_PULSES_PER_AXIS) {
        *capped = 1u;
        return MECHSIM_H7_MAX_PULSES_PER_AXIS;
    }
    return requested;
}

void mechsim_h7_zero_outputs(mechsim_board_outputs *outputs)
{
    volatile uint8_t *bytes = (volatile uint8_t *)outputs;
    for (size_t index = 0u; index < sizeof(*outputs); index++) {
        bytes[index] = 0u;
    }
}

int32_t mechsim_h7_counter_delta(uint16_t now, uint16_t last)
{
    uint16_t difference = (uint16_t)(now - last);
    if (difference >= 0x8000u) {
        return (int32_t)difference - 0x10000;
    }
    return (int32_t)difference;
}
