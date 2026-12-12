// Host checks of the STM32 H7 board layer's portable part (board/stm32h7/board_core.c): the properties checkable
// without hardware; the emulated observations are stubs in tests/unit/test_fw_board_stm32h7_stubs.py.
#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

#include "board_blocks.h"

TEST_CASE("H7 SysTick expires half a period after reset, then once per period", "[FW-034]")
{
    STATIC_REQUIRE(MECHSIM_H7_SYSTICK_HZ == 64000000u);
    STATIC_REQUIRE(MECHSIM_H7_PERIOD_CYCLES * MECHSIM_APP_TICK_HZ == MECHSIM_H7_SYSTICK_HZ);
    STATIC_REQUIRE(MECHSIM_H7_FIRST_EXPIRY_CYCLES * 2u == MECHSIM_H7_PERIOD_CYCLES);
    STATIC_REQUIRE(MECHSIM_H7_PERIOD_CYCLES <= 0x1000000u);
    if (MECHSIM_APP_TICK_HZ == 1000u) {
        REQUIRE(MECHSIM_H7_PERIOD_CYCLES == 64000u);
        REQUIRE(MECHSIM_H7_FIRST_EXPIRY_CYCLES == 32000u);
    }
}

TEST_CASE("H7 step window is T/2 - 2q - e and closes at zero", "[FW-035]")
{
    REQUIRE(mechsim_h7_step_window(1000u, 100u, 100u) == 200u);
    REQUIRE(mechsim_h7_step_window(64000u, 6400u, 6400u) == 12800u);
    REQUIRE(mechsim_h7_step_window(1000u, 100u, 0u) == 300u);
    REQUIRE(mechsim_h7_step_window(1000u, 0u, 0u) == 500u);
    REQUIRE(mechsim_h7_step_window(1000u, 200u, 99u) == 1u);
    REQUIRE(mechsim_h7_step_window(1000u, 200u, 100u) == 0u);
    REQUIRE(mechsim_h7_step_window(1000u, 200u, 101u) == 0u);
    REQUIRE(mechsim_h7_step_window(1000u, 250u, 0u) == 0u);
    REQUIRE(mechsim_h7_step_window(1001u, 0u, 0u) == 500u);
}

TEST_CASE("H7 burst deadline is T/2 - 2q after the expiry", "[FW-035]")
{
    REQUIRE(mechsim_h7_burst_deadline(64000u, 6400u) == 19200u);
    REQUIRE(mechsim_h7_burst_deadline(1000u, 100u) == 300u);
    REQUIRE(mechsim_h7_burst_deadline(1000u, 250u) == 0u);
    REQUIRE(mechsim_h7_burst_deadline(1000u, 300u) == 0u);
}

TEST_CASE("H7 gantry burst of 8 pulses fits the window at 40 kHz", "[FW-035]")
{
    const std::uint32_t window_us = mechsim_h7_step_window(1000u, 100u, 100u);
    const std::uint32_t pulse_period_us = 25u;
    REQUIRE(8u * pulse_period_us <= window_us);
}

TEST_CASE("H7 step pulses per axis are capped and the cap is reported", "[FW-035]")
{
    std::uint8_t capped = 0u;
    REQUIRE(mechsim_h7_pulses_for(0u, &capped) == 0u);
    REQUIRE(mechsim_h7_pulses_for(8u, &capped) == 8u);
    REQUIRE(mechsim_h7_pulses_for(MECHSIM_H7_MAX_PULSES_PER_AXIS, &capped) == MECHSIM_H7_MAX_PULSES_PER_AXIS);
    REQUIRE(capped == 0u);
    REQUIRE(mechsim_h7_pulses_for(MECHSIM_H7_MAX_PULSES_PER_AXIS + 1u, &capped) == MECHSIM_H7_MAX_PULSES_PER_AXIS);
    REQUIRE(capped == 1u);
    REQUIRE(mechsim_h7_pulses_for(3u, &capped) == 3u);
    REQUIRE(capped == 1u);
    std::uint8_t fresh = 0u;
    REQUIRE(mechsim_h7_pulses_for(UINT32_MAX, &fresh) == MECHSIM_H7_MAX_PULSES_PER_AXIS);
    REQUIRE(fresh == 1u);
}

TEST_CASE("H7 board layer zeroes every byte of the outputs before each tick", "[FW-036]")
{
    mechsim_board_outputs outputs;
    std::memset(&outputs, 0xA5, sizeof(outputs));
    mechsim_h7_zero_outputs(&outputs);
    const auto *bytes = reinterpret_cast<const unsigned char *>(&outputs);
    for (std::size_t index = 0; index < sizeof(outputs); index++) {
        REQUIRE(bytes[index] == 0u);
    }
    std::memset(&outputs, 0xFF, sizeof(outputs));
    mechsim_h7_zero_outputs(&outputs);
    REQUIRE(outputs.uart_tx_count == 0u);
    REQUIRE(outputs.event_count == 0u);
    REQUIRE(outputs.step_count[MECHSIM_AXIS_COUNT - 1u] == 0u);
    REQUIRE(outputs.event_log[MECHSIM_EVENT_LOG_COUNT - 1u].arg == 0u);
}

TEST_CASE("H7 constant block: symbol, address and layout", "[FW-037]")
{
    STATIC_REQUIRE(std::is_same_v<decltype(mechsim_board_constants), const mechsim_board_constant_block>);
    STATIC_REQUIRE(sizeof(mechsim_board_constant_block) == 16u);
    STATIC_REQUIRE(offsetof(mechsim_board_constant_block, magic) == 0u);
    STATIC_REQUIRE(offsetof(mechsim_board_constant_block, board_interface_version) == 4u);
    STATIC_REQUIRE(offsetof(mechsim_board_constant_block, tick_hz) == 8u);
    STATIC_REQUIRE(offsetof(mechsim_board_constant_block, layout_version) == 12u);
    REQUIRE(MECHSIM_BOARD_CONSTANT_ADDRESS == 0x08000400u);
    REQUIRE(MECHSIM_BOARD_CONSTANT_MAGIC == 0x4342534Du);
    REQUIRE(MECHSIM_BOARD_BLOCK_LAYOUT_VERSION == 1u);
}

TEST_CASE("H7 debug block: symbol, address and layout", "[FW-037]")
{
    STATIC_REQUIRE(std::is_same_v<decltype(mechsim_board_debug), volatile mechsim_board_debug_block>);
    STATIC_REQUIRE(sizeof(mechsim_board_debug_block) == 144u);
    STATIC_REQUIRE(offsetof(mechsim_board_debug_block, magic) == 0u);
    STATIC_REQUIRE(offsetof(mechsim_board_debug_block, tick_count) == 4u);
    STATIC_REQUIRE(offsetof(mechsim_board_debug_block, skipped_ticks) == 8u);
    STATIC_REQUIRE(offsetof(mechsim_board_debug_block, board_flags) == 12u);
    STATIC_REQUIRE(offsetof(mechsim_board_debug_block, tick_cycles) == 16u);
    STATIC_REQUIRE(offsetof(mechsim_board_debug_block, tick_cycles_max) == 20u);
    STATIC_REQUIRE(offsetof(mechsim_board_debug_block, burst_end_cycles) == 24u);
    STATIC_REQUIRE(offsetof(mechsim_board_debug_block, state_code) == 28u);
    STATIC_REQUIRE(offsetof(mechsim_board_debug_block, fault_code) == 29u);
    STATIC_REQUIRE(offsetof(mechsim_board_debug_block, event_count) == 30u);
    STATIC_REQUIRE(offsetof(mechsim_board_debug_block, event_code) == 32u);
    STATIC_REQUIRE(offsetof(mechsim_board_debug_block, event_arg) == 48u);
    STATIC_REQUIRE(offsetof(mechsim_board_debug_block, emitted_pulses) == 80u);
    STATIC_REQUIRE(offsetof(mechsim_board_debug_block, fault) == 112u);
    REQUIRE(MECHSIM_BOARD_DEBUG_ADDRESS == 0x20000000u);
    REQUIRE(MECHSIM_BOARD_DEBUG_MAGIC == 0x4442534Du);
    REQUIRE(MECHSIM_BOARD_FLAG_TICK_OVER_BOUND == 1u);
    REQUIRE(MECHSIM_BOARD_FLAG_BURST_OVER_WINDOW == 2u);
    REQUIRE(MECHSIM_BOARD_FLAG_STEPS_CAPPED == 4u);
    REQUIRE(MECHSIM_BOARD_FLAG_PERIPHERAL_TIMEOUT == 8u);
}

TEST_CASE("H7 fault record: layout and kinds", "[FW-038]")
{
    STATIC_REQUIRE(sizeof(mechsim_board_fault_record) == 32u);
    STATIC_REQUIRE(offsetof(mechsim_board_fault_record, kind) == 0u);
    STATIC_REQUIRE(offsetof(mechsim_board_fault_record, cfsr) == 4u);
    STATIC_REQUIRE(offsetof(mechsim_board_fault_record, hfsr) == 8u);
    STATIC_REQUIRE(offsetof(mechsim_board_fault_record, mmfar) == 12u);
    STATIC_REQUIRE(offsetof(mechsim_board_fault_record, bfar) == 16u);
    STATIC_REQUIRE(offsetof(mechsim_board_fault_record, stacked_pc) == 20u);
    STATIC_REQUIRE(offsetof(mechsim_board_fault_record, stacked_lr) == 24u);
    STATIC_REQUIRE(offsetof(mechsim_board_fault_record, stacked_xpsr) == 28u);
    REQUIRE(MECHSIM_BOARD_FAULT_NONE == 0u);
    REQUIRE(MECHSIM_BOARD_FAULT_HARD == 1u);
    REQUIRE(MECHSIM_BOARD_FAULT_MEMMANAGE == 2u);
    REQUIRE(MECHSIM_BOARD_FAULT_BUS == 3u);
    REQUIRE(MECHSIM_BOARD_FAULT_USAGE == 4u);
    REQUIRE(MECHSIM_BOARD_FAULT_NMI == 5u);
    REQUIRE(MECHSIM_BOARD_FAULT_UNEXPECTED_IRQ == 6u);
}

TEST_CASE("H7 encoder delta is signed across the 16-bit counter's wrap", "[FW-039]")
{
    REQUIRE(mechsim_h7_counter_delta(5u, 3u) == 2);
    REQUIRE(mechsim_h7_counter_delta(3u, 5u) == -2);
    REQUIRE(mechsim_h7_counter_delta(7u, 7u) == 0);
    REQUIRE(mechsim_h7_counter_delta(0u, 0xFFFFu) == 1);
    REQUIRE(mechsim_h7_counter_delta(0xFFFFu, 0u) == -1);
    REQUIRE(mechsim_h7_counter_delta(2u, 0xFFFEu) == 4);
    REQUIRE(mechsim_h7_counter_delta(0x7FFFu, 0u) == 32767);
    REQUIRE(mechsim_h7_counter_delta(0x8000u, 0u) == -32768);
    REQUIRE(mechsim_h7_counter_delta(0u, 0x8001u) == 32767);
}
