// Host checks of the STM32 H7 board layer's portable part (board/stm32h7/board_core.c): the properties checkable
// without hardware; the emulated observations are stubs in tests/unit/test_fw_board_stm32h7_stubs.py.
#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <type_traits>

#include "board_blocks.h"

TEST_CASE("H7 expiries before init are counted and skipped, after it each runs one tick", "[FW-034]")
{
    volatile mechsim_board_debug_block debug = {};
    REQUIRE(mechsim_h7_on_expiry(0u, &debug) == 0u);
    REQUIRE(debug.skipped_ticks == 1u);
    REQUIRE(mechsim_h7_on_expiry(0u, &debug) == 0u);
    REQUIRE(debug.skipped_ticks == 2u);
    REQUIRE(mechsim_h7_on_expiry(1u, &debug) == 1u);
    REQUIRE(mechsim_h7_on_expiry(1u, &debug) == 1u);
    REQUIRE(debug.skipped_ticks == 2u);
    REQUIRE(debug.tick_count == 0u);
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

TEST_CASE("H7 tick and burst flags trip one cycle past their bounds", "[FW-035]")
{
    REQUIRE(mechsim_h7_tick_flags(64000u, 0u, 0u) == 0u);
    REQUIRE(mechsim_h7_tick_flags(64000u, 6400u, 6400u) == 0u);
    REQUIRE(mechsim_h7_tick_flags(64000u, 6401u, 6401u) == MECHSIM_BOARD_FLAG_TICK_OVER_BOUND);
    REQUIRE(mechsim_h7_tick_flags(64000u, 3928u, 19200u) == 0u);
    REQUIRE(mechsim_h7_tick_flags(64000u, 3928u, 19201u) == MECHSIM_BOARD_FLAG_BURST_OVER_WINDOW);
    REQUIRE(mechsim_h7_tick_flags(64000u, 6401u, 19201u) ==
            (MECHSIM_BOARD_FLAG_TICK_OVER_BOUND | MECHSIM_BOARD_FLAG_BURST_OVER_WINDOW));
    REQUIRE(mechsim_h7_tick_flags(256000u, 25600u, 76800u) == 0u);
    REQUIRE(mechsim_h7_tick_flags(256000u, 25601u, 76801u) ==
            (MECHSIM_BOARD_FLAG_TICK_OVER_BOUND | MECHSIM_BOARD_FLAG_BURST_OVER_WINDOW));
}

TEST_CASE("H7 board flags are distinct bits", "[FW-037]")
{
    const std::uint32_t flags[] = {MECHSIM_BOARD_FLAG_TICK_OVER_BOUND, MECHSIM_BOARD_FLAG_BURST_OVER_WINDOW,
                                   MECHSIM_BOARD_FLAG_STEPS_CAPPED, MECHSIM_BOARD_FLAG_PERIPHERAL_TIMEOUT,
                                   MECHSIM_BOARD_FLAG_UART_OVERRUN, MECHSIM_BOARD_FLAG_CONTRACT_ERROR};
    std::uint32_t seen = 0u;
    for (const std::uint32_t bit : flags) {
        REQUIRE(bit != 0u);
        REQUIRE((bit & (bit - 1u)) == 0u);
        REQUIRE((seen & bit) == 0u);
        seen |= bit;
    }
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

TEST_CASE("H7 constant block: symbol and layout", "[FW-037]")
{
    STATIC_REQUIRE(std::is_same_v<decltype(mechsim_board_constants), const mechsim_board_constant_block>);
    STATIC_REQUIRE(sizeof(mechsim_board_constant_block) == 16u);
    STATIC_REQUIRE(offsetof(mechsim_board_constant_block, magic) == 0u);
    STATIC_REQUIRE(offsetof(mechsim_board_constant_block, board_interface_version) == 4u);
    STATIC_REQUIRE(offsetof(mechsim_board_constant_block, tick_hz) == 8u);
    STATIC_REQUIRE(offsetof(mechsim_board_constant_block, layout_version) == 12u);
}

TEST_CASE("H7 debug block: symbol and layout", "[FW-037]")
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
}

TEST_CASE("H7 fault record layout", "[FW-038]")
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

TEST_CASE("H7 encoder timers start at mid-scale, so +-32767 counts never leave [0, ARR]", "[FW-039]")
{
    // Renode 1.17.1's timer throws when a count leaves [0, ARR] (round 7 ruling 22). From the start S under ARR R,
    // any net count n with S + n in [0, R] reads back exactly: S - 32768 = 0 and S + 32767 = R, so every n in
    // [-32768, 32767] stays inside, and the delta against the start is n itself.
    STATIC_REQUIRE(MECHSIM_H7_ENCODER_START == 0x8000u);
    STATIC_REQUIRE(MECHSIM_H7_ENCODER_RELOAD == 0xFFFFu);
    STATIC_REQUIRE(MECHSIM_H7_ENCODER_START - 32768u == 0u);
    STATIC_REQUIRE(MECHSIM_H7_ENCODER_START + 32767u == MECHSIM_H7_ENCODER_RELOAD);
    const auto start = static_cast<std::uint16_t>(MECHSIM_H7_ENCODER_START);
    for (const std::int32_t net : {-32768, -32767, -1, 0, 1, 32766, 32767}) {
        const auto now = static_cast<std::uint16_t>(static_cast<std::int32_t>(start) + net);
        REQUIRE(mechsim_h7_counter_delta(now, start) == net);
    }
}

TEST_CASE("H7 board layer zeroes every byte of the inputs before filling them", "[FW-036]")
{
    mechsim_board_inputs inputs;
    std::memset(&inputs, 0xA5, sizeof(inputs));
    mechsim_h7_zero_inputs(&inputs);
    const auto *bytes = reinterpret_cast<const unsigned char *>(&inputs);
    for (std::size_t index = 0; index < sizeof(inputs); index++) {
        REQUIRE(bytes[index] == 0u);
    }
}

namespace {

mechsim_bus_request bus_request(std::uint8_t bus, std::uint8_t device, std::uint8_t write_count,
                                std::uint8_t read_count, std::uint16_t tag)
{
    mechsim_bus_request request = {};
    request.bus = bus;
    request.device = device;
    request.write_count = write_count;
    request.read_count = read_count;
    request.tag = tag;
    for (std::uint8_t index = 0u; index < MECHSIM_BUS_WRITE_BYTES; index++) {
        request.write[index] = static_cast<std::uint8_t>(tag + index);
    }
    return request;
}

mechsim_board_outputs requests_out(std::initializer_list<mechsim_bus_request> requests)
{
    mechsim_board_outputs outputs;
    mechsim_h7_zero_outputs(&outputs);
    for (const mechsim_bus_request &request : requests) {
        outputs.bus_request[outputs.bus_request_count] = request;
        outputs.bus_request_count++;
    }
    return outputs;
}

void issue(mechsim_h7_bus_queue &queue, std::initializer_list<mechsim_bus_request> requests)
{
    const mechsim_board_outputs outputs = requests_out(requests);
    mechsim_h7_bus_accept(&queue, &outputs, 0u);
}

mechsim_board_inputs begin(mechsim_h7_bus_queue &queue)
{
    mechsim_board_inputs inputs;
    mechsim_h7_zero_inputs(&inputs);
    mechsim_h7_bus_begin_tick(&queue, &inputs);
    return inputs;
}

std::uint16_t active_tag(const mechsim_h7_bus_queue &queue)
{
    const mechsim_bus_request *request = mechsim_h7_bus_active(&queue);
    REQUIRE(request != nullptr);
    return request->tag;
}

const std::uint8_t kRead[MECHSIM_BUS_READ_BYTES] = {0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1A,
                                                    0x1B, 0x1C, 0x1D, 0x1E, 0x1F, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25,
                                                    0x26, 0x27, 0x28, 0x29, 0x2A, 0x2B, 0x2C, 0x2D, 0x2E, 0x2F};

}  // namespace

TEST_CASE("H7 bus queue runs accepted requests one at a time in request order", "[FW-050]")
{
    mechsim_h7_bus_queue queue;
    mechsim_h7_bus_reset(&queue);
    REQUIRE(mechsim_h7_bus_active(&queue) == nullptr);
    (void)begin(queue);
    issue(queue, {bus_request(0u, 0x68u, 1u, 14u, 101u), bus_request(0u, 0x69u, 2u, 0u, 102u),
                  bus_request(0u, 0x6Au, 0u, 2u, 103u)});
    REQUIRE(mechsim_h7_bus_outstanding(&queue) == 3u);
    REQUIRE(active_tag(queue) == 101u);
    mechsim_h7_bus_finish(&queue, MECHSIM_BUS_OK, kRead);
    REQUIRE(active_tag(queue) == 102u);
    mechsim_h7_bus_finish(&queue, MECHSIM_BUS_OK, kRead);
    REQUIRE(active_tag(queue) == 103u);
    mechsim_h7_bus_finish(&queue, MECHSIM_BUS_OK, kRead);
    REQUIRE(mechsim_h7_bus_active(&queue) == nullptr);
    REQUIRE(mechsim_h7_bus_outstanding(&queue) == 3u);
    mechsim_h7_bus_finish(&queue, MECHSIM_BUS_OK, kRead);
    REQUIRE(mechsim_h7_bus_outstanding(&queue) == 3u);
}

TEST_CASE("H7 bus replies arrive no earlier than the next tick", "[FW-050]")
{
    mechsim_h7_bus_queue queue;
    mechsim_h7_bus_reset(&queue);
    REQUIRE(begin(queue).bus_reply_count == 0u);
    issue(queue, {bus_request(0u, 0x68u, 1u, 14u, 7u)});
    mechsim_h7_bus_finish(&queue, MECHSIM_BUS_OK, kRead);
    mechsim_board_inputs next = begin(queue);
    REQUIRE(next.bus_reply_count == 1u);
    REQUIRE(next.bus_reply[0].tag == 7u);
    REQUIRE(next.bus_reply[0].bus == 0u);
    REQUIRE(next.bus_reply[0].device == 0x68u);
    REQUIRE(next.bus_reply[0].status == MECHSIM_BUS_OK);
    REQUIRE(next.bus_reply[0].read_count == 14u);
    for (std::size_t index = 0; index < 14u; index++) {
        REQUIRE(next.bus_reply[0].read[index] == kRead[index]);
    }
    for (std::size_t index = 14u; index < MECHSIM_BUS_READ_BYTES; index++) {
        REQUIRE(next.bus_reply[0].read[index] == 0u);
    }
    REQUIRE(mechsim_h7_bus_outstanding(&queue) == 0u);
    REQUIRE(begin(queue).bus_reply_count == 0u);
}

TEST_CASE("H7 bus reply of a transaction spanning ticks arrives in the tick after it completes", "[FW-050]")
{
    mechsim_h7_bus_queue queue;
    mechsim_h7_bus_reset(&queue);
    (void)begin(queue);
    issue(queue, {bus_request(0u, 0x68u, 1u, 32u, 9u)});
    REQUIRE(begin(queue).bus_reply_count == 0u);
    REQUIRE(begin(queue).bus_reply_count == 0u);
    REQUIRE(active_tag(queue) == 9u);
    mechsim_h7_bus_finish(&queue, MECHSIM_BUS_OK, kRead);
    mechsim_board_inputs inputs = begin(queue);
    REQUIRE(inputs.bus_reply_count == 1u);
    REQUIRE(inputs.bus_reply[0].read_count == 32u);
    REQUIRE(inputs.bus_reply[0].read[31] == 0x2Fu);
}

TEST_CASE("H7 bus replies are delivered in completion order", "[FW-050]")
{
    mechsim_h7_bus_queue queue;
    mechsim_h7_bus_reset(&queue);
    (void)begin(queue);
    issue(queue, {bus_request(0u, 0x68u, 1u, 2u, 1u), bus_request(2u, 0x10u, 1u, 0u, 2u),
                  bus_request(0u, 0x69u, 1u, 0u, 3u)});
    mechsim_h7_bus_finish(&queue, MECHSIM_BUS_NACK, kRead);
    mechsim_board_inputs first = begin(queue);
    REQUIRE(first.bus_reply_count == 2u);
    REQUIRE(first.bus_reply[0].tag == 2u);
    REQUIRE(first.bus_reply[0].status == MECHSIM_BUS_ERROR);
    REQUIRE(first.bus_reply[0].read_count == 0u);
    REQUIRE(first.bus_reply[1].tag == 1u);
    REQUIRE(first.bus_reply[1].status == MECHSIM_BUS_NACK);
    REQUIRE(first.bus_reply[1].read_count == 0u);
    REQUIRE(first.bus_reply[1].read[0] == 0u);
    issue(queue, {bus_request(1u, 0x11u, 0u, 1u, 4u)});
    mechsim_h7_bus_finish(&queue, MECHSIM_BUS_OK, kRead);
    mechsim_board_inputs second = begin(queue);
    REQUIRE(second.bus_reply_count == 2u);
    REQUIRE(second.bus_reply[0].tag == 4u);
    REQUIRE(second.bus_reply[0].status == MECHSIM_BUS_ERROR);
    REQUIRE(second.bus_reply[0].bus == 1u);
    REQUIRE(second.bus_reply[1].tag == 3u);
    REQUIRE(second.bus_reply[1].status == MECHSIM_BUS_OK);
    REQUIRE(second.bus_reply[1].read_count == 0u);
}

TEST_CASE("H7 bus burst of nine refuses the ninth and lists it in the next tick only", "[FW-050]")
{
    mechsim_h7_bus_queue queue;
    mechsim_h7_bus_reset(&queue);
    (void)begin(queue);
    mechsim_board_outputs outputs;
    mechsim_h7_zero_outputs(&outputs);
    outputs.bus_request_count = MECHSIM_BUS_TRANSACTION_COUNT;
    for (std::uint8_t index = 0u; index < MECHSIM_BUS_TRANSACTION_COUNT; index++) {
        outputs.bus_request[index] = bus_request(0u, 0x68u, 1u, 0u, static_cast<std::uint16_t>(200u + index));
    }
    mechsim_h7_bus_accept(&queue, &outputs, 0u);
    REQUIRE(mechsim_h7_bus_outstanding(&queue) == 8u);
    mechsim_board_inputs second = begin(queue);
    REQUIRE(second.bus_reply_count == 0u);
    REQUIRE(second.bus_refused_count == 0u);
    issue(queue, {bus_request(0u, 0x68u, 1u, 0u, 300u)});
    REQUIRE(mechsim_h7_bus_outstanding(&queue) == 8u);
    for (std::uint8_t index = 0u; index < MECHSIM_BUS_TRANSACTION_COUNT; index++) {
        REQUIRE(active_tag(queue) == 200u + index);
        mechsim_h7_bus_finish(&queue, MECHSIM_BUS_OK, kRead);
    }
    mechsim_board_inputs third = begin(queue);
    REQUIRE(third.bus_refused_count == 1u);
    REQUIRE(third.bus_refused_tag[0] == 300u);
    REQUIRE(third.bus_reply_count == 8u);
    for (std::uint8_t index = 0u; index < MECHSIM_BUS_TRANSACTION_COUNT; index++) {
        REQUIRE(third.bus_reply[index].tag == 200u + index);
    }
    mechsim_board_inputs fourth = begin(queue);
    REQUIRE(fourth.bus_refused_count == 0u);
    REQUIRE(fourth.bus_reply_count == 0u);
}

TEST_CASE("H7 bus capacity counts what is outstanding after the tick's deliveries", "[FW-050]")
{
    mechsim_h7_bus_queue queue;
    mechsim_h7_bus_reset(&queue);
    (void)begin(queue);
    mechsim_board_outputs outputs;
    mechsim_h7_zero_outputs(&outputs);
    outputs.bus_request_count = MECHSIM_BUS_TRANSACTION_COUNT;
    for (std::uint8_t index = 0u; index < MECHSIM_BUS_TRANSACTION_COUNT; index++) {
        outputs.bus_request[index] = bus_request(0u, 0x68u, 0u, 1u, static_cast<std::uint16_t>(10u + index));
    }
    mechsim_h7_bus_accept(&queue, &outputs, 0u);
    mechsim_h7_bus_finish(&queue, MECHSIM_BUS_OK, kRead);
    REQUIRE(mechsim_h7_bus_outstanding(&queue) == 8u);
    mechsim_board_inputs next = begin(queue);
    REQUIRE(next.bus_reply_count == 1u);
    REQUIRE(next.bus_refused_count == 0u);
    REQUIRE(mechsim_h7_bus_outstanding(&queue) == 7u);
    issue(queue, {bus_request(0u, 0x68u, 0u, 1u, 20u), bus_request(0u, 0x68u, 0u, 1u, 21u)});
    REQUIRE(mechsim_h7_bus_outstanding(&queue) == 8u);
    mechsim_board_inputs refused = begin(queue);
    REQUIRE(refused.bus_reply_count == 0u);
    REQUIRE(refused.bus_refused_count == 1u);
    REQUIRE(refused.bus_refused_tag[0] == 21u);
    for (std::uint16_t tag = 11u; tag <= 17u; tag++) {
        REQUIRE(active_tag(queue) == tag);
        mechsim_h7_bus_finish(&queue, MECHSIM_BUS_OK, kRead);
    }
    REQUIRE(active_tag(queue) == 20u);
}

TEST_CASE("H7 bus requests on an unbound bus complete with ERROR and hold a slot until delivered", "[FW-050]")
{
    mechsim_h7_bus_queue queue;
    mechsim_h7_bus_reset(&queue);
    (void)begin(queue);
    mechsim_board_outputs outputs;
    mechsim_h7_zero_outputs(&outputs);
    outputs.bus_request_count = MECHSIM_BUS_TRANSACTION_COUNT;
    for (std::uint8_t index = 0u; index < MECHSIM_BUS_TRANSACTION_COUNT; index++) {
        std::uint8_t bus = static_cast<std::uint8_t>(1u + (index % 7u));
        outputs.bus_request[index] = bus_request(bus, 0x68u, 1u, 4u, static_cast<std::uint16_t>(index));
    }
    mechsim_h7_bus_accept(&queue, &outputs, 0u);
    REQUIRE(mechsim_h7_bus_active(&queue) == nullptr);
    REQUIRE(mechsim_h7_bus_outstanding(&queue) == 8u);
    mechsim_board_inputs next = begin(queue);
    REQUIRE(next.bus_reply_count == 8u);
    REQUIRE(next.bus_refused_count == 0u);
    for (std::uint8_t index = 0u; index < MECHSIM_BUS_TRANSACTION_COUNT; index++) {
        REQUIRE(next.bus_reply[index].tag == index);
        REQUIRE(next.bus_reply[index].bus == 1u + (index % 7u));
        REQUIRE(next.bus_reply[index].status == MECHSIM_BUS_ERROR);
        REQUIRE(next.bus_reply[index].read_count == 0u);
    }
    REQUIRE(mechsim_h7_bus_outstanding(&queue) == 0u);
    mechsim_h7_bus_accept(&queue, &outputs, 1u);
    REQUIRE(mechsim_h7_bus_outstanding(&queue) == 8u);
    REQUIRE(active_tag(queue) == 0u);
}

TEST_CASE("H7 bus counts above their sizes complete with ERROR and flag a contract error, a count above eight is cut",
          "[FW-050]")
{
    mechsim_h7_bus_queue queue;
    mechsim_h7_bus_reset(&queue);
    (void)begin(queue);
    const mechsim_board_outputs write_over =
        requests_out({bus_request(0u, 0x68u, MECHSIM_BUS_WRITE_BYTES + 1u, 0u, 1u)});
    const mechsim_board_outputs read_over = requests_out({bus_request(0u, 0x68u, 1u, MECHSIM_BUS_READ_BYTES + 1u, 2u)});
    const mechsim_board_outputs at_sizes =
        requests_out({bus_request(0u, 0x68u, MECHSIM_BUS_WRITE_BYTES, MECHSIM_BUS_READ_BYTES, 3u)});
    REQUIRE(mechsim_h7_contract_error(&write_over) == 1u);
    REQUIRE(mechsim_h7_contract_error(&read_over) == 1u);
    REQUIRE(mechsim_h7_contract_error(&at_sizes) == 0u);
    const mechsim_board_outputs sized = requests_out({bus_request(0u, 0x68u, MECHSIM_BUS_WRITE_BYTES + 1u, 0u, 1u),
                                                      bus_request(0u, 0x68u, 1u, MECHSIM_BUS_READ_BYTES + 1u, 2u),
                                                      bus_request(0u, 0x68u, MECHSIM_BUS_WRITE_BYTES,
                                                                  MECHSIM_BUS_READ_BYTES, 3u)});
    REQUIRE(mechsim_h7_contract_error(&sized) == 1u);
    mechsim_h7_bus_accept(&queue, &sized, 0u);
    REQUIRE(active_tag(queue) == 3u);
    mechsim_board_inputs next = begin(queue);
    REQUIRE(next.bus_reply_count == 2u);
    REQUIRE(next.bus_reply[0].tag == 1u);
    REQUIRE(next.bus_reply[0].status == MECHSIM_BUS_ERROR);
    REQUIRE(next.bus_reply[1].tag == 2u);
    REQUIRE(next.bus_reply[1].status == MECHSIM_BUS_ERROR);
    mechsim_board_outputs outputs;
    mechsim_h7_zero_outputs(&outputs);
    outputs.bus_request_count = 200u;
    for (std::uint8_t index = 0u; index < MECHSIM_BUS_TRANSACTION_COUNT; index++) {
        outputs.bus_request[index] = bus_request(0u, 0x68u, 1u, 0u, static_cast<std::uint16_t>(40u + index));
    }
    REQUIRE(mechsim_h7_contract_error(&outputs) == 1u);
    mechsim_h7_bus_accept(&queue, &outputs, 0u);
    REQUIRE(mechsim_h7_bus_outstanding(&queue) == 8u);
    mechsim_board_inputs after = begin(queue);
    REQUIRE(after.bus_refused_count == 1u);
    REQUIRE(after.bus_refused_tag[0] == 47u);
}

TEST_CASE("H7 bus replies completed in the last tick before the tick stamp wraps arrive in the first after it",
          "[FW-050]")
{
    mechsim_h7_bus_queue queue;
    mechsim_h7_bus_reset(&queue);
    queue.tick = 0xFFFFFFFEu;
    (void)begin(queue);
    REQUIRE(queue.tick == 0xFFFFFFFFu);
    issue(queue, {bus_request(1u, 0x68u, 1u, 0u, 4u), bus_request(0u, 0x68u, 1u, 2u, 5u),
                  bus_request(0u, 0x69u, 1u, 2u, 6u)});
    REQUIRE(active_tag(queue) == 5u);
    mechsim_h7_bus_finish(&queue, MECHSIM_BUS_OK, kRead);
    mechsim_board_inputs wrapped = begin(queue);
    REQUIRE(queue.tick == 0u);
    REQUIRE(wrapped.bus_reply_count == 2u);
    REQUIRE(wrapped.bus_reply[0].tag == 4u);
    REQUIRE(wrapped.bus_reply[0].status == MECHSIM_BUS_ERROR);
    REQUIRE(wrapped.bus_reply[1].tag == 5u);
    REQUIRE(wrapped.bus_reply[1].status == MECHSIM_BUS_OK);
    REQUIRE(wrapped.bus_reply[1].read[1] == kRead[1]);
    REQUIRE(mechsim_h7_bus_outstanding(&queue) == 1u);
    REQUIRE(active_tag(queue) == 6u);
    mechsim_h7_bus_finish(&queue, MECHSIM_BUS_OK, kRead);
    mechsim_board_inputs after = begin(queue);
    REQUIRE(queue.tick == 1u);
    REQUIRE(after.bus_reply_count == 1u);
    REQUIRE(after.bus_reply[0].tag == 6u);
    REQUIRE(mechsim_h7_bus_outstanding(&queue) == 0u);
    REQUIRE(begin(queue).bus_reply_count == 0u);
}

TEST_CASE("H7 contract error: output counts and frame reads past ADR 0018's sizes, each at its limit",
          "[FW-050][FW-052]")
{
    mechsim_board_outputs limits;
    mechsim_h7_zero_outputs(&limits);
    REQUIRE(mechsim_h7_contract_error(&limits) == 0u);
    for (std::uint8_t index = 0u; index < MECHSIM_BUS_TRANSACTION_COUNT; index++) {
        limits.bus_request[index] =
            bus_request(0u, 0x68u, MECHSIM_BUS_WRITE_BYTES, MECHSIM_BUS_READ_BYTES, static_cast<std::uint16_t>(index));
    }
    limits.bus_request_count = MECHSIM_BUS_TRANSACTION_COUNT;
    limits.frame_read[MECHSIM_H7_FRAME_CHANNEL] = 27u;
    limits.uart_tx_count = MECHSIM_UART_TX_BYTES;
    limits.event_count = MECHSIM_EVENT_LOG_COUNT;
    REQUIRE(mechsim_h7_contract_error(&limits) == 0u);

    for (const std::uint8_t count : {std::uint8_t{MECHSIM_BUS_TRANSACTION_COUNT + 1u}, std::uint8_t{255u}}) {
        mechsim_board_outputs outputs = limits;
        outputs.bus_request_count = count;
        REQUIRE(mechsim_h7_contract_error(&outputs) == 1u);
    }
    for (std::uint8_t index = 0u; index < MECHSIM_BUS_TRANSACTION_COUNT; index++) {
        mechsim_board_outputs write_over = limits;
        write_over.bus_request[index].write_count = MECHSIM_BUS_WRITE_BYTES + 1u;
        REQUIRE(mechsim_h7_contract_error(&write_over) == 1u);
        mechsim_board_outputs read_over = limits;
        read_over.bus_request[index].read_count = MECHSIM_BUS_READ_BYTES + 1u;
        REQUIRE(mechsim_h7_contract_error(&read_over) == 1u);
        mechsim_board_outputs not_issued = limits;
        not_issued.bus_request_count = index;
        not_issued.bus_request[index].write_count = 255u;
        not_issued.bus_request[index].read_count = 255u;
        REQUIRE(mechsim_h7_contract_error(&not_issued) == 0u);
    }

    for (const std::uint8_t value : {std::uint8_t{0u}, std::uint8_t{25u}, std::uint8_t{26u}, std::uint8_t{27u}}) {
        mechsim_board_outputs outputs = limits;
        outputs.frame_read[MECHSIM_H7_FRAME_CHANNEL] = value;
        REQUIRE(mechsim_h7_contract_error(&outputs) == 0u);
    }
    for (const std::uint8_t value : {std::uint8_t{1u}, std::uint8_t{24u}, std::uint8_t{28u}, std::uint8_t{255u}}) {
        mechsim_board_outputs outputs = limits;
        outputs.frame_read[MECHSIM_H7_FRAME_CHANNEL] = value;
        REQUIRE(mechsim_h7_contract_error(&outputs) == 1u);
    }
    for (std::uint32_t channel = 0u; channel < MECHSIM_FRAME_COUNT; channel++) {
        if (channel == MECHSIM_H7_FRAME_CHANNEL) {
            continue;
        }
        for (const std::uint8_t value : {std::uint8_t{1u}, std::uint8_t{25u}, std::uint8_t{27u}, std::uint8_t{255u}}) {
            mechsim_board_outputs outputs = limits;
            outputs.frame_read[channel] = value;
            REQUIRE(mechsim_h7_contract_error(&outputs) == 1u);
        }
    }

    mechsim_board_outputs uart_over = limits;
    uart_over.uart_tx_count = MECHSIM_UART_TX_BYTES + 1u;
    REQUIRE(mechsim_h7_contract_error(&uart_over) == 1u);
    uart_over.uart_tx_count = 0xFFFFu;
    REQUIRE(mechsim_h7_contract_error(&uart_over) == 1u);
    mechsim_board_outputs events_over = limits;
    events_over.event_count = MECHSIM_EVENT_LOG_COUNT + 1u;
    REQUIRE(mechsim_h7_contract_error(&events_over) == 1u);
    events_over.event_count = 255u;
    REQUIRE(mechsim_h7_contract_error(&events_over) == 1u);
}

TEST_CASE("H7 bus refusals keep request order across a mixed tick", "[FW-050]")
{
    mechsim_h7_bus_queue queue;
    mechsim_h7_bus_reset(&queue);
    (void)begin(queue);
    issue(queue, {bus_request(0u, 1u, 1u, 0u, 1u), bus_request(0u, 2u, 1u, 0u, 2u), bus_request(0u, 3u, 1u, 0u, 3u),
                  bus_request(0u, 4u, 1u, 0u, 4u), bus_request(0u, 5u, 1u, 0u, 5u), bus_request(0u, 6u, 1u, 0u, 6u)});
    (void)begin(queue);
    issue(queue, {bus_request(0u, 7u, 1u, 0u, 7u), bus_request(1u, 8u, 1u, 0u, 8u), bus_request(0u, 9u, 1u, 0u, 9u),
                  bus_request(0u, 10u, 1u, 0u, 10u)});
    mechsim_board_inputs next = begin(queue);
    REQUIRE(next.bus_reply_count == 1u);
    REQUIRE(next.bus_reply[0].tag == 8u);
    REQUIRE(next.bus_refused_count == 2u);
    REQUIRE(next.bus_refused_tag[0] == 9u);
    REQUIRE(next.bus_refused_tag[1] == 10u);
    for (std::uint16_t tag = 1u; tag <= 7u; tag++) {
        REQUIRE(active_tag(queue) == tag);
        mechsim_h7_bus_finish(&queue, MECHSIM_BUS_OK, kRead);
    }
    REQUIRE(mechsim_h7_bus_active(&queue) == nullptr);
}

TEST_CASE("H7 I2C clock count and timeout follow ADR 0018's capacity rule", "[FW-051]")
{
    REQUIRE(mechsim_h7_i2c_clocks(1u, 14u) == 156u);
    REQUIRE(mechsim_h7_i2c_clocks(0u, 0u) == 11u);
    REQUIRE(mechsim_h7_i2c_clocks(2u, 0u) == 29u);
    REQUIRE(mechsim_h7_i2c_clocks(0u, 1u) == 30u);
    REQUIRE(mechsim_h7_i2c_clocks(MECHSIM_BUS_WRITE_BYTES, MECHSIM_BUS_READ_BYTES) == 453u);
    REQUIRE(mechsim_h7_i2c_timeout_cycles(1u, 14u, 64000000u, 400000u) == 2u * 156u * 160u);
    REQUIRE(mechsim_h7_i2c_timeout_cycles(1u, 14u, 64000000u, 100000u) == 2u * 156u * 640u);
    REQUIRE(mechsim_h7_i2c_timeout_cycles(1u, 14u, 64000000u, 1000000u) == 2u * 156u * 64u);
    REQUIRE(mechsim_h7_i2c_timeout_cycles(0u, 0u, 64000000u, 3000000u) == 2u * 11u * 22u);
}

TEST_CASE("H7 I2C timing register per SCL clock", "[FW-051]")
{
    REQUIRE(mechsim_h7_i2c_timing(100000u) == 0xF0420F13u);
    REQUIRE(mechsim_h7_i2c_timing(400000u) == 0x70320309u);
    REQUIRE(mechsim_h7_i2c_timing(1000000u) == 0x30200204u);
    REQUIRE(mechsim_h7_i2c_timing(MECHSIM_H7_I2C_HZ) != 0u);
    REQUIRE(mechsim_h7_i2c_timing(0u) == 0u);
    REQUIRE(mechsim_h7_i2c_timing(399999u) == 0u);
    REQUIRE(mechsim_h7_i2c_timing(3400000u) == 0u);
}

namespace {

std::int32_t clock_out(std::uint32_t raw, std::uint32_t pulses)
{
    std::uint32_t word = 0u;
    for (std::uint32_t pulse = 0u; pulse < pulses; pulse++) {
        std::uint32_t level = 1u;
        if (pulse < 24u) {
            level = (raw >> (23u - pulse)) & 1u;
        }
        word = mechsim_h7_frame_accumulate(word, pulse, level);
    }
    return mechsim_h7_frame_word(word);
}

}  // namespace

TEST_CASE("H7 HX711 word assembly, MSB first, sign-extended, extra pulses ignored", "[FW-052]")
{
    for (const std::uint32_t pulses : {25u, 26u, 27u}) {
        REQUIRE(clock_out(0x800000u, pulses) == -8388608);
        REQUIRE(clock_out(0x7FFFFFu, pulses) == 8388607);
        REQUIRE(clock_out(0u, pulses) == 0);
        REQUIRE(clock_out(0xFFFFFFu, pulses) == -1);
        REQUIRE(clock_out(0x000001u, pulses) == 1);
        REQUIRE(clock_out(0x123456u, pulses) == 0x123456);
        REQUIRE(clock_out(0xEDCBAAu, pulses) == -0x123456);
    }
    REQUIRE(mechsim_h7_frame_word(0xFF800000u) == -8388608);
    REQUIRE(mechsim_h7_frame_word(0xFF7FFFFFu) == 8388607);
}

TEST_CASE("H7 HX711 ready is latched from DOUT low and a read is delivered the next tick", "[FW-052]")
{
    mechsim_h7_frame_channel frame = {};
    mechsim_board_inputs inputs;
    mechsim_h7_zero_inputs(&inputs);
    mechsim_h7_frame_begin_tick(&frame, MECHSIM_LEVEL_HIGH, &inputs, 0u);
    REQUIRE(inputs.frame_ready[0] == 0u);
    REQUIRE(inputs.frame_read_done[0] == 0u);
    REQUIRE(inputs.frame_value[0] == 0);
    REQUIRE(mechsim_h7_frame_request(&frame, 0u) == 0u);

    mechsim_h7_zero_inputs(&inputs);
    mechsim_h7_frame_begin_tick(&frame, MECHSIM_LEVEL_LOW, &inputs, 2u);
    REQUIRE(inputs.frame_ready[2] == 1u);
    REQUIRE(inputs.frame_ready[0] == 0u);
    REQUIRE(inputs.frame_read_done[2] == 0u);
    REQUIRE(mechsim_h7_frame_request(&frame, 27u) == 27u);
    mechsim_h7_frame_store(&frame, 0x800000u);

    mechsim_h7_zero_inputs(&inputs);
    mechsim_h7_frame_begin_tick(&frame, MECHSIM_LEVEL_HIGH, &inputs, 2u);
    REQUIRE(inputs.frame_ready[2] == 0u);
    REQUIRE(inputs.frame_value[2] == -8388608);
    REQUIRE(inputs.frame_read_done[2] == 1u);

    mechsim_h7_zero_inputs(&inputs);
    mechsim_h7_frame_begin_tick(&frame, MECHSIM_LEVEL_HIGH, &inputs, 2u);
    REQUIRE(inputs.frame_value[2] == -8388608);
    REQUIRE(inputs.frame_read_done[2] == 0u);
}

TEST_CASE("H7 HX711 read while not ready clocks nothing and returns the last word again", "[FW-052]")
{
    mechsim_h7_frame_channel frame = {};
    mechsim_board_inputs inputs;
    mechsim_h7_zero_inputs(&inputs);
    mechsim_h7_frame_begin_tick(&frame, MECHSIM_LEVEL_LOW, &inputs, 0u);
    REQUIRE(mechsim_h7_frame_request(&frame, 25u) == 25u);
    mechsim_h7_frame_store(&frame, 0x7FFFFFu);
    mechsim_h7_frame_begin_tick(&frame, MECHSIM_LEVEL_HIGH, &inputs, 0u);
    REQUIRE(inputs.frame_value[0] == 8388607);
    REQUIRE(inputs.frame_read_done[0] == 1u);
    for (const std::uint8_t pulses : {std::uint8_t{25u}, std::uint8_t{26u}, std::uint8_t{27u}}) {
        REQUIRE(mechsim_h7_frame_request(&frame, pulses) == 0u);
        mechsim_h7_zero_inputs(&inputs);
        mechsim_h7_frame_begin_tick(&frame, MECHSIM_LEVEL_HIGH, &inputs, 0u);
        REQUIRE(inputs.frame_ready[0] == 0u);
        REQUIRE(inputs.frame_value[0] == 8388607);
        REQUIRE(inputs.frame_read_done[0] == 1u);
    }
}

TEST_CASE("H7 HX711 frame_read other than 25 to 27 asks no read", "[FW-052]")
{
    for (const std::uint8_t value : {std::uint8_t{0u}, std::uint8_t{1u}, std::uint8_t{24u}, std::uint8_t{28u},
                                     std::uint8_t{255u}}) {
        mechsim_h7_frame_channel frame = {};
        mechsim_board_inputs inputs;
        mechsim_h7_zero_inputs(&inputs);
        mechsim_h7_frame_begin_tick(&frame, MECHSIM_LEVEL_LOW, &inputs, 0u);
        REQUIRE(mechsim_h7_frame_request(&frame, value) == 0u);
        mechsim_h7_frame_begin_tick(&frame, MECHSIM_LEVEL_LOW, &inputs, 0u);
        REQUIRE(inputs.frame_ready[0] == 1u);
        REQUIRE(inputs.frame_read_done[0] == 0u);
    }
    mechsim_h7_frame_channel frame = {};
    mechsim_board_inputs inputs;
    mechsim_h7_frame_begin_tick(&frame, MECHSIM_LEVEL_LOW, &inputs, 0u);
    REQUIRE(mechsim_h7_frame_request(&frame, 26u) == 26u);
    REQUIRE(mechsim_h7_frame_request(&frame, 26u) == 0u);
}
