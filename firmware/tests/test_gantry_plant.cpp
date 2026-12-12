// Simulated gantry plant for the firmware-level scenarios; included by test_gantry.cpp and test_gantry_variant.cpp.
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

extern "C" {
#include "mechsim_board.h"
}
#include "channels.h"
#include "gantry_config.h"

namespace gantry_test {

constexpr std::uint32_t axis_count = 3U;
// Per-axis scale (GANTRY_STEPS_PER_M_*, GANTRY_COUNTS_PER_M_*): X and Y 40 mm/rev belts, the lift an 8 mm/rev screw.
constexpr std::int64_t axis_steps_per_m[axis_count] = {
    GANTRY_STEPS_PER_M_X, GANTRY_STEPS_PER_M_Y, GANTRY_STEPS_PER_M_LIFT};
constexpr std::int64_t axis_counts_per_m[axis_count] = {
    GANTRY_COUNTS_PER_M_X, GANTRY_COUNTS_PER_M_Y, GANTRY_COUNTS_PER_M_LIFT};
constexpr std::int64_t steps_per_m = GANTRY_STEPS_PER_M_X;
constexpr std::int64_t lift_steps_per_m = GANTRY_STEPS_PER_M_LIFT;
constexpr std::int64_t workspace_x_steps = std::int64_t{GANTRY_WORKSPACE_X_UM} * GANTRY_STEPS_PER_M_X / 1000000;
constexpr std::int64_t workspace_y_steps = std::int64_t{GANTRY_WORKSPACE_Y_UM} * GANTRY_STEPS_PER_M_Y / 1000000;
constexpr std::int64_t lift_travel_steps = std::int64_t{GANTRY_LIFT_TRAVEL_UM} * GANTRY_STEPS_PER_M_LIFT / 1000000;
// The max switches sit 1 mm past the travel end.
constexpr std::int64_t max_switch_margin_steps[axis_count] = {
    GANTRY_STEPS_PER_M_X / 1000, GANTRY_STEPS_PER_M_Y / 1000, GANTRY_STEPS_PER_M_LIFT / 1000};
// The encoder mismatch threshold in counts on each axis (GANTRY_ENCODER_MISMATCH_UM at its scale).
constexpr std::int64_t mismatch_counts[axis_count] = {
    GANTRY_ENCODER_MISMATCH_UM * GANTRY_COUNTS_PER_M_X / 1000000,
    GANTRY_ENCODER_MISMATCH_UM * GANTRY_COUNTS_PER_M_Y / 1000000,
    GANTRY_ENCODER_MISMATCH_UM * GANTRY_COUNTS_PER_M_LIFT / 1000000};
constexpr std::uint32_t step_channel[axis_count] = {
    MECHSIM_CH_X_DRIVER_STEP, MECHSIM_CH_Y_DRIVER_STEP, MECHSIM_CH_LIFT_DRIVER_STEP};
constexpr std::uint32_t dir_channel[axis_count] = {
    MECHSIM_CH_X_DRIVER_DIR, MECHSIM_CH_Y_DRIVER_DIR, MECHSIM_CH_LIFT_DRIVER_DIR};
constexpr std::uint32_t enable_channel[axis_count] = {
    MECHSIM_CH_X_DRIVER_ENABLE, MECHSIM_CH_Y_DRIVER_ENABLE, MECHSIM_CH_LIFT_DRIVER_ENABLE};
// HX711 counts for a mass in grams at the load scale (GANTRY_LOAD_COUNTS_PER_KG per kilogram).
constexpr std::int32_t load_counts(std::int64_t grams)
{
    return static_cast<std::int32_t>(GANTRY_LOAD_ZERO_COUNTS + (grams * GANTRY_LOAD_COUNTS_PER_KG) / 1000);
}

struct Event {
    std::uint8_t code;
    std::uint16_t arg;
};

std::int64_t counts_of(std::uint32_t axis, std::int64_t steps)
{
    std::int64_t scaled = steps * axis_counts_per_m[axis];
    if (scaled < 0) {
        return -((-scaled + axis_steps_per_m[axis] - 1) / axis_steps_per_m[axis]);
    }
    return scaled / axis_steps_per_m[axis];
}

// Integrates step pulses into true carriage position on X, Y and the lift, emits frame-side encoder deltas on channel
// A and trips the switches at the ends. A stalled axis ignores its steps; a slipping axis loses slip_permille of them.
// load_word is the HX711's input: a conversion takes it every tick, or at conversion_hz; a frame_read delivers the unread
// conversion the next tick, as the native frame channel does (ADR 0018). The IMU answers each bus request the next
// tick from its register image (imu_status, imu_refuse); rail_live is the E-stop relay status (motor rail powered).
class Plant {
public:
    Plant(std::int64_t x_steps, std::int64_t y_steps, std::int64_t lift_steps = 0)
    {
        position[0] = x_steps;
        position[1] = y_steps;
        position[2] = lift_steps;
        mechsim_app_init();
        std::memset(&last, 0, sizeof(last));
    }

    mechsim_board_outputs tick(const std::string& rx = std::string())
    {
        mechsim_board_inputs inputs{};
        REQUIRE(rx.size() <= MECHSIM_UART_RX_BYTES);
        std::memcpy(inputs.uart_rx, rx.data(), rx.size());
        inputs.uart_rx_count = static_cast<std::uint16_t>(rx.size());
        apply(inputs);
        mechsim_board_outputs outputs{};
        std::memset(&outputs, 0xAA, sizeof(outputs));
        mechsim_app_tick(&inputs, &outputs);
        check_invariants(outputs);
        last = outputs;
        tx.append(reinterpret_cast<const char*>(outputs.uart_tx), outputs.uart_tx_count);
        for (std::uint8_t index = 0U; index < outputs.event_count; ++index) {
            events.push_back(Event{outputs.event_log[index].code, outputs.event_log[index].arg});
        }
        ticks = ticks + 1;
        return outputs;
    }

    template <typename Predicate>
    std::int64_t run_until(Predicate predicate, std::int64_t max_ticks)
    {
        for (std::int64_t count = 1; count <= max_ticks; ++count) {
            if (predicate(tick())) {
                return count;
            }
        }
        return -1;
    }

    std::vector<std::string> take_lines()
    {
        std::vector<std::string> lines;
        std::size_t start = 0U;
        std::size_t end = tx.find('\n', start);
        while (end != std::string::npos) {
            lines.push_back(tx.substr(start, end - start));
            start = end + 1U;
            end = tx.find('\n', start);
        }
        tx = tx.substr(start);
        return lines;
    }

    std::vector<Event> take_events()
    {
        std::vector<Event> taken = events;
        events.clear();
        return taken;
    }

    void home()
    {
        tick("home\n");
        REQUIRE(run_until([](const mechsim_board_outputs& out) { return out.state_code == GANTRY_STATE_READY; },
                    200000)
            > 0);
        take_lines();
        take_events();
    }

    std::int64_t position[axis_count]{};
    std::int64_t extra_counts[axis_count]{};
    bool stalled[axis_count]{};
    std::int64_t slip_permille[axis_count]{};
    std::int64_t slip_remainder[axis_count]{};
    bool max_switch_override[axis_count]{};
    bool min_switch_override_axis[axis_count]{};
    std::int32_t load_word = 0;
    std::uint32_t conversion_hz = 0U;
    std::int64_t conversions = 0;
    std::vector<std::uint8_t> frame_reads;
    std::uint8_t imu_registers[128]{};
    std::uint8_t imu_status = MECHSIM_BUS_OK;
    bool imu_refuse = false;
    std::vector<mechsim_bus_request> bus_requests;
    bool rail_live = true;
    bool switches_work = true;
    bool on_min_switch_override = false;
    std::int64_t ticks = 0;
    std::string tx;
    std::vector<Event> events;
    mechsim_board_outputs last{};

private:
    void apply(mechsim_board_inputs& inputs)
    {
        static constexpr std::uint32_t enc_channel[axis_count] = {
            MECHSIM_CH_X_ENCODER_CHANNEL_A, MECHSIM_CH_Y_ENCODER_CHANNEL_A, MECHSIM_CH_LIFT_ENCODER_CHANNEL_A};
        static constexpr std::uint32_t min_channel[axis_count] = {
            MECHSIM_CH_X_MIN_SWITCH_OUT, MECHSIM_CH_Y_MIN_SWITCH_OUT, MECHSIM_CH_LIFT_MIN_SWITCH_OUT};
        static constexpr std::uint32_t max_channel[axis_count] = {
            MECHSIM_CH_X_MAX_SWITCH_OUT, MECHSIM_CH_Y_MAX_SWITCH_OUT, MECHSIM_CH_LIFT_MAX_SWITCH_OUT};
        static constexpr std::int64_t workspace[axis_count] = {workspace_x_steps, workspace_y_steps, lift_travel_steps};
        for (std::uint32_t axis = 0U; axis < axis_count; ++axis) {
            std::int64_t before = counts_of(axis, position[axis]);
            std::int64_t steps = static_cast<std::int64_t>(last.step_count[step_channel[axis]]);
            if (stalled[axis]) {
                steps = 0;
            } else if (slip_permille[axis] > 0) {
                std::int64_t kept = steps * (1000 - slip_permille[axis]) + slip_remainder[axis];
                steps = kept / 1000;
                slip_remainder[axis] = kept % 1000;
            }
            if (last.digital_out[dir_channel[axis]] == GANTRY_DIR_POSITIVE_LEVEL) {
                position[axis] = position[axis] + steps;
            } else {
                position[axis] = position[axis] - steps;
            }
            inputs.counter_delta[enc_channel[axis]] =
                static_cast<std::int32_t>(counts_of(axis, position[axis]) - before + extra_counts[axis]);
            extra_counts[axis] = 0;
            if (switches_work
                && ((position[axis] <= 0) || on_min_switch_override || min_switch_override_axis[axis])) {
                inputs.digital_in[min_channel[axis]] = GANTRY_SWITCH_ACTIVE_LEVEL;
            }
            if (switches_work
                && ((position[axis] >= workspace[axis] + max_switch_margin_steps[axis]) || max_switch_override[axis])) {
                inputs.digital_in[max_channel[axis]] = GANTRY_SWITCH_ACTIVE_LEVEL;
            }
        }
        apply_frame(inputs);
        apply_bus(inputs);
        if (rail_live) {
            inputs.digital_in[GANTRY_CH_ESTOP_STATUS_IN] = MECHSIM_LEVEL_HIGH;
        }
        rail_live_in = rail_live;
    }

    bool rail_live_in = true;
    bool frame_unread = false;
    std::int32_t frame_pending = 0;
    std::int32_t frame_value = 0;

    void apply_frame(mechsim_board_inputs& inputs)
    {
        const std::uint8_t code = last.frame_read[GANTRY_FRAME_LOAD];
        if (ticks > 0) {
            frame_reads.push_back(code);
        }
        if ((ticks > 0) && (code != 0U)) {
            if (frame_unread) {
                frame_value = frame_pending;
                frame_unread = false;
            }
            inputs.frame_read_done[GANTRY_FRAME_LOAD] = 1U;
        }
        bool due = true;
        if (conversion_hz > 0U) {
            due = ((ticks + 1) * conversion_hz) / MECHSIM_APP_TICK_HZ > (ticks * conversion_hz) / MECHSIM_APP_TICK_HZ;
        }
        if (due) {
            frame_pending = load_word;
            frame_unread = true;
            conversions = conversions + 1;
        }
        if (frame_unread) {
            inputs.frame_ready[GANTRY_FRAME_LOAD] = 1U;
        }
        inputs.frame_value[GANTRY_FRAME_LOAD] = frame_value;
    }

    void apply_bus(mechsim_board_inputs& inputs)
    {
        if (ticks == 0) {
            return;
        }
        for (std::uint8_t index = 0U; index < last.bus_request_count; ++index) {
            const mechsim_bus_request& request = last.bus_request[index];
            bus_requests.push_back(request);
            if (imu_refuse) {
                inputs.bus_refused_tag[inputs.bus_refused_count] = request.tag;
                inputs.bus_refused_count = static_cast<std::uint8_t>(inputs.bus_refused_count + 1U);
                continue;
            }
            mechsim_bus_reply& reply = inputs.bus_reply[inputs.bus_reply_count];
            inputs.bus_reply_count = static_cast<std::uint8_t>(inputs.bus_reply_count + 1U);
            reply.tag = request.tag;
            reply.bus = request.bus;
            reply.device = request.device;
            reply.status = imu_status;
            if ((request.bus != GANTRY_IMU_BUS) || (request.device != GANTRY_IMU_ADDRESS)) {
                reply.status = MECHSIM_BUS_NACK;
            }
            if (reply.status != MECHSIM_BUS_OK) {
                continue;
            }
            std::uint32_t pointer = 0U;
            if (request.write_count > 0U) {
                pointer = request.write[0];
            }
            for (std::uint8_t byte = 1U; byte < request.write_count; ++byte) {
                imu_registers[(pointer + byte - 1U) % 128U] = request.write[byte];
            }
            reply.read_count = request.read_count;
            for (std::uint8_t byte = 0U; byte < request.read_count; ++byte) {
                reply.read[byte] = imu_registers[(pointer + byte) % 128U];
            }
        }
    }

    void check_invariants(const mechsim_board_outputs& outputs) const
    {
        REQUIRE(outputs.uart_tx_count <= MECHSIM_UART_TX_BYTES);
        REQUIRE(outputs.bus_request_count <= MECHSIM_BUS_TRANSACTION_COUNT);
        for (std::uint32_t channel = 0U; channel < MECHSIM_FRAME_COUNT; ++channel) {
            if (channel != GANTRY_FRAME_LOAD) {
                REQUIRE(outputs.frame_read[channel] == 0U);
            }
        }
        REQUIRE(((outputs.frame_read[GANTRY_FRAME_LOAD] == 0U)
                 || (outputs.frame_read[GANTRY_FRAME_LOAD] == GANTRY_LOAD_FRAME_SELECT)));
        REQUIRE(outputs.event_count <= MECHSIM_EVENT_LOG_COUNT);
        for (std::uint32_t index = outputs.uart_tx_count; index < MECHSIM_UART_TX_BYTES; ++index) {
            REQUIRE(outputs.uart_tx[index] == 0U);
        }
        for (std::uint32_t index = outputs.event_count; index < MECHSIM_EVENT_LOG_COUNT; ++index) {
            REQUIRE(outputs.event_log[index].code == 0U);
            REQUIRE(outputs.event_log[index].arg == 0U);
        }
        for (std::uint32_t axis = 0U; axis < axis_count; ++axis) {
            if (outputs.step_count[step_channel[axis]] != 0U) {
                REQUIRE(outputs.digital_out[enable_channel[axis]] == GANTRY_ENABLE_ACTIVE_LEVEL);
                REQUIRE(rail_live_in);
            }
        }
        for (std::uint32_t axis = 0U; axis < MECHSIM_AXIS_COUNT; ++axis) {
            REQUIRE(outputs.direction[axis] == MECHSIM_LEVEL_LOW);
            REQUIRE(outputs.enable[axis] == MECHSIM_LEVEL_LOW);
            if ((axis != MECHSIM_CH_X_DRIVER_STEP) && (axis != MECHSIM_CH_Y_DRIVER_STEP)
                && (axis != MECHSIM_CH_LIFT_DRIVER_STEP)) {
                REQUIRE(outputs.step_count[axis] == 0U);
            }
        }
        const bool lift_enabled = outputs.digital_out[MECHSIM_CH_LIFT_DRIVER_ENABLE] == GANTRY_ENABLE_ACTIVE_LEVEL;
        const bool brake_released = outputs.digital_out[GANTRY_CH_BRAKE_RELEASE_OUT] == MECHSIM_LEVEL_HIGH;
        REQUIRE(brake_released == (lift_enabled && (outputs.state_code != GANTRY_STATE_FAULT)));
        for (std::uint32_t pin = 0U; pin < MECHSIM_DIGITAL_OUT_COUNT; ++pin) {
            if ((pin > MECHSIM_CH_WATCHDOG_HEARTBEAT) && (pin != GANTRY_CH_BRAKE_RELEASE_OUT)) {
                REQUIRE(outputs.digital_out[pin] == MECHSIM_LEVEL_LOW);
            }
        }
    }
};

// Parses "current_position x y" in metres into micrometres.
bool parse_position(const std::string& line, std::int64_t& x_um, std::int64_t& y_um)
{
    if (line.rfind("current_position ", 0) != 0) {
        return false;
    }
    double x = 0.0;
    double y = 0.0;
    if (std::sscanf(line.c_str(), "current_position %lf %lf", &x, &y) != 2) {
        return false;
    }
    x_um = std::llround(x * 1e6);
    y_um = std::llround(y * 1e6);
    return true;
}

std::uint16_t transition(std::uint8_t from, std::uint8_t to)
{
    return static_cast<std::uint16_t>((static_cast<std::uint32_t>(from) << 8U) | to);
}

bool has_event(const std::vector<Event>& events, std::uint8_t code, std::uint16_t arg)
{
    for (const Event& event : events) {
        if ((event.code == code) && (event.arg == arg)) {
            return true;
        }
    }
    return false;
}

}  // namespace gantry_test
