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
#include "arm_config.h"
#include "channels.h"

namespace {

// ===== Plant ==========================================================================================================

constexpr std::uint32_t joint_count = 2U;
constexpr double two_pi = 6.283185307179586;
constexpr double steps_per_rad = ARM_STEPS_PER_JOINT_REV / two_pi;
constexpr std::uint32_t step_channel[joint_count] = {MECHSIM_CH_SHOULDER_DRIVER_STEP, MECHSIM_CH_ELBOW_DRIVER_STEP};
constexpr std::uint32_t dir_channel[joint_count] = {MECHSIM_CH_SHOULDER_DRIVER_DIR, MECHSIM_CH_ELBOW_DRIVER_DIR};
constexpr std::uint32_t enable_channel[joint_count] = {MECHSIM_CH_SHOULDER_DRIVER_ENABLE, MECHSIM_CH_ELBOW_DRIVER_ENABLE};
constexpr std::uint32_t switch_channel[joint_count] = {MECHSIM_CH_SHOULDER_HOME_OUT, MECHSIM_CH_ELBOW_HOME_OUT};
constexpr std::uint32_t encoder_channel[joint_count] = {
    MECHSIM_CH_SHOULDER_ENCODER_CHANNEL_A, MECHSIM_CH_ELBOW_ENCODER_CHANNEL_A};
constexpr double home_rad[joint_count] = {ARM_SHOULDER_HOME_URAD * 1e-6, ARM_ELBOW_HOME_URAD * 1e-6};
constexpr std::uint32_t brake_wait_ticks = (ARM_BRAKE_RELEASE_WAIT_MS * MECHSIM_APP_TICK_HZ + 999U) / 1000U;
/* A target's solve runs one atan2 on each of the three ticks after the command's (FW-065, FW-070). */
constexpr std::int64_t solve_ticks = 3;

std::int64_t steps_of(double rad)
{
    return static_cast<std::int64_t>(std::llround(rad * steps_per_rad));
}

std::int64_t counts_of(std::int64_t steps)
{
    std::int64_t scaled = steps * ARM_COUNTS_PER_JOINT_REV;
    if (scaled < 0) {
        return -((-scaled + ARM_STEPS_PER_JOINT_REV - 1) / ARM_STEPS_PER_JOINT_REV);
    }
    return scaled / ARM_STEPS_PER_JOINT_REV;
}

/* The elbow-up solution in double precision, the oracle of FW-065 (docs/spec/fw.md, Open parameters, arm). */
void elbow_up(double x, double y, double joints[joint_count])
{
    const double l1 = ARM_L1_UM * 1e-6;
    const double l2 = ARM_L2_UM * 1e-6;
    double d = (x * x + y * y - l1 * l1 - l2 * l2) / (2.0 * l1 * l2);
    if (d > 1.0) {
        d = 1.0;
    }
    if (d < -1.0) {
        d = -1.0;
    }
    joints[1] = -std::acos(d);
    joints[0] = std::atan2(y, x) - std::atan2(l2 * std::sin(joints[1]), l1 + l2 * std::cos(joints[1]));
    if (joints[0] > two_pi / 2.0) {
        joints[0] = joints[0] - two_pi;
    }
}

/* A coordinate in micrometres as the operator line's metres, exactly. */
std::string metres(std::int64_t um)
{
    char text[32];
    std::int64_t magnitude = std::llabs(um);
    const char* sign = "";
    if (um < 0) {
        sign = "-";
    }
    std::snprintf(text, sizeof(text), "%s%lld.%06lld", sign, static_cast<long long>(magnitude / 1000000),
        static_cast<long long>(magnitude % 1000000));
    return std::string(text);
}

/* Where the double-precision solution lies against the commandable ranges: 1 clearly inside, -1 clearly outside, 0
 * within 1e-5 rad of a bound, where the fixed-point verdict may go either way. */
int range_verdict(const double joints[joint_count])
{
    const double low[joint_count] = {ARM_SHOULDER_MIN_URAD * 1e-6, ARM_ELBOW_MIN_URAD * 1e-6};
    const double high[joint_count] = {ARM_SHOULDER_MAX_URAD * 1e-6, ARM_ELBOW_MAX_URAD * 1e-6};
    const double margin = 1e-5;
    int verdict = 1;
    for (std::uint32_t joint = 0U; joint < joint_count; ++joint) {
        if ((joints[joint] < low[joint] - margin) || (joints[joint] > high[joint] + margin)) {
            return -1;
        }
        if ((joints[joint] < low[joint] + margin) || (joints[joint] > high[joint] - margin)) {
            verdict = 0;
        }
    }
    return verdict;
}

struct Event {
    std::uint8_t code;
    std::uint16_t arg;
};

/* Two geared joints in joint microsteps: each joint follows its driver's steps and direction (unless stalled), its
 * joint-side encoder reports the A + B count change (all on channel A), its home switch is active at or below the
 * switch's angle, and the motor rail feeds the E-stop status input. */
class Plant {
public:
    explicit Plant(double shoulder_rad = -1.5707963267948966, double elbow_rad = 0.0)
    {
        position[0] = steps_of(shoulder_rad);
        position[1] = steps_of(elbow_rad);
        mechsim_app_init();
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

    std::int64_t run_until_state(std::uint8_t state, std::int64_t max_ticks)
    {
        return run_until([state](const mechsim_board_outputs& out) { return out.state_code == state; }, max_ticks);
    }

    void home()
    {
        tick("home\n");
        REQUIRE(run_until_state(ARM_STATE_READY, 40000) > 0);
        for (std::uint32_t joint = 0U; joint < joint_count; ++joint) {
            origin_offset[joint] = position[joint] - steps_of(home_rad[joint]);
        }
        tx.clear();
        events.clear();
    }

    /* The joint's position as the firmware counts it: the switch trips up to one homing tick (2 steps) past its angle,
     * and the firmware takes the angle as its origin. */
    std::int64_t fw(std::uint32_t joint) const
    {
        return position[joint] - origin_offset[joint];
    }

    bool has_event(std::uint8_t code, std::uint16_t arg) const
    {
        for (const Event& event : events) {
            if ((event.code == code) && (event.arg == arg)) {
                return true;
            }
        }
        return false;
    }

    std::int64_t position[joint_count]{};
    std::int64_t extra_counts[joint_count]{};
    std::int64_t origin_offset[joint_count]{};
    bool stalled[joint_count]{};
    bool switch_stuck_active[joint_count]{};
    std::int64_t switch_release_lag[joint_count]{};
    bool switches_work = true;
    bool rail_live = true;
    std::int64_t ticks = 0;
    std::string tx;
    std::vector<Event> events;
    mechsim_board_outputs last{};

private:
    bool switch_active[joint_count]{};

    void apply(mechsim_board_inputs& inputs)
    {
        for (std::uint32_t joint = 0U; joint < joint_count; ++joint) {
            std::int64_t before = counts_of(position[joint]);
            std::int64_t steps = static_cast<std::int64_t>(last.step_count[step_channel[joint]]);
            if (stalled[joint] || !rail_live) {
                steps = 0;
            }
            if (last.digital_out[dir_channel[joint]] == ARM_DIR_POSITIVE_LEVEL) {
                position[joint] = position[joint] + steps;
            } else {
                position[joint] = position[joint] - steps;
            }
            inputs.counter_delta[encoder_channel[joint]] =
                static_cast<std::int32_t>(counts_of(position[joint]) - before + extra_counts[joint]);
            extra_counts[joint] = 0;
            /* Once active, a switch releases only above its angle by its lag. */
            std::int64_t threshold = steps_of(home_rad[joint]);
            if (switch_active[joint]) {
                threshold = threshold + switch_release_lag[joint];
            }
            switch_active[joint] = switch_stuck_active[joint] || (switches_work && (position[joint] <= threshold));
            if (switch_active[joint]) {
                inputs.digital_in[switch_channel[joint]] = ARM_SWITCH_ACTIVE_LEVEL;
            }
        }
        if (rail_live) {
            inputs.digital_in[ARM_CH_ESTOP_STATUS_IN] = MECHSIM_LEVEL_HIGH;
        }
    }

    static void check_invariants(const mechsim_board_outputs& out)
    {
        for (std::uint32_t index = 0U; index < MECHSIM_AXIS_COUNT; ++index) {
            REQUIRE(out.direction[index] == MECHSIM_LEVEL_LOW);
            REQUIRE(out.enable[index] == MECHSIM_LEVEL_LOW);
        }
        REQUIRE(out.uart_tx_count <= MECHSIM_UART_TX_BYTES);
        REQUIRE(out.event_count <= MECHSIM_EVENT_LOG_COUNT);
        REQUIRE(out.bus_request_count == 0U);
        REQUIRE(out.digital_out[ARM_CH_SHOULDER_BRAKE_OUT] == out.digital_out[ARM_CH_ELBOW_BRAKE_OUT]);
        if (out.digital_out[ARM_CH_SHOULDER_BRAKE_OUT] == MECHSIM_LEVEL_HIGH) {
            REQUIRE(out.digital_out[enable_channel[0]] == ARM_ENABLE_ACTIVE_LEVEL);
            REQUIRE(out.digital_out[enable_channel[1]] == ARM_ENABLE_ACTIVE_LEVEL);
        }
        if (out.state_code == ARM_STATE_FAULT || out.state_code == ARM_STATE_NOT_HOMED) {
            REQUIRE(out.step_count[step_channel[0]] == 0U);
            REQUIRE(out.step_count[step_channel[1]] == 0U);
            REQUIRE(out.digital_out[ARM_CH_SHOULDER_BRAKE_OUT] == MECHSIM_LEVEL_LOW);
            REQUIRE(out.digital_out[enable_channel[0]] == ARM_ENABLE_INACTIVE_LEVEL);
        }
    }
};

std::uint32_t total_steps(const mechsim_board_outputs& out)
{
    return out.step_count[step_channel[0]] + out.step_count[step_channel[1]];
}

/* Runs a move and records each joint's steps per tick until READY; returns the ticks taken. */
std::int64_t run_move(Plant& plant, const std::string& line, std::vector<std::uint32_t> per_tick[joint_count])
{
    plant.tick(line);
    bool started = false;
    for (std::int64_t count = 1; count <= 40000; ++count) {
        mechsim_board_outputs out = plant.tick();
        for (std::uint32_t joint = 0U; joint < joint_count; ++joint) {
            per_tick[joint].push_back(out.step_count[step_channel[joint]]);
        }
        if (out.state_code == ARM_STATE_MOVING) {
            started = true;
        }
        /* READY while a target's solve runs; a move of zero length is MOVING within one tick only. */
        if ((out.state_code == ARM_STATE_READY) && (started || (count > solve_ticks + 1))) {
            /* The plant applies a tick's steps on the next tick: one more tick takes in the move's last steps. */
            plant.tick();
            return count;
        }
    }
    return -1;
}

}  // namespace

// ===== Not homed and homing ===========================================================================================

TEST_CASE("arm: power on refuses a target before homing, with no motion and the brakes engaged", "[FW-062][FW-067]")
{
    Plant plant;
    mechsim_board_outputs out = plant.tick();
    REQUIRE(out.state_code == ARM_STATE_NOT_HOMED);
    out = plant.tick("target 0.4 0.1\n");
    REQUIRE(out.fault_code == ARM_FAULT_NOT_HOMED);
    REQUIRE(plant.tx == "status 1 1\n");
    out = plant.tick("joints 0 0\n");
    REQUIRE(out.fault_code == ARM_FAULT_NOT_HOMED);
    for (int count = 0; count < 200; ++count) {
        out = plant.tick();
        REQUIRE(total_steps(out) == 0U);
        REQUIRE(out.digital_out[ARM_CH_SHOULDER_BRAKE_OUT] == MECHSIM_LEVEL_LOW);
        REQUIRE(out.fault_code == ARM_FAULT_NONE);
    }
    REQUIRE(plant.position[0] == steps_of(-1.5707963267948966));
    REQUIRE(plant.fw(1) == 0);
}

TEST_CASE("arm: homing turns both joints negative to their switches and sets each origin at its switch angle", "[FW-062]")
{
    Plant plant;
    plant.tick("home\n");
    REQUIRE(plant.last.state_code == ARM_STATE_HOMING);
    REQUIRE(plant.last.digital_out[ARM_CH_SHOULDER_BRAKE_OUT] == MECHSIM_LEVEL_HIGH);
    REQUIRE(plant.has_event(ARM_EVENT_MOTION_START, ARM_JOINT_SHOULDER));
    REQUIRE(plant.has_event(ARM_EVENT_MOTION_START, ARM_JOINT_ELBOW));
    REQUIRE(plant.run_until_state(ARM_STATE_READY, 40000) > 0);
    REQUIRE(plant.has_event(ARM_EVENT_ORIGIN, ARM_JOINT_SHOULDER));
    REQUIRE(plant.has_event(ARM_EVENT_ORIGIN, ARM_JOINT_ELBOW));
    for (std::uint32_t joint = 0U; joint < joint_count; ++joint) {
        REQUIRE(plant.position[joint] <= steps_of(home_rad[joint]));
        REQUIRE(plant.position[joint] >= steps_of(home_rad[joint]) - 4);
    }
    REQUIRE(plant.tx.find("status 3 0\n") != std::string::npos);
    plant.tx.clear();
    plant.run_until([](const mechsim_board_outputs&) { return false; }, 100);
    REQUIRE(plant.tx == "current_joints -1.600000 -2.400000\n");
}

TEST_CASE("arm: no joint steps until the brakes have had their release wait", "[FW-067]")
{
    Plant plant;
    plant.tick("home\n");
    for (std::uint32_t count = 1U; count < brake_wait_ticks; ++count) {
        REQUIRE(total_steps(plant.tick()) == 0U);
    }
    std::uint32_t moved = 0U;
    for (int count = 0; count < 20; ++count) {
        moved = moved + total_steps(plant.tick());
    }
    REQUIRE(moved > 0U);
}

TEST_CASE("arm: a switch that never trips faults the homing after the joint's whole range", "[FW-062]")
{
    Plant plant;
    plant.switches_work = false;
    plant.tick("home\n");
    REQUIRE(plant.run_until_state(ARM_STATE_FAULT, 60000) > 0);
    REQUIRE(plant.last.fault_code == ARM_FAULT_HOMING_FAILED);
    REQUIRE(plant.position[0] <= steps_of(-1.5707963267948966 - 3.5) + 2);
    plant.switches_work = true;
    /* The host plant has no hard stops: put the joints where the lower stops would have held them before re-homing. */
    plant.position[0] = steps_of(-1.75);
    plant.position[1] = steps_of(-2.5);
    plant.home();
    REQUIRE(plant.last.state_code == ARM_STATE_READY);
}

/* Review F1: a joint between its switch and its lower limit backs off positive until the switch clears, then approaches
 * as from above, so its origin is the switch's angle and a commanded angle lands where it should. */
TEST_CASE("arm: homing from below a switch backs off until it clears, then approaches; the origin as from above", "[FW-062]")
{
    const double starts[][joint_count] = {{-1.7, 0.0}, {-1.0, -2.45}, {-1.75, -2.5}, {-1.6000001, -2.4000001}};
    for (const auto& start : starts) {
        Plant plant(start[0], start[1]);
        INFO("start " << start[0] << " " << start[1]);
        std::int64_t highest[joint_count] = {plant.position[0], plant.position[1]};
        bool turned_negative_below[joint_count] = {false, false};
        plant.tick("home\n");
        REQUIRE(plant.last.state_code == ARM_STATE_HOMING);
        for (std::int64_t count = 0; (count < 40000) && (plant.last.state_code == ARM_STATE_HOMING); ++count) {
            mechsim_board_outputs out = plant.tick();
            for (std::uint32_t joint = 0U; joint < joint_count; ++joint) {
                if (plant.position[joint] > highest[joint]) {
                    highest[joint] = plant.position[joint];
                }
                const bool below = plant.position[joint] <= steps_of(home_rad[joint]);
                const bool negative = out.digital_out[dir_channel[joint]] == ARM_DIR_NEGATIVE_LEVEL;
                if (below && negative && (out.step_count[step_channel[joint]] > 0U)
                    && (highest[joint] <= steps_of(home_rad[joint]))) {
                    turned_negative_below[joint] = true;
                }
            }
        }
        REQUIRE(plant.last.state_code == ARM_STATE_READY);
        for (std::uint32_t joint = 0U; joint < joint_count; ++joint) {
            INFO("joint " << joint);
            REQUIRE_FALSE(turned_negative_below[joint]);
            REQUIRE(plant.has_event(ARM_EVENT_ORIGIN, static_cast<std::uint16_t>(joint)));
            REQUIRE(plant.position[joint] <= steps_of(home_rad[joint]));
            REQUIRE(plant.position[joint] >= steps_of(home_rad[joint]) - 4);
            if (std::llround(start[joint] * steps_per_rad) <= steps_of(home_rad[joint])) {
                /* Cleared above the switch and stopped on the clearing tick: at most one homing tick past it. */
                REQUIRE(highest[joint] > steps_of(home_rad[joint]));
                REQUIRE(highest[joint] <= steps_of(home_rad[joint]) + 3);
            }
        }
        plant.home();
        std::vector<std::uint32_t> per_tick[joint_count];
        REQUIRE(run_move(plant, "joints 0 0\n", per_tick) > 0);
        REQUIRE(std::llabs(plant.position[0]) <= 4);
        REQUIRE(std::llabs(plant.position[1]) <= 4);
    }
}

TEST_CASE("arm: after a fall below the switch latches encoder_mismatch, home recovers the true origin", "[FW-062][FW-069]")
{
    Plant plant;
    plant.home();
    const std::int64_t fallen = steps_of(-1.72);
    plant.extra_counts[0] = counts_of(fallen) - counts_of(plant.position[0]);
    plant.position[0] = fallen;
    REQUIRE(plant.run_until_state(ARM_STATE_FAULT, 5) > 0);
    REQUIRE(plant.last.fault_code == ARM_FAULT_ENCODER_MISMATCH);
    plant.home();
    REQUIRE(plant.position[0] <= steps_of(home_rad[0]));
    REQUIRE(plant.position[0] >= steps_of(home_rad[0]) - 4);
    std::vector<std::uint32_t> per_tick[joint_count];
    REQUIRE(run_move(plant, "joints 0 0\n", per_tick) > 0);
    REQUIRE(std::llabs(plant.position[0]) <= 4);
}

/* FW-062: the back-off needs at most the span from the lower limit to the switch (0.15 and 0.10 rad, the design's), so a
 * switch stuck active stops the joint within that span plus the 0.02 rad margin, not its whole travel. */
TEST_CASE("arm: a switch stuck active faults the back-off within the lower limit's span plus the margin", "[FW-062]")
{
    const double lower_limit[joint_count] = {-1.75, -2.5};
    const double margin = 0.02;
    /* The bound is checked before a tick's steps: one tick at the homing speed past it, rounded up. */
    const std::int64_t tick_steps =
        static_cast<std::int64_t>(std::ceil(ARM_HOMING_SPEED_URAD_S * 1e-6 / MECHSIM_APP_TICK_HZ * steps_per_rad));
    const double starts[][joint_count] = {{-1.5707963267948966, 0.0}, {-1.75, -2.5}, {1.75, 2.5}};
    for (const auto& pose : starts) {
        for (std::uint32_t stuck = 0U; stuck < joint_count; ++stuck) {
            INFO("joint " << stuck << " start " << pose[0] << " " << pose[1]);
            Plant plant(pose[0], pose[1]);
            const std::int64_t start = plant.position[stuck];
            const std::int64_t bound = steps_of(home_rad[stuck] - lower_limit[stuck] + margin);
            plant.switch_stuck_active[stuck] = true;
            plant.tick("home\n");
            REQUIRE(plant.run_until_state(ARM_STATE_FAULT, 60000) > 0);
            REQUIRE(plant.last.fault_code == ARM_FAULT_HOMING_FAILED);
            const std::int64_t travel = plant.position[stuck] - start;
            std::printf("arm: joint %u stuck active from %.4f rad: %lld microsteps (%.5f rad), bound %lld + %lld\n",
                static_cast<unsigned>(stuck), pose[stuck], static_cast<long long>(travel),
                static_cast<double>(travel) / steps_per_rad, static_cast<long long>(bound),
                static_cast<long long>(tick_steps));
            REQUIRE(travel >= bound - 1);
            REQUIRE(travel <= bound + tick_steps);
            /* The host plant has no hard stops: put the joint back where the stop would have held it before re-homing. */
            plant.switch_stuck_active[stuck] = false;
            plant.position[stuck] = start;
            plant.home();
            REQUIRE(plant.last.state_code == ARM_STATE_READY);
        }
    }
}

TEST_CASE("arm: a joint at its lower limit homes with its switch clearing late by up to the margin, and not later", "[FW-062]")
{
    const double lower_limit[joint_count] = {-1.75, -2.5};
    for (std::uint32_t late = 0U; late < joint_count; ++late) {
        INFO("joint " << late);
        const std::int64_t bound = steps_of(home_rad[late] - lower_limit[late] + 0.02);
        const std::int64_t span = steps_of(home_rad[late]) - steps_of(lower_limit[late]);
        /* The switch's own resolution, 0.1 deg, and the largest lag whose clearing is read before the bound. */
        const std::int64_t lags[] = {steps_of(0.1 * two_pi / 360.0), bound - span - 1};
        for (const std::int64_t lag : lags) {
            Plant plant(lower_limit[0], lower_limit[1]);
            plant.switch_release_lag[late] = lag;
            plant.home();
            REQUIRE(plant.last.state_code == ARM_STATE_READY);
        }
        Plant plant(lower_limit[0], lower_limit[1]);
        plant.switch_release_lag[late] = bound - span + 4;
        plant.tick("home\n");
        REQUIRE(plant.run_until_state(ARM_STATE_FAULT, 60000) > 0);
        REQUIRE(plant.last.fault_code == ARM_FAULT_HOMING_FAILED);
    }
}

// ===== Moves ==========================================================================================================

TEST_CASE("arm: a target moves both joints to the elbow-up solution, the profiles starting and ending together", "[FW-065][FW-066]")
{
    Plant plant;
    plant.home();
    std::vector<std::uint32_t> per_tick[joint_count];
    std::int64_t ticks = run_move(plant, "target 0.4 0.1\n", per_tick);
    REQUIRE(ticks > 0);
    double joints[joint_count];
    elbow_up(0.4, 0.1, joints);
    REQUIRE(std::fabs(joints[0] - 0.891231) < 1e-6);
    REQUIRE(std::fabs(joints[1] + 1.453863) < 1e-6);
    for (std::uint32_t joint = 0U; joint < joint_count; ++joint) {
        REQUIRE(std::llabs(plant.fw(joint) - steps_of(joints[joint])) <= 1);
    }
    std::int64_t first[joint_count] = {-1, -1};
    std::int64_t final_tick[joint_count] = {-1, -1};
    const double cruise_steps = ARM_MAX_SPEED_URAD_S * 1e-6 * steps_per_rad / MECHSIM_APP_TICK_HZ;
    for (std::uint32_t joint = 0U; joint < joint_count; ++joint) {
        for (std::size_t index = 0U; index < per_tick[joint].size(); ++index) {
            REQUIRE(per_tick[joint][index] <= static_cast<std::uint32_t>(cruise_steps) + 1U);
            if (per_tick[joint][index] > 0U) {
                if (first[joint] < 0) {
                    first[joint] = static_cast<std::int64_t>(index);
                }
                final_tick[joint] = static_cast<std::int64_t>(index);
            }
        }
    }
    REQUIRE(std::llabs(first[0] - first[1]) <= 60);
    REQUIRE(std::llabs(final_tick[0] - final_tick[1]) <= 60);
    /* The longer joint (the shoulder, 2.49 rad) takes d / v + v / a = 6.63 s at 0.4 rad/s and 1 rad/s^2. */
    const double duration = (joints[0] - home_rad[0]) / 0.4 + 0.4;
    REQUIRE(std::fabs(static_cast<double>(ticks) - duration * MECHSIM_APP_TICK_HZ) < 60.0);
    REQUIRE(plant.has_event(ARM_EVENT_MOTION_END, ARM_JOINT_SHOULDER));
    REQUIRE(plant.has_event(ARM_EVENT_MOTION_END, ARM_JOINT_ELBOW));
}

TEST_CASE("arm: the fixed-point kinematics match the double-precision elbow-up solution across the workspace", "[FW-065]")
{
    const double targets[][2] = {{0.4, 0.1}, {0.55, 0.0}, {0.3, 0.3}, {0.2, 0.4}, {0.25, -0.35}, {0.5, -0.1},
        {0.21, 0.0}, {0.38, 0.38}, {0.1, -0.5}, {0.45, 0.2}, {0.3, -0.2}};
    for (const auto& target : targets) {
        Plant plant;
        plant.home();
        double joints[joint_count];
        elbow_up(target[0], target[1], joints);
        char line[64];
        std::snprintf(line, sizeof(line), "target %.6f %.6f\n", target[0], target[1]);
        std::vector<std::uint32_t> per_tick[joint_count];
        INFO(line);
        REQUIRE(run_move(plant, line, per_tick) > 0);
        for (std::uint32_t joint = 0U; joint < joint_count; ++joint) {
            REQUIRE(std::llabs(plant.fw(joint) - steps_of(joints[joint])) <= 1);
        }
    }
}

/* Review F6: a 1 cm grid over the annulus (snake order, so most moves are short), 1 degree steps on its outer boundary
 * (coordinates cut toward zero so r <= 0.55 m) and the elbow range's refusal region 0.05 m <= r < 0.2047 m. Every
 * target clearly inside the ranges ends within one microstep of the double-precision solution, every one clearly
 * outside is refused. */
TEST_CASE("arm: the kinematics stay within one microstep of the closed form over a grid of the annulus and its boundary", "[FW-065][FW-064]")
{
    std::vector<std::int64_t> xs;
    std::vector<std::int64_t> ys;
    const std::int64_t low = ARM_REACH_MIN_UM;
    const std::int64_t high = ARM_REACH_MAX_UM;
    for (std::int64_t row = -55; row <= 55; ++row) {
        for (std::int64_t col = -55; col <= 55; ++col) {
            std::int64_t column = col;
            if ((row % 2) != 0) {
                column = -col;
            }
            const std::int64_t x = column * 10000;
            const std::int64_t y = row * 10000;
            if ((x * x + y * y >= low * low) && (x * x + y * y <= high * high)) {
                xs.push_back(x);
                ys.push_back(y);
            }
        }
    }
    for (int degree = -180; degree < 180; ++degree) {
        const double angle = static_cast<double>(degree) * two_pi / 360.0;
        std::int64_t x = static_cast<std::int64_t>(std::trunc(static_cast<double>(high) * std::cos(angle)));
        std::int64_t y = static_cast<std::int64_t>(std::trunc(static_cast<double>(high) * std::sin(angle)));
        REQUIRE(x * x + y * y <= high * high);
        xs.push_back(x);
        ys.push_back(y);
    }
    const std::int64_t inner[] = {50000, 50001, 50200, 100000, 150000, 204000, 204600, 205000};
    for (std::int64_t radius : inner) {
        for (int degree = -180; degree < 180; degree += 30) {
            const double angle = static_cast<double>(degree) * two_pi / 360.0;
            xs.push_back(static_cast<std::int64_t>(std::llround(static_cast<double>(radius) * std::cos(angle))));
            ys.push_back(static_cast<std::int64_t>(std::llround(static_cast<double>(radius) * std::sin(angle))));
        }
    }
    Plant plant;
    plant.home();
    double worst = 0.0;
    std::size_t accepted = 0U;
    std::size_t refused = 0U;
    for (std::size_t index = 0U; index < xs.size(); ++index) {
        double joints[joint_count];
        elbow_up(static_cast<double>(xs[index]) * 1e-6, static_cast<double>(ys[index]) * 1e-6, joints);
        const int verdict = range_verdict(joints);
        const std::string line = "target " + metres(xs[index]) + " " + metres(ys[index]) + "\n";
        INFO(line);
        mechsim_board_outputs out = plant.tick(line);
        for (std::int64_t stage = 0; (stage < solve_ticks) && (out.fault_code == ARM_FAULT_NONE); ++stage) {
            out = plant.tick();
        }
        if (out.fault_code == ARM_FAULT_OUTSIDE_WORKSPACE) {
            REQUIRE(verdict != 1);
            refused = refused + 1U;
            continue;
        }
        REQUIRE(out.fault_code == ARM_FAULT_NONE);
        REQUIRE(verdict != -1);
        REQUIRE(plant.run_until_state(ARM_STATE_READY, 40000) > 0);
        plant.tick();
        for (std::uint32_t joint = 0U; joint < joint_count; ++joint) {
            const double error = std::fabs(static_cast<double>(plant.fw(joint)) - joints[joint] * steps_per_rad);
            if (error > worst) {
                worst = error;
            }
            REQUIRE(error <= 1.0);
        }
        accepted = accepted + 1U;
    }
    std::printf("FW-065 grid: %zu accepted, %zu refused, worst %.4f microsteps (%.3e rad) from the closed form\n",
        accepted, refused, worst, worst / steps_per_rad);
    REQUIRE(accepted > 1000U);
    REQUIRE(refused > 100U);
}

TEST_CASE("arm: a joints command moves to the given angles, the extended pose included", "[FW-063][FW-066]")
{
    Plant plant;
    plant.home();
    std::vector<std::uint32_t> per_tick[joint_count];
    REQUIRE(run_move(plant, "joints 0 0\n", per_tick) > 0);
    REQUIRE(plant.fw(0) == 0);
    REQUIRE(plant.fw(1) == 0);
    /* The arrival line reports the encoders: the origin's angle plus whole counts (2.618e-3 rad each), the last tick's
     * counts still to come, so within two counts of the commanded angles. */
    const std::size_t status_at = plant.tx.rfind("status 3 0\n");
    REQUIRE(status_at != std::string::npos);
    const std::size_t at = plant.tx.rfind("current_joints ", status_at);
    REQUIRE(at != std::string::npos);
    char* end = nullptr;
    const double shoulder = std::strtod(plant.tx.c_str() + at + 15, &end);
    const double elbow = std::strtod(end, nullptr);
    REQUIRE(std::fabs(shoulder) <= 2.0 * two_pi / ARM_COUNTS_PER_JOINT_REV);
    REQUIRE(std::fabs(elbow) <= 2.0 * two_pi / ARM_COUNTS_PER_JOINT_REV);
    std::vector<std::uint32_t> again[joint_count];
    REQUIRE(run_move(plant, "joints 1.7 2.4\n", again) > 0);
    REQUIRE(plant.fw(0) == steps_of(1.7));
    REQUIRE(plant.fw(1) == steps_of(2.4));
}

TEST_CASE("arm: a fault during a target's solve cancels it; nothing moves after the recovery", "[FW-065][FW-068]")
{
    for (std::int64_t stage = 0; stage < solve_ticks; ++stage) {
        INFO("rail cut after " << stage << " solve ticks");
        Plant plant;
        plant.home();
        REQUIRE(plant.tick("target 0.4 0.1\n").fault_code == ARM_FAULT_NONE);
        for (std::int64_t count = 0; count < stage; ++count) {
            REQUIRE(plant.tick().state_code == ARM_STATE_READY);
        }
        plant.rail_live = false;
        REQUIRE(plant.tick().fault_code == ARM_FAULT_ESTOP);
        plant.rail_live = true;
        REQUIRE(plant.tick("reset\n").state_code == ARM_STATE_NOT_HOMED);
        plant.home();
        for (int count = 0; count < 20; ++count) {
            REQUIRE(total_steps(plant.tick()) == 0U);
            REQUIRE(plant.last.state_code == ARM_STATE_READY);
        }
    }
}

// ===== Workspace ======================================================================================================

TEST_CASE("arm: targets outside the reach or needing a joint beyond its range are refused with no motion", "[FW-064]")
{
    Plant plant;
    plant.home();
    const char* refused[] = {"target 0.5 0.3\n", "target 0.01 0.01\n", "target 0.15 0\n", "target -0.3 0.2\n",
        "target 0.550001 0\n", "target 3 3\n", "target -999 0\n", "target 0.1 0.45\n", "target 0 0.3\n", "joints 1.700001 0\n", "joints -1.600001 0\n",
        "joints 0 2.400001\n", "joints 0 -2.400001\n"};
    for (const char* line : refused) {
        INFO(line);
        mechsim_board_outputs out = plant.tick(line);
        /* A reach refusal comes on the command's tick, a range refusal with the solve's last stage (FW-065). */
        for (std::int64_t stage = 0; (stage < solve_ticks) && (out.fault_code == ARM_FAULT_NONE); ++stage) {
            REQUIRE(total_steps(out) == 0U);
            out = plant.tick();
        }
        REQUIRE(out.fault_code == ARM_FAULT_OUTSIDE_WORKSPACE);
        REQUIRE(out.state_code == ARM_STATE_READY);
        for (int count = 0; count < 5; ++count) {
            out = plant.tick();
            REQUIRE(total_steps(out) == 0U);
            REQUIRE(out.state_code == ARM_STATE_READY);
        }
    }
    std::vector<std::uint32_t> per_tick[joint_count];
    REQUIRE(run_move(plant, "target 0.55 0\n", per_tick) > 0);
    REQUIRE(plant.fw(0) == 0);
    REQUIRE(plant.fw(1) == 0);
}

// ===== Operator link ==================================================================================================

TEST_CASE("arm: malformed lines are refused and a command while busy is refused", "[FW-063]")
{
    Plant plant;
    const char* malformed[] = {"target 0.4\n", "target 0.4 0.1 0\n", "target 0.4 0.1234567\n", "joints a b\n",
        "home now\n", "fly\n", "target 1e-1 0.1\n"};
    for (const char* line : malformed) {
        INFO(line);
        REQUIRE(plant.tick(line).fault_code == ARM_FAULT_MALFORMED);
    }
    REQUIRE(plant.tick("reset\n").fault_code == ARM_FAULT_NOTHING_TO_RESET);
    plant.tick("home\n");
    REQUIRE(plant.tick("target 0.4 0.1\n").fault_code == ARM_FAULT_BUSY);
    REQUIRE(plant.tick("home\n").fault_code == ARM_FAULT_BUSY);
    REQUIRE(plant.run_until_state(ARM_STATE_READY, 40000) > 0);
    REQUIRE(plant.tick("target 0.4 0.1\r\n").fault_code == ARM_FAULT_NONE);
    /* Busy while the target's solve runs (FW-065), then while the move does. */
    REQUIRE(plant.tick("joints 0 0\n").fault_code == ARM_FAULT_BUSY);
    REQUIRE(plant.last.state_code == ARM_STATE_READY);
    REQUIRE(plant.tick("home\n").fault_code == ARM_FAULT_BUSY);
    REQUIRE(plant.tick("target 0.3 0.3\n").fault_code == ARM_FAULT_BUSY);
    REQUIRE(plant.last.state_code == ARM_STATE_READY);
    REQUIRE(plant.tick().state_code == ARM_STATE_MOVING);
    REQUIRE(plant.tick("joints 0 0\n").fault_code == ARM_FAULT_BUSY);
    REQUIRE(plant.tick("target 0.3 0.3\n").fault_code == ARM_FAULT_BUSY);
}

std::size_t count_events(const Plant& plant, std::uint8_t code)
{
    std::size_t count = 0U;
    for (const Event& event : plant.events) {
        if (event.code == code) {
            count = count + 1U;
        }
    }
    return count;
}

/* Round 8 ruling 13: at most one completed line a tick, the rest queued in order. */
TEST_CASE("arm: lines arriving in one tick are handled one per tick, in order, junk and valid alike", "[FW-063]")
{
    Plant plant;
    plant.home();
    mechsim_board_outputs out = plant.tick("x\ny\nz\n");
    REQUIRE(out.fault_code == ARM_FAULT_MALFORMED);
    REQUIRE(count_events(plant, ARM_EVENT_REFUSED) == 1U);
    REQUIRE(plant.tick().fault_code == ARM_FAULT_MALFORMED);
    REQUIRE(count_events(plant, ARM_EVENT_REFUSED) == 2U);
    REQUIRE(plant.tick().fault_code == ARM_FAULT_MALFORMED);
    REQUIRE(plant.tick().fault_code == ARM_FAULT_NONE);
    REQUIRE(count_events(plant, ARM_EVENT_REFUSED) == 3U);
    REQUIRE(plant.tx == "status 3 4\nstatus 3 4\nstatus 3 4\n");
    out = plant.tick("target 0.4 0.1\njoints 0 0\n");
    REQUIRE(out.fault_code == ARM_FAULT_NONE);
    REQUIRE(plant.tick().fault_code == ARM_FAULT_BUSY);
    REQUIRE(plant.run_until_state(ARM_STATE_MOVING, 5) > 0);
    REQUIRE(plant.run_until_state(ARM_STATE_READY, 40000) > 0);
    plant.tick();
    double joints[joint_count];
    elbow_up(0.4, 0.1, joints);
    REQUIRE(std::llabs(plant.fw(0) - steps_of(joints[0])) <= 1);
    out = plant.tick("reset\nhome\n");
    REQUIRE(out.fault_code == ARM_FAULT_NOTHING_TO_RESET);
    REQUIRE(out.state_code == ARM_STATE_READY);
    REQUIRE(plant.tick().state_code == ARM_STATE_HOMING);
    REQUIRE(plant.run_until_state(ARM_STATE_READY, 40000) > 0);
    /* A 100-byte line spans the 49 bytes taken a tick and is one malformed line; the `home` behind it follows. */
    const std::string long_line = std::string(100U, 'x') + "\nhome\n";
    plant.events.clear();
    plant.tick(long_line.substr(0U, 64U));
    plant.tick(long_line.substr(64U));
    std::int64_t homing_at = -1;
    for (int count = 0; (count < 5) && (homing_at < 0); ++count) {
        if (plant.tick().state_code == ARM_STATE_HOMING) {
            homing_at = count;
        }
    }
    REQUIRE(homing_at >= 0);
    REQUIRE(count_events(plant, ARM_EVENT_REFUSED) == 1U);
}

TEST_CASE("arm: the receive queue holds 256 bytes; a tick's bytes that do not fit latch rx_overflow, reported", "[FW-063]")
{
    std::string junk;
    for (int count = 0; count < 32; ++count) {
        junk = junk + "x\n";
    }
    Plant plant;
    plant.home();
    for (int count = 0; count < 4; ++count) {
        REQUIRE(plant.tick(junk).fault_code == ARM_FAULT_MALFORMED);
    }
    /* 4 x 64 bytes in, 4 lines of 2 out: 248 queued; 8 more fill it exactly. */
    REQUIRE(plant.tick("x\nx\nx\nx\n").fault_code == ARM_FAULT_MALFORMED);
    REQUIRE(plant.last.state_code == ARM_STATE_READY);
    mechsim_board_outputs out = plant.tick("abc");
    REQUIRE(out.state_code == ARM_STATE_FAULT);
    REQUIRE(out.fault_code == ARM_FAULT_RX_OVERFLOW);
    REQUIRE(plant.tx.find("status 5 15\n") != std::string::npos);
    const std::size_t refused = count_events(plant, ARM_EVENT_REFUSED);
    for (int count = 0; count < 5; ++count) {
        REQUIRE(plant.tick().fault_code == ARM_FAULT_RX_OVERFLOW);
    }
    REQUIRE(count_events(plant, ARM_EVENT_REFUSED) == refused);
    /* "abc" cut a line: its end comes before `home`. */
    plant.tick("\n");
    REQUIRE(count_events(plant, ARM_EVENT_REFUSED) == refused + 1U);
    plant.home();
    REQUIRE(plant.last.state_code == ARM_STATE_READY);

    Plant cut;
    cut.home();
    cut.rail_live = false;
    REQUIRE(cut.tick().fault_code == ARM_FAULT_ESTOP);
    for (int count = 0; count < 4; ++count) {
        cut.tick(junk);
    }
    cut.tx.clear();
    out = cut.tick(junk);
    REQUIRE(out.fault_code == ARM_FAULT_ESTOP);
    REQUIRE(cut.tx.find("status 5 15\n") != std::string::npos);
    cut.rail_live = true;
    REQUIRE(cut.tick("reset\n").state_code == ARM_STATE_NOT_HOMED);
}

/* FW-063: the overflow drops the bytes that cut a line, so what follows is that line's tail, never a line of its own. */
TEST_CASE("arm: after an rx_overflow the cut line's tail is discarded through its newline and reported", "[FW-063]")
{
    std::string junk;
    for (int count = 0; count < 32; ++count) {
        junk = junk + "x\n";
    }
    /* Homes, fills the queue to its 256 bytes and overflows it with `lost`; the reports are cleared after it. */
    const auto overflow = [&junk](Plant& plant, const std::string& lost) {
        plant.home();
        for (int count = 0; count < 4; ++count) {
            plant.tick(junk);
        }
        plant.tick("x\nx\nx\nx\n");
        REQUIRE(plant.last.state_code == ARM_STATE_READY);
        REQUIRE(plant.tick(lost).state_code == ARM_STATE_FAULT);
        REQUIRE(plant.last.fault_code == ARM_FAULT_RX_OVERFLOW);
        for (int count = 0; count < 5; ++count) {
            plant.tick();
        }
        plant.events.clear();
        plant.tx.clear();
    };
    const auto reported_malformed = [](const Plant& plant) {
        REQUIRE(count_events(plant, ARM_EVENT_COMMAND) == 1U);
        REQUIRE(plant.has_event(ARM_EVENT_COMMAND, ARM_COMMAND_UNKNOWN));
        REQUIRE(count_events(plant, ARM_EVENT_REFUSED) == 1U);
        REQUIRE(plant.has_event(ARM_EVENT_REFUSED, ARM_FAULT_MALFORMED));
        REQUIRE(plant.tx == "status 5 4\n");
    };

    SECTION("a tail that reads home, whole, split or behind more than a line's bytes, starts nothing")
    {
        const std::vector<std::vector<std::string>> tails = {{"home\n"}, {"ho", "me\n"}, {"home", "\n"}, {"\n"},
            {"home\r\n"}, {std::string(60U, 'x'), "home\n"}};
        for (const std::vector<std::string>& tail : tails) {
            Plant plant;
            overflow(plant, "target 0.4 0.");
            for (const std::string& part : tail) {
                REQUIRE(plant.tick(part).state_code == ARM_STATE_FAULT);
                REQUIRE(plant.last.fault_code == ARM_FAULT_RX_OVERFLOW);
            }
            for (int count = 0; count < 5; ++count) {
                REQUIRE(plant.tick().state_code == ARM_STATE_FAULT);
            }
            reported_malformed(plant);
            REQUIRE(plant.tick("home\n").state_code == ARM_STATE_HOMING);
            REQUIRE(plant.run_until_state(ARM_STATE_READY, 40000) > 0);
        }
    }
    SECTION("the tail and a whole line in one tick: the tail refused, the line obeyed on the next")
    {
        Plant plant;
        overflow(plant, "abc");
        REQUIRE(plant.tick("home\nhome\n").state_code == ARM_STATE_FAULT);
        reported_malformed(plant);
        REQUIRE(plant.tick().state_code == ARM_STATE_HOMING);
    }
    SECTION("bytes lost up to a line's end cut no line: the next line is obeyed")
    {
        for (const char* lost : {"abc\n", "\n\n\n", "home\nx\n"}) {
            Plant plant;
            overflow(plant, lost);
            REQUIRE(plant.tick("home\n").state_code == ARM_STATE_HOMING);
            REQUIRE(count_events(plant, ARM_EVENT_REFUSED) == 0U);
            REQUIRE(plant.run_until_state(ARM_STATE_READY, 40000) > 0);
        }
    }
    SECTION("a second overflow while the tail is discarded: the stream's last lost byte decides again")
    {
        for (const bool ends_line : {false, true}) {
            Plant plant;
            overflow(plant, "abc");
            const std::string block(64U, 'y');
            /* 49 bytes leave the queue a tick: 64 in, 49 out, until the next 64 do not fit. */
            std::string lost = block;
            if (ends_line) {
                lost.back() = '\n';
            }
            int overflows = 0;
            for (int count = 0; (count < 40) && (overflows == 0); ++count) {
                plant.tx.clear();
                plant.tick(lost);
                if (plant.tx.find("status 5 15\n") != std::string::npos) {
                    overflows = overflows + 1;
                } else {
                    REQUIRE(plant.last.state_code == ARM_STATE_FAULT);
                }
            }
            REQUIRE(overflows == 1);
            plant.events.clear();
            plant.tx.clear();
            if (ends_line) {
                REQUIRE(plant.tick("home\n").state_code == ARM_STATE_HOMING);
            } else {
                REQUIRE(plant.tick("home\n").state_code == ARM_STATE_FAULT);
                reported_malformed(plant);
                REQUIRE(plant.tick("home\n").state_code == ARM_STATE_HOMING);
            }
        }
    }
}

TEST_CASE("arm: the heartbeat toggles every period and holds low in FAULT", "[FW-068]")
{
    Plant plant;
    std::uint8_t previous = plant.tick().digital_out[ARM_CH_HEARTBEAT_OUT];
    REQUIRE(previous == MECHSIM_LEVEL_HIGH);
    int toggles = 0;
    for (std::uint32_t count = 1U; count < 10U * ARM_HEARTBEAT_PERIOD_TICKS + 1U; ++count) {
        std::uint8_t level = plant.tick().digital_out[ARM_CH_HEARTBEAT_OUT];
        if (level != previous) {
            toggles = toggles + 1;
            REQUIRE(count % ARM_HEARTBEAT_PERIOD_TICKS == 0U);
        }
        previous = level;
    }
    REQUIRE(toggles == 10);
    plant.switches_work = false;
    plant.tick("home\n");
    REQUIRE(plant.run_until_state(ARM_STATE_FAULT, 60000) > 0);
    for (int count = 0; count < 50; ++count) {
        REQUIRE(plant.tick().digital_out[ARM_CH_HEARTBEAT_OUT] == MECHSIM_LEVEL_LOW);
    }
}

// ===== E-stop =========================================================================================================

TEST_CASE("arm: the E-stop mid-move latches its fault with no steps and the brakes engaged; reset needs the rail", "[FW-068][FW-067]")
{
    Plant plant;
    plant.home();
    plant.tick("target 0.4 0.1\n");
    plant.run_until([](const mechsim_board_outputs& out) { return total_steps(out) > 0U; }, 2000);
    plant.run_until([](const mechsim_board_outputs&) { return false; }, 500);
    plant.rail_live = false;
    mechsim_board_outputs out = plant.tick();
    REQUIRE(out.state_code == ARM_STATE_FAULT);
    REQUIRE(out.fault_code == ARM_FAULT_ESTOP);
    REQUIRE(total_steps(out) == 0U);
    REQUIRE(out.digital_out[ARM_CH_SHOULDER_BRAKE_OUT] == MECHSIM_LEVEL_LOW);
    REQUIRE(out.digital_out[ARM_CH_ELBOW_BRAKE_OUT] == MECHSIM_LEVEL_LOW);
    REQUIRE(plant.has_event(ARM_EVENT_FAULT, ARM_FAULT_ESTOP));
    plant.tx.clear();
    REQUIRE(plant.tick("home\n").fault_code == ARM_FAULT_ESTOP);
    REQUIRE(plant.tick("target 0.3 0.3\n").fault_code == ARM_FAULT_ESTOP);
    REQUIRE(plant.tick("reset\n").fault_code == ARM_FAULT_ESTOP);
    plant.rail_live = true;
    out = plant.tick("reset\n");
    REQUIRE(out.state_code == ARM_STATE_NOT_HOMED);
    REQUIRE(plant.tick("target 0.4 0.1\n").fault_code == ARM_FAULT_NOT_HOMED);
    plant.home();
    REQUIRE(plant.last.state_code == ARM_STATE_READY);
}

TEST_CASE("arm: a cut rail before homing changes nothing; homing with it cut faults", "[FW-068]")
{
    Plant plant;
    plant.rail_live = false;
    REQUIRE(plant.tick().state_code == ARM_STATE_NOT_HOMED);
    plant.tick("home\n");
    REQUIRE(plant.tick().fault_code == ARM_FAULT_ESTOP);
}

// ===== Encoder mismatch and stall =====================================================================================

TEST_CASE("arm: a stalled shoulder mid-move latches encoder_mismatch after a stop at the deceleration, brakes engaged", "[FW-069]")
{
    Plant plant;
    plant.home();
    plant.tick("target 0.4 0.1\n");
    plant.run_until([](const mechsim_board_outputs&) { return false; }, 2000);
    plant.stalled[0] = true;
    std::int64_t tripped = plant.run_until_state(ARM_STATE_FAULT, 3000);
    REQUIRE(tripped > 0);
    REQUIRE(plant.last.fault_code == ARM_FAULT_ENCODER_MISMATCH);
    REQUIRE(plant.last.digital_out[ARM_CH_SHOULDER_BRAKE_OUT] == MECHSIM_LEVEL_LOW);
    REQUIRE(plant.tick("target 0.3 0.3\n").fault_code == ARM_FAULT_ENCODER_MISMATCH);
    REQUIRE(plant.tick("reset\n").fault_code == ARM_FAULT_ENCODER_MISMATCH);
    /* 0.02 rad is 7.64 counts; the stall opens it at the cruise's 4.07 steps (0.153 counts) per tick, so the trip comes
     * after about 50 ticks of stall, and the stop from cruise at 1 rad/s^2 takes 0.4 s more. */
    REQUIRE(tripped >= 40);
    REQUIRE(tripped <= 40 + 60 + 400 + 10);
    plant.stalled[0] = false;
    plant.home();
    REQUIRE(plant.last.state_code == ARM_STATE_READY);
}

TEST_CASE("arm: in READY a joint dragged past the threshold latches encoder_mismatch at once; within it nothing", "[FW-069]")
{
    Plant plant;
    plant.home();
    plant.extra_counts[1] = 7;
    REQUIRE(plant.tick().state_code == ARM_STATE_READY);
    plant.extra_counts[1] = 1;
    mechsim_board_outputs out = plant.tick();
    REQUIRE(out.state_code == ARM_STATE_FAULT);
    REQUIRE(out.fault_code == ARM_FAULT_ENCODER_MISMATCH);
}
