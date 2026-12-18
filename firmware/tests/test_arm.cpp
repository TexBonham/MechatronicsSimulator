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
    joints[1] = -std::acos(d);
    joints[0] = std::atan2(y, x) - std::atan2(l2 * std::sin(joints[1]), l1 + l2 * std::cos(joints[1]));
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
    bool switches_work = true;
    bool rail_live = true;
    std::int64_t ticks = 0;
    std::string tx;
    std::vector<Event> events;
    mechsim_board_outputs last{};

private:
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
            if (switches_work && (position[joint] <= steps_of(home_rad[joint]))) {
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
    for (std::int64_t count = 1; count <= 40000; ++count) {
        mechsim_board_outputs out = plant.tick();
        for (std::uint32_t joint = 0U; joint < joint_count; ++joint) {
            per_tick[joint].push_back(out.step_count[step_channel[joint]]);
        }
        if (out.state_code == ARM_STATE_READY) {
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
    plant.home();
    REQUIRE(plant.last.state_code == ARM_STATE_READY);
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
    REQUIRE(plant.tick("joints 0 0\n").fault_code == ARM_FAULT_BUSY);
    REQUIRE(plant.last.state_code == ARM_STATE_MOVING);
    REQUIRE(plant.tick("target 0.3 0.3\n").fault_code == ARM_FAULT_BUSY);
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
