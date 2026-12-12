#include "test_gantry_plant.cpp"

#include <cmath>
#include <numbers>

using gantry_test::Event;
using gantry_test::Plant;

// ===== Anti-sway policy (FW-033) =====================================================================================

namespace {

constexpr double tick_s = 1.0 / MECHSIM_APP_TICK_HZ;
constexpr std::int64_t quarter_steps = GANTRY_STEPS_PER_M_X / 4;  // 0.25 m on X and Y
// The origin homing set, in the plant's steps (as G3's tests take it), and the 0.25 m target there.
std::int64_t origin[2] = {0, 0};
std::int64_t target_steps = 0;
constexpr std::int64_t cruise_steps =
    std::int64_t{GANTRY_MAX_SPEED_UM_S} * GANTRY_STEPS_PER_M_X / 1000000 / MECHSIM_APP_TICK_HZ;
constexpr std::int64_t slow_steps =
    std::int64_t{GANTRY_SLOW_SPEED_UM_S} * GANTRY_STEPS_PER_M_X / 1000000 / MECHSIM_APP_TICK_HZ;
constexpr std::int64_t slow_zone_steps = std::int64_t{GANTRY_SLOW_ZONE_UM} * GANTRY_STEPS_PER_M_X / 1000000;

void set_word(Plant& plant, std::uint32_t address, std::int32_t value)
{
    const auto word = static_cast<std::uint16_t>(value & 0xFFFF);
    plant.imu_registers[address] = static_cast<std::uint8_t>(word & 0xFFU);
    plant.imu_registers[address + 1U] = static_cast<std::uint8_t>(word >> 8U);
}

// Gyroscope x (0x22) and y (0x24) words, and one standard gravity on the accelerometer's z (0x2C), so every burst is a
// sample of a configured part.
void set_gyro(Plant& plant, std::int32_t x_lsb, std::int32_t y_lsb)
{
    set_word(plant, 0x22U, x_lsb);
    set_word(plant, 0x24U, y_lsb);
    set_word(plant, 0x2CU, 8197);
}

std::int64_t signed_steps(const mechsim_board_outputs& out, std::uint32_t axis)
{
    const auto steps = static_cast<std::int64_t>(out.step_count[gantry_test::step_channel[axis]]);
    if (out.digital_out[gantry_test::dir_channel[axis]] == GANTRY_DIR_NEGATIVE_LEVEL) {
        return -steps;
    }
    return steps;
}

// Homed, then at rest at (0.25 m, 0.25 m) with the IMU reading no swing.
Plant ready_at_quarter()
{
    Plant plant(800, 800, 0);
    plant.home();
    origin[0] = plant.position[0];
    origin[1] = plant.position[1];
    REQUIRE(origin[0] == origin[1]);
    target_steps = origin[0] + quarter_steps;
    plant.tick("target 0.25 0.25\n");
    REQUIRE(plant.run_until([](const mechsim_board_outputs& out) { return out.state_code == GANTRY_STATE_READY; },
                200000)
        > 0);
    plant.tick();
    REQUIRE(plant.position[0] == target_steps);
    REQUIRE(plant.position[1] == target_steps);
    plant.take_lines();
    plant.take_events();
    return plant;
}

// FW-033's law in double precision, the policy's offset on one axis at rest (no profile): the rate beyond the deadband
// times c, saturated at the axis limit, plus the position loop, the sum at the limit. The limit is the firmware's
// Q16 one (the profile's own, GANTRY_MAX_ACCEL_UM_S2 rounded down to 1 / 65536 step per tick squared).
struct LawModel {
    double offset = 0.0;
    double speed = 0.0;

    void step(std::int32_t gyro_lsb, std::int32_t sign)
    {
        const double limit = std::floor(GANTRY_MAX_ACCEL_UM_S2 * 1e-6 * GANTRY_STEPS_PER_M_X * tick_s * tick_s * 65536.0)
            / 65536.0;
        const double rate = sign * gyro_lsb * 152.7163;
        double accel_um = 0.0;
        if (std::fabs(rate) > GANTRY_SWAY_DEADBAND_URAD_S) {
            accel_um = (std::fabs(rate) - GANTRY_SWAY_DEADBAND_URAD_S) * GANTRY_SWAY_RATE_GAIN_MILLI / 1000.0;
            accel_um = std::copysign(std::fmin(accel_um, GANTRY_MAX_ACCEL_UM_S2), rate);
        }
        double accel = std::clamp(accel_um * 1e-6 * GANTRY_STEPS_PER_M_X * tick_s * tick_s, -limit, limit);
        const double rate_p = GANTRY_SWAY_POSITION_RATE_MILLI / 1000.0 * tick_s;
        accel = accel - (rate_p * rate_p * offset) - (2.0 * rate_p * speed);
        speed = speed + std::clamp(accel, -limit, limit);
        offset = offset + speed;
    }
};

void require_follows_law(std::int32_t gyro_lsb, std::int64_t ticks)
{
    Plant plant = ready_at_quarter();
    set_gyro(plant, 0, gyro_lsb);
    LawModel model;
    for (std::int64_t tick = 0; tick < ticks; ++tick) {
        const mechsim_board_outputs out = plant.tick();
        // The read issued before the change answers with the old image, so the law sees the rate a tick later (the
        // pipelined read, FW-060).
        if (tick == 0) {
            model.step(0, GANTRY_SWAY_GYRO_SIGN_X);
        } else {
            model.step(gyro_lsb, GANTRY_SWAY_GYRO_SIGN_X);
        }
        REQUIRE(std::llabs(plant.position[0] - target_steps - std::llround(model.offset)) <= 1);
        REQUIRE(plant.position[1] == target_steps);
        REQUIRE(out.state_code == GANTRY_STATE_READY);
    }
}

}  // namespace

TEST_CASE("Anti-sway: each swing plane drives its own axis with the swing (gyroscope y for X and x for Y)", "[FW-033]")
{
    struct Case {
        std::int32_t gyro_x;
        std::int32_t gyro_y;
        std::uint32_t axis;
        std::int64_t sign;
    };
    const Case cases[] = {{0, -200, 0U, GANTRY_SWAY_GYRO_SIGN_X * -1}, {0, 200, 0U, GANTRY_SWAY_GYRO_SIGN_X},
        {200, 0, 1U, GANTRY_SWAY_GYRO_SIGN_Y}, {-200, 0, 1U, -GANTRY_SWAY_GYRO_SIGN_Y}};
    STATIC_REQUIRE(GANTRY_SWAY_GYRO_SIGN_X == -1);
    STATIC_REQUIRE(GANTRY_SWAY_GYRO_SIGN_Y == 1);
    STATIC_REQUIRE(GANTRY_SWAY_GYRO_AXIS_X == 1U);
    STATIC_REQUIRE(GANTRY_SWAY_GYRO_AXIS_Y == 0U);
    for (const Case& item : cases) {
        Plant plant = ready_at_quarter();
        set_gyro(plant, item.gyro_x, item.gyro_y);
        for (int tick = 0; tick < 300; ++tick) {
            plant.tick();
        }
        const std::uint32_t other = 1U - item.axis;
        REQUIRE((plant.position[item.axis] - target_steps) * item.sign > 10);
        REQUIRE(plant.position[other] == target_steps);
    }
}

TEST_CASE("Anti-sway: the acceleration is c times the rate beyond the deadband plus the position loop", "[FW-033]")
{
    // 60 LSB is 9163 urad/s, 0.012 m/s^2 beyond the deadband: the linear law.
    require_follows_law(-60, 3000);
    require_follows_law(60, 3000);
}

TEST_CASE("Anti-sway: a rate past a_max / c saturates at the axis's acceleration limit", "[FW-033][FW-022]")
{
    require_follows_law(-2000, 3000);
    require_follows_law(2000, 3000);
}

TEST_CASE("Anti-sway: rates within the deadband move nothing and one LSB past it does", "[FW-033]")
{
    // 18 LSB = 2749 urad/s is inside the 2870 urad/s deadband, 19 LSB = 2902 urad/s outside it.
    STATIC_REQUIRE(GANTRY_SWAY_DEADBAND_URAD_S == 2870);
    for (const std::int32_t lsb : {18, -18, 0}) {
        Plant plant = ready_at_quarter();
        set_gyro(plant, lsb, lsb);
        for (int tick = 0; tick < 5000; ++tick) {
            const mechsim_board_outputs out = plant.tick();
            REQUIRE(out.step_count[MECHSIM_CH_X_DRIVER_STEP] == 0U);
            REQUIRE(out.step_count[MECHSIM_CH_Y_DRIVER_STEP] == 0U);
        }
    }
    Plant plant = ready_at_quarter();
    set_gyro(plant, 0, -19);
    for (int tick = 0; tick < 5000; ++tick) {
        plant.tick();
    }
    REQUIRE(plant.position[0] > target_steps);
    REQUIRE(plant.position[0] - target_steps <= 6);
}

TEST_CASE("Anti-sway: the policy never breaks the acceleration or speed limits or the travel ends",
    "[FW-033][FW-022][FW-023]")
{
    for (const std::int32_t lsb : {-2000, 2000}) {
        for (const char* command : {"target 0.5 0.25\n", "target 0 0.25\n", "target 0.48 0.25\n"}) {
            Plant plant = ready_at_quarter();
            set_gyro(plant, 0, lsb);
            mechsim_board_outputs out = plant.tick(command);
            std::int64_t previous = signed_steps(out, 0U);
            for (int tick = 0; tick < 20000; ++tick) {
                out = plant.tick();
                const std::int64_t steps = signed_steps(out, 0U);
                REQUIRE(std::llabs(steps) <= cruise_steps);
                REQUIRE(std::llabs(steps - previous) <= 2);
                if ((plant.position[0] - origin[0] < slow_zone_steps)
                    || (plant.position[0] - origin[0] > gantry_test::workspace_x_steps - slow_zone_steps)) {
                    REQUIRE(std::llabs(steps) <= slow_steps + 1);
                }
                REQUIRE(plant.position[0] >= origin[0]);
                REQUIRE(plant.position[0] <= origin[0] + gantry_test::workspace_x_steps);
                REQUIRE(out.state_code != GANTRY_STATE_FAULT);
                previous = steps;
            }
        }
    }
}

// The hand-over band, GANTRY_SWAY_HOLD_UM at the X scale, in steps.
constexpr std::int64_t hold_steps = std::int64_t{GANTRY_SWAY_HOLD_UM} * GANTRY_STEPS_PER_M_X / 1000000;

TEST_CASE("Anti-sway: once the swing is quiet for a period the position loop brings the cart within the hold band and "
          "holds it at rest",
    "[FW-033][FW-015]")
{
    Plant plant = ready_at_quarter();
    set_gyro(plant, 200, -200);
    for (int tick = 0; tick < 600; ++tick) {
        plant.tick();
    }
    REQUIRE(plant.position[0] - target_steps > 10);
    REQUIRE(plant.position[1] - target_steps > 10);
    set_gyro(plant, 0, 0);
    std::int64_t last_step = 0;
    for (int tick = 0; tick < 20000; ++tick) {
        const mechsim_board_outputs out = plant.tick();
        if ((out.step_count[MECHSIM_CH_X_DRIVER_STEP] != 0U) || (out.step_count[MECHSIM_CH_Y_DRIVER_STEP] != 0U)) {
            last_step = tick;
        }
    }
    // Quiet for one period, then inside the band within a few seconds on the 1 rad/s loop, then no step.
    REQUIRE(last_step < 8000);
    REQUIRE(std::llabs(plant.position[0] - target_steps) <= hold_steps);
    REQUIRE(std::llabs(plant.position[1] - target_steps) <= hold_steps);
    REQUIRE(plant.position[0] != target_steps);
    plant.tick("target 0.3 0.3\n");
    REQUIRE(plant.run_until([](const mechsim_board_outputs& out) { return out.state_code == GANTRY_STATE_READY; },
                200000)
        > 0);
    REQUIRE(std::llabs(plant.position[0] - (origin[0] + (GANTRY_STEPS_PER_M_X * 3 / 10))) <= hold_steps);
}

TEST_CASE("Anti-sway: a faulted IMU stops the damping and logs its fault and the cart still ends at its target",
    "[FW-033][FW-060]")
{
    Plant plant = ready_at_quarter();
    set_gyro(plant, 0, -200);
    for (int tick = 0; tick < 300; ++tick) {
        plant.tick();
    }
    REQUIRE(plant.position[0] - target_steps > 10);
    plant.imu_status = MECHSIM_BUS_NACK;
    for (int tick = 0; tick < 20000; ++tick) {
        plant.tick();
    }
    const std::vector<Event> events = plant.take_events();
    REQUIRE(gantry_test::has_event(events, GANTRY_EVENT_IMU_FAULT, MECHSIM_BUS_NACK));
    REQUIRE(std::llabs(plant.position[0] - target_steps) <= hold_steps);
    plant.tick("target 0.3 0.25\n");
    REQUIRE(plant.run_until([](const mechsim_board_outputs& out) { return out.state_code == GANTRY_STATE_READY; },
                200000)
        > 0);
    // The offset held at the fault is returned through one quiet period, then the axis rests.
    for (int tick = 0; tick < 3000; ++tick) {
        plant.tick();
    }
    REQUIRE(std::llabs(plant.position[0] - (origin[0] + (GANTRY_STEPS_PER_M_X * 3 / 10))) <= hold_steps);
    for (int tick = 0; tick < 2000; ++tick) {
        REQUIRE(plant.tick().step_count[MECHSIM_CH_X_DRIVER_STEP] == 0U);
    }
}

TEST_CASE("Anti-sway: off while not homed and homing and in FAULT", "[FW-033][FW-013][FW-024]")
{
    Plant plant(4000, 4000, 0);
    set_gyro(plant, 2000, -2000);
    for (int tick = 0; tick < 2000; ++tick) {
        const mechsim_board_outputs out = plant.tick();
        REQUIRE(out.state_code == GANTRY_STATE_NOT_HOMED);
        REQUIRE(out.step_count[MECHSIM_CH_X_DRIVER_STEP] == 0U);
        REQUIRE(out.step_count[MECHSIM_CH_Y_DRIVER_STEP] == 0U);
    }
    mechsim_board_outputs out = plant.tick("home\n");
    while (out.state_code == GANTRY_STATE_HOMING) {
        REQUIRE(signed_steps(out, 0U) <= 0);
        REQUIRE(signed_steps(out, 1U) <= 0);
        out = plant.tick();
    }
    REQUIRE(out.state_code == GANTRY_STATE_READY);
    const std::int64_t origin_x = plant.position[0];
    for (int tick = 0; tick < 200; ++tick) {
        plant.tick();
    }
    REQUIRE(plant.position[0] > origin_x);
    plant.rail_live = false;
    out = plant.tick();
    REQUIRE(out.state_code == GANTRY_STATE_FAULT);
    for (int tick = 0; tick < 2000; ++tick) {
        out = plant.tick();
        REQUIRE(out.step_count[MECHSIM_CH_X_DRIVER_STEP] == 0U);
        REQUIRE(out.step_count[MECHSIM_CH_Y_DRIVER_STEP] == 0U);
    }
}


TEST_CASE("Anti-sway: a swing leaves the move's own profile untouched until the axis arrives", "[FW-033][FW-022]")
{
    // One firmware image: the quiet run first, then the same move with the swing present throughout.
    std::vector<std::int64_t> runs[2];
    std::int64_t arrived[2] = {0, 0};
    const std::int32_t gyro_y[2] = {0, -2000};
    for (std::uint32_t run = 0U; run < 2U; ++run) {
        Plant plant = ready_at_quarter();
        set_gyro(plant, 0, gyro_y[run]);
        mechsim_board_outputs out = plant.tick("target 0.4 0.25\n");
        while (out.state_code == GANTRY_STATE_MOVING) {
            runs[run].push_back(signed_steps(out, 0U));
            out = plant.tick();
        }
        REQUIRE(out.state_code == GANTRY_STATE_READY);
        arrived[run] = plant.position[0];
        for (int tick = 0; tick < 100; ++tick) {
            plant.tick();
        }
        if (run == 1U) {
            REQUIRE(plant.position[0] > arrived[run]);
        }
    }
    REQUIRE(runs[0] == runs[1]);
    REQUIRE(arrived[0] == arrived[1]);
}
