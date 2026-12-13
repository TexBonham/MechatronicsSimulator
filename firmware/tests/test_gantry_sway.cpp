#include "test_gantry_plant.cpp"

#include <algorithm>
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
// The hand-over band, GANTRY_SWAY_HOLD_UM at the X scale, in steps.
constexpr std::int64_t hold_steps = std::int64_t{GANTRY_SWAY_HOLD_UM} * GANTRY_STEPS_PER_M_X / 1000000;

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

// FW-033's law in double precision, the policy's offset on one axis at rest (no profile): the rate through the two
// low-pass stages (GANTRY_SWAY_FILTER_MS each, as y += (x - y) / N per tick), beyond the deadband, times c, saturated
// at the axis limit, plus the position loop, the sum at the limit. The limit is the firmware's Q16 one (the profile's
// own, GANTRY_MAX_ACCEL_UM_S2 rounded down to 1 / 65536 step per tick squared). No zero-rate offset is learned within
// one swing period (GANTRY_SWAY_QUIET_MS), so the static-rate tests run for less than one.
constexpr int law_ticks = (GANTRY_SWAY_QUIET_MS * MECHSIM_APP_TICK_HZ / 1000) - 20;
struct LawModel {
    double offset = 0.0;
    double speed = 0.0;
    double stage[2] = {0.0, 0.0};
    double notch[2] = {0.0, 0.0};  // the state-variable notch's low and band (brief M4-K4c)

    void step(std::int32_t gyro_lsb, std::int32_t sign)
    {
        const double f = 2.0 * std::numbers::pi * GANTRY_SWAY_NOTCH_MHZ / 1000.0 / MECHSIM_APP_TICK_HZ;
        const double q = 2.0 * GANTRY_SWAY_NOTCH_ZETA_MILLI / 1000.0;
        const double in = sign * gyro_lsb * 152.7163;
        notch[0] = notch[0] + (f * notch[1]);
        notch[1] = notch[1] + (f * (in - notch[0] - (q * notch[1])));
        const double limit = std::floor(GANTRY_MAX_ACCEL_UM_S2 * 1e-6 * GANTRY_STEPS_PER_M_X * tick_s * tick_s * 65536.0)
            / 65536.0;
        const double ticks = GANTRY_SWAY_FILTER_MS * MECHSIM_APP_TICK_HZ / 1000;
        stage[0] = stage[0] + ((in - (q * notch[1])) - stage[0]) / ticks;
        stage[1] = stage[1] + (stage[0] - stage[1]) / ticks;
        const double rate = stage[1];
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
    require_follows_law(-60, law_ticks);
    require_follows_law(60, law_ticks);
}

TEST_CASE("Anti-sway: a rate past a_max / c saturates at the axis's acceleration limit", "[FW-033][FW-022]")
{
    require_follows_law(-2000, law_ticks);
    require_follows_law(2000, law_ticks);
}

TEST_CASE("Anti-sway: rates within the deadband move nothing and one LSB past it does", "[FW-033]")
{
    // 18 LSB = 2749 urad/s is inside the 2870 urad/s deadband, 19 LSB = 2902 urad/s outside it.
    STATIC_REQUIRE(GANTRY_SWAY_DEADBAND_URAD_S == 2870);
    for (const std::int32_t lsb : {18, -18, 0}) {
        Plant plant = ready_at_quarter();
        set_gyro(plant, lsb, lsb);
        for (int tick = 0; tick < law_ticks; ++tick) {
            const mechsim_board_outputs out = plant.tick();
            REQUIRE(out.step_count[MECHSIM_CH_X_DRIVER_STEP] == 0U);
            REQUIRE(out.step_count[MECHSIM_CH_Y_DRIVER_STEP] == 0U);
        }
    }
    Plant plant = ready_at_quarter();
    set_gyro(plant, 0, -19);
    for (int tick = 0; tick < law_ticks; ++tick) {
        plant.tick();
    }
    REQUIRE(plant.position[0] > target_steps);
    REQUIRE(plant.position[0] - target_steps <= 6);
}

// FW-022 on a run's positions: over any 2 W ticks the second difference p(t + W) - 2 p(t) + p(t - W) of a motion within
// the acceleration limit a (steps per tick squared) is at most a W^2; each stepped position is within one step of the
// exact sum (the offset rounds to the nearest step, the profile's steps trail its progress by under one), so 4 steps
// more. At W = 100 ticks that is 40 + 4 steps: a motion at 1.1 a fails it.
void require_within_acceleration(const std::vector<std::int64_t>& positions)
{
    constexpr std::int64_t window = 100;
    const double limit = GANTRY_MAX_ACCEL_UM_S2 * 1e-6 * GANTRY_STEPS_PER_M_X * tick_s * tick_s;
    const auto bound = static_cast<std::int64_t>(std::floor(limit * window * window)) + 4;
    for (std::size_t tick = window; tick + window < positions.size(); ++tick) {
        const std::int64_t second = positions[tick + window] - (2 * positions[tick]) + positions[tick - window];
        INFO("tick " << tick << " second difference " << second << " bound " << bound);
        REQUIRE(std::llabs(second) <= bound);
    }
}

TEST_CASE("Anti-sway: the acceleration check fails a motion past the limit", "[FW-022]")
{
    const double limit = GANTRY_MAX_ACCEL_UM_S2 * 1e-6 * GANTRY_STEPS_PER_M_X * tick_s * tick_s;
    std::vector<std::int64_t> positions;
    for (int tick = 0; tick < 400; ++tick) {
        positions.push_back(std::llround(0.5 * 1.1 * limit * tick * tick));
    }
    const std::int64_t second = positions[300] - (2 * positions[200]) + positions[100];
    REQUIRE(second > static_cast<std::int64_t>(std::floor(limit * 100 * 100)) + 4);
}

TEST_CASE("Anti-sway: the policy never breaks the acceleration or speed limits or the travel ends",
    "[FW-033][FW-022][FW-023]")
{
    for (const std::int32_t lsb : {-2000, 2000}) {
        for (const char* command : {"target 0.5 0.25\n", "target 0 0.25\n", "target 0.48 0.25\n"}) {
            Plant plant = ready_at_quarter();
            set_gyro(plant, 0, lsb);
            mechsim_board_outputs out = plant.tick(command);
            std::vector<std::int64_t> positions{plant.position[0]};
            for (int tick = 0; tick < 20000; ++tick) {
                out = plant.tick();
                positions.push_back(plant.position[0]);
                const std::int64_t steps = signed_steps(out, 0U);
                REQUIRE(std::llabs(steps) <= cruise_steps);
                if ((plant.position[0] - origin[0] < slow_zone_steps)
                    || (plant.position[0] - origin[0] > gantry_test::workspace_x_steps - slow_zone_steps)) {
                    REQUIRE(std::llabs(steps) <= slow_steps + 1);
                }
                REQUIRE(plant.position[0] >= origin[0]);
                REQUIRE(plant.position[0] <= origin[0] + gantry_test::workspace_x_steps);
                REQUIRE(out.state_code != GANTRY_STATE_FAULT);
            }
            require_within_acceleration(positions);
        }
    }
}

TEST_CASE("Anti-sway: a move to either travel end started with an offset never passes the end and rests inside it",
    "[FW-033][FW-016][FW-022]")
{
    constexpr std::int64_t steps_per_mm = GANTRY_STEPS_PER_M_X / 1000;
    struct End {
        const char* command;
        std::int32_t push_lsb;
        std::int64_t sign;
    };
    const End ends[] = {{"target 0.5 0.25\n", -2000, 1}, {"target 0 0.25\n", 2000, -1}};
    for (const End& end : ends) {
        for (const std::int64_t offset_mm : {0, 3, 8, 13}) {
            Plant plant = ready_at_quarter();
            if (offset_mm > 0) {
                set_gyro(plant, 0, end.push_lsb);
                int pushed = 0;
                while (((plant.position[0] - target_steps) * end.sign < offset_mm * steps_per_mm) && (pushed < 3000)) {
                    plant.tick();
                    ++pushed;
                }
                set_gyro(plant, 0, 0);
            }
            const std::int64_t offset = (plant.position[0] - target_steps) * end.sign;
            INFO("offset " << offset_mm << " mm toward " << end.sign << ": " << offset << " steps at the move's start");
            REQUIRE(offset >= offset_mm * steps_per_mm);
            REQUIRE(offset <= (offset_mm * steps_per_mm) + steps_per_mm);
            plant.tick(end.command);
            std::vector<std::int64_t> positions{plant.position[0]};
            for (int tick = 0; tick < 40000; ++tick) {
                plant.tick();
                positions.push_back(plant.position[0]);
                REQUIRE(plant.position[0] >= origin[0]);
                REQUIRE(plant.position[0] <= origin[0] + gantry_test::workspace_x_steps);
            }
            require_within_acceleration(positions);
            const std::int64_t rest = plant.position[0] - origin[0];
            REQUIRE(rest >= 0);
            REQUIRE(rest <= gantry_test::workspace_x_steps);
            if (end.sign > 0) {
                REQUIRE(gantry_test::workspace_x_steps - rest <= hold_steps);
            } else {
                REQUIRE(rest <= hold_steps);
            }
        }
    }
}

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

namespace {

// A small-angle cart pendulum per swing plane, L = 0.37 m (fw.md, anti-sway policy): theta'' = -omega_0^2 theta - a / L,
// a the cart's acceleration taken from its stepped position (each tick's change of speed an impulse on the swing rate).
// Its rates reach the hook's gyroscope as a swing physically turns the hook (SCO-030), independent of the firmware's
// GANTRY_SWAY_GYRO_* constants: toward +x about -y (gyroscope y = -theta_x'), toward +y about +x (gyroscope x =
// theta_y'), plus each axis's zero-rate offset, rounded to the part's 152.7163 urad/s LSB.
struct Pendulum {
    static constexpr double length = 0.37;
    static constexpr double lsb = 152.7163e-6;
    double theta[2] = {0.0, 0.0};
    double rate[2] = {0.0, 0.0};
    double speed[2] = {0.0, 0.0};
    double position[2] = {0.0, 0.0};
    double offset_x = 0.0;  // rad/s on gyroscope x
    double offset_y = 0.0;  // and on y
    // Rates the gyroscope sees and the swing does not (brief M4-K4c), on both axes: the payload's pitch (amplitude,
    // rad/s, at 2.954 Hz, G12's measured frequency) and the hook's 32.5 Hz mode.
    double pitch_amp = 0.0;
    double mode_amp = 0.0;
    std::int64_t ticks = 0;

    explicit Pendulum(const Plant& plant)
    {
        for (std::uint32_t axis = 0U; axis < 2U; ++axis) {
            position[axis] = static_cast<double>(plant.position[axis]) / GANTRY_STEPS_PER_M_X;
        }
    }

    void sense(Plant& plant) const
    {
        const double t = static_cast<double>(ticks) * tick_s;
        const double unseen = (pitch_amp * std::sin(2.0 * std::numbers::pi * 2.954 * t))
            + (mode_amp * std::sin(2.0 * std::numbers::pi * 32.5 * t));
        set_gyro(plant, static_cast<std::int32_t>(std::lround((rate[1] + offset_x + unseen) / lsb)),
            static_cast<std::int32_t>(std::lround((-rate[0] + offset_y + unseen) / lsb)));
    }

    void advance(const Plant& plant)
    {
        const double omega_sq = 9.81 / length;
        ticks = ticks + 1;
        for (std::uint32_t axis = 0U; axis < 2U; ++axis) {
            const double now = static_cast<double>(plant.position[axis]) / GANTRY_STEPS_PER_M_X;
            const double new_speed = (now - position[axis]) / tick_s;
            rate[axis] = rate[axis] - ((new_speed - speed[axis]) / length);
            rate[axis] = rate[axis] - (omega_sq * theta[axis] * tick_s);
            theta[axis] = theta[axis] + (rate[axis] * tick_s);
            speed[axis] = new_speed;
            position[axis] = now;
        }
    }
};

struct LoopRun {
    double peak_after[2] = {0.0, 0.0};
    std::int64_t last_step_tick = -1;
};

// Ticks the plant against the pendulum, recording each plane's peak swing from tick `from` on and the last tick with
// a step on X or Y.
LoopRun run_loop(Plant& plant, Pendulum& pendulum, std::int64_t ticks, std::int64_t from)
{
    LoopRun run;
    for (std::int64_t tick = 0; tick < ticks; ++tick) {
        pendulum.sense(plant);
        const mechsim_board_outputs out = plant.tick();
        pendulum.advance(plant);
        if ((out.step_count[MECHSIM_CH_X_DRIVER_STEP] != 0U) || (out.step_count[MECHSIM_CH_Y_DRIVER_STEP] != 0U)) {
            run.last_step_tick = tick;
        }
        if (tick >= from) {
            for (std::uint32_t axis = 0U; axis < 2U; ++axis) {
                run.peak_after[axis] = std::max(run.peak_after[axis], std::fabs(pendulum.theta[axis]));
            }
        }
        REQUIRE(out.state_code == GANTRY_STATE_READY);
    }
    return run;
}

// FW-033's prediction: from theta_0 the saturated law takes (theta_0 - band) / (4 a_max cos(phi) / g) periods into the
// band, phi = 0.631 rad (the notch, the filter's two stages and the sensing; brief M4-K4c), a pass within that plus one
// period.
std::int64_t band_ticks(double theta_0)
{
    const double period = 2.0 * std::numbers::pi * std::sqrt(Pendulum::length / 9.81);
    const double decrement = 4.0 * GANTRY_MAX_ACCEL_UM_S2 * 1e-6 * std::cos(0.631) / 9.81;
    return std::llround(((((theta_0 - 0.01) / decrement) + 1.0) * period) / tick_s);
}

constexpr double quiet_swing = 2.0 * GANTRY_SWAY_DEADBAND_URAD_S * 1e-6 / 5.149;

}  // namespace

TEST_CASE("Anti-sway: closed on a pendulum, the policy damps a swing in each plane into the band within its prediction "
          "and rests the cart at its target",
    "[FW-033][FW-015]")
{
    Plant plant = ready_at_quarter();
    Pendulum pendulum(plant);
    pendulum.theta[0] = 0.03;
    pendulum.theta[1] = -0.02;
    const std::int64_t settle = band_ticks(0.03);
    const LoopRun run = run_loop(plant, pendulum, 30000, settle);
    INFO("peaks after " << settle << " ticks: x " << run.peak_after[0] << " y " << run.peak_after[1]
                        << " rad; last step at tick " << run.last_step_tick);
    REQUIRE(run.peak_after[0] < 0.01);
    REQUIRE(run.peak_after[1] < 0.01);
    REQUIRE(std::fabs(pendulum.theta[0]) < quiet_swing);
    REQUIRE(std::fabs(pendulum.theta[1]) < quiet_swing);
    REQUIRE(run.last_step_tick < 25000);
    REQUIRE(std::llabs(plant.position[0] - target_steps) <= hold_steps);
    REQUIRE(std::llabs(plant.position[1] - target_steps) <= hold_steps);
}

TEST_CASE("Anti-sway: a 1 dps zero-rate offset on both gyroscope axes is learned and the cart rests at its target in "
          "the hold",
    "[FW-033][FW-015]")
{
    // Unlearned, 1 dps = 17453 urad/s past the 2870 urad/s deadband balances the 1 rad/s position loop at c (b - d) /
    // omega_p^2 = 27.8 mm off target, and the hold never engages.
    Plant plant = ready_at_quarter();
    Pendulum pendulum(plant);
    pendulum.offset_x = std::numbers::pi / 180.0;
    pendulum.offset_y = std::numbers::pi / 180.0;
    std::int64_t farthest = 0;
    std::int64_t last_step = -1;
    for (std::int64_t tick = 0; tick < 60000; ++tick) {
        pendulum.sense(plant);
        const mechsim_board_outputs out = plant.tick();
        pendulum.advance(plant);
        farthest = std::max<std::int64_t>(farthest, std::llabs(plant.position[0] - target_steps));
        if ((out.step_count[MECHSIM_CH_X_DRIVER_STEP] != 0U) || (out.step_count[MECHSIM_CH_Y_DRIVER_STEP] != 0U)) {
            last_step = tick;
        }
    }
    INFO("farthest " << farthest << " steps, last step at tick " << last_step << ", rest x "
                     << (plant.position[0] - target_steps) << " y " << (plant.position[1] - target_steps));
    REQUIRE(farthest > 10 * GANTRY_STEPS_PER_M_X / 1000);
    REQUIRE(std::llabs(plant.position[0] - target_steps) <= hold_steps);
    REQUIRE(std::llabs(plant.position[1] - target_steps) <= hold_steps);
    REQUIRE(last_step < 50000);
    REQUIRE(std::fabs(pendulum.theta[0]) < quiet_swing);
    REQUIRE(std::fabs(pendulum.theta[1]) < quiet_swing);
}

TEST_CASE("Anti-sway: a swing past six sigma releases the hold, is damped, and the cart rests in the hold again",
    "[FW-033]")
{
    Plant plant = ready_at_quarter();
    Pendulum pendulum(plant);
    pendulum.theta[0] = 0.02;
    const LoopRun first = run_loop(plant, pendulum, 15000, 0);
    REQUIRE(first.last_step_tick < 13000);
    const std::int64_t held_at = plant.position[0];
    pendulum.theta[0] = 0.005;
    pendulum.rate[0] = 0.0;
    const LoopRun second = run_loop(plant, pendulum, 15000, 0);
    INFO("held at " << (held_at - target_steps) << " steps; released, last step at tick " << second.last_step_tick
                    << ", rest " << (plant.position[0] - target_steps));
    REQUIRE(second.last_step_tick > 0);
    REQUIRE(second.last_step_tick < 13000);
    REQUIRE(std::fabs(pendulum.theta[0]) < quiet_swing);
    REQUIRE(std::llabs(plant.position[0] - target_steps) <= hold_steps);
}

TEST_CASE("Anti-sway: the payload's pitch and the hook's 32.5 Hz mode in the gyroscope neither keep the cart stepping "
          "nor hold off the hold",
    "[FW-033]")
{
    // G12's amplitudes (brief M4-K4c): the pitch 10560 urad/s on the hook with the rate gain at 0, the mode 0.186 rad/s
    // (4394 urad/s through the two stages, K4b's record); unnotched, the pitch alone kept the rate past six sigma.
    Plant plant = ready_at_quarter();
    Pendulum pendulum(plant);
    pendulum.theta[0] = 0.03;
    pendulum.theta[1] = -0.02;
    pendulum.pitch_amp = 10560e-6;
    pendulum.mode_amp = 0.186;
    const std::int64_t settle = band_ticks(0.03);
    const LoopRun run = run_loop(plant, pendulum, 30000, settle);
    INFO("peaks after " << settle << " ticks: x " << run.peak_after[0] << " y " << run.peak_after[1]
                        << " rad; last step at tick " << run.last_step_tick);
    REQUIRE(run.peak_after[0] < 0.01);
    REQUIRE(run.peak_after[1] < 0.01);
    REQUIRE(std::fabs(pendulum.theta[0]) < quiet_swing);
    REQUIRE(std::fabs(pendulum.theta[1]) < quiet_swing);
    REQUIRE(run.last_step_tick > 0);
    REQUIRE(run.last_step_tick < 25000);
    REQUIRE(std::llabs(plant.position[0] - target_steps) <= hold_steps);
    REQUIRE(std::llabs(plant.position[1] - target_steps) <= hold_steps);
}

TEST_CASE("Anti-sway: after a 0.08 rad swing is quiet the cart stays within the hold band of its target", "[FW-033]")
{
    // The bias gate's case (K4b's re-review): ungated, the swing's own mean rate in each learning window is learned as
    // offset and walks the cart off (714 steps after the swing was quiet against 138 gated).
    Plant plant = ready_at_quarter();
    Pendulum pendulum(plant);
    pendulum.theta[0] = 0.08;
    std::int64_t quiet_at = -1;
    std::int64_t farthest = 0;
    double envelope = 0.0;
    for (std::int64_t tick = 0; tick < 40000; ++tick) {
        pendulum.sense(plant);
        const mechsim_board_outputs out = plant.tick();
        pendulum.advance(plant);
        REQUIRE(out.state_code == GANTRY_STATE_READY);
        envelope = std::max(envelope * (1.0 - (1.0 / 1220.0)), std::fabs(pendulum.theta[0]));
        if ((quiet_at < 0) && (tick > 1220) && (envelope < quiet_swing)) {
            quiet_at = tick;
        }
        if ((quiet_at >= 0) && (tick > quiet_at + 1220)) {
            farthest = std::max<std::int64_t>(farthest, std::llabs(plant.position[0] - target_steps));
        }
    }
    INFO("quiet at tick " << quiet_at << ", farthest after " << farthest << " steps (hold band " << hold_steps << ")");
    REQUIRE(quiet_at > 0);
    REQUIRE(farthest <= hold_steps);
}

namespace {

std::int64_t offset_limit_events(std::int32_t stuck_lsb, std::int64_t& rest)
{
    Plant plant = ready_at_quarter();
    set_gyro(plant, 0, stuck_lsb);
    std::int64_t count = 0;
    for (std::int64_t tick = 0; tick < 40000; ++tick) {
        const mechsim_board_outputs out = plant.tick();
        REQUIRE(out.state_code == GANTRY_STATE_READY);
        for (const Event& event : plant.take_events()) {
            if (event.code == GANTRY_EVENT_SWAY_OFFSET_LIMIT) {
                REQUIRE(event.arg == GANTRY_AXIS_X);
                count = count + 1;
            }
        }
    }
    rest = plant.position[0] - target_steps;
    return count;
}

}  // namespace

TEST_CASE("Anti-sway: a stuck gyroscope reading is learned as offset only up to its limit, which logs one event",
    "[FW-033]")
{
    // A constant reading has zero spread. 5 dps (571 LSB) passes the 3 dps limit: one event, and the 2 dps left past
    // the deadband still moves the cart (not silenced); 2.9 dps (332 LSB) stays inside it: learned, no event, at rest.
    std::int64_t rest = 0;
    REQUIRE(offset_limit_events(571, rest) == 1);
    INFO("5 dps rest " << rest << " steps");
    REQUIRE(std::llabs(rest) > 10 * hold_steps);
    REQUIRE(offset_limit_events(332, rest) == 0);
    INFO("2.9 dps rest " << rest << " steps");
    REQUIRE(std::llabs(rest) <= hold_steps);
    REQUIRE(offset_limit_events(-571, rest) == 1);
    REQUIRE(std::llabs(rest) > 10 * hold_steps);
}
