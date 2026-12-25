#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <limits>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "mechsim/pins/pins.hpp"
#include "mechsim/kernel/tick_record.hpp"
#include "mechsim/kernel/time.hpp"
#include "mechsim/signals/operator_link.hpp"
#include "mechsim/signals/safety.hpp"
#include "mechsim/signals/sensors.hpp"
#include "mechsim/signals/signal_layer.hpp"
#include "mechsim/signals/signal_name.hpp"
#include "mechsim/signals/stepper.hpp"
#include "signal_test_support.hpp"

using mechsim::pins::PinInputs;
using mechsim::pins::PinOutputs;
using mechsim::kernel::Duration;
using mechsim::kernel::Rate;
using mechsim::kernel::SimTime;
using mechsim::kernel::TickRecord;
using namespace mechsim::signals;  // NOLINT(google-build-using-namespace)
using signal_test::state_at;

namespace {

constexpr double resolution = 2.0 * std::numbers::pi / 2400.0;

struct Faults {
    std::vector<FailureInjection> encoder;
};

SignalLayerConfig layer_config(std::uint64_t seed) {
    SignalLayerConfig config;
    config.seed = seed;
    const std::vector<PinBinding> bindings{{"x_driver.step", "PA0", PeripheralMode::pulse_output},
                                           {"x_driver.dir", "PA1", PeripheralMode::digital_output},
                                           {"x_driver.enable", "PA2", PeripheralMode::digital_output},
                                           {"x_max_switch.out", "PB1", PeripheralMode::digital_input},
                                           {"x_encoder.channel_a", "PC0", PeripheralMode::counter_input},
                                           {"x_encoder.channel_b", "PC1", PeripheralMode::counter_input},
                                           {"watchdog.heartbeat", "PB6", PeripheralMode::digital_output},
                                           {"operator.uart_rx", "PA10", PeripheralMode::uart_rx},
                                           {"operator.uart_tx", "PA9", PeripheralMode::uart_tx}};
    for (const PinBinding& binding : bindings) {
        config.bindings.add(binding);
    }
    config.slots = {{"x_driver.step", PinField::step_count, 0},       {"x_driver.dir", PinField::direction, 0},
                    {"x_driver.enable", PinField::enable, 0},         {"x_max_switch.out", PinField::digital_in, 1},
                    {"x_encoder.channel_a", PinField::counter_delta, 0},
                    {"x_encoder.channel_b", PinField::counter_delta, 0},
                    {"watchdog.heartbeat", PinField::digital_out, 0}, {"operator.uart_rx", PinField::uart_rx, 0},
                    {"operator.uart_tx", PinField::uart_tx, 0}};
    config.connections = {{"x_driver.full_steps", "x_motor.full_steps"},
                          {"x_driver.direction", "x_motor.direction"},
                          {"x_driver.enabled", "x_motor.enabled"},
                          {"x_driver.supply", "x_motor.supply"}};
    config.externals = {{"estop.estop_loop", 1.0}, {"estop.reset", 0.0}};
    config.rails = {RailSpec{"motor_power", "motor_supply.voltage", {"estop.contact_closed", "watchdog.contact_closed"},
                             {"x_driver.vmot"}},
                    RailSpec{"logic", "logic_supply.voltage", {}, {}}};
    config.controller_rail = "logic";
    config.actuators = {ActuatorOutput{"x_motor.torque", 0, "N*m", false}};
    config.velocity_dofs = 1;
    return config;
}

std::vector<MessageSpec> messages() {
    return {MessageSpec{"target", "target (x, y)", {"x", "y"}, MessageDirection::to_controller},
            MessageSpec{"current_position", "current position", {"x", "y"}, MessageDirection::from_controller}};
}

// Every milestone 1 built-in in one layer (SIG-029).
std::unique_ptr<SignalLayer> make_layer(std::uint64_t seed, const Faults& faults = {},
                                        SignalLayerConfig config = layer_config(0)) {
    config.seed = seed;
    auto layer = std::make_unique<SignalLayer>(std::move(config));
    layer->add_component(std::make_unique<PowerSupply>("motor_supply", 24.0), Stage::power);
    layer->add_component(std::make_unique<PowerSupply>("logic_supply", 3.3), Stage::power);
    layer->add_component(std::make_unique<EStopRelay>("estop", EStopRelayParams{0.020, true}), Stage::power);
    layer->add_component(std::make_unique<Watchdog>("watchdog", WatchdogParams{0.050, 0.010, false}), Stage::power);
    EncoderParams encoder;
    encoder.coordinate = JointCoordinate{CoordinateKind::angular, 0, {}, {0.0, 0.0, 1.0}, {}, 0.0, false};
    encoder.resolution = resolution;
    auto x_encoder = std::make_unique<IncrementalEncoder>("x_encoder", encoder);
    for (const FailureInjection& fault : faults.encoder) {
        x_encoder->inject(fault);
    }
    layer->add_component(std::move(x_encoder), Stage::sensor);
    LimitSwitchParams limit;
    limit.coordinate = JointCoordinate{CoordinateKind::linear, 0, {}, {1.0, 0.0, 0.0}, {}, 0.0, false};
    limit.position = 0.5;
    layer->add_component(std::make_unique<LimitSwitch>("x_max_switch", limit), Stage::sensor);
    layer->add_component(std::make_unique<StepDirDriver>("x_driver", StepDirDriverParams{16, true}), Stage::driver);
    BehavioralStepperParams motor;
    motor.step_angle = std::numbers::pi / 100.0;
    motor.holding_torque = 0.40;
    motor.joint = 0;
    motor.torque_speed = {{0.0, 0.40}, {300.0 * std::numbers::pi / 30.0, 0.36}, {600.0 * std::numbers::pi / 30.0, 0.30}};
    layer->add_component(std::make_unique<BehavioralStepper>("x_motor", motor), Stage::actuator);
    layer->add_operator_link(
        std::make_unique<OperatorLink>("operator", std::make_unique<AsciiLineCodec>(messages()), UartTransport(115200)));
    return layer;
}

// The controller side: 16 pulses (one full step) per tick, forward, enabled, heartbeat toggling while beating.
PinOutputs controller_outputs(std::int64_t tick, bool beating) {
    PinOutputs out;
    out.step_count[0] = 16;
    out.direction[0] = 1;
    out.enable[0] = 1;
    out.digital_out[0] = static_cast<std::uint8_t>(beating && tick % 2 == 0);
    return out;
}

constexpr double full_step = std::numbers::pi / 100.0;

void step(SignalLayer& layer, std::int64_t tick, const PhysicalState& state, const PinOutputs& outputs) {
    layer.set_physical_state(state);
    layer.set_pin_outputs(outputs);
    layer.step(SimTime(tick), Duration(1));
}

}  // namespace

TEST_CASE("Pulses on the step pin become a shaft drive gated by the motor rail; an E-stop press cuts it",
          "[SIG-029][SIG-013][SIG-015][SIG-016][SIG-017][SIG-032][SIG-033][KER-027]") {
    // One full step per tick; the shaft follows one step behind, inside the pull-out angle. From step 1 the shaft moves
    // a step per tick, so the predicted angle theta + omega h is the command (k + 1) steps: lead 0, rest the command,
    // K_hold = pi 0.40 / (2 step) = 20 N m/rad. At step 0 the shaft is still, the lead is one step, where the tangent
    // K_hold cos(pi / 2) sits on its floor 0.05 K_hold = 1 N m/rad and the rest is tau / K_t = 0.40 rad past the shaft
    // at 0. The stepper torque is a
    // read-back, recorded and never added to the generalized forces. The press is seen at step 100; the relay's 20 ms
    // at 1 kHz opens the contacts at step 120, from when the drive is disabled.
    const std::unique_ptr<SignalLayer> layer = make_layer(1);
    layer->start(Rate(1000));
    for (std::int64_t k = 0; k < 140; ++k) {
        if (k == 100) {
            layer->set_external_input("estop.estop_loop", 0.0);
        }
        step(*layer, k, state_at(static_cast<double>(k) * full_step, 0.0, 0.1), controller_outputs(k, true));
        CHECK(layer->physics_inputs().generalized_forces[0] == 0.0);
        REQUIRE(layer->physics_inputs().joint_drives.size() == 1);
        const mechsim::kernel::JointDrive& hold = layer->physics_inputs().joint_drives[0];
        CHECK(hold.joint == 0);
        if (k < 120) {
            CHECK(hold.enabled);
            if (k == 0) {
                CHECK(std::fabs(hold.rest - 0.40) < 1e-12);
                CHECK(std::fabs(hold.stiffness - 1.0) < 1e-12);
            } else {
                CHECK(std::fabs(hold.rest - (static_cast<double>(k + 1) * full_step)) < 1e-12);
                CHECK(std::fabs(hold.stiffness - 20.0) < 1e-12);
            }
            CHECK(layer->rails()[0].on);
            CHECK(layer->rails()[0].voltage == 24.0);
            CHECK(layer->signal_value("x_driver.vmot") == 24.0);
        } else {
            CHECK_FALSE(hold.enabled);
            CHECK_FALSE(layer->rails()[0].on);
            CHECK(layer->rails()[0].voltage == 0.0);
        }
        if (k == 120) {
            TickRecord row;
            layer->record(row);
            REQUIRE(row.actuator_efforts.size() == 1);
            CHECK(row.actuator_efforts[0].name == "x_motor.torque");
            REQUIRE(!row.events.empty());
            CHECK(row.events[0].kind == "rail_off");
            CHECK(row.events[0].source == "motor_power");
        }
    }
    CHECK_THROWS_AS(layer->set_external_input("x_driver.vmot", 1.0), SignalConfigError);
}

TEST_CASE("The watchdog opens the motor rail when the heartbeat pin stops toggling", "[SIG-018][SIG-021]") {
    // Last heartbeat edge at step e = 99 (steps 0 .. 99 beating). Trip at e + 51 = 150, contacts open 10 later at
    // step 160 (timeout 50 ms, cutoff 10 ms, 1 kHz).
    const std::unique_ptr<SignalLayer> layer = make_layer(1);
    layer->start(Rate(1000));
    for (std::int64_t k = 0; k < 170; ++k) {
        step(*layer, k, state_at(static_cast<double>(k) * full_step, 0.0, 0.1), controller_outputs(k, k < 100));
        CHECK(layer->rails()[0].on == (k < 160));
    }
}

TEST_CASE("The controller rail voltage is published for the runtime's brownout check", "[SIG-022][SIG-015]") {
    const std::unique_ptr<SignalLayer> layer = make_layer(1);
    layer->start(Rate(1000));
    step(*layer, 0, state_at(0.0, 0.0), controller_outputs(0, true));
    CHECK(layer->controller_rail().has_value());
    const PowerRail rail = layer->controller_rail().value_or(PowerRail{"none", 0.0, false});
    CHECK(rail.name == "logic");
    CHECK(rail.voltage == 3.3);
    CHECK(rail.on);
}

TEST_CASE("Only bound slot signals reach pin inputs; an E-stop press shows only if bound", "[SIG-024][SIG-021]") {
    const std::unique_ptr<SignalLayer> layer = make_layer(1);
    layer->start(Rate(1000));
    // Encoder from 0.5 counts to 10.5 counts: 10 counts on counter channel 0 (A + B summed). Switch actuated
    // (x = 0.75 >= 0.5) on digital_in[1]. Unbound outputs (x_motor.stalled, estop.status) never appear.
    step(*layer, 0, state_at(0.5 * resolution, 0.0), controller_outputs(0, true));
    PinOutputs unbound = controller_outputs(1, true);
    unbound.step_count[3] = 1000;
    unbound.digital_out[7] = 1;
    layer->set_external_input("estop.estop_loop", 0.0);
    step(*layer, 1, state_at(10.5 * resolution, 0.75, 0.1), unbound);
    PinInputs expected;
    expected.counter_delta[0] = 10;
    expected.digital_in[1] = 1;
    const PinInputs& in = layer->pin_inputs();
    CHECK(in.digital_in == expected.digital_in);
    CHECK(in.counter_delta == expected.counter_delta);
    CHECK(in.adc_sample == expected.adc_sample);
    CHECK(in.uart_rx_count == 0);
    CHECK(layer->physics_inputs().generalized_forces.size() == 1);
}

TEST_CASE("The layer rejects wiring that bypasses or misuses the pin-binding table", "[SIG-024]") {
    const auto rejects = [](SignalLayerConfig config) {
        const std::unique_ptr<SignalLayer> layer = make_layer(1, {}, std::move(config));
        CHECK_THROWS_AS(layer->start(Rate(1000)), SignalConfigError);
    };
    SignalLayerConfig unbound = layer_config(0);
    unbound.slots.push_back({"x_motor.stalled", PinField::digital_in, 2});
    rejects(unbound);
    SignalLayerConfig wrong_mode = layer_config(0);
    wrong_mode.slots[3].field = PinField::counter_delta;
    rejects(wrong_mode);
    SignalLayerConfig outside = layer_config(0);
    outside.slots[3].channel = 32;
    rejects(outside);
    SignalLayerConfig reused = layer_config(0);
    reused.slots[6] = {"watchdog.heartbeat", PinField::enable, 0};
    rejects(reused);
    SignalLayerConfig two_sources = layer_config(0);
    two_sources.externals.push_back({"x_driver.vmot", 0.0});
    rejects(two_sources);
    SignalLayerConfig no_source = layer_config(0);
    no_source.externals.pop_back();
    rejects(no_source);
    SignalLayerConfig no_rail = layer_config(0);
    no_rail.controller_rail = "aux";
    rejects(no_rail);
    SignalLayerConfig bad_dof = layer_config(0);
    bad_dof.actuators[0].dof = 1;
    rejects(bad_dof);

    const std::unique_ptr<SignalLayer> layer = make_layer(1);
    CHECK_THROWS_AS(layer->add_component(std::make_unique<PowerSupply>("motor_supply", 1.0), Stage::power),
                    SignalNameError);
    CHECK_THROWS_AS(layer->add_component(nullptr, Stage::power), std::invalid_argument);
}

TEST_CASE("Operator commands reach uart_rx and status lines come back as labelled messages", "[SIG-026][SIG-028]") {
    const std::unique_ptr<SignalLayer> layer = make_layer(1);
    layer->start(Rate(1000));
    layer->post_operator_message(OperatorMessage{"target", {0.5, 0.25}});
    std::string received;
    for (std::int64_t k = 0; k < 3; ++k) {
        PinOutputs out = controller_outputs(k, true);
        if (k == 1) {
            const std::string line = "current_position 0.1 0.2\n";
            std::copy(line.begin(), line.end(), out.uart_tx.begin());
            out.uart_tx_count = static_cast<std::uint16_t>(line.size());
        }
        step(*layer, k, state_at(0.0, 0.0), out);
        const PinInputs& in = layer->pin_inputs();
        received.append(in.uart_rx.begin(), in.uart_rx.begin() + in.uart_rx_count);
        TickRecord row;
        layer->record(row);
        if (k == 0) {
            REQUIRE(row.events.size() == 1);
            CHECK(row.events[0].kind == "operator_command");
            CHECK(row.events[0].detail == "target (x, y) x=0.5 y=0.25");
        }
        if (k == 1) {
            REQUIRE(row.events.size() == 1);
            CHECK(row.events[0].kind == "operator_status");
            CHECK(row.events[0].detail == "current position x=0.1 y=0.2");
        }
    }
    CHECK(received == "target 0.5 0.25\n");
    const std::vector<StatusMessage> status = layer->take_operator_status();
    REQUIRE(status.size() == 1);
    CHECK(status[0].message.fields == std::vector<double>{0.1, 0.2});

    PinOutputs flood = controller_outputs(3, true);
    flood.uart_tx_count = 65;
    layer->set_pin_outputs(flood);
    CHECK_THROWS_AS(layer->step(SimTime(3), Duration(1)), SignalRunError);
}

TEST_CASE("Every bound pin signal, rail and actuator effort is recorded each tick", "[SIG-028]") {
    const std::unique_ptr<SignalLayer> layer = make_layer(1);
    layer->start(Rate(1000));
    for (std::int64_t k = 0; k < 3; ++k) {
        PhysicalState state = state_at(static_cast<double>(k) * full_step, 0.0, 0.1);
        state.joint_drive_torques.push_back(mechsim::kernel::JointDriveTorque{0, 0.25});
        step(*layer, k, state, controller_outputs(k, true));
        TickRecord row;
        layer->record(row);
        REQUIRE(row.pin_signals.size() == 9);
        CHECK(row.pin_signals[0].name == "x_driver.step");
        CHECK(row.pin_signals[0].unit == "count");
        CHECK(row.pin_signals[0].value == 16.0);
        CHECK(row.pin_signals[6].name == "watchdog.heartbeat");
        CHECK(row.pin_signals[6].value == static_cast<double>(k % 2 == 0));
        REQUIRE(row.rails.size() == 4);
        CHECK(row.rails[0].name == "motor_power.voltage");
        CHECK(row.rails[0].value == 24.0);
        CHECK(row.rails[3].name == "logic.on");
        REQUIRE(row.actuator_efforts.size() == 1);
        CHECK(row.actuator_efforts[0].value == 0.25);
    }
}

TEST_CASE("Two runs with one seed give identical layer outputs; noise follows the child seed", "[SIG-005]") {
    // A noisy encoder (sigma 3 counts of angle) over 200 ticks of rotation: the same run seed must reproduce every pin
    // input bit for bit (invariant 4); another seed changes the child generator's draws.
    const Faults faults{{FailureInjection{FailureMode::noisy, SimTime(10), SimTime(190), 3.0 * resolution, 0.0}}};
    const auto run = [&faults](std::uint64_t seed) {
        const std::unique_ptr<SignalLayer> layer = make_layer(seed, faults);
        layer->start(Rate(1000));
        std::vector<std::int32_t> counts;
        for (std::int64_t k = 0; k < 200; ++k) {
            step(*layer, k, state_at(0.01 * static_cast<double>(k), 0.0, 0.1), controller_outputs(k, true));
            counts.push_back(layer->pin_inputs().counter_delta[0]);
        }
        return counts;
    };
    CHECK(run(11) == run(11));
    CHECK(run(11) != run(12));
    CHECK(derive_child_seed(11, "x_encoder") != derive_child_seed(11, "y_encoder"));
    CHECK(derive_child_seed(11, "x_encoder") == derive_child_seed(11, "x_encoder"));
}

namespace {

struct Crossed {
    std::int64_t counts = 0;
    double full_steps = 0.0;
    std::string rx;
};

// The layer at `ratio` steps per controller step; the controller steps after the layer whenever the step index is a
// multiple of `ratio`, takes the pin inputs and sends one full step (16 pulses) for the layer to read next.
Crossed cross(std::int64_t ratio, std::int64_t controller_steps) {
    SignalLayerConfig config = layer_config(0);
    config.rate = Rate(1000 * ratio);
    config.controller_rate = Rate(1000);
    const std::unique_ptr<SignalLayer> layer = make_layer(1, {}, std::move(config));
    layer->start(Rate(1000 * ratio));
    layer->post_operator_message(OperatorMessage{"target", {0.5, 0.25}});
    Crossed crossed;
    PinOutputs outputs;
    const double per_step = 2.5 * resolution * 4.0 / static_cast<double>(ratio);
    for (std::int64_t k = 0; k <= controller_steps * ratio; ++k) {
        step(*layer, k, state_at(static_cast<double>(k) * per_step, 0.0, 0.1), outputs);
        crossed.full_steps += layer->signal_value("x_driver.full_steps");
        outputs = PinOutputs{};
        if (k % ratio == 0) {
            const PinInputs& in = layer->pin_inputs();
            crossed.counts += in.counter_delta[0];
            crossed.rx.append(in.uart_rx.begin(), in.uart_rx.begin() + in.uart_rx_count);
            outputs = controller_outputs(k / ratio, true);
        }
    }
    return crossed;
}

}  // namespace

TEST_CASE("At a 4 kHz layer and a 1 kHz controller every counter delta, UART byte and pulse crosses once", "[SIG-038]") {
    // The shaft turns 10 counts per controller step either way, 200 steps: the encoder's first sample is the
    // reference, so the deltas sum to 2000 counts at both rates. The line "target 0.5 0.25\n" leaves at 115200 baud
    // (11.5 bytes per ms) and arrives whole, in order, once. One full step per controller step is read once: 200.
    const Crossed equal = cross(1, 200);
    const Crossed fast = cross(4, 200);
    CHECK(equal.counts == 2000);
    CHECK(fast.counts == equal.counts);
    CHECK(equal.rx == "target 0.5 0.25\n");
    CHECK(fast.rx == equal.rx);
    CHECK(equal.full_steps == 200.0);
    CHECK(fast.full_steps == equal.full_steps);
}

TEST_CASE("The pulses of a controller step leave evenly over the layer's steps in it", "[SIG-038]") {
    // By hand, floor((j + 1) N / R) - floor(j N / R): 8 pulses over 5 layer steps are 1, 2, 1, 2, 2; 3 over 4 are 0, 1,
    // 1, 1; 1 over 4 is the last. At one layer step a controller step all of them come at once. A controller that stops
    // (its last outputs stay) sends no pulse twice.
    const std::vector<std::pair<std::pair<std::int64_t, std::uint32_t>, std::vector<double>>> cases{
        {{5, 8U}, {1.0, 2.0, 1.0, 2.0, 2.0}}, {{4, 3U}, {0.0, 1.0, 1.0, 1.0}}, {{4, 1U}, {0.0, 0.0, 0.0, 1.0}},
        {{4, 0U}, {0.0, 0.0, 0.0, 0.0}},      {{1, 8U}, {8.0}},
    };
    for (const auto& [asked, by_hand] : cases) {
        const auto [ratio, pulses] = asked;
        SignalLayerConfig config = layer_config(0);
        config.rate = Rate(1000 * ratio);
        config.controller_rate = Rate(1000);
        const std::unique_ptr<SignalLayer> layer = make_layer(1, {}, std::move(config));
        layer->start(Rate(1000 * ratio));
        PinOutputs outputs;
        std::vector<double> seen;
        for (std::int64_t k = 0; k <= 3 * ratio; ++k) {
            step(*layer, k, state_at(0.0, 0.0, 0.1), outputs);
            seen.push_back(layer->signal_value("x_driver.full_steps") * 16.0);
            if (k % ratio == 0) {
                outputs = controller_outputs(k / ratio, true);
                outputs.step_count[0] = pulses;
            }
        }
        // The layer's step 0 is before the controller's first; from step 1 on each controller step's pulses follow it.
        CHECK(seen.front() == 0.0);
        for (std::size_t k = 1; k < seen.size(); ++k) {
            CAPTURE(ratio, pulses, k);
            CHECK(std::fabs(seen[k]) == by_hand[(k - 1) % by_hand.size()]);
        }
    }
}

// ===== Layer: drives on one joint combine (ruling 23) ==============================================================

namespace {

class FixedDrives final : public SignalComponent {
public:
    FixedDrives(std::string instance, std::vector<mechsim::kernel::JointDrive> drives)
        : instance_(std::move(instance)), drives_(std::move(drives)) {}

    [[nodiscard]] std::string_view instance_name() const override { return instance_; }
    [[nodiscard]] std::span<const std::string> inputs() const override { return {}; }
    [[nodiscard]] std::span<const std::string> outputs() const override { return {}; }
    void sample(const PhysicalState& /*state*/) override {}
    void set_inputs(std::span<const double> /*values*/) override {}
    void latch_outputs() override {}
    [[nodiscard]] std::span<const double> output_values() const override { return {}; }
    void inject(const FailureInjection& /*injection*/) override {}
    [[nodiscard]] std::span<const mechsim::kernel::JointDrive> joint_drives() const override { return drives_; }

private:
    std::string instance_;
    std::vector<mechsim::kernel::JointDrive> drives_;
};

mechsim::kernel::JointDrive drive(std::size_t joint, double rest, double stiffness, double damping, bool enabled) {
    mechsim::kernel::JointDrive d;
    d.joint = joint;
    d.rest = rest;
    d.stiffness = stiffness;
    d.damping = damping;
    d.enabled = enabled;
    return d;
}

std::vector<mechsim::kernel::JointDrive> publish(std::vector<std::vector<mechsim::kernel::JointDrive>> sources) {
    SignalLayer layer(SignalLayerConfig{});
    for (std::size_t i = 0; i < sources.size(); ++i) {
        layer.add_component(std::make_unique<FixedDrives>("src" + std::to_string(i), std::move(sources[i])),
                            Stage::actuator);
    }
    layer.start(Rate(1000));
    layer.set_physical_state(state_at(0.0, 0.0, 0.0));
    layer.step(SimTime(0), Duration(1));
    return layer.physics_inputs().joint_drives;
}

}  // namespace

TEST_CASE("Two drives on one joint publish one drive: parallel springs", "[SIG-020][KER-027]") {
    // Parallel linear springs: the sum of K_i (r_i - q) = (sum K_i) (rest - q) for every q exactly when
    // K = sum K_i and rest = sum K_i r_i / K; dampers in parallel add. K1 = 100 at 0.2, K2 = 300 at 0.6:
    // K = 400, rest = (20 + 180) / 400 = 0.5, D = 1 + 2 = 3. A disabled drive on the joint contributes nothing.
    const std::vector<mechsim::kernel::JointDrive> out =
        publish({{drive(1, 0.2, 100.0, 1.0, true), drive(0, -0.4, 50.0, 0.5, true)},
                 {drive(1, 0.6, 300.0, 2.0, true)},
                 {drive(1, 9.0, 1.0e6, 1.0e3, false)}});
    REQUIRE(out.size() == 2);
    CHECK(out[0].joint == 1);
    CHECK(out[0].enabled);
    CHECK(std::fabs(out[0].stiffness - 400.0) < 1e-12);
    CHECK(std::fabs(out[0].rest - 0.5) < 1e-12);
    CHECK(std::fabs(out[0].damping - 3.0) < 1e-12);
    const double q = 0.37;
    CHECK(std::fabs(out[0].stiffness * (out[0].rest - q) - (100.0 * (0.2 - q) + 300.0 * (0.6 - q))) < 1e-12);
    CHECK(out[1].joint == 0);
    CHECK(out[1].rest == -0.4);
    CHECK(out[1].stiffness == 50.0);
    CHECK(out[1].damping == 0.5);
}

TEST_CASE("One enabled drive among disabled ones passes unchanged; all disabled publishes one disabled drive",
          "[SIG-020][KER-027]") {
    const std::vector<mechsim::kernel::JointDrive> one =
        publish({{drive(2, 0.1, 10.0, 0.0, false)}, {drive(2, 0.3, 7.0, 0.25, true)}});
    REQUIRE(one.size() == 1);
    CHECK(one[0].enabled);
    CHECK(one[0].rest == 0.3);
    CHECK(one[0].stiffness == 7.0);
    CHECK(one[0].damping == 0.25);

    const std::vector<mechsim::kernel::JointDrive> none =
        publish({{drive(2, 0.1, 10.0, 0.0, false)}, {drive(2, 0.3, 7.0, 0.25, false)}});
    REQUIRE(none.size() == 1);
    CHECK_FALSE(none[0].enabled);
    CHECK(none[0].rest == 0.1);
}

TEST_CASE("Enabled drives with no stiffness add their damping and keep the first rest", "[SIG-020][KER-027]") {
    const std::vector<mechsim::kernel::JointDrive> out =
        publish({{drive(0, 0.2, 0.0, 1.5, true)}, {drive(0, 0.8, 0.0, 2.5, true)}});
    REQUIRE(out.size() == 1);
    CHECK(out[0].rest == 0.2);
    CHECK(out[0].stiffness == 0.0);
    CHECK(out[0].damping == 4.0);
}

// ===== Layer: the combined drive's torque apportioned (ruling 23, SIG-039) =========================================

namespace {

// Publishes fixed drives and remembers the drive torque it read back on joint 0.
class ReadBack final : public SignalComponent {
public:
    ReadBack(std::string instance, std::vector<mechsim::kernel::JointDrive> drives)
        : instance_(std::move(instance)), drives_(std::move(drives)) {}

    [[nodiscard]] std::string_view instance_name() const override { return instance_; }
    [[nodiscard]] std::span<const std::string> inputs() const override { return {}; }
    [[nodiscard]] std::span<const std::string> outputs() const override { return {}; }
    void sample(const PhysicalState& state) override {
        seen_.reset();
        for (const mechsim::kernel::JointDriveTorque& applied : state.joint_drive_torques) {
            if (applied.joint == 0) {
                seen_ = applied.torque;
            }
        }
    }
    void set_inputs(std::span<const double> /*values*/) override {}
    void latch_outputs() override {}
    [[nodiscard]] std::span<const double> output_values() const override { return {}; }
    void inject(const FailureInjection& /*injection*/) override {}
    [[nodiscard]] std::span<const mechsim::kernel::JointDrive> joint_drives() const override { return drives_; }
    [[nodiscard]] std::optional<double> seen() const { return seen_; }

private:
    std::string instance_;
    std::vector<mechsim::kernel::JointDrive> drives_;
    std::optional<double> seen_;
};

struct Shares {
    std::optional<double> first;
    std::optional<double> second;
};

// Step 0 at joint coordinate theta0 publishes both components' drives; step 1 at theta1 reads back torque on joint 0.
Shares apportion(const mechsim::kernel::JointDrive& a, const mechsim::kernel::JointDrive& b, double theta0,
                 double theta1, double torque) {
    SignalLayer layer(SignalLayerConfig{});
    auto first = std::make_unique<ReadBack>("a", std::vector<mechsim::kernel::JointDrive>{a});
    auto second = std::make_unique<ReadBack>("b", std::vector<mechsim::kernel::JointDrive>{b});
    const ReadBack* first_view = first.get();
    const ReadBack* second_view = second.get();
    layer.add_component(std::move(first), Stage::actuator);
    layer.add_component(std::move(second), Stage::actuator);
    layer.start(Rate(1000));
    layer.set_physical_state(state_at(theta0, 0.0, 0.0));
    layer.step(SimTime(0), Duration(1));
    PhysicalState state = state_at(theta1, 0.0, 0.0);
    state.joint_drive_torques.push_back(mechsim::kernel::JointDriveTorque{0, torque});
    layer.set_physical_state(state);
    layer.step(SimTime(1), Duration(1));
    return Shares{first_view->seen(), second_view->seen()};
}

}  // namespace

TEST_CASE("A stepper and a brake on one joint each read their own share of the combined drive torque",
          "[SIG-039][SIG-033][SIG-020][KER-027]") {
    // Tick 0 at theta = 0: the stepper holds at its commanded angle 0 with K_m = K_hold = pi 0.40 / (2 pi / 100)
    // = 20 N m/rad, D_m = 1e-4; the brake engages at 0 with K_b = brake_torque / 0.01 rad = 200 N m/rad, D_b = 0.01.
    // Tick 1 reads theta = 1e-3 rad, so omega = 1e-3 / 1e-3 = 1 rad/s (the backward difference both components use),
    // and a combined torque T = -0.25 N m. Spring laws: tau_m = 20 (0 - 1e-3) - 1e-4 = -0.0201 N m, tau_b = 200
    // (0 - 1e-3) - 0.01 = -0.21 N m, both one sign, so the shares are tau_i T / (tau_m + tau_b); they sum to T up to the
    // rounding of a handful of operations on 0.25 N m (1e-16 each), far inside 1e-12. Released (tick 2, delay 0), the
    // brake publishes a disabled drive, so at tick 3 the stepper, the joint's only enabled drive, reads T exactly and
    // the brake 0.
    SignalLayerConfig config;
    config.externals = {{"m.full_steps", 0.0}, {"m.direction", 1.0}, {"m.enabled", 1.0}, {"m.supply", 24.0},
                        {"b.release", 0.0},    {"b.vcc", 24.0}};
    SignalLayer layer(std::move(config));
    BrakeParams brake;
    brake.joint = 0;
    brake.brake_torque = 2.0;
    brake.damping = 0.01;
    layer.add_component(std::make_unique<Brake>("b", brake), Stage::power);
    BehavioralStepperParams motor;
    motor.step_angle = std::numbers::pi / 100.0;
    motor.holding_torque = 0.40;
    motor.joint = 0;
    motor.torque_speed = {{0.0, 0.40}, {300.0 * std::numbers::pi / 30.0, 0.36}};
    layer.add_component(std::make_unique<BehavioralStepper>("m", motor), Stage::actuator);
    layer.start(Rate(1000));
    layer.set_physical_state(state_at(0.0, 0.0, 0.0));
    layer.step(SimTime(0), Duration(1));
    REQUIRE(layer.physics_inputs().joint_drives.size() == 1);
    CHECK(std::fabs(layer.physics_inputs().joint_drives[0].stiffness - 220.0) < 1e-12);

    const double combined = -0.25;
    PhysicalState state = state_at(1e-3, 0.0, 0.0);
    state.joint_drive_torques.push_back(mechsim::kernel::JointDriveTorque{0, combined});
    layer.set_physical_state(state);
    layer.step(SimTime(1), Duration(1));
    const double tau_m = (20.0 * -1e-3) - 1e-4;
    const double tau_b = (200.0 * -1e-3) - 0.01;
    const double motor_share = layer.signal_value("m.torque");
    const double brake_share = layer.signal_value("b.torque");
    INFO("stepper " << motor_share << " N m, brake " << brake_share << " N m, combined " << combined << " N m");
    CHECK(std::fabs(motor_share - (tau_m * combined / (tau_m + tau_b))) < 1e-12);
    CHECK(std::fabs(brake_share - (tau_b * combined / (tau_m + tau_b))) < 1e-12);
    CHECK(std::fabs((motor_share + brake_share) - combined) < 1e-12);

    layer.set_external_input("b.release", 1.0);
    layer.set_physical_state(state);
    layer.step(SimTime(2), Duration(1));
    CHECK(layer.signal_value("b.engaged") == 0.0);
    PhysicalState released = state_at(1e-3, 0.0, 0.0);
    released.joint_drive_torques.push_back(mechsim::kernel::JointDriveTorque{0, 0.1});
    layer.set_physical_state(released);
    layer.step(SimTime(3), Duration(1));
    CHECK(layer.signal_value("m.torque") == 0.1);
    CHECK(layer.signal_value("b.torque") == 0.0);
}

TEST_CASE("Apportioning corrects by magnitude share and falls back to stiffness, damping, then equal parts",
          "[SIG-039][KER-027]") {
    const double kMissing = std::numeric_limits<double>::quiet_NaN();
    // Opposed springs, K = 10 at +-0.1 rad, theta = 0 still: tau = +1 and -1 N m, sum 0, sum |tau| = 2. T = 0.3 N m
    // leaves a residual 0.3 split by |tau_i| / 2: 1.15 and -0.85 (no division by the vanishing sum).
    const Shares opposed = apportion(drive(0, 0.1, 10.0, 0.0, true), drive(0, -0.1, 10.0, 0.0, true), 0.0, 0.0, 0.3);
    REQUIRE(opposed.first.has_value());
    REQUIRE(opposed.second.has_value());
    CHECK(std::fabs(opposed.first.value_or(kMissing) - 1.15) < 1e-12);
    CHECK(std::fabs(opposed.second.value_or(kMissing) + 0.85) < 1e-12);
    // Both springs at rest at the shaft (every tau_i 0): T = 0.4 by stiffness, 10 : 30.
    const Shares stiff = apportion(drive(0, 0.0, 10.0, 0.0, true), drive(0, 0.0, 30.0, 0.0, true), 0.0, 0.0, 0.4);
    REQUIRE(stiff.first.has_value());
    REQUIRE(stiff.second.has_value());
    CHECK(std::fabs(stiff.first.value_or(kMissing) - 0.1) < 1e-12);
    CHECK(std::fabs(stiff.second.value_or(kMissing) - 0.3) < 1e-12);
    // No stiffness, shaft still: by damping, 1 : 3.
    const Shares damped = apportion(drive(0, 0.5, 0.0, 1.0, true), drive(0, 0.7, 0.0, 3.0, true), 0.0, 0.0, 0.4);
    REQUIRE(damped.first.has_value());
    REQUIRE(damped.second.has_value());
    CHECK(std::fabs(damped.first.value_or(kMissing) - 0.1) < 1e-12);
    CHECK(std::fabs(damped.second.value_or(kMissing) - 0.3) < 1e-12);
    // Neither: equal halves.
    const Shares equal = apportion(drive(0, 0.5, 0.0, 0.0, true), drive(0, 0.7, 0.0, 0.0, true), 0.0, 0.0, 0.4);
    REQUIRE(equal.first.has_value());
    REQUIRE(equal.second.has_value());
    CHECK(equal.first.value_or(kMissing) == 0.2);
    CHECK(equal.second.value_or(kMissing) == 0.2);
    // Moving shaft, damping only: omega = 2e-3 / 1e-3 = 2 rad/s, tau = -2 D_i: -2 and -6, T = -4 scales by 1/2.
    const Shares moving = apportion(drive(0, 0.0, 0.0, 1.0, true), drive(0, 0.0, 0.0, 3.0, true), 0.0, 2e-3, -4.0);
    REQUIRE(moving.first.has_value());
    REQUIRE(moving.second.has_value());
    CHECK(std::fabs(moving.first.value_or(kMissing) + 1.0) < 1e-12);
    CHECK(std::fabs(moving.second.value_or(kMissing) + 3.0) < 1e-12);
    // A disabled drive reads 0; the joint's only enabled drive reads the whole torque unchanged.
    const Shares lone = apportion(drive(0, 0.2, 50.0, 0.0, false), drive(0, 0.1, 10.0, 0.0, true), 0.0, 0.0, 0.123);
    REQUIRE(lone.first.has_value());
    REQUIRE(lone.second.has_value());
    CHECK(lone.first.value_or(kMissing) == 0.0);
    CHECK(lone.second.value_or(kMissing) == 0.123);
}

TEST_CASE("Combined drives on a joint outside the published coordinates end the run", "[SIG-039]") {
    SignalLayer layer(SignalLayerConfig{});
    layer.add_component(std::make_unique<ReadBack>("a", std::vector<mechsim::kernel::JointDrive>{drive(3, 0.0, 1.0,
                                                                                                         0.0, true)}),
                        Stage::actuator);
    layer.add_component(std::make_unique<ReadBack>("b", std::vector<mechsim::kernel::JointDrive>{drive(3, 0.0, 1.0,
                                                                                                         0.0, true)}),
                        Stage::actuator);
    layer.start(Rate(1000));
    layer.set_physical_state(state_at(0.0, 0.0, 0.0));
    layer.step(SimTime(0), Duration(1));
    PhysicalState state = state_at(0.0, 0.0, 0.0);
    state.joint_drive_torques.push_back(mechsim::kernel::JointDriveTorque{3, 1.0});
    layer.set_physical_state(state);
    CHECK_THROWS_AS(layer.step(SimTime(1), Duration(1)), SignalRunError);
}
