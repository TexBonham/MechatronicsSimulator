// Scheduled controller faults through the kernel: freeze (TST-018, CTL-011, KER-021), slow-down (CTL-021), output
// latency (CTL-020) and brownout from the rail (TST-017, SIG-022, CTL-013). The firmware is the mirror test
// application (fixtures/mirror_app.cpp): state_code counts ticks since init, fault_code counts inits seen by this
// copy of the library, digital_out[0] = digital_in[31], uart_tx_count = uart_rx_count, 16 events every tick. All
// parties run at 1 kHz, so the base tick equals the control tick and step t is the t-th tick (0-based).
#include <catch2/catch_test_macros.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "mechsim/controller/controller_party.hpp"
#include "mechsim/controller/controller_runtime.hpp"
#include "mechsim/controller/native_controller_runtime.hpp"
#include "mechsim/kernel/coupling.hpp"
#include "mechsim/kernel/cosim_kernel.hpp"
#include "mechsim/kernel/kernel.hpp"
#include "mechsim/kernel/memory_recorder_sink.hpp"
#include "mechsim/kernel/party.hpp"
#include "mechsim/kernel/run_config.hpp"
#include "mechsim/kernel/tick_record.hpp"
#include "mechsim/kernel/time.hpp"
#include "mechsim/pins/pins.hpp"
#include "native_test_support.hpp"

using mechsim::controller::ControllerParty;
using mechsim::controller::ControllerPartyConfig;
using mechsim::controller::FirmwareImage;
using mechsim::controller::NativeControllerRuntime;
using mechsim::controller::NullControllerRuntime;
using mechsim::controller::PinInputs;
using mechsim::controller::PinOutputs;
using mechsim::kernel::CoSimKernel;
using mechsim::kernel::CouplingReader;
using mechsim::kernel::CouplingWriter;
using mechsim::kernel::Duration;
using mechsim::kernel::EndCondition;
using mechsim::kernel::InMemoryRecorderSink;
using mechsim::kernel::KernelConfigError;
using mechsim::kernel::Party;
using mechsim::kernel::PartyFault;
using mechsim::kernel::PartyRole;
using mechsim::kernel::Rate;
using mechsim::kernel::RecordedEvent;
using mechsim::kernel::RunConfig;
using mechsim::kernel::RunOutcome;
using mechsim::kernel::RunReport;
using mechsim::kernel::Seconds;
using mechsim::kernel::SimTime;
using mechsim::pins::PowerRail;

namespace {

// ===== Test party and harness ==============================================
// A party at 1 kHz with a role; publishes what `write` sets and logs what it reads.
class TestParty final : public Party {
public:
    TestParty(std::string name, PartyRole role) : name_(std::move(name)), role_(role) {}

    std::vector<std::string> published_names;
    std::vector<std::string> consumed_names;
    std::function<void(SimTime, CouplingWriter&)> write;
    std::function<void(const CouplingReader&)> read;
    std::int64_t steps = 0;

    [[nodiscard]] std::string_view name() const override { return name_; }
    [[nodiscard]] Rate nominal_rate() const override { return Rate(1'000); }
    [[nodiscard]] PartyRole role() const override { return role_; }
    [[nodiscard]] std::span<const std::string> published() const override { return published_names; }
    [[nodiscard]] std::span<const std::string> consumed() const override { return consumed_names; }
    void start(const Rate& /*base_rate*/) override {}
    void read_inputs(const CouplingReader& inputs) override {
        if (read) {
            read(inputs);
        }
    }
    void step(SimTime t, Duration /*dt*/) override {
        now_ = t;
        ++steps;
    }
    void write_outputs(CouplingWriter& outputs) override {
        if (write) {
            write(now_, outputs);
        }
    }
    void on_fault(const PartyFault& /*fault*/) noexcept override {}

private:
    std::string name_;
    PartyRole role_;
    SimTime now_;
};

// digital_in[31] high (digital_out[0] follows), three UART bytes and ADC values, so held levels and empty buffers
// differ from a fresh tick.
PinInputs busy_inputs() {
    PinInputs inputs;
    inputs.digital_in.at(31) = 1;
    inputs.uart_rx.at(0) = 7;
    inputs.uart_rx.at(1) = 8;
    inputs.uart_rx.at(2) = 9;
    inputs.uart_rx_count = 3;
    inputs.adc_sample.at(0) = 100;
    return inputs;
}

struct Harness {
    std::shared_ptr<std::vector<PinOutputs>> seen = std::make_shared<std::vector<PinOutputs>>();
    std::int64_t physics_steps = 0;
    std::int64_t signal_steps = 0;
    std::vector<std::string> controller_states;
    std::vector<RecordedEvent> events;
    RunReport report;
    // Runtime counters read before the kernel, which owns the runtime, is destroyed.
    std::size_t ticks_run = 0;
    std::size_t inits = 0;
    bool frozen = false;
};

using InputsAt = std::function<PinInputs(SimTime)>;
using VoltageAt = std::function<double(SimTime)>;

// Physics counter, signal source (pin inputs and, with a voltage function, the "logic" rail), the controller party,
// and a probe logging the published pin outputs each step; runs `ticks` steps.
Harness run(std::unique_ptr<ControllerParty> controller, std::int64_t ticks, const InputsAt& inputs_at,
            const VoltageAt& voltage_at = {}, const NativeControllerRuntime* runtime = nullptr) {
    Harness harness;
    CoSimKernel kernel{RunConfig{}};
    auto physics = std::make_unique<TestParty>("physics", PartyRole::physics);
    TestParty* physics_view = physics.get();
    kernel.register_party(std::move(physics));
    auto source = std::make_unique<TestParty>("signals", PartyRole::sensors);
    TestParty* source_view = source.get();
    source->published_names = {"signals.pin_inputs"};
    if (voltage_at) {
        source->published_names.emplace_back("signals.rails");
    }
    source->write = [inputs_at, voltage_at](SimTime t, CouplingWriter& out) {
        out.set("signals.pin_inputs", mechsim::kernel::make_payload(inputs_at(t), mechsim::pins::pin_inputs_kind));
        if (voltage_at) {
            const std::vector<PowerRail> rails{PowerRail{"logic", voltage_at(t), true}};
            out.set("signals.rails", mechsim::kernel::make_payload(rails, mechsim::pins::power_rails_kind));
        }
    };
    kernel.register_party(std::move(source));
    kernel.register_party(std::move(controller));
    auto probe = std::make_unique<TestParty>("probe", PartyRole::other);
    probe->consumed_names = {"controller.pin_outputs"};
    probe->read = [seen = harness.seen](const CouplingReader& in) {
        seen->push_back(in.payload<PinOutputs>("controller.pin_outputs"));
    };
    kernel.register_party(std::move(probe));
    InMemoryRecorderSink sink;
    harness.report = kernel.run(EndCondition{Seconds(ticks, 1'000), {}}, sink);
    harness.physics_steps = physics_view->steps;
    harness.signal_steps = source_view->steps;
    if (runtime != nullptr) {
        harness.ticks_run = runtime->ticks_run();
        harness.inits = runtime->inits();
        harness.frozen = runtime->frozen();
    }
    for (const mechsim::kernel::TickRecord& row : sink.rows()) {
        harness.controller_states.push_back(row.controller_state);
        harness.events.insert(harness.events.end(), row.events.begin(), row.events.end());
    }
    return harness;
}

PinInputs constant_inputs(SimTime /*t*/) {
    return busy_inputs();
}

std::unique_ptr<NativeControllerRuntime> mirror_runtime(const std::string& work, double threshold_v) {
    mechsim::controller::NativeRuntimeConfig config = native_test::config(work);
    config.brownout_threshold_v = threshold_v;
    auto runtime = std::make_unique<NativeControllerRuntime>(config);
    runtime->load(FirmwareImage{std::string(native_test::mirror_app), 1'000});
    return runtime;
}

// Without a rail the caller resets before the run.
std::unique_ptr<ControllerParty> mirror_party(const std::string& work, ControllerPartyConfig config = {},
                                              NativeControllerRuntime** view = nullptr) {
    auto runtime = mirror_runtime(work, native_test::brownout_threshold_v);
    runtime->reset(native_test::logic_rail);
    if (view != nullptr) {
        *view = runtime.get();
    }
    return std::make_unique<ControllerParty>(std::move(runtime), std::move(config));
}

bool fault_event(const RecordedEvent& event, std::int64_t time, const std::string& detail) {
    return event.time.count() == time && event.source == "kernel" && event.kind == "fault" && event.detail == detail;
}

std::string fault_cause(const RunReport& report) {
    return report.fault.value_or(PartyFault("none", SimTime(), "")).cause();
}

}  // namespace

// ===== Freeze and slow-down ================================================
TEST_CASE("A scheduled freeze stops the firmware tick while physics and signals keep stepping",
          "[KER-021][CTL-011][TST-018]") {
    NativeControllerRuntime* runtime = nullptr;
    auto party = mirror_party("faults-freeze", {}, &runtime);
    party->schedule_freeze(SimTime(10), SimTime(60));
    const Harness h = run(std::move(party), 100, constant_inputs, {}, runtime);
    REQUIRE(h.report.outcome == RunOutcome::end_condition_met);

    // KER-021: the 1 kHz physics and signal parties step through the 50-tick freeze; only the firmware stops.
    CHECK(h.physics_steps == 100);
    CHECK(h.signal_steps == 100);
    CHECK(h.ticks_run == 50);
    REQUIRE(h.seen->size() == 100);
    // Step 9 is the tenth tick since init; steps 10 to 59 hold its levels with empty buffers; step 60 runs tick 11.
    CHECK(h.seen->at(9).state_code == 10);
    CHECK(h.seen->at(9).uart_tx_count == 3);
    CHECK(h.seen->at(9).event_count == 16);
    for (std::size_t t = 10; t < 60; ++t) {
        const PinOutputs& out = h.seen->at(t);
        CHECK(out.state_code == 10);
        CHECK(out.digital_out.at(0) == 1);
        CHECK(out.uart_tx_count == 0);
        CHECK(out.event_count == 0);
    }
    CHECK(h.seen->at(60).state_code == 11);
    CHECK(h.seen->at(60).uart_tx_count == 3);
    CHECK(h.seen->at(99).state_code == 50);
    CHECK_FALSE(h.frozen);

    // Start and end recorded on their ticks (rows are stamped at the step's end, the event at the step).
    REQUIRE(h.events.size() == 2);
    CHECK(fault_event(h.events[0], 10, "freeze start controller"));
    CHECK(fault_event(h.events[1], 60, "freeze end controller"));
}

TEST_CASE("Adjacent freeze windows keep the controller frozen across the boundary", "[KER-021][CTL-011]") {
    NativeControllerRuntime* runtime = nullptr;
    auto party = mirror_party("faults-freeze-adjacent", {}, &runtime);
    party->schedule_freeze(SimTime(20), SimTime(30));
    party->schedule_freeze(SimTime(5), SimTime(20));
    const Harness h = run(std::move(party), 40, constant_inputs, {}, runtime);
    REQUIRE(h.report.outcome == RunOutcome::end_condition_met);
    CHECK(h.ticks_run == 15);
    CHECK(h.seen->at(29).state_code == 5);
    CHECK(h.seen->at(30).state_code == 6);
    REQUIRE(h.events.size() == 4);
    CHECK(fault_event(h.events[0], 5, "freeze start controller"));
    CHECK(fault_event(h.events[1], 20, "freeze end controller"));
    CHECK(fault_event(h.events[2], 20, "freeze start controller"));
    CHECK(fault_event(h.events[3], 30, "freeze end controller"));
}

TEST_CASE("A freeze window running past the end of the run leaves the controller frozen", "[KER-021][CTL-011]") {
    NativeControllerRuntime* runtime = nullptr;
    auto party = mirror_party("faults-freeze-open", {}, &runtime);
    party->schedule_freeze(SimTime(3), SimTime(1'000));
    const Harness h = run(std::move(party), 10, constant_inputs, {}, runtime);
    REQUIRE(h.report.outcome == RunOutcome::end_condition_met);
    CHECK(h.ticks_run == 3);
    CHECK(h.frozen);
    REQUIRE(h.events.size() == 1);
    CHECK(fault_event(h.events[0], 3, "freeze start controller"));
}

TEST_CASE("A slow-down window ticks the firmware once per factor control periods", "[CTL-021]") {
    NativeControllerRuntime* runtime = nullptr;
    auto party = mirror_party("faults-slowdown", {}, &runtime);
    party->schedule_slowdown(SimTime(10), SimTime(22), 3);
    const Harness h = run(std::move(party), 30, constant_inputs, {}, runtime);
    REQUIRE(h.report.outcome == RunOutcome::end_condition_met);
    // 10 ticks before, ticks at 10, 13, 16, 19 inside the 12-step window, 8 ticks from 22 to 29.
    CHECK(h.ticks_run == 22);
    CHECK(h.physics_steps == 30);
    const std::vector<std::uint8_t> codes{10, 11, 11, 11, 12, 12, 12, 13, 13, 13, 14, 14, 14, 15};
    for (std::size_t i = 0; i < codes.size(); ++i) {
        const std::size_t t = 9 + i;
        CHECK(h.seen->at(t).state_code == codes[i]);
        CHECK(h.seen->at(t).digital_out.at(0) == 1);
        const bool ticked = t < 10 || t >= 22 || (t - 10) % 3 == 0;
        if (ticked) {
            CHECK(h.seen->at(t).uart_tx_count == 3);
            CHECK(h.seen->at(t).event_count == 16);
        } else {
            CHECK(h.seen->at(t).uart_tx_count == 0);
            CHECK(h.seen->at(t).event_count == 0);
        }
    }
    REQUIRE(h.events.size() == 2);
    CHECK(fault_event(h.events[0], 10, "slowdown start controller factor 3"));
    CHECK(fault_event(h.events[1], 22, "slowdown end controller"));
}

TEST_CASE("A slow-down window shorter than its factor ticks once", "[CTL-021]") {
    NativeControllerRuntime* runtime = nullptr;
    auto party = mirror_party("faults-slowdown-short", {}, &runtime);
    party->schedule_slowdown(SimTime(4), SimTime(6), 5);
    const Harness h = run(std::move(party), 8, constant_inputs, {}, runtime);
    REQUIRE(h.report.outcome == RunOutcome::end_condition_met);
    CHECK(h.ticks_run == 7);
    CHECK(h.seen->at(4).state_code == 5);
    CHECK(h.seen->at(5).state_code == 5);
    CHECK(h.seen->at(6).state_code == 6);
}

// ===== Schedule validation =================================================
TEST_CASE("Fault schedules are refused when malformed, overlapping or late", "[CTL-021][CTL-011][KER-021]") {
    auto party = std::make_unique<ControllerParty>(std::make_unique<NullControllerRuntime>(Rate(1'000)),
                                                   ControllerPartyConfig{});
    CHECK_THROWS_AS(party->schedule_slowdown(SimTime(0), SimTime(10), 1), KernelConfigError);
    CHECK_THROWS_AS(party->schedule_slowdown(SimTime(0), SimTime(10), 0), KernelConfigError);
    CHECK_THROWS_AS(party->schedule_slowdown(SimTime(0), SimTime(10), -2), KernelConfigError);
    CHECK_THROWS_AS(party->schedule_freeze(SimTime(5), SimTime(5)), KernelConfigError);
    CHECK_THROWS_AS(party->schedule_freeze(SimTime(5), SimTime(4)), KernelConfigError);
    CHECK_THROWS_AS(party->schedule_freeze(SimTime(-1), SimTime(4)), KernelConfigError);
    CHECK_THROWS_AS(party->schedule_slowdown(SimTime(-1), SimTime(4), 2), KernelConfigError);
    CHECK_NOTHROW(party->schedule_slowdown(SimTime(0), SimTime(10), 2));
    party->start(Rate(1'000));
    CHECK_THROWS_AS(party->schedule_freeze(SimTime(20), SimTime(30)), KernelConfigError);
    CHECK_THROWS_AS(party->schedule_slowdown(SimTime(20), SimTime(30), 2), KernelConfigError);

    const auto overlapping = [](const std::function<void(ControllerParty&)>& schedule) {
        auto runtime = std::make_unique<NullControllerRuntime>(Rate(1'000));
        runtime->load(FirmwareImage{"null", 1'000});
        runtime->reset(native_test::logic_rail);
        auto overlapped = std::make_unique<ControllerParty>(std::move(runtime), ControllerPartyConfig{});
        schedule(*overlapped);
        return run(std::move(overlapped), 5, constant_inputs);
    };
    const Harness freezes = overlapping([](ControllerParty& p) {
        p.schedule_freeze(SimTime(0), SimTime(10));
        p.schedule_freeze(SimTime(9), SimTime(12));
    });
    CHECK(freezes.report.outcome == RunOutcome::run_error);
    CHECK(fault_cause(freezes.report).find("freeze windows [0, 10) and [9, 12) overlap") != std::string::npos);
    const Harness slowdowns = overlapping([](ControllerParty& p) {
        p.schedule_slowdown(SimTime(3), SimTime(4), 2);
        p.schedule_slowdown(SimTime(0), SimTime(10), 2);
    });
    CHECK(slowdowns.report.outcome == RunOutcome::run_error);
    CHECK(fault_cause(slowdowns.report).find("slow-down windows [0, 10) and [3, 4) overlap") != std::string::npos);
    // A freeze inside a slow-down is two kinds, not an overlap.
    const Harness mixed = overlapping([](ControllerParty& p) {
        p.schedule_slowdown(SimTime(0), SimTime(10), 2);
        p.schedule_freeze(SimTime(1), SimTime(3));
    });
    CHECK(mixed.report.outcome == RunOutcome::end_condition_met);
}

TEST_CASE("A window between two of the controller's steps is a run error", "[CTL-021]") {
    auto runtime = std::make_unique<NullControllerRuntime>(Rate(500));
    runtime->load(FirmwareImage{"null", 500});
    runtime->reset(native_test::logic_rail);
    ControllerPartyConfig config;
    config.rate = Rate(500);
    auto party = std::make_unique<ControllerParty>(std::move(runtime), config);
    party->schedule_freeze(SimTime(3), SimTime(4));
    RunConfig run_config;
    run_config.control_rate = Rate(500);
    CoSimKernel kernel{run_config};
    kernel.register_party(std::make_unique<TestParty>("physics", PartyRole::physics));
    auto source = std::make_unique<TestParty>("signals", PartyRole::sensors);
    source->published_names = {"signals.pin_inputs"};
    source->write = [](SimTime t, CouplingWriter& out) {
        out.set("signals.pin_inputs", mechsim::kernel::make_payload(constant_inputs(t), mechsim::pins::pin_inputs_kind));
    };
    kernel.register_party(std::move(source));
    kernel.register_party(std::move(party));
    InMemoryRecorderSink sink;
    const RunReport report = kernel.run(EndCondition{Seconds(10, 1'000), {}}, sink);
    CHECK(report.outcome == RunOutcome::run_error);
    CHECK(fault_cause(report).find("freeze window [3, 4) holds none of its steps") != std::string::npos);
    // Refused at start(), before any step (KER-023).
    CHECK(report.fault.value_or(PartyFault("none", SimTime(-1), "")).time() == SimTime(0));
    CHECK(sink.rows().empty());
}

TEST_CASE("Fault windows checked at a nominal rate the kernel overrides fault the run at the first step",
          "[CTL-021][KER-023]") {
    auto runtime = std::make_unique<NullControllerRuntime>(Rate(500));
    runtime->load(FirmwareImage{"null", 500});
    runtime->reset(native_test::logic_rail);
    auto party = std::make_unique<ControllerParty>(std::move(runtime), ControllerPartyConfig{});
    party->schedule_slowdown(SimTime(3), SimTime(4), 2);
    RunConfig run_config;
    run_config.control_rate = Rate(500);
    CoSimKernel kernel{run_config};
    kernel.register_party(std::make_unique<TestParty>("physics", PartyRole::physics));
    auto source = std::make_unique<TestParty>("signals", PartyRole::sensors);
    source->published_names = {"signals.pin_inputs"};
    source->write = [](SimTime t, CouplingWriter& out) {
        out.set("signals.pin_inputs", mechsim::kernel::make_payload(constant_inputs(t), mechsim::pins::pin_inputs_kind));
    };
    kernel.register_party(std::move(source));
    kernel.register_party(std::move(party));
    InMemoryRecorderSink sink;
    const RunReport report = kernel.run(EndCondition{Seconds(10, 1'000), {}}, sink);
    CHECK(report.outcome == RunOutcome::run_error);
    CHECK(fault_cause(report).find("steps every 2 ticks") != std::string::npos);
    CHECK(report.fault.value_or(PartyFault("none", SimTime(-1), "")).party() == "controller");
}

// ===== Output latency ======================================================
TEST_CASE("Output latency delays the published pin outputs, events and state codes by whole control ticks",
          "[CTL-020]") {
    // digital_in[31] steps high at tick 5, so the firmware's digital_out[0] rises at its tick 5.
    const InputsAt step_input = [](SimTime t) {
        PinInputs inputs = busy_inputs();
        inputs.digital_in.at(31) = 0;
        if (t.count() >= 5) {
            inputs.digital_in.at(31) = 1;
        }
        return inputs;
    };
    for (const std::size_t latency : {std::size_t{1}, std::size_t{3}}) {
        ControllerPartyConfig config;
        config.latency_ticks = latency;
        const Harness h = run(mirror_party("faults-latency-" + std::to_string(latency), config), 12, step_input);
        REQUIRE(h.report.outcome == RunOutcome::end_condition_met);
        REQUIRE(h.seen->size() == 12);
        for (std::size_t t = 0; t < 12; ++t) {
            const PinOutputs& out = h.seen->at(t);
            if (t < latency) {
                CHECK(native_test::same_outputs(out, PinOutputs{}));
                CHECK(h.controller_states.at(t) == "0");
                continue;
            }
            const std::size_t produced_at = t - latency;
            CHECK(static_cast<std::size_t>(out.state_code) == produced_at + 1);
            CHECK(h.controller_states.at(t) == std::to_string(produced_at + 1));
            CHECK(out.event_count == 16);
            std::uint8_t level = 0;
            if (produced_at >= 5) {
                level = 1;
            }
            CHECK(out.digital_out.at(0) == level);
        }
        CHECK(h.seen->at(4 + latency).digital_out.at(0) == 0);
        CHECK(h.seen->at(5 + latency).digital_out.at(0) == 1);
    }
}

TEST_CASE("Latency 0 publishes exactly what the runtime produced, as before latency existed", "[CTL-020]") {
    ControllerPartyConfig explicit_zero;
    explicit_zero.latency_ticks = 0;
    const Harness defaulted = run(mirror_party("faults-latency-default"), 20, constant_inputs);
    const Harness zero = run(mirror_party("faults-latency-zero", explicit_zero), 20, constant_inputs);
    auto reference = mirror_runtime("faults-latency-reference", native_test::brownout_threshold_v);
    reference->reset(native_test::logic_rail);
    REQUIRE(defaulted.seen->size() == 20);
    REQUIRE(zero.seen->size() == 20);
    for (std::size_t t = 0; t < 20; ++t) {
        PinOutputs direct;
        reference->tick(busy_inputs(), direct);
        CHECK(native_test::same_outputs(defaulted.seen->at(t), direct));
        CHECK(native_test::same_outputs(zero.seen->at(t), direct));
        CHECK(defaulted.controller_states.at(t) == zero.controller_states.at(t));
    }
    CHECK(defaulted.events.empty());
    CHECK(zero.events.empty());
}

// ===== Brownout ============================================================
TEST_CASE("A rail drop below the chip's brownout threshold holds the controller in reset and restarts it",
          "[CTL-013][TST-017][SIG-022][CTL-012]") {
    // The threshold comes from NativeRuntimeConfig (the chip's brownout_threshold); 2.0 V is the placeholder chip's
    // value, below the runtime's 2.7 V default, so a 2.5 V drop shows the configured value is the one applied.
    constexpr double threshold_v = 2.0;
    const auto rail_run = [](const std::string& work, double dropped_v, NativeControllerRuntime** view) {
        auto runtime = mirror_runtime(work, threshold_v);
        *view = runtime.get();
        ControllerPartyConfig config;
        config.rail = "logic";
        auto party = std::make_unique<ControllerParty>(std::move(runtime), config);
        const VoltageAt voltage = [dropped_v](SimTime t) {
            if (t.count() >= 20 && t.count() < 50) {
                return dropped_v;
            }
            return 3.3;
        };
        return run(std::move(party), 70, constant_inputs, voltage, *view);
    };

    NativeControllerRuntime* runtime = nullptr;
    const Harness below = rail_run("faults-brownout-below", 1.5, &runtime);
    REQUIRE(below.report.outcome == RunOutcome::end_condition_met);
    CHECK(below.seen->at(19).state_code == 20);
    CHECK(below.seen->at(19).fault_code == 1);
    for (std::size_t t = 20; t < 50; ++t) {
        CHECK(native_test::same_outputs(below.seen->at(t), PinOutputs{}));
    }
    // Recovery opens a fresh copy: the tick counter restarts and the copy has seen one init.
    CHECK(below.seen->at(50).state_code == 1);
    CHECK(below.seen->at(50).fault_code == 1);
    CHECK(below.seen->at(50).digital_out.at(0) == 1);
    CHECK(below.seen->at(69).state_code == 20);
    CHECK(below.inits == 2);
    CHECK(below.ticks_run == 40);
    CHECK(below.physics_steps == 70);

    for (const double dropped_v : {2.5, threshold_v}) {
        NativeControllerRuntime* steady = nullptr;
        const Harness above = rail_run("faults-brownout-above", dropped_v, &steady);
        REQUIRE(above.report.outcome == RunOutcome::end_condition_met);
        CHECK(above.inits == 1);
        CHECK(above.ticks_run == 70);
        for (std::size_t t = 0; t < 70; ++t) {
            CHECK(static_cast<std::size_t>(above.seen->at(t).state_code) == t + 1);
            CHECK(above.seen->at(t).fault_code == 1);
        }
    }
}

// ===== Bus deliveries across freeze, slow-down, reset and brownout ==========
// ADR 0018 "Reset, brownout, freeze, slow-down" (CTL-026). The mirror firmware returns each reply it receives as a
// request with the reply's tag, then each refused tag as a request on bus 0xFF, then a frame read of 26 on every
// channel whose read-done flag it saw, so the probe's outputs at step t show what the firmware received at step t.
namespace {

PinInputs with_reply(std::uint16_t tag) {
    PinInputs inputs;
    inputs.bus_reply_count = 1;
    inputs.bus_reply.at(0).tag = tag;
    inputs.bus_reply.at(0).bus = 0;
    inputs.bus_reply.at(0).device = 0x6A;
    return inputs;
}

std::vector<std::uint16_t> request_tags(const PinOutputs& outputs) {
    std::vector<std::uint16_t> tags;
    for (std::size_t index = 0; index < outputs.bus_request_count; ++index) {
        tags.push_back(outputs.bus_request.at(index).tag);
    }
    return tags;
}

std::vector<std::string> bus_events(const Harness& h) {
    std::vector<std::string> details;
    for (const RecordedEvent& event : h.events) {
        if (event.kind == "bus_dropped") {
            CHECK(event.source == "controller");
            details.push_back(std::to_string(event.time.count()) + " " + event.detail);
        }
    }
    return details;
}

}  // namespace

TEST_CASE("Bus replies, refusals and frame read-done wait through a freeze and arrive at the next tick in order",
          "[CTL-026][CTL-011]") {
    NativeControllerRuntime* runtime = nullptr;
    auto party = mirror_party("faults-bus-freeze", {}, &runtime);
    party->schedule_freeze(SimTime(10), SimTime(20));
    const InputsAt inputs_at = [](SimTime t) {
        PinInputs inputs;
        if (t.count() == 4 || t.count() == 12 || t.count() == 20) {
            inputs = with_reply(static_cast<std::uint16_t>(t.count()));
        }
        if (t.count() == 15) {
            inputs = with_reply(15);
            inputs.bus_refused_count = 1;
            inputs.bus_refused_tag.at(0) = 99;
        }
        if (t.count() == 17) {
            inputs.frame_read_done.at(1) = 1;
        }
        return inputs;
    };
    const Harness h = run(std::move(party), 25, inputs_at, {}, runtime);
    REQUIRE(h.report.outcome == RunOutcome::end_condition_met);
    CHECK(request_tags(h.seen->at(4)) == std::vector<std::uint16_t>{4});
    for (std::size_t t = 10; t < 20; ++t) {
        CHECK(h.seen->at(t).bus_request_count == 0);
        CHECK(h.seen->at(t).frame_read == std::array<std::uint8_t, 4>{});
    }
    // Completion order: the two waiting replies, then this tick's, then the refusal.
    CHECK(request_tags(h.seen->at(20)) == std::vector<std::uint16_t>{12, 15, 20, 99});
    CHECK(h.seen->at(20).bus_request.at(3).bus == 0xFF);
    CHECK(h.seen->at(20).frame_read == std::array<std::uint8_t, 4>{0, 26, 0, 0});
    CHECK(h.seen->at(21).bus_request_count == 0);
    CHECK(h.seen->at(21).frame_read == std::array<std::uint8_t, 4>{});
    CHECK(bus_events(h).empty());
}

TEST_CASE("Bus replies on skipped slow-down steps arrive at the next tick that runs", "[CTL-026][CTL-021]") {
    NativeControllerRuntime* runtime = nullptr;
    auto party = mirror_party("faults-bus-slowdown", {}, &runtime);
    // Window [2, 11) with factor 3 ticks at steps 2, 5 and 8; 3, 4, 6, 7, 9 and 10 are skipped; 11 runs again.
    party->schedule_slowdown(SimTime(2), SimTime(11), 3);
    const InputsAt inputs_at = [](SimTime t) {
        if (t.count() == 3 || t.count() == 4 || t.count() == 9) {
            return with_reply(static_cast<std::uint16_t>(t.count()));
        }
        return PinInputs{};
    };
    const Harness h = run(std::move(party), 14, inputs_at, {}, runtime);
    REQUIRE(h.report.outcome == RunOutcome::end_condition_met);
    CHECK(h.seen->at(3).bus_request_count == 0);
    CHECK(h.seen->at(4).bus_request_count == 0);
    CHECK(request_tags(h.seen->at(5)) == std::vector<std::uint16_t>{3, 4});
    CHECK(h.seen->at(9).bus_request_count == 0);
    CHECK(h.seen->at(10).bus_request_count == 0);
    CHECK(request_tags(h.seen->at(11)) == std::vector<std::uint16_t>{9});
    CHECK(bus_events(h).empty());
}

TEST_CASE("A brownout drops the waiting and arriving deliveries as events and counts the peripheral epoch",
          "[CTL-026][CTL-013]") {
    constexpr double threshold_v = 2.0;
    auto runtime = mirror_runtime("faults-bus-brownout", threshold_v);
    NativeControllerRuntime* view = runtime.get();
    ControllerPartyConfig config;
    config.rail = "logic";
    auto party = std::make_unique<ControllerParty>(std::move(runtime), config);
    party->schedule_freeze(SimTime(17), SimTime(22));
    const VoltageAt voltage = [](SimTime t) {
        if (t.count() >= 20 && t.count() < 30) {
            return 1.5;
        }
        return 3.3;
    };
    const InputsAt inputs_at = [](SimTime t) {
        PinInputs inputs;
        if (t.count() == 15 || t.count() == 18 || t.count() == 25 || t.count() == 30) {
            inputs = with_reply(static_cast<std::uint16_t>(t.count()));
        }
        if (t.count() == 26) {
            inputs.bus_refused_count = 1;
            inputs.bus_refused_tag.at(0) = 26;
            inputs.bus_refused_bus.at(0) = 2;
            inputs.bus_refused_device.at(0) = 5;
        }
        if (t.count() == 27) {
            inputs.frame_read_done.at(0) = 1;
        }
        return inputs;
    };
    const Harness h = run(std::move(party), 35, inputs_at, voltage, view);
    REQUIRE(h.report.outcome == RunOutcome::end_condition_met);
    using Cause = mechsim::pins::PeripheralResetCause;
    CHECK(h.seen->at(0).peripheral_epoch == 1);
    CHECK(h.seen->at(0).peripheral_reset_cause == Cause::reset);
    CHECK(h.seen->at(19).peripheral_epoch == 1);
    CHECK(h.seen->at(20).peripheral_epoch == 2);
    CHECK(h.seen->at(20).peripheral_reset_cause == Cause::brownout);
    CHECK(h.seen->at(34).peripheral_epoch == 2);
    CHECK(request_tags(h.seen->at(15)) == std::vector<std::uint16_t>{15});
    // The reply waiting from the freeze never reaches the restarted firmware; a delivery after recovery does.
    for (std::size_t t = 20; t < 30; ++t) {
        CHECK(h.seen->at(t).bus_request_count == 0);
    }
    CHECK(request_tags(h.seen->at(30)) == std::vector<std::uint16_t>{30});
    CHECK(bus_events(h) == std::vector<std::string>{
                               "20 dropped reply bus 0 device 106 tag 18 cause brownout",
                               "25 dropped reply bus 0 device 106 tag 25 cause brownout",
                               "26 dropped refusal bus 2 device 5 tag 26 cause brownout",
                               "27 dropped frame read channel 0 cause brownout",
                           });
}

TEST_CASE("A controller held at its first reset drops deliveries with cause reset; recovery keeps the epoch",
          "[CTL-026][CTL-012]") {
    auto runtime = mirror_runtime("faults-bus-reset", 2.0);
    NativeControllerRuntime* view = runtime.get();
    ControllerPartyConfig config;
    config.rail = "logic";
    auto party = std::make_unique<ControllerParty>(std::move(runtime), config);
    const VoltageAt voltage = [](SimTime t) {
        if (t.count() < 5) {
            return 1.0;
        }
        return 3.3;
    };
    const InputsAt inputs_at = [](SimTime t) {
        if (t.count() == 2 || t.count() == 6) {
            return with_reply(static_cast<std::uint16_t>(t.count()));
        }
        return PinInputs{};
    };
    const Harness h = run(std::move(party), 8, inputs_at, voltage, view);
    REQUIRE(h.report.outcome == RunOutcome::end_condition_met);
    CHECK(h.seen->at(2).bus_request_count == 0);
    CHECK(request_tags(h.seen->at(6)) == std::vector<std::uint16_t>{6});
    CHECK(h.seen->at(7).peripheral_epoch == 1);
    CHECK(bus_events(h) == std::vector<std::string>{"2 dropped reply bus 0 device 106 tag 2 cause reset"});
}

TEST_CASE("More than eight deliveries waiting for one tick break the capacity invariant and end the run",
          "[CTL-026]") {
    NativeControllerRuntime* runtime = nullptr;
    auto party = mirror_party("faults-bus-capacity", {}, &runtime);
    party->schedule_freeze(SimTime(1), SimTime(5));
    const InputsAt inputs_at = [](SimTime t) {
        PinInputs inputs;
        if (t.count() == 2) {
            inputs.bus_reply_count = 5;
        }
        if (t.count() == 3) {
            inputs.bus_reply_count = 4;
        }
        return inputs;
    };
    const Harness h = run(std::move(party), 6, inputs_at, {}, runtime);
    CHECK(h.report.outcome == RunOutcome::run_error);
    CHECK(fault_cause(h.report).find("capacity invariant") != std::string::npos);
}

// ===== Kernel time in a runtime's error (CTL-019) ===========================
namespace {

// Counts the periods it runs, as an emulator's virtual time does: none while frozen (ticked, held levels), none while
// held in brownout (below 2 V) and none on a slow-down's skipped steps (not ticked); fails on the `fail_at`-th period, naming its own count.
class CountingRuntime final : public mechsim::controller::ControllerRuntime {
public:
    explicit CountingRuntime(std::size_t fail_at) : fail_at_(fail_at) {}

    void load(const FirmwareImage& /*firmware*/) override {}
    void reset(const PowerRail& /*rail*/) override {}
    void tick(const PinInputs& /*inputs*/, PinOutputs& outputs) override {
        outputs = PinOutputs{};
        if (frozen_ || held_) {
            return;
        }
        ++periods_;
        if (periods_ == fail_at_) {
            throw mechsim::controller::ControllerError("emulator lost after " + std::to_string(periods_) +
                                                       " periods of its own time");
        }
    }
    void freeze(bool frozen) override { frozen_ = frozen; }
    void brownout(double voltage) override { held_ = voltage < 2.0; }
    [[nodiscard]] bool held_in_reset() const noexcept override { return held_; }

private:
    std::size_t fail_at_;
    std::size_t periods_ = 0;
    bool frozen_ = false;
    bool held_ = false;
};

}  // namespace

TEST_CASE("A runtime's error carries the kernel's time, not the runtime's own", "[CTL-019]") {
    // At 1 kHz the base tick is the control tick. The runtime's periods are the steps outside the freeze [2, 7) and
    // the slow-down's ticked steps in [10, 20) (its first, then every second): 0, 1, 7, 8, 9, 10, 12, 14, so its 8th
    // period is step 14, 0.014 s of kernel time against 8 ms of its own.
    auto party = std::make_unique<ControllerParty>(std::make_unique<CountingRuntime>(8), ControllerPartyConfig{});
    party->schedule_freeze(SimTime(2), SimTime(7));
    party->schedule_slowdown(SimTime(10), SimTime(20), 2);
    const Harness h = run(std::move(party), 30, constant_inputs);
    REQUIRE(h.report.outcome == RunOutcome::run_error);
    const std::string cause = fault_cause(h.report);
    CHECK(cause.find("controller party 'controller' at kernel time 0.014 s, tick 14: ") == 0);
    CHECK(cause.find("emulator lost after 8 periods of its own time") != std::string::npos);
    REQUIRE(h.report.fault.has_value());
    CHECK(h.report.fault.value_or(PartyFault("none", SimTime(), "")).time() == SimTime(14));
}

TEST_CASE("A runtime's error at the first step names kernel time 0", "[CTL-019]") {
    auto party = std::make_unique<ControllerParty>(std::make_unique<CountingRuntime>(1), ControllerPartyConfig{});
    const Harness h = run(std::move(party), 5, constant_inputs);
    REQUIRE(h.report.outcome == RunOutcome::run_error);
    CHECK(fault_cause(h.report).find("controller party 'controller' at kernel time 0 s, tick 0: ") == 0);
}

TEST_CASE("A runtime's error after a brownout hold carries the kernel's time", "[CTL-019]") {
    // The rail is at 1.5 V over [3, 9): held, no periods. Periods at steps 0, 1, 2, 9, 10: the 5th is step 10.
    ControllerPartyConfig config;
    config.rail = "logic";
    auto party = std::make_unique<ControllerParty>(std::make_unique<CountingRuntime>(5), config);
    const VoltageAt voltage = [](SimTime t) {
        if (t.count() >= 3 && t.count() < 9) {
            return 1.5;
        }
        return 3.3;
    };
    const Harness h = run(std::move(party), 20, constant_inputs, voltage);
    REQUIRE(h.report.outcome == RunOutcome::run_error);
    const std::string cause = fault_cause(h.report);
    CHECK(cause.find("controller party 'controller' at kernel time 0.01 s, tick 10: ") == 0);
    CHECK(cause.find("after 5 periods of its own time") != std::string::npos);
}
