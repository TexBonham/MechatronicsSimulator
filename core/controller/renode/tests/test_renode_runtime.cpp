#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_exception.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <sys/wait.h>

#include <array>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <latch>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "mechsim/controller/renode_controller_runtime.hpp"
#include "mechsim/signals/component_base.hpp"
#include "callback_table.hpp"
#include "step_tally.hpp"

namespace fs = std::filesystem;
using Catch::Matchers::ContainsSubstring;
using mechsim::controller::ChannelAssignment;
using mechsim::controller::ControllerConfigError;
using mechsim::controller::ControllerError;
using mechsim::controller::FirmwareImage;
using mechsim::controller::PinInputs;
using mechsim::controller::PinOutputs;
using mechsim::controller::PinSlot;
using mechsim::controller::RenodeBusTarget;
using mechsim::controller::RenodeControllerRuntime;
using mechsim::controller::RenodeFrameSource;
using mechsim::controller::RenodePinHandle;
using mechsim::controller::RenodeRuntimeConfig;

namespace {

const fs::path source_root{MECHSIM_TEST_SOURCE_ROOT};
const fs::path work_root{MECHSIM_TEST_RENODE_WORK};
const fs::path chip_dir = source_root / "chips" / "stm32h7";
constexpr std::uint32_t tick_hz = 1000;
constexpr std::uint8_t stub_not_homed = 1;  // firmware/app/main_tick.c: NOT_HOMED until READY_TICKS (10) ticks
constexpr std::uint8_t stub_ready = 2;
constexpr std::uint32_t stub_ready_ticks = 10;
constexpr std::uint8_t stub_tick_event = 1;

fs::path renode_path() {
    const char* path = std::getenv("MECHSIM_RENODE_PATH");
    if (path == nullptr) {
        return {};
    }
    return {path};
}

// The reference stub's target image, built by the firmware's stm32h7 preset (its flags of record, ruling 14).
fs::path stub_elf() {
    const char* path = std::getenv("MECHSIM_RENODE_TEST_ELF");
    if (path != nullptr) {
        return {path};
    }
    return source_root / "firmware" / "build" / "stm32h7" / "mechsim_fw_app.elf";
}

RenodeRuntimeConfig base_config(const std::string& work) {
    RenodeRuntimeConfig config;
    config.control_rate = mechsim::kernel::Rate(tick_hz);
    config.renode_path = renode_path();
    config.pinned_build = mechsim::controller::read_renode_lock(source_root / "tools" / "renode.lock").build;
    config.work_dir = work_root / work;
    config.platform_description = chip_dir / "stm32h7_renode_reference_platform.repl";
    config.platform_overlay = chip_dir / "mechsim_overlay.repl";
    config.peripheral_models = {chip_dir / "models" / "MechsimI2CTarget.cs", chip_dir / "models" / "MechsimHX711.cs"};
    for (const char* name : {"veml7700", "iis2mdc", "tmp108", "lps25hb", "lsm6dso"}) {
        config.unregister_peripherals.push_back(std::string("sysbus.i2c1.") + name);
    }
    config.machine_name = "h7";
    config.vector_table_offset = 0x08000000U;
    config.quantum_us = 100;
    config.startup_limit_periods = 5;
    config.run_seed = 42;
    config.brownout_threshold_v = 1.58;
    config.channels.add(ChannelAssignment{"heartbeat", PinSlot::digital_out, 0});
    config.channels.add(ChannelAssignment{"button", PinSlot::digital_in, 0});
    config.pins.push_back(RenodePinHandle{PinSlot::digital_out, 0, "gpioPortJ", 0});
    config.pins.push_back(RenodePinHandle{PinSlot::digital_in, 0, "gpioPortF", 0});
    return config;
}

// MECHSIM_REQUIRE_RENODE=1 (the emulated CI job, which installs Renode and builds the images) turns every skip below
// into a failure, so that job cannot pass on skipped Renode tests.
void skip_or_fail(const std::string& reason) {
    const char* require = std::getenv("MECHSIM_REQUIRE_RENODE");
    if (require != nullptr && std::string(require) == "1") {
        FAIL("MECHSIM_REQUIRE_RENODE=1 and " + reason);
    }
    SKIP(reason);
}

// Skips with one reason when the run has no Renode or no target image (the emulated CI job sets both). Called as a
// statement: a SKIP inside an assertion macro is a failure under CATCH_CONFIG_FAST_COMPILE.
void skip_without_renode() {
    if (renode_path().empty()) {
        skip_or_fail("MECHSIM_RENODE_PATH is not set: the Renode tests run in the emulated job");
    }
    if (!fs::is_regular_file(stub_elf())) {
        skip_or_fail("no stm32h7 target image at " + stub_elf().string() + ": build the firmware's stm32h7 preset");
    }
}

mechsim::pins::PowerRail live_rail() {
    return mechsim::pins::PowerRail{"logic", 3.3, true};
}

// The stub's published outputs after its n-th tick, n from 1.
void check_stub_tick(const PinOutputs& outputs, std::uint32_t n) {
    std::uint8_t state = stub_not_homed;
    if (n >= stub_ready_ticks) {
        state = stub_ready;
    }
    CHECK(outputs.state_code == state);
    CHECK(outputs.digital_out[0] == static_cast<std::uint8_t>(n % 2U));
    REQUIRE(outputs.event_count == 1);
    CHECK(outputs.event_log[0].code == stub_tick_event);
    CHECK(outputs.event_log[0].arg == static_cast<std::uint16_t>(n));
}

}  // namespace

// ===== Without Renode ===================================================================================================

TEST_CASE("the lock file names the pinned release", "[CTL-016]") {
    const auto lock = mechsim::controller::read_renode_lock(source_root / "tools" / "renode.lock");
    CHECK(lock.version == "1.17.1");
    CHECK(lock.build == "1.17.1+20261123gite91f8232b");
    fs::create_directories(work_root);
    const fs::path partial = work_root / "partial.lock";
    std::ofstream(partial) << "# no build\nversion = \"1.17.1\"\n";
    CHECK_THROWS_WITH(mechsim::controller::read_renode_lock(partial), ContainsSubstring("has no build"));
    CHECK_THROWS_AS(mechsim::controller::read_renode_lock(work_root / "missing.lock"), ControllerConfigError);
}

TEST_CASE("a missing, non-executable or other-version Renode is refused by name at load", "[CTL-016][CTL-027]") {
    fs::create_directories(work_root);
    RenodeRuntimeConfig config = base_config("version");
    const FirmwareImage image{stub_elf().string(), tick_hz};

    config.renode_path = work_root / "no-such-renode";
    {
        RenodeControllerRuntime runtime(config);
        CHECK_THROWS_WITH(runtime.load(image), ContainsSubstring("no Renode binary at " + config.renode_path.string()));
    }
    const fs::path plain = work_root / "not-executable";
    std::ofstream(plain) << "#!/bin/sh\n";
    fs::permissions(plain, fs::perms::owner_read | fs::perms::owner_write);
    config.renode_path = plain;
    {
        RenodeControllerRuntime runtime(config);
        CHECK_THROWS_WITH(runtime.load(image), ContainsSubstring("is not executable"));
    }
    const fs::path other = work_root / "other-renode";
    std::ofstream(other) << "#!/bin/sh\necho 'Renode v1.16.0'\necho '  build: 1.16.0+20250101git0'\n";
    fs::permissions(other, fs::perms::owner_all);
    config.renode_path = other;
    {
        RenodeControllerRuntime runtime(config);
        CHECK_THROWS_WITH(runtime.load(image), ContainsSubstring("is build 1.16.0+20250101git0") &&
                                                   ContainsSubstring("the pinned build is 1.17.1+20261123gite91f8232b") &&
                                                   ContainsSubstring(other.string()));
    }
}

TEST_CASE("the configuration is checked before Renode starts", "[CTL-008][CTL-009][CTL-032]") {
    const FirmwareImage image{stub_elf().string(), tick_hz};
    SECTION("quantum above T/10") {
        RenodeRuntimeConfig config = base_config("config");
        config.quantum_us = 200;
        RenodeControllerRuntime runtime(config);
        CHECK_THROWS_WITH(runtime.load(image), ContainsSubstring("at most T/10"));
    }
    SECTION("quantum not dividing T") {
        RenodeRuntimeConfig config = base_config("config");
        config.quantum_us = 30;
        RenodeControllerRuntime runtime(config);
        CHECK_THROWS_WITH(runtime.load(image), ContainsSubstring("divide the period"));
    }
    SECTION("quantum zero") {
        RenodeRuntimeConfig config = base_config("config");
        config.quantum_us = 0;
        RenodeControllerRuntime runtime(config);
        CHECK_THROWS_AS(runtime.load(image), ControllerConfigError);
    }
    SECTION("no brownout threshold") {
        RenodeRuntimeConfig config = base_config("config");
        config.brownout_threshold_v.reset();
        RenodeControllerRuntime runtime(config);
        CHECK_THROWS_WITH(runtime.load(image), ContainsSubstring("brownout threshold"));
    }
    SECTION("a bound channel with no Renode handle") {
        RenodeRuntimeConfig config = base_config("config");
        config.channels.add(ChannelAssignment{"limit", PinSlot::digital_in, 3});
        RenodeControllerRuntime runtime(config);
        CHECK_THROWS_WITH(runtime.load(image), ContainsSubstring("signal limit on digital_in channel 3 has no Renode"));
    }
    SECTION("an encoder with one line") {
        RenodeRuntimeConfig config = base_config("config");
        config.channels.add(ChannelAssignment{"encoder_a", PinSlot::counter_delta, 0});
        config.pins.push_back(RenodePinHandle{PinSlot::counter_delta, 0, "gpioPortA", 15});
        RenodeControllerRuntime runtime(config);
        CHECK_THROWS_WITH(runtime.load(image), ContainsSubstring("needs the encoder's A and B lines, 1 Renode handle"));
    }
    SECTION("a handle beyond its slot") {
        RenodeRuntimeConfig config = base_config("config");
        config.pins.push_back(RenodePinHandle{PinSlot::digital_in, 32, "gpioPortF", 0});
        RenodeControllerRuntime runtime(config);
        CHECK_THROWS_WITH(runtime.load(image), ContainsSubstring("beyond the slot"));
    }
    SECTION("a platform path a Renode script cannot carry") {
        RenodeRuntimeConfig config = base_config("config");
        config.work_dir = work_root / "with space";
        RenodeControllerRuntime runtime(config);
        CHECK_THROWS_WITH(runtime.load(image), ContainsSubstring("whitespace or a quote"));
    }
    SECTION("the firmware's tick rate differs from the control rate") {
        const RenodeRuntimeConfig config = base_config("config");
        RenodeControllerRuntime runtime(config);
        CHECK_THROWS_WITH(runtime.load(FirmwareImage{stub_elf().string(), 500}), ContainsSubstring("built for 500 Hz"));
    }
    SECTION("tick and reset before load") {
        RenodeControllerRuntime runtime(base_config("config"));
        PinOutputs outputs;
        CHECK_THROWS_AS(runtime.reset(live_rail()), ControllerError);
        CHECK_THROWS_AS(runtime.tick(PinInputs{}, outputs), ControllerError);
    }
}

TEST_CASE("ELF symbols locate the board layer's blocks", "[FW-037][CTL-028]") {
    fs::create_directories(work_root);
    const fs::path text = work_root / "not-an-elf";
    std::ofstream(text) << "plain text, long enough to hold an ELF header if it were one: 0123456789012345678901\n";
    CHECK_THROWS_WITH(mechsim::controller::elf_symbol_address(text, "x"), ContainsSubstring("no ELF magic"));
    CHECK_THROWS_AS(mechsim::controller::elf_symbol_address(work_root / "missing.elf", "x"), ControllerConfigError);
    if (!fs::is_regular_file(stub_elf())) {
        skip_or_fail("no stm32h7 target image at " + stub_elf().string());
    }
    CHECK(mechsim::controller::elf_symbol_address(stub_elf(), "mechsim_board_debug") == 0x20000000U);
    CHECK(mechsim::controller::elf_symbol_address(stub_elf(), "mechsim_board_constants") == 0x08000400U);
    CHECK_FALSE(mechsim::controller::elf_symbol_address(stub_elf(), "no_such_symbol").has_value());
}

// ===== With Renode ======================================================================================================

TEST_CASE("lockstep: one period of virtual time and one firmware tick per kernel tick", "[CTL-008][CTL-016][CTL-018][CTL-028][CTL-029][CTL-030][CTL-038][FW-034][FW-037]") {
    skip_without_renode();
    RenodeControllerRuntime runtime(base_config("lockstep"));
    runtime.load(FirmwareImage{stub_elf().string(), tick_hz});
    std::ifstream script(runtime.session_dir() / "start.resc");
    std::string first_line;
    std::getline(script, first_line);
    CHECK(first_line == "emulation SetSeed " + std::to_string(runtime.renode_seed()));
    CHECK_THAT(runtime.session_dir().string(), ContainsSubstring("renode-controller"));
    const std::uint64_t start_us = runtime.virtual_time_us();
    CHECK(runtime.worst_tick().tick_cycles == 0);
    CHECK(runtime.worst_tick().burst_period == 0);
    {
        // Brief M5-K5c: written at load, so a run that ends before any tick still has the file, with zeros.
        const std::ifstream zeros(runtime.session_dir() / "worst-tick.txt");
        std::stringstream text;
        text << zeros.rdbuf();
        CHECK(text.str() == "tick_cycles 0\ntick_period 0\nburst_end_cycles 0\nburst_period 0\n");
    }
    runtime.reset(live_rail());
    PinOutputs outputs;
    for (std::uint32_t n = 1; n <= 30; ++n) {
        runtime.tick(PinInputs{}, outputs);
        CHECK(runtime.virtual_time_us() - start_us == std::uint64_t{1000} * n);
        CHECK(runtime.armed());
        CHECK(runtime.firmware_ticks() == n);
        check_stub_tick(outputs, n);
    }
    CHECK(runtime.periods_run() == 30);
    // Brief M4-K4d: the largest cycle counts read, each with its period, inside the board layer's bounds.
    const mechsim::controller::RenodeWorstTick worst = runtime.worst_tick();
    CHECK(worst.tick_cycles > 0);
    CHECK(worst.tick_cycles <= 6400);
    CHECK(worst.tick_period >= 1);
    CHECK(worst.tick_period <= 30);
    CHECK(worst.burst_end_cycles >= worst.tick_cycles);
    CHECK(worst.burst_end_cycles <= 19200);
    CHECK(worst.burst_period >= 1);
    CHECK(worst.burst_period <= 30);
    const std::ifstream file(runtime.session_dir() / "worst-tick.txt");
    std::stringstream text;
    text << file.rdbuf();
    CHECK(text.str() == "tick_cycles " + std::to_string(worst.tick_cycles) + "\ntick_period " +
                            std::to_string(worst.tick_period) + "\nburst_end_cycles " +
                            std::to_string(worst.burst_end_cycles) + "\nburst_period " +
                            std::to_string(worst.burst_period) + "\n");
}

// Brief M5-K5c (K4d's review): the measurement file serves callers without the runtime, so a write that fails ends no
// run. A non-empty directory in the file's place fails every write and survives the removal.
TEST_CASE("a worst-tick file that cannot be written is reported once and ends no run", "[CTL-038]") {
    skip_without_renode();
    RenodeControllerRuntime runtime(base_config("worst-unwritable"));
    runtime.load(FirmwareImage{stub_elf().string(), tick_hz});
    const fs::path path = runtime.session_dir() / "worst-tick.txt";
    REQUIRE(fs::remove(path));
    REQUIRE(fs::create_directory(path));
    std::ofstream(path / "keep") << "x";
    const std::stringstream errors;
    std::streambuf* const saved = std::cerr.rdbuf(errors.rdbuf());
    runtime.reset(live_rail());
    PinOutputs outputs;
    bool ran = true;
    try {
        for (std::uint32_t n = 1; n <= 30; ++n) {
            runtime.tick(PinInputs{}, outputs);
        }
    } catch (const ControllerError&) {
        ran = false;
    }
    std::cerr.rdbuf(saved);
    CHECK(ran);
    CHECK(runtime.periods_run() == 30);
    CHECK(runtime.firmware_ticks() == 30);
    CHECK(runtime.worst_tick().tick_cycles > 0);
    CHECK(runtime.worst_tick().tick_period >= 1);
    const std::string report = "emulated controller: cannot write " + path.string() +
                               "; the run goes on and worst_tick() keeps the values\n";
    CHECK(errors.str() == report);
    CHECK(fs::is_directory(path));
}

// CTL-010 (ADR 0011, C3: interrupt semantics exist only in emulated mode): each SysTick expiry enters the image's
// handler, which counts it in the debug block as a tick or, before init has completed, a skipped expiry (FW-034). With
// the first expiry half a period after reset and one period between expiries, the count equals the periods run since
// load and again since a machine reset; a first expiry a whole period late, or one more skipped, is off by one. The
// runtime refuses a tick before its first reset(), and that first reset() after load() is the cold start: no machine
// reset and no run_for, so virtual time and the periods run stay zero across it and the first pass counts from load.
TEST_CASE("the image's SysTick handler runs once per period, from load and after a reset", "[CTL-010][FW-034]") {
    skip_without_renode();
    RenodeControllerRuntime runtime(base_config("systick"));
    runtime.load(FirmwareImage{stub_elf().string(), tick_hz});
    CHECK(runtime.firmware_skipped_ticks() == 0);
    CHECK(runtime.virtual_time_us() == 0);
    PinOutputs outputs;
    for (std::uint64_t restart = 0; restart < 2; ++restart) {
        runtime.reset(live_rail());
        if (restart == 0) {
            CHECK(runtime.virtual_time_us() == 0);
            CHECK(runtime.periods_run() == 0);
        } else {
            CHECK(runtime.virtual_time_us() >= 20000U);
        }
        for (std::uint32_t n = 1; n <= 20; ++n) {
            runtime.tick(PinInputs{}, outputs);
            CHECK(runtime.firmware_ticks() + runtime.firmware_skipped_ticks() == n);
            CHECK(runtime.firmware_ticks() >= 1);
        }
        CHECK(runtime.periods_run() == 20 * (restart + 1));
    }
}

TEST_CASE("freeze advances no virtual time and publishes held levels", "[CTL-008][CTL-011]") {
    skip_without_renode();
    RenodeControllerRuntime runtime(base_config("freeze"));
    runtime.load(FirmwareImage{stub_elf().string(), tick_hz});
    runtime.reset(live_rail());
    PinOutputs outputs;
    for (std::uint32_t n = 1; n <= 3; ++n) {
        runtime.tick(PinInputs{}, outputs);
    }
    const std::uint64_t frozen_at = runtime.virtual_time_us();
    runtime.freeze(true);
    for (int i = 0; i < 4; ++i) {
        runtime.tick(PinInputs{}, outputs);
        CHECK(runtime.virtual_time_us() == frozen_at);
        CHECK(outputs.digital_out[0] == 1);
        CHECK(outputs.event_count == 0);
        CHECK(outputs.state_code == stub_not_homed);
    }
    runtime.freeze(false);
    runtime.tick(PinInputs{}, outputs);
    CHECK(runtime.virtual_time_us() == frozen_at + 1000U);
    CHECK(runtime.firmware_ticks() == 4);
    check_stub_tick(outputs, 4);
}

TEST_CASE("reset and brownout restart the firmware without moving virtual time back", "[CTL-008][CTL-012][CTL-013][CTL-029][CTL-030]") {
    skip_without_renode();
    RenodeControllerRuntime runtime(base_config("reset"));
    runtime.load(FirmwareImage{stub_elf().string(), tick_hz});
    runtime.reset(live_rail());
    PinOutputs outputs;
    for (std::uint32_t n = 1; n <= 12; ++n) {
        runtime.tick(PinInputs{}, outputs);
    }
    check_stub_tick(outputs, 12);
    const std::uint64_t before = runtime.virtual_time_us();
    runtime.reset(live_rail());
    CHECK(runtime.virtual_time_us() >= before);
    runtime.tick(PinInputs{}, outputs);
    CHECK(runtime.firmware_ticks() == 1);
    check_stub_tick(outputs, 1);

    runtime.brownout(1.0);
    CHECK(runtime.held_in_reset());
    const std::uint64_t held_at = runtime.virtual_time_us();
    runtime.tick(PinInputs{}, outputs);
    CHECK(outputs.digital_out[0] == 0);
    CHECK(outputs.state_code == 0);
    CHECK(runtime.virtual_time_us() == held_at);
    runtime.brownout(3.3);
    CHECK_FALSE(runtime.held_in_reset());
    runtime.tick(PinInputs{}, outputs);
    CHECK(runtime.firmware_ticks() == 1);
    check_stub_tick(outputs, 1);

    runtime.reset(mechsim::pins::PowerRail{"logic", 0.0, false});
    CHECK(runtime.held_in_reset());
}

TEST_CASE("two emulated runs with one seed are identical", "[CTL-022][CTL-033]") {
    skip_without_renode();
    const auto run = [](const std::string& work, std::uint64_t seed) {
        RenodeRuntimeConfig config = base_config(work);
        config.run_seed = seed;
        RenodeControllerRuntime runtime(config);
        runtime.load(FirmwareImage{stub_elf().string(), tick_hz});
        runtime.reset(live_rail());
        std::vector<std::uint64_t> trace{static_cast<std::uint64_t>(runtime.renode_seed())};
        PinOutputs outputs;
        PinInputs inputs;
        for (std::uint32_t n = 1; n <= 60; ++n) {
            inputs.digital_in[0] = static_cast<std::uint8_t>((n / 7U) % 2U);
            runtime.tick(inputs, outputs);
            trace.push_back(runtime.virtual_time_us());
            trace.push_back(runtime.firmware_ticks());
            trace.push_back(outputs.state_code);
            trace.push_back(outputs.digital_out[0]);
            trace.push_back(outputs.event_log[0].arg);
        }
        return trace;
    };
    // Renode's seed is the run seed's child, 31 bits (Monitor `emulation SetSeed` takes an int), set before the platform.
    const auto expected_seed = mechsim::signals::derive_child_seed(7, "controller/renode") & 0x7FFFFFFFULL;
    const auto first = run("determinism-a", 7);
    CHECK(first.front() == expected_seed);
    const auto second = run("determinism-b", 7);
    CHECK(first == second);
    const auto other = run("determinism-c", 8);
    CHECK(other.front() != first.front());
}

// ===== Failure modes (round 7 ruling 19, client patch 0001) =============================================================

namespace {

// The child and every process in its group are gone (reaped by the runtime): nothing is orphaned.
bool process_group_gone(std::int64_t pid) {
    const auto id = static_cast<pid_t>(pid);
    return kill(id, 0) == -1 && errno == ESRCH && kill(-id, 0) == -1 && errno == ESRCH;
}

struct Failure {
    std::string message;
    double seconds = 0.0;
};

// Ticks until a ControllerError, at most `limit` ticks; the error's text and the wall time of the failing tick.
std::optional<Failure> tick_until_error(RenodeControllerRuntime& runtime, int limit) {
    PinOutputs outputs;
    for (int i = 0; i < limit; ++i) {
        const auto started = std::chrono::steady_clock::now();
        try {
            runtime.tick(PinInputs{}, outputs);
        } catch (const ControllerError& error) {
            const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
            return Failure{error.what(), seconds};
        }
    }
    return std::nullopt;
}

// A "tick counter went from A to B" report with A equal to B: the core did not run in the period.
bool tick_standstill(const std::string& message) {
    const std::string lead = "the firmware's tick counter went from ";
    const std::size_t at = message.find(lead);
    if (at == std::string::npos) {
        return false;
    }
    std::istringstream rest(message.substr(at + lead.size()));
    std::uint64_t before = 0;
    std::string word;
    std::uint64_t after = 0;
    rest >> before >> word >> after;
    return !rest.fail() && word == "to" && before == after;
}

void check_report(const std::string& message) {
    CHECK_THAT(message, ContainsSubstring("emulated controller: "));
    CHECK_THAT(message, ContainsSubstring("after 3 periods"));
    CHECK_THAT(message, ContainsSubstring("Renode virtual time"));
    CHECK_THAT(message, ContainsSubstring("Renode log tail:"));
}

}  // namespace

TEST_CASE("Renode killed while the runtime waits for run_for is a ControllerError, the host alive", "[CTL-019][CTL-031][CTL-034]") {
    skip_without_renode();
    std::int64_t pid = -1;
    {
        RenodeRuntimeConfig config = base_config("killed");
        config.reply_timeout_s = 60.0;
        RenodeControllerRuntime runtime(config);
        runtime.load(FirmwareImage{stub_elf().string(), tick_hz});
        runtime.reset(live_rail());
        PinOutputs outputs;
        for (int i = 0; i < 3; ++i) {
            runtime.tick(PinInputs{}, outputs);
        }
        pid = runtime.renode_pid();
        REQUIRE(pid > 0);
        // Stopped first, so the run_for request is surely in flight when the kill lands.
        REQUIRE(kill(-static_cast<pid_t>(pid), SIGSTOP) == 0);
        std::thread killer([pid] {
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
            kill(-static_cast<pid_t>(pid), SIGKILL);
        });
        const std::optional<Failure> failure = tick_until_error(runtime, 1);
        killer.join();
        REQUIRE(failure.has_value());
        INFO(failure.value_or(Failure{}).message);
        // The close, not the 60 s reply timeout, ended the wait: no reply timeout is named, and the wait stayed under
        // half the timeout (the kill lands after 0.3 s; the other half is the margin for a loaded machine).
        CHECK(failure.value_or(Failure{}).seconds < 0.5 * config.reply_timeout_s);
        CHECK_THAT(failure.value_or(Failure{}).message, !ContainsSubstring("No reply from Renode within"));
        CHECK_THAT(failure.value_or(Failure{}).message, ContainsSubstring("Renode error in run_for"));
        const bool lost = failure.value_or(Failure{}).message.find("Renode closed the connection") != std::string::npos ||
                          failure.value_or(Failure{}).message.find("Socket reception error") != std::string::npos;
        CHECK(lost);
        check_report(failure.value_or(Failure{}).message);
        CHECK_THROWS_AS(runtime.tick(PinInputs{}, outputs), ControllerError);
    }
    CHECK(process_group_gone(pid));
}

TEST_CASE("Renode closing the connection itself is a ControllerError, the host alive", "[CTL-019][CTL-031][CTL-034]") {
    skip_without_renode();
    std::int64_t pid = -1;
    {
        const RenodeRuntimeConfig config = base_config("closed");
        RenodeControllerRuntime runtime(config);
        runtime.load(FirmwareImage{stub_elf().string(), tick_hz});
        runtime.reset(live_rail());
        PinOutputs outputs;
        for (int i = 0; i < 3; ++i) {
            runtime.tick(PinInputs{}, outputs);
        }
        pid = runtime.renode_pid();
        REQUIRE(pid > 0);
        // SIGTERM: Renode shuts down in order, closing its External Control server, while the runtime keeps ticking.
        REQUIRE(kill(static_cast<pid_t>(pid), SIGTERM) == 0);
        const auto started = std::chrono::steady_clock::now();
        const std::optional<Failure> failure = tick_until_error(runtime, 10000);
        const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
        REQUIRE(failure.has_value());
        INFO(failure.value_or(Failure{}).message);
        // The close, not a reply timeout, ended the loop: the failing tick returned before the reply timeout (10 s) could
        // fire, and the whole loop within three of them (Renode disposes in about a second; the rest is margin for a
        // loaded machine).
        CHECK(failure.value_or(Failure{}).seconds < config.reply_timeout_s);
        CHECK(seconds < 3.0 * config.reply_timeout_s);
        // Renode, disposing, refuses the next request, answers a run_for without running the core (the tick counter
        // stands still: any other jump is a defect, not the close), closes the connection or has exited by then: each
        // is named.
        const std::string message = failure.value_or(Failure{}).message;
        const bool named = message.find("while disposing") != std::string::npos || tick_standstill(message) ||
                           message.find("Renode closed the connection") != std::string::npos ||
                           message.find("Socket reception error") != std::string::npos ||
                           message.find("Renode exited") != std::string::npos;
        CHECK(named);
        CHECK_THAT(failure.value_or(Failure{}).message, ContainsSubstring("Renode log tail:"));
    }
    CHECK(process_group_gone(pid));
}

TEST_CASE("a stalled Renode past the reply timeout is a ControllerError, the host alive", "[CTL-019][CTL-031][CTL-034]") {
    skip_without_renode();
    std::int64_t pid = -1;
    double teardown = 0.0;
    {
        RenodeRuntimeConfig config = base_config("stalled");
        config.reply_timeout_s = 1.0;
        auto runtime = std::make_unique<RenodeControllerRuntime>(config);
        runtime->load(FirmwareImage{stub_elf().string(), tick_hz});
        runtime->reset(live_rail());
        PinOutputs outputs;
        for (int i = 0; i < 3; ++i) {
            runtime->tick(PinInputs{}, outputs);
        }
        pid = runtime->renode_pid();
        REQUIRE(pid > 0);
        REQUIRE(kill(-static_cast<pid_t>(pid), SIGSTOP) == 0);
        const std::optional<Failure> failure = tick_until_error(*runtime, 1);
        REQUIRE(failure.has_value());
        INFO(failure.value_or(Failure{}).message);
        // The reply timeout ended the wait: it is the one named, and the wait lasted at least the timeout and under ten
        // of them (nine timeouts of margin for a loaded machine; no other limit could end a wait on a stopped child).
        CHECK(failure.value_or(Failure{}).seconds >= config.reply_timeout_s);
        CHECK(failure.value_or(Failure{}).seconds < 10.0 * config.reply_timeout_s);
        CHECK_THAT(failure.value_or(Failure{}).message, ContainsSubstring("No reply from Renode within 1000 ms"));
        check_report(failure.value_or(Failure{}).message);
        CHECK_THROWS_AS(runtime->tick(PinInputs{}, outputs), ControllerError);
        const auto started = std::chrono::steady_clock::now();
        runtime.reset();
        teardown = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    }
    // The stopped child is continued, terminated and reaped: the runtime's grace period (2 s) before the kill, and 8 s of
    // margin for closing the connection and reaping on a loaded machine; a teardown that waited on the stopped child
    // without the kill would not return at all.
    CHECK(teardown < 2.0 + 8.0);
    CHECK(process_group_gone(pid));
}

// ===== Pin map (ADR 0019 decision 3) ====================================================================================

namespace {

constexpr std::uint8_t probe_event_tick = 1;
constexpr std::uint8_t probe_event_counter = 2;
constexpr std::uint8_t probe_event_adc0 = 3;
constexpr std::uint8_t probe_event_adc1 = 4;

// firmware/app/probe/renode_probe.c, built by the stm32h7 preset.
fs::path probe_elf() {
    const char* path = std::getenv("MECHSIM_RENODE_PROBE_ELF");
    if (path != nullptr) {
        return {path};
    }
    return source_root / "firmware" / "build" / "stm32h7" / "mechsim_fw_renode_probe.elf";
}

void skip_without_probe() {
    if (renode_path().empty()) {
        skip_or_fail("MECHSIM_RENODE_PATH is not set: the Renode tests run in the emulated job");
    }
    if (!fs::is_regular_file(probe_elf())) {
        skip_or_fail("no probe image at " + probe_elf().string() + ": build the firmware's stm32h7 preset");
    }
}

// The probe's channels on the H7's pins (chips/stm32h7/chip.yaml).
RenodeRuntimeConfig probe_config(const std::string& work) {
    RenodeRuntimeConfig config = base_config(work);
    config.channels = mechsim::controller::ChannelMap{};
    config.pins.clear();
    config.channels.add(ChannelAssignment{"parity", PinSlot::digital_out, 0});
    config.pins.push_back(RenodePinHandle{PinSlot::digital_out, 0, "gpioPortJ", 0});
    for (std::size_t line = 1; line <= 3; ++line) {
        config.channels.add(ChannelAssignment{"out" + std::to_string(line), PinSlot::digital_out, line});
        config.pins.push_back(RenodePinHandle{PinSlot::digital_out, line, "gpioPortJ", static_cast<std::int32_t>(line)});
    }
    for (std::size_t line = 1; line <= 8; ++line) {
        config.channels.add(ChannelAssignment{"in" + std::to_string(line), PinSlot::digital_in, line});
        config.pins.push_back(RenodePinHandle{PinSlot::digital_in, line, "gpioPortF", static_cast<std::int32_t>(line)});
    }
    config.channels.add(ChannelAssignment{"step0", PinSlot::step_count, 0});
    config.pins.push_back(RenodePinHandle{PinSlot::step_count, 0, "gpioPortK", 0});
    config.channels.add(ChannelAssignment{"step1", PinSlot::step_count, 1});
    config.pins.push_back(RenodePinHandle{PinSlot::step_count, 1, "gpioPortK", 1});
    config.channels.assign_axis(0, mechsim::controller::AxisChannels{1, 3});
    config.channels.assign_axis(1, mechsim::controller::AxisChannels{2, 3});
    config.channels.add(ChannelAssignment{"encoder", PinSlot::counter_delta, 0});
    config.pins.push_back(RenodePinHandle{PinSlot::counter_delta, 0, "gpioPortA", 15});
    config.pins.push_back(RenodePinHandle{PinSlot::counter_delta, 0, "gpioPortB", 3});
    config.channels.add(ChannelAssignment{"adc0", PinSlot::adc_sample, 0});
    config.pins.push_back(RenodePinHandle{PinSlot::adc_sample, 0, "adcM1S2", 10});
    config.channels.add(ChannelAssignment{"adc1", PinSlot::adc_sample, 1});
    config.pins.push_back(RenodePinHandle{PinSlot::adc_sample, 1, "adcM1S2", 11});
    config.adc_resolution_bits = 16;
    config.adc_reference_v = 3.3;
    config.channels.add(ChannelAssignment{"rx", PinSlot::uart_rx, 0});
    config.pins.push_back(RenodePinHandle{PinSlot::uart_rx, 0, "usart1", 0});
    config.channels.add(ChannelAssignment{"tx", PinSlot::uart_tx, 0});
    config.pins.push_back(RenodePinHandle{PinSlot::uart_tx, 0, "usart1", 0});
    return config;
}

std::optional<std::uint16_t> event_arg(const PinOutputs& outputs, std::uint8_t code) {
    for (std::size_t i = 0; i < outputs.event_count; ++i) {
        if (outputs.event_log.at(i).code == code) {
            return outputs.event_log.at(i).arg;
        }
    }
    return std::nullopt;
}

// Loads the probe, resets it and runs until its first tick (zero outputs before it, CTL-029).
void start_probe(RenodeControllerRuntime& runtime) {
    runtime.load(FirmwareImage{probe_elf().string(), tick_hz});
    runtime.reset(live_rail());
    PinOutputs outputs;
    runtime.tick(PinInputs{}, outputs);
    REQUIRE(runtime.armed());
    REQUIRE(event_arg(outputs, probe_event_tick) == std::uint16_t{1});
}

}  // namespace

TEST_CASE("step edges are signed by the last direction level; both signs in one period are caught", "[CTL-035]") {
    using mechsim::controller::detail::StepTally;
    StepTally tally;
    tally.step(true);
    tally.step(false);
    tally.direction(true);
    tally.step(true);
    CHECK(tally.edges() == 2);
    CHECK(tally.low() == 1);
    CHECK(tally.high() == 1);
    CHECK(tally.mixed());
    tally.next_period();
    CHECK(tally.edges() == 0);
    tally.step(true);
    CHECK(tally.high() == 1);
    CHECK_FALSE(tally.mixed());
    tally.restart();
    tally.step(true);
    CHECK(tally.low() == 1);
}

TEST_CASE("quadrature phases follow Gray-code order both ways", "[CTL-009][CTL-035][FW-039]") {
    using mechsim::controller::detail::Quadrature;
    // Renode's x4 encoder mode counts up on A rising with B low: A, B, A, B toggles forward from (0, 0).
    Quadrature forward;
    const std::vector<bool> toggles_a{true, false, true, false, true};
    const std::vector<std::pair<bool, bool>> levels{{true, false}, {true, true}, {false, true}, {false, false}, {true, false}};
    for (std::size_t i = 0; i < toggles_a.size(); ++i) {
        CHECK(forward.next_toggles_a(true) == toggles_a[i]);
        forward.advance(true);
        CHECK(std::pair{forward.a(), forward.b()} == levels[i]);
    }
    Quadrature reverse;
    const std::vector<bool> reverse_toggles_a{false, true, false, true};
    const std::vector<std::pair<bool, bool>> reverse_levels{{false, true}, {true, true}, {true, false}, {false, false}};
    for (std::size_t i = 0; i < reverse_toggles_a.size(); ++i) {
        CHECK(reverse.next_toggles_a(false) == reverse_toggles_a[i]);
        reverse.advance(false);
        CHECK(std::pair{reverse.a(), reverse.b()} == reverse_levels[i]);
    }
}

TEST_CASE("an encoder needs both lines and an ADC needs the chip's reference, refused at load", "[CTL-032][CTL-035]") {
    RenodeRuntimeConfig one_line = probe_config("refuse-encoder");
    std::erase_if(one_line.pins, [](const RenodePinHandle& pin) {
        return pin.slot == PinSlot::counter_delta && pin.peripheral == "gpioPortB";
    });
    RenodeControllerRuntime encoder(one_line);
    REQUIRE_THROWS_MATCHES(encoder.load(FirmwareImage{probe_elf().string(), tick_hz}), ControllerConfigError,
                           Catch::Matchers::MessageMatches(ContainsSubstring("needs the encoder's A and B lines")));
    RenodeRuntimeConfig no_reference = probe_config("refuse-adc");
    no_reference.adc_reference_v.reset();
    RenodeControllerRuntime adc(no_reference);
    REQUIRE_THROWS_MATCHES(adc.load(FirmwareImage{probe_elf().string(), tick_hz}), ControllerConfigError,
                           Catch::Matchers::MessageMatches(ContainsSubstring("ADC reference voltage")));
    RenodeRuntimeConfig no_callbacks = probe_config("refuse-timeout");
    no_callbacks.callback_timeout_s = 0.0;
    RenodeControllerRuntime timeout(no_callbacks);
    REQUIRE_THROWS_MATCHES(timeout.load(FirmwareImage{probe_elf().string(), tick_hz}), ControllerConfigError,
                           Catch::Matchers::MessageMatches(ContainsSubstring("callback timeout")));
}

TEST_CASE("encoder edges reach the firmware's count exactly, up to the 16-bit limit per tick", "[CTL-009][CTL-035][FW-039]") {
    skip_without_probe();
    RenodeControllerRuntime runtime(probe_config("encoder"));
    start_probe(runtime);
    // The timer starts at mid-scale 0x8000 (FW-039, ruling 22). The net counts after each tick are -1 and -1001 (both
    // below a start at 0: Renode 1.17.1 would have ended the run there), 0, 32767 (= ARR), 0, -32767, -32768 (= 0,
    // the timer's floor), -32761, -32766, -32766: every count inside [0, 0xFFFF], each tick's delta read back exactly.
    const std::vector<std::int32_t> deltas{-1, -1000, 1001, 32767, -32767, -32767, -1, 7, -5, 0};
    PinOutputs outputs;
    PinInputs inputs;
    for (const std::int32_t delta : deltas) {
        inputs.counter_delta[0] = delta;
        runtime.tick(inputs, outputs);
        const std::optional<std::uint16_t> seen = event_arg(outputs, probe_event_counter);
        REQUIRE(seen.has_value());
        INFO("delta " << delta);
        CHECK(static_cast<std::int16_t>(seen.value_or(std::uint16_t{0})) == delta);
    }
    inputs.counter_delta[0] = 32768;
    REQUIRE_THROWS_MATCHES(runtime.tick(inputs, outputs), ControllerError,
                           Catch::Matchers::MessageMatches(ContainsSubstring("beyond the 16-bit encoder timer's 32767")));
}

TEST_CASE("an encoder count past the timer's range from mid-scale ends the run by name, the host alive", "[CTL-034][CTL-035][FW-039]") {
    skip_without_probe();
    std::int64_t pid = -1;
    {
        RenodeControllerRuntime runtime(probe_config("encoder-wrap"));
        start_probe(runtime);
        pid = runtime.renode_pid();
        // Net -32768 reaches the counter's floor 0; a reset restarts the timer at mid-scale and the count with it;
        // past the floor, Renode 1.17.1's STM32 timer would throw (its LimitTimer rejects Value - 1 at 0), so the
        // runtime refuses the tick by name before driving the edge.
        PinInputs inputs;
        PinOutputs outputs;
        const auto drive = [&runtime, &inputs, &outputs](std::int32_t delta) {
            inputs.counter_delta[0] = delta;
            runtime.tick(inputs, outputs);
            return static_cast<std::int16_t>(event_arg(outputs, probe_event_counter).value_or(std::uint16_t{0}));
        };
        CHECK(drive(-32767) == -32767);
        CHECK(drive(-1) == -1);
        runtime.reset(live_rail());
        PinOutputs first;
        runtime.tick(PinInputs{}, first);
        REQUIRE(runtime.armed());
        CHECK(drive(-32767) == -32767);
        CHECK(drive(-1) == -1);
        REQUIRE_THROWS_MATCHES(drive(-1), ControllerError,
                               Catch::Matchers::MessageMatches(ContainsSubstring("the net count since reset would be -32769") &&
                                                               ContainsSubstring("cannot wrap")));
    }
    CHECK(process_group_gone(pid));
}

TEST_CASE("step pulses counted by callbacks after the barrier, with their direction", "[CTL-009][CTL-035][FW-035]") {
    skip_without_probe();
    RenodeControllerRuntime runtime(probe_config("steps"));
    start_probe(runtime);
    PinOutputs outputs;
    // Axis 0: digital_in[1..3] is the count, digital_in[4] the direction; axis 1: digital_in[6..7], direction [5].
    for (std::uint32_t pattern = 0; pattern < 32; ++pattern) {
        PinInputs inputs;
        const std::uint32_t count0 = pattern % 8U;
        const auto direction0 = static_cast<std::uint8_t>((pattern / 8U) % 2U);
        const std::uint32_t count1 = (pattern / 2U) % 4U;
        const auto direction1 = static_cast<std::uint8_t>((pattern / 16U) % 2U);
        inputs.digital_in[1] = static_cast<std::uint8_t>(count0 & 1U);
        inputs.digital_in[2] = static_cast<std::uint8_t>((count0 >> 1U) & 1U);
        inputs.digital_in[3] = static_cast<std::uint8_t>((count0 >> 2U) & 1U);
        inputs.digital_in[4] = direction0;
        inputs.digital_in[5] = direction1;
        inputs.digital_in[6] = static_cast<std::uint8_t>(count1 & 1U);
        inputs.digital_in[7] = static_cast<std::uint8_t>((count1 >> 1U) & 1U);
        runtime.tick(inputs, outputs);
        INFO("pattern " << pattern);
        CHECK(outputs.step_count[0] == count0);
        CHECK(outputs.direction[0] == direction0);
        CHECK(outputs.step_count[1] == count1);
        CHECK(outputs.direction[1] == direction1);
    }
}

TEST_CASE("ADC codes reach the firmware within the millivolt the Renode ADC path keeps", "[CTL-009][CTL-035]") {
    skip_without_probe();
    RenodeControllerRuntime runtime(probe_config("adc"));
    start_probe(runtime);
    // Bound (docs/spec/ctl.md, CTL-035): the runtime sends k * Vref / (2^16 - 1) rounded to whole millivolts, Renode
    // converts round(mV / (Vref in mV) * (2^16 - 1)); the millivolt rounding moves at most 0.5 mV, which is
    // 0.5 * 65535 / 3300 = 9.93 codes, and Renode's own rounding half a code more: |read - k| <= 10. Codes on whole
    // millivolts (0 and 65535 at 3.3 V) come back exactly.
    const std::vector<std::uint16_t> codes{0, 1, 9, 10, 20, 32767, 32768, 65525, 65534, 65535};
    PinOutputs outputs;
    PinInputs inputs;
    for (const std::uint16_t code : codes) {
        inputs.adc_sample[0] = code;
        inputs.adc_sample[1] = static_cast<std::uint16_t>(65535U - code);
        runtime.tick(inputs, outputs);
        const std::optional<std::uint16_t> read0 = event_arg(outputs, probe_event_adc0);
        const std::optional<std::uint16_t> read1 = event_arg(outputs, probe_event_adc1);
        REQUIRE(read0.has_value());
        REQUIRE(read1.has_value());
        const int error0 = static_cast<int>(read0.value_or(std::uint16_t{0})) - static_cast<int>(code);
        const int error1 = static_cast<int>(read1.value_or(std::uint16_t{0})) - static_cast<int>(65535U - code);
        std::printf("ADC code %u: read %u (error %d), complement read %u (error %d), bound 10\n",
                    static_cast<unsigned>(code), static_cast<unsigned>(read0.value_or(std::uint16_t{0})), error0, static_cast<unsigned>(read1.value_or(std::uint16_t{0})),
                    error1);
        CHECK(std::abs(error0) <= 10);
        CHECK(std::abs(error1) <= 10);
        if (code == 0 || code == 65535) {
            CHECK(error0 == 0);
            CHECK(error1 == 0);
        }
    }
}

TEST_CASE("UART bytes go in through WriteChar and come out through the file backend; 512 per run", "[CTL-009][CTL-035]") {
    skip_without_probe();
    RenodeControllerRuntime runtime(probe_config("uart"));
    start_probe(runtime);
    PinOutputs outputs;
    PinInputs inputs;
    const std::string sent = "G1 home\n";
    for (std::size_t i = 0; i < sent.size(); ++i) {
        inputs.uart_rx.at(i) = static_cast<std::uint8_t>(sent[i]);
    }
    inputs.uart_rx_count = static_cast<std::uint16_t>(sent.size());
    std::string echoed;
    runtime.tick(inputs, outputs);
    echoed.append(reinterpret_cast<const char*>(outputs.uart_tx.data()), outputs.uart_tx_count);
    // The USART receives at its baud rate, so the echo can span periods: collect a few.
    for (int i = 0; i < 20 && echoed.size() < sent.size(); ++i) {
        runtime.tick(PinInputs{}, outputs);
        echoed.append(reinterpret_cast<const char*>(outputs.uart_tx.data()), outputs.uart_tx_count);
    }
    CHECK(echoed == sent);
    // 512 bytes per run: 8 now, then 63 batches of 8 is 512, and one byte more is refused by name.
    PinInputs batch;
    batch.uart_rx_count = 8;
    for (int i = 0; i < 63; ++i) {
        runtime.tick(batch, outputs);
    }
    PinInputs one;
    one.uart_rx_count = 1;
    REQUIRE_THROWS_MATCHES(runtime.tick(one, outputs), ControllerError,
                           Catch::Matchers::MessageMatches(ContainsSubstring("above the emulated runtime's 512 per run")));
}

TEST_CASE("a startup period's UART bytes and counter deltas wait for the firmware's first tick", "[CTL-029][CTL-035]") {
    skip_without_probe();
    RenodeControllerRuntime runtime(probe_config("startup-hold"));
    runtime.load(FirmwareImage{probe_elf().string(), tick_hz});
    runtime.reset(live_rail());
    // The first period boots the firmware: its USART and encoder timer are set up only before its first tick, so the
    // bytes and counts given with it would be lost if applied then; held, they reach the firmware's next tick whole.
    const std::string sent = "home\n";
    PinInputs inputs;
    for (std::size_t i = 0; i < sent.size(); ++i) {
        inputs.uart_rx.at(i) = static_cast<std::uint8_t>(sent[i]);
    }
    inputs.uart_rx_count = static_cast<std::uint16_t>(sent.size());
    inputs.counter_delta[0] = 5;
    PinOutputs outputs;
    runtime.tick(inputs, outputs);
    REQUIRE(runtime.armed());
    CHECK(event_arg(outputs, probe_event_tick) == std::uint16_t{1});
    CHECK(event_arg(outputs, probe_event_counter) == std::uint16_t{0});
    CHECK(outputs.uart_tx_count == 0);
    runtime.tick(PinInputs{}, outputs);
    CHECK(event_arg(outputs, probe_event_tick) == std::uint16_t{2});
    CHECK(event_arg(outputs, probe_event_counter) == std::uint16_t{5});
    std::string echoed(reinterpret_cast<const char*>(outputs.uart_tx.data()), outputs.uart_tx_count);
    for (int i = 0; i < 20 && echoed.size() < sent.size(); ++i) {
        runtime.tick(PinInputs{}, outputs);
        echoed.append(reinterpret_cast<const char*>(outputs.uart_tx.data()), outputs.uart_tx_count);
        CHECK(event_arg(outputs, probe_event_counter) == std::uint16_t{0});
    }
    CHECK(echoed == sent);
}

TEST_CASE("a firmware fault ends the run naming the fault record", "[CTL-031][FW-038]") {
    skip_without_probe();
    RenodeControllerRuntime runtime(probe_config("fault"));
    start_probe(runtime);
    PinInputs inputs;
    inputs.digital_in[8] = 1;
    PinOutputs outputs;
    try {
        runtime.tick(inputs, outputs);
        FAIL("the probe's trap did not end the run");
    } catch (const ControllerError& error) {
        const std::string message = error.what();
        INFO(message);
        const bool kind = message.find("firmware HardFault") != std::string::npos ||
                          message.find("firmware UsageFault") != std::string::npos;
        CHECK(kind);
        for (const char* field : {"CFSR 0x", "HFSR 0x", "MMFAR 0x", "BFAR 0x", "stacked PC 0x", "LR 0x", "xPSR 0x",
                                  "after 2 periods", "Renode log tail:"}) {
            CHECK_THAT(message, ContainsSubstring(field));
        }
    }
}

// ===== Buses and frames (ADR 0019 decision 3, route 2) ==================================================================

namespace {

constexpr std::uint8_t probe_event_reply = 6;
constexpr std::uint8_t probe_event_reply_head = 7;
constexpr std::uint8_t probe_event_reply_tail = 8;
constexpr std::uint8_t probe_event_frame_ready = 9;
constexpr std::uint8_t probe_event_frame_low = 10;
constexpr std::uint8_t probe_event_frame_high = 11;
constexpr std::uint8_t probe_device = 0x6A;

// The probe with the overlay's I2C target on bus 0 and its HX711 source on frame channel 0; digital_in[9..11] ask for
// the write, the read and the frame read (firmware/app/probe/renode_probe.c).
RenodeRuntimeConfig bus_config(const std::string& work) {
    RenodeRuntimeConfig config = probe_config(work);
    config.bus_target = RenodeBusTarget{"mechsimI2CTarget", 0};
    config.frame_source = RenodeFrameSource{"mechsimHx711", 0};
    for (std::size_t line = 9; line <= 11; ++line) {
        config.channels.add(ChannelAssignment{"ask" + std::to_string(line), PinSlot::digital_in, line});
        config.pins.push_back(RenodePinHandle{PinSlot::digital_in, line, "gpioPortF", static_cast<std::int32_t>(line)});
    }
    return config;
}

std::vector<std::uint16_t> event_args(const PinOutputs& outputs, std::uint8_t code) {
    std::vector<std::uint16_t> args;
    for (std::size_t i = 0; i < outputs.event_count; ++i) {
        if (outputs.event_log.at(i).code == code) {
            args.push_back(outputs.event_log.at(i).arg);
        }
    }
    return args;
}

PinInputs imaged(std::uint8_t nack) {
    PinInputs inputs;
    inputs.bus_image_count = 1;
    mechsim::pins::BusImage& image = inputs.bus_image.at(0);
    image.bus = 0;
    image.device = probe_device;
    image.nack = nack;
    for (std::size_t address = 0; address < image.registers.size(); ++address) {
        image.registers.at(address) = static_cast<std::uint8_t>(((address * 7U) + 3U) & 0xFFU);
    }
    return inputs;
}

std::uint16_t pair_at(const PinInputs& inputs, std::size_t address) {
    const auto& registers = inputs.bus_image.at(0).registers;
    return static_cast<std::uint16_t>(registers.at(address) | (registers.at(address + 1) << 8U));
}

}  // namespace

TEST_CASE("repl_peripheral_address reads the overlay's placements", "[CTL-024][CTL-036]") {
    const fs::path overlay = chip_dir / "mechsim_overlay.repl";
    CHECK(mechsim::controller::repl_peripheral_address(overlay, "mechsimI2CTarget") == std::uint64_t{0x5F000000});
    CHECK(mechsim::controller::repl_peripheral_address(overlay, "mechsimHx711") == std::uint64_t{0x5F001000});
    CHECK_FALSE(mechsim::controller::repl_peripheral_address(overlay, "mechsimI2C").has_value());
    CHECK_FALSE(mechsim::controller::repl_peripheral_address(overlay, "gpioPortE").has_value());
    const fs::path bad = work_root / "bad.repl";
    fs::create_directories(work_root);
    std::ofstream(bad) << "target: Mechsim.I2CTarget @ sysbus <0x5Fzz, +0x1000>\n";
    CHECK_THROWS_AS(mechsim::controller::repl_peripheral_address(bad, "target"), ControllerConfigError);
    CHECK_THROWS_AS(mechsim::controller::repl_peripheral_address(work_root / "none.repl", "target"),
                    ControllerConfigError);
}

TEST_CASE("an overlay that places no I2C target is refused at load by name", "[CTL-024][CTL-032]") {
    skip_without_probe();
    RenodeRuntimeConfig config = bus_config("bus-refused");
    config.bus_target = RenodeBusTarget{"noSuchTarget", 0};
    RenodeControllerRuntime runtime(config);
    REQUIRE_THROWS_MATCHES(runtime.load(FirmwareImage{probe_elf().string(), tick_hz}), ControllerConfigError,
                           Catch::Matchers::MessageMatches(ContainsSubstring("places no I2C target 'noSuchTarget'")));
}

TEST_CASE("bus accesses answer from the image on the I2C target and come back as the period's log", "[CTL-024][FW-050][FW-051]") {
    skip_without_probe();
    RenodeControllerRuntime runtime(bus_config("bus"));
    start_probe(runtime);
    PinOutputs outputs;
    // Period 1: the write (0x10 <- 0x68) and the 12-byte read from 0x22 run after the tick, logged in order.
    PinInputs inputs = imaged(0);
    inputs.digital_in[9] = 1;
    inputs.digital_in[10] = 1;
    runtime.tick(inputs, outputs);
    REQUIRE(outputs.bus_log_count == 2);
    CHECK(outputs.bus_log[0].bus == 0);
    CHECK(outputs.bus_log[0].device == probe_device);
    CHECK(outputs.bus_log[0].reg == 0x10);
    CHECK(outputs.bus_log[0].read == 0);
    CHECK(outputs.bus_log[0].count == 1);
    CHECK(outputs.bus_log[0].data[0] == 0x68);
    CHECK(outputs.bus_log[1].reg == 0x22);
    CHECK(outputs.bus_log[1].read == 1);
    CHECK(outputs.bus_log[1].count == 12);
    CHECK(outputs.bus_log[1].data[0] == inputs.bus_image.at(0).registers.at(0x22));
    // Period 2: both replies, OK, in completion order; the read's bytes are the image's (FW-050: the next tick).
    inputs = imaged(0);
    runtime.tick(inputs, outputs);
    CHECK(outputs.bus_log_count == 0);
    CHECK(event_args(outputs, probe_event_reply) == std::vector<std::uint16_t>{0x100, 0x200});
    REQUIRE(event_args(outputs, probe_event_reply_head).size() == 2);
    CHECK(event_args(outputs, probe_event_reply_head)[1] == pair_at(inputs, 0x22));
    CHECK(event_args(outputs, probe_event_reply_tail)[1] == pair_at(inputs, 0x2C));
    // Period 3 with the device flagged NACK: no log entry; period 4: the read's reply is NACK (status 1).
    inputs = imaged(1);
    inputs.digital_in[10] = 1;
    runtime.tick(inputs, outputs);
    CHECK(outputs.bus_log_count == 0);
    inputs = imaged(0);
    runtime.tick(inputs, outputs);
    CHECK(event_args(outputs, probe_event_reply) == std::vector<std::uint16_t>{0x201});
    // A changed register reaches the next read.
    inputs = imaged(0);
    inputs.bus_image.at(0).registers.at(0x22) = 0xAB;
    inputs.digital_in[10] = 1;
    runtime.tick(inputs, outputs);
    REQUIRE(outputs.bus_log_count == 1);
    CHECK(outputs.bus_log[0].data[0] == 0xAB);
    inputs.digital_in[10] = 0;
    runtime.tick(inputs, outputs);
    CHECK(event_args(outputs, probe_event_reply_head) == std::vector<std::uint16_t>{pair_at(inputs, 0x22)});
    // An image for a bus the target does not answer ends the run naming it.
    inputs.bus_image.at(0).bus = 1;
    REQUIRE_THROWS_MATCHES(runtime.tick(inputs, outputs), ControllerError,
                           Catch::Matchers::MessageMatches(ContainsSubstring("answers bus 0 only")));
}

// FW-051's timeout on Renode (brief M5-K5): the target's hold flag returns no byte to the read, and Renode 1.17.1's
// STM32F7_I2C fills RXDR only from what the target returns and sets TC or AUTOEND's STOP only once that is drained
// (STM32F7_I2C.cs 364-368, 386-404, 444-466), so the 12-byte read after the one-byte pointer write never finishes. Its
// timeout is 2 x 138 clocks x 160 cycles = 44160 cycles of service; each tick's service ends at the 19200-cycle deadline,
// so two ticks (38400) cannot reach it and no reply comes before the third tick after the request's; the probe's short
// tick leaves more than 14720 cycles of service per tick, so ERROR comes in that third tick. No board flag is set (the
// runtime would end the run on one) and the next transaction, with the hold released, answers OK with the image's bytes.
TEST_CASE("a held read answers ERROR after its timeout, no earlier, and the next transaction is clean", "[CTL-024][FW-051]") {
    skip_without_probe();
    RenodeControllerRuntime runtime(bus_config("bus-hold"));
    start_probe(runtime);
    PinOutputs outputs;
    PinInputs inputs = imaged(0);
    inputs.bus_image.at(0).hold = 1;
    inputs.digital_in[10] = 1;
    runtime.tick(inputs, outputs);
    CHECK(outputs.bus_log_count == 0);
    inputs.digital_in[10] = 0;
    for (std::uint32_t later = 1; later <= 2; ++later) {
        runtime.tick(inputs, outputs);
        INFO("tick " << later << " after the request's");
        CHECK(event_args(outputs, probe_event_reply).empty());
        CHECK(outputs.bus_log_count == 0);
    }
    inputs = imaged(0);
    inputs.digital_in[10] = 1;
    runtime.tick(inputs, outputs);
    CHECK(event_args(outputs, probe_event_reply) == std::vector<std::uint16_t>{0x202});
    REQUIRE(outputs.bus_log_count == 1);
    CHECK(outputs.bus_log[0].reg == 0x22);
    CHECK(outputs.bus_log[0].read == 1);
    CHECK(outputs.bus_log[0].count == 12);
    inputs.digital_in[10] = 0;
    runtime.tick(inputs, outputs);
    CHECK(event_args(outputs, probe_event_reply) == std::vector<std::uint16_t>{0x200});
    CHECK(event_args(outputs, probe_event_reply_head) == std::vector<std::uint16_t>{pair_at(inputs, 0x22)});
    CHECK(event_args(outputs, probe_event_reply_tail) == std::vector<std::uint16_t>{pair_at(inputs, 0x2C)});
}

TEST_CASE("a register image with no I2C target configured ends the run by name", "[CTL-024][CTL-036]") {
    skip_without_probe();
    RenodeControllerRuntime runtime(probe_config("bus-none"));
    start_probe(runtime);
    PinOutputs outputs;
    REQUIRE_THROWS_MATCHES(runtime.tick(imaged(0), outputs), ControllerError,
                           Catch::Matchers::MessageMatches(ContainsSubstring("configures no emulated I2C target")));
}

TEST_CASE("an HX711 read clocks the frame source's word and comes back as the period's frame_read", "[CTL-024][FW-052]") {
    skip_without_probe();
    RenodeControllerRuntime runtime(bus_config("frame"));
    start_probe(runtime);
    PinOutputs outputs;
    PinInputs inputs;
    inputs.digital_in[11] = 1;
    const auto read = [&runtime, &inputs, &outputs](std::int32_t word, std::uint8_t ready) {
        inputs.frame_word[0] = word;
        inputs.frame_ready[0] = ready;
        runtime.tick(inputs, outputs);
    };
    // Ready: the firmware reads with 25 pulses, logged as the period's frame_read; the next tick carries the word.
    read(0x123456, 1);
    CHECK(event_args(outputs, probe_event_frame_ready) == std::vector<std::uint16_t>{1});
    CHECK(outputs.frame_read[0] == 25);
    read(0x123456, 0);
    CHECK(event_args(outputs, probe_event_frame_ready) == std::vector<std::uint16_t>{0});
    CHECK(outputs.frame_read[0] == 0);
    CHECK(event_args(outputs, probe_event_frame_low) == std::vector<std::uint16_t>{0x3456});
    CHECK(event_args(outputs, probe_event_frame_high) == std::vector<std::uint16_t>{0x0012});
    // A negative word, sign-extended by the board layer: 0x800001 is -8388607, 0xFF800001.
    read(-8388607, 1);
    CHECK(outputs.frame_read[0] == 25);
    read(-8388607, 0);
    CHECK(event_args(outputs, probe_event_frame_low) == std::vector<std::uint16_t>{0x0001});
    CHECK(event_args(outputs, probe_event_frame_high) == std::vector<std::uint16_t>{0xFF80});
    // A conversion ready again right after a read, with the same word: the ready flag is written again.
    read(77, 1);
    CHECK(outputs.frame_read[0] == 25);
    read(77, 1);
    CHECK(event_args(outputs, probe_event_frame_ready) == std::vector<std::uint16_t>{1});
    CHECK(outputs.frame_read[0] == 25);
    // Not ready: no read.
    read(77, 0);
    CHECK(outputs.frame_read[0] == 0);
}

TEST_CASE("encoder counts after a reset are exact from every quadrature phase, both ways", "[CTL-035][FW-039]") {
    skip_without_probe();
    RenodeControllerRuntime runtime(probe_config("encoder-phase"));
    start_probe(runtime);
    PinInputs inputs;
    PinOutputs outputs;
    for (const std::int32_t sign : {1, -1}) {
        for (std::int32_t phase = 0; phase < 4; ++phase) {
            INFO("phase " << phase << " then " << (3 * sign));
            inputs.counter_delta[0] = phase;
            runtime.tick(inputs, outputs);
            runtime.reset(live_rail());
            PinOutputs first;
            runtime.tick(PinInputs{}, first);
            REQUIRE(runtime.armed());
            inputs.counter_delta[0] = 3 * sign;
            runtime.tick(inputs, outputs);
            CHECK(static_cast<std::int16_t>(event_arg(outputs, probe_event_counter).value_or(std::uint16_t{0})) ==
                  3 * sign);
        }
    }
}

TEST_CASE("a wrong debug block address and a tiny wall limit end the run by name", "[CTL-028][CTL-031]") {
    skip_without_probe();
    RenodeRuntimeConfig misplaced = probe_config("debug-address");
    misplaced.debug_block_address = 0x20010000U;
    {
        RenodeControllerRuntime runtime(misplaced);
        runtime.load(FirmwareImage{probe_elf().string(), tick_hz});
        runtime.reset(live_rail());
        PinOutputs outputs;
        REQUIRE_THROWS_MATCHES(runtime.tick(PinInputs{}, outputs), ControllerError,
                               Catch::Matchers::MessageMatches(ContainsSubstring("debug block magic 0x0 at 0x20010000")));
    }
    RenodeRuntimeConfig hurried = probe_config("wall-limit");
    hurried.run_for_timeout_s = 1e-6;
    RenodeControllerRuntime runtime(hurried);
    runtime.load(FirmwareImage{probe_elf().string(), tick_hz});
    runtime.reset(live_rail());
    PinOutputs outputs;
    REQUIRE_THROWS_MATCHES(runtime.tick(PinInputs{}, outputs), ControllerError,
                           Catch::Matchers::MessageMatches(ContainsSubstring("over the limit of")));
}

// ===== Client callback table (round 7 ruling 26, client patch 0002) =====================================================

namespace {

using mechsim::controller::detail::CallbackTableUse;
using mechsim::controller::detail::renode_callback_table_use;

// Every stepper axis wired: its step line and its direction line each take one change callback (ADR 0019 decision 3),
// so one load holds watched_callbacks entries of the client's table until the runtime is destroyed.
constexpr std::size_t watched_callbacks = 2 * mechsim::pins::stepper_channels;

// The bare platform (no overlay, no peripheral models to compile): a load is mostly Renode's start.
RenodeRuntimeConfig watched_config(const std::string& work) {
    RenodeRuntimeConfig config = base_config(work);
    config.platform_overlay.clear();
    config.peripheral_models.clear();
    config.unregister_peripherals.clear();
    const std::size_t enable = mechsim::pins::stepper_channels + 1;
    config.channels.add(ChannelAssignment{"enable", PinSlot::digital_out, enable});
    config.pins.push_back(RenodePinHandle{PinSlot::digital_out, enable, "gpioPortJ", static_cast<std::int32_t>(enable)});
    for (std::size_t axis = 0; axis < mechsim::pins::stepper_channels; ++axis) {
        const std::size_t direction = axis + 1;
        config.channels.add(ChannelAssignment{"step" + std::to_string(axis), PinSlot::step_count, axis});
        config.pins.push_back(RenodePinHandle{PinSlot::step_count, axis, "gpioPortK", static_cast<std::int32_t>(axis)});
        config.channels.add(ChannelAssignment{"dir" + std::to_string(axis), PinSlot::digital_out, direction});
        config.pins.push_back(
            RenodePinHandle{PinSlot::digital_out, direction, "gpioPortJ", static_cast<std::int32_t>(direction)});
        config.channels.assign_axis(axis, mechsim::controller::AxisChannels{direction, enable});
    }
    return config;
}

std::int32_t callbacks_in_use() {
    return renode_callback_table_use().in_use;
}

}  // namespace

TEST_CASE("a connection's callbacks are released on its disconnect: loads past the table's capacity in one process", "[CTL-037]") {
    skip_without_renode();
    const CallbackTableUse before = renode_callback_table_use();
    REQUIRE(before.capacity == 1024);
    {
        RenodeControllerRuntime runtime(watched_config("table-first"));
        runtime.load(FirmwareImage{stub_elf().string(), tick_hz});
        CHECK(callbacks_in_use() == before.in_use + static_cast<std::int32_t>(watched_callbacks));
    }
    CHECK(callbacks_in_use() == before.in_use);
    // The released client never freed an entry: its table refused the load after capacity / watched_callbacks
    // (1024 / 16 = 64) of them. A quarter of that again past the limit, on four threads so that registrations and
    // releases interleave under the table's lock.
    const auto limit = static_cast<std::size_t>(before.capacity) / watched_callbacks;
    const std::size_t loads = limit + limit / 4;
    constexpr std::size_t workers = 4;
    std::mutex failures_lock;
    std::vector<std::string> failures;
    std::vector<std::thread> threads;
    for (std::size_t worker = 0; worker < workers; ++worker) {
        threads.emplace_back([worker, loads, &failures_lock, &failures]() {
            for (std::size_t n = worker; n < loads; n += workers) {
                try {
                    RenodeControllerRuntime runtime(watched_config("table-" + std::to_string(n)));
                    runtime.load(FirmwareImage{stub_elf().string(), tick_hz});
                } catch (const std::exception& error) {
                    const std::lock_guard<std::mutex> lock(failures_lock);
                    failures.push_back("load " + std::to_string(n) + ": " + error.what());
                }
            }
        });
    }
    for (std::thread& thread : threads) {
        thread.join();
    }
    for (const std::string& failure : failures) {
        UNSCOPED_INFO(failure);
    }
    CHECK(failures.empty());
    CHECK(callbacks_in_use() == before.in_use);
}

TEST_CASE("two runtimes loading in parallel threads hold distinct callbacks and both run", "[CTL-037]") {
    skip_without_renode();
    const std::int32_t before = callbacks_in_use();
    REQUIRE(before == 0);
    std::vector<std::unique_ptr<RenodeControllerRuntime>> runtimes;
    runtimes.push_back(std::make_unique<RenodeControllerRuntime>(watched_config("parallel-0")));
    runtimes.push_back(std::make_unique<RenodeControllerRuntime>(watched_config("parallel-1")));
    std::vector<std::string> errors(runtimes.size());
    // Both loads leave the latch together so that their registrations overlap: an unlocked table loses a counter
    // update or hands one entry to both (the count while both are live), and ThreadSanitizer sees the race.
    std::latch start(static_cast<std::ptrdiff_t>(runtimes.size()));
    std::vector<std::thread> threads;
    for (std::size_t i = 0; i < runtimes.size(); ++i) {
        threads.emplace_back([i, &runtimes, &errors, &start]() {
            start.arrive_and_wait();
            try {
                runtimes.at(i)->load(FirmwareImage{stub_elf().string(), tick_hz});
            } catch (const std::exception& error) {
                errors.at(i) = error.what();
            }
        });
    }
    for (std::thread& thread : threads) {
        thread.join();
    }
    REQUIRE(errors == std::vector<std::string>{"", ""});
    CHECK(callbacks_in_use() == static_cast<std::int32_t>(2 * watched_callbacks));
    // Each runtime's step barrier counts only its own connection's callbacks: a shared or crossed entry would hand
    // one runtime's line changes to the other's tally.
    for (const auto& runtime : runtimes) {
        runtime->reset(live_rail());
    }
    PinOutputs outputs;
    for (std::uint32_t n = 1; n <= 12; ++n) {
        for (const auto& runtime : runtimes) {
            runtime->tick(PinInputs{}, outputs);
            check_stub_tick(outputs, n);
        }
    }
    runtimes.clear();
    CHECK(callbacks_in_use() == 0);
}

TEST_CASE("a registration past the table's capacity is a ControllerConfigError at load, the host alive", "[CTL-037][CTL-034]") {
    skip_without_renode();
    const CallbackTableUse before = renode_callback_table_use();
    RenodeRuntimeConfig config = base_config("table-full");
    config.channels.add(ChannelAssignment{"step0", PinSlot::step_count, 0});
    // One handle per callback: the chip file's step line repeated until the table cannot hold them.
    for (std::int32_t i = before.in_use; i <= before.capacity; ++i) {
        config.pins.push_back(RenodePinHandle{PinSlot::step_count, 0, "gpioPortK", 0});
    }
    RenodeControllerRuntime runtime(config);
    CHECK_THROWS_MATCHES(runtime.load(FirmwareImage{stub_elf().string(), tick_hz}), ControllerConfigError,
                         Catch::Matchers::MessageMatches(ContainsSubstring("Cannot register any more callbacks: all 1024")));
    // The failed load's session closed its connection while unwinding, releasing the entries it had filled.
    CHECK(runtime.renode_pid() == -1);
    CHECK(callbacks_in_use() == before.in_use);
}

TEST_CASE("MECHSIM_REQUIRE_RENODE=1 turns a Renode test's skip into a failure", "[INV-020]") {
    const fs::path self = fs::read_symlink("/proc/self/exe");
    const auto run = [&self](const std::string& require) {
        const std::string command = "env -u MECHSIM_RENODE_PATH MECHSIM_REQUIRE_RENODE=" + require + " '" +
                                    self.string() + "' 'lockstep*' 2>&1";
        std::FILE* pipe = popen(command.c_str(), "r");
        REQUIRE(pipe != nullptr);
        std::string text;
        std::array<char, 4096> buffer{};
        std::size_t read = 0;
        while ((read = std::fread(buffer.data(), 1, buffer.size(), pipe)) > 0) {
            text.append(buffer.data(), read);
        }
        const int status = pclose(pipe);
        REQUIRE(WIFEXITED(status));
        return std::pair<int, std::string>{WEXITSTATUS(status), text};
    };
    // Catch2's exit status: 4 when every test ran was skipped, nonzero and not 4 when a test failed.
    const auto [skipped_status, skipped] = run("0");
    CHECK(skipped_status == 4);
    CHECK_THAT(skipped, ContainsSubstring("MECHSIM_RENODE_PATH is not set"));
    CHECK_THAT(skipped, !ContainsSubstring("MECHSIM_REQUIRE_RENODE=1 and"));
    const auto [failed_status, failed] = run("1");
    CHECK(failed_status != 0);
    CHECK(failed_status != 4);
    CHECK_THAT(failed, ContainsSubstring("MECHSIM_REQUIRE_RENODE=1 and MECHSIM_RENODE_PATH is not set"));
    CHECK_THAT(failed, ContainsSubstring("1 failed"));
}
