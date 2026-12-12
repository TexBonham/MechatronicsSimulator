#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "mechsim/controller/renode_controller_runtime.hpp"
#include "mechsim/signals/component_base.hpp"

namespace fs = std::filesystem;
using Catch::Matchers::ContainsSubstring;
using mechsim::controller::ChannelAssignment;
using mechsim::controller::ControllerConfigError;
using mechsim::controller::ControllerError;
using mechsim::controller::FirmwareImage;
using mechsim::controller::PinInputs;
using mechsim::controller::PinOutputs;
using mechsim::controller::PinSlot;
using mechsim::controller::RenodeControllerRuntime;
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

// Skips with one reason when the run has no Renode or no target image (the emulated CI job sets both).
bool renode_ready() {
    if (renode_path().empty()) {
        SKIP("MECHSIM_RENODE_PATH is not set: the Renode tests run in the emulated job");
    }
    if (!fs::is_regular_file(stub_elf())) {
        SKIP("no stm32h7 target image at " + stub_elf().string() + ": build the firmware's stm32h7 preset");
    }
    return true;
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
    SECTION("a slot this runtime does not wire yet") {
        RenodeRuntimeConfig config = base_config("config");
        config.channels.add(ChannelAssignment{"encoder_a", PinSlot::counter_delta, 0});
        config.pins.push_back(RenodePinHandle{PinSlot::counter_delta, 0, "gpioPortA", 15});
        RenodeControllerRuntime runtime(config);
        CHECK_THROWS_WITH(runtime.load(image), ContainsSubstring("counter_delta is not wired"));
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
        SKIP("no stm32h7 target image at " + stub_elf().string());
    }
    CHECK(mechsim::controller::elf_symbol_address(stub_elf(), "mechsim_board_debug") == 0x20000000U);
    CHECK(mechsim::controller::elf_symbol_address(stub_elf(), "mechsim_board_constants") == 0x08000400U);
    CHECK_FALSE(mechsim::controller::elf_symbol_address(stub_elf(), "no_such_symbol").has_value());
}

// ===== With Renode ======================================================================================================

TEST_CASE("lockstep: one period of virtual time and one firmware tick per kernel tick", "[CTL-008][CTL-016][CTL-018][CTL-028][CTL-029][CTL-030][FW-034][FW-037]") {
    REQUIRE(renode_ready());
    RenodeControllerRuntime runtime(base_config("lockstep"));
    runtime.load(FirmwareImage{stub_elf().string(), tick_hz});
    std::ifstream script(runtime.session_dir() / "start.resc");
    std::string first_line;
    std::getline(script, first_line);
    CHECK(first_line == "emulation SetSeed " + std::to_string(runtime.renode_seed()));
    CHECK_THAT(runtime.session_dir().string(), ContainsSubstring("renode-controller"));
    const std::uint64_t start_us = runtime.virtual_time_us();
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
}

TEST_CASE("freeze advances no virtual time and publishes held levels", "[CTL-008][CTL-011]") {
    REQUIRE(renode_ready());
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
    REQUIRE(renode_ready());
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
    REQUIRE(renode_ready());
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
