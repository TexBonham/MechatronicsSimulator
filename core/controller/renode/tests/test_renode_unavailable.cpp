#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_exception.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <type_traits>

#include "mechsim/controller/renode_controller_runtime.hpp"

using Catch::Matchers::ContainsSubstring;
using mechsim::controller::ControllerConfigError;
using mechsim::controller::RenodeControllerRuntime;
using mechsim::controller::RenodeRuntimeConfig;
using mechsim::controller::RenodeWorstTick;

// Hosts other than Linux (ADR 0019 decision 7): the emulated runtime is not built, and asking for it is refused naming
// the host.
TEST_CASE("emulated mode is refused by name on a host other than Linux", "[CTL-032]") {
    CHECK_FALSE(mechsim::controller::renode_runtime_available());
    REQUIRE_THROWS_MATCHES(RenodeControllerRuntime(RenodeRuntimeConfig{}), ControllerConfigError,
                           Catch::Matchers::MessageMatches(ContainsSubstring("emulated mode is not built on this host") &&
                                                           ContainsSubstring("Linux only")));
    REQUIRE_THROWS_AS(mechsim::controller::repl_peripheral_address("platform.repl", "mechsimI2CTarget"),
                      ControllerConfigError);
}

// Brief M5-K5c (K4d's review): the refusing build's worst_tick() returns zeros, the contract's value before any read, but
// no caller can reach it: the one constructor refuses by name and the runtime is neither default-constructible, copyable
// nor movable, so no instance exists to ask.
TEST_CASE("the refusing build's worst_tick() is unreachable: every way to an instance refuses", "[CTL-032]") {
    STATIC_REQUIRE_FALSE(std::is_default_constructible_v<RenodeControllerRuntime>);
    STATIC_REQUIRE_FALSE(std::is_copy_constructible_v<RenodeControllerRuntime>);
    STATIC_REQUIRE_FALSE(std::is_move_constructible_v<RenodeControllerRuntime>);
    STATIC_REQUIRE(std::is_nothrow_invocable_r_v<RenodeWorstTick, decltype(&RenodeControllerRuntime::worst_tick),
                                                 const RenodeControllerRuntime&>);
    const RenodeWorstTick zeros{};
    CHECK(zeros.tick_cycles == 0);
    CHECK(zeros.tick_period == 0);
    CHECK(zeros.burst_end_cycles == 0);
    CHECK(zeros.burst_period == 0);
    REQUIRE_THROWS_MATCHES(RenodeControllerRuntime(RenodeRuntimeConfig{}), ControllerConfigError,
                           Catch::Matchers::MessageMatches(ContainsSubstring("emulated mode is not built on this host")));
}
