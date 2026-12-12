#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_exception.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "mechsim/controller/renode_controller_runtime.hpp"

using Catch::Matchers::ContainsSubstring;
using mechsim::controller::ControllerConfigError;
using mechsim::controller::RenodeControllerRuntime;
using mechsim::controller::RenodeRuntimeConfig;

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
