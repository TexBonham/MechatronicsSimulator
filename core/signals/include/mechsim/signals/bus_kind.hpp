#pragma once

#include <cstdint>

// The serial bus kinds (ADR 0018), apart from the bus engine so the pin table, which the controller side includes,
// reaches no signal-layer or physical-state header (CTL-014, invariant 1).
namespace mechsim::signals {

enum class BusKind : std::uint8_t { i2c, spi };

}  // namespace mechsim::signals
