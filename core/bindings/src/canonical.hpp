#pragma once

#include <pybind11/pybind11.h>

#include <optional>
#include <string>

#include "mechsim/kernel/coupling.hpp"

namespace mechsim::bindings {

// The canonical text of a coupling payload that `payload_digest` hashes (REC-028), built from the C++ value: the
// bytes `json.dumps(_canonical(value), sort_keys=True, separators=(",", ":"))` gives for the value's bound Python
// form. Objects are their public bound fields in name order, floats Python's `repr` (shortest round trip) as JSON
// strings, enums their Python `str`, integers decimal, strings ASCII with JSON escapes. Takes the GIL for enum names.
// Throws std::invalid_argument for a payload kind with no Python form or a string that is not UTF-8.
[[nodiscard]] std::string canonical_payload_text(const kernel::CouplingValue& value);

// The same text for a bound payload instance (PhysicsOutputs, PhysicsInputs, PinInputs, PinOutputs, OperatorCommands,
// ModelChangeRequests); nullopt for anything else, which the Python canonical form handles.
[[nodiscard]] std::optional<std::string> canonical_object_text(const pybind11::handle& value);

// Python's repr of a double (tests prove equality on edge values).
[[nodiscard]] std::string python_float_repr(double value);

}  // namespace mechsim::bindings
