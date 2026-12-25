#include "mechsim/engine/engine_error.hpp"

#include <sstream>
#include <string>
#include <utility>

namespace mechsim::engine {

namespace {

std::string format_message(double time, const std::string& cause) {
    std::ostringstream out;
    out.precision(17);
    out << "engine error at t = " << time << " s: " << cause;
    return out.str();
}

}  // namespace

EngineError::EngineError(double time, std::string cause)
    : std::runtime_error(format_message(time, cause)), time_(time), cause_(std::move(cause)) {}

double EngineError::time() const noexcept { return time_; }

const std::string& EngineError::cause() const noexcept { return cause_; }

DriftError::DriftError(double time, std::string cause, std::ptrdiff_t constraint)
    : EngineError(time, std::move(cause)), constraint_(constraint) {}

std::ptrdiff_t DriftError::constraint_index() const noexcept { return constraint_; }

CarriedLagError::CarriedLagError(double time, std::string subject, std::string numbers)
    : InvalidModelError(time, subject + "; take a longer step (" + numbers + ")"),
      subject_(std::move(subject)),
      numbers_(std::move(numbers)) {}

const std::string& CarriedLagError::subject() const noexcept {
    return subject_;
}

const std::string& CarriedLagError::numbers() const noexcept {
    return numbers_;
}

}  // namespace mechsim::engine
