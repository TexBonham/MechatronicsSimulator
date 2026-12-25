#pragma once

#include <cstddef>
#include <stdexcept>
#include <string>

namespace mechsim::engine {

class EngineError : public std::runtime_error {
public:
    EngineError(double time, std::string cause);

    [[nodiscard]] double time() const noexcept;
    [[nodiscard]] const std::string& cause() const noexcept;

private:
    double time_;
    std::string cause_;
};

class NonFiniteStateError : public EngineError {
public:
    using EngineError::EngineError;
};

class SolverNonConvergenceError : public EngineError {
public:
    using EngineError::EngineError;
};

// A step that settled but whose answer the model cannot carry at this step length (rope.hpp, Energy from nothing).
class UnresolvedStepError : public EngineError {
public:
    using EngineError::EngineError;
};

// Constraint drift past the threshold (ENG-024); carries the offending constraint's index.
class DriftError : public EngineError {
public:
    DriftError(double time, std::string cause, std::ptrdiff_t constraint);

    [[nodiscard]] std::ptrdiff_t constraint_index() const noexcept;

private:
    std::ptrdiff_t constraint_;
};

class InvalidModelError : public EngineError {
public:
    using EngineError::EngineError;
};

// The check of the carried loads at the first step (ENG-052): the step is too short for the loads' one-step lag. The
// cause is `subject`, what is wrong and what to do, `numbers` (what the check found); a caller that knows which step
// lengths the check takes says that in the middle one's place.
class CarriedLagError : public InvalidModelError {
public:
    CarriedLagError(double time, std::string subject, std::string numbers);

    [[nodiscard]] const std::string& subject() const noexcept;
    [[nodiscard]] const std::string& numbers() const noexcept;

private:
    std::string subject_;
    std::string numbers_;
};

// Raised before any step, so its time is 0.
class InvalidConfigError : public EngineError {
public:
    using EngineError::EngineError;
};

}  // namespace mechsim::engine
