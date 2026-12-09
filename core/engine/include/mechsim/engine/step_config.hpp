#pragma once

#include <cstdint>
#include <optional>

namespace mechsim::engine {

// The integrator tier of a run (ENG-003, ENG-055, ADR 0017): backward Euler (ADR 0013 option A) stays the default.
enum class IntegratorScheme : std::uint8_t { BackwardEuler, GeneralizedAlpha };

// The only step length literal in the engine (ENG-002); every other step comes from a run configuration.
struct StepConfig {
    static constexpr double default_step_s = 1e-3;
    static constexpr double default_symmetry_tolerance = 1e-12;  // ENG-049, relative
    // ADR 0017: the only accepted spectral radius at infinity in milestone 4; any other value is refused by name.
    static constexpr double default_rho_inf = 0.5;

    double h = default_step_s;                                // step length, s; finite and > 0
    double symmetry_tolerance = default_symmetry_tolerance;   // max |H - H^T| / max |H|; finite and >= 0
    IntegratorScheme scheme = IntegratorScheme::BackwardEuler;
    // Dimensionless; generalized_alpha only (unset there means default_rho_inf); set with backward_euler is refused.
    std::optional<double> rho_inf = std::nullopt;
};

}  // namespace mechsim::engine
