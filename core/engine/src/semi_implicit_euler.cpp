#include <Eigen/Cholesky>
#include <Eigen/LU>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <string>
#include <utility>

#include "mechsim/engine/engine_error.hpp"
#include "mechsim/engine/integrator.hpp"

namespace mechsim::engine {

namespace {

void require_square(const Eigen::MatrixXd& m, Eigen::Index n, double t, const std::string& name) {
    if (m.rows() != n || m.cols() != n) {
        throw InvalidModelError(t, name + " is not nv x nv");
    }
}

void require_size(const Eigen::VectorXd& x, Eigen::Index n, double t, const std::string& name) {
    if (x.size() != n) {
        throw InvalidModelError(t, name + " has the wrong size");
    }
}

void require_finite(const Eigen::VectorXd& x, double t, const std::string& name) {
    if (!x.allFinite()) {
        throw NonFiniteStateError(t, name + " is not finite");
    }
}

bool same(const Eigen::MatrixXd& a, const Eigen::MatrixXd& b) {
    if (a.rows() != b.rows() || a.cols() != b.cols()) {
        return false;
    }
    if (a.size() == 0) {
        return true;
    }
    return std::memcmp(a.data(), b.data(), static_cast<std::size_t>(a.size()) * sizeof(double)) == 0;
}

}  // namespace

SemiImplicitEuler::SemiImplicitEuler(StepConfig config) : config_(config) {
    if (!std::isfinite(config_.h) || config_.h <= 0.0) {
        throw InvalidConfigError(0.0, "step length h must be finite and positive");
    }
    if (!std::isfinite(config_.symmetry_tolerance) || config_.symmetry_tolerance < 0.0) {
        throw InvalidConfigError(0.0, "mass matrix symmetry tolerance must be finite and non-negative");
    }
}

const StepConfig& SemiImplicitEuler::config() const noexcept { return config_; }

StepHealth SemiImplicitEuler::step(const DynamicsProvider& provider, State& state) {
    const double t = state.t;
    const double h = config_.h;
    const Eigen::Index nq = provider.position_size();
    const Eigen::Index nv = provider.velocity_size();
    require_size(state.q, nq, t, "q");
    require_size(state.v, nv, t, "v");

    terms_.transport.resize(0);
    provider.evaluate(t, state.q, state.v, terms_);
    require_square(terms_.mass, nv, t, "mass matrix");
    require_square(terms_.stiffness, nv, t, "stiffness Jacobian");
    require_square(terms_.damping, nv, t, "damping Jacobian");
    require_size(terms_.bias, nv, t, "bias force");
    require_size(terms_.force, nv, t, "applied force");
    if (terms_.transport.size() != 0) {
        require_size(terms_.transport, nv, t, "transport force");
    }

    Eigen::VectorXd v_new = state.v;
    int iterations = 0;
    if (nv > 0) {
        if (!terms_.mass.allFinite()) {
            throw NonFiniteStateError(t, "mass matrix is not finite");
        }
        const double asymmetry = (terms_.mass - terms_.mass.transpose()).cwiseAbs().maxCoeff();
        if (asymmetry > config_.symmetry_tolerance * terms_.mass.cwiseAbs().maxCoeff()) {
            throw InvalidModelError(t, "mass matrix is not symmetric");
        }
        const Eigen::MatrixXd lower = terms_.mass.selfadjointView<Eigen::Lower>();
        if (!same(lower, checked_mass_)) {
            const Eigen::LLT<Eigen::MatrixXd> mass_check(lower);
            if (mass_check.info() != Eigen::Success) {
                throw InvalidModelError(t, "mass matrix is not positive definite");
            }
            checked_mass_ = lower;
        }
        const Eigen::MatrixXd system = lower + h * terms_.damping + (h * h) * terms_.stiffness;
        Eigen::VectorXd rhs;
        if (terms_.transport.size() == 0) {
            rhs = h * (terms_.force - terms_.bias) - (h * h) * (terms_.stiffness * state.v);
        } else {
            rhs = h * (terms_.force - (terms_.bias - terms_.transport)) - (h * h) * (terms_.stiffness * state.v);
        }
        if (!same(system, factored_system_)) {
            factored_system_.resize(0, 0);
            factor_.compute(system);
            factored_system_ = system;
        }
        const Eigen::VectorXd dv = factor_.solve(rhs);
        require_finite(dv, t, "velocity increment dv");
        v_new += dv;
        iterations = provider.solve_constraints_factored(t, h, state.q, system, factor_, v_new);
        require_finite(v_new, t, "constrained v");
    }

    Eigen::VectorXd q_new = provider.integrate_positions(state.q, v_new, h);
    require_size(q_new, nq, t, "integrated q");
    const double drift = provider.project_positions(t, q_new, v_new);
    if (!std::isfinite(drift)) {
        throw NonFiniteStateError(t, "constraint drift is not finite");
    }
    require_finite(q_new, t, "q");
    require_finite(v_new, t, "v");

    state.q = std::move(q_new);
    state.v = std::move(v_new);
    state.t = t + h;

    StepHealth health;
    health.max_constraint_drift = drift;
    health.iterations = iterations;
    health.time = state.t;
    health.step = h;
    return health;
}

}  // namespace mechsim::engine
