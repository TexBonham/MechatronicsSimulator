#pragma once

#include <Eigen/Core>
#include <Eigen/LU>
#include <cstdint>
#include <string>
#include <vector>

#include "mechsim/engine/state.hpp"

namespace mechsim::engine {

// Bilateral rows (ADR 0017, Bilateral rows): residual phi(q) and its velocity Jacobian, one key per row.
struct BilateralRows {
    Eigen::MatrixXd jacobian;          // m x nv
    Eigen::VectorXd residual;          // phi, m or rad
    std::vector<std::int64_t> keys;    // stable per row across steps; a row whose key goes away is removed
};

// Equation of motion: mass * dv/dt + bias = force, all in generalized coordinates.
struct DynamicsTerms {
    Eigen::MatrixXd mass;       // H(q), nv x nv, symmetric positive definite; kg or kg m^2
    Eigen::VectorXd bias;       // c(q, v): Coriolis, gravity, passive; N or N m
    Eigen::VectorXd force;      // f: applied, spring and damper forces; N or N m
    Eigen::MatrixXd stiffness;  // K = -df/dq, nv x nv; N/m or N m/rad
    Eigen::MatrixXd damping;    // D = -df/dv, nv x nv; N s/m or N m s/rad
    // The part of bias that is a Free body's frame transport (ENG-011): empty unless a Free body moves. The default
    // integrator solves with bias - transport and the provider's solve_constraints carries the velocity to the end
    // frame; the second-order tier uses bias whole.
    Eigen::VectorXd transport;  // N or N m
};

class DynamicsProvider {
public:
    virtual ~DynamicsProvider() = default;

    [[nodiscard]] virtual Eigen::Index position_size() const = 0;
    [[nodiscard]] virtual Eigen::Index velocity_size() const = 0;

    virtual void evaluate(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                          DynamicsTerms& terms) const = 0;

    // Returns q advanced by velocity v over h; non-Euclidean coordinates (quaternions) map here.
    [[nodiscard]] virtual Eigen::VectorXd integrate_positions(const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                                              double h) const = 0;

    // Velocity-level constraint solve after v += dv and before the position update (ADR 0013). system is the
    // integrator's H + h D + h^2 K at q; v is adjusted in place. Returns solver iterations; a provider whose solver
    // does not converge throws SolverNonConvergenceError with time t (the step start).
    virtual int solve_constraints(double /*t*/, double /*h*/, const Eigen::VectorXd& /*q*/,
                                  const Eigen::MatrixXd& /*system*/, Eigen::VectorXd& /*v*/) const {
        return 0;
    }

    // The same solve with the integrator's factorisation of system handed over, so a provider need not factor it
    // again (brief M4-P2b). The default ignores it; a wrapping provider that does not forward it keeps the old cost.
    virtual int solve_constraints_factored(double t, double h, const Eigen::VectorXd& q,
                                           const Eigen::MatrixXd& system,
                                           const Eigen::PartialPivLU<Eigen::MatrixXd>& /*factor*/,
                                           Eigen::VectorXd& v) const {
        return solve_constraints(t, h, q, system, v);
    }

    // Post-step projection onto the constraint manifold (ADR 0013); returns max drift corrected, m or rad.
    virtual double project(Eigen::VectorXd& /*q*/, Eigen::VectorXd& /*v*/) const { return 0.0; }

    // The projection the integrator calls; t is the step start for errors. Defaults to project(q, v).
    virtual double project_positions(double /*t*/, Eigen::VectorXd& q, Eigen::VectorXd& v) const {
        return project(q, v);
    }

    // Second-order tier hooks (ENG-055, ADR 0017). The provider's forces fall in three classes: smooth (evaluate's
    // f with its K and D), bilateral (bilateral_rows, always-active rows whose multipliers are smooth forces) and
    // unilateral (unilateral_elements: contact, limits, lock rows, rope transitions, efficiency loss). The defaults
    // describe a provider with smooth forces only.

    // Force-only evaluation at (q, v): fills mass, bias and force; stiffness and damping are left empty. It leaves
    // every record a later output reads exactly as the last evaluate left it.
    virtual void evaluate_forces(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                 DynamicsTerms& terms) const {
        evaluate(t, q, v, terms);
        terms.stiffness.resize(0, 0);
        terms.damping.resize(0, 0);
    }

    // The bilateral rows at q: d(residual)/dt = jacobian v; keys identify a row across steps and model changes.
    virtual void bilateral_rows(double /*t*/, const Eigen::VectorXd& /*q*/, BilateralRows& rows) const {
        rows.jacobian.resize(0, velocity_size());
        rows.residual.resize(0);
        rows.keys.clear();
    }

    // The tier's configuration update: q advanced by the velocity increment v h, exact for a constant body velocity
    // (the tier's predictor and its beta h^2 da correction). The default is integrate_positions, exact wherever that
    // is; a provider whose integrate_positions is not exact for a constant body velocity on a coordinate (the Free
    // joint's translation, moved along the end rotation for the whole step: the default tier's rule, ENG-011)
    // overrides it.
    [[nodiscard]] virtual Eigen::VectorXd integrate_positions_on_tier(const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                                                      double h) const {
        return integrate_positions(q, v, h);
    }

    // One name per unilateral element the model carries now; empty for a smooth model.
    [[nodiscard]] virtual std::vector<std::string> unilateral_elements() const { return {}; }

    // The tier's multipliers of rows (generalized force -J^T lambda), for the provider's outputs.
    virtual void record_multipliers(const BilateralRows& /*rows*/, const Eigen::VectorXd& /*lambda*/,
                                    double /*h*/) const {}

    // True when state is the static equilibrium the provider's static start produced (ENG-054); the tier then
    // starts from the smooth balance a_0 = M^-1 (f - c) instead of the filtered start.
    [[nodiscard]] virtual bool static_start_applied(const State& /*state*/) const { return false; }

protected:
    DynamicsProvider() = default;
    DynamicsProvider(const DynamicsProvider&) = default;
    DynamicsProvider(DynamicsProvider&&) = default;
    DynamicsProvider& operator=(const DynamicsProvider&) = default;
    DynamicsProvider& operator=(DynamicsProvider&&) = default;
};

}  // namespace mechsim::engine
