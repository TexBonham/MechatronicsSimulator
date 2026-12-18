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

// Unilateral rows of one coupled pass (ADR 0017, Unilateral elements and Coupled solve; brief M4-E12b). Row i has the
// end-of-step rate u_i = jacobian.row(i) v_{n+1} and the impulse y_i (the generalized impulse jacobian^T y); its law
// over the step is compliance_i y_i + u_i = target_i: soft rows (a contact point's spring and damper, a friction
// damper) with compliance > 0, rigid rows (a joint limit, the screw lock row) with 0. A one-sided row carries
// y_i >= 0 and is in the step's set by the end state; a two-sided row (a friction damper, a bilateral lock row) is
// always in it. Along every active row the position is backward Euler's q_n + h v_{n+1} (the mass-metric projection P
// over the whole set, brief M4-E12b-fix). Rows are in the step frame (DynamicsProvider::step_frame). An active row with
// exact_position >= 0 sets q[exact_position] and v[exact_velocity] to the values its law gives in exact arithmetic (a
// limit landing on its bound). A one-sided row with a finite upper bound (E10's stop row, brief M4-E12b2 Part C) has
// 0 <= y <= upper: at the bound the impulse is fixed at upper and the row's rate is free (u <= b), no exact values.
struct UnilateralRows {
    Eigen::MatrixXd jacobian;                  // m x nv
    Eigen::VectorXd compliance;                // c, impulse to rate: s/kg or s/(kg m^2)
    Eigen::VectorXd target;                    // b, m/s or rad/s
    Eigen::VectorXd spring_compliance;         // the law without its damper (a row held through a two-cycle)
    Eigen::VectorXd spring_target;
    std::vector<std::uint8_t> one_sided;
    std::vector<std::int64_t> keys;            // stable across the passes of one step
    std::vector<std::int64_t> records;         // the provider's own index for its outputs, -1 none
    std::vector<Eigen::Index> exact_position;  // q index or -1
    Eigen::VectorXd exact_value;
    std::vector<Eigen::Index> exact_velocity;  // v index or -1
    Eigen::VectorXd exact_rate;
    std::vector<std::string> names;            // the element, for errors
    Eigen::VectorXd upper;                     // impulse cap per row, +inf for none; empty: no row is capped

    [[nodiscard]] Eigen::Index size() const { return static_cast<Eigen::Index>(keys.size()); }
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

    // Brief M5-E17 (ENG-055 U37): evaluate_forces with the smooth forces' stiffness and damping at (q, v), the step's
    // start classes kept, for the tier's iterated smooth step (Newton). Default: evaluate_forces (K and D empty: the
    // iteration keeps the start's).
    virtual void evaluate_tangent(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                  DynamicsTerms& terms) const {
        evaluate_forces(t, q, v, terms);
    }

    // The bilateral rows at q: d(residual)/dt = jacobian v; keys identify a row across steps and model changes.
    virtual void bilateral_rows(double /*t*/, const Eigen::VectorXd& /*q*/, BilateralRows& rows) const {
        rows.jacobian.resize(0, velocity_size());
        rows.residual.resize(0);
        rows.keys.clear();
    }

    // One name per element the model carries now that the tier does not carry yet (ropes, transmission efficiency
    // below one, carried joints: brief E12b2); empty when the tier carries the whole model.
    [[nodiscard]] virtual std::vector<std::string> unilateral_elements() const { return {}; }

    // The tier's start-of-step evaluation: evaluate with the smooth class only (no contact, no joint or contact
    // friction: those are unilateral rows). The default is evaluate (a provider without unilateral rows).
    virtual void evaluate_smooth(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                 DynamicsTerms& terms) const {
        evaluate(t, q, v, terms);
    }

    // The candidate unilateral rows of a pass, in the step frame: every element at the step's start state, plus the
    // contact points the trial end configuration q_end (the previous pass's end) penetrates, their rows G B^T at q_end;
    // displacement is the step-frame tangent increment from the start to q_end (so a point's start depth along the
    // end's normal row g is d_end + g displacement). h is the step.
    virtual void unilateral_rows(double /*t*/, const State& /*start*/, const Eigen::VectorXd& /*q_end*/,
                                 const Eigen::VectorXd& /*displacement*/, double /*h*/, UnilateralRows& rows) const {
        rows = UnilateralRows{};
        rows.jacobian.resize(0, velocity_size());
    }

    // The step frame (brief M4-E12b-fix, derivation in integrator.hpp): w = B v for the configuration q of a step that
    // starts at q_n, and the transport term z of w' = B (v' + z) at q with step-frame velocity w. B is orthogonal and the
    // identity at q_n. Empty frame (the default) means B = I and z = 0: no coordinate moves with the step frame.
    virtual void step_frame(const Eigen::VectorXd& /*q_n*/, const Eigen::VectorXd& /*q*/, const Eigen::VectorXd& /*w*/,
                            Eigen::MatrixXd& frame, Eigen::VectorXd& rate) const {
        frame.resize(0, 0);
        rate.resize(0);
    }

    // The step frame's configuration update: the coordinates of q that step_frame moves are set to q_n advanced by the
    // step's whole tangent increment (in the step frame); every other coordinate is left as it is. The default does
    // nothing.
    virtual void step_frame_positions(const Eigen::VectorXd& /*q_n*/, const Eigen::VectorXd& /*increment*/,
                                      Eigen::VectorXd& /*q*/) const {}

    // Solves of the active set within one step before SolverNonConvergenceError (ENG-047's cap).
    [[nodiscard]] virtual int unilateral_pass_cap() const { return 50; }

    // The tier's multipliers of rows (generalized force -J^T lambda), for the provider's outputs.
    virtual void record_multipliers(const BilateralRows& /*rows*/, const Eigen::VectorXd& /*lambda*/,
                                    double /*h*/) const {}

    // The accepted pass's active unilateral rows, their impulses and the end velocity, for the provider's outputs.
    virtual void record_unilateral(const UnilateralRows& /*rows*/, const Eigen::VectorXd& /*impulse*/,
                                   const Eigen::VectorXd& /*v_end*/, double /*h*/) const {}

    // Brief M4-E12b2: true when an element's class (smooth or a unilateral row) at this step's start differs from
    // the class it had in the previous step's last solve; the tier then takes the start rule's a. Default: never.
    [[nodiscard]] virtual bool smooth_class_changed(const State& /*start*/) const { return false; }

    // Brief M5-E17 (ENG-055 U37, round 7 ruling 21): the owners of a smooth force the tier iterates within the step,
    // named for the error at the iteration cap ("rope 0, rope 2"), read after evaluate_smooth at the step's start;
    // empty: the smooth step is solved once. Default: none.
    [[nodiscard]] virtual std::string smooth_iteration() const { return {}; }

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
