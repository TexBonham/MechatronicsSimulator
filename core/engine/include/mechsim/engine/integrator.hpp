#pragma once

#include <Eigen/Cholesky>
#include <Eigen/LU>
#include <Eigen/QR>
#include <cstdint>
#include <memory>
#include <vector>

#include "mechsim/engine/dynamics_provider.hpp"
#include "mechsim/engine/state.hpp"
#include "mechsim/engine/step_config.hpp"
#include "mechsim/engine/step_health.hpp"

namespace mechsim::engine {

class Integrator {
public:
    virtual ~Integrator() = default;

    [[nodiscard]] virtual const StepConfig& config() const noexcept = 0;

    // Advances state by one step; state is untouched when it throws EngineError.
    virtual StepHealth step(const DynamicsProvider& provider, State& state) = 0;

protected:
    Integrator() = default;
    Integrator(const Integrator&) = default;
    Integrator(Integrator&&) = default;
    Integrator& operator=(const Integrator&) = default;
    Integrator& operator=(Integrator&&) = default;
};

// ADR 0013 option A: (H + h D + h^2 K) dv = h (f - c) - h^2 K v; v += dv; q = integrate_positions(q, v, h).
class SemiImplicitEuler final : public Integrator {
public:
    explicit SemiImplicitEuler(StepConfig config);

    [[nodiscard]] const StepConfig& config() const noexcept override;
    StepHealth step(const DynamicsProvider& provider, State& state) override;

private:
    StepConfig config_;
    DynamicsTerms terms_;
    // Reuse keyed by bitwise equality of the matrix (brief M4-P2b): the last mass matrix that passed the positive
    // definiteness check, and the last system matrix with its LU. An equal matrix has the same outcome and factors.
    Eigen::MatrixXd checked_mass_;
    Eigen::MatrixXd factored_system_;
    Eigen::PartialPivLU<Eigen::MatrixXd> factor_;
};

// Chung and Hulbert (1993) in rho_inf: alpha_m = (2 rho - 1) / (rho + 1), alpha_f = rho / (rho + 1),
// gamma = 1/2 - alpha_m + alpha_f, beta = (1 - alpha_m + alpha_f)^2 / 4; rho_inf 0.5 gives 0, 1/3, 5/6, 4/9.
struct GeneralizedAlphaParameters {
    double rho_inf = StepConfig::default_rho_inf;
    double alpha_m = 0.0;
    double alpha_f = 0.0;
    double gamma = 0.0;
    double beta = 0.0;

    [[nodiscard]] static GeneralizedAlphaParameters from_rho_inf(double rho_inf);
};

// ADR 0017 option (b), the second-order tier (ENG-055), smooth part (brief M4-E12a). One step, from (q_n, v_n) and
// the carried algorithmic acceleration a_n and bilateral multipliers lambda_n, in the step frame w = B v (below):
//   predictor  q_p = q_n + h v_n + (h^2 / 2) a_n (integrate_positions(q_n, v_n + (h / 2) a_n, h), then
//              step_frame_positions(q_n, h v_n + (h^2 / 2) a_n)), v_p = v_n + h a_n;
//   residual   r = (1 - alpha_f)[M_w(q_p) a_n - F_w(q_p, v_p)] + alpha_f [M(q_n) a_n - F_w(q_n, v_n)
//              + J(q_n)^T lambda_n];
//   matrix     S = (1 - alpha_m) M(q_n) + (1 - alpha_f)(gamma h D_n + beta h^2 K_n);
//   saddle     S da + (1 - alpha_f) J_w(q_p)^T lambda = -r, J_w(q_p) beta h^2 da = -phi(q_p), by the Schur complement
//              J S^-1 J^T (minimum-norm on dependent rows);
//   update     q_{n+1} = integrate_positions(q_p, beta h da, h) (= q_p + beta h^2 da on Euclidean coordinates), then
//              step_frame_positions(q_n, Delta) with Delta = h v_n + (h^2 / 2) a_n + beta h^2 da;
//              w_{n+1} = v_p + gamma h da, a = a_n + da, lambda_{n+1} = lambda; v_{n+1} = B_e^T w_{n+1} and the
//              carried a_{n+1} = B_e^T a, B_e = B(q_{n+1});
//   then the provider's position projection and the velocity projection onto J(q_{n+1}) v = 0 in the metric of
//   M(q_n). The carried a and lambda belong to the state the last step ended on: a step from any other state
//   (the first, or after the caller replaced the state) starts afresh: a_0 = A^-1 (F_w - h K v_0),
//   A = M + h D + h^2 K, with J a_0 = -Jdot v_0 (central difference of J along v_0 over +-h) and lambda_0 from the
//   same saddle point; after a static start (DynamicsProvider::static_start_applied) A = M and the h K v_0 term goes.
//   A step repeated from the state the last step started from (rope passes, a re-solve) reuses that start's a and
//   lambda; any other restart is counted (StepHealth::scheme_restarts).
// Step frame (brief M4-E12b-fix; DynamicsProvider::step_frame). A Free joint's velocity is body-frame (omega_b, v_b);
// v_b' = R^T p'' - omega_b x v_b carries the transport term of a rotating frame, which the tier evaluated at the
// predictor's omega and v and the impulse then changed, so a body spinning in contact gained -(h^2 / 6) omega x g per
// step (reviewer's probe). For the whole step its linear velocity lives in the body frame at t_n: E = R_n^T R(q),
// B = blkdiag(I, E) on the joint's six coordinates (the angular block stays in body rates), w = B v. Then w_lin =
// R_n^T p' and w' = B (v' + z), z = (0, omega_b x v_b): the frame's transport term, which the step frame removes, so
//   M_w w' = F_w, M_w = B M B^T, F_w = B [(f - c) + M z], rows G_w = G B^T (G w-free: G v = G B^T w),
// is the same equation of motion in coordinates that do not rotate within the step: the linear block is the
// translational equation in a fixed frame, and the scheme on it is generalized-alpha on a smooth ODE, second order
// (the reviewer's frame.py: self-convergence ratios 3.999 for a torque-free asymmetric body; the spinning sphere's
// drift 2e-16 against h omega g t / 6). The configuration follows the same frame: p = p_n + R_n Delta_lin is exact
// for the step-frame increment, R = R_n exp(Delta_ang^) the exponential map of the body-rate increment, one update
// from q_n with the step's whole Delta (this replaces E12a2's integrate_positions_on_tier, the SE(3) exponential of
// the body twist, which the step frame makes exact: no V(phi) and no row transport is left). At the step's end the
// orthogonal B_e^T takes w and a back to the joint's frame at t_{n+1}, the next step's start frame (B = I there); the
// carry is exact: R_{n+1}^T (R v_b)' = E_e^T R_n^T (R v_b)', so the stored a of a Free joint is the body components of
// the inertial acceleration, v_b' + omega_b x v_b, not dv_b / dt (GeneralizedAlpha::acceleration). Other joints, and a
// model without a Free joint, step exactly as before (B empty).
// Bias at the coupled end state (brief M4-E12b-fix2). The balance takes the smooth forces at the step's end,
// linearised: F(q, v) = F* - K (q - q*) - D (v - v*), with (q*, v*) the predictor in the smooth step. K and D carry the
// springs and dampers only; the bias c (Coriolis and gyroscopic terms, quadratic in v) has no Jacobian in D. Where a
// unilateral row is active its impulse removes from v_p most of h a_n, so c(v_p) is the bias of a rate the body never
// has: a held light box carried a gyroscopic torque from h alpha and settled 5.19e-2 rad off at 1 ms (reviewer's case
// H; O(h^2), a consistent but wrong balance). Rule: on a step whose accepted set has an active row, evaluate_forces once
// more at the accepted pass's end (q_1, v_1) and solve the coupled system once more with the same set and
//   r* = (1 - af)[M_w(q_1) a_n - F_w(q_1, v_1) - K (Delta_1 - Delta_p) - D (v_1 - v_p)] + af [the start terms],
// Delta_1 - Delta_p the step-frame tangent from q_p to q_1: the system's K and D terms keep acting on (q - q_p, v - v_p),
// so the forces are now linearised about (q_1, v_1). Forces linear in v (joint, drive, weld and transmission dampers)
// cancel exactly against the D term; what changes is c (and the step frame's M z). Order: the residual bias error is
// dc/dv (v_2 - v_1); v_2 - v_1 is the response to the first error through the step, so one correction multiplies the
// error by O(h omega): from O(h^2) to O(h^3) (the case's tail falls by 13.4 and 10.6 per halving; the mean tilt goes
// from 5.19e-2 to 1.5e-7 rad). Two solves, fixed (determinism; no iteration to convergence). A step with no active
// row takes no correction: the smooth step bit for bit. Cost: one evaluate_forces and one coupled solve more on a step
// with an active row, none on a step without.
class GeneralizedAlpha final : public Integrator {
public:
    explicit GeneralizedAlpha(StepConfig config);

    [[nodiscard]] const StepConfig& config() const noexcept override;
    StepHealth step(const DynamicsProvider& provider, State& state) override;

    [[nodiscard]] const GeneralizedAlphaParameters& parameters() const noexcept;
    // The carried state after the last step: a (size nv) and the bilateral multipliers in the order of keys.
    [[nodiscard]] const Eigen::VectorXd& acceleration() const noexcept;
    [[nodiscard]] const Eigen::VectorXd& multipliers() const noexcept;
    [[nodiscard]] const std::vector<std::int64_t>& multiplier_keys() const noexcept;
    // Fresh starts taken so far (the start rule above), and of those the restarts: starts from a state that is
    // neither the last step's end nor its start after a step was taken (StepHealth::scheme_restarts per step).
    [[nodiscard]] int starts() const noexcept;
    [[nodiscard]] int restarts() const noexcept;

    struct Carried {
        bool valid = false;
        bool fresh = false;  // from the start rule this step (no class-change force applies)
        State state;
        Eigen::VectorXd acceleration;
        Eigen::VectorXd multipliers;
        std::vector<std::int64_t> keys;
    };

private:
    // The smooth step's pieces the coupled unilateral solve (brief M4-E12b) builds on.
    struct Coupling {
        const DynamicsProvider& provider;
        const Eigen::MatrixXd& mass;
        const Eigen::LLT<Eigen::MatrixXd>& mass_llt;
        const Eigen::MatrixXd& system;
        const Eigen::PartialPivLU<Eigen::MatrixXd>& system_lu;
        const Eigen::VectorXd& residual;
        const Eigen::MatrixXd& stiffness;
        const Eigen::MatrixXd& damping;
        const BilateralRows& bilateral;
        const Eigen::VectorXd& a_n;
        const Eigen::VectorXd& v_n;
        const Eigen::VectorXd& v_p;
        const Eigen::VectorXd& predicted;  // h v_n + (h^2 / 2) a_n, the predictor's tangent increment from q_n
        const Eigen::VectorXd& q_n;
        const Eigen::VectorXd& q_p;
    };
    struct Solution {
        Eigen::VectorXd q;
        Eigen::VectorXd v;
        Eigen::VectorXd a;
        Eigen::VectorXd multipliers;
        Eigen::VectorXd impulse;
        Eigen::VectorXd increment;  // the velocity-space increment applied to q_p over h
    };
    // The factors of one coupled pass that do not depend on the smooth residual r (brief M4-E12b-fix3): the bias
    // correction re-solves the same set with a new r by back-substitution only.
    struct Factors {
        Eigen::MatrixXd w;
        Eigen::MatrixXd a_a;
        Eigen::MatrixXd a_y;
        Eigen::VectorXd e_0;
        Eigen::MatrixXd response;
        Eigen::MatrixXd left;
        Eigen::VectorXd rhs_rows;
        Eigen::PartialPivLU<Eigen::MatrixXd> coupled_lu;
        bool smooth_block = true;
        Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> schur;
        std::vector<std::uint8_t> capped;  // per row: impulse fixed at its upper bound (brief M4-E12b2 Part C)
    };
    [[nodiscard]] Factors factor(const Coupling& c, const UnilateralRows& rows,
                                 const std::vector<std::uint8_t>& capped) const;
    [[nodiscard]] Solution solve(const Coupling& c, const UnilateralRows& rows, const Factors& f) const;

    StepConfig config_;
    GeneralizedAlphaParameters parameters_;
    Carried start_;
    Carried end_;
    int starts_ = 0;
    int restarts_ = 0;
    DynamicsTerms terms_;
    DynamicsTerms predictor_;
    DynamicsTerms corrector_;
};

// Throws InvalidConfigError when config's scheme fields are inconsistent: rho_inf set with backward_euler, or any
// rho_inf other than StepConfig::default_rho_inf with generalized_alpha (ADR 0017, milestone 4).
void validate_scheme(const StepConfig& config);

// The configuration path: validate_scheme, then SemiImplicitEuler for backward_euler (bit-identical to constructing
// it directly, invariant 6) or GeneralizedAlpha.
[[nodiscard]] std::unique_ptr<Integrator> make_integrator(const StepConfig& config);

// The configuration path with the model: make_integrator(config), and on the tier require_smooth_tier(provider, 0)
// first, so an element the model holds at configuration is refused there; the per-step check stays for elements that
// appear mid-run.
[[nodiscard]] std::unique_ptr<Integrator> make_integrator(const StepConfig& config, const DynamicsProvider& provider);

// Throws InvalidConfigError at time t naming the first unilateral element of provider and the count of the rest
// (the tier does not carry them until E12b); no-op for a smooth provider.
void require_smooth_tier(const DynamicsProvider& provider, double t);

}  // namespace mechsim::engine
