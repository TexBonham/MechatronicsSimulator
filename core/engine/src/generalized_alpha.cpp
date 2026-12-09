#include <Eigen/Cholesky>
#include <Eigen/LU>
#include <Eigen/QR>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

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

bool same(const Eigen::VectorXd& a, const Eigen::VectorXd& b) {
    return a.size() == b.size() && (a.array() == b.array()).all();
}

bool same_state(const State& a, const State& b) {
    return a.t == b.t && same(a.q, b.q) && same(a.v, b.v);
}

void check_terms(const DynamicsTerms& terms, Eigen::Index nv, double t, bool jacobians) {
    require_square(terms.mass, nv, t, "mass matrix");
    if (jacobians) {
        require_square(terms.stiffness, nv, t, "stiffness Jacobian");
        require_square(terms.damping, nv, t, "damping Jacobian");
    }
    require_size(terms.bias, nv, t, "bias force");
    require_size(terms.force, nv, t, "applied force");
    if (!terms.mass.allFinite()) {
        throw NonFiniteStateError(t, "mass matrix is not finite");
    }
}

// Values of `from` placed at the positions of `keys` (zero where a key is new); values whose key is gone drop.
Eigen::VectorXd align(const Eigen::VectorXd& from, const std::vector<std::int64_t>& from_keys,
                      const std::vector<std::int64_t>& keys) {
    Eigen::VectorXd out = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(keys.size()));
    for (std::size_t i = 0; i < keys.size(); ++i) {
        for (std::size_t j = 0; j < from_keys.size(); ++j) {
            if (from_keys[j] == keys[i]) {
                out[static_cast<Eigen::Index>(i)] = from[static_cast<Eigen::Index>(j)];
                break;
            }
        }
    }
    return out;
}

Eigen::MatrixXd align_rows(const BilateralRows& from, const std::vector<std::int64_t>& keys, Eigen::Index nv) {
    Eigen::MatrixXd out = Eigen::MatrixXd::Zero(static_cast<Eigen::Index>(keys.size()), nv);
    for (std::size_t i = 0; i < keys.size(); ++i) {
        for (std::size_t j = 0; j < from.keys.size(); ++j) {
            if (from.keys[j] == keys[i]) {
                out.row(static_cast<Eigen::Index>(i)) = from.jacobian.row(static_cast<Eigen::Index>(j));
                break;
            }
        }
    }
    return out;
}

void check_rows(const BilateralRows& rows, Eigen::Index nv, double t) {
    const auto m = static_cast<Eigen::Index>(rows.keys.size());
    if (rows.jacobian.rows() != m || rows.jacobian.cols() != nv || rows.residual.size() != m) {
        throw InvalidModelError(t, "bilateral rows have inconsistent sizes");
    }
    if (!rows.jacobian.allFinite() || !rows.residual.allFinite()) {
        throw NonFiniteStateError(t, "bilateral rows are not finite");
    }
}

struct SaddleSolution {
    Eigen::VectorXd primal;
    Eigen::VectorXd multipliers;
};

// A x + scale J^T y = b, J x = g, through the Schur complement J A^-1 J^T (minimum-norm y on dependent rows).
SaddleSolution solve_saddle(const Eigen::PartialPivLU<Eigen::MatrixXd>& lu, const Eigen::MatrixXd& jacobian,
                            double scale, const Eigen::VectorXd& b, const Eigen::VectorXd& g) {
    SaddleSolution out;
    const Eigen::VectorXd z = lu.solve(b);
    if (jacobian.rows() == 0) {
        out.primal = z;
        out.multipliers = Eigen::VectorXd::Zero(0);
        return out;
    }
    const Eigen::MatrixXd response = lu.solve(jacobian.transpose());
    const Eigen::MatrixXd schur = jacobian * response;
    const Eigen::VectorXd scaled = Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd>(schur).solve(
        jacobian * z - g);
    out.multipliers = scaled / scale;
    out.primal = z - response * scaled;
    return out;
}

}  // namespace

GeneralizedAlphaParameters GeneralizedAlphaParameters::from_rho_inf(double rho_inf) {
    GeneralizedAlphaParameters p;
    p.rho_inf = rho_inf;
    p.alpha_m = (2.0 * rho_inf - 1.0) / (rho_inf + 1.0);
    p.alpha_f = rho_inf / (rho_inf + 1.0);
    p.gamma = 0.5 - p.alpha_m + p.alpha_f;
    const double sum = 1.0 - p.alpha_m + p.alpha_f;
    p.beta = 0.25 * sum * sum;
    return p;
}

void validate_scheme(const StepConfig& config) {
    if (config.scheme == IntegratorScheme::BackwardEuler) {
        if (config.rho_inf.has_value()) {
            throw InvalidConfigError(0.0, "rho_inf is set but the integrator is backward_euler; rho_inf belongs to "
                                          "generalized_alpha only (ADR 0017)");
        }
        return;
    }
    if (config.scheme != IntegratorScheme::GeneralizedAlpha) {
        throw InvalidConfigError(0.0, "integrator scheme is neither backward_euler nor generalized_alpha");
    }
    if (config.rho_inf.has_value() && *config.rho_inf != StepConfig::default_rho_inf) {
        throw InvalidConfigError(0.0, "rho_inf " + std::to_string(*config.rho_inf) +
                                          " is not accepted: generalized_alpha takes rho_inf 0.5 only until another "
                                          "value is validated (ADR 0017)");
    }
}

std::unique_ptr<Integrator> make_integrator(const StepConfig& config) {
    validate_scheme(config);
    if (config.scheme == IntegratorScheme::GeneralizedAlpha) {
        return std::make_unique<GeneralizedAlpha>(config);
    }
    return std::make_unique<SemiImplicitEuler>(config);
}

std::unique_ptr<Integrator> make_integrator(const StepConfig& config, const DynamicsProvider& provider) {
    validate_scheme(config);
    if (config.scheme == IntegratorScheme::GeneralizedAlpha) {
        require_smooth_tier(provider, 0.0);
    }
    return make_integrator(config);
}

void require_smooth_tier(const DynamicsProvider& provider, double t) {
    const std::vector<std::string> elements = provider.unilateral_elements();
    if (elements.empty()) {
        return;
    }
    std::string message = "generalized_alpha does not carry this element yet (E12b): " + elements.front();
    if (elements.size() > 1) {
        message += " and " + std::to_string(elements.size() - 1) + " more";
    }
    message += "; run this model with backward_euler";
    throw InvalidConfigError(t, message);
}

GeneralizedAlpha::GeneralizedAlpha(StepConfig config) : config_(config) {
    if (!std::isfinite(config_.h) || config_.h <= 0.0) {
        throw InvalidConfigError(0.0, "step length h must be finite and positive");
    }
    if (!std::isfinite(config_.symmetry_tolerance) || config_.symmetry_tolerance < 0.0) {
        throw InvalidConfigError(0.0, "mass matrix symmetry tolerance must be finite and non-negative");
    }
    if (config_.scheme != IntegratorScheme::GeneralizedAlpha) {
        throw InvalidConfigError(0.0, "GeneralizedAlpha needs the generalized_alpha scheme in its configuration");
    }
    validate_scheme(config_);
    config_.rho_inf = config_.rho_inf.value_or(StepConfig::default_rho_inf);
    parameters_ = GeneralizedAlphaParameters::from_rho_inf(*config_.rho_inf);
}

const StepConfig& GeneralizedAlpha::config() const noexcept { return config_; }

const GeneralizedAlphaParameters& GeneralizedAlpha::parameters() const noexcept { return parameters_; }

const Eigen::VectorXd& GeneralizedAlpha::acceleration() const noexcept { return end_.acceleration; }

const Eigen::VectorXd& GeneralizedAlpha::multipliers() const noexcept { return end_.multipliers; }

const std::vector<std::int64_t>& GeneralizedAlpha::multiplier_keys() const noexcept { return end_.keys; }

int GeneralizedAlpha::starts() const noexcept { return starts_; }

int GeneralizedAlpha::restarts() const noexcept { return restarts_; }

StepHealth GeneralizedAlpha::step(const DynamicsProvider& provider, State& state) {
    const double t = state.t;
    const double h = config_.h;
    const GeneralizedAlphaParameters& p = parameters_;
    const Eigen::Index nq = provider.position_size();
    const Eigen::Index nv = provider.velocity_size();
    require_size(state.q, nq, t, "q");
    require_size(state.v, nv, t, "v");
    require_smooth_tier(provider, t);

    provider.evaluate(t, state.q, state.v, terms_);
    check_terms(terms_, nv, t, true);

    Eigen::VectorXd q_new;
    Eigen::VectorXd v_new = state.v;
    Eigen::VectorXd a_new = Eigen::VectorXd::Zero(nv);
    Eigen::VectorXd lambda_new = Eigen::VectorXd::Zero(0);
    std::vector<std::int64_t> keys_new;
    Carried start;
    int restarted = 0;
    Eigen::LLT<Eigen::MatrixXd> mass_llt;
    if (nv == 0) {
        q_new = provider.integrate_positions(state.q, v_new, h);
        require_size(q_new, nq, t, "integrated q");
    } else {
        const double asymmetry = (terms_.mass - terms_.mass.transpose()).cwiseAbs().maxCoeff();
        if (asymmetry > config_.symmetry_tolerance * terms_.mass.cwiseAbs().maxCoeff()) {
            throw InvalidModelError(t, "mass matrix is not symmetric");
        }
        const Eigen::MatrixXd mass = terms_.mass.selfadjointView<Eigen::Lower>();
        mass_llt.compute(mass);
        if (mass_llt.info() != Eigen::Success) {
            throw InvalidModelError(t, "mass matrix is not positive definite");
        }
        const Eigen::VectorXd net = terms_.force - terms_.bias;
        BilateralRows rows_n;
        provider.bilateral_rows(t, state.q, rows_n);
        check_rows(rows_n, nv, t);

        if (end_.valid && same_state(state, end_.state)) {
            start = end_;
        } else if (start_.valid && same_state(state, start_.state)) {
            start = start_;
        } else {
            const bool balanced = provider.static_start_applied(state);
            Eigen::MatrixXd system = mass;
            Eigen::VectorXd rhs = net;
            if (!balanced) {
                system += h * terms_.damping + (h * h) * terms_.stiffness;
                rhs -= h * (terms_.stiffness * state.v);
            }
            Eigen::VectorXd drift_rate = Eigen::VectorXd::Zero(rows_n.jacobian.rows());
            if (rows_n.jacobian.rows() > 0 && !balanced) {
                BilateralRows ahead;
                BilateralRows behind;
                provider.bilateral_rows(t, provider.integrate_positions(state.q, state.v, h), ahead);
                provider.bilateral_rows(t, provider.integrate_positions(state.q, state.v, -h), behind);
                check_rows(ahead, nv, t);
                check_rows(behind, nv, t);
                const Eigen::MatrixXd rate =
                    (align_rows(ahead, rows_n.keys, nv) - align_rows(behind, rows_n.keys, nv)) / (2.0 * h);
                drift_rate = -(rate * state.v);
            }
            const SaddleSolution first =
                solve_saddle(Eigen::PartialPivLU<Eigen::MatrixXd>(system), rows_n.jacobian, 1.0, rhs, drift_rate);
            start.valid = true;
            start.state = state;
            start.acceleration = first.primal;
            start.multipliers = first.multipliers;
            start.keys = rows_n.keys;
            require_finite(start.acceleration, t, "start acceleration a_0");
            require_finite(start.multipliers, t, "start multipliers lambda_0");
            ++starts_;
            if (end_.valid) {
                restarted = 1;
                ++restarts_;
            }
        }
        start_ = start;
        const Eigen::VectorXd& a_n = start.acceleration;
        const Eigen::VectorXd lambda_n = align(start.multipliers, start.keys, rows_n.keys);

        const Eigen::VectorXd q_p = provider.integrate_positions_on_tier(state.q, state.v + (0.5 * h) * a_n, h);
        require_size(q_p, nq, t, "predicted q");
        const Eigen::VectorXd v_p = state.v + h * a_n;
        provider.evaluate_forces(t, q_p, v_p, predictor_);
        check_terms(predictor_, nv, t, false);
        const Eigen::MatrixXd mass_p = predictor_.mass.selfadjointView<Eigen::Lower>();

        const Eigen::VectorXd residual =
            (1.0 - p.alpha_f) * (mass_p * a_n - (predictor_.force - predictor_.bias)) +
            p.alpha_f * (mass * a_n - net + rows_n.jacobian.transpose() * lambda_n);
        const Eigen::MatrixXd system = (1.0 - p.alpha_m) * mass + (1.0 - p.alpha_f) * (p.gamma * h * terms_.damping +
                                                                                         p.beta * h * h *
                                                                                             terms_.stiffness);
        BilateralRows rows_p;
        provider.bilateral_rows(t, q_p, rows_p);
        check_rows(rows_p, nv, t);
        const double position_gain = p.beta * h * h;
        const SaddleSolution solved = solve_saddle(Eigen::PartialPivLU<Eigen::MatrixXd>(system), rows_p.jacobian,
                                                   1.0 - p.alpha_f, -residual, -rows_p.residual / position_gain);
        const Eigen::VectorXd& da = solved.primal;
        require_finite(da, t, "acceleration increment da");
        require_finite(solved.multipliers, t, "multipliers lambda");

        q_new = provider.integrate_positions_on_tier(q_p, (p.beta * h) * da, h);
        require_size(q_new, nq, t, "integrated q");
        v_new = v_p + (p.gamma * h) * da;
        a_new = a_n + da;
        lambda_new = solved.multipliers;
        keys_new = rows_p.keys;
        provider.record_multipliers(rows_p, lambda_new, h);
    }

    const double drift = provider.project_positions(t, q_new, v_new);
    if (!std::isfinite(drift)) {
        throw NonFiniteStateError(t, "constraint drift is not finite");
    }
    if (nv > 0) {
        BilateralRows rows_end;
        provider.bilateral_rows(t, q_new, rows_end);
        check_rows(rows_end, nv, t);
        if (rows_end.jacobian.rows() > 0) {
            const Eigen::MatrixXd response = mass_llt.solve(rows_end.jacobian.transpose());
            const Eigen::MatrixXd schur = rows_end.jacobian * response;
            v_new -= response * Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd>(schur).solve(
                                    rows_end.jacobian * v_new);
        }
    }
    require_finite(q_new, t, "q");
    require_finite(v_new, t, "v");
    require_finite(a_new, t, "a");

    state.q = std::move(q_new);
    state.v = std::move(v_new);
    state.t = t + h;
    end_.valid = true;
    end_.state = state;
    end_.acceleration = std::move(a_new);
    end_.multipliers = std::move(lambda_new);
    end_.keys = std::move(keys_new);

    StepHealth health;
    health.max_constraint_drift = drift;
    health.iterations = 0;
    health.time = state.t;
    health.step = h;
    health.scheme_restarts = restarted;
    return health;
}

}  // namespace mechsim::engine
