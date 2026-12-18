#include <Eigen/Cholesky>
#include <Eigen/LU>
#include <Eigen/QR>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "mechsim/engine/engine_error.hpp"
#include "mechsim/engine/integrator.hpp"

namespace mechsim::engine {

namespace {

// Brief M5-E17 (ENG-055 U37): the iterated smooth step's convergence test, the change of da against the trial end's
// acceleration scale, the larger of max |a| and max |f_i| / M_ii (max |a| alone falls to round-off on a rope at rest in
// its static shape). Newton is quadratic for undamped ropes (the tangent omits the q-derivative of a rope's damping
// force, so a damped rope converges linearly at a small rate; the fixed point is unaffected), so the iterate after a
// change within the test is converged to round-off.
// da's round-off floor follows the segments' own forces, which cancel at a node and so are not in the scale (measured
// 2e-11 of max |a| on U37's chain at 1 ms, higher at smaller h where S falls): below the gate, a change that no longer
// halves is that floor and is accepted (the static start's stagnation rule, ENG-054).
constexpr double smooth_iteration_tolerance = 1e-8;
constexpr double smooth_iteration_gate = 1e-6;

std::string scientific(double value) {
    std::array<char, 32> text{};
    static_cast<void>(std::snprintf(text.data(), text.size(), "%.3e", value));
    return {text.data()};
}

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


void check_unilateral(const UnilateralRows& rows, Eigen::Index nq, Eigen::Index nv, double t) {
    const Eigen::Index m = rows.size();
    const auto n = static_cast<std::size_t>(m);
    if (rows.jacobian.rows() != m || rows.jacobian.cols() != nv || rows.compliance.size() != m ||
        rows.target.size() != m || rows.spring_compliance.size() != m || rows.spring_target.size() != m ||
        rows.one_sided.size() != n || rows.records.size() != n ||
        rows.exact_position.size() != n || rows.exact_value.size() != m || rows.exact_velocity.size() != n ||
        rows.exact_rate.size() != m || rows.names.size() != n || (rows.upper.size() != 0 && rows.upper.size() != m)) {
        throw InvalidModelError(t, "unilateral rows have inconsistent sizes");
    }
    if (!rows.jacobian.allFinite() || !rows.compliance.allFinite() || !rows.target.allFinite() ||
        !rows.spring_compliance.allFinite() || !rows.spring_target.allFinite()) {
        throw NonFiniteStateError(t, "unilateral rows are not finite");
    }
    for (std::size_t k = 0; k < n; ++k) {
        const Eigen::Index position = rows.exact_position[k];
        const Eigen::Index velocity = rows.exact_velocity[k];
        if (position < -1 || position >= nq || velocity < -1 || velocity >= nv) {
            throw InvalidModelError(t, "unilateral row " + rows.names[k] + " has an exact index out of range");
        }
        if (rows.upper.size() > 0 && !(rows.upper[static_cast<Eigen::Index>(k)] >= 0.0)) {
            throw InvalidModelError(t, "unilateral row " + rows.names[k] + " has an impulse cap that is not >= 0");
        }
    }
}

double upper_of(const UnilateralRows& rows, Eigen::Index i) {
    if (rows.upper.size() == 0) {
        return std::numeric_limits<double>::infinity();
    }
    return rows.upper[i];
}

bool cappable(const UnilateralRows& rows, Eigen::Index i) {
    return rows.one_sided[static_cast<std::size_t>(i)] != 0 && std::isfinite(upper_of(rows, i));
}

bool contains(const std::vector<std::int64_t>& keys, std::int64_t key) {
    return std::find(keys.begin(), keys.end(), key) != keys.end();
}

void append(UnilateralRows& out, const UnilateralRows& from, Eigen::Index i, bool spring) {
    const auto k = static_cast<std::size_t>(i);
    const Eigen::Index m = out.size();
    out.jacobian.row(m) = from.jacobian.row(i);
    out.compliance[m] = from.compliance[i];
    out.target[m] = from.target[i];
    if (spring) {
        out.compliance[m] = from.spring_compliance[i];
        out.target[m] = from.spring_target[i];
    }
    out.spring_compliance[m] = from.spring_compliance[i];
    out.spring_target[m] = from.spring_target[i];
    out.exact_value[m] = from.exact_value[i];
    out.exact_rate[m] = from.exact_rate[i];
    out.upper[m] = upper_of(from, i);
    out.one_sided.push_back(from.one_sided[k]);
    out.keys.push_back(from.keys[k]);
    out.records.push_back(from.records[k]);
    out.exact_position.push_back(from.exact_position[k]);
    out.exact_velocity.push_back(from.exact_velocity[k]);
    out.names.push_back(from.names[k]);
}

// The candidates whose flag is set, with the spring-alone law for the keys in `spring_only`; a held key that is no
// longer a candidate keeps the row it was last solved with (`current`).
UnilateralRows select(const UnilateralRows& candidates, const std::vector<std::uint8_t>& active,
                      const std::vector<std::int64_t>& spring_only, const UnilateralRows& current) {
    Eigen::Index size = 0;
    for (Eigen::Index i = 0; i < candidates.size(); ++i) {
        if (active[static_cast<std::size_t>(i)] != 0) {
            ++size;
        }
    }
    for (Eigen::Index i = 0; i < current.size(); ++i) {
        const std::int64_t key = current.keys[static_cast<std::size_t>(i)];
        if (contains(spring_only, key) && !contains(candidates.keys, key)) {
            ++size;
        }
    }
    UnilateralRows out;
    out.jacobian.resize(size, candidates.jacobian.cols());
    out.compliance.resize(size);
    out.target.resize(size);
    out.spring_compliance.resize(size);
    out.spring_target.resize(size);
    out.exact_value.resize(size);
    out.exact_rate.resize(size);
    out.upper.resize(size);
    const auto n = static_cast<std::size_t>(size);
    out.one_sided.reserve(n);
    out.keys.reserve(n);
    out.records.reserve(n);
    out.exact_position.reserve(n);
    out.exact_velocity.reserve(n);
    out.names.reserve(n);
    for (Eigen::Index i = 0; i < candidates.size(); ++i) {
        if (active[static_cast<std::size_t>(i)] != 0) {
            append(out, candidates, i, contains(spring_only, candidates.keys[static_cast<std::size_t>(i)]));
        }
    }
    for (Eigen::Index i = 0; i < current.size(); ++i) {
        const std::int64_t key = current.keys[static_cast<std::size_t>(i)];
        if (contains(spring_only, key) && !contains(candidates.keys, key)) {
            append(out, current, i, true);
        }
    }
    return out;
}

// The set's identity: the sorted keys, a row held at its impulse cap as -1 - key (a capped row and the same row
// holding its rate are different sets).
std::vector<std::int64_t> sorted_keys(const UnilateralRows& rows, const std::vector<std::uint8_t>& capped) {
    std::vector<std::int64_t> keys = rows.keys;
    for (std::size_t i = 0; i < keys.size(); ++i) {
        if (capped[i] != 0) {
            keys[i] = -1 - keys[i];
        }
    }
    std::sort(keys.begin(), keys.end());
    return keys;
}

std::vector<std::uint8_t> capped_rows(const UnilateralRows& rows, const std::vector<std::int64_t>& capped_keys) {
    std::vector<std::uint8_t> out(rows.keys.size(), 0);
    for (std::size_t i = 0; i < rows.keys.size(); ++i) {
        if (contains(capped_keys, rows.keys[i])) {
            out[i] = 1;
        }
    }
    return out;
}

std::string changed_names(const UnilateralRows& rows, const std::vector<std::int64_t>& a,
                          const std::vector<std::int64_t>& b) {
    std::string out;
    for (Eigen::Index i = 0; i < rows.size(); ++i) {
        const auto k = static_cast<std::size_t>(i);
        if (contains(a, rows.keys[k]) != contains(b, rows.keys[k])) {
            if (!out.empty()) {
                out += "; ";
            }
            out += rows.names[k];
        }
    }
    if (out.empty()) {
        out = "rows that left the candidates";
    }
    return out;
}

}  // namespace

// ADR 0017, Coupled solve (briefs M4-E12b, M4-E12b-fix), in the step frame (integrator.hpp): unknowns da, the
// bilateral mu = (1 - alpha_f) lambda and the row impulses y; dv = W y, W = M^-1 G^T (M = M(q_n), G the active rows,
// all in the step frame, so the end rate is G v_{n+1} and a tangent increment's row displacement G Delta: no transport).
// Tangent increments from q_n: Newmark's Delta_s = h v_n + h^2 a_n / 2 + beta h^2 da (the first two terms are the
// predictor's) and the step's
//   Delta = (I - P)(Delta_s + h W y) + P h v_{n+1},   v_{n+1} = v_p + gamma h da + W y,
// P = W (G W)^+ G over every active row (brief M4-E12b-fix, item 2; the ADR's normals widened to friction, limit and
// lock rows): G Delta = h G v_{n+1}, so along every active row the position is backward Euler's q_n + h v_{n+1} and
// across them Newmark's plus the impulse's h dv. Why every row: where an impulse holds a rate (friction at rest, a
// limit, the lock row) Newmark's position still takes the smooth acceleration's beta h^2 da and h^2 a_n / 2, a drift of
// -h a / 2 per step against the held rate (reviewer: -2.45e-3 m in 1 s under joint friction); along the row the
// position now follows the end velocity exactly. Energy: along a dissipative row the work over the step is the row
// force on the backward Euler displacement h u_{n+1}, the same displacement whose rate the law fixes, so the row does
// work -h c y^2 / h <= 0 (a damper) or none (a rigid row at its target); the position term cannot gain energy, and the
// smooth part across the rows keeps generalized-alpha's bound. Order: none is claimed along an active row (backward
// Euler there, first order, as on the default tier); a step with no active row is the smooth step, second order.
// With Delta_s = Delta_s0 + beta h^2 da and v_{n+1} above: Delta = Delta_0 + A_a da + A_y y, Delta_0 = Delta_s0 + P (h v_p - Delta_s0), A_a = beta h^2 (I - P) + gamma h^2 P, A_y = h W,
// E_0 = Delta_0 - Delta_s0. The smooth balance sees the end state through K and D, the bilateral rows the end
// position, the rows' laws (UnilateralRows) the end rate:
//   [S + (1 - af) K (A_a - beta h^2 I)] da + J^T mu + (1 - af)(K A_y + D W) y = -r - (1 - af) K E_0
//   J A_a da / (beta h^2) + J A_y y / (beta h^2) = -(phi + J E_0) / (beta h^2)
//   gamma h G da + (C + G W) y = b - G v_p,
// with A_a - beta h^2 I = (gamma - beta) h^2 P (so the first block is S itself, whose LU the smooth step made, when K
// or P is zero), solved by LU of the first block and a complete orthogonal decomposition of the Schur complement on
// (mu, y); then q_{n+1} = q_p (+) (E_0 + A_a da + A_y y), the step frame's joints from q_n with the whole Delta, and
// a_{n+1} = a_n + da (the impulse never enters a).
// A row held at its impulse cap (brief M4-E12b2 Part C, E10's stop row; transmission.hpp (iv)) is a fixed impulse:
// its law's equation becomes y_i = upper_i (scaled by (G W)_ii so the Schur complement keeps its row scale), it stays
// in W, A_y and the smooth block's coupling (its impulse acts on v, the position and the smooth balance as any row's),
// and it is left out of P: its rate is not held, so the position across it is Newmark's plus the impulse's h dv.
GeneralizedAlpha::Factors GeneralizedAlpha::factor(const Coupling& c, const UnilateralRows& rows,
                                                   const std::vector<std::uint8_t>& capped) const {
    const GeneralizedAlphaParameters& p = parameters_;
    const double h = config_.h;
    const Eigen::Index nv = c.mass.rows();
    const Eigen::Index nb = c.bilateral.jacobian.rows();
    const Eigen::Index m = rows.size();
    const double af = 1.0 - p.alpha_f;
    const Eigen::MatrixXd& g = rows.jacobian;
    Factors f;
    f.capped = capped;
    f.w = c.mass_llt.solve(g.transpose());
    const Eigen::MatrixXd metric = g * f.w;
    const Eigen::MatrixXd identity = Eigen::MatrixXd::Identity(nv, nv);
    Eigen::MatrixXd projection = Eigen::MatrixXd::Zero(nv, nv);
    const auto held = static_cast<Eigen::Index>(std::count(capped.begin(), capped.end(), std::uint8_t{1}));
    if (m > 0 && held == 0) {
        projection = f.w * Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd>(metric).solve(g);
    } else if (m > held) {
        Eigen::MatrixXd g_free(m - held, nv);
        Eigen::MatrixXd w_free(nv, m - held);
        Eigen::Index next = 0;
        for (Eigen::Index i = 0; i < m; ++i) {
            if (capped[static_cast<std::size_t>(i)] == 0) {
                g_free.row(next) = g.row(i);
                w_free.col(next) = f.w.col(i);
                ++next;
            }
        }
        projection = w_free * Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd>(g_free * w_free).solve(g_free);
    }
    f.e_0 = projection * (h * c.v_p - c.predicted);
    f.a_a = (p.beta * h * h) * (identity - projection) + (p.gamma * h * h) * projection;
    f.a_y = h * f.w;
    f.smooth_block = m == 0 || (c.stiffness.array() == 0.0).all();
    if (!f.smooth_block) {
        f.coupled_lu.compute(c.system + (af * (p.gamma - p.beta) * h * h) * (c.stiffness * projection));
    }
    const Eigen::PartialPivLU<Eigen::MatrixXd>* lu = &f.coupled_lu;
    if (f.smooth_block) {
        lu = &c.system_lu;
    }
    Eigen::MatrixXd right(nv, nb + m);
    right.leftCols(nb) = c.bilateral.jacobian.transpose();
    right.rightCols(m) = af * (c.stiffness * f.a_y + c.damping * f.w);
    const double gain = p.beta * h * h;
    f.left.resize(nb + m, nv);
    f.left.topRows(nb) = c.bilateral.jacobian * f.a_a / gain;
    f.left.bottomRows(m) = (p.gamma * h) * g;
    Eigen::MatrixXd corner = Eigen::MatrixXd::Zero(nb + m, nb + m);
    corner.topRightCorner(nb, m) = c.bilateral.jacobian * f.a_y / gain;
    corner.bottomRightCorner(m, m) = metric;
    corner.bottomRightCorner(m, m).diagonal() += rows.compliance;
    f.rhs_rows.resize(nb + m);
    f.rhs_rows.head(nb) = -(c.bilateral.residual + c.bilateral.jacobian * f.e_0) / gain;
    f.rhs_rows.tail(m) = rows.target - g * c.v_p;
    for (Eigen::Index i = 0; i < m; ++i) {
        if (capped[static_cast<std::size_t>(i)] == 0) {
            continue;
        }
        double scale = metric(i, i);
        if (!(scale > 0.0)) {
            scale = 1.0;
        }
        f.left.row(nb + i).setZero();
        corner.row(nb + i).setZero();
        corner(nb + i, nb + i) = scale;
        f.rhs_rows[nb + i] = scale * rows.upper[i];
    }
    f.response = lu->solve(right);
    f.schur.compute(corner - f.left * f.response);
    return f;
}

GeneralizedAlpha::Solution GeneralizedAlpha::solve(const Coupling& c, const UnilateralRows& rows,
                                                   const Factors& f) const {
    const GeneralizedAlphaParameters& p = parameters_;
    const double h = config_.h;
    const Eigen::Index nb = c.bilateral.jacobian.rows();
    const Eigen::Index m = rows.size();
    const double af = 1.0 - p.alpha_f;
    const Eigen::PartialPivLU<Eigen::MatrixXd>* lu = &f.coupled_lu;
    if (f.smooth_block) {
        lu = &c.system_lu;
    }
    const Eigen::VectorXd rhs_smooth = -c.residual - af * (c.stiffness * f.e_0);
    const Eigen::VectorXd free = lu->solve(rhs_smooth);
    const Eigen::VectorXd x = f.schur.solve(f.rhs_rows - f.left * free);
    Solution out;
    const Eigen::VectorXd da = free - f.response * x;
    out.impulse = x.tail(m);
    out.multipliers = x.head(nb) / af;
    out.increment = (f.e_0 + f.a_a * da + f.a_y * out.impulse) / h;
    out.q = c.provider.integrate_positions(c.q_p, out.increment, h);
    c.provider.step_frame_positions(c.q_n, c.predicted + h * out.increment, out.q);
    out.v = c.v_p + (p.gamma * h) * da + f.w * out.impulse;
    out.a = c.a_n + da;
    for (Eigen::Index i = 0; i < m; ++i) {
        const auto k = static_cast<std::size_t>(i);
        if (f.capped[k] != 0) {
            continue;
        }
        if (rows.exact_position[k] >= 0) {
            out.q[rows.exact_position[k]] = rows.exact_value[i];
        }
        if (rows.exact_velocity[k] >= 0) {
            out.v[rows.exact_velocity[k]] = rows.exact_rate[i];
        }
    }
    return out;
}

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
    std::string message =
        "generalized_alpha does not carry this element (ADR 0017 Consequences: the carried-load lag's refusal, "
        "round 5 ruling 67): " +
        elements.front();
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

    provider.evaluate_smooth(t, state.q, state.v, terms_);
    check_terms(terms_, nv, t, true);

    Eigen::VectorXd q_new;
    Eigen::VectorXd v_new = state.v;
    Eigen::VectorXd a_new = Eigen::VectorXd::Zero(nv);
    Eigen::VectorXd lambda_new = Eigen::VectorXd::Zero(0);
    std::vector<std::int64_t> keys_new;
    Carried start;
    int restarted = 0;
    int passes = 0;
    int two_cycles = 0;
    int corrected_passes = 0;
    int class_changes = 0;
    int smooth_iterations = 0;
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
        Eigen::VectorXd net = terms_.force - terms_.bias;
        Eigen::MatrixXd frame_n;
        Eigen::VectorXd rate_n;
        provider.step_frame(state.q, state.q, state.v, frame_n, rate_n);
        const bool framed = frame_n.size() > 0;
        if (framed) {
            net += mass * rate_n;
        }
        BilateralRows rows_n;
        provider.bilateral_rows(t, state.q, rows_n);
        check_rows(rows_n, nv, t);

        // The start rule (filtered a_0 = A^-1 (f - c - h K v_0), J a_0 = -Jdot v_0; after a static start a_0 = M^-1
        // (f - c)), for a foreign state and for a step whose smooth class changed (brief M4-E12b2).
        const auto start_rule = [&]() {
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
            Carried out;
            out.valid = true;
            out.fresh = true;
            out.state = state;
            out.acceleration = first.primal;
            out.multipliers = first.multipliers;
            out.keys = rows_n.keys;
            require_finite(out.acceleration, t, "start acceleration a_0");
            require_finite(out.multipliers, t, "start multipliers lambda_0");
            return out;
        };
        if (end_.valid && same_state(state, end_.state)) {
            start = end_;
            start.fresh = false;
        } else if (start_.valid && same_state(state, start_.state)) {
            start = start_;
            // Brief M4-E12b2-fix: a start the start rule made is a function of the solve's own terms; a later solve
            // from the same state (E10's re-solve, without pass 1's efficiency damper; step()'s rope passes) takes it
            // afresh, so neither keeps pass 1's filtering for good nor skips a class change between the solves.
            if (start.fresh) {
                start = start_rule();
            }
        } else {
            start = start_rule();
            ++starts_;
            if (end_.valid) {
                restarted = 1;
                ++restarts_;
            }
        }
        start_ = start;
        // Brief M4-E12b2: an element that changed class at this step's start (E10's stop row that acted in the last
        // step's accepted solve, Part C) is a force jump the carried a does not hold, and the end velocity takes (1 -
        // gamma) h of a stale a. The step then takes the start rule's a and lambda (filtered: never raising energy,
        // oracle 8), not counted as a restart: the state is the last step's end.
        Carried carried = start;
        if (!start.fresh && provider.smooth_class_changed(state)) {
            carried = start_rule();
            ++class_changes;
        }
        const Eigen::VectorXd& a_n = carried.acceleration;
        const Eigen::VectorXd lambda_n = align(carried.multipliers, carried.keys, rows_n.keys);

        const Eigen::VectorXd predicted = h * (state.v + (0.5 * h) * a_n);
        Eigen::VectorXd q_p = provider.integrate_positions(state.q, state.v + (0.5 * h) * a_n, h);
        require_size(q_p, nq, t, "predicted q");
        provider.step_frame_positions(state.q, predicted, q_p);
        const Eigen::VectorXd v_p = state.v + h * a_n;
        Eigen::MatrixXd frame_p;
        Eigen::VectorXd rate_p;
        Eigen::VectorXd body_p = v_p;
        if (framed) {
            provider.step_frame(state.q, q_p, v_p, frame_p, rate_p);
            body_p = frame_p.transpose() * v_p;
        }
        provider.evaluate_forces(t, q_p, body_p, predictor_);
        check_terms(predictor_, nv, t, false);
        Eigen::MatrixXd mass_p = predictor_.mass.selfadjointView<Eigen::Lower>();
        Eigen::VectorXd net_p = predictor_.force - predictor_.bias;
        if (framed) {
            net_p = frame_p * (net_p + mass_p * rate_p);
            mass_p = frame_p * mass_p * frame_p.transpose();
        }

        const Eigen::VectorXd residual = (1.0 - p.alpha_f) * (mass_p * a_n - net_p) +
                                         p.alpha_f * (mass * a_n - net + rows_n.jacobian.transpose() * lambda_n);
        const Eigen::MatrixXd system = (1.0 - p.alpha_m) * mass + (1.0 - p.alpha_f) * (p.gamma * h * terms_.damping +
                                                                                         p.beta * h * h *
                                                                                             terms_.stiffness);
        BilateralRows rows_p;
        provider.bilateral_rows(t, q_p, rows_p);
        check_rows(rows_p, nv, t);
        if (framed) {
            rows_p.jacobian = rows_p.jacobian * frame_p.transpose();
        }
        const double position_gain = p.beta * h * h;
        const Eigen::PartialPivLU<Eigen::MatrixXd> system_lu(system);
        const SaddleSolution solved =
            solve_saddle(system_lu, rows_p.jacobian, 1.0 - p.alpha_f, -residual, -rows_p.residual / position_gain);
        const Eigen::VectorXd& da = solved.primal;
        require_finite(da, t, "acceleration increment da");
        require_finite(solved.multipliers, t, "multipliers lambda");

        Eigen::VectorXd displacement = predicted + (p.beta * h * h) * da;
        q_new = provider.integrate_positions(q_p, (p.beta * h) * da, h);
        require_size(q_new, nq, t, "integrated q");
        provider.step_frame_positions(state.q, displacement, q_new);
        v_new = v_p + (p.gamma * h) * da;
        a_new = a_n + da;
        lambda_new = solved.multipliers;
        keys_new = rows_p.keys;
        // Brief M5-E17 (ENG-055 U37, round 7 ruling 21): for a provider that names an iterated smooth force (a rope
        // segment smooth at the start), the smooth step is solved to convergence. Each iteration evaluates the forces
        // at the trial end (q_k, v_k), takes their expansion about it (the corrector's form, integrator.hpp, Bias at
        // the coupled end state) and solves S at the trial end with the predictor's rows again for the whole da from
        // the predictor: a fixed point is the step's exact residual at its own end, so a node turning within the step
        // stretches its segment by the law, not by the start's tangent. The provider's tangent at the trial end
        // (evaluate_tangent) makes it Newton's method: with the start's K and D (a chord) a light node's transverse
        // stiffness T / d, which a snatch raises a hundredfold within the step, is missed and the chord diverges.
        // Converged when the change of da is at most smooth_iteration_tolerance of the trial end's acceleration scale;
        // at the provider's cap the run ends naming the owners (invariant 7).
        Eigen::VectorXd da_k = da;
        const std::string iterated = provider.smooth_iteration();
        if (!iterated.empty()) {
            Eigen::VectorXd displacement_k = displacement;
            int iterations = 0;
            double previous_change = std::numeric_limits<double>::infinity();
            for (;;) {
                Eigen::MatrixXd frame_k;
                Eigen::VectorXd rate_k;
                Eigen::VectorXd body_k = v_new;
                if (framed) {
                    provider.step_frame(state.q, q_new, v_new, frame_k, rate_k);
                    body_k = frame_k.transpose() * v_new;
                }
                provider.evaluate_tangent(t, q_new, body_k, corrector_);
                const bool tangent = corrector_.stiffness.size() > 0;
                check_terms(corrector_, nv, t, tangent);
                if (!tangent) {
                    corrector_.stiffness = terms_.stiffness;
                    corrector_.damping = terms_.damping;
                }
                Eigen::MatrixXd mass_k = corrector_.mass.selfadjointView<Eigen::Lower>();
                const double force_scale =
                    (corrector_.force.array() / mass_k.diagonal().array()).cwiseAbs().maxCoeff();
                Eigen::VectorXd net_k = corrector_.force - corrector_.bias;
                if (framed) {
                    net_k = frame_k * (net_k + mass_k * rate_k);
                    mass_k = frame_k * mass_k * frame_k.transpose();
                }
                const Eigen::VectorXd residual_k =
                    (1.0 - p.alpha_f) * (mass_k * a_n - net_k - corrector_.stiffness * (displacement_k - predicted) -
                                         corrector_.damping * (v_new - v_p)) +
                    p.alpha_f * (mass * a_n - net + rows_n.jacobian.transpose() * lambda_n);
                const Eigen::MatrixXd system_k =
                    (1.0 - p.alpha_m) * mass +
                    (1.0 - p.alpha_f) * (p.gamma * h * corrector_.damping + p.beta * h * h * corrector_.stiffness);
                const SaddleSolution next =
                    solve_saddle(Eigen::PartialPivLU<Eigen::MatrixXd>(system_k), rows_p.jacobian, 1.0 - p.alpha_f,
                                 -residual_k, -rows_p.residual / position_gain);
                require_finite(next.primal, t, "iterated acceleration increment da");
                require_finite(next.multipliers, t, "iterated multipliers lambda");
                ++iterations;
                const double change = (next.primal - da_k).cwiseAbs().maxCoeff();
                da_k = next.primal;
                displacement_k = predicted + (p.beta * h * h) * da_k;
                q_new = provider.integrate_positions(q_p, (p.beta * h) * da_k, h);
                require_size(q_new, nq, t, "integrated q");
                provider.step_frame_positions(state.q, displacement_k, q_new);
                v_new = v_p + (p.gamma * h) * da_k;
                a_new = a_n + da_k;
                lambda_new = next.multipliers;
                const double scale = std::max(a_new.cwiseAbs().maxCoeff(), force_scale);
                if (change <= smooth_iteration_tolerance * scale) {
                    break;
                }
                if (change <= smooth_iteration_gate * scale && change > 0.5 * previous_change) {
                    break;
                }
                previous_change = change;
                if (iterations >= provider.unilateral_pass_cap()) {
                    throw InvalidConfigError(t, iterated + ": the second-order tier's smooth step did not converge within " +
                                                    std::to_string(iterations) +
                                                    " iterations (change of da " + scientific(change) +
                                                    " against the acceleration scale " + scientific(scale) +
                                                    "; ENG-055 U37: such ropes run on the default tier)");
                }
            }
            displacement = displacement_k;
            smooth_iterations = iterations;
        }
        Solution smooth;
        smooth.q = q_new;
        smooth.v = v_new;
        smooth.a = a_new;
        smooth.multipliers = lambda_new;
        smooth.impulse = Eigen::VectorXd::Zero(0);
        smooth.increment = (p.beta * h) * da_k;

        // Brief M4-E12b, the active set (ADR 0017, Unilateral elements; ENG-047's rule): the smooth step above is
        // pass 0 with no row. Each pass reads the candidates at the start and at the current end state; a one-sided
        // row is in the next set when it was in the current one with y >= 0, or was not and its law is violated at
        // the current end rate (b - u > 0, y = 0). Equal consecutive sets accept the current end state (an empty
        // first set: the smooth step, bit for bit). A set equal to the one before the last (a two-cycle) holds the
        // rows that changed with their spring alone, active for the rest of the step (ruling 89).
        const Coupling coupling{provider, mass,     mass_llt, system, system_lu, residual, terms_.stiffness,
                                terms_.damping, rows_p, a_n, state.v, v_p, predicted, state.q, q_p};
        UnilateralRows current;
        std::vector<std::uint8_t> current_capped;
        Eigen::VectorXd impulse = Eigen::VectorXd::Zero(0);
        std::vector<std::int64_t> current_set;
        std::vector<std::vector<std::int64_t>> history;
        std::vector<std::int64_t> spring_only;
        std::vector<std::int64_t> held_capped;
        const int cap = provider.unilateral_pass_cap();
        // Brief M4-E12b-fix2 (derivation in integrator.hpp, Bias at the coupled end state): the smooth forces
        // linearised once more about a pass's end state (q_1, v_1, Delta_1) and the same set solved again with the
        // pass's factors (brief M4-E12b-fix3: only the smooth right-hand side changes).
        const auto correct = [&](const UnilateralRows& rows, const Factors& factors, const Eigen::VectorXd& q_1,
                                 const Eigen::VectorXd& v_1, const Eigen::VectorXd& delta_1) {
            Eigen::MatrixXd frame_k;
            Eigen::VectorXd rate_k;
            Eigen::VectorXd body_k = v_1;
            if (framed) {
                provider.step_frame(state.q, q_1, v_1, frame_k, rate_k);
                body_k = frame_k.transpose() * v_1;
            }
            provider.evaluate_forces(t, q_1, body_k, corrector_);
            check_terms(corrector_, nv, t, false);
            Eigen::MatrixXd mass_k = corrector_.mass.selfadjointView<Eigen::Lower>();
            Eigen::VectorXd net_k = corrector_.force - corrector_.bias;
            if (framed) {
                net_k = frame_k * (net_k + mass_k * rate_k);
                mass_k = frame_k * mass_k * frame_k.transpose();
            }
            const Eigen::VectorXd shift_q = delta_1 - predicted;
            const Eigen::VectorXd shift_v = v_1 - v_p;
            const Eigen::VectorXd residual_k =
                (1.0 - p.alpha_f) *
                    (mass_k * a_n - net_k - terms_.stiffness * shift_q - terms_.damping * shift_v) +
                p.alpha_f * (mass * a_n - net + rows_n.jacobian.transpose() * lambda_n);
            const Coupling corrected{provider,       mass,   mass_llt, system,    system_lu, residual_k,
                                     terms_.stiffness, terms_.damping, rows_p, a_n, state.v,  v_p,
                                     predicted,      state.q, q_p};
            return solve(corrected, rows, factors);
        };
        bool correcting = false;
        Factors current_factors;
        for (;;) {
            UnilateralRows candidates;
            provider.unilateral_rows(t, state, q_new, displacement, h, candidates);
            check_unilateral(candidates, nq, nv, t);
            std::vector<std::uint8_t> active(candidates.keys.size(), 0);
            // Brief M4-E12b2 Part C: a row with an impulse cap is a box, 0 <= y <= upper: a free row whose impulse
            // passes its cap is held there (fixed impulse, its rate free), and a held row returns to holding its rate
            // when the cap would drive it past its law (c upper + u > b at the current end).
            std::vector<std::int64_t> capped_keys;
            for (Eigen::Index i = 0; i < candidates.size(); ++i) {
                const auto k = static_cast<std::size_t>(i);
                const std::int64_t key = candidates.keys[k];
                if (candidates.one_sided[k] == 0 || contains(spring_only, key)) {
                    active[k] = 1;
                    continue;
                }
                if (contains(held_capped, key)) {
                    active[k] = 1;
                    capped_keys.push_back(key);
                    continue;
                }
                const auto found = std::find(current.keys.begin(), current.keys.end(), key);
                if (found != current.keys.end()) {
                    const auto index = static_cast<Eigen::Index>(found - current.keys.begin());
                    if (current_capped[static_cast<std::size_t>(index)] != 0) {
                        active[k] = 1;
                        const double rate = candidates.jacobian.row(i).dot(v_new);
                        if (candidates.target[i] - (candidates.compliance[i] * upper_of(candidates, i)) - rate >= 0.0) {
                            capped_keys.push_back(key);
                        }
                        continue;
                    }
                    if (impulse[index] >= 0.0) {
                        active[k] = 1;
                        if (cappable(candidates, i) && impulse[index] > upper_of(candidates, i)) {
                            capped_keys.push_back(key);
                        }
                    }
                    continue;
                }
                if (candidates.target[i] - candidates.jacobian.row(i).dot(v_new) > 0.0) {
                    active[k] = 1;
                }
            }
            UnilateralRows next = select(candidates, active, spring_only, current);
            std::vector<std::uint8_t> next_capped = capped_rows(next, capped_keys);
            std::vector<std::int64_t> next_set = sorted_keys(next, next_capped);
            if (next_set == current_set) {
                // Brief M4-E12b-fix3: the first time the set agrees with an active row, the bias correction is
                // applied and the set read again at the corrected end; a set that changes there continues this
                // loop, each later pass corrected, within the same cap.
                if (correcting || current.size() == 0) {
                    break;
                }
                correcting = true;
                // Brief M4-E12b-fix5: the uncorrected passes' sets are not the corrected iteration's history; a
                // corrected re-read that drops the row joined in the last pass is a changed set, not a two-cycle.
                history.clear();
                const Solution pass = correct(current, current_factors, q_new, v_new, displacement);
                require_size(pass.q, nq, t, "integrated q");
                require_finite(pass.v, t, "v of the corrected pass");
                require_finite(pass.impulse, t, "unilateral impulses");
                q_new = pass.q;
                v_new = pass.v;
                a_new = pass.a;
                lambda_new = pass.multipliers;
                impulse = pass.impulse;
                displacement = predicted + h * pass.increment;
                continue;
            }
            // Brief M4-E12b2: a set seen at any earlier pass since the history's reset closes a cycle (two sets:
            // ruling 89's two-cycle; a chain of rope rows also cycles through three); a revisited set repeats its
            // continuation exactly, so without the hold the loop would only reach the cap. Held: every row that
            // changed within the cycle (in some of its sets and not in all), with its spring alone; a row with an
            // impulse cap (Part C) is held at its cap instead (a rigid two-sided row could push past the cap and do
            // work; at the cap the stop row cancels the loss torque, which then does none).
            const auto seen = std::find(history.begin(), history.end(), next_set);
            if (seen != history.end()) {
                ++two_cycles;
                std::vector<std::vector<std::int64_t>> cycle(seen, history.end());
                cycle.push_back(current_set);
                for (const std::vector<std::int64_t>& set : cycle) {
                    for (const std::int64_t encoded : set) {
                        const bool everywhere = std::all_of(cycle.begin(), cycle.end(),
                                                            [encoded](const std::vector<std::int64_t>& other) {
                                                                return contains(other, encoded);
                                                            });
                        if (everywhere) {
                            continue;
                        }
                        std::int64_t key = encoded;
                        if (encoded < 0) {
                            key = -1 - encoded;
                        }
                        const auto found = std::find(candidates.keys.begin(), candidates.keys.end(), key);
                        bool box = false;
                        if (found != candidates.keys.end()) {
                            box = cappable(candidates, static_cast<Eigen::Index>(found - candidates.keys.begin()));
                        }
                        if (box) {
                            if (!contains(held_capped, key)) {
                                held_capped.push_back(key);
                            }
                        } else if (!contains(spring_only, key)) {
                            spring_only.push_back(key);
                        }
                    }
                }
                for (std::size_t k = 0; k < candidates.keys.size(); ++k) {
                    if (contains(spring_only, candidates.keys[k])) {
                        active[k] = 1;
                    }
                    if (contains(held_capped, candidates.keys[k])) {
                        active[k] = 1;
                        if (!contains(capped_keys, candidates.keys[k])) {
                            capped_keys.push_back(candidates.keys[k]);
                        }
                    }
                }
                next = select(candidates, active, spring_only, current);
                next_capped = capped_rows(next, capped_keys);
                next_set = sorted_keys(next, next_capped);
            }
            if (passes >= cap) {
                throw SolverNonConvergenceError(t, "unilateral active set did not settle within " +
                                                       std::to_string(cap) + " passes: " +
                                                       changed_names(candidates, current_set, next_set));
            }
            // An empty set (every row left; possible after the correction, whose re-read starts a fresh history) is
            // the smooth step itself: no factorisation of zero rows.
            Factors factors;
            Solution pass = smooth;
            if (next.size() > 0) {
                factors = factor(coupling, next, next_capped);
                pass = solve(coupling, next, factors);
                if (correcting) {
                    pass = correct(next, factors, pass.q, pass.v, predicted + h * pass.increment);
                }
            }
            current_factors = std::move(factors);
            require_size(pass.q, nq, t, "integrated q");
            require_finite(pass.v, t, "v of a unilateral pass");
            require_finite(pass.impulse, t, "unilateral impulses");
            q_new = pass.q;
            v_new = pass.v;
            a_new = pass.a;
            lambda_new = pass.multipliers;
            impulse = pass.impulse;
            displacement = predicted + h * pass.increment;
            current = std::move(next);
            current_capped = std::move(next_capped);
            history.push_back(std::move(current_set));
            current_set = std::move(next_set);
            ++passes;
            if (correcting) {
                ++corrected_passes;
            }
        }
        provider.record_multipliers(rows_p, lambda_new, h);
        provider.record_unilateral(current, impulse, v_new, h);
        if (framed) {
            Eigen::MatrixXd frame_e;
            Eigen::VectorXd rate_e;
            provider.step_frame(state.q, q_new, v_new, frame_e, rate_e);
            v_new = frame_e.transpose() * v_new;
            a_new = frame_e.transpose() * a_new;
        }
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
    health.unilateral_passes = passes;
    health.unilateral_two_cycles = two_cycles;
    health.unilateral_corrected_passes = corrected_passes;
    health.class_changes = class_changes;
    health.smooth_iterations = smooth_iterations;
    return health;
}

}  // namespace mechsim::engine
