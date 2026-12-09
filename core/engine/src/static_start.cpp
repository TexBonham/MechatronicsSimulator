#include "mechsim/engine/static_start.hpp"

#include <Eigen/Eigenvalues>
#include <Eigen/LU>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "mechsim/engine/engine_error.hpp"
#include "mechsim/engine/multibody_provider.hpp"

namespace mechsim::engine {

namespace {

std::string scientific(double value) {
    std::array<char, 32> text{};
    static_cast<void>(std::snprintf(text.data(), text.size(), "%.3e", value));
    return {text.data()};
}

bool rotational_dof(JointType type, Eigen::Index dof) {
    switch (type) {
        case JointType::Revolute:
        case JointType::Spherical:
            return true;
        case JointType::Planar:
            return dof == 2;
        case JointType::Free:
            return dof < 3;
        case JointType::Prismatic:
        case JointType::Translation:
        case JointType::Fixed:
            return false;
    }
    return false;
}

std::vector<bool> rotational_coordinates(const MultibodyModel& model, const std::vector<Eigen::Index>& offset,
                                         Eigen::Index nv) {
    std::vector<bool> rotational(static_cast<std::size_t>(nv), false);
    for (std::size_t b = 0; b < model.bodies.size(); ++b) {
        const Eigen::Index first = offset[b];
        Eigen::Index next = nv;
        if (b + 1 < offset.size()) {
            next = offset[b + 1];
        }
        for (Eigen::Index i = first; i < next && i < nv; ++i) {
            rotational[static_cast<std::size_t>(i)] = rotational_dof(model.bodies[b].joint.type, i - first);
        }
    }
    return rotational;
}

// The two-way part of the geometric tangent, symmetrised; a one-way pair (one entry within the difference noise, the
// other not: a carried load's member sees the carriage, nothing acts back) is left out of both rows, so no force is
// manufactured on the coordinate nothing acts on (the depending row loses it too: the constraint solve needs a
// symmetric system).
Eigen::MatrixXd symmetric_part(const Eigen::MatrixXd& geometric, double noise) {
    Eigen::MatrixXd out = 0.5 * (geometric + geometric.transpose());
    for (Eigen::Index i = 0; i < geometric.rows(); ++i) {
        for (Eigen::Index j = i + 1; j < geometric.cols(); ++j) {
            const bool row = std::abs(geometric(i, j)) <= noise;
            const bool column = std::abs(geometric(j, i)) <= noise;
            if (row != column) {
                out(i, j) = 0.0;
                out(j, i) = 0.0;
            }
        }
    }
    return out;
}

std::vector<Eigen::Index> scalar_positions(const MultibodyModel& model, const std::vector<Eigen::Index>& v_offset,
                                           const std::vector<Eigen::Index>& q_offset, Eigen::Index nv) {
    std::vector<Eigen::Index> position(static_cast<std::size_t>(nv), -1);
    for (std::size_t b = 0; b < model.bodies.size(); ++b) {
        const JointType type = model.bodies[b].joint.type;
        if ((type == JointType::Revolute || type == JointType::Prismatic) && v_offset[b] < nv) {
            position[static_cast<std::size_t>(v_offset[b])] = q_offset[b];
        }
    }
    return position;
}

}  // namespace

// ===== Static start ======================================================

struct MultibodyProvider::StaticTrial {
    Eigen::VectorXd rate;      // w, the pseudo-step's constrained velocity: dq = s w
    Eigen::VectorXd balanced;  // b = (H + s^2 K_t) w / s = r + J^T Lambda / s, N or N m
    Eigen::MatrixXd tangent;   // K_t = K + K_g at the trial's q
    Eigen::MatrixXd raw;       // D, the unsymmetrised difference tangent at the trial's q
    double step = 0.0;         // s
    bool full = false;         // K_t had no negative curvature (else its negative part was dropped)
};

Eigen::VectorXd MultibodyProvider::static_residual(double t, const Eigen::VectorXd& q) const {
    DynamicsTerms terms;
    evaluate(t, q, Eigen::VectorXd::Zero(nv_), terms);
    return terms.force - terms.bias;
}

Eigen::MatrixXd MultibodyProvider::static_tangent(double t, const Eigen::VectorXd& q) {
    // The carried pairs' loads stay those of q: the one-way carried load is no potential force (ENG-052).
    if (!carried_.empty()) {
        carried_load_ = static_carried_loads_at(q);
    }
    Eigen::MatrixXd tangent(nv_, nv_);
    const double d = static_start_difference_step;
    for (Eigen::Index i = 0; i < nv_; ++i) {
        Eigen::VectorXd unit = Eigen::VectorXd::Zero(nv_);
        unit[i] = 1.0;
        const Eigen::VectorXd plus = static_residual(t, integrate_positions(q, unit, d));
        const Eigen::VectorXd minus = static_residual(t, integrate_positions(q, -unit, d));
        tangent.col(i) = (minus - plus) / (2.0 * d);
    }
    return tangent;
}

MultibodyProvider::StaticTrial MultibodyProvider::static_trial(double t, const Eigen::VectorXd& q, double step,
                                                               const Eigen::MatrixXd& raw, double noise,
                                                               const std::vector<bool>& frozen) {
    if (!carried_.empty()) {
        carried_load_ = static_carried_loads_at(q);
    }
    const Eigen::VectorXd zero = Eigen::VectorXd::Zero(nv_);
    DynamicsTerms terms;
    evaluate(t, q, zero, terms);
    const Eigen::MatrixXd lower = terms.mass.selfadjointView<Eigen::Lower>();
    StaticTrial trial;
    trial.step = step;
    trial.raw = raw;
    const Eigen::MatrixXd geometric = symmetric_part(raw - terms.stiffness, noise);
    trial.tangent = terms.stiffness + geometric;
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> modes(geometric);
    Eigen::VectorXd curvature = modes.eigenvalues();
    const Eigen::VectorXd bent =
        Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd>(geometric, Eigen::EigenvaluesOnly).eigenvalues();
    const double allowance = std::max(noise, static_start_curvature_ratio * bent.cwiseAbs().maxCoeff());
    trial.full = bent.minCoeff() >= -allowance;
    for (double& value : curvature) {
        if (value <= noise) {
            value = 0.0;
        }
    }
    const Eigen::MatrixXd held = modes.eigenvectors() * curvature.asDiagonal() * modes.eigenvectors().transpose();
    Eigen::MatrixXd system = lower + (step * step) * (terms.stiffness + held);
    const Eigen::VectorXd residual = terms.force - terms.bias;
    Eigen::VectorXd rhs = step * residual;
    for (Eigen::Index i = 0; i < nv_; ++i) {
        if (frozen[static_cast<std::size_t>(i)]) {
            system.row(i).setZero();
            system.col(i).setZero();
            system(i, i) = lower(i, i);
            rhs[i] = 0.0;
        }
    }
    trial.rate = Eigen::PartialPivLU<Eigen::MatrixXd>(system).solve(rhs);
    solve_constraints(t, step, q, system, trial.rate);
    trial.balanced = (system * trial.rate) / step;
    for (Eigen::Index i = 0; i < nv_; ++i) {
        if (frozen[static_cast<std::size_t>(i)]) {
            trial.balanced[i] = residual[i];
        }
    }
    if (!trial.rate.allFinite() || !trial.balanced.allFinite()) {
        throw NonFiniteStateError(t, "static start: the iterate is not finite");
    }
    return trial;
}

StaticStartResult MultibodyProvider::static_start(State& state) {
    const double t = state.t;
    StaticStartResult result;
    if (state.q.size() != nq_ || state.v.size() != nv_) {
        throw InvalidModelError(t, "static start: the state does not match the model");
    }
    if (nv_ == 0) {
        state.v = Eigen::VectorXd::Zero(0);
        return result;
    }
    const std::vector<spatial::Vector6d> saved_carried = carried_load_;
    try {
        if (!carried_.empty()) {
            carried_load_ = static_carried_loads_at(state.q);
        }
        DynamicsTerms start;
        evaluate(t, state.q, Eigen::VectorXd::Zero(nv_), start);
        const std::vector<bool> rotational = rotational_coordinates(model_, v_offset_, nv_);
        for (Eigen::Index i = 0; i < nv_; ++i) {
            const double applied = std::max(std::abs(start.force[i]), std::abs(start.bias[i]));
            if (rotational[static_cast<std::size_t>(i)]) {
                result.torque_scale = std::max(result.torque_scale, applied);
            } else {
                result.force_scale = std::max(result.force_scale, applied);
            }
        }
        if (result.force_scale == 0.0 && result.torque_scale == 0.0) {
            carried_load_ = saved_carried;
            state.v = Eigen::VectorXd::Zero(nv_);
            return result;
        }
        if (result.force_scale == 0.0) {
            result.force_scale = result.torque_scale;
        }
        if (result.torque_scale == 0.0) {
            result.torque_scale = result.force_scale;
        }
        Eigen::VectorXd scale(nv_);
        for (Eigen::Index i = 0; i < nv_; ++i) {
            if (rotational[static_cast<std::size_t>(i)]) {
                scale[i] = result.torque_scale;
            } else {
                scale[i] = result.force_scale;
            }
        }
        const auto relative = [&scale](const StaticTrial& trial) {
            return trial.balanced.cwiseAbs().cwiseQuotient(scale).maxCoeff();
        };
        const double noise = static_start_noise_factor * std::numeric_limits<double>::epsilon() *
                             std::max(result.force_scale, result.torque_scale) / static_start_difference_step;
        const std::vector<Eigen::Index> position = scalar_positions(model_, v_offset_, q_offset_, nv_);
        const Eigen::MatrixXd first_raw = static_tangent(t, state.q);
        std::vector<bool> looped(model_.bodies.size(), false);
        for (const LoopConstraint& loop : model_.constraints) {
            for (const Eigen::Index b : {loop.body_a, loop.body_b}) {
                if (b >= 0) {
                    looped[static_cast<std::size_t>(b)] = true;
                }
            }
        }
        const auto unsprung = [this, &looped](Eigen::Index dof) {
            for (std::size_t b = 0; b < model_.bodies.size(); ++b) {
                const Joint& joint = model_.bodies[b].joint;
                if (v_offset_[b] == dof) {
                    return !looped[b] && (joint.stiffness.size() == 0 || joint.stiffness.cwiseAbs().maxCoeff() == 0.0);
                }
            }
            return false;
        };
        const Eigen::VectorXd first_residual = start.force - start.bias;
        std::vector<bool> frozen(static_cast<std::size_t>(nv_), false);
        for (Eigen::Index i = 0; i < nv_; ++i) {
            const auto k = static_cast<std::size_t>(i);
            if (position[k] >= 0 && std::abs(first_residual[i]) <= static_start_tolerance * scale[i] &&
                driven_[k] == 0 && unsprung(i)) {
                frozen[k] = true;
            }
        }
        bool pruned = true;
        while (pruned) {
            pruned = false;
            for (Eigen::Index i = 0; i < nv_; ++i) {
                if (!frozen[static_cast<std::size_t>(i)]) {
                    continue;
                }
                for (Eigen::Index j = 0; j < nv_; ++j) {
                    if (!frozen[static_cast<std::size_t>(j)] && std::abs(start.stiffness(i, j)) > noise) {
                        frozen[static_cast<std::size_t>(i)] = false;
                        pruned = true;
                        break;
                    }
                }
            }
        }
        for (Eigen::Index i = 0; i < nv_; ++i) {
            if (frozen[static_cast<std::size_t>(i)]) {
                result.frozen.push_back(i);
            }
        }
        const auto check_frozen = [&](const StaticTrial& trial) {
            for (Eigen::Index i = 0; i < nv_; ++i) {
                if (frozen[static_cast<std::size_t>(i)] &&
                    std::abs(trial.balanced[i]) > static_start_tolerance * scale[i]) {
                    throw SolverNonConvergenceError(
                        t, "static start: " + coordinate_label(i) +
                               " was set aside (no spring, no drive, no residual at the start pose) but carries " +
                               scientific(trial.balanced[i]) + " at solve " + std::to_string(result.iterations) +
                               " (ENG-054)");
                }
            }
        };
        Eigen::VectorXd q = state.q;
        Eigen::VectorXd change = Eigen::VectorXd::Zero(nv_);
        double step = static_start_initial_step;
        StaticTrial current = static_trial(t, q, step, first_raw, noise, frozen);
        check_frozen(current);
        result.iterations = 1;
        result.residuals.push_back(relative(current));
        double lowest = relative(current);
        Eigen::VectorXd lowest_q = q;
        Eigen::VectorXd lowest_change = change;
        StaticTrial lowest_trial = current;
        bool inside = false;
        double anchor = 0.0;
        int since_halved = 0;
        while (true) {
            if (lowest <= static_start_target || result.iterations >= static_start_iteration_cap) {
                break;
            }
            if (inside && since_halved >= static_start_stall_window) {
                result.stalled = true;
                break;
            }
            Eigen::VectorXd candidate = integrate_positions(q, current.rate, current.step);
            Eigen::VectorXd unused = Eigen::VectorXd::Zero(nv_);
            bool accepted = true;
            try {
                project_positions(t, candidate, unused);
            } catch (const DriftError&) {
                accepted = false;
            }
            StaticTrial next;
            if (accepted) {
                ++result.iterations;
                try {
                    next = static_trial(t, candidate, step, static_tangent(t, candidate), noise, frozen);
                } catch (const NonFiniteStateError&) {
                    accepted = false;
                }
            }
            if (accepted) {
                check_frozen(next);
                const Eigen::VectorXd move = current.step * current.rate;
                accepted = -0.5 * (current.balanced + next.balanced).dot(move) < 0.0;
            }
            if (accepted) {
                change += current.step * current.rate;
                q = std::move(candidate);
                if (current.full && next.full) {
                    step = static_start_max_step;
                } else {
                    step = std::min(2.0 * step, static_start_max_step);
                }
                current = std::move(next);
            } else {
                step /= 4.0;
                if (step < static_start_min_step || result.iterations >= static_start_iteration_cap) {
                    break;
                }
                current = static_trial(t, q, step, current.raw, noise, frozen);
                ++result.iterations;
            }
            const double reached = relative(current);
            result.residuals.push_back(reached);
            if (reached < lowest) {
                lowest = reached;
                lowest_q = q;
                lowest_change = change;
                lowest_trial = current;
            }
            if (!inside) {
                if (lowest <= static_start_tolerance) {
                    inside = true;
                    anchor = lowest;
                    since_halved = 0;
                }
            } else if (reached <= 0.5 * anchor) {
                anchor = reached;
                since_halved = 0;
            } else {
                ++since_halved;
            }
        }
        q = std::move(lowest_q);
        change = std::move(lowest_change);
        current = std::move(lowest_trial);
        Eigen::Index worst_index = 0;
        result.relative_residual = current.balanced.cwiseAbs().cwiseQuotient(scale).maxCoeff(&worst_index);
        result.residual = std::abs(current.balanced[worst_index]);
        if (result.relative_residual > static_start_tolerance) {
            const auto worst = static_cast<std::size_t>(worst_index);
            std::string unit = "N";
            std::string per = "m";
            if (rotational[worst]) {
                unit = "N m";
                per = "rad";
            }
            const double residual = current.balanced[worst_index];
            const double grip = current.tangent(worst_index, worst_index);
            if (grip <= static_start_tolerance * scale[worst_index]) {
                throw SolverNonConvergenceError(
                    t, "static start: " + coordinate_label(worst_index) +
                           " is unsupported: " + scientific(start.force[worst_index]) + " " + unit + " applied and " +
                           scientific(-start.bias[worst_index]) + " " + unit +
                           " of gravity and bias act on it at the start pose, and after " +
                           std::to_string(result.iterations) + " solves it still carries " + scientific(residual) +
                           " " + unit + " with a tangent stiffness of " + scientific(grip) + " " + unit + "/" + per +
                           ": no stiffness, support or limit holds it (ENG-054)");
            }
            throw SolverNonConvergenceError(
                t, "static start did not converge within " + std::to_string(result.iterations) +
                       " solves: the largest residual is " + scientific(residual) + " " + unit + " on " +
                       coordinate_label(worst_index) + ", " + scientific(result.relative_residual) + " of the scale " +
                       scientific(scale[worst_index]) + " " + unit + " (tolerance " +
                       scientific(static_start_tolerance) + ", ENG-054)");
        }
        static_cast<void>(static_trial(t, q, current.step, current.raw, noise, frozen));
        for (Eigen::Index i = 0; i < nv_; ++i) {
            const auto k = static_cast<std::size_t>(i);
            if (frozen[k]) {
                q[position[k]] = state.q[position[k]];
            }
        }
        for (std::size_t r = 0; r < limits_.size(); ++r) {
            if (limit_impulse_[r] > 0.0) {
                q[limits_[r].position] = limits_[r].bound;
            }
        }
        Eigen::Index moved = 0;
        result.largest_change = change.cwiseAbs().maxCoeff(&moved);
        if (result.largest_change > 0.0) {
            result.coordinate = moved;
        }
        if (!carried_.empty()) {
            carried_load_ = static_carried_loads_at(q);
        }
        state.q = std::move(q);
        state.v = Eigen::VectorXd::Zero(nv_);
    } catch (...) {
        carried_load_ = saved_carried;
        throw;
    }
    return result;
}

StepHealth MultibodyProvider::hold(State& state, double h) {
    if (state.q.size() != nq_ || state.v.size() != nv_) {
        throw InvalidModelError(state.t, "held step: the state does not match the model");
    }
    State before = state;
    before.v = Eigen::VectorXd::Zero(nv_);
    try {
        prepare_carried(before, h);
        carried_momentum_active_ = false;
        carried_step_ = h;
        DynamicsTerms terms;
        evaluate(before.t, before.q, before.v, terms);
    } catch (...) {
        clear_inputs();
        throw;
    }
    impulse_.clear();
    error_ = constraint_errors(before.q);
    limit_impulse_.assign(limits_.size(), 0.0);
    lock_impulse_.assign(lock_rows_.size(), 0.0);
    loss_impulse_.assign(loss_rows_.size(), 0.0);
    limit_overshoot_.setZero();
    State after = before;
    after.t = before.t + h;
    record_outputs(before, after, h);
    outputs_.transmissions = transmission_states(after.q, after.v);
    record_members_and_ropes(before, after, h);
    outputs_.rope_passes = 0;
    ++step_index_;
    for (std::size_t i = 0; i < carried_.size(); ++i) {
        carried_load_[i] = -outputs_.joints[static_cast<std::size_t>(carried_[i].body)].reaction_wrench;
    }
    if (!carried_.empty()) {
        carried_previous_position_ = carried_start_position_;
        carried_has_previous_ = true;
    }
    clear_inputs();
    state = after;
    StepHealth health;
    health.time = after.t;
    health.step = h;
    return health;
}

}  // namespace mechsim::engine
