#include "mechsim/engine/static_start.hpp"

#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "mechsim/engine/engine_error.hpp"
#include "mechsim/engine/multibody_provider.hpp"

namespace mechsim::engine {

// ===== Static start ======================================================

struct MultibodyProvider::StaticTrial {
    Eigen::VectorXd rate;      // w, the pseudo-step's constrained velocity: dq = s w
    Eigen::VectorXd balanced;  // b = (H + s^2 K) w / s = r + J^T Lambda / s, N or N m
    double step = 0.0;         // s
};

MultibodyProvider::StaticTrial MultibodyProvider::static_trial(double t, const Eigen::VectorXd& q, double step) {
    if (!carried_.empty()) {
        carried_load_ = static_carried_loads_at(q);
    }
    const Eigen::VectorXd zero = Eigen::VectorXd::Zero(nv_);
    DynamicsTerms terms;
    evaluate(t, q, zero, terms);
    const Eigen::MatrixXd lower = terms.mass.selfadjointView<Eigen::Lower>();
    const Eigen::MatrixXd system = lower + (step * step) * terms.stiffness;
    StaticTrial trial;
    trial.step = step;
    trial.rate = Eigen::PartialPivLU<Eigen::MatrixXd>(system).solve(step * (terms.force - terms.bias));
    solve_constraints(t, step, q, system, trial.rate);
    trial.balanced = (system * trial.rate) / step;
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
        result.scale = std::max(start.force.cwiseAbs().maxCoeff(), start.bias.cwiseAbs().maxCoeff());
        if (result.scale == 0.0) {
            carried_load_ = saved_carried;
            state.v = Eigen::VectorXd::Zero(nv_);
            return result;
        }
        Eigen::VectorXd q = state.q;
        Eigen::VectorXd change = Eigen::VectorXd::Zero(nv_);
        double step = static_start_initial_step;
        StaticTrial current = static_trial(t, q, step);
        result.iterations = 1;
        while (true) {
            const double worst = current.balanced.cwiseAbs().maxCoeff();
            if (worst <= static_start_target * result.scale || result.iterations >= static_start_iteration_cap) {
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
                next = static_trial(t, candidate, step);
                ++result.iterations;
                const Eigen::VectorXd move = current.step * current.rate;
                accepted = -0.5 * (current.balanced + next.balanced).dot(move) < 0.0;
            }
            if (accepted) {
                change += current.step * current.rate;
                q = std::move(candidate);
                current = std::move(next);
                step = std::min(2.0 * step, static_start_max_step);
                continue;
            }
            if (worst <= static_start_tolerance * result.scale) {
                break;
            }
            step /= 4.0;
            if (step < static_start_min_step || result.iterations >= static_start_iteration_cap) {
                break;
            }
            current = static_trial(t, q, step);
            ++result.iterations;
        }
        Eigen::Index worst_index = 0;
        result.residual = current.balanced.cwiseAbs().maxCoeff(&worst_index);
        if (result.residual > static_start_tolerance * result.scale) {
            throw SolverNonConvergenceError(
                t, "static start did not converge within " + std::to_string(result.iterations) +
                       " solves: " + coordinate_label(worst_index) + " keeps an unbalanced generalized force of " +
                       std::to_string(current.balanced[worst_index]) +
                       " (N or N m) that no stiffness or support holds (ENG-054)");
        }
        static_cast<void>(static_trial(t, q, current.step));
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
