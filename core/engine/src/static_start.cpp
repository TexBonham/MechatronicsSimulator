#include "mechsim/engine/static_start.hpp"

#include <Eigen/Eigenvalues>
#include <Eigen/LU>
#include <Eigen/QR>
#include <Eigen/SVD>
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

// Tarjan's strongly connected components of "row i depends on column j", in the order Tarjan completes them: every
// block after the blocks it depends on. Nodes and edges are visited in index order, so the order is the model's.
struct Tarjan {
    const std::vector<std::vector<Eigen::Index>>& depends;
    std::vector<Eigen::Index> number;
    std::vector<Eigen::Index> low;
    std::vector<bool> stacked;
    std::vector<Eigen::Index> stack;
    std::vector<std::vector<Eigen::Index>> blocks;
    Eigen::Index counter = 0;

    void visit(Eigen::Index i) {
        const auto k = static_cast<std::size_t>(i);
        number[k] = counter;
        low[k] = counter;
        ++counter;
        stack.push_back(i);
        stacked[k] = true;
        for (const Eigen::Index j : depends[k]) {
            const auto m = static_cast<std::size_t>(j);
            if (number[m] < 0) {
                visit(j);
                low[k] = std::min(low[k], low[m]);
            } else if (stacked[m]) {
                low[k] = std::min(low[k], number[m]);
            }
        }
        if (low[k] == number[k]) {
            std::vector<Eigen::Index> block;
            while (true) {
                const Eigen::Index top = stack.back();
                stack.pop_back();
                stacked[static_cast<std::size_t>(top)] = false;
                block.push_back(top);
                if (top == i) {
                    break;
                }
            }
            std::sort(block.begin(), block.end());
            blocks.push_back(std::move(block));
        }
    }
};

std::vector<std::vector<Eigen::Index>> dependency_order(const std::vector<std::vector<Eigen::Index>>& depends,
                                                        const std::vector<bool>& fixed) {
    const std::size_t n = depends.size();
    Tarjan tarjan{depends,
                  std::vector<Eigen::Index>(n, -1),
                  std::vector<Eigen::Index>(n, -1),
                  std::vector<bool>(n, false),
                  {},
                  {},
                  0};
    for (std::size_t i = 0; i < n; ++i) {
        if (!fixed[i] && tarjan.number[i] < 0) {
            tarjan.visit(static_cast<Eigen::Index>(i));
        }
    }
    return tarjan.blocks;
}

Eigen::MatrixXd gather(const Eigen::MatrixXd& full, const std::vector<Eigen::Index>& index) {
    const auto n = static_cast<Eigen::Index>(index.size());
    Eigen::MatrixXd out(n, n);
    for (Eigen::Index i = 0; i < n; ++i) {
        for (Eigen::Index j = 0; j < n; ++j) {
            out(i, j) = full(index[static_cast<std::size_t>(i)], index[static_cast<std::size_t>(j)]);
        }
    }
    return out;
}

Eigen::VectorXd gather(const Eigen::VectorXd& full, const std::vector<Eigen::Index>& index) {
    Eigen::VectorXd out(static_cast<Eigen::Index>(index.size()));
    for (std::size_t i = 0; i < index.size(); ++i) {
        out[static_cast<Eigen::Index>(i)] = full[index[i]];
    }
    return out;
}

void scatter(const Eigen::VectorXd& part, const std::vector<Eigen::Index>& index, Eigen::VectorXd& full) {
    for (std::size_t i = 0; i < index.size(); ++i) {
        full[index[i]] = part[static_cast<Eigen::Index>(i)];
    }
}

// The measured difference noise (static_start.hpp, Neutrality): the largest |D_ij - D_ji| over the pairs whose true
// tangent is symmetric.
double antisymmetric_noise(const Eigen::MatrixXd& raw, const std::vector<bool>& paired) {
    double largest = 0.0;
    for (Eigen::Index i = 0; i < raw.rows(); ++i) {
        if (!paired[static_cast<std::size_t>(i)]) {
            continue;
        }
        for (Eigen::Index j = i + 1; j < raw.cols(); ++j) {
            if (paired[static_cast<std::size_t>(j)]) {
                largest = std::max(largest, std::abs(raw(i, j) - raw(j, i)));
            }
        }
    }
    return largest;
}

}  // namespace

// ===== Static start ======================================================

struct MultibodyProvider::StaticSetup {
    Eigen::VectorXd scale;     // per coordinate, its kind's scale, N or N m
    std::vector<bool> paired;  // coordinates whose tangent pairs are symmetric (the noise measure's pairs)
    double floor = 0.0;        // eps F / d: one unit of round-off of the largest scale over the difference step
};

struct MultibodyProvider::StaticTrial {
    Eigen::VectorXd rate;                 // w, the pseudo-step's constrained velocity: dq = s w
    Eigen::VectorXd balanced;             // b = S w / s plus the unloaded neutral residual, N or N m
    Eigen::MatrixXd tangent;              // T: K_t with the entries within the noise set to zero
    Eigen::MatrixXd raw;                  // D, the unsymmetrised difference tangent at the trial's q
    double step = 0.0;                    // s
    double noise = 0.0;                   // nu, the measured difference noise at the trial's q
    bool full = false;                    // no negative curvature beyond the allowance was dropped
    int neutral = 0;                      // unloaded neutral directions (zero step)
    std::vector<Eigen::Index> axes;       // coordinates that are an unloaded neutral direction by themselves
    std::vector<Eigen::VectorXd> loaded;  // loaded neutral directions, unit, full space
};

Eigen::VectorXd MultibodyProvider::static_residual(double t, const Eigen::VectorXd& q) const {
    DynamicsTerms terms;
    evaluate(t, q, Eigen::VectorXd::Zero(nv_), terms);
    return terms.force - terms.bias;
}

Eigen::MatrixXd MultibodyProvider::static_tangent(double t, const Eigen::VectorXd& q, bool hold_ropes) {
    // The carried pairs' loads stay those of q: the one-way carried load is no potential force (ENG-052).
    if (!carried_.empty()) {
        carried_load_ = static_carried_loads_at(q);
    }
    if (hold_ropes) {
        rope_set_ = rope_length_set(q, Eigen::VectorXd::Zero(nv_));
        rope_set_active_ = true;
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
    rope_set_active_ = false;
    return tangent;
}

MultibodyProvider::StaticTrial MultibodyProvider::static_trial(double t, const Eigen::VectorXd& q, double step,
                                                               const Eigen::MatrixXd& raw, const StaticSetup& setup) {
    if (!carried_.empty()) {
        carried_load_ = static_carried_loads_at(q);
    }
    const Eigen::VectorXd zero = Eigen::VectorXd::Zero(nv_);
    DynamicsTerms terms;
    evaluate(t, q, zero, terms);
    const Eigen::MatrixXd mass = terms.mass.selfadjointView<Eigen::Lower>();
    const Eigen::VectorXd residual = terms.force - terms.bias;
    const double s2 = step * step;
    StaticTrial trial;
    trial.step = step;
    trial.raw = raw;
    trial.noise = std::max(antisymmetric_noise(raw, setup.paired), setup.floor);
    const double noise = trial.noise;
    Eigen::MatrixXd tangent = terms.stiffness + (raw - terms.stiffness);
    for (Eigen::Index j = 0; j < nv_; ++j) {
        for (Eigen::Index i = 0; i < nv_; ++i) {
            if (std::abs(tangent(i, j)) <= noise) {
                tangent(i, j) = 0.0;
            }
        }
    }
    trial.tangent = tangent;
    const Eigen::MatrixXd geometric = tangent - terms.stiffness;

    // The unilateral rows the provider's own constraint solve takes as active at this iterate (on the full system of
    // brief M4-E11d), as bilateral rows with their targets.
    std::vector<Eigen::RowVectorXd> rows;
    std::vector<double> targets;
    if (!limits_.empty() || !lock_rows_.empty()) {
        const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> modes(0.5 * (geometric + geometric.transpose()));
        const Eigen::VectorXd held = modes.eigenvalues().cwiseMax(0.0);
        const Eigen::MatrixXd system =
            mass + s2 * (terms.stiffness + modes.eigenvectors() * held.asDiagonal() * modes.eigenvectors().transpose());
        Eigen::VectorXd probe = Eigen::PartialPivLU<Eigen::MatrixXd>(system).solve(step * residual);
        solve_constraints(t, step, q, system, probe);
        for (std::size_t r = 0; r < limits_.size(); ++r) {
            if (limit_impulse_[r] > 0.0) {
                const LimitRow& row = limits_[r];
                Eigen::RowVectorXd line = Eigen::RowVectorXd::Zero(nv_);
                line[row.dof] = row.sign;
                rows.push_back(line);
                targets.push_back(-std::max(row.sign * (q[row.position] - row.bound), 0.0) / step);
            }
        }
        for (std::size_t r = 0; r < lock_rows_.size(); ++r) {
            if (lock_impulse_[r] > 0.0 || lock_rows_[r].bilateral) {
                Eigen::RowVectorXd line = Eigen::RowVectorXd::Zero(nv_);
                line[lock_rows_[r].dof] = lock_rows_[r].sign;
                rows.push_back(line);
                targets.push_back(0.0);
            }
        }
    }
    if (!model_.constraints.empty()) {
        BilateralRows loops;
        bilateral_rows(t, q, loops);
        for (Eigen::Index k = 0; k < loops.jacobian.rows(); ++k) {
            if (loops.jacobian.row(k).cwiseAbs().maxCoeff() > 0.0) {
                rows.emplace_back(loops.jacobian.row(k));
                targets.push_back(0.0);
            }
        }
    }
    std::vector<bool> touched(static_cast<std::size_t>(nv_), false);
    for (const Eigen::RowVectorXd& line : rows) {
        for (Eigen::Index i = 0; i < nv_; ++i) {
            if (line[i] != 0.0) {
                touched[static_cast<std::size_t>(i)] = true;
            }
        }
    }

    // A coordinate on which nothing acts (its row of T zero), in no row, with its residual within the tolerance is an
    // unloaded neutral direction along its own axis: it takes no step and leaves the system.
    std::vector<bool> fixed(static_cast<std::size_t>(nv_), false);
    for (Eigen::Index i = 0; i < nv_; ++i) {
        const auto k = static_cast<std::size_t>(i);
        if (!touched[k] && tangent.row(i).cwiseAbs().maxCoeff() == 0.0 &&
            std::abs(residual[i]) <= static_start_tolerance * setup.scale[i]) {
            fixed[k] = true;
            trial.axes.push_back(i);
            ++trial.neutral;
        }
    }

    // Blocks: the strongly connected sets of the dependency graph (row i depends on column j through T or H, and the
    // coordinates of one row of J on each other), solved in dependency order: a block's rows see the steps of the
    // blocks it depends on, never the reverse (block-triangular, exact for a one-way coupling).
    std::vector<std::vector<Eigen::Index>> depends(static_cast<std::size_t>(nv_));
    for (Eigen::Index i = 0; i < nv_; ++i) {
        if (fixed[static_cast<std::size_t>(i)]) {
            continue;
        }
        for (Eigen::Index j = 0; j < nv_; ++j) {
            if (j != i && !fixed[static_cast<std::size_t>(j)] && (tangent(i, j) != 0.0 || mass(i, j) != 0.0)) {
                depends[static_cast<std::size_t>(i)].push_back(j);
            }
        }
    }
    for (const Eigen::RowVectorXd& line : rows) {
        Eigen::Index first = -1;
        for (Eigen::Index i = 0; i < nv_; ++i) {
            if (line[i] != 0.0) {
                if (first < 0) {
                    first = i;
                } else {
                    depends[static_cast<std::size_t>(first)].push_back(i);
                    depends[static_cast<std::size_t>(i)].push_back(first);
                }
            }
        }
    }
    const std::vector<std::vector<Eigen::Index>> blocks = dependency_order(depends, fixed);

    trial.rate = Eigen::VectorXd::Zero(nv_);
    trial.balanced = Eigen::VectorXd::Zero(nv_);
    trial.full = true;
    Eigen::VectorXd clamp = Eigen::VectorXd::Zero(nv_);
    Eigen::VectorXd unloaded_all = Eigen::VectorXd::Zero(nv_);
    Eigen::VectorXd idle_residual = residual;
    std::vector<bool> idle(static_cast<std::size_t>(nv_), false);
    for (Eigen::Index i = 0; i < nv_; ++i) {
        if (fixed[static_cast<std::size_t>(i)]) {
            idle[static_cast<std::size_t>(i)] = true;
        }
    }
    const double eps = std::numeric_limits<double>::epsilon();
    for (const std::vector<Eigen::Index>& index : blocks) {
        const auto n = static_cast<Eigen::Index>(index.size());
        std::vector<std::size_t> mine;
        for (std::size_t r = 0; r < rows.size(); ++r) {
            for (Eigen::Index i = 0; i < nv_; ++i) {
                if (rows[r][i] != 0.0) {
                    if (std::find(index.begin(), index.end(), i) != index.end()) {
                        mine.push_back(r);
                    }
                    break;
                }
            }
        }
        const Eigen::VectorXd r_b = gather(residual, index);
        Eigen::VectorXd drive(n);
        for (Eigen::Index i = 0; i < n; ++i) {
            const Eigen::Index row = index[static_cast<std::size_t>(i)];
            drive[i] = mass.row(row).dot(trial.rate) + s2 * tangent.row(row).dot(trial.rate);
        }
        Eigen::MatrixXd lines(static_cast<Eigen::Index>(mine.size()), n);
        Eigen::VectorXd aims(static_cast<Eigen::Index>(mine.size()));
        for (std::size_t k = 0; k < mine.size(); ++k) {
            const auto row = static_cast<Eigen::Index>(k);
            for (Eigen::Index i = 0; i < n; ++i) {
                lines(row, i) = rows[mine[k]][index[static_cast<std::size_t>(i)]];
            }
            aims[row] = targets[mine[k]];
        }
        bool aimed = false;
        if (aims.size() > 0) {
            aimed = aims.cwiseAbs().maxCoeff() > 0.0;
        }
        const Eigen::MatrixXd t_b = gather(tangent, index);
        const Eigen::MatrixXd g_b = gather(geometric, index);
        const Eigen::MatrixXd h_b = gather(mass, index);
        Eigen::MatrixXd basis = Eigen::MatrixXd::Identity(n, n);
        Eigen::VectorXd particular = Eigen::VectorXd::Zero(n);
        if (lines.rows() > 0) {
            std::vector<Eigen::Index> touched_here;
            std::vector<Eigen::Index> free_here;
            for (Eigen::Index i = 0; i < n; ++i) {
                if (lines.col(i).cwiseAbs().maxCoeff() > 0.0) {
                    touched_here.push_back(i);
                } else {
                    free_here.push_back(i);
                }
            }
            const auto m = static_cast<Eigen::Index>(touched_here.size());
            Eigen::MatrixXd local(lines.rows(), m);
            for (Eigen::Index k = 0; k < m; ++k) {
                local.col(k) = lines.col(touched_here[static_cast<std::size_t>(k)]);
            }
            Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(local.transpose());
            qr.setThreshold(eps * static_cast<double>(std::max(m, lines.rows())));
            const Eigen::Index rank = qr.rank();
            const Eigen::MatrixXd q_full = qr.householderQ();
            const auto loose = static_cast<Eigen::Index>(free_here.size());
            basis = Eigen::MatrixXd::Zero(n, loose + m - rank);
            for (Eigen::Index k = 0; k < loose; ++k) {
                basis(free_here[static_cast<std::size_t>(k)], k) = 1.0;
            }
            for (Eigen::Index k = 0; k < m; ++k) {
                basis.row(touched_here[static_cast<std::size_t>(k)]).tail(m - rank) = q_full.row(k).tail(m - rank);
            }
            if (aimed) {
                particular = Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd>(lines).solve(aims);
            }
        }
        const Eigen::VectorXd free_residual = basis * (basis.transpose() * r_b);
        bool balanced = true;
        for (Eigen::Index i = 0; i < n; ++i) {
            if (std::abs(free_residual[i]) > static_start_target * setup.scale[index[static_cast<std::size_t>(i)]]) {
                balanced = false;
            }
        }
        const Eigen::Index z = basis.cols();
        Eigen::MatrixXd span = basis;
        Eigen::VectorXd unloaded = Eigen::VectorXd::Zero(n);
        if (z > 0) {
            const Eigen::MatrixXd reduced = basis.transpose() * t_b * basis;
            const Eigen::JacobiSVD<Eigen::MatrixXd> left(reduced, Eigen::ComputeFullU);
            const Eigen::MatrixXd& vectors = left.matrixU();
            Eigen::Index stiff = 0;
            while (stiff < z && left.singularValues()[stiff] > noise) {
                ++stiff;
            }
            const Eigen::Index k = z - stiff;
            if (k > 0) {
                const Eigen::MatrixXd neutral = vectors.rightCols(k);
                const Eigen::VectorXd share = neutral.transpose() * (basis.transpose() * r_b);
                const Eigen::VectorXd along = basis * (neutral * share);
                bool loaded = false;
                for (Eigen::Index i = 0; i < n; ++i) {
                    if (std::abs(along[i]) > static_start_tolerance * setup.scale[index[static_cast<std::size_t>(i)]]) {
                        loaded = true;
                    }
                }
                Eigen::Index kept = z - k;
                if (loaded) {
                    kept += 1;
                }
                Eigen::MatrixXd directions(z, kept);
                directions.leftCols(z - k) = vectors.leftCols(z - k);
                if (loaded) {
                    const Eigen::VectorXd line = (neutral * share) / share.norm();
                    directions.col(z - k) = line;
                    Eigen::VectorXd full = Eigen::VectorXd::Zero(nv_);
                    scatter(basis * line, index, full);
                    trial.loaded.push_back(full);
                    unloaded = along - (basis * line) * line.dot(basis.transpose() * r_b);
                    trial.neutral += static_cast<int>(k) - 1;
                } else {
                    unloaded = along;
                    trial.neutral += static_cast<int>(k);
                }
                span = basis * directions;
            }
        }
        if (!aimed && balanced && drive.cwiseAbs().maxCoeff() == 0.0) {
            for (const Eigen::Index i : index) {
                idle[static_cast<std::size_t>(i)] = true;
            }
            scatter(free_residual, index, idle_residual);
            continue;
        }
        Eigen::VectorXd w_b = particular;
        const Eigen::Index p = span.cols();
        if (p > 0) {
            const Eigen::MatrixXd across = span.transpose();
            const Eigen::MatrixXd bent = across * g_b * span;
            const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> modes(0.5 * (bent + bent.transpose()));
            const Eigen::VectorXd& curvature = modes.eigenvalues();
            const double allowance = std::max(noise, static_start_curvature_ratio * curvature.cwiseAbs().maxCoeff());
            if (curvature.minCoeff() < -allowance) {
                trial.full = false;
            }
            Eigen::MatrixXd dropped = Eigen::MatrixXd::Zero(p, p);
            for (Eigen::Index k = 0; k < p; ++k) {
                if (curvature[k] < -noise) {
                    dropped += curvature[k] * modes.eigenvectors().col(k) * modes.eigenvectors().col(k).transpose();
                }
            }
            const Eigen::MatrixXd system = across * h_b * span + s2 * (across * t_b * span - dropped);
            const Eigen::VectorXd rhs = across * (step * r_b - drive - (h_b * particular + s2 * (t_b * particular)));
            const Eigen::VectorXd y = Eigen::PartialPivLU<Eigen::MatrixXd>(system).solve(rhs);
            w_b = particular + span * y;
            Eigen::VectorXd kept_clamp = Eigen::VectorXd::Zero(nv_);
            scatter(span * (dropped * y), index, kept_clamp);
            clamp += kept_clamp;
        }
        scatter(w_b, index, trial.rate);
        Eigen::VectorXd spread = Eigen::VectorXd::Zero(nv_);
        scatter(unloaded, index, spread);
        unloaded_all += spread;
    }
    trial.balanced = (mass * trial.rate) / step + step * (tangent * trial.rate) - step * clamp + unloaded_all;
    for (Eigen::Index i = 0; i < nv_; ++i) {
        if (idle[static_cast<std::size_t>(i)]) {
            trial.balanced[i] = idle_residual[i];
        }
    }
    if (!trial.rate.allFinite() || !trial.balanced.allFinite()) {
        throw NonFiniteStateError(t, "static start: the iterate is not finite");
    }
    return trial;
}

// static_start.hpp, Ropes: the tangent over each iterate's own taut set only where the tangent as it is measured finds
// no static state, so a start it does find is the same to the bit.
StaticStartResult MultibodyProvider::static_start(State& state) {
    try {
        return solve_static_start(state, false);
    } catch (const EngineError&) {
        if (model_.ropes.empty()) {
            throw;
        }
    }
    return solve_static_start(state, true);
}

std::string MultibodyProvider::start_label(Eigen::Index dof) const {
    std::string label = coordinate_label(dof);
    for (std::size_t r = 0; r < model_.ropes.size(); ++r) {
        const std::string by_index = "(rope " + std::to_string(r) + " node ";
        const std::size_t found = label.find(by_index);
        if (found != std::string::npos && !model_.ropes[r].name.empty()) {
            label.replace(found, by_index.size(), "(rope '" + model_.ropes[r].name + "' node ");
        }
    }
    return label;
}

std::string MultibodyProvider::slack_ropes_at(const Eigen::VectorXd& q, Eigen::Index dof) const {
    Eigen::Index body = 0;
    while (body + 1 < static_cast<Eigen::Index>(v_offset_.size()) &&
           v_offset_[static_cast<std::size_t>(body + 1)] <= dof) {
        ++body;
    }
    std::string text;
    const std::vector<BodyOutput> poses = body_states(q, Eigen::VectorXd::Zero(nv_));
    const auto in_world = [&poses](Eigen::Index on, const Eigen::Vector3d& point) -> Eigen::Vector3d {
        if (on < 0) {
            return point;
        }
        const BodyOutput& pose = poses[static_cast<std::size_t>(on)];
        return pose.position + pose.orientation * point;
    };
    for (std::size_t r = 0; r < model_.ropes.size(); ++r) {
        const Rope& rope = model_.ropes[r];
        if ((rope.from_body != body && rope.to_body != body) || rope_attached_[r] == 0) {
            continue;
        }
        const double apart = (in_world(rope.to_body, rope.to_point) - in_world(rope.from_body, rope.from_point)).norm();
        if (apart >= rope_rest_[r]) {
            continue;
        }
        std::string name = std::to_string(r);
        if (!rope.name.empty()) {
            name = "'" + rope.name + "'";
        }
        text += "; rope " + name + ", " + scientific(rope_rest_[r]) + " m long, is slack there with its ends " +
                scientific(apart) + " m apart";
    }
    return text;
}

StaticStartResult MultibodyProvider::solve_static_start(State& state, bool hold_ropes) {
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
        const double gravity = model_.gravity.norm();
        if (gravity > 0.0) {
            const std::vector<BodyOutput> poses = body_states(state.q, Eigen::VectorXd::Zero(nv_));
            const auto count = poses.size();
            std::vector<double> weight(count, 0.0);
            std::vector<double> moment(count, 0.0);
            for (std::size_t k = 0; k < count; ++k) {
                const Body& body = model_.bodies[k];
                const Eigen::Vector3d centre = poses[k].position + (poses[k].orientation * body.com);
                auto a = static_cast<Eigen::Index>(k);
                while (a >= 0) {
                    const auto above = static_cast<std::size_t>(a);
                    weight[above] += gravity * body.mass;
                    moment[above] += gravity * body.mass * (centre - poses[above].position).norm();
                    a = model_.bodies[above].parent;
                }
            }
            for (std::size_t b = 0; b < count; ++b) {
                Eigen::Index next = nv_;
                if (b + 1 < v_offset_.size()) {
                    next = v_offset_[b + 1];
                }
                for (Eigen::Index i = v_offset_[b]; i < next; ++i) {
                    if (rotational[static_cast<std::size_t>(i)]) {
                        result.moment_scale = std::max(result.moment_scale, moment[b]);
                    } else {
                        result.weight_scale = std::max(result.weight_scale, weight[b]);
                    }
                }
            }
        }
        const double round_off = static_start_round_off * std::numeric_limits<double>::epsilon();
        if (result.force_scale <= round_off * result.weight_scale) {
            result.force_scale = 0.0;
        }
        if (result.torque_scale <= round_off * result.moment_scale) {
            result.torque_scale = 0.0;
        }
        const bool unloaded = result.force_scale == 0.0 && result.torque_scale == 0.0;
        result.force_scale = std::max(result.force_scale, static_start_gravity_floor * result.weight_scale);
        result.torque_scale = std::max(result.torque_scale, static_start_gravity_floor * result.moment_scale);
        if (unloaded) {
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
        StaticSetup setup;
        setup.scale.resize(nv_);
        for (Eigen::Index i = 0; i < nv_; ++i) {
            if (rotational[static_cast<std::size_t>(i)]) {
                setup.scale[i] = result.torque_scale;
            } else {
                setup.scale[i] = result.force_scale;
            }
        }
        const Eigen::VectorXd& scale = setup.scale;
        // Pairs with a symmetric true tangent: not a body-frame rotation (its term in the net force is not symmetric
        // away from equilibrium) and not on a carrying member (the carried load's one-way dependence on the carriage).
        setup.paired.assign(static_cast<std::size_t>(nv_), true);
        for (std::size_t b = 0; b < model_.bodies.size(); ++b) {
            const JointType type = model_.bodies[b].joint.type;
            if (type == JointType::Free || type == JointType::Spherical) {
                for (Eigen::Index k = 0; k < 3; ++k) {
                    setup.paired[static_cast<std::size_t>(v_offset_[b] + k)] = false;
                }
            }
        }
        for (const LumpedBeam& beam : model_.members) {
            if (beam.carried.empty()) {
                continue;
            }
            std::vector<Eigen::Index> bodies = beam.bodies;
            if (beam.roller >= 0) {
                bodies.push_back(beam.roller);
            }
            for (const Eigen::Index b : bodies) {
                const auto k = static_cast<std::size_t>(b);
                Eigen::Index next = nv_;
                if (k + 1 < v_offset_.size()) {
                    next = v_offset_[k + 1];
                }
                for (Eigen::Index i = v_offset_[k]; i < next; ++i) {
                    setup.paired[static_cast<std::size_t>(i)] = false;
                }
            }
        }
        setup.floor = std::numeric_limits<double>::epsilon() * std::max(result.force_scale, result.torque_scale) /
                      static_start_difference_step;
        const auto relative = [&scale](const StaticTrial& trial) {
            return trial.balanced.cwiseAbs().cwiseQuotient(scale).maxCoeff();
        };
        const Eigen::Index tangent_cost = 2 * nv_;
        Eigen::VectorXd q = state.q;
        Eigen::VectorXd change = Eigen::VectorXd::Zero(nv_);
        double step = static_start_initial_step;
        StaticTrial current = static_trial(t, q, step, static_tangent(t, q, hold_ropes), setup);
        result.evaluations = static_cast<int>(tangent_cost) + 1;
        result.noise = current.noise;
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
                result.evaluations += static_cast<int>(tangent_cost) + 1;
                try {
                    next = static_trial(t, candidate, step, static_tangent(t, candidate, hold_ropes), setup);
                } catch (const NonFiniteStateError&) {
                    accepted = false;
                }
            }
            if (accepted) {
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
                current = static_trial(t, q, step, current.raw, setup);
                ++result.iterations;
                result.evaluations += 1;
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
            Eigen::Index named = worst_index;
            double held = current.tangent(worst_index, worst_index);
            bool unsupported = held <= static_start_tolerance * scale[worst_index];
            for (const Eigen::VectorXd& line : current.loaded) {
                // A direction whose stiffness, as measured, balances what is left within 1 m or 1 rad is held: it was
                // taken for neutral by a noise that is none (static_start.hpp, Neutrality (a)).
                if (line[worst_index] != 0.0 && line.dot(current.raw * line) <= result.residual) {
                    static_cast<void>(line.cwiseAbs().maxCoeff(&named));
                    held = line.dot(current.raw * line);
                    unsupported = true;
                    break;
                }
            }
            const auto worst = static_cast<std::size_t>(named);
            std::string unit = "N";
            std::string per = "m";
            if (rotational[worst]) {
                unit = "N m";
                per = "rad";
            }
            if (unsupported) {
                std::string why = "no stiffness, support or limit holds it at the start pose";
                if (held > static_start_tolerance * scale[named]) {
                    std::string left = " N";
                    if (rotational[static_cast<std::size_t>(worst_index)]) {
                        left = " N m";
                    }
                    why = "too little to hold what is left, " + scientific(current.balanced[worst_index]) + left +
                          " on " + start_label(worst_index);
                }
                throw SolverNonConvergenceError(
                    t, "static start: " + start_label(named) + " is unsupported: " + scientific(start.force[named]) +
                           " " + unit + " applied and " + scientific(-start.bias[named]) + " " + unit +
                           " of gravity and bias act on it at the start pose, and after " +
                           std::to_string(result.iterations) + " solves it still carries " +
                           scientific(current.balanced[named]) + " " + unit + " with a tangent stiffness of " +
                           scientific(held) + " " + unit + "/" + per + ": " + why + slack_ropes_at(state.q, named) +
                           " (ENG-054)");
            }
            throw SolverNonConvergenceError(
                t, "static start did not converge within " + std::to_string(result.iterations) +
                       " solves: the largest residual is " + scientific(current.balanced[worst_index]) + " " + unit +
                       " on " + start_label(worst_index) + ", " + scientific(result.relative_residual) +
                       " of the scale " + scientific(scale[worst_index]) + " " + unit + " (tolerance " +
                       scientific(static_start_tolerance) + ", ENG-054)");
        }
        result.neutral = current.axes;
        result.neutral_directions = current.neutral;
        // The trial at the returned q leaves its active limit rows in limit_impulse_, read just below.
        static_cast<void>(static_trial(t, q, current.step, current.raw, setup));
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
        rope_set_active_ = false;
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
    for (const Eigen::Index d : backlash_dofs_) {
        drive_applied_[d] = backlash_force(d, before.q[dof_position_[static_cast<std::size_t>(d)]], 0.0);
    }
    State after = before;
    after.t = before.t + h;
    record_outputs(before, after, h, ForceReading::AtStart);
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
