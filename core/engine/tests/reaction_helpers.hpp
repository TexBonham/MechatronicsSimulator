#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cstddef>
#include <functional>
#include <utility>
#include <vector>

#include "mechsim/engine/drag.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/multibody_model.hpp"
#include "mechsim/engine/multibody_provider.hpp"
#include "mechsim/engine/rope.hpp"
#include "mechsim/engine/state.hpp"

namespace mechsim::engine::test {

// The balance a step's recorded forces are held to (briefs M8-E1, M9-E2); derivation in test_rope_reaction.cpp.

inline double mass_of(const MultibodyModel& model, Eigen::Index body) {
    return model.bodies[static_cast<std::size_t>(body)].mass;
}

inline const JointOutput& joint_of(const MultibodyProvider& provider, Eigen::Index body) {
    return provider.outputs().joints[static_cast<std::size_t>(body)];
}

// World velocity of every body's center of mass.
inline std::vector<Eigen::Vector3d> com_velocities(const MultibodyProvider& provider, const State& state) {
    std::vector<Eigen::Vector3d> out;
    const std::vector<BodyOutput> bodies = provider.body_states(state.q, state.v);
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        const Eigen::Vector3d omega = bodies[i].spatial_velocity.head<3>();
        const Eigen::Vector3d arm = bodies[i].orientation * provider.model().bodies[i].com;
        out.emplace_back(bodies[i].origin_velocity + omega.cross(arm));
    }
    return out;
}

inline bool listed(const std::vector<Eigen::Index>& bodies, Eigen::Index body) {
    return std::find(bodies.begin(), bodies.end(), body) != bodies.end();
}

// The sum over every body but those left out of m (a - g), from the recorded motion of one step.
inline Eigen::Vector3d total_load(const MultibodyModel& model, const std::vector<Eigen::Vector3d>& before,
                                  const std::vector<Eigen::Vector3d>& after, double h,
                                  const std::vector<Eigen::Index>& left_out = {}) {
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < model.bodies.size(); ++i) {
        if (!listed(left_out, static_cast<Eigen::Index>(i))) {
            sum += model.bodies[i].mass * ((after[i] - before[i]) / h - model.gravity);
        }
    }
    return sum;
}

// The air's force on every body and rope of one step by ENG-053's law, from the recorded motion: -(1/2) rho C_d A
// abs(u_0) (v_1 - w), u_0 = v_0 - w (a rope segment's across its direction at the start, at its mid point). Bodies with
// DragShape::Area only. A rope end on a body reads that body's velocity with its arm at the start, as the step does.
inline Eigen::Vector3d air_force(const MultibodyModel& model, const std::vector<BodyOutput>& start,
                                 const std::vector<BodyOutput>& end, const std::vector<Eigen::Vector3d>& before,
                                 const std::vector<Eigen::Vector3d>& after) {
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < model.bodies.size(); ++i) {
        const Drag& drag = model.bodies[i].drag;
        if (drag.shape == DragShape::Area) {
            const double c = 0.5 * model.air_density * drag.coefficient * drag.area;
            sum -= c * (before[i] - model.wind).norm() * (after[i] - model.wind);
        }
    }
    for (const Rope& rope : model.ropes) {
        std::vector<Eigen::Vector3d> position;
        std::vector<Eigen::Vector3d> rate;
        std::vector<Eigen::Vector3d> solved;
        const auto add = [&](Eigen::Index body, const Eigen::Vector3d& local) {
            if (body < 0) {
                position.push_back(local);
                rate.emplace_back(Eigen::Vector3d::Zero());
                solved.emplace_back(Eigen::Vector3d::Zero());
                return;
            }
            const auto b = static_cast<std::size_t>(body);
            const Eigen::Vector3d arm = start[b].orientation * (local - model.bodies[b].com);
            position.emplace_back(start[b].position + start[b].orientation * local);
            rate.emplace_back(before[b] + start[b].spatial_velocity.head<3>().cross(arm));
            solved.emplace_back(after[b] + end[b].spatial_velocity.head<3>().cross(arm));
        };
        add(rope.from_body, rope.from_point);
        for (const Eigen::Index node : rope.nodes) {
            add(node, Eigen::Vector3d::Zero());
        }
        add(rope.to_body, rope.to_point);
        const double c =
            0.5 * model.air_density * rope.drag_coefficient * rope.diameter * rope.rest_length / rope.segments;
        for (std::size_t s = 0; s + 1 < position.size(); ++s) {
            const Eigen::Vector3d n = (position[s + 1] - position[s]).normalized();
            const Eigen::Matrix3d across = Eigen::Matrix3d::Identity() - n * n.transpose();
            const Eigen::Vector3d u = across * (0.5 * (rate[s] + rate[s + 1]) - model.wind);
            sum -= c * u.norm() * (across * (0.5 * (solved[s] + solved[s + 1]) - model.wind));
        }
    }
    return sum;
}

using Seen = std::function<void(int, const MultibodyProvider&, const std::vector<Eigen::Vector3d>& before,
                                const std::vector<Eigen::Vector3d>& after)>;

// What the bodies of a run balance to. Every joint but the held ones carries along its freedoms its input alone (1),
// and the held ones, the roots of the trees the ropes hang from among them, carry together the sum over every body of
// m (a - g) (2), less the air's force on them: their transmissions, springs and drives are in their reactions.
struct Watch {
    std::vector<Eigen::Index> held;   // joints with a transmission, a spring or a drive: not read along their freedoms
    std::vector<Eigen::Index> roots;  // joints to the world that carry everything but what is left out
    std::vector<Eigen::Index> left_out;  // bodies the roots do not carry: a member's
    Seen seen;                           // called after every step with the centers' velocities before and after it

    Watch() = default;
    Watch(std::vector<Eigen::Index> held_joints, std::vector<Eigen::Index> root_joints)
        : held(std::move(held_joints)), roots(std::move(root_joints)) {}
};

struct Balance {
    double joint = 0.0;  // N or N m
    double root = 0.0;   // N
    double peak = 0.0;   // largest rope tension, N
    int solved_again = 0;
    int snaps = 0;
};

using Inputs = std::function<void(int, MultibodyProvider&, Eigen::VectorXd&)>;

inline Balance watch_balance(MultibodyProvider& provider, State& state, double h, int steps, const Watch& watch,
                             const Inputs& inputs) {
    const MultibodyModel& model = provider.model();
    SemiImplicitEuler integrator(StepConfig{h});
    Balance out;
    std::vector<Eigen::Vector3d> before = com_velocities(provider, state);
    for (int n = 0; n < steps; ++n) {
        Eigen::VectorXd input = Eigen::VectorXd::Zero(provider.velocity_size());
        if (inputs) {
            inputs(n, provider, input);
        }
        provider.set_generalized_forces(input);
        const std::vector<BodyOutput> start = provider.body_states(state.q, state.v);
        static_cast<void>(provider.step(integrator, state));
        const std::vector<Eigen::Vector3d> after = com_velocities(provider, state);
        for (Eigen::Index i = 0; i < static_cast<Eigen::Index>(model.bodies.size()); ++i) {
            const Eigen::VectorXd force = joint_of(provider, i).generalized_force;
            if (force.size() == 0 || listed(watch.held, i)) {
                continue;
            }
            const Eigen::VectorXd miss = force - input.segment(provider.velocity_offset(i), force.size());
            out.joint = std::max(out.joint, miss.cwiseAbs().maxCoeff());
        }
        Eigen::Vector3d held = Eigen::Vector3d::Zero();
        for (const Eigen::Index root : watch.roots) {
            held += joint_of(provider, root).reaction_wrench.tail<3>();
        }
        const Eigen::Vector3d air = air_force(model, start, provider.outputs().bodies, before, after);
        out.root = std::max(out.root, (held + air - total_load(model, before, after, h, watch.left_out)).norm());
        if (watch.seen) {
            watch.seen(n, provider, before, after);
        }
        before = after;
        for (const RopeOutput& rope : provider.outputs().ropes) {
            out.peak = std::max(out.peak, rope.max_tension);
        }
        if (provider.outputs().rope_passes > 1) {
            ++out.solved_again;
        }
        for (const ModelChangeEvent& event : provider.outputs().events) {
            if (event.kind == ModelChange::RopeSnapped) {
                ++out.snaps;
            }
        }
    }
    return out;
}

inline State start_of(const MultibodyProvider& provider) {
    return State{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
}

inline Body slide(const char* name, Eigen::Index parent, const Eigen::Vector3d& axis, double mass) {
    Body body;
    body.name = name;
    body.parent = parent;
    body.joint.type = JointType::Prismatic;
    body.joint.axis = axis;
    body.mass = mass;
    body.inertia = 1e-3 * Eigen::Matrix3d::Identity();
    return body;
}

}  // namespace mechsim::engine::test
