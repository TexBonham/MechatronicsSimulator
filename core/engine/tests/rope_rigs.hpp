#pragma once

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/QR>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <random>
#include <string>
#include <vector>

#include "energy_helpers.hpp"
#include "mechsim/engine/multibody_model.hpp"
#include "mechsim/engine/multibody_provider.hpp"
#include "mechsim/engine/rope.hpp"
#include "mechsim/engine/spatial.hpp"
#include "mechsim/engine/state.hpp"
#include "multibody_fixtures.hpp"
#include "reaction_helpers.hpp"
#include "rope_helpers.hpp"
#include "spec_tolerances.hpp"

namespace mechsim::engine::test {

// Ropes whose taut set comes back within a step (rope.hpp, A set that comes back; brief M9-E3).

using TimedInputs = std::function<void(double, MultibodyProvider&, Eigen::VectorXd&)>;

struct RopeRig {
    std::string name;
    MultibodyModel model;
    State start;
    TimedInputs inputs;   // set before every step, at the step's start time
    bool driven = false;  // body 0 is held by a drive
};

inline Rope rig_rope(Eigen::Index from, Eigen::Index to, int segments, double rest, double damping) {
    Rope rope;
    rope.from_body = from;
    rope.to_body = to;
    rope.segments = segments;
    rope.axial_rigidity = 2e5;
    rope.damping = damping;
    rope.mass_per_length = 0.02;
    rope.rest_length = rest;
    return rope;
}

inline void start_at_rest(RopeRig& rig) {
    rig.start = start_of(MultibodyProvider(rig.model));
}

// The crank-rocker at a crank angle of 1 rad, gravity in its plane, a 0.2 kg point on 0.3 m of rope from the middle of
// the coupler, laid straight down at its rest length; 0.5 sin(30 t) N m on the crank.
inline RopeRig four_bar_rig(int segments, double damping) {
    RopeRig rig;
    rig.name = "four-bar, " + std::to_string(segments) + " segments, " + std::to_string(damping) + " N s";
    const FourBar bar = crank_rocker();
    rig.model = four_bar_model(bar, Eigen::Vector3d(0.0, -gravity, 0.0));
    const Eigen::Vector3d closed = four_bar_closure(bar, 1.0);
    const double lay = closed[0] + closed[1];
    const Eigen::Vector3d top = bar.crank * Eigen::Vector3d(std::cos(1.0), std::sin(1.0), 0.0) +
                                0.5 * bar.coupler * Eigen::Vector3d(std::cos(lay), std::sin(lay), 0.0);
    const Eigen::Vector3d end = top - Eigen::Vector3d(0.0, 0.3, 0.0);
    const Eigen::Index load = add_bob(rig.model, end, 0.2);
    Rope rope = rig_rope(1, load, segments, 0.3, damping);
    rope.from_point = Eigen::Vector3d(0.5 * bar.coupler, 0.0, 0.0);
    static_cast<void>(add_rope(rig.model, rope, top, end));
    start_at_rest(rig);
    const MultibodyProvider provider(rig.model);
    for (Eigen::Index body = 0; body < 3; ++body) {
        rig.start.q[provider.position_offset(body)] = closed[body];
    }
    rig.inputs = [](double t, MultibodyProvider&, Eigen::VectorXd& input) { input[0] = 0.5 * std::sin(30.0 * t); };
    return rig;
}

// A free load of mass 1 kg hung off its center of mass from a fixed point, laid drop short of 1 m of rope; no input.
inline RopeRig off_center_rig(int segments, double damping, double off, double drop) {
    RopeRig rig;
    rig.name = "load " + std::to_string(off) + " m off centre, " + std::to_string(segments) + " segments, " +
               std::to_string(damping) + " N s";
    rig.model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
    Body hanger = slide("hanger", -1, Eigen::Vector3d::UnitX(), 1.0);
    hanger.joint.type = JointType::Fixed;
    rig.model.bodies.push_back(hanger);
    const Eigen::Vector3d end(0.0, 0.0, -(1.0 - drop));
    const Eigen::Vector3d arm(off, 0.0, 0.0);
    const Eigen::Index load = add_bob(rig.model, end - arm, 1.0);
    rig.model.bodies.back().joint.type = JointType::Free;
    rig.model.bodies.back().inertia = (0.01 / 6.0) * Eigen::Matrix3d::Identity();
    Rope rope = rig_rope(0, load, segments, 1.0, damping);
    rope.to_point = arm;
    static_cast<void>(add_rope(rig.model, rope, Eigen::Vector3d::Zero(), end));
    start_at_rest(rig);
    return rig;
}

// A rod of 0.5 kg on a drive that swings it by 0.5 sin(30 t) rad, a 0.2 kg point on 0.3 m of rope from its tip.
inline RopeRig driven_rod_rig(double arm, int segments, double damping) {
    RopeRig rig;
    rig.name = "driven rod of " + std::to_string(arm) + " m, " + std::to_string(segments) + " segments, " +
               std::to_string(damping) + " N s";
    rig.driven = true;
    rig.model.gravity = Eigen::Vector3d(0.0, -gravity, 0.0);
    rig.model.bodies.push_back(rod("rod", -1, Eigen::Vector3d::Zero(), arm, 0.5));
    const Eigen::Vector3d tip(arm, 0.0, 0.0);
    const Eigen::Vector3d end = tip - Eigen::Vector3d(0.0, 0.3, 0.0);
    const Eigen::Index load = add_bob(rig.model, end, 0.2);
    Rope rope = rig_rope(0, load, segments, 0.3, damping);
    rope.from_point = tip;
    static_cast<void>(add_rope(rig.model, rope, tip, end));
    start_at_rest(rig);
    rig.inputs = [](double t, MultibodyProvider& provider, Eigen::VectorXd&) {
        provider.set_joint_drive(0, 0, 0.5 * std::sin(30.0 * t), 2e3, 20.0);
    };
    return rig;
}

// Two points of 5 and 2 kg, a rope of the given rest length laid over 0.3 m between them, both let go: at 0.3 m every
// segment sits at its limit to the last bit, for as long as they fall.
inline RopeRig falling_rig(double rest, int segments) {
    RopeRig rig;
    rig.name = "fall, rest length " + std::to_string(rest) + " m, " + std::to_string(segments) + " segments";
    rig.model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
    const Eigen::Vector3d end(0.0, 0.0, -0.3);
    const Eigen::Index top = add_bob(rig.model, Eigen::Vector3d::Zero(), 5.0);
    const Eigen::Index load = add_bob(rig.model, end, 2.0);
    static_cast<void>(add_rope(rig.model, rig_rope(top, load, segments, rest, 20.0), Eigen::Vector3d::Zero(), end));
    start_at_rest(rig);
    return rig;
}

// A rod on a free hinge, set spinning, a point on undamped or damped rope hung at rest from its tip; no
// input.
inline RopeRig spinning_rod_rig(double arm, double rate, int segments, double damping, double mass, double rest,
                                double rigidity, double bar = 0.5) {
    RopeRig rig;
    rig.name = "rod of " + std::to_string(arm) + " m spinning at " + std::to_string(rate) + " rad/s, " +
               std::to_string(segments) + " segments";
    rig.model.gravity = Eigen::Vector3d(0.0, -gravity, 0.0);
    rig.model.bodies.push_back(rod("rod", -1, Eigen::Vector3d::Zero(), arm, bar));
    const Eigen::Vector3d tip(arm, 0.0, 0.0);
    const Eigen::Vector3d end = tip - Eigen::Vector3d(0.0, rest, 0.0);
    const Eigen::Index load = add_bob(rig.model, end, mass);
    Rope rope = rig_rope(0, load, segments, rest, damping);
    rope.name = "sling";
    rope.axial_rigidity = rigidity;
    rope.from_point = tip;
    static_cast<void>(add_rope(rig.model, rope, tip, end));
    start_at_rest(rig);
    rig.start.v[0] = rate;
    return rig;
}

// Drawn from a seed: 1 to 12 segments, 0 or 1 to 400 N s, 3 kN to 2 MN, 0.1 to 1 m of rope laid within 57 degrees of
// the vertical up to 40 % short, a point or an off-centre free load of 0.03 to 10 kg, half of them moving; from a fixed
// rod, a driven one, one under a torque or a free body of 5 kg.
inline RopeRig random_rig(unsigned seed) {
    std::mt19937_64 generator(seed);
    const auto draw = [&generator](double low, double high) {
        return low + (high - low) * std::generate_canonical<double, 53>(generator);
    };
    RopeRig rig;
    const int segments = 1 + static_cast<int>(draw(0.0, 12.0));
    double damping = 0.0;
    if (draw(0.0, 1.0) >= 0.3) {
        damping = std::pow(10.0, draw(0.0, 2.6));
    }
    const double rest = draw(0.1, 1.0);
    const int top = static_cast<int>(draw(0.0, 4.0));
    const bool free = draw(0.0, 1.0) < 0.6;
    const double mass = std::pow(10.0, draw(-1.5, 1.0));
    double gap = 0.0;
    if (draw(0.0, 1.0) >= 0.3) {
        gap = draw(-1e-4, 0.4) * rest;
    }
    const double arm = draw(0.02, 0.5);
    const double amplitude = draw(0.1, 1.0);
    const double rate = draw(5.0, 60.0);
    const double torque = draw(0.1, 5.0);
    const double rigidity = std::pow(10.0, draw(3.5, 6.3));
    rig.name = "random " + std::to_string(seed) + ", " + std::to_string(segments) + " segments, " +
               std::to_string(damping) + " N s, top " + std::to_string(top);
    rig.driven = top == 1;
    rig.model.gravity = Eigen::Vector3d(0.0, -gravity, 0.0);
    if (top == 3) {
        static_cast<void>(add_bob(rig.model, Eigen::Vector3d::Zero(), 5.0));
        rig.model.bodies[0].joint.type = JointType::Free;
        rig.model.bodies[0].inertia = 0.02 * Eigen::Matrix3d::Identity();
    } else {
        rig.model.bodies.push_back(rod("rod", -1, Eigen::Vector3d::Zero(), arm, 0.5));
        if (top == 0) {
            rig.model.bodies[0].joint.type = JointType::Fixed;
        }
    }
    const double lay = draw(-1.0, 1.0);
    const Eigen::Vector3d tip(arm, 0.0, 0.0);
    const Eigen::Vector3d end = tip + (rest - gap) * Eigen::Vector3d(std::sin(lay), -std::cos(lay), 0.0);
    Eigen::Vector3d off = Eigen::Vector3d::Zero();
    if (free) {
        off = Eigen::Vector3d(draw(-0.05, 0.05), draw(-0.05, 0.05), draw(-0.05, 0.05));
    }
    const Eigen::Index load = add_bob(rig.model, end - off, mass);
    if (free) {
        rig.model.bodies.back().joint.type = JointType::Free;
        rig.model.bodies.back().inertia = mass * Eigen::Vector3d(draw(1e-3, 3e-3), 2e-3, 2e-3).asDiagonal();
    }
    Rope rope = rig_rope(0, load, segments, rest, damping);
    rope.axial_rigidity = rigidity;
    rope.from_point = tip;
    rope.to_point = off;
    if (draw(0.0, 1.0) < 0.3) {
        rope.attachment_damping = 0.02;
        rope.attachment_friction = 0.01;
    }
    static_cast<void>(add_rope(rig.model, rope, tip, end));
    start_at_rest(rig);
    if (draw(0.0, 1.0) < 0.5) {
        const MultibodyProvider provider(rig.model);
        Eigen::Index dofs = 3;
        if (free) {
            dofs = 6;
        }
        for (Eigen::Index i = 0; i < dofs; ++i) {
            rig.start.v[provider.velocity_offset(load) + i] = draw(-3.0, 3.0);
        }
    }
    if (top == 1) {
        rig.inputs = [amplitude, rate](double t, MultibodyProvider& provider, Eigen::VectorXd&) {
            provider.set_joint_drive(0, 0, amplitude * std::sin(rate * t), 2e3, 20.0);
        };
    }
    if (top == 2) {
        rig.inputs = [torque, rate](double t, MultibodyProvider&, Eigen::VectorXd& input) {
            input[0] = torque * std::sin(rate * t);
        };
    }
    return rig;
}

// One segment of rope 0 over one step, read from the states at its two ends and not from the engine's rope law. With
// d0 the vector between its ends at the start, n its direction, u the rate of d0 the step solved (a turning body's end
// at its arm at the start, as the step reads it) and l the rest length:
struct SegmentStep {
    double stretch = 0.0;     // e' = abs(d0) - l + h n . u, what the pull is made of
    double end = 0.0;         // the true length at the step's end less l
    double turning = 0.0;     // s: abs(d0 + h u) - l is e' + s
    double arc = 0.0;         // how far the two ends come to lie off their straight paths, together
    double pull = 0.0;        // along n, what the step applied: the sum below the segment of m (a - g), taken against n
    double start = 0.0;       // the law's spring at the start, (EA / l) (abs(d0) - l)
    double rate = 0.0;        // m/s, the rate of the length at the start
    double transverse = 0.0;  // h abs(u across n)
    double stiffness = 0.0;   // EA / l
    double damping = 0.0;     // damping / l
    double opening = 0.0;     // n . u, m/s
    double distance = 0.0;    // of the two ends from the origin at the start, together, m
    double speeds = 0.0;      // and of their solved rates, m/s

    // The round-off of the pull (ENG-047's row "Rope, a set that comes back", the balance's bound): what it is read
    // from is k times the ends' places and h times their speeds, and c times those speeds; the units stand for the
    // backward error of the step's solve, which grows with its unknowns, 45 at most in these rigs.
    [[nodiscard]] double round_off(double h) const {
        return spec_tolerance::eng_047_round_off_units * std::ldexp(1.0, -53) *
               (stiffness * (distance + h * speeds) + damping * speeds);
    }

    // The engine's dead band on this stretch, m (rope.hpp, A set that comes back, 1).
    [[nodiscard]] double band(double h) const {
        return Rope::stretch_round_off * std::ldexp(1.0, -52) * (distance + h * speeds);
    }
};

// Of rope r; its pull only where the model has no other rope.
inline std::vector<SegmentStep> segment_steps(const MultibodyProvider& provider, const State& before,
                                              const State& after, double h, std::size_t r = 0) {
    const MultibodyModel& model = provider.model();
    const Rope& rope = model.ropes[r];
    const std::vector<BodyOutput> start = provider.body_states(before.q, before.v);
    const std::vector<BodyOutput> end = provider.body_states(after.q, after.v);
    const std::vector<Eigen::Vector3d> v0 = com_velocities(provider, before);
    const std::vector<Eigen::Vector3d> v1 = com_velocities(provider, after);
    std::vector<Eigen::Index> bodies{rope.from_body};
    bodies.insert(bodies.end(), rope.nodes.begin(), rope.nodes.end());
    bodies.push_back(rope.to_body);
    std::vector<Eigen::Vector3d> from;
    std::vector<Eigen::Vector3d> to;
    std::vector<Eigen::Vector3d> rate;
    std::vector<Eigen::Vector3d> early;
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        if (bodies[i] < 0) {
            from.push_back(rope.from_point);
            to.push_back(rope.from_point);
            rate.emplace_back(Eigen::Vector3d::Zero());
            early.emplace_back(Eigen::Vector3d::Zero());
            continue;
        }
        const auto b = static_cast<std::size_t>(bodies[i]);
        Eigen::Vector3d local = Eigen::Vector3d::Zero();
        if (i == 0) {
            local = rope.from_point;
        } else if (i + 1 == bodies.size()) {
            local = rope.to_point;
        }
        from.emplace_back(start[b].position + start[b].orientation * local);
        to.emplace_back(end[b].position + end[b].orientation * local);
        const Eigen::Vector3d turned = start[b].spatial_velocity.head<3>();
        early.emplace_back(start[b].origin_velocity + turned.cross(start[b].orientation * local));
        Eigen::Vector3d moved = end[b].origin_velocity;
        // The origin of a body jointed to another moves with its solved rates at the start's arms.
        for (Eigen::Index k = bodies[i], p = model.bodies[b].parent; p >= 0;
             k = p, p = model.bodies[static_cast<std::size_t>(p)].parent) {
            const auto kid = static_cast<std::size_t>(k);
            const auto holder = static_cast<std::size_t>(p);
            const Eigen::Vector3d omega = end[holder].spatial_velocity.head<3>();
            moved += omega.cross((start[kid].position - start[holder].position) -
                                 (end[kid].position - end[holder].position));
        }
        const Eigen::Vector3d omega = end[b].spatial_velocity.head<3>();
        if (model.bodies[b].joint.type == JointType::Free) {
            // What a free body carries to its end frame is its center of mass's velocity (ENG-011).
            rate.emplace_back(v1[b] + omega.cross(start[b].orientation * (local - model.bodies[b].com)));
        } else {
            rate.emplace_back(moved + omega.cross(start[b].orientation * local));
        }
    }
    const double l = rope.rest_length / rope.segments;
    std::vector<SegmentStep> out(bodies.size() - 1);
    Eigen::Vector3d below = Eigen::Vector3d::Zero();
    for (std::size_t s = out.size(); s-- > 0;) {
        const auto body = static_cast<std::size_t>(bodies[s + 1]);
        below += model.bodies[body].mass * ((v1[body] - v0[body]) / h - model.gravity);
        const Eigen::Vector3d d0 = from[s + 1] - from[s];
        const Eigen::Vector3d n = d0.normalized();
        const Eigen::Vector3d u = rate[s + 1] - rate[s];
        SegmentStep& seg = out[s];
        seg.stretch = d0.norm() - l + h * n.dot(u);
        seg.end = (to[s + 1] - to[s]).norm() - l;
        seg.turning = (d0 + h * u).norm() - l - seg.stretch;
        seg.arc = (to[s + 1] - from[s + 1] - h * rate[s + 1]).norm() + (to[s] - from[s] - h * rate[s]).norm();
        seg.pull = -below.dot(n);
        seg.stiffness = rope.axial_rigidity / l;
        seg.damping = rope.damping / l;
        seg.start = seg.stiffness * (d0.norm() - l);
        seg.rate = n.dot(early[s + 1] - early[s]);
        seg.opening = n.dot(u);
        seg.distance = from[s].norm() + from[s + 1].norm();
        seg.speeds = rate[s].norm() + rate[s + 1].norm();
        seg.transverse = h * (u - n * n.dot(u)).norm();
    }
    return out;
}

// The energy of a rope's own motion and stretch (rope.hpp, Energy from nothing) read from a state: the least kinetic
// energy its nodes and the bodies it ends on can have with its points moving about each other as they do, over a motion
// common to all points (none where the top is held by the world) and over how the bodies turn, as one linear least
// squares problem and not by the mass a body shows at a point; and the segments' springs. The rope holds its load.
inline double own_energy(const MultibodyProvider& provider, const State& state, std::size_t r = 0) {
    const MultibodyModel& model = provider.model();
    const Rope& rope = model.ropes[r];
    const std::vector<BodyOutput> bodies = provider.body_states(state.q, state.v);
    const auto rows = static_cast<Eigen::Index>(3 * rope.nodes.size() + 12);
    Eigen::MatrixXd weighed = Eigen::MatrixXd::Zero(rows, 9);
    Eigen::VectorXd motion = Eigen::VectorXd::Zero(rows);
    std::vector<Eigen::Vector3d> places;
    Eigen::Index row = 0;
    Eigen::Index turning = 3;
    const auto add = [&](Eigen::Index index, const Eigen::Vector3d& local, bool end) {
        const auto b = static_cast<std::size_t>(index);
        const Body& body = model.bodies[b];
        const BodyOutput& out = bodies[b];
        const double root = std::sqrt(body.mass);
        places.push_back(body_point(out, local));
        weighed.block<3, 3>(row, 0) = root * Eigen::Matrix3d::Identity();
        motion.segment<3>(row) = root * point_velocity(out, local);
        if (end) {
            const Eigen::Matrix3d axes = out.orientation.toRotationMatrix();
            const Eigen::Vector3d arm = axes * (local - body.com);
            weighed.block<3, 3>(row, turning) = -root * spatial::skew(arm);
            const Eigen::Matrix3d inertia = axes * body.inertia * axes.transpose();
            weighed.block<3, 3>(row + 3, turning) = inertia.llt().matrixU().toDenseMatrix();
            row += 3;
            turning += 3;
        }
        row += 3;
    };
    if (rope.from_body < 0) {
        places.push_back(rope.from_point);
    } else {
        add(rope.from_body, rope.from_point, true);
    }
    for (const Eigen::Index node : rope.nodes) {
        add(node, Eigen::Vector3d::Zero(), false);
    }
    add(rope.to_body, rope.to_point, true);
    if (rope.from_body < 0 || model.bodies[static_cast<std::size_t>(rope.from_body)].joint.type == JointType::Fixed) {
        weighed.leftCols<3>().setZero();
    }
    const Eigen::VectorXd least = weighed.completeOrthogonalDecomposition().solve(motion);
    double energy = 0.5 * (motion - weighed * least).squaredNorm();
    const double l = rope.rest_length / rope.segments;
    for (std::size_t i = 0; i + 1 < places.size(); ++i) {
        const double stretch = std::max((places[i + 1] - places[i]).norm() - l, 0.0);
        energy += 0.5 * (rope.axial_rigidity / l) * stretch * stretch;
    }
    return energy;
}

}  // namespace mechsim::engine::test
