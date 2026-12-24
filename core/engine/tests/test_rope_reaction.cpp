#include <Eigen/Core>
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <vector>

#include "carried_helpers.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/multibody_model.hpp"
#include "mechsim/engine/multibody_provider.hpp"
#include "mechsim/engine/rope.hpp"
#include "rope_helpers.hpp"

using mechsim::engine::Body;
using mechsim::engine::IntegratorScheme;
using mechsim::engine::JointOutput;
using mechsim::engine::JointType;
using mechsim::engine::MultibodyModel;
using mechsim::engine::MultibodyProvider;
using mechsim::engine::Rope;
using mechsim::engine::SemiImplicitEuler;
using mechsim::engine::State;
using mechsim::engine::StepConfig;
using mechsim::engine::test::add_bob;
using mechsim::engine::test::gravity;

// What a step records of a rope's force (ENG-047, brief M8-E1). The oracles are the balance, not the engine's rope law.
//
// Balance. A step gives body i the mean acceleration a_i = (v_i(n+1) - v_i(n)) / h of its center of mass, so the forces
// it applied to the body sum to m_i a_i (Newton), whatever law made them. Two readings follow.
// (1) A joint carries along its own free directions exactly what is put on them there: a joint with no spring, drive or
// friction reads generalized_force = its input (zero without one). A rope node, a hanging load on a Free or Translation
// joint and the hinge of a hanger the rope pulls off its axis read zero; a rope force recorded at another instant than
// the one the step applied shows up there in full.
// (2) The root joint of a tree holds all that hangs from it by ropes: with no other force on the bodies but gravity its
// reaction is the sum over every body of m_i (a_i - g).
// Both are linear identities of the step's own equation, so what is left is round-off: a segment's pull is EA times a
// strain read off lengths of order one (2e5 N * 2^-53 = 2e-11 N), and the solve's h K v at most 1e-3 s * 1.6e6 N/m
// (EA / l at eight segments) * 10 m/s = 1.6e4 N, times 2^-53 = 2e-12 N per operation. The bound is the row's 1e-9 of
// the load's weight, 1e-8 N, some hundred times either.
//
// One segment on the vertical (load M, its rope share in it; stretch e, opening rate v, start e0, v0; k = EA / l,
// c = damping / l). Free, the step ends at e_S = e0 + h (v0 + h g). Where the segment is slack at the end (e < 0) the
// rope did nothing. Else, by backward Euler, M (v1 - v0) / h = M g - k (e0 + h v1) - c v1 with the damper only where
// the segment starts taut (rope.hpp, Taut set), so v1 = (M v0 + h (M g - k e0)) / (M + h c + h^2 k) and the force the
// step applied is k (e0 + h v1) + c v1 = M (g - (v1 - v0) / h). Without a damper that is k times the end stretch, never
// a push: the tick a falling load is caught reads k e1 = k M e_S / (M + h^2 k), between 0 and k e_S. With one it can
// push in the one step that starts taut and ends closing at or just past the rest length: e1 >= 0 gives -v1 <= e0 / h,
// so by at most c e0 / h.

namespace {

constexpr double axial = 2e5;
constexpr double rope_density = 0.02;
constexpr double step_length = 1e-3;
constexpr double bound = 1e-9;

struct Rig {
    MultibodyModel model;
    Eigen::Index hanger = -1;
    Eigen::Index load = -1;
};

Rope make_rope(Eigen::Index from, Eigen::Index to, int segments, double rest, double damping) {
    Rope rope;
    rope.from_body = from;
    rope.to_body = to;
    rope.segments = segments;
    rope.axial_rigidity = axial;
    rope.damping = damping;
    rope.mass_per_length = rope_density;
    rope.rest_length = rest;
    return rope;
}

Body hanger_body(JointType type, Eigen::Index parent) {
    Body hanger;
    hanger.name = "hanger";
    hanger.parent = parent;
    hanger.joint.type = type;
    hanger.joint.axis = Eigen::Vector3d::UnitY();
    hanger.mass = 0.3;
    hanger.inertia = 2e-3 * Eigen::Matrix3d::Identity();
    return hanger;
}

// A hanger fixed to the world and a 1 kg load straight below it, gap short of the rest length of 1 m.
Rig vertical_rig(double gap, double damping) {
    Rig out;
    out.model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
    out.model.bodies.push_back(hanger_body(JointType::Fixed, -1));
    out.hanger = 0;
    const Eigen::Vector3d at(0.0, 0.0, -(1.0 - gap));
    out.load = add_bob(out.model, at, 1.0);
    static_cast<void>(
        add_rope(out.model, make_rope(out.hanger, out.load, 1, 1.0, damping), Eigen::Vector3d::Zero(), at));
    return out;
}

double mass_of(const MultibodyModel& model, Eigen::Index body) {
    return model.bodies[static_cast<std::size_t>(body)].mass;
}

const JointOutput& joint_of(const MultibodyProvider& provider, Eigen::Index body) {
    return provider.outputs().joints[static_cast<std::size_t>(body)];
}

// World velocity of every body's center of mass.
std::vector<Eigen::Vector3d> com_velocities(const MultibodyProvider& provider, const State& state) {
    std::vector<Eigen::Vector3d> out;
    const std::vector<mechsim::engine::BodyOutput> bodies = provider.body_states(state.q, state.v);
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        const Eigen::Vector3d omega = bodies[i].spatial_velocity.head<3>();
        const Eigen::Vector3d arm = bodies[i].orientation * provider.model().bodies[i].com;
        out.emplace_back(bodies[i].origin_velocity + omega.cross(arm));
    }
    return out;
}

// The sum over every body of m (a - g), from the recorded motion of one step.
Eigen::Vector3d total_load(const MultibodyModel& model, const std::vector<Eigen::Vector3d>& before,
                           const std::vector<Eigen::Vector3d>& after, double h) {
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < model.bodies.size(); ++i) {
        sum += model.bodies[i].mass * ((after[i] - before[i]) / h - model.gravity);
    }
    return sum;
}

struct OneSegmentStep {
    double pull = 0.0;
    double rate = 0.0;
    bool taut = false;
};

// The closed form above.
OneSegmentStep one_segment_step(double stretch, double rate, double mass, double k, double c, double h) {
    OneSegmentStep out;
    out.rate = rate + h * gravity;
    if (stretch + h * out.rate < 0.0) {
        return out;
    }
    double damper = 0.0;
    if (stretch > 0.0 && k * stretch + c * rate > 0.0) {
        damper = c;
    }
    out.rate = (mass * rate + h * (mass * gravity - k * stretch)) / (mass + h * damper + h * h * k);
    out.pull = k * (stretch + h * out.rate) + damper * out.rate;
    out.taut = true;
    return out;
}

}  // namespace

TEST_CASE("rope reaction: a falling load weighs nothing until its slack rope catches it", "[ENG-047]") {
    const double gap = 0.0123;
    const Rig rig = vertical_rig(gap, 0.0);
    MultibodyProvider provider(rig.model);
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
    SemiImplicitEuler integrator(StepConfig{step_length});
    const double mass = mass_of(rig.model, rig.load);
    const double weight = mass * gravity;
    const double own = mass_of(rig.model, rig.hanger) * gravity;
    const Eigen::Index z = provider.velocity_offset(rig.load) + 2;
    double slack_worst = 0.0;
    int slack_steps = 0;
    double caught = -1.0;
    double expected = -1.0;
    double free_end = 0.0;
    while (caught < 0.0) {
        REQUIRE(slack_steps < 100);
        const double stretch = -gap - state.q[provider.position_offset(rig.load) + 2];
        const double rate = -state.v[z];
        const OneSegmentStep oracle = one_segment_step(stretch, rate, mass, axial, 0.0, step_length);
        static_cast<void>(provider.step(integrator, state));
        const double reading = joint_of(provider, rig.hanger).reaction_wrench[5] - own;
        if (!oracle.taut) {
            slack_worst = std::max(slack_worst, std::abs(reading));
            ++slack_steps;
            continue;
        }
        REQUIRE(stretch < 0.0);
        caught = reading;
        expected = oracle.pull;
        free_end = stretch + step_length * (rate + step_length * gravity);
    }
    std::printf(
        "[ENG-047] falling load: slack %d steps, worst reading %.3e N; the tick it is caught %.12g N, k M e_S / "
        "(M + h^2 k) = %.12g N\n",
        slack_steps, slack_worst, caught, expected);
    // sqrt(2 d / g) = 50.08 ms of free fall.
    CHECK(slack_steps >= 48);
    CHECK(slack_worst <= bound * weight);
    CHECK(std::abs(expected - axial * mass * free_end / (mass + step_length * step_length * axial)) <= bound * weight);
    CHECK(expected >= 0.0);
    CHECK(expected <= axial * free_end);
    CHECK(std::abs(caught - expected) <= bound * weight);
}

TEST_CASE("rope reaction: a caught load reads M (a - g) in every step", "[ENG-047]") {
    for (const double damping : {0.0, 30.0, 400.0}) {
        for (const double gap : {0.0, 0.0123, 0.0471}) {
            const Rig rig = vertical_rig(gap, damping);
            MultibodyProvider provider(rig.model);
            State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
            SemiImplicitEuler integrator(StepConfig{step_length});
            const double mass = mass_of(rig.model, rig.load);
            const double weight = mass * gravity;
            const double own = mass_of(rig.model, rig.hanger) * gravity;
            const Eigen::Index z = provider.velocity_offset(rig.load) + 2;
            double worst_balance = 0.0;
            double worst_closed_form = 0.0;
            double worst_free_joint = 0.0;
            double peak = 0.0;
            double push = 0.0;
            double push_bound = 0.0;
            bool pushed_past_bound = false;
            for (int n = 0; n < 1500; ++n) {
                const double stretch = -gap - state.q[provider.position_offset(rig.load) + 2];
                const double rate = -state.v[z];
                const OneSegmentStep oracle = one_segment_step(stretch, rate, mass, axial, damping, step_length);
                static_cast<void>(provider.step(integrator, state));
                const double acceleration = (-state.v[z] - rate) / step_length;
                const double reading = joint_of(provider, rig.hanger).reaction_wrench[5] - own;
                worst_balance = std::max(worst_balance, std::abs(reading - mass * (gravity - acceleration)));
                worst_closed_form = std::max(worst_closed_form, std::abs(reading - oracle.pull));
                worst_free_joint =
                    std::max(worst_free_joint, joint_of(provider, rig.load).generalized_force.cwiseAbs().maxCoeff());
                peak = std::max(peak, reading);
                if (oracle.pull < push) {
                    push = oracle.pull;
                    push_bound = damping * stretch / step_length;
                }
                if (reading < -damping * std::max(stretch, 0.0) / step_length - bound * weight) {
                    pushed_past_bound = true;
                }
            }
            std::printf(
                "[ENG-047] caught load, damping %g N s, drop %g m: peak %.6g N, against M (a - g) %.3e N, against "
                "the closed form %.3e N, the load's joint %.3e N; largest push %.6g N (bound %.6g N)\n",
                damping, gap, peak, worst_balance, worst_closed_form, worst_free_joint, push, push_bound);
            CHECK(worst_balance <= bound * weight);
            CHECK(worst_closed_form <= bound * std::max(weight, peak));
            CHECK(worst_free_joint <= bound * weight);
            CHECK_FALSE(pushed_past_bound);
            if (damping == 0.0) {
                CHECK(push == 0.0);
            }
        }
    }
}

namespace {

struct ChainCase {
    int segments = 1;
    JointType hanger = JointType::Fixed;
    double attachment_damping = 0.0;
    double attachment_friction = 0.0;
    double gap = 0.0;
};

// A carriage on a prismatic joint along x, pushed; the hanger on it, the rope 4 cm off the hanger's hinge; a 1 kg load
// on a Free joint, spinning, the rope 3 cm off its center of mass. The rope is laid at 0.5 rad off the vertical.
Rig chain_rig(const ChainCase& c) {
    Rig out;
    out.model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
    Body carriage;
    carriage.name = "carriage";
    carriage.joint.type = JointType::Prismatic;
    carriage.joint.axis = Eigen::Vector3d::UnitX();
    carriage.mass = 2.0;
    out.model.bodies.push_back(carriage);
    Body hanger = hanger_body(c.hanger, 0);
    const Eigen::Vector3d eye(0.04, 0.0, 0.0);
    // Its own center of mass opposite the rope's share at the eye, so the two together have theirs on the hinge.
    const double share = 0.5 * rope_density / c.segments;
    hanger.com = -(share / hanger.mass) * eye;
    out.model.bodies.push_back(hanger);
    out.hanger = 1;
    const Eigen::Vector3d end = eye + (1.0 - c.gap) * Eigen::Vector3d(std::sin(0.5), 0.0, -std::cos(0.5));
    const Eigen::Vector3d hook(0.01, 0.02, 0.02);
    Body load;
    load.name = "load";
    load.joint.type = JointType::Free;
    load.joint.position = end - hook;
    load.mass = 1.0;
    load.com = Eigen::Vector3d(0.0, 0.0, -0.01);
    load.inertia = Eigen::Vector3d(2e-3, 3e-3, 4e-3).asDiagonal();
    out.model.bodies.push_back(load);
    out.load = 2;
    Rope rope = make_rope(out.hanger, out.load, c.segments, 1.0, 20.0);
    rope.from_point = eye;
    rope.to_point = hook;
    rope.attachment_damping = c.attachment_damping;
    rope.attachment_friction = c.attachment_friction;
    static_cast<void>(add_rope(out.model, rope, eye, end));
    return out;
}

}  // namespace

// The carriage's joint reads its input force and nothing more, every undriven joint (hinge, nodes, load) reads zero on
// each of its freedoms, moments included, and the carriage's reaction is the sum of m (a - g) of all that it holds. The
// hinge's zero takes the top attachment's torque with the rope's pull at its 4 cm arm; the load spins, so its velocity
// turns with its frame at the end of the step while the step's forces were formed in the start's (ENG-011).
TEST_CASE("rope reaction: a chain's nodes and both end bodies balance in every step", "[ENG-047]") {
    const std::vector<ChainCase> cases = {
        {1, JointType::Fixed, 0.0, 0.0, 0.0},     {1, JointType::Revolute, 0.03, 0.02, 0.0},
        {2, JointType::Revolute, 0.0, 0.0, 0.02}, {8, JointType::Fixed, 0.0, 0.0, 0.0},
        {8, JointType::Revolute, 0.03, 0.0, 0.0}, {8, JointType::Revolute, 0.03, 0.02, 0.02}};
    for (const ChainCase& c : cases) {
        const Rig rig = chain_rig(c);
        MultibodyProvider provider(rig.model);
        State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
        state.v.segment<3>(provider.velocity_offset(rig.load)) = Eigen::Vector3d(3.0, -2.0, 5.0);
        SemiImplicitEuler integrator(StepConfig{step_length});
        const double weight = gravity * mass_of(rig.model, rig.load);
        double worst_free = 0.0;
        double worst_root = 0.0;
        double peak = 0.0;
        int slack_starts = 0;
        int taut_steps = 0;
        std::vector<Eigen::Vector3d> before = com_velocities(provider, state);
        for (int n = 0; n < 600; ++n) {
            const double push = 4.0 * std::sin(0.02 * n);
            Eigen::VectorXd input = Eigen::VectorXd::Zero(provider.velocity_size());
            input[provider.velocity_offset(0)] = push;
            provider.set_generalized_forces(input);
            static_cast<void>(provider.step(integrator, state));
            const std::vector<Eigen::Vector3d> after = com_velocities(provider, state);
            for (std::size_t i = 0; i < rig.model.bodies.size(); ++i) {
                Eigen::VectorXd force = provider.outputs().joints[i].generalized_force;
                if (i == 0) {
                    force[0] -= push;
                }
                if (force.size() > 0) {
                    worst_free = std::max(worst_free, force.cwiseAbs().maxCoeff());
                }
            }
            const Eigen::Vector3d held = joint_of(provider, 0).reaction_wrench.tail<3>();
            worst_root = std::max(worst_root, (held - total_load(rig.model, before, after, step_length)).norm());
            before = after;
            peak = std::max(peak, provider.outputs().ropes[0].max_tension);
            if (provider.outputs().ropes[0].max_tension > 0.0) {
                ++taut_steps;
            }
            if (provider.outputs().rope_passes > 1) {
                ++slack_starts;
            }
        }
        std::printf(
            "[ENG-047] chain, %d segments, gap %g m, attachment %g N m s and %g N m: peak tension %.4g N, %d steps "
            "taut, %d with a segment changing; worst joint %.3e N or N m, root %.3e N\n",
            c.segments, c.gap, c.attachment_damping, c.attachment_friction, peak, taut_steps, slack_starts, worst_free,
            worst_root);
        CHECK(taut_steps > 100);
        if (c.gap > 0.0) {
            CHECK(slack_starts > 0);
        }
        CHECK(worst_free <= bound * weight);
        CHECK(worst_root <= bound * weight);
    }
}

// At rest every instant of a step carries the same force, so the reading is the weight, as it was: the chain laid at
// its static stretch, segment s from the top carrying g (M + mu l / 2 + (N - 1 - s) mu l).
TEST_CASE("rope reaction: a load at rest on its rope reads its weight", "[ENG-047]") {
    for (const int segments : {1, 8}) {
        const double l = 1.0 / segments;
        const double node = rope_density * l;
        MultibodyModel model;
        model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
        model.bodies.push_back(hanger_body(JointType::Fixed, -1));
        const Eigen::Index load = add_bob(model, Eigen::Vector3d(0.0, 0.0, -1.0), 1.0);
        static_cast<void>(add_rope(model, make_rope(0, load, segments, 1.0, 20.0), Eigen::Vector3d::Zero(),
                                   Eigen::Vector3d(0.0, 0.0, -1.0)));
        MultibodyProvider provider(model);
        State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
        double sag = 0.0;
        for (int s = 0; s < segments; ++s) {
            sag += gravity * (1.0 + 0.5 * node + (segments - 1 - s) * node) / (axial / l);
            Eigen::Index body = load;
            if (s < segments - 1) {
                body = model.ropes[0].nodes[static_cast<std::size_t>(s)];
            }
            state.q[provider.position_offset(body) + 2] = -sag;
        }
        SemiImplicitEuler integrator(StepConfig{step_length});
        double weight = 0.0;
        for (const Body& body : model.bodies) {
            weight += gravity * body.mass;
        }
        double worst = 0.0;
        for (int n = 0; n < 200; ++n) {
            static_cast<void>(provider.step(integrator, state));
            worst = std::max(worst, std::abs(joint_of(provider, 0).reaction_wrench[5] - weight));
        }
        std::printf("[ENG-047] at rest, %d segments: worst %.3e N of %.6g N\n", segments, worst, weight);
        CHECK(worst <= bound * weight);
    }
}

// The load a carried carriage hands its member is minus the reaction the step before recorded (ENG-052), so a rope hung
// from the carriage pulls on the member by its own force in that step: the carriage's weight alone while the rope is
// slack, and never a push when it catches (no damper; closed form above). Along the member's y, up.
TEST_CASE("rope reaction: a member carries the rope force the step before applied", "[ENG-047][ENG-052]") {
    const double gap = 0.0123;
    mechsim::engine::test::CarriedRig rig =
        mechsim::engine::test::carried_rig(mechsim::engine::BeamEnds::SimplySupported, 8, 2.0, 0.0, true);
    const double mid = 0.5 * rig.spec.length;
    const Eigen::Vector3d eye(mid, 0.0, 0.0);
    const Eigen::Vector3d end(mid, -(1.0 - gap), 0.0);
    const Eigen::Index load = add_bob(rig.model, end, 1.0);
    static_cast<void>(add_rope(rig.model, make_rope(rig.carriage, load, 1, 1.0, 0.0), eye, end));
    MultibodyProvider provider(rig.model);
    State state = mechsim::engine::test::start_state(provider, rig.carriage, mid);
    SemiImplicitEuler integrator(StepConfig{step_length});
    const double own = mass_of(rig.model, rig.carriage) * gravity;
    const double mass = mass_of(rig.model, load);
    const Eigen::Index y = provider.velocity_offset(load) + 1;
    double expected = -own;
    double worst = 0.0;
    double highest = -own;
    double lowest = 0.0;
    for (int n = 0; n < 300; ++n) {
        const double rate = state.v[y];
        static_cast<void>(provider.step(integrator, state));
        const double force = provider.outputs().carried[0].force;
        worst = std::max(worst, std::abs(force - expected));
        highest = std::max(highest, force);
        lowest = std::min(lowest, force);
        expected = -own - mass * (gravity + (state.v[y] - rate) / step_length);
    }
    std::printf(
        "[ENG-047][ENG-052] carried carriage: force on the member %.6g to %.6g N (its own weight %.6g N), worst "
        "against the balance %.3e N\n",
        lowest, highest, own, worst);
    CHECK(worst <= bound * own);
    CHECK(highest <= -own * (1.0 - bound));
    CHECK(lowest < -own - 10.0 * mass * gravity);
}

// The second-order tier (ENG-055) solves another step equation, so its reactions keep the rope's force at the step's
// start: the hanger of a load bouncing on a taut rope reads the tension the step before ended with.
TEST_CASE("rope reaction: the second-order tier keeps the rope's start-of-step force", "[ENG-047][ENG-055]") {
    const Rig rig = vertical_rig(0.0, 20.0);
    const double mass = mass_of(rig.model, rig.load);
    const double weight = mass * gravity;
    const double stretch = weight / axial;
    MultibodyProvider provider(rig.model);
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
    state.q[provider.position_offset(rig.load) + 2] = -1.5 * stretch;
    StepConfig config;
    config.h = 1e-4;
    config.scheme = IntegratorScheme::GeneralizedAlpha;
    config.rho_inf = 0.5;
    const auto integrator = mechsim::engine::make_integrator(config, provider);
    const double own = mass_of(rig.model, rig.hanger) * gravity;
    double tension = 1.5 * weight;
    double worst = 0.0;
    double change = 0.0;
    for (int n = 0; n < 200; ++n) {
        static_cast<void>(provider.step(*integrator, state));
        const double reading = joint_of(provider, rig.hanger).reaction_wrench[5] - own;
        worst = std::max(worst, std::abs(reading - tension));
        change = std::max(change, std::abs(provider.outputs().ropes[0].load_end_tension - tension));
        tension = provider.outputs().ropes[0].load_end_tension;
    }
    std::printf(
        "[ENG-047][ENG-055] tier: worst against the start's tension %.3e N; the tension changes by up to %.4g N a "
        "step\n",
        worst, change);
    CHECK(worst <= bound * weight);
    CHECK(change > 0.01 * weight);
}
