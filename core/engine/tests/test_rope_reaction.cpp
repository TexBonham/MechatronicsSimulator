#include <Eigen/Core>
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <functional>
#include <numbers>
#include <vector>

#include "carried_helpers.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/multibody_model.hpp"
#include "mechsim/engine/multibody_provider.hpp"
#include "mechsim/engine/rope.hpp"
#include "mechsim/engine/transmission.hpp"
#include "reaction_helpers.hpp"
#include "rope_helpers.hpp"
#include "spec_tolerances.hpp"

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
using mechsim::engine::test::Balance;
using mechsim::engine::test::Inputs;
using mechsim::engine::test::Watch;
using mechsim::engine::test::add_bob;
using mechsim::engine::test::com_velocities;
using mechsim::engine::test::gravity;
using mechsim::engine::test::joint_of;
using mechsim::engine::test::mass_of;
using mechsim::engine::test::slide;
using mechsim::engine::test::start_of;
using mechsim::engine::test::total_load;
using mechsim::engine::test::watch_balance;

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
// so by at most c e0 / h. A load that also moves across the rope can push further, below.

namespace {

constexpr double axial = 2e5;
constexpr double rope_density = 0.02;
constexpr double step_length = 1e-3;
constexpr double bound = mechsim::engine::test::spec_tolerance::eng_047_force;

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

// Across the rope (rope.hpp, Force in the step). The step reads the taut set from the true end length and the pull from
// the stretch along the start direction. For a load on the vertical moving across it at u_t the two part by
// s = l - sqrt(l^2 - (h u_t)^2): it is held down to the stretch e1 = -s, where the rope pushes by (k + c / h) s more
// than along its own line. The load is sent so that the step ends at e1 = -s / 2, inside the taut set and short of the
// rest length on the vertical: solved backwards from the closed form, with F = k e1 + c (e1 - e0) / h the start rate is
// v1 - h (g - F / M), v1 = (e1 - e0) / h, and the rate across falls by the tension's own turning term to
// u_t / (1 + h^2 T0 / (l M)), T0 = k e0 + c v0.
TEST_CASE("rope reaction: a load moving across its rope pushes by the turning's share more", "[ENG-047]") {
    struct Start {
        double stretch;
        double damping;
    };
    for (const Start& start : {Start{0.0, 0.0}, Start{1e-5, 20.0}, Start{-1e-5, 20.0}}) {
        const Rig rig = vertical_rig(0.0, start.damping);
        MultibodyProvider provider(rig.model);
        State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
        SemiImplicitEuler integrator(StepConfig{step_length});
        const double h = step_length;
        const double mass = mass_of(rig.model, rig.load);
        const double weight = mass * gravity;
        const double own = mass_of(rig.model, rig.hanger) * gravity;
        const double across = 1.0;
        const double share = 1.0 - std::sqrt(1.0 - h * across * h * across);
        const double end = -0.5 * share;
        const bool taut = start.stretch >= 0.0;
        double damping = 0.0;
        if (taut) {
            damping = start.damping;
        }
        const double expected = axial * end + damping * (end - start.stretch) / h;
        const double rate = (end - start.stretch) / h - h * (gravity - expected / mass);
        double tension = 0.0;
        if (taut) {
            tension = axial * start.stretch + damping * rate;
        }
        const Eigen::Index q = provider.position_offset(rig.load);
        const Eigen::Index v = provider.velocity_offset(rig.load);
        state.q[q + 2] = -start.stretch;
        state.v[v + 2] = -rate;
        state.v[v] = across * (1.0 + h * h * tension / ((1.0 + start.stretch) * mass));
        static_cast<void>(provider.step(integrator, state));
        const double reading = joint_of(provider, rig.hanger).reaction_wrench[5] - own;
        const double straight = damping * start.stretch / h;
        const double limit = straight + (axial + damping / h) * share;
        std::printf(
            "[ENG-047] across the rope, damping %g N s, start stretch %g m: reads %.9g N, closed form %.9g N; along "
            "the "
            "rope at most %.6g N of push, with the turning %.6g N\n",
            start.damping, start.stretch, reading, expected, straight, limit);
        CHECK(std::abs(state.v[v] - across) <= bound);
        if (taut) {
            CHECK(provider.outputs().rope_passes == 1);
        }
        CHECK(std::abs(reading - expected) <= bound * weight);
        CHECK(reading < -straight);
        CHECK(reading >= -limit);
    }
}

namespace {

void check_balance(const char* what, const Balance& balance, double weight) {
    std::printf(
        "[ENG-047] %s: peak tension %.4g N, %d steps solved again; worst joint %.3e N or N m, roots %.3e N, bound "
        "%.3e\n",
        what, balance.peak, balance.solved_again, balance.joint, balance.root, bound * weight);
    CHECK(balance.peak > weight);
    CHECK(balance.joint <= bound * weight);
    CHECK(balance.root <= bound * weight);
}

// A 1 kg load on a rope of 1 m below point on body, gap short of the rest length, 0.2 m to the side.
Eigen::Index hang_load(MultibodyModel& model, Eigen::Index body, const Eigen::Vector3d& world, int segments,
                       double gap) {
    const double length = 1.0 - gap;
    const Eigen::Vector3d end = world + Eigen::Vector3d(0.2, 0.0, -std::sqrt(length * length - 0.04));
    const Eigen::Index load = add_bob(model, end, 1.0);
    static_cast<void>(add_rope(model, make_rope(body, load, segments, 1.0, 20.0), world, end));
    return load;
}

}  // namespace

// A Free root that starts a step at rest is not carried to the step's end frame (ENG-011), so its center of mass, which
// the step solved to v_1 in the start's frame R_0, moves on at R_1 v_1, R_1 = R_0 exp(h omega_1^). The reaction is the
// step's own, sum of m (a - g) with v_1 in R_0, and the motion's is off it by m (R_1 - R_0) v_1 / h, of size
// m |omega_1 x v_1|, in that step alone. The rope pulls 3 cm off the load's center of mass, so the load gains both.
TEST_CASE("rope reaction: a free load that leaves rest is off its motion by its frame's turn in that step",
          "[ENG-047][ENG-011]") {
    for (const double friction : {0.0, 0.02}) {
        for (const double h : {step_length, 0.1 * step_length}) {
            const Rig rig = chain_rig({1, JointType::Fixed, 0.0, friction, -1e-4});
            MultibodyProvider provider(rig.model);
            State state = start_of(provider);
            SemiImplicitEuler integrator(StepConfig{h});
            const double weight = gravity * mass_of(rig.model, rig.load);
            const auto load = static_cast<std::size_t>(rig.load);
            const Eigen::Matrix3d start = provider.body_states(state.q, state.v)[load].orientation.toRotationMatrix();
            const std::vector<Eigen::Vector3d> before = com_velocities(provider, state);
            static_cast<void>(provider.step(integrator, state));
            const std::vector<Eigen::Vector3d> after = com_velocities(provider, state);
            const Eigen::Matrix3d turned = provider.outputs().bodies[load].orientation.toRotationMatrix();
            const Eigen::Vector3d omega = provider.outputs().bodies[load].spatial_velocity.head<3>();
            const Eigen::Vector3d solved = turned.transpose() * after[load];
            const double mass = mass_of(rig.model, rig.load);
            const Eigen::Vector3d turn = mass * ((turned - start) * solved) / h;
            const Eigen::Vector3d off =
                total_load(rig.model, before, after, h) - joint_of(provider, 0).reaction_wrench.tail<3>();
            const double size = mass * omega.cross(after[load]).norm();
            const double own = joint_of(provider, rig.load).generalized_force.cwiseAbs().maxCoeff();
            const Balance later = watch_balance(provider, state, h, 200, Watch{{}, {0}}, {});
            std::printf(
                "[ENG-047][ENG-011] from rest, attachment friction %g N m, h %g s: the motion off the reaction by %.6e "
                "N, m |omega x v| %.6e N, against the turn %.3e N; the load's joint %.3e N; later steps %.3e N\n",
                friction, h, off.norm(), size, (off - turn).norm(), own, later.root);
            CHECK(off.norm() > bound * weight);
            CHECK((off - turn).norm() <= bound * weight);
            CHECK(off.norm() <= size + bound * weight);
            CHECK(own <= bound * weight);
            CHECK(later.root <= bound * weight);
            CHECK(later.joint <= bound * weight);
        }
    }
}

// A winch: the rest length set before every step, 4 cm to either side at 3 Hz, applies to the step's K, D, set and pull
// alike. A tenth of the step: the same balance, its round-off ten times larger in m dv / h and still under the bound.
TEST_CASE("rope reaction: the balance holds with the rest length changed every step", "[ENG-047]") {
    for (const int segments : {1, 8}) {
        const Rig rig = chain_rig({segments, JointType::Revolute, 0.03, 0.02, 0.01});
        MultibodyProvider provider(rig.model);
        State state = start_of(provider);
        state.v.segment<3>(provider.velocity_offset(rig.load)) = Eigen::Vector3d(3.0, -2.0, 5.0);
        const Inputs winch = [](int n, MultibodyProvider& p, Eigen::VectorXd& input) {
            p.set_rope_rest_length(0, 1.0 + 0.04 * std::sin(18.0 * step_length * n));
            input[0] = 4.0 * std::sin(0.02 * n);
        };
        const Balance balance = watch_balance(provider, state, step_length, 800, Watch{{}, {0}}, winch);
        std::printf("  %d segments\n", segments);
        check_balance("winch", balance, gravity * mass_of(rig.model, rig.load));
        CHECK(balance.solved_again > 0);
    }
}

TEST_CASE("rope reaction: the balance holds at a step of 0.1 ms", "[ENG-047]") {
    for (const int segments : {1, 8}) {
        const Rig rig = chain_rig({segments, JointType::Revolute, 0.03, 0.02, 0.01});
        MultibodyProvider provider(rig.model);
        State state = start_of(provider);
        state.v.segment<3>(provider.velocity_offset(rig.load)) = Eigen::Vector3d(3.0, -2.0, 5.0);
        const Inputs push = [](int n, MultibodyProvider&, Eigen::VectorXd& input) {
            input[0] = 4.0 * std::sin(0.002 * n);
        };
        const Balance balance = watch_balance(provider, state, 0.1 * step_length, 3000, Watch{{}, {0}}, push);
        std::printf("  %d segments\n", segments);
        check_balance("0.1 ms", balance, gravity * mass_of(rig.model, rig.load));
        CHECK(balance.solved_again > 0);
    }
}

// The step a rope snaps in is recorded with the segment that let go still pulling, as the step was solved; from the
// next on the load falls free and what is left of the chain hangs from the carriage.
TEST_CASE("rope reaction: the balance holds through the step a rope snaps in", "[ENG-047][ENG-034]") {
    for (const int segments : {1, 8}) {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
        model.bodies.push_back(slide("carriage", -1, Eigen::Vector3d::UnitX(), 2.0));
        const Eigen::Index load = hang_load(model, 0, Eigen::Vector3d::Zero(), segments, 0.05);
        model.ropes[0].breaking_tension = 150.0;
        MultibodyProvider provider(model);
        State state = start_of(provider);
        const double weight = gravity * mass_of(model, load);
        Balance whole;
        int steps = 0;
        while (whole.snaps == 0 && steps < 400) {
            const Balance step = watch_balance(provider, state, step_length, 1, Watch{{}, {0}}, {});
            whole.joint = std::max(whole.joint, step.joint);
            whole.root = std::max(whole.root, step.root);
            whole.peak = std::max(whole.peak, step.peak);
            whole.solved_again += step.solved_again;
            whole.snaps += step.snaps;
            ++steps;
        }
        std::printf("  %d segments, snapped in step %d\n", segments, steps);
        check_balance("up to and in the step it snaps", whole, weight);
        CHECK(whole.snaps == 1);
        const Balance after = watch_balance(provider, state, step_length, 100, Watch{{}, {0}}, {});
        std::printf("  after it: worst joint %.3e N, root %.3e N\n", after.joint, after.root);
        CHECK_FALSE(provider.rope_attached(0));
        CHECK(after.joint <= bound * weight);
        CHECK(after.root <= bound * weight);
    }
}

// A loop's force acts on both of its bodies and leaves the balance of the two trees together as it is. The loop's
// motion is straight, so (2) holds to round-off: a carriage along x, a slide on it along z with the rope, held by a
// third body on a spring along (1, 0, 2) through a point constraint.
TEST_CASE("rope reaction: the balance holds beside a closed loop", "[ENG-047][ENG-012]") {
    for (const int segments : {1, 8}) {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
        model.bodies.push_back(slide("carriage", -1, Eigen::Vector3d::UnitX(), 2.0));
        model.bodies.push_back(slide("lift", 0, Eigen::Vector3d::UnitZ(), 0.5));
        Body wedge = slide("wedge", -1, Eigen::Vector3d(1.0, 0.0, 2.0).normalized(), 1.0);
        wedge.joint.stiffness = Eigen::VectorXd::Constant(1, 2000.0);
        wedge.joint.damping = Eigen::VectorXd::Constant(1, 5.0);
        model.bodies.push_back(wedge);
        mechsim::engine::LoopConstraint closure;
        closure.body_a = 1;
        closure.body_b = 2;
        model.constraints.push_back(closure);
        const Eigen::Index load = hang_load(model, 1, Eigen::Vector3d::Zero(), segments, 0.02);
        MultibodyProvider provider(model);
        State state = start_of(provider);
        double closing = 0.0;
        const Inputs push = [&closing](int n, MultibodyProvider& p, Eigen::VectorXd& input) {
            input[0] = 4.0 * std::sin(0.02 * n);
            if (n > 0) {
                closing = std::max(closing, p.outputs().constraints[0].force.norm());
            }
        };
        const Balance balance = watch_balance(provider, state, step_length, 800, Watch{{2}, {0, 2}}, push);
        std::printf("  %d segments, the loop's force up to %.4g N\n", segments, closing);
        check_balance("closed loop", balance, gravity * mass_of(model, load));
        CHECK(closing > 1.0);
        CHECK(balance.solved_again > 0);
    }
}

// A carriage on a self-locking lead screw, held, then lifted by a torque on the shaft, then let go: the lock's row, the
// screw's efficiency solved again and the rope's set in the same steps. The carriage's reaction has the thrust in it.
TEST_CASE("rope reaction: the balance holds beside a self-locking lead screw", "[ENG-047][ENG-044]") {
    for (const int segments : {1, 8}) {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
        Body shaft;
        shaft.name = "shaft";
        shaft.joint.axis = Eigen::Vector3d::UnitZ();
        shaft.inertia = 1e-5 * Eigen::Matrix3d::Identity();
        model.bodies.push_back(shaft);
        model.bodies.push_back(slide("nut", -1, Eigen::Vector3d::UnitZ(), 0.5));
        mechsim::engine::Transmission screw;
        screw.type = mechsim::engine::TransmissionType::LeadScrew;
        screw.ratio = 4e-3;
        screw.self_locking = true;
        screw.efficiency = 0.4;
        screw.back_efficiency = 0.3;
        screw.stiffness = 1e5;
        screw.damping = 50.0;
        model.transmissions.push_back(screw);
        const Eigen::Index load = hang_load(model, 1, Eigen::Vector3d::Zero(), segments, 0.02);
        MultibodyProvider provider(model);
        State state = start_of(provider);
        int locked = 0;
        int lifting = 0;
        const Inputs drive = [&](int n, MultibodyProvider& p, Eigen::VectorXd& input) {
            if (n >= 400 && n < 600) {
                input[0] = 0.05;
            }
            if (n > 0 && p.outputs().transmissions[0].lock_torque != 0.0) {
                ++locked;
            }
            if (n > 0 && p.outputs().bodies[0].spatial_velocity[2] > 1.0) {
                ++lifting;
            }
        };
        const Balance balance = watch_balance(provider, state, step_length, 800, Watch{{0, 1}, {0, 1}}, drive);
        std::printf("  %d segments, %d steps on the lock, %d lifting\n", segments, locked, lifting);
        check_balance("self-locking screw", balance, gravity * mass_of(model, load));
        CHECK(locked > 100);
        CHECK(lifting > 20);
        CHECK(balance.solved_again > 0);
    }
}

// A carriage held by a drive through a backlash (ENG-015), its rest shaken so that it leaves one flank and meets the
// other: the drive's flank and the rope's set settle in the same step.
TEST_CASE("rope reaction: the balance holds beside a joint backlash", "[ENG-047][ENG-015]") {
    for (const int segments : {1, 8}) {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
        Body carriage = slide("carriage", -1, Eigen::Vector3d::UnitZ(), 0.5);
        carriage.joint.backlash = Eigen::VectorXd::Constant(1, 2e-3);
        model.bodies.push_back(carriage);
        const Eigen::Index load = hang_load(model, 0, Eigen::Vector3d::Zero(), segments, 0.02);
        MultibodyProvider provider(model);
        State state = start_of(provider);
        int up = 0;
        int down = 0;
        int open = 0;
        const Inputs shake = [&](int n, MultibodyProvider& p, Eigen::VectorXd&) {
            p.set_joint_drive(0, 0, 0.01 * std::sin(0.05 * n), 2e4, 40.0);
            if (n == 0) {
                return;
            }
            const double force = p.joint_drive_force(0, 0);
            if (force > 0.0) {
                ++up;
            } else if (force < 0.0) {
                ++down;
            } else {
                ++open;
            }
        };
        const Balance balance = watch_balance(provider, state, step_length, 800, Watch{{0}, {0}}, shake);
        std::printf("  %d segments, %d steps on the lower flank, %d on the upper, %d between\n", segments, up, down,
                    open);
        check_balance("joint backlash", balance, gravity * mass_of(model, load));
        CHECK(up > 0);
        CHECK(down > 0);
        CHECK(open > 0);
        CHECK(balance.solved_again > 0);
    }
}

// ===== Snap on the applied force (brief M9-E3) ============================
// A rope snaps in the step whose applied force along a segment first exceeds the breaking tension (rope.hpp, Snap).
// What a step applied along segment s of a chain on the vertical is read off the motion, as in the balance above: all
// that hangs below it, F_s = sum over the nodes and the load below of m (a_z + g). The law at the step's end, which
// RopeOutput::tension publishes, is another number: a light node whose segment goes taut at speed v reads the damper's
// c v there, and the next step, stopping a node of a few grams, applies no more than its momentum over h.

namespace {

// The load on the vertical, the chain's nodes evenly between, the rope's limit and what the snap is judged from.
Rig breaking_rig(int segments, double gap, double damping, double breaking) {
    Rig out;
    out.model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
    out.model.bodies.push_back(hanger_body(JointType::Fixed, -1));
    out.hanger = 0;
    const Eigen::Vector3d at(0.0, 0.0, -(1.0 - gap));
    out.load = add_bob(out.model, at, 1.0);
    Rope rope = make_rope(out.hanger, out.load, segments, 1.0, damping);
    rope.breaking_tension = breaking;
    static_cast<void>(add_rope(out.model, rope, Eigen::Vector3d::Zero(), at));
    return out;
}

// F_s for every segment, from the velocities before and after the step.
std::vector<double> applied_pulls(const Rig& rig, const std::vector<Eigen::Vector3d>& before,
                                  const std::vector<Eigen::Vector3d>& after, double h) {
    const Rope& rope = rig.model.ropes[0];
    std::vector<Eigen::Index> below = rope.nodes;
    below.push_back(rig.load);
    std::vector<double> out(below.size(), 0.0);
    double sum = 0.0;
    for (std::size_t s = below.size(); s-- > 0;) {
        const auto body = static_cast<std::size_t>(below[s]);
        sum += rig.model.bodies[body].mass * ((after[body].z() - before[body].z()) / h + gravity);
        out[s] = sum;
    }
    return out;
}

struct Snap {
    int step = -1;  // the first step, from 1, that lists RopeSnapped
    mechsim::engine::ModelChangeEvent event;
};

Snap snapped_in(const MultibodyProvider& provider, int step) {
    Snap out;
    for (const mechsim::engine::ModelChangeEvent& event : provider.outputs().events) {
        if (event.kind == mechsim::engine::ModelChange::RopeSnapped) {
            out.step = step;
            out.event = event;
        }
    }
    return out;
}

}  // namespace

// The chain of E1's review: eight segments, 50 N s, 600 N, laid 0.25 m short. The law passes 600 N on ticks a node of
// 2.5 g goes taut while the load has not been pulled; the rope may let go in the first step that applied more than
// 600 N along a segment, and in no other. With the limit at infinity the same motion says whether such a step comes.
TEST_CASE("rope snap: a tension no step applied does not snap a rope", "[ENG-034][ENG-047]") {
    const double breaking = 600.0;
    const Rig rig = breaking_rig(8, 0.25, 50.0, breaking);
    MultibodyProvider provider(rig.model);
    State state = start_of(provider);
    SemiImplicitEuler integrator(StepConfig{step_length});
    const double weight = gravity * mass_of(rig.model, rig.load);
    std::vector<Eigen::Vector3d> before = com_velocities(provider, state);
    int false_alarms = 0;
    int unloaded_alarms = 0;
    double largest = 0.0;
    double largest_law = 0.0;
    int crossing = -1;
    Snap snap;
    for (int n = 1; n <= 1000 && snap.step < 0; ++n) {
        static_cast<void>(provider.step(integrator, state));
        const std::vector<Eigen::Vector3d> after = com_velocities(provider, state);
        const std::vector<double> pulls = applied_pulls(rig, before, after, step_length);
        before = after;
        const double pull = *std::max_element(pulls.begin(), pulls.end());
        const double law = provider.outputs().ropes[0].max_tension;
        largest = std::max(largest, pull);
        largest_law = std::max(largest_law, law);
        if (law > breaking && pull <= breaking) {
            ++false_alarms;
            if (std::abs(pulls.back()) <= bound * weight) {
                ++unloaded_alarms;
            }
        }
        if (pull > breaking && crossing < 0) {
            crossing = n;
        }
        snap = snapped_in(provider, n);
    }
    std::printf(
        "[ENG-034] falling chain, 600 N: the law above it on %d ticks whose step applied less (on %d the load was not "
        "pulled), up to %.6g N; the steps applied up to %.6g N; crossing in step %d, snapped in step %d\n",
        false_alarms, unloaded_alarms, largest_law, largest, crossing, snap.step);
    CHECK(false_alarms > 0);
    CHECK(unloaded_alarms > 0);
    CHECK(snap.step == crossing);
}

// A load M released at the rest length of an undamped rope of one segment, x = sqrt(k / M) h. In (e - e_s, v / omega)
// the step turns by theta = atan x and shrinks by (1 + x^2)^(-1/2), so the force it applies, k times its end stretch,
// is
//   F_n = M g (1 - (1 + x^2)^(-n / 2) cos(n theta)),
// whose value at n theta = pi is ENG-047's peak P = M g (1 + (1 + x^2)^(-pi / (2 atan x))). The largest of the F_n is
// off P by less than M g x^2 / 4: the sampling costs at most (theta / 2)^2 / 2 of the swing M g, and the decay moves
// the maximum x / 2 before pi, where it gains (x / 2)^2 / 2; with x at most 0.045 that is 6e-4 of P, inside the 1 %.
TEST_CASE("rope snap: a load let down on a rope snaps it in the step the closed form crosses the limit",
          "[ENG-034][ENG-047]") {
    for (const double h : {1e-4, 5e-5}) {
        const Rig plain = breaking_rig(1, 0.0, 0.0, 1e9);
        const double mass = mass_of(plain.model, plain.load);
        const double x = std::sqrt(axial / mass) * h;
        const double theta = std::atan(x);
        const double peak = mass * gravity * (1.0 + std::pow(1.0 + x * x, -std::numbers::pi / (2.0 * theta)));
        const int periods = static_cast<int>(std::ceil(6.0 * std::numbers::pi / theta));
        const auto closed_form = [&](int n) {
            return mass * gravity * (1.0 - std::pow(1.0 + x * x, -0.5 * n) * std::cos(n * theta));
        };
        const double offset = mechsim::engine::test::spec_tolerance::eng_047_snap_offset;
        for (const double share : {1.0 + offset, 1.0 - offset}) {
            const double limit = share * peak;
            int crossing = -1;
            double largest = 0.0;
            for (int n = 1; n <= periods; ++n) {
                largest = std::max(largest, closed_form(n));
                if (crossing < 0 && closed_form(n) > limit) {
                    crossing = n;
                }
            }
            const Rig rig = breaking_rig(1, 0.0, 0.0, limit);
            MultibodyProvider provider(rig.model);
            State state = start_of(provider);
            SemiImplicitEuler integrator(StepConfig{h});
            const double own = mass_of(rig.model, rig.hanger) * gravity;
            Snap snap;
            double reaction = 0.0;
            for (int n = 1; n <= periods && snap.step < 0; ++n) {
                static_cast<void>(provider.step(integrator, state));
                reaction = joint_of(provider, rig.hanger).reaction_wrench[5] - own;
                snap = snapped_in(provider, n);
            }
            std::printf(
                "[ENG-034] let down, h %g s, limit %.2f of the peak %.6f N (largest step %.6f N): crossing in "
                "step %d, snapped in step %d at %.9f N, the hanger's reaction %.9f N\n",
                h, share, peak, largest, crossing, snap.step, snap.event.value, reaction);
            CHECK(std::abs(largest / peak - 1.0) <= 0.25 * x * x);
            CHECK(snap.step == crossing);
            if (share < 1.0) {
                REQUIRE(snap.step > 0);
                CHECK(std::abs(snap.event.value - closed_form(crossing)) <= bound * peak);
                CHECK(std::abs(snap.event.value - reaction) <= bound * peak);
                CHECK(snap.event.limit == limit);
                CHECK(snap.event.index == 0);
            } else {
                CHECK(snap.step == -1);
                CHECK(provider.rope_attached(0));
            }
        }
        // Held back for the whole run, the exceedance published is the largest of the F_n.
        const Rig rig = breaking_rig(1, 0.0, 0.0, 0.99 * peak);
        mechsim::engine::MultibodyConfig config;
        config.rope_snap_evaluation_start = 1.0;
        MultibodyProvider provider(rig.model, config);
        State state = start_of(provider);
        SemiImplicitEuler integrator(StepConfig{h});
        double largest = 0.0;
        for (int n = 1; n <= periods; ++n) {
            static_cast<void>(provider.step(integrator, state));
            largest = std::max(largest, closed_form(n));
        }
        CHECK(provider.rope_attached(0));
        CHECK(std::abs(provider.outputs().ropes[0].held_tension - largest) <= bound * peak);
    }
}

// The event's value is what the step applied along the segment it names: the hanger's reaction in that step where that
// is the top one, and what hangs below it in any. A static overload snaps in the first judged step, with the weight.
TEST_CASE("rope snap: the event carries the force of the step it lists", "[ENG-034][ENG-047]") {
    for (const int segments : {1, 8}) {
        for (const double damping : {0.0, 20.0, 400.0}) {
            const double breaking = 150.0;
            const Rig rig = breaking_rig(segments, 0.05, damping, breaking);
            MultibodyProvider provider(rig.model);
            State state = start_of(provider);
            SemiImplicitEuler integrator(StepConfig{step_length});
            const double own = mass_of(rig.model, rig.hanger) * gravity;
            std::vector<Eigen::Vector3d> before = com_velocities(provider, state);
            std::vector<double> pulls;
            Snap snap;
            double reaction = 0.0;
            for (int n = 1; n <= 400 && snap.step < 0; ++n) {
                static_cast<void>(provider.step(integrator, state));
                const std::vector<Eigen::Vector3d> after = com_velocities(provider, state);
                pulls = applied_pulls(rig, before, after, step_length);
                before = after;
                reaction = joint_of(provider, rig.hanger).reaction_wrench[5] - own;
                snap = snapped_in(provider, n);
                const double pull = *std::max_element(pulls.begin(), pulls.end());
                CHECK((pull > breaking) == (snap.step > 0));
            }
            REQUIRE(snap.step > 0);
            const double value = snap.event.value;
            const double below = pulls[static_cast<std::size_t>(snap.event.index)];
            std::printf(
                "[ENG-034] %d segments, %g N s: segment %d snapped in step %d at %.9f N; what hangs below it %.3e "
                "N off, the hanger's reaction %.9f N\n",
                segments, damping, static_cast<int>(snap.event.index), snap.step, value, std::abs(value - below),
                reaction);
            CHECK(std::abs(value - below) <= bound * value);
            CHECK(std::abs(pulls.front() - reaction) <= bound * value);
            CHECK(snap.event.time == state.t);
        }
    }
    const double weight = gravity * (1.0 + 0.5 * rope_density);
    const Rig rig = breaking_rig(1, -weight / axial, 20.0, 0.5 * weight);
    REQUIRE(std::abs(mass_of(rig.model, rig.load) * gravity - weight) <= bound * weight);
    for (const int judged : {0, 7}) {
        mechsim::engine::MultibodyConfig config;
        config.rope_snap_evaluation_start = judged * step_length;
        MultibodyProvider provider(rig.model, config);
        State state = start_of(provider);
        SemiImplicitEuler integrator(StepConfig{step_length});
        Snap snap;
        for (int n = 1; n <= judged + 1; ++n) {
            REQUIRE(snap.step < 0);
            static_cast<void>(provider.step(integrator, state));
            snap = snapped_in(provider, n);
        }
        CHECK(snap.step == judged + 1);
        CHECK(std::abs(snap.event.value - weight) <= bound * weight);
        const double own = mass_of(rig.model, rig.hanger) * gravity;
        CHECK(std::abs(joint_of(provider, rig.hanger).reaction_wrench[5] - own - snap.event.value) <= bound * weight);
        if (judged > 0) {
            CHECK(std::abs(provider.outputs().ropes[0].held_tension - weight) <= bound * weight);
        }
    }
    // A held step of a static start judges the start's force, at rest the weight.
    MultibodyProvider held(rig.model);
    State state = start_of(held);
    static_cast<void>(held.hold(state, step_length));
    const Snap snap = snapped_in(held, 1);
    CHECK(snap.step == 1);
    CHECK(std::abs(snap.event.value - weight) <= bound * weight);
    CHECK_FALSE(held.rope_attached(0));
}

// The second-order tier steps no rope whose segment changes class, so a segment's law acted, damper included, on both
// sides of every state of a run, and the start's force, which the tier's reactions carry, is one the rope bore: it is
// judged by that, and snaps in the step that starts above the limit.
TEST_CASE("rope snap: the second-order tier judges the force its reactions carry", "[ENG-034][ENG-055]") {
    const double weight = gravity * (1.0 + 0.5 * rope_density);
    const double breaking = 1.45 * weight;
    const Rig rig = breaking_rig(1, -weight / axial, 20.0, breaking);
    MultibodyProvider provider(rig.model);
    State state = start_of(provider);
    state.q[provider.position_offset(rig.load) + 2] = 0.5 * weight / axial;
    StepConfig config;
    config.h = 1e-4;
    config.scheme = IntegratorScheme::GeneralizedAlpha;
    config.rho_inf = 0.5;
    const auto integrator = mechsim::engine::make_integrator(config, provider);
    const double own = mass_of(rig.model, rig.hanger) * gravity;
    double start = 0.5 * weight;
    Snap snap;
    for (int n = 1; n <= 200 && snap.step < 0; ++n) {
        static_cast<void>(provider.step(*integrator, state));
        snap = snapped_in(provider, n);
        CHECK((start > breaking) == (snap.step > 0));
        if (snap.step < 0) {
            start = provider.outputs().ropes[0].load_end_tension;
        }
    }
    REQUIRE(snap.step > 0);
    const double reaction = joint_of(provider, rig.hanger).reaction_wrench[5] - own;
    std::printf("[ENG-034][ENG-055] tier: snapped in step %d at %.9f N, its start's %.9f N, the hanger's %.9f N\n",
                snap.step, snap.event.value, start, reaction);
    CHECK(std::abs(snap.event.value - start) <= bound * weight);
    CHECK(std::abs(snap.event.value - reaction) <= bound * weight);
}
