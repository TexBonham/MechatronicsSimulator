#include <Eigen/Core>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "contact_helpers.hpp"
#include "mechsim/engine/contact.hpp"
#include "mechsim/engine/engine_error.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/multibody_provider.hpp"
#include "mechsim/engine/rope.hpp"
#include "mechsim/engine/static_start.hpp"
#include "multibody_fixtures.hpp"
#include "rope_helpers.hpp"

using mechsim::engine::Body;
using mechsim::engine::ContactModel;
using mechsim::engine::JointType;
using mechsim::engine::MultibodyModel;
using mechsim::engine::MultibodyProvider;
using mechsim::engine::Rope;
using mechsim::engine::SemiImplicitEuler;
using mechsim::engine::SolverNonConvergenceError;
using mechsim::engine::State;
using mechsim::engine::StaticStartResult;
using mechsim::engine::StepConfig;
using mechsim::engine::WeldGains;
using mechsim::engine::test::add_bob;
using mechsim::engine::test::floor_plane;
using mechsim::engine::test::free_body;
using mechsim::engine::test::geometry;
using mechsim::engine::test::rod;
using mechsim::engine::test::solid_sphere_inertia;

// ENG-054 unit oracles (brief M4-E11, oracles 5, 6 and 8, and the solve's edges). Each expected value is the static
// balance of the model written out by hand; 1e-9 relative is the spec's residual tolerance (ENG-054 row). The solve
// exits at 1e-13 of its kind's scale or at the round-off floor (stagnation inside 1e-9, static_start.hpp), so a
// linear coordinate lands within (floor / scale) relative of its static value: 1e-9 is the bound asserted, the floor
// the solve reports is printed.

namespace {

constexpr double g = 9.81;
constexpr double rel = 1e-9;

bool close(double measured, double target, double tolerance) {
    std::printf("  target %.15g measured %.15g\n", target, measured);
    return std::abs(measured - target) <= tolerance * std::abs(target);
}

State rest(const MultibodyProvider& provider) {
    return State{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
}

Rope single_segment(const Eigen::Vector3d& top, Eigen::Index to_body, double rest_length, double rigidity,
                    double per_length) {
    Rope rope;
    rope.from_body = -1;
    rope.from_point = top;
    rope.to_body = to_body;
    rope.segments = 1;
    rope.axial_rigidity = rigidity;
    rope.damping = 10.0;
    rope.mass_per_length = per_length;
    rope.rest_length = rest_length;
    return rope;
}

// A ball of radius rho and mass M on a Translation joint, touching the floor plane z = 0 at its start (center at
// z = rho), with a one-segment rope from the world point (0, 0, top) to its center.
struct Ball {
    MultibodyModel model;
    ContactModel contacts;
    Eigen::Index body = -1;
};

Ball ball_under_rope(double radius, double mass, double top, double rest_length) {
    Ball out;
    out.model.gravity = Eigen::Vector3d(0.0, 0.0, -g);
    const Eigen::Vector3d center(0.0, 0.0, radius);
    out.body = add_bob(out.model, center, mass);
    static_cast<void>(mechsim::engine::add_rope(
        out.model, single_segment(Eigen::Vector3d(0.0, 0.0, top), out.body, rest_length, 1e4, 0.01),
        Eigen::Vector3d(0.0, 0.0, top), center));
    mechsim::engine::Geometry sphere = geometry("sphere", out.body);
    sphere.radius = radius;
    out.contacts.geometries = {floor_plane(), sphere};
    return out;
}

}  // namespace

TEST_CASE("static_start: a slack rope stays slack and the plane carries the load", "[ENG-054][ENG-047]") {
    // Oracle 5, first half. Rope rest 2 m from z = 1.5 m to a ball touching the floor: length 1.45 m < rest, slack
    // (tension zero below rest, ENG-047). The ball's balance is the plane's spring alone: K_n delta = (M + m_r / 2) g
    // (the rope's end half-mass rides on the ball, ADR 0016), the plane's force M_total g to 1e-9, the rope's taut
    // set empty at the static state.
    const double radius = 0.05;
    const double mass = 2.0;
    const Ball ball = ball_under_rope(radius, mass, 1.5, 2.0);
    MultibodyProvider provider(ball.model);
    provider.set_contact_model(ball.contacts);
    State state = rest(provider);
    const StaticStartResult result = provider.static_start(state);
    std::printf("slack rope: %d solves\n", result.iterations);
    const double carried = (mass + 0.5 * 0.01 * 2.0) * g;
    double plane = 0.0;
    for (const auto& contact : provider.contacts(state.q, state.v)) {
        plane += std::abs(contact.force.z());
    }
    REQUIRE(close(plane, carried, rel));
    const std::vector<double> tensions = provider.rope_states(state.q, state.v).at(0).tension;
    for (const double tension : tensions) {
        REQUIRE(tension == 0.0);
    }
    const double stiffness = ball.contacts.default_parameters.stiffness;
    REQUIRE(close(-state.q[provider.position_offset(ball.body) + 2], carried / stiffness, rel));
}

TEST_CASE("static_start: a rope exactly at its rest length goes taut and holds the load", "[ENG-054][ENG-047]") {
    // Oracle 5, second half. Ball hanging from (0, 0, 1) on a one-segment rope whose length equals its rest length
    // (1 m), no plane in reach. ENG-047's end-state rule counts a segment at its rest length taut, so the solve sees
    // the rope's stiffness and the ball sinks by (M + m_r / 2) g L0 / EA with the tension (M + m_r / 2) g.
    const double mass = 1.0;
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -g);
    const Eigen::Index bob = add_bob(model, Eigen::Vector3d::Zero(), mass);
    static_cast<void>(mechsim::engine::add_rope(model,
                                                single_segment(Eigen::Vector3d(0.0, 0.0, 1.0), bob, 1.0, 1e4, 0.01),
                                                Eigen::Vector3d(0.0, 0.0, 1.0), Eigen::Vector3d::Zero()));
    MultibodyProvider provider(model);
    State state = rest(provider);
    static_cast<void>(provider.static_start(state));
    const double load = (mass + 0.5 * 0.01) * g;
    REQUIRE(close(provider.rope_states(state.q, state.v).at(0).tension[0], load, rel));
    REQUIRE(close(-state.q[provider.position_offset(bob) + 2], load / 1e4, rel));
}

TEST_CASE("static_start: a free body under gravity is an error naming it, the state unchanged", "[ENG-054]") {
    // Oracle 6. Nothing holds the body: r = -M g along z whatever q, so the residual never falls and the solve runs
    // to its cap of solves: an error naming the body's coordinate, raised in a bounded number of solves, the state
    // left as it was (no fall, no hang).
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -g);
    model.bodies.push_back(free_body("drifter", 1.0, solid_sphere_inertia(1.0, 0.1)));
    MultibodyProvider provider(model);
    State state = rest(provider);
    const State before = state;
    bool raised = false;
    try {
        static_cast<void>(provider.static_start(state));
    } catch (const SolverNonConvergenceError& error) {
        raised = true;
        const std::string& cause = error.cause();
        std::printf("  %s\n", cause.c_str());
        CHECK(cause.find("body 0 (drifter)") != std::string::npos);
        CHECK(cause.find("static start") != std::string::npos);
        CHECK(cause.find("unsupported") != std::string::npos);
        CHECK(cause.find("-9.810e+00 N of gravity") != std::string::npos);
    }
    REQUIRE(raised);
    REQUIRE(state.q == before.q);
    REQUIRE(state.v == before.v);
}

TEST_CASE("static_start: two static starts of one model are bit-identical", "[ENG-054]") {
    // Oracle 8. No time, threads or unordered containers enter the solve (ENG-023): the same model and state give the
    // same iterates.
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -g);
    const Eigen::Index bob = add_bob(model, Eigen::Vector3d(0.3, 0.0, -1.0), 1.0);
    Rope rope = single_segment(Eigen::Vector3d::Zero(), bob, 1.0, 1e4, 0.02);
    rope.segments = 4;
    static_cast<void>(mechsim::engine::add_rope(model, rope, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.3, 0.0, -1.0)));
    MultibodyProvider first(model);
    MultibodyProvider second(model);
    State a = rest(first);
    State b = rest(second);
    const StaticStartResult ra = first.static_start(a);
    const StaticStartResult rb = second.static_start(b);
    REQUIRE(a.q == b.q);
    REQUIRE(a.v == b.v);
    REQUIRE(ra.iterations == rb.iterations);
    REQUIRE(ra.largest_change == rb.largest_change);
}

TEST_CASE("static_start: a pendulum started at an angle settles hanging (the regularisation's grip)", "[ENG-054]") {
    // K has no gravity stiffness for a revolute rod, so the solve's grip on it is the H / s^2 term alone: the step
    // adapts so that s^2 k_g / J < 2 (k_g = m g L / 2 at the bottom, J = m L^2 / 3) and the iterate converges to
    // theta = -pi / 2 (rod along -y, gravity -y), in the start angle's own basin (no turn over),
    // the converged point independent of s (static_start.hpp). Near the bottom the torque is k_g (theta + pi / 2), so
    // the angle error is the residual over k_g = m g L / 2 = 4.905 N m, the scale itself (the start torque
    // m g L / 2 cos 0.3 is below it only by cos 0.3): a residual within 1e-9 of the scale puts the angle within
    // 1e-9 rad, asserted to 1e-9 relative of pi / 2; the exit residual is printed. A static start finds the
    // equilibrium of every free coordinate, which is why a case that means to start displaced does not request it.
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, -g, 0.0);
    model.bodies.push_back(rod("rod", -1, Eigen::Vector3d::Zero(), 1.0, 1.0));
    MultibodyProvider provider(model);
    State state = rest(provider);
    state.q[0] = 0.3;
    const StaticStartResult result = provider.static_start(state);
    std::printf("pendulum: %d solves, residual %.3e N m, %.3e of %.6g N m, stalled %d, angle error %.3e rad\n",
                result.iterations, result.residual, result.relative_residual, result.torque_scale,
                static_cast<int>(result.stalled), state.q[0] + std::acos(0.0));
    REQUIRE(close(state.q[0], -std::acos(0.0), rel));
    REQUIRE(result.iterations < mechsim::engine::static_start_iteration_cap);
}

TEST_CASE("static_start: a solve that runs out of solves reports the residual, its coordinate and its scale",
          "[ENG-054]") {
    // The pendulum under g = 1e-8 m/s^2: K holds nothing and the regularisation's grip per solve is at most
    // s^2 k_g / J = s^2 1.5 g / L <= 1.5e-2 at s = 1e3 (static_start_max_step), so 400 solves leave a residual near
    // e^-(1.5e-2 * 380) = 3e-3 of the start: well above 1e-9 and below half the first iterate's, so the error is the
    // non-convergence message in scientific notation (a residual of order 1e-11 N m would print as 0.000000 in fixed
    // notation), not "unsupported"; the state is unchanged.
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, -1e-8, 0.0);
    model.bodies.push_back(rod("rod", -1, Eigen::Vector3d::Zero(), 1.0, 1.0));
    MultibodyProvider provider(model);
    State state = rest(provider);
    state.q[0] = 0.3;
    const State before = state;
    bool raised = false;
    try {
        static_cast<void>(provider.static_start(state));
    } catch (const SolverNonConvergenceError& error) {
        raised = true;
        const std::string& cause = error.cause();
        std::printf("  %s\n", cause.c_str());
        CHECK(cause.find("did not converge within 400 solves") != std::string::npos);
        CHECK(cause.find("body 0 (rod)") != std::string::npos);
        CHECK(cause.find("N m") != std::string::npos);
        CHECK(cause.find("e-") != std::string::npos);
        CHECK(cause.find("unsupported") == std::string::npos);
    }
    REQUIRE(raised);
    REQUIRE(state.q == before.q);
}

TEST_CASE("static_start: the residual scale is per coordinate kind", "[ENG-054]") {
    // A slider (prismatic, k = 100 N/m, m = 2 kg, gravity -z) carrying a rod on a revolute about y with a torsion
    // spring 3 N m/rad, rod 0.5 kg, length 0.4 m along +x, gravity torque m g L / 2 cos(theta) about y: the
    // translational scale is the largest force among translational coordinates, (m + m_rod) g = 24.525 N (the bias on
    // the slider), the rotational one the rod's gravity torque 0.5 * 9.81 * 0.2 = 0.981 N m at theta = 0, each read
    // from the start pose's f and c, never mixed. A model with one kind only (the slider alone) gives that kind's
    // scale to both.
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -g);
    Body slider;
    slider.name = "slider";
    slider.parent = -1;
    slider.joint.type = JointType::Prismatic;
    slider.joint.axis = Eigen::Vector3d::UnitZ();
    slider.joint.stiffness = Eigen::VectorXd::Constant(1, 100.0);
    slider.joint.rest = Eigen::VectorXd::Zero(1);
    slider.mass = 2.0;
    model.bodies.push_back(slider);
    MultibodyModel alone = model;
    Body arm = rod("arm", 0, Eigen::Vector3d::Zero(), 0.4, 0.5);
    arm.joint.axis = Eigen::Vector3d::UnitY();
    arm.joint.stiffness = Eigen::VectorXd::Constant(1, 3.0);
    arm.joint.rest = Eigen::VectorXd::Zero(1);
    model.bodies.push_back(arm);
    MultibodyProvider provider(model);
    State state = rest(provider);
    const StaticStartResult result = provider.static_start(state);
    std::printf("two kinds: force scale %.15g N, torque scale %.15g N m, %d solves, relative residual %.3e\n",
                result.force_scale, result.torque_scale, result.iterations, result.relative_residual);
    REQUIRE(close(result.force_scale, 2.5 * g, 1e-12));
    REQUIRE(close(result.torque_scale, 0.5 * g * 0.2, 1e-12));
    REQUIRE(result.relative_residual <= mechsim::engine::static_start_tolerance);
    MultibodyProvider single(alone);
    State only = rest(single);
    const StaticStartResult one = single.static_start(only);
    REQUIRE(close(one.force_scale, 2.0 * g, 1e-12));
    REQUIRE(one.torque_scale == one.force_scale);
}

TEST_CASE("static_start: a travel limit supports the load and the coordinate rests on the bound",
          "[ENG-054][ENG-013]") {
    // Prismatic along +z, no spring, lower bound at -0.1 m, gravity -z: nothing but the limit row holds the mass. The
    // row s w >= -gap / s carries the iterate onto the bound (s dq >= -gap, within round-off), the balanced residual
    // there is zero (the row's impulse takes M g), and an active row's coordinate is set to the bound exactly: q ==
    // -0.1 m.
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -g);
    Body body;
    body.name = "slider";
    body.parent = -1;
    body.joint.type = JointType::Prismatic;
    body.joint.axis = Eigen::Vector3d::UnitZ();
    body.joint.lower = Eigen::VectorXd::Constant(1, -0.1);
    body.mass = 3.0;
    model.bodies.push_back(body);
    MultibodyProvider provider(model);
    State state = rest(provider);
    static_cast<void>(provider.static_start(state));
    REQUIRE(state.q[0] == -0.1);
}

TEST_CASE("static_start: a payload weld is a spring like any other", "[ENG-054][ENG-035]") {
    // Carriage m_c on a vertical prismatic spring k, a free payload m_p welded to it with explicit gains k_w: the
    // spring carries both weights, (m_c + m_p) g / k, and the weld stretches m_p g / k_w on top (INT-030's breakable
    // fastening weld is this element). The payload's tilt has no residual (the weld acts at its center of mass).
    const double carriage_mass = 2.0;
    const double payload_mass = 0.5;
    const double k = 2e3;
    const double weld = 1e5;
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -g);
    Body carriage;
    carriage.name = "carriage";
    carriage.parent = -1;
    carriage.joint.type = JointType::Prismatic;
    carriage.joint.axis = Eigen::Vector3d::UnitZ();
    carriage.joint.stiffness = Eigen::VectorXd::Constant(1, k);
    carriage.joint.rest = Eigen::VectorXd::Zero(1);
    carriage.mass = carriage_mass;
    model.bodies.push_back(carriage);
    model.bodies.push_back(free_body("payload", payload_mass, solid_sphere_inertia(payload_mass, 0.05)));
    MultibodyProvider provider(model);
    State state = rest(provider);
    provider.set_attachment(1, 0, true, state.q);
    WeldGains gains;
    gains.stiffness = weld;
    gains.damping = 10.0;
    gains.rotational_stiffness = 100.0 * Eigen::Matrix3d::Identity();
    gains.rotational_damping = Eigen::Matrix3d::Identity();
    provider.set_weld_gains(1, gains);
    static_cast<void>(provider.static_start(state));
    const double sag = (carriage_mass + payload_mass) * g / k;
    REQUIRE(close(state.q[0], -sag, rel));
    const double payload_z = provider.body_states(state.q, state.v).at(1).position.z();
    REQUIRE(close(payload_z, -sag - payload_mass * g / weld, rel));
}

TEST_CASE("static_start: a closed four-bar with a crank spring settles on its constraint manifold", "[ENG-054]") {
    // The loop rows hold J w = 0 in each iterate and the projection restores the closure: the static state keeps the
    // constraint within the drift threshold, and stepping from it with v = 0 moves only by the residual. The bound:
    // a residual b within 1e-9 of the scale (the crank spring's 5 N m/rad x 0.8 rad = 4 N m, or the gravity force)
    // accelerates the linkage by at most b / H_min per step; released from the spring's rest the same linkage swings
    // at about 1e-1 rad/s, a residual 1e-9 of that load moves it 1e-9 of that speed, 1e-10 rad/s: 1e-9 rad/s
    // (ENG-054 row) bounds it with a factor 10 for the 200 steps' accumulation at the round-off floor.
    MultibodyModel model =
        mechsim::engine::test::four_bar_model(mechsim::engine::test::crank_rocker(), Eigen::Vector3d(0.0, -g, 0.0));
    model.bodies[0].joint.stiffness = Eigen::VectorXd::Constant(1, 5.0);
    model.bodies[0].joint.rest = Eigen::VectorXd::Constant(1, 0.8);
    MultibodyProvider provider(model);
    State state = rest(provider);
    state.q = mechsim::engine::test::four_bar_closure(mechsim::engine::test::crank_rocker(), 0.8);
    static_cast<void>(provider.static_start(state));
    REQUIRE(provider.constraint_errors(state.q).at(0).translational <= 1e-9);
    SemiImplicitEuler integrator{StepConfig{}};
    double fastest = 0.0;
    for (int n = 0; n < 200; ++n) {
        provider.step(integrator, state);
        fastest = std::max(fastest, state.v.cwiseAbs().maxCoeff());
    }
    std::printf("four-bar: fastest %.3g rad/s\n", fastest);
    REQUIRE(fastest < 1e-9);
}

TEST_CASE("static_start: an unloaded model is already static and takes no solve", "[ENG-054]") {
    // No gravity, no spring stretched: r(q0) = 0 and the scale is 0, so nothing moves and no solve runs.
    MultibodyModel model;
    model.gravity = Eigen::Vector3d::Zero();
    model.bodies.push_back(rod("rod", -1, Eigen::Vector3d::Zero(), 1.0, 1.0));
    MultibodyProvider provider(model);
    State state = rest(provider);
    state.v[0] = 0.5;
    const StaticStartResult result = provider.static_start(state);
    REQUIRE(result.iterations == 0);
    REQUIRE(result.coordinate == -1);
    REQUIRE(state.q[0] == 0.0);
    REQUIRE(state.v[0] == 0.0);
}
