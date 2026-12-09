#include <Eigen/Core>
#include <algorithm>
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
        CHECK(cause.find("tangent stiffness of 0.000e+00") != std::string::npos);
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
    // the converged point independent of s (static_start.hpp). With the tangent K_t = -dr/dq (the gravity stiffness
    // A cos(theta + pi / 2)... in the angle from the bottom phi, r = -A sin(phi), A = m g L / 2) the iterate is Newton
    // once K_t is positive: phi' = phi - sin(phi) / (cos(phi) + lambda / A) with lambda = J / s^2, so
    // phi' = (lambda / (A + lambda)) phi + phi^3 / 3 + O(phi^5). With s at its cap 1e3 s, lambda / A = (1/3) 1e-6 /
    // 4.905 = 6.8e-8; in relative residuals rho = A sin(phi) / scale (scale = A cos 0.3 < A) the step gives
    // rho' <= 6.8e-8 rho + rho^3 / 3 (lambda / (A + lambda) = 6.796e-8; (scale / A)^2 <= 1): asserted on the last two
    // pairs (measured 1.239e-2 -> 5.785e-7 -> 3.922e-14, the last at the bound's linear term, 0.3 % under it), and
    // at most 10 solves from 0.3 rad (the gradient phase above the horizontal, then Newton).
    // Near the bottom the torque is k_g (theta + pi / 2), so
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
    for (const double value : result.residuals) {
        std::printf("  residual %.3e\n", value);
    }
    REQUIRE(result.iterations <= 10);
    const std::size_t n = result.residuals.size();
    REQUIRE(n >= 3);
    for (std::size_t k = n - 3; k + 1 < n; ++k) {
        const double before = result.residuals[k];
        const double after = result.residuals[k + 1];
        std::printf("  Newton pair: %.4e -> %.4e, bound %.4e\n", before, after,
                    (6.8e-8 * before) + (before * before * before / 3.0));
        REQUIRE(after <= (6.8e-8 * before) + (before * before * before / 3.0));
    }
    REQUIRE(close(state.q[0], -std::acos(0.0), rel));
    REQUIRE(result.iterations < mechsim::engine::static_start_iteration_cap);
}

TEST_CASE("static_start: a payload hung off its center of mass comes to hang plumb whatever its mass",
          "[ENG-054][ENG-047]") {
    // A free payload M (sphere inertia, radius 0.05 m), its center of mass at the origin, hung by a one-segment rope
    // (EA 1e6 N, 0.01 kg/m) from the world point (0.2, 0, 1) to the body point d = 0.1 m above its center, the
    // rope's rest length its start length less the weight's stretch M g / EA, so the start is on the taut branch
    // (a rope starting at its rest length crosses ENG-047's slack/taut kink, the rest-length oracle above): the rope
    // leans 0.2 m off plumb and pulls off the center, so the payload starts tilted against its static state. The static
    // state has the rope's line through the center (the pendulous tilt stiffness T d, T about M g, is what K lacks and
    // the tangent K_t holds), so the payload is upright (attachment straight above the center) and its center straight
    // below the anchor, x = 0.2 m. Bounds: a residual within 1e-9 of the scale (the start pose's largest force, the
    // weight, read per metre for the torques since no torque acts at the start) leaves a lateral force 1e-9 M g against
    // the swing stiffness M g / (l + d), l + d about 1.02 m, so x within 1e-9 x 1.02 m, and a torque 1e-9 M g (1 m)
    // against the tilt stiffness at least M g d, so the tilt within 1e-9 / d = 1e-8 rad; the two components share
    // one residual, so each bound is taken twice: 2.1e-9 m and 2e-8 rad. Near the static state K_t is the
    // potential's Hessian (the body-frame term of the free joint, proportional to the net force, vanishes there),
    // so the iteration is Newton with s at its cap: from a residual below 1e-3 of the scale, quadratic convergence
    // goes from 1e-3 of the scale into the 1e-9 tolerance in at most 3 solves (1e-3, 1e-6, 1e-12) whatever the
    // mass; asserted from the last residual above 1e-3 (the global phase can pass below it away from the static
    // state) to the first inside 1e-9, the same at every mass within 2. The stagnation window then adds its 4 solves
    // where the floor is above the 1e-13 target. The global phase before
    // that is not mass-independent (the rope's axial stiffness EA / l against the tilt's M g d: 1e6 to 1e4 here) and
    // its counts are printed.
    const double d = 0.1;
    const Eigen::Vector3d top(0.2, 0.0, 1.0);
    const Eigen::Vector3d attach(0.0, 0.0, d);
    std::vector<int> counts;
    for (const double mass : {1.0, 4.536, 20.0, 100.0}) {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d(0.0, 0.0, -g);
        model.bodies.push_back(free_body("payload", mass, solid_sphere_inertia(mass, 0.05)));
        Rope rope = single_segment(top, 0, (top - attach).norm() - (mass * g / 1e6), 1e6, 0.01);
        rope.to_point = attach;
        static_cast<void>(mechsim::engine::add_rope(model, rope, top, attach));
        MultibodyProvider provider(model);
        State state = rest(provider);
        const StaticStartResult result = provider.static_start(state);
        const auto pose = provider.body_states(state.q, state.v).at(0);
        const Eigen::Vector3d axis = pose.orientation * Eigen::Vector3d::UnitZ();
        const double tilt = std::atan2(axis.head<2>().norm(), axis.z());
        std::printf("payload %g kg: %d solves, relative residual %.3e, x %.15g m, tilt %.3e rad\n", mass,
                    result.iterations, result.relative_residual, pose.position.x(), tilt);
        REQUIRE(std::abs(pose.position.x() - 0.2) <= 2.1e-9);
        REQUIRE(std::abs(pose.position.y()) <= 2.1e-9);
        REQUIRE(tilt <= 2e-8);
        REQUIRE(result.relative_residual <= mechsim::engine::static_start_tolerance);
        std::size_t entry = result.residuals.size();
        while (entry > 0 && result.residuals[entry - 1] <= 1e-3) {
            --entry;
        }
        std::size_t inside = entry;
        while (inside < result.residuals.size() && result.residuals[inside] > 1e-9) {
            ++inside;
        }
        REQUIRE(inside < result.residuals.size());
        const int local = static_cast<int>(inside - entry) + 1;
        std::printf("  solves from the last residual above 1e-3 into 1e-9: %d\n", local);
        REQUIRE(local <= 3);
        counts.push_back(local);
    }
    REQUIRE(*std::max_element(counts.begin(), counts.end()) - *std::min_element(counts.begin(), counts.end()) <= 2);
}

TEST_CASE("static_start: the converged point does not depend on the regularisation's path", "[ENG-054]") {
    // H / s^2 only regularises the iterate; the fixed point r + J^T lambda = 0 holds for every s. Two starts of the
    // pendulum rod on opposite sides of the bottom (0.3 rad and -2.5 rad) take different step sequences, the first
    // through the K-only fallback above the horizontal, and land on the same angle: each within 1e-9 rad of -pi / 2
    // (the pendulum test's bound), so within 2e-9 rad of each other.
    std::vector<double> angles;
    for (const double start : {0.3, -2.5}) {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d(0.0, -g, 0.0);
        model.bodies.push_back(rod("rod", -1, Eigen::Vector3d::Zero(), 1.0, 1.0));
        MultibodyProvider provider(model);
        State state = rest(provider);
        state.q[0] = start;
        const StaticStartResult result = provider.static_start(state);
        std::printf("pendulum from %g rad: %d solves, angle %.15g\n", start, result.iterations, state.q[0]);
        REQUIRE(std::abs(state.q[0] + std::acos(0.0)) <= 1e-9);
        angles.push_back(state.q[0]);
    }
    REQUIRE(std::abs(angles[0] - angles[1]) <= 2e-9);
}

TEST_CASE("static_start: a coordinate free of force is set aside and ends exactly at its start", "[ENG-054]") {
    // A sprung slider (k = 100 N/m, 2 kg, gravity -z) beside a rod on a revolute about z, its center on the joint's
    // plane: gravity along the axis gives no torque about it, no spring and no drive act, so nothing acts on the
    // shaft and nothing can arise (its row of the difference tangent is zero to the difference noise,
    // 64 eps F / d). The rule (ENG-054): it is set aside for the whole solve and ends == its start, 0.4 rad, while
    // the slider settles at -m g / k to 1e-9.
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
    model.bodies.push_back(rod("shaft", -1, Eigen::Vector3d(1.0, 0.0, 0.0), 0.3, 0.5));
    MultibodyProvider provider(model);
    State state = rest(provider);
    state.q[1] = 0.4;
    const StaticStartResult result = provider.static_start(state);
    REQUIRE(result.frozen.size() == 1);
    REQUIRE(result.frozen[0] == 1);
    REQUIRE(state.q[1] == 0.4);
    REQUIRE(close(state.q[0], -2.0 * g / 100.0, rel));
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
    const MultibodyModel alone = model;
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
