#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numbers>
#include <string>
#include <vector>

#include "carried_helpers.hpp"
#include "contact_helpers.hpp"
#include "mechsim/engine/contact.hpp"
#include "mechsim/engine/engine_error.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/lumped_beam.hpp"
#include "mechsim/engine/multibody_provider.hpp"
#include "mechsim/engine/rope.hpp"
#include "mechsim/engine/static_start.hpp"
#include "mechsim/engine/transmission.hpp"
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

TEST_CASE("static_start: a load on a rope too stiff for the tangent's difference is found", "[ENG-054][ENG-047]") {
    // Brief M9-P1, the reader's wire. A boom on a revolute about y with a spring K, its tip 10 degrees below level, and
    // from it eight segments of a rope at their rest length with a bob at the end. A segment stretches by (M g) l / EA
    // = 3.2e-6 m, less than the 6.06e-6 m the tangent is differenced over, so its difference straddles slack and taut.
    // The boom sinks and its tip moves sideways, so the whole rope has to follow. Static state by hand: with the boom
    // turned by q, K q = g (m x_c(q) + (M + m_r) x_t(q)), x(q) = x cos q + z sin q the lever of a point (x, z) of the
    // boom (its own mass at x_c, the whole rope's below or on its tip x_t), the bob plumb below the tip, and segment k
    // of N pulls with (M + (N - k - 1/2) m_r / N) g. A residual within 1e-9 of the scale is a turn and a pull within
    // 1e-9 of theirs: the row's tolerance.
    const double stiffness = 1000.0;
    const double load = 1.5;
    const double per_length = 0.0177;
    const double rest_length = 0.3;
    const int segments = 8;
    const Eigen::Vector3d tip(0.4 * std::cos(std::numbers::pi / 18.0), 0.0, -0.4 * std::sin(std::numbers::pi / 18.0));
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -g);
    Body boom;
    boom.name = "boom";
    boom.joint.type = JointType::Revolute;
    boom.joint.axis = Eigen::Vector3d::UnitY();
    boom.joint.stiffness = Eigen::VectorXd::Constant(1, stiffness);
    boom.mass = 0.2;
    boom.com = 0.5 * tip;
    boom.inertia = 1e-3 * Eigen::Matrix3d::Identity();
    model.bodies.push_back(boom);
    const Eigen::Vector3d end = tip - Eigen::Vector3d(0.0, 0.0, rest_length);
    const Eigen::Index bob = add_bob(model, end, load);
    Rope rope = single_segment(tip, bob, rest_length, 170e3, per_length);
    rope.from_body = 0;
    rope.segments = segments;
    static_cast<void>(mechsim::engine::add_rope(model, rope, tip, end));
    MultibodyProvider provider(model);
    State state = rest(provider);
    const StaticStartResult result = provider.static_start(state);
    std::printf("stiff rope: %d solves, residual %.3e of the scale, noise %.3e\n", result.iterations,
                result.relative_residual, result.noise);
    const double rope_mass = per_length * rest_length;
    const auto lever = [](const Eigen::Vector3d& point, double q) {
        return (point.x() * std::cos(q)) + (point.z() * std::sin(q));
    };
    double turn = 0.0;
    for (int n = 0; n < 60; ++n) {
        turn = g * ((boom.mass * lever(boom.com, turn)) + ((load + rope_mass) * lever(tip, turn))) / stiffness;
    }
    REQUIRE(close(state.q[0], turn, rel));
    const std::vector<double> tension = provider.rope_states(state.q, state.v).at(0).tension;
    REQUIRE(tension.size() == segments);
    for (int k = 0; k < segments; ++k) {
        const double hung = load + (rope_mass * (segments - k - 0.5) / segments);
        REQUIRE(close(tension.at(static_cast<std::size_t>(k)), hung * g, rel));
    }
    REQUIRE(std::abs(end.x() + state.q[provider.position_offset(bob)] - lever(tip, turn)) <= rel * rest_length);
    REQUIRE(result.relative_residual <= rel);
    // The rope starts at its rest length, so the first solve's noise is of the segments' 4.5e6 N/m; this one is that of
    // the second, which holds each iterate's taut set: the differences' round-off, eps EA N / L0 / d = 2e-4 N/m, a few
    // tens of times over for the chain's sums.
    REQUIRE(result.noise < 1.0);
}

TEST_CASE("static_start: a load on a rope that is slack at the start is an error that says so", "[ENG-054][ENG-047]") {
    // A ball of 0.5 kg, 1.4 m below the hold and 0.09 m beside it, so 1.4029 m from it, on a rope of eight segments,
    // 1.45 m long: nothing holds it at the start pose, where the rope would a few cm lower, and the solve does not get
    // there. Of a rope of 1.4 m, taut from the start, the words are not said.
    const double mass = 0.5;
    const Eigen::Vector3d top(0.0, 0.0, 1.4);
    const Eigen::Vector3d end(0.09, 0.0, 0.0);
    for (const double rest_length : {1.45, 1.4}) {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d(0.0, 0.0, -g);
        model.bodies.push_back(free_body("ball", mass, solid_sphere_inertia(mass, 0.05)));
        model.bodies.back().joint.position = end;
        Rope rope = single_segment(top, 0, rest_length, 170e3, 0.01);
        rope.name = "hoist";
        rope.segments = 8;
        static_cast<void>(mechsim::engine::add_rope(model, rope, top, end));
        MultibodyProvider provider(model);
        State state = rest(provider);
        std::string cause;
        try {
            static_cast<void>(provider.static_start(state));
        } catch (const SolverNonConvergenceError& error) {
            cause = error.cause();
        }
        std::printf("  rope of %g m: %s\n", rest_length, cause.c_str());
        const bool said =
            cause.find(
                "no stiffness, support or limit holds it at the start pose; rope 'hoist', "
                "1.450e+00 m long, is slack there with its ends 1.403e+00 m apart (ENG-054)") != std::string::npos;
        CHECK(said == (rest_length > 1.41));
        CHECK((cause.find("slack there") != std::string::npos) == said);
    }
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
    REQUIRE(result.neutral.size() == 1);
    REQUIRE(result.neutral[0] == 1);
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

namespace {

// A 1 kg rod hanging plumb from a revolute about world x: its joint frame turned a half turn about x, its mass centre
// 0.5 m along the body z, so the centre lies straight below the axis (gravity -z). In exact arithmetic the gravity
// torque is zero; the half turn's quaternion has w = cos(pi / 2) = 6.1e-17, so the centre's world y and the evaluated
// torque are round-off, not zero. Its gravity scale M = m g d = 4.905 N m, d = 0.5 m, equal to its gravity stiffness
// k_g = m g d at the bottom.
Body plumb_rod(Eigen::Index parent) {
    Body body = rod("rod", parent, Eigen::Vector3d::Zero(), 1.0, 1.0);
    body.joint.axis = Eigen::Vector3d::UnitX();
    body.joint.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(std::numbers::pi, Eigen::Vector3d::UnitX()));
    body.com = Eigen::Vector3d(0.0, 0.0, 0.5);
    return body;
}

constexpr double plumb_moment = g * 1.0 * 0.5;

double round_off_limit() {
    return mechsim::engine::static_start_round_off * std::numeric_limits<double>::epsilon();
}

}  // namespace

TEST_CASE("static_start: a pendulum hanging plumb, an exact equilibrium with round-off torques, is static at once",
          "[ENG-054]") {
    // ENG-054 (brief M5-E17b, the arm hanging without a payload): the start pose's applied torque is round-off of the
    // gravity scale M, at most 1e4 eps M (2.2e-12 M), so nothing acts (the round-off test, static_start.hpp (a)): no
    // solve, the pose unchanged, v = 0. Before, that round-off was the scale itself and the relative residual could not
    // fall below order 1.
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -g);
    model.bodies.push_back(plumb_rod(-1));
    MultibodyProvider provider(model);
    State state = rest(provider);
    state.v[0] = 0.25;
    mechsim::engine::DynamicsTerms start;
    provider.evaluate(0.0, state.q, Eigen::VectorXd::Zero(1), start);
    std::printf("plumb rod: start torque %.3e N m (force %.3e), round-off limit %.3e N m\n", start.bias[0],
                start.force[0], round_off_limit() * plumb_moment);
    REQUIRE(start.bias[0] != 0.0);
    REQUIRE(std::abs(start.bias[0]) <= round_off_limit() * plumb_moment);
    const Eigen::VectorXd before = state.q;
    const StaticStartResult result = provider.static_start(state);
    std::printf("plumb rod: %d solves, gravity scales %.15g N, %.15g N m\n", result.iterations, result.weight_scale,
                result.moment_scale);
    REQUIRE(close(result.moment_scale, plumb_moment, 1e-12));
    REQUIRE(result.weight_scale == 0.0);
    REQUIRE(result.iterations == 0);
    REQUIRE(result.coordinate == -1);
    REQUIRE(state.q == before);
    REQUIRE(state.v[0] == 0.0);
}

TEST_CASE("static_start: a plumb pendulum on a loaded slider takes its floor and stays plumb", "[ENG-054]") {
    // The plumb rod on a prismatic slider along z (2 kg, k = 100 N/m at rest at 0): the slider's force (m + m_rod) g =
    // 29.43 N is real, the rod's torque round-off, so the rotational kind's scale is its floor 1e-4 M (static_start.hpp
    // (b)), the translational kind's its own. The slider settles at -(m + m_rod) g / k to the 1e-9 tolerance; the rod's
    // residual is within 1e-9 of 1e-4 M, so its angle within 1e-13 M / k_g = 1e-13 rad of plumb (k_g = M here).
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
    model.bodies.push_back(plumb_rod(0));
    MultibodyProvider provider(model);
    State state = rest(provider);
    const StaticStartResult result = provider.static_start(state);
    const double tolerance = mechsim::engine::static_start_tolerance;
    std::printf(
        "plumb rod on a slider: %d solves, scales %.15g N, %.15g N m (gravity %.15g N, %.15g N m), slider "
        "%.15g m, rod %.3e rad\n",
        result.iterations, result.force_scale, result.torque_scale, result.weight_scale, result.moment_scale,
        state.q[0], state.q[1]);
    REQUIRE(close(result.weight_scale, 3.0 * g, 1e-12));
    REQUIRE(close(result.force_scale, 3.0 * g, 1e-12));
    REQUIRE(close(result.moment_scale, plumb_moment, 1e-12));
    REQUIRE(result.torque_scale == mechsim::engine::static_start_gravity_floor * result.moment_scale);
    REQUIRE(result.relative_residual <= tolerance);
    REQUIRE(close(state.q[0], -3.0 * g / 100.0, rel));
    REQUIRE(std::abs(state.q[1]) <= tolerance * mechsim::engine::static_start_gravity_floor);
}

TEST_CASE("static_start: a small real torque on a plumb pendulum is solved above the round-off limit and left below",
          "[ENG-054]") {
    // A torque tau about the plumb rod's axis: the rod settles where m g d sin(theta) = tau. tau = 1e-9 N m lies above
    // the round-off limit 2.2e-12 M = 1.1e-11 N m and below the floor 1e-4 M: it is solved against the floor, its
    // residual within 1e-9 of 1e-4 M, so theta within 1e-13 M / k_g = 1e-13 rad of asin(tau / M) = 2.04e-10 rad.
    // tau = 1e-12 N m lies below the limit: nothing acts, no solve, theta stays 0 (its true offset 2.0e-13 rad, within
    // the limit's 2.2e-12 M / k_g).
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -g);
    model.bodies.push_back(plumb_rod(-1));
    for (const double tau : {1e-9, 1e-12}) {
        MultibodyProvider provider(model);
        State state = rest(provider);
        provider.set_generalized_forces(Eigen::VectorXd::Constant(1, tau));
        const StaticStartResult result = provider.static_start(state);
        const double target = std::asin(tau / plumb_moment);
        std::printf("plumb rod under %g N m: %d solves, theta %.6e rad against %.6e, scale %.6e N m\n", tau,
                    result.iterations, state.q[0], target, result.torque_scale);
        if (tau > round_off_limit() * plumb_moment) {
            REQUIRE(result.iterations >= 1);
            REQUIRE(result.torque_scale == mechsim::engine::static_start_gravity_floor * result.moment_scale);
            REQUIRE(std::abs(state.q[0] - target) <=
                    mechsim::engine::static_start_tolerance * mechsim::engine::static_start_gravity_floor);
        } else {
            REQUIRE(result.iterations == 0);
            REQUIRE(state.q[0] == 0.0);
            REQUIRE(std::abs(target) <= round_off_limit());
        }
    }
}

// ===== Neutrality in the constrained tangent (brief M4-E11f) =============

TEST_CASE("static_start: a link hanging plumb from a sprung boom settles where the unrequested run does", "[ENG-054]") {
    // Oracle 3 (brief M4-E11f, the review's probe). Boom: a 1 kg, 0.5 m rod on a revolute about z at the origin,
    // spring 500 N m/rad about 0, damping 0.05 N m s/rad; link: the same rod on an unsprung revolute at the boom tip,
    // its joint frame turned -90 deg about z so q = 0 hangs along -y, damping 0.0452; gravity -y; both start at 0. The
    // link has no spring of its own but gravity's stiffness m g L / 2 = 2.4525 N m/rad, so it is not neutral and is
    // solved with the boom. Static state: the link plumb (its absolute angle -pi / 2, so q_link = -theta), the boom at
    // 500 theta = -g (0.25 + 0.5) cos(theta) (its own weight at 0.25 m, the link's at the tip, the plumb link carrying
    // no moment): theta = -0.0147134 rad, solved below by fixed-point iteration to round-off. Bound: the residual is
    // within 1e-9 of the torque scale (the boom's start bias 7.3575 N m), and the smaller eigenvalue of the static
    // stiffness [[500 + 2.4525, 2.4525], [2.4525, 2.4525]] is above 2.43 N m/rad, so each angle lies within
    // 1e-9 x 7.3575 / 2.43 = 3.0e-9 rad of the closed form; asserted at 1e-8. The unrequested run (no static start)
    // is stepped until both speeds are below 1e-12 rad/s ("settled": it then sits at its own static state within
    // 1e-12 x the step's damping over its stiffness, far below 1e-6), and the static start lands within 1e-6 rad of
    // it (the brief's bound). At most 12 solves (Newton from the start's residual of order 1e-2 of the scale: the
    // brief's count).
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, -g, 0.0);
    Body boom = rod("boom", -1, Eigen::Vector3d::Zero(), 0.5, 1.0);
    boom.joint.stiffness = Eigen::VectorXd::Constant(1, 500.0);
    boom.joint.damping = Eigen::VectorXd::Constant(1, 0.05);
    boom.joint.rest = Eigen::VectorXd::Zero(1);
    model.bodies.push_back(boom);
    Body link = rod("link", 0, Eigen::Vector3d(0.5, 0.0, 0.0), 0.5, 1.0);
    link.joint.orientation = Eigen::Quaterniond(0.7071067811865476, 0.0, 0.0, -0.7071067811865476);
    link.joint.damping = Eigen::VectorXd::Constant(1, 0.04520785330006282);
    model.bodies.push_back(link);
    double theta = 0.0;
    for (int k = 0; k < 50; ++k) {
        theta = -g * 0.75 * std::cos(theta) / 500.0;
    }
    MultibodyProvider provider(model);
    State state = rest(provider);
    const StaticStartResult result = provider.static_start(state);
    std::printf("boom and link: %d solves, residual %.3e of the scale, boom %.15g link %.15g, closed form %.15g\n",
                result.iterations, result.relative_residual, state.q[0], state.q[1], theta);
    for (const double value : result.residuals) {
        std::printf("  residual %.3e\n", value);
    }
    REQUIRE(result.iterations <= 12);
    REQUIRE(std::abs(state.q[0] - theta) <= 1e-8);
    REQUIRE(std::abs(state.q[1] + theta) <= 1e-8);

    MultibodyProvider control(model);
    State free = rest(control);
    SemiImplicitEuler integrator{StepConfig{}};
    int steps = 0;
    while (steps < 2000000) {
        control.step(integrator, free);
        ++steps;
        if (steps > 1000 && free.v.cwiseAbs().maxCoeff() < 1e-12) {
            break;
        }
    }
    std::printf("  unrequested run: %d steps, speed %.3e, boom %.15g link %.15g\n", steps, free.v.cwiseAbs().maxCoeff(),
                free.q[0], free.q[1]);
    REQUIRE(free.v.cwiseAbs().maxCoeff() < 1e-12);
    REQUIRE(std::abs(state.q[0] - free.q[0]) <= 1e-6);
    REQUIRE(std::abs(state.q[1] - free.q[1]) <= 1e-6);
}

TEST_CASE("static_start: a free shaft under a constant torque is unsupported, named with its units", "[ENG-054]") {
    // Oracle 4, first half. A rod on a revolute about z, gravity along -z (no torque about the axis whatever the
    // angle), a generalized torque 0.3 N m applied: its row of the tangent is zero (no motion changes its force), so it
    // is a neutral direction, loaded: the regularised step turns it at a constant residual until the cap, and the error
    // names the shaft as unsupported, in N m, the state unchanged.
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -g);
    model.bodies.push_back(rod("shaft", -1, Eigen::Vector3d::Zero(), 0.4, 0.5));
    MultibodyProvider provider(model);
    State state = rest(provider);
    const State before = state;
    provider.set_generalized_forces(Eigen::VectorXd::Constant(1, 0.3));
    bool raised = false;
    try {
        static_cast<void>(provider.static_start(state));
    } catch (const SolverNonConvergenceError& error) {
        raised = true;
        const std::string& cause = error.cause();
        std::printf("  %s\n", cause.c_str());
        CHECK(cause.find("body 0 (shaft)") != std::string::npos);
        CHECK(cause.find("unsupported") != std::string::npos);
        CHECK(cause.find("3.000e-01 N m applied") != std::string::npos);
        CHECK(cause.find("N m/rad") != std::string::npos);
    }
    REQUIRE(raised);
    REQUIRE(state.q == before.q);
}

TEST_CASE("static_start: a coordinate with no force at the start that is loaded through another's motion is solved",
          "[ENG-054]") {
    // Oracle 4, second half. A boom on a revolute about x (spring k = 10 N m/rad about 0), 1 kg with its center at
    // y = 0.2 m, gravity -z; on it a spinner, a 0.5 kg, 0.4 m rod on a revolute about the boom's z axis at (0, 0, 0.1),
    // along +x at the start. At the start gravity lies along the spinner's axis: no torque on it and no stiffness of
    // its own (the rule of brief M4-E11e set it aside and then refused it), but tilting the boom by beta gives it the
    // torque -m_s g r cos(theta) sin(beta) (r = 0.2 m its center), a coupling of -m_s g r = -0.981 N m/rad in its row
    // of the tangent: not neutral, solved. Potential V = k beta^2 / 2 + g [0.2 sin(beta) + 0.5 (0.2 sin(theta)
    // sin(beta)
    // + 0.1 cos(beta))]: the boom tilts its mass down (beta < 0), dV/dtheta = 0.1 g cos(theta) sin(beta) puts the
    // spinner at theta = +pi / 2 (downhill, d2V/dtheta2 = -0.1 g sin(beta) > 0 there), and
    // k beta = -g (0.3 cos(beta) - 0.05 sin(beta)), solved by fixed-point iteration. Bounds: the residual is within
    // 1e-9 of the torque scale 0.2 g + 0.05 g = 2.4525 N m (the boom's start bias); the spinner's stiffness at the
    // static state is 0.1 g |sin(beta)| (0.24 N m/rad at beta = -0.25) and the boom's above k = 10, so the spinner
    // within 1e-9 x 2.4525 / 0.24 = 1.0e-8 rad and the boom within 2.5e-10 rad; asserted at 2e-8 and 1e-9.
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -g);
    Body boom;
    boom.name = "boom";
    boom.parent = -1;
    boom.joint.type = JointType::Revolute;
    boom.joint.axis = Eigen::Vector3d::UnitX();
    boom.joint.stiffness = Eigen::VectorXd::Constant(1, 10.0);
    boom.joint.rest = Eigen::VectorXd::Zero(1);
    boom.mass = 1.0;
    boom.com = Eigen::Vector3d(0.0, 0.2, 0.0);
    boom.inertia = 1e-2 * Eigen::Matrix3d::Identity();
    model.bodies.push_back(boom);
    model.bodies.push_back(rod("spinner", 0, Eigen::Vector3d(0.0, 0.0, 0.1), 0.4, 0.5));
    double beta = 0.0;
    for (int k = 0; k < 200; ++k) {
        beta = -g * (0.3 * std::cos(beta) - 0.05 * std::sin(beta)) / 10.0;
    }
    MultibodyProvider provider(model);
    State state = rest(provider);
    const StaticStartResult result = provider.static_start(state);
    std::printf("spinner: %d solves, residual %.3e, boom %.15g (closed form %.15g), spinner %.15g\n", result.iterations,
                result.relative_residual, state.q[0], beta, state.q[1]);
    REQUIRE(std::abs(state.q[0] - beta) <= 1e-9);
    REQUIRE(std::abs(state.q[1] - std::acos(0.0)) <= 2e-8);
}

TEST_CASE("static_start: an unloaded neutral direction that is a combination takes no step along it",
          "[ENG-054][ENG-051]") {
    // A carriage (2 kg, prismatic along x) behind a belt (radius n = 0.02 m, k_b = 1e5 N/m) from an undriven shaft
    // (both on the world), and a pendulum (0.5 m, 1 kg rod) on a revolute under the carriage, gravity -y, started 0.3
    // rad from plumb. The belt's tangent k_b [[n^2, -n], [-n, 1]] on (theta_s, x) has the rigid direction
    // u = (1, n) / sqrt(1 + n^2) in its null space, and nothing acts along it (gravity is across x): an unloaded
    // neutral direction, a combination of two coordinates, coupled to the pendulum through H (the carriage carries
    // it). The rule promises zero motion along u, not that each coordinate ends == its start: every step's component
    // along u is the round-off of the eigenvectors' orthogonality, a few eps times |dq| (|dq| below 1 per step, at
    // most 400 steps: below 1e-12 in all), asserted at 1e-12. The belt then ends unstretched to the residual
    // (k_b |n dtheta - dx| within 1e-9 of the scale m g L / 2 cos(0.3) ... read as the force scale), so both
    // coordinates end within round-off of their start; the pendulum hangs plumb to 1e-9 rad (its stiffness m g L / 2 =
    // 2.4525 N m/rad, the scale's own). Without the rule the regularisation's H / s^2 coupling slides the pair along u
    // by the pendulum's reaction over its iterations.
    const double n = 0.02;
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, -g, 0.0);
    Body shaft;
    shaft.name = "shaft";
    shaft.parent = -1;
    shaft.joint.type = JointType::Revolute;
    shaft.joint.axis = Eigen::Vector3d::UnitZ();
    shaft.mass = 1.0;
    shaft.inertia = 1e-4 * Eigen::Matrix3d::Identity();
    model.bodies.push_back(shaft);
    Body carriage;
    carriage.name = "carriage";
    carriage.parent = -1;
    carriage.joint.type = JointType::Prismatic;
    carriage.joint.axis = Eigen::Vector3d::UnitX();
    carriage.mass = 2.0;
    carriage.inertia = 1e-3 * Eigen::Matrix3d::Identity();
    model.bodies.push_back(carriage);
    model.bodies.push_back(rod("pendulum", 1, Eigen::Vector3d::Zero(), 0.5, 1.0));
    mechsim::engine::Transmission belt;
    belt.input_body = 0;
    belt.output_body = 1;
    belt.ratio = n;
    belt.stiffness = 1e5;
    belt.damping = 10.0;
    model.transmissions.push_back(belt);
    MultibodyProvider provider(model);
    State state = rest(provider);
    state.q[2] = 0.3 - std::acos(0.0);
    const State before = state;
    const StaticStartResult result = provider.static_start(state);
    const double shaft_move = state.q[0] - before.q[0];
    const double carriage_move = state.q[1] - before.q[1];
    const double along = (shaft_move + (n * carriage_move)) / std::sqrt(1.0 + (n * n));
    std::printf(
        "combination: %d solves, neutral directions %d, shaft %.3e rad, carriage %.3e m, along u %.3e, "
        "pendulum %.15g\n",
        result.iterations, result.neutral_directions, shaft_move, carriage_move, along, state.q[2]);
    REQUIRE(result.neutral_directions >= 1);
    REQUIRE(std::abs(along) <= 1e-12);
    REQUIRE(std::abs(1e5 * ((n * shaft_move) - carriage_move)) <= 1e-9 * result.force_scale);
    REQUIRE(std::abs(state.q[2] + std::acos(0.0)) <= 1e-9);
}

TEST_CASE("static_start: a soft direction above the noise but below sqrt(eps) of its block's norm is solved",
          "[ENG-054][ENG-051]") {
    // Brief M4-E11g item 1. A shaft (revolute about z, inertia 1e-4 kg m^2, spring k_s = 1e-3 N m/rad about 0) drives
    // a carriage (prismatic along x, 1e-3 kg, no spring) through a belt (n = 0.05 m, k_b = 1e6 N/m), started at
    // theta = 0.1 rad with the belt unstretched (x = n theta). K = [[k_b n^2 + k_s, -k_b n], [-k_b n, k_b]] is one
    // block; its soft direction (1, n) has sigma = det / trace ~ k_s / (1 + n^2) = 9.975e-4 N m/rad, above the noise
    // (the belt's round-off, eps k_b d / d ~ 1e-8, asserted below sigma) and below sqrt(eps) |K| = 1.49e-8 x 1.0025e6
    // = 1.49e-2, the resolution of an eigen-decomposition of K K^T. It is loaded (k_s theta = 1e-4 N m), so it must not
    // be neutral: it takes the Newton step to theta = x = 0. Solves: one at s = 0.1 s, then at s = 1e3 s each solve
    // leaves m_u / (m_u + s^2 k_u) ~ 5.5e-4 / 500 = 1.1e-6 of the residual, so 1e-4 reaches the 1e-13 x 1e-4 target in
    // 3; at most 6 asserted. Bound: a residual b with |b_i| <= 1e-9 x 1e-4 (the scale, the shaft's start torque) leaves
    // d = K^-1 b, K^-1 =
    // [[1 / k_s, n / k_s], [n / k_s, n^2 / k_s + 1 / k_b]], so |theta| <= (1 + n) 1e-13 / k_s = 1.05e-10 rad and
    // |x| <= (n + n^2 + k_s / k_b) 1e-13 / k_s = 5.25e-12 m.
    const double n = 0.05;
    const double k_s = 1e-3;
    const double k_b = 1e6;
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -g);
    Body shaft;
    shaft.name = "shaft";
    shaft.parent = -1;
    shaft.joint.type = JointType::Revolute;
    shaft.joint.axis = Eigen::Vector3d::UnitZ();
    shaft.joint.stiffness = Eigen::VectorXd::Constant(1, k_s);
    shaft.joint.rest = Eigen::VectorXd::Zero(1);
    shaft.mass = 1e-3;
    shaft.inertia = 1e-4 * Eigen::Matrix3d::Identity();
    model.bodies.push_back(shaft);
    Body carriage;
    carriage.name = "carriage";
    carriage.parent = -1;
    carriage.joint.type = JointType::Prismatic;
    carriage.joint.axis = Eigen::Vector3d::UnitX();
    carriage.mass = 1e-3;
    carriage.inertia = 1e-6 * Eigen::Matrix3d::Identity();
    model.bodies.push_back(carriage);
    mechsim::engine::Transmission belt;
    belt.input_body = 0;
    belt.output_body = 1;
    belt.ratio = n;
    belt.stiffness = k_b;
    belt.damping = 1.0;
    model.transmissions.push_back(belt);
    MultibodyProvider provider(model);
    State state = rest(provider);
    state.q[0] = 0.1;
    state.q[1] = n * 0.1;
    const double soft = k_s * k_b / ((k_b * n * n) + k_s + k_b);
    const double frobenius = std::sqrt(std::pow((k_b * n * n) + k_s, 2) + (2.0 * std::pow(k_b * n, 2)) + (k_b * k_b));
    const double resolution = std::sqrt(2.220446049250313e-16) * frobenius;
    const StaticStartResult result = provider.static_start(state);
    std::printf("soft direction: %d solves, noise %.3e, sigma %.4e, resolution %.3e, theta %.3e, x %.3e, neutral %d\n",
                result.iterations, result.noise, soft, resolution, state.q[0], state.q[1], result.neutral_directions);
    REQUIRE(result.noise < soft);
    REQUIRE(soft < resolution);
    REQUIRE(result.neutral_directions == 0);
    REQUIRE(result.iterations <= 6);
    REQUIRE(std::abs(state.q[0]) <= 1.05e-10);
    REQUIRE(std::abs(state.q[1]) <= 5.25e-12);
}

namespace {

// The gantry's topology in small (brief M4-E11f, oracle 1), gravity -y: a clamped steel bar along x (8 segments)
// carrying the x carriage (3 kg, prismatic along x at x = 0.35 m on the world, a carried joint: the member sees the
// carriage, ENG-052); an undriven x shaft behind a belt to it; on the x carriage the y carriage (2 kg, prismatic along
// z) behind a belt from an undriven y shaft; on the y carriage the lift (1 kg, prismatic along y) behind a belt from a
// lift shaft whose drive (a spring about 0) is set by the caller; a free payload hung 0.45 m below the lift on a
// 4-segment rope whose rest length is its start length less the payload's stretch. Each carriage carries a strut
// (a rod on a revolute) pinned to the carriage by a point constraint, so a loop constraint names both carriage bodies
// (the rule of brief M4-E11e then kept them in the solve).
struct SmallGantry {
    MultibodyModel model;
    Eigen::Index x_carriage = -1;
    Eigen::Index x_shaft = -1;
    Eigen::Index y_carriage = -1;
    Eigen::Index y_shaft = -1;
    Eigen::Index lift = -1;
    Eigen::Index lift_shaft = -1;
    double hung = 0.0;  // kg the lift belt holds: lift, rope and payload
};

Eigen::Index push(MultibodyModel& model, const Body& body) {
    model.bodies.push_back(body);
    return static_cast<Eigen::Index>(model.bodies.size()) - 1;
}

Body shaft_body(const std::string& name, Eigen::Index parent, const Eigen::Vector3d& position) {
    Body shaft;
    shaft.name = name;
    shaft.parent = parent;
    shaft.joint.type = JointType::Revolute;
    shaft.joint.position = position;
    shaft.joint.axis = Eigen::Vector3d::UnitZ();
    shaft.mass = 0.5;
    shaft.inertia = 1e-4 * Eigen::Matrix3d::Identity();
    return shaft;
}

Body slider_body(const std::string& name, Eigen::Index parent, const Eigen::Vector3d& position,
                 const Eigen::Vector3d& axis, double mass) {
    Body body;
    body.name = name;
    body.parent = parent;
    body.joint.type = JointType::Prismatic;
    body.joint.position = position;
    body.joint.axis = axis;
    body.mass = mass;
    body.inertia = 1e-3 * Eigen::Matrix3d::Identity();
    return body;
}

void belt_between(MultibodyModel& model, Eigen::Index shaft, Eigen::Index carriage) {
    mechsim::engine::Transmission belt;
    belt.input_body = shaft;
    belt.output_body = carriage;
    belt.ratio = 0.0064;
    belt.stiffness = 1e5;
    belt.damping = 20.0;
    belt.efficiency = 0.95;
    belt.back_efficiency = 0.95;
    model.transmissions.push_back(belt);
}

void strut_on(MultibodyModel& model, Eigen::Index carriage, const std::string& name) {
    const Eigen::Index strut = push(model, rod(name, carriage, Eigen::Vector3d(0.0, 0.05, 0.0), 0.1, 0.05));
    mechsim::engine::LoopConstraint pin;
    pin.type = mechsim::engine::ConstraintType::Point;
    pin.body_a = carriage;
    pin.point_a = Eigen::Vector3d(0.1, 0.05, 0.0);
    pin.body_b = strut;
    pin.point_b = Eigen::Vector3d(0.1, 0.0, 0.0);
    model.constraints.push_back(pin);
}

SmallGantry small_gantry(double payload_mass) {
    using mechsim::engine::BeamEnds;
    SmallGantry out;
    const mechsim::engine::test::CarriedRig rig =
        mechsim::engine::test::carried_rig(BeamEnds::Clamped, 8, 3.0, 0.0, true);
    out.model = rig.model;
    out.x_carriage = rig.carriage;
    Body& carriage = out.model.bodies[static_cast<std::size_t>(out.x_carriage)];
    carriage.name = "x_carriage";
    carriage.mass = 3.0;
    carriage.joint.position = Eigen::Vector3d(0.35, 0.0, 0.0);
    out.x_shaft = push(out.model, shaft_body("x_shaft", -1, Eigen::Vector3d(0.0, 0.3, 0.0)));
    belt_between(out.model, out.x_shaft, out.x_carriage);
    strut_on(out.model, out.x_carriage, "x_strut");
    out.y_carriage = push(out.model, slider_body("y_carriage", out.x_carriage, Eigen::Vector3d(0.0, 0.2, 0.0),
                                                 Eigen::Vector3d::UnitZ(), 2.0));
    out.y_shaft = push(out.model, shaft_body("y_shaft", out.x_carriage, Eigen::Vector3d(0.0, 0.3, 0.0)));
    belt_between(out.model, out.y_shaft, out.y_carriage);
    strut_on(out.model, out.y_carriage, "y_strut");
    out.lift =
        push(out.model, slider_body("lift", out.y_carriage, Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitY(), 1.0));
    out.lift_shaft = push(out.model, shaft_body("lift_shaft", out.y_carriage, Eigen::Vector3d(0.0, 0.1, 0.0)));
    belt_between(out.model, out.lift_shaft, out.lift);
    Body payload = free_body("payload", payload_mass, solid_sphere_inertia(payload_mass, 0.05));
    payload.joint.position = Eigen::Vector3d(0.35, -0.3, 0.0);
    const Eigen::Index load = push(out.model, payload);
    const double rigidity = 1e5;
    const double per_length = 0.01;
    const Eigen::Vector3d top(0.35, 0.2, 0.0);
    const Eigen::Vector3d bottom(0.35, -0.25, 0.0);
    Rope rope;
    rope.from_body = out.lift;
    rope.to_body = load;
    rope.to_point = Eigen::Vector3d(0.0, 0.05, 0.0);
    rope.segments = 4;
    rope.axial_rigidity = rigidity;
    rope.damping = 5.0;
    rope.mass_per_length = per_length;
    rope.rest_length = (top - bottom).norm() - (payload_mass * g / rigidity);
    static_cast<void>(mechsim::engine::add_rope(out.model, rope, top, bottom));
    out.hung = 1.0 + payload_mass + (per_length * rope.rest_length);
    return out;
}

}  // namespace

TEST_CASE("static_start: undriven axes of a small gantry stay exactly at their start across the payload range",
          "[ENG-054][ENG-052][ENG-047]") {
    // Oracle 1 (brief M4-E11f) in small. Nothing acts along x on the x carriage or along z on the y carriage at any
    // pose of this model's static residual (gravity is along -y, the rope hangs plumb at the start and stays plumb, the
    // carried pair is one-way), so the x and y blocks of the constrained tangent (each axis, its belt, its shaft, and
    // what moves with them) have no residual and no step drives them: they take no step at all, and the axes and the
    // undriven shafts end == their start, the x and y belts' forces exactly 0 (each within 1e-9 N asserted). The lift
    // belt then carries the lift, the rope and the payload, (1 + M + mu L0) g, to 1e-9 relative (the residual within
    // 1e-9 of the scale, the largest applied force, a linear chain of springs). The solve is Newton on the loaded
    // blocks (the member, the lift, the rope), at most 25 solves at every payload (the brief's count).
    for (const double payload : {1.0, 4.536, 5.216, 6.0, 7.0, 10.0, 20.0}) {
        const SmallGantry gantry = small_gantry(payload);
        MultibodyProvider provider(gantry.model);
        provider.set_joint_drive(gantry.lift_shaft, 0, 0.0, 20.0, 0.1);
        State state = rest(provider);
        const State before = state;
        const StaticStartResult result = provider.static_start(state);
        const auto belts = provider.transmission_states(state.q, state.v);
        std::printf(
            "small gantry %g kg: %d solves, %d evaluations, residual %.3e of the scale, noise %.3e, x belt "
            "%.3e N, y belt %.3e N, lift belt %.15g N\n",
            payload, result.iterations, result.evaluations, result.relative_residual, result.noise, belts[0].force,
            belts[1].force, belts[2].force);
        for (const Eigen::Index body : {gantry.x_carriage, gantry.x_shaft, gantry.y_carriage, gantry.y_shaft}) {
            const Eigen::Index at = provider.position_offset(body);
            REQUIRE(state.q[at] == before.q[at]);
        }
        REQUIRE(std::abs(belts[0].force) <= 1e-9);
        REQUIRE(std::abs(belts[1].force) <= 1e-9);
        REQUIRE(close(std::abs(belts[2].force), gantry.hung * g, rel));
        REQUIRE(result.iterations <= 25);
    }
}
