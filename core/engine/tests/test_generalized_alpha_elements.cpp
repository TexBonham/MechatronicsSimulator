#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <limits>
#include <cstdio>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

#include "carried_helpers.hpp"
#include "contact_helpers.hpp"
#include "energy_helpers.hpp"
#include "mechsim/engine/drag.hpp"
#include "mechsim/engine/engine_error.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/multibody_provider.hpp"
#include "mechsim/engine/rope.hpp"
#include "mechsim/engine/transmission.hpp"
#include "rope_helpers.hpp"

using namespace mechsim::engine;
using namespace mechsim::engine::test;

// Second-order tier, the elements of brief M4-E12b2 (ENG-055, ADR 0017): air drag (Part A), ropes (Part B), E10's
// loss torque (Part C), carried joints (Part D). Tolerances in docs/spec/eng.md, Second-order tier, oracles U20 on;
// h = 1 ms, rho_inf 0.5 unless stated.

namespace {

constexpr double h = 1e-3;
constexpr double g = mechsim::engine::test::gravity;
constexpr double air = 1.2;

StepConfig tier_config(double step = h) {
    StepConfig config;
    config.h = step;
    config.scheme = IntegratorScheme::GeneralizedAlpha;
    return config;
}

StepConfig default_config(double step = h) {
    StepConfig config;
    config.h = step;
    return config;
}

// A free sphere-shaped body (mass m, inertia of a solid sphere of radius 0.1 m) with the given drag, at height z0.
MultibodyModel drag_body(double mass, const Drag& drag, double g_down, double z0) {
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -g_down);
    model.air_density = air;
    Body body = free_body("ball", mass, solid_sphere_inertia(mass, 0.1));
    body.drag = drag;
    body.joint.position = Eigen::Vector3d(0.0, 0.0, z0);
    model.bodies.push_back(body);
    return model;
}

// T + V_g of every body plus each attached rope segment's spring (EA / l)(d - l)^2 / 2 while d > l, l = rest / N with
// the rope's current rest length (a snapped last segment carries nothing).
double rope_energy(const MultibodyProvider& provider, const State& state, const std::vector<double>& rest) {
    const MultibodyModel& model = provider.model();
    const std::vector<BodyOutput> bodies = provider.body_states(state.q, state.v);
    double energy = 0.0;
    for (std::size_t b = 0; b < bodies.size(); ++b) {
        const Body& body = model.bodies[b];
        const BodyOutput& out = bodies[b];
        const Eigen::Vector3d omega = out.spatial_velocity.head<3>();
        const Eigen::Matrix3d r = out.orientation.toRotationMatrix();
        energy += (0.5 * body.mass * point_velocity(out, body.com).squaredNorm()) +
                  (0.5 * omega.dot(r * body.inertia * r.transpose() * omega)) -
                  (body.mass * model.gravity.dot(body_point(out, body.com)));
    }
    for (std::size_t i = 0; i < model.ropes.size(); ++i) {
        const Rope& rope = model.ropes[i];
        std::vector<Eigen::Vector3d> points;
        if (rope.from_body < 0) {
            points.push_back(rope.from_point);
        } else {
            points.push_back(body_point(bodies[static_cast<std::size_t>(rope.from_body)], rope.from_point));
        }
        for (const Eigen::Index node : rope.nodes) {
            points.push_back(body_point(bodies[static_cast<std::size_t>(node)], Eigen::Vector3d::Zero()));
        }
        points.push_back(body_point(bodies[static_cast<std::size_t>(rope.to_body)], rope.to_point));
        const double l = rest[i] / rope.segments;
        const double k = rope.axial_rigidity / l;
        for (int s = 0; s < rope.segments; ++s) {
            if (s == rope.segments - 1 && !provider.rope_attached(static_cast<Eigen::Index>(i))) {
                continue;
            }
            const double stretch = (points[static_cast<std::size_t>(s) + 1] - points[static_cast<std::size_t>(s)]).norm() - l;
            if (stretch > 0.0) {
                energy += 0.5 * k * stretch * stretch;
            }
        }
    }
    return energy;
}

// A 1 kg load on a Translation joint hung from a world anchor 2 m up by a rope of rest length 1 m (N segments, mass
// per length 0.01 kg/m unless given, undamped unless given), released with the rope slack by `drop` (nodes straight
// along the shortened line), axial x = omega_axial h, omega_axial^2 = EA / (L M).
MultibodyModel rope_drop(int segments, double x, double drop, double mass_per_length = 0.01, double damping = 0.0) {
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -g);
    const Eigen::Vector3d anchor(0.0, 0.0, 2.0);
    const Eigen::Vector3d load = anchor - Eigen::Vector3d(0.0, 0.0, 1.0 - drop);
    const Eigen::Index bob = add_bob(model, load, 1.0);
    Rope rope;
    rope.from_body = -1;
    rope.from_point = anchor;
    rope.to_body = bob;
    rope.segments = segments;
    rope.axial_rigidity = (x / h) * (x / h);
    rope.mass_per_length = mass_per_length;
    rope.damping = damping;
    rope.rest_length = 1.0;
    static_cast<void>(add_rope(model, rope, anchor, load));
    return model;
}

// The stretch d - l of segment s of rope 0 at the state (l = rest / N).
double segment_stretch(const MultibodyProvider& provider, const State& state, Eigen::Index segment) {
    const Rope& rope = provider.model().ropes[0];
    const std::vector<BodyOutput> bodies = provider.body_states(state.q, state.v);
    const auto point = [&](Eigen::Index i) {
        if (i == 0) {
            return rope.from_point;
        }
        if (i == rope.segments) {
            return body_point(bodies[static_cast<std::size_t>(rope.to_body)], rope.to_point);
        }
        return body_point(bodies[static_cast<std::size_t>(rope.nodes[static_cast<std::size_t>(i - 1)])],
                          Eigen::Vector3d::Zero());
    };
    return (point(segment + 1) - point(segment)).norm() - (rope.rest_length / rope.segments);
}

// One run of a rope case on the tier until it ends: the step it ended at (-1: it did not), the error's time and cause,
// the state it left (unchanged by the failed step) and the largest rise of the energy above E_0 before it.
struct TierRopeRun {
    int failed_at = -1;
    double time = 0.0;
    std::string cause;
    State state;
    double e0 = 0.0;
    double rise = 0.0;
};

TierRopeRun run_rope_on_tier(const MultibodyModel& model, double vx, int steps) {
    MultibodyProvider provider(model);
    const std::unique_ptr<Integrator> tier = make_integrator(tier_config(), provider);
    TierRopeRun run;
    run.state = State{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
    run.state.v[provider.velocity_offset(model.ropes[0].to_body)] = vx;
    const std::vector<double> rest{1.0};
    run.e0 = rope_energy(provider, run.state, rest);
    for (int n = 0; n < steps; ++n) {
        try {
            provider.step(*tier, run.state);
        } catch (const InvalidConfigError& error) {
            run.failed_at = n;
            run.time = error.time();
            run.cause = error.cause();
            return run;
        }
        run.rise = std::max(run.rise, rope_energy(provider, run.state, rest) - run.e0);
    }
    return run;
}

State free_start(const MultibodyProvider& provider, const Eigen::Vector3d& velocity) {
    State state{Eigen::VectorXd::Zero(provider.position_size()), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
    state.q[3] = 1.0;
    state.v.tail<3>() = velocity;
    return state;
}

}  // namespace

// ===== Part A: air drag ====================================================

TEST_CASE("tier drag A1: a sphere dropped from rest reaches its terminal speed", "[ENG-053][ENG-055]") {
    // m v' = m g - c v^2, c = rho C_d A / 2: v(t) = v_t tanh(g t / v_t), v_t = sqrt(m g / c) = sqrt(2 m g / (rho
    // C_d A)). After 10 v_t / g, tanh(10) = 1 - 4.1e-9 of v_t. The tier's fixed point is the law's balance: the residual
    // holds the exact drag at both evaluation points, so a = 0 needs F(v) = m g exactly, v = v_t; the 1e-6 relative
    // bound (spec) leaves the scheme's transient decay (spectral radius below 1 for the linearised drag, x = 2 c v_t h /
    // m = 1.9e-3) its full 10 v_t / g.
    const double m = 0.1;
    Drag drag;
    drag.shape = DragShape::Sphere;
    drag.coefficient = 0.47;
    drag.radius = 0.1;
    MultibodyProvider provider(drag_body(m, drag, g, 0.0));
    const double area = std::numbers::pi * 0.01;
    const double terminal = std::sqrt(2.0 * m * g / (air * drag.coefficient * area));
    const double horizon = 10.0 * terminal / g;
    const auto steps = static_cast<int>(std::ceil(horizon / h));
    const std::unique_ptr<Integrator> tier = make_integrator(tier_config(), provider);
    State state = free_start(provider, Eigen::Vector3d::Zero());
    for (int n = 0; n < steps; ++n) {
        provider.step(*tier, state);
    }
    const double speed = -state.v[5];
    const double expected = terminal * std::tanh(g * state.t / terminal);
    std::printf("A1 v_t %.12f m/s after %.4f s: tier %.12f, closed form %.12f, relative %.3e\n", terminal, state.t, speed,
                expected, (speed - expected) / terminal);
    CHECK(std::abs(speed - expected) <= 1e-6 * terminal);
}

TEST_CASE("tier drag A2: a horizontal throw in zero gravity converges at second order", "[ENG-053][ENG-055]") {
    // m v' = -k v^2, k = rho C_d A / 2 = 0.1 kg/m (C_d 1, A 1/6 m^2), v_0 = 10 m/s, m = 1 kg: v(t) = v_0 / (1 + k v_0 t /
    // m), x(t) = (m / k) ln(1 + k v_0 t / m). Second order: each halving of h divides the error by 4; the spec's 3.5
    // allows the next term. The default tier's velocity is exact for drag alone (drag.hpp (2): the secant step), its
    // position is semi-implicit Euler's, first order: the tenth is asserted on the position at 1 ms.
    const double m = 1.0;
    const double v0 = 10.0;
    const double k = 0.1;
    Drag drag;
    drag.shape = DragShape::Area;
    drag.coefficient = 1.0;
    drag.area = 2.0 * k / air;
    const double t_end = 1.0;
    const double x_exact = (m / k) * std::log(1.0 + (k * v0 * t_end / m));
    const double v_exact = v0 / (1.0 + (k * v0 * t_end / m));
    const auto run = [&](const StepConfig& config) {
        MultibodyProvider provider(drag_body(m, drag, 0.0, 0.0));
        const std::unique_ptr<Integrator> integrator = make_integrator(config, provider);
        State state = free_start(provider, Eigen::Vector3d(v0, 0.0, 0.0));
        double rise = 0.0;
        double energy = mechanical_energy(provider, state);
        const auto steps = static_cast<int>(std::lround(t_end / config.h));
        for (int n = 0; n < steps; ++n) {
            provider.step(*integrator, state);
            const double next = mechanical_energy(provider, state);
            rise = std::max(rise, next - energy);
            energy = next;
        }
        return std::array<double, 3>{std::abs(state.q[0] - x_exact), std::abs(state.v[3] - v_exact), rise};
    };
    std::vector<std::array<double, 3>> errors;
    for (const double step : {h, h / 2.0, h / 4.0}) {
        errors.push_back(run(tier_config(step)));
    }
    const std::array<double, 3> euler = run(default_config());
    std::printf(
        "A2 tier position error %.4e %.4e %.4e m, velocity %.4e %.4e %.4e m/s; default tier at 1 ms %.4e m, "
        "%.3e m/s\n",
        errors[0][0], errors[1][0], errors[2][0], errors[0][1], errors[1][1], errors[2][1], euler[0], euler[1]);
    std::printf(
        "A2 (U21) position ratios %.4f %.4f, velocity ratios %.4f %.4f (bound 3.5); 1 ms position %.3e of the "
        "default tier's (bound 0.1); largest per-step energy rise %.3e %.3e %.3e J against 1e-12 E_0 = %.3e J\n",
        errors[0][0] / errors[1][0], errors[1][0] / errors[2][0], errors[0][1] / errors[1][1],
        errors[1][1] / errors[2][1], errors[0][0] / euler[0], errors[0][2], errors[1][2], errors[2][2],
        1e-12 * 0.5 * m * v0 * v0);
    for (std::size_t i = 1; i < errors.size(); ++i) {
        CHECK(errors[i - 1][0] / errors[i][0] >= 3.5);
        CHECK(errors[i - 1][1] / errors[i][1] >= 3.5);
    }
    CHECK(errors[0][0] <= 0.1 * euler[0]);
    // A3 on the throw: kinetic energy only, drag only removes it (rise 0 to round-off of E_0 = 50 J).
    for (const std::array<double, 3>& e : errors) {
        CHECK(e[2] <= 1e-12 * 0.5 * m * v0 * v0);
    }
}

TEST_CASE("tier drag A3: drag only removes energy on a fall", "[ENG-053][ENG-055]") {
    // Gravity alone is integrated exactly by the tier (a constant force: Newmark with a_n = a_{n+1}); drag's work over
    // a step is negative, so the per-step change of T + V never rises above round-off: 1e-12 of E_0 (spec).
    const double m = 0.1;
    Drag drag;
    drag.shape = DragShape::Sphere;
    drag.coefficient = 0.47;
    drag.radius = 0.1;
    MultibodyProvider provider(drag_body(m, drag, g, 100.0));
    const std::unique_ptr<Integrator> tier = make_integrator(tier_config(), provider);
    State state = free_start(provider, Eigen::Vector3d(2.0, -1.0, 3.0));
    const double e0 = mechanical_energy(provider, state);
    double energy = e0;
    double rise = -1.0;
    for (int n = 0; n < 3000; ++n) {
        provider.step(*tier, state);
        const double next = mechanical_energy(provider, state);
        rise = std::max(rise, next - energy);
        energy = next;
    }
    std::printf("A3 E_0 %.6f J, largest per-step change %.3e J, E after 3 s %.6f J\n", e0, rise, energy);
    CHECK(rise <= 1e-12 * e0);
    CHECK(energy < e0);
}

// ===== Part B: ropes =======================================================

TEST_CASE("tier rope B1: a rope segment changing class ends the run on the tier, named (ADR 0017's rule)",
          "[ENG-047][ENG-055]") {
    // Brief M4-E12b2-fix, B1: an oblique slack-to-taut transition blew up on the tier without an error (N 8, EA 1e6,
    // 1 cm slack, 0.5 m/s across: 2.0e12 J from E_0 10.17 J). The axial mode of a light node is unresolved (x of order
    // 100), the tier damps it by rho_inf 0.5 a step with alternating sign, so segments change class step after step,
    // and a node that turns within a step lengthens its segment by |Delta_perp|^2 / (2 d) beyond any linearisation at
    // the start (a row's frozen direction, the smooth class's tangent); backward Euler's 1 / (1 + x^2) removes that on
    // the default tier, the tier's 0.5 does not. Not fixed within the brief: ADR 0017's own rule holds instead, rope-
    // transition cases stay on the default tier. Asserted on the tier: the free fall before the first taut step is
    // exact (rise above E_0 at most 1e-9 of E_0, ADR item 7's bound, met up to the error), then the run ends with
    // InvalidConfigError at the step whose end set differs from its start, its time that step's start (the state left
    // unchanged), its cause naming rope 0 and a segment slack there, "from slack to taut". The default tier runs each
    // case to its end (printed for the report; ENG-047's rule, no bound asserted here).
    struct Case {
        int segments;
        double x;
        double drop;
        double vx;
        double mass_per_length;
        double damping;
        int steps;
    };
    std::vector<Case> cases;
    for (const int segments : {1, Rope::default_segments}) {
        for (const double x : {0.1, 1.0, 10.0, 100.0}) {
            for (const double drop : {1e-4, 1e-2, 0.1}) {
                cases.push_back(Case{segments, x, drop, 0.0, 0.01, 0.0, 500});
            }
        }
    }
    // The oblique cases (EA 1e6 is x = 1 at 1 ms for L 1 m, M 1 kg): 1 cm slack at 0.05 and 0.5 m/s across, 5 cm at
    // 2 m/s, and a damped rope (N 4, 0.05 kg/m, 2000 N s/m), 2 s each.
    cases.push_back(Case{Rope::default_segments, 1.0, 0.01, 0.05, 0.01, 0.0, 2000});
    cases.push_back(Case{Rope::default_segments, 1.0, 0.01, 0.5, 0.01, 0.0, 2000});
    cases.push_back(Case{Rope::default_segments, 1.0, 0.05, 2.0, 0.01, 0.0, 2000});
    cases.push_back(Case{4, 1.0, 0.01, 0.5, 0.05, 2000.0, 2000});
    for (const Case& c : cases) {
        const MultibodyModel model = rope_drop(c.segments, c.x, c.drop, c.mass_per_length, c.damping);
        const TierRopeRun run = run_rope_on_tier(model, c.vx, c.steps);
        CAPTURE(c.segments, c.x, c.drop, c.vx, c.damping, run.cause);
        REQUIRE(run.failed_at > 0);
        CHECK(run.time == run.state.t);
        CHECK(run.rise <= 1e-9 * run.e0);
        const std::string named = "rope 0 segment ";
        const std::size_t at = run.cause.find(named);
        REQUIRE(at != std::string::npos);
        const Eigen::Index segment = std::stol(run.cause.substr(at + named.size()));
        const MultibodyProvider shape(model);
        CHECK(segment_stretch(shape, run.state, segment) < 0.0);
        CHECK(run.cause.find("from slack to taut") != std::string::npos);

        MultibodyProvider reference(model);
        const std::unique_ptr<Integrator> fallback = make_integrator(default_config(), reference);
        State state{reference.neutral_positions(), Eigen::VectorXd::Zero(reference.velocity_size()), 0.0};
        state.v[reference.velocity_offset(model.ropes[0].to_body)] = c.vx;
        const std::vector<double> rest{1.0};
        const double e0 = rope_energy(reference, state, rest);
        double rise = 0.0;
        int first_taut = -1;
        for (int n = 0; n < c.steps; ++n) {
            reference.step(*fallback, state);
            rise = std::max(rise, rope_energy(reference, state, rest) - e0);
            if (first_taut < 0 && reference.outputs().ropes[0].max_tension > 0.0) {
                first_taut = n;
            }
        }
        std::printf("B1 N %d x %g drop %g m vx %g m/s damping %g: tier ends at step %d (t %.3f s, rope 0 segment %ld, "
                    "rise before %.3e of E_0); default tier first taut at step %d, rise above E_0 %.3e of E_0 over %d "
                    "steps\n",
                    c.segments, c.x, c.drop, c.vx, c.damping, run.failed_at, run.time, static_cast<long>(segment),
                    run.rise / run.e0, first_taut, rise / e0, c.steps);
    }
}

TEST_CASE("tier rope B4: a snap mid-swing ends the run at the remnant's recoil; a winch on a taut rope runs on",
          "[ENG-034][ENG-047][ENG-055]") {
    // ADR 0017 Mid-run changes: a and lambda are carried through the snap (no restart) and through a winch's
    // rest-length change. After the snap the bob flies free (gravity alone: exact on the tier) and the remnant chain,
    // released from its tension, recoils: its segments go from taut to slack, a rope transition the tier does not carry
    // (B1, brief M4-E12b2-fix), so the run ends with InvalidConfigError naming rope 0 and a segment taut at the failed
    // step's start, "from taut to slack". Up to it the energy after the snap never exceeds that at the snap step's end
    // (the released bob counted, the snapped segment's spring gone with it): round-off 1e-9 of E.
    mechsim::engine::test::RopePendulum p = mechsim::engine::test::rope_pendulum(4, 1.0, 0.01, 0.3, 0.0);
    p.model.ropes[0].breaking_tension = 1.05 * g * (p.bob_mass + p.rope_mass);
    MultibodyProvider provider(p.model);
    GeneralizedAlpha tier(tier_config());
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
    const std::vector<double> rest{1.0};
    double before = rope_energy(provider, state, rest);
    int snapped_at = -1;
    int failed_at = -1;
    std::string cause;
    double largest = 0.0;
    for (int n = 0; n < 1500; ++n) {
        StepHealth health;
        try {
            health = provider.step(tier, state);
        } catch (const InvalidConfigError& error) {
            failed_at = n;
            cause = error.cause();
            CHECK(error.time() == state.t);
            break;
        }
        CHECK(health.scheme_restarts == 0);
        const double energy = rope_energy(provider, state, rest);
        if (snapped_at < 0 && !provider.rope_attached(0)) {
            snapped_at = n;
            before = energy;
            continue;
        }
        if (snapped_at >= 0) {
            largest = std::max(largest, energy - before);
        }
    }
    std::printf("B4 snap at step %d (t %.3f s), the run ends at step %d (%s): energy rise after the snap %.3e J on %.6f "
                "J; starts %d\n",
                snapped_at, 0.001 * snapped_at, failed_at, cause.c_str(), largest, before, tier.starts());
    REQUIRE(snapped_at > 0);
    REQUIRE(failed_at > snapped_at);
    CAPTURE(cause);
    const std::string named = "rope 0 segment ";
    const std::size_t at = cause.find(named);
    REQUIRE(at != std::string::npos);
    const Eigen::Index segment = std::stol(cause.substr(at + named.size()));
    CHECK(segment < p.model.ropes[0].segments - 1);
    CHECK(segment_stretch(provider, state, segment) >= 0.0);
    CHECK(cause.find("from taut to slack") != std::string::npos);
    CHECK(largest <= 1e-9 * std::abs(before));
    CHECK(tier.starts() == 1);
    CHECK(tier.restarts() == 0);

    // A winch's rest-length change on a taut rope runs on (a and lambda carried, no restart) while every segment stays
    // taut: paying out 2e-6 m at 0.4 s, below the smallest stretch along the swing (the turning points' tension (M +
    // m_r) g cos 0.3 = 9.4 N over EA 1e6 N on 1 m: 9.4e-6 m; the sudden change at most doubles its own 2e-6 m in the
    // axial response). Paying out 5 cm at once slackens the rope and the load falls: its return to taut is a class
    // change, so that run ends with the error, "from slack to taut", after the payout.
    for (const double payout : {2e-6, 0.05}) {
        const mechsim::engine::test::RopePendulum winch = mechsim::engine::test::rope_pendulum(4, 1.0, 0.01, 0.3, 0.0);
        MultibodyProvider paid(winch.model);
        GeneralizedAlpha second(tier_config());
        State swing{paid.neutral_positions(), Eigen::VectorXd::Zero(paid.velocity_size()), 0.0};
        int ended = -1;
        std::string why;
        for (int n = 0; n < 1000; ++n) {
            if (n == 400) {
                paid.set_rope_rest_length(0, 1.0 + payout);
            }
            StepHealth health;
            try {
                health = paid.step(second, swing);
            } catch (const InvalidConfigError& error) {
                ended = n;
                why = error.cause();
                break;
            }
            CHECK(health.scheme_restarts == 0);
        }
        std::printf("B4 winch paying out %g m at 0.4 s: %s at step %d\n", payout, why.c_str(), ended);
        CHECK(second.starts() == 1);
        if (payout < 1e-3) {
            CHECK(ended < 0);
            CHECK(paid.outputs().ropes[0].rest_length == 1.0 + payout);
            CHECK(paid.outputs().ropes[0].load_end_tension > 0.0);
        } else {
            CHECK(ended > 400);
            CHECK(why.find("from slack to taut") != std::string::npos);
        }
    }
}

TEST_CASE("tier rope B5: a rope case twice is bit-identical", "[ENG-047][ENG-055]") {
    // The taut pendulum swing (carried on the tier) 300 steps twice, and B1's chain at x 10, 1e-2 m twice up to the
    // error that ends it (the same step, the same state).
    std::vector<State> runs;
    for (int run = 0; run < 2; ++run) {
        const mechsim::engine::test::RopePendulum swing = mechsim::engine::test::rope_pendulum(4, 1.0, 0.05, 0.3, 0.0);
        MultibodyProvider provider(swing.model);
        GeneralizedAlpha tier(tier_config());
        State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
        for (int n = 0; n < 300; ++n) {
            provider.step(tier, state);
        }
        runs.push_back(state);
    }
    std::printf("B5 (U27) swing twice: largest difference q %.3e, v %.3e (bound: 0, bit-identical)\n",
                (runs[0].q - runs[1].q).cwiseAbs().maxCoeff(), (runs[0].v - runs[1].v).cwiseAbs().maxCoeff());
    CHECK(runs[0].q == runs[1].q);
    CHECK(runs[0].v == runs[1].v);
    CHECK(runs[0].t == runs[1].t);
    const TierRopeRun first = run_rope_on_tier(rope_drop(Rope::default_segments, 10.0, 1e-2), 0.0, 300);
    const TierRopeRun second = run_rope_on_tier(rope_drop(Rope::default_segments, 10.0, 1e-2), 0.0, 300);
    std::printf("B5 (U27) chain twice: failed at steps %d and %d, causes equal %d, states equal %d\n", first.failed_at,
                second.failed_at, static_cast<int>(first.cause == second.cause),
                static_cast<int>(first.state.q == second.state.q && first.state.v == second.state.v));
    REQUIRE(first.failed_at > 0);
    CHECK(first.failed_at == second.failed_at);
    CHECK(first.cause == second.cause);
    CHECK(first.state.q == second.state.q);
    CHECK(first.state.v == second.state.v);
}

// ===== U37: a taut-throughout rope within the elastic class =================

namespace {

// U37's chain (docs/spec/eng.md, Second-order tier, Elements of brief M4-E12b2): rope_drop's 1 kg load under 1 m of
// rope (N 8, 0.01 kg/m, undamped) at its static length L = 1 + g (M + m_r / 2) / EA (the mean tension's stretch,
// rope_pendulum's form; the nodes evenly spaced along it, so the axial mode starts a little excited), the load at (vx,
// 0, vz). Stepped on the tier at the step given for `steps`; the run ends at the first error.
struct U37Run {
    int completed = 0;
    std::string cause;
    double e0 = 0.0;
    double rise = -std::numeric_limits<double>::infinity();
    double first_rise = 0.0;
    double step_rise = -std::numeric_limits<double>::infinity();
    int iterations = 0;
    int most_iterations = 0;
};

U37Run run_u37(double axial, double step, double vx, double vz, int steps) {
    const double x = std::sqrt(axial) * h;
    const double stretch = g * (1.0 + 0.5 * 0.01) / axial;
    const MultibodyModel model = rope_drop(Rope::default_segments, x, -stretch);
    MultibodyProvider provider(model);
    const std::unique_ptr<Integrator> tier = make_integrator(tier_config(step), provider);
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
    const Eigen::Index load = provider.velocity_offset(model.ropes[0].to_body);
    state.v[load] = vx;
    state.v[load + 2] = vz;
    const std::vector<double> rest{1.0};
    U37Run run;
    run.e0 = rope_energy(provider, state, rest);
    double previous = run.e0;
    for (int n = 0; n < steps; ++n) {
        try {
            const StepHealth health = provider.step(*tier, state);
            run.iterations += health.smooth_iterations;
            run.most_iterations = std::max(run.most_iterations, health.smooth_iterations);
        } catch (const InvalidConfigError& error) {
            run.cause = error.cause();
            return run;
        }
        REQUIRE(state.q.allFinite());
        const double energy = rope_energy(provider, state, rest);
        const double rise = energy - run.e0;
        run.rise = std::max(run.rise, rise);
        if (n == 0) {
            run.first_rise = rise;
        } else {
            run.step_rise = std::max(run.step_rise, energy - previous);
        }
        previous = energy;
        ++run.completed;
    }
    return run;
}

}  // namespace

TEST_CASE("tier rope U37: a taut swinging rope with its axial mode excited stays within the elastic class",
          "[ENG-047][ENG-055]") {
    // ENG-055 U37 (round 7 ruling 21's default, brief M5-E17): N 8, EA 1e6, at its static stretch, 0.5 m/s across
    // and 5 mm/s along, undamped, 2 s. The rope's segments stay taut throughout, so the tier carries the run and the
    // elastic class applies: the energy T + V_g + sum (EA / l)(d - l)^2 / 2 never rises above E_0 by more than 1e-9 of
    // E_0 (ADR 0017's elastic class bounds the rise against E_0, not step to step). The energy is not monotone: the
    // first step (the start rule's a) sheds more than any later single step regains, and the largest single-step rise
    // after it is printed (the E17 review: 1.09e-7, 2.7e-8 and 4.6e-9 of E_0 at 1, 0.5 and 0.25 ms).
    // Before the iteration: 6.5e-7 of E_0 at 1 ms (the smooth class's one linearisation missed the stretch of a node
    // turning within the step, |Delta_perp|^2 / (2 d)). Asserted at 1 ms (the row); 0.5 and 0.25 ms printed.
    for (const double step : {1e-3, 5e-4, 2.5e-4}) {
        const int steps = static_cast<int>(std::lround(2.0 / step));
        const U37Run run = run_u37(1e6, step, 0.5, 0.005, steps);
        std::printf("U37 h %.2e s: %d of %d steps, largest E - E_0 %.3e J = %.3e of E_0 (E_0 %.6f J; bound 1e-9), "
                    "step 0 %.3e of E_0, largest single-step rise after it %.3e of E_0, smooth iterations %d (most "
                    "in a step %d); error: '%s'\n",
                    step, run.completed, steps, run.rise, run.rise / run.e0, run.e0, run.first_rise / run.e0,
                    run.step_rise / run.e0, run.iterations, run.most_iterations, run.cause.c_str());
        CAPTURE(step, run.cause);
        REQUIRE(run.completed == steps);
        CHECK(run.iterations > 0);
        if (step == 1e-3) {
            CHECK(run.rise <= 1e-9 * run.e0);
        }
    }
}

TEST_CASE("tier rope U37 snatch: the EA 1e7 step-0 case stays within the row and ends by name",
          "[ENG-047][ENG-055]") {
    // ENG-055 U37's second case: N 8, EA 1e7 at its static stretch, the load at 2 m/s across. Before the iteration
    // step 0 committed +0.18 to +0.24 J (1.5 to 2.0 percent of E_0) with every segment taut at both ends and step 1
    // ended the run (taut to slack). With the iterated smooth step, step 0 converges (no divergence) and its rise is
    // within the row's 1e-9 of E_0; every later step either keeps the run within it or ends it with
    // InvalidConfigError naming rope 0 (a class change or the iteration cap), never a non-finite state.
    const U37Run run = run_u37(1e7, h, 2.0, 0.0, 200);
    std::printf("U37 snatch EA 1e7, 2 m/s: %d steps before the end, step 0 E - E_0 %.3e J = %.3e of E_0, largest "
                "%.3e of E_0 (largest E - E_0), smooth iterations %d (most in a step %d); ended: %s\n",
                run.completed, run.first_rise, run.first_rise / run.e0, run.rise / run.e0, run.iterations,
                run.most_iterations, run.cause.c_str());
    CAPTURE(run.cause);
    REQUIRE(run.completed >= 1);
    CHECK(run.first_rise <= 1e-9 * run.e0);
    CHECK(run.rise <= 1e-9 * run.e0);
    if (run.completed < 200) {
        CHECK(run.cause.find("rope 0") != std::string::npos);
    }
}

TEST_CASE("tier rope U37 cap: a smooth step that does not converge within the cap ends the run by name",
          "[ENG-055][ENG-025]") {
    // ENG-055 (invariant 7, the E17 review's F1): the iterated smooth step's cap is the provider's iteration cap
    // (MultibodyConfig::iteration_cap). The snatch's step 0 (U37's second case) needs more than 3 iterations at the
    // default cap (checked here, so the cap of 3 is below what the step needs): with the cap at 3 the step throws
    // InvalidConfigError naming rope 0 and the cap, at the step's start time, the change and the scale in scientific
    // notation, and the state is left as it was (no partial step committed).
    const double axial = 1e7;
    const double x = std::sqrt(axial) * h;
    const double stretch = g * (1.0 + 0.5 * 0.01) / axial;
    const MultibodyModel model = rope_drop(Rope::default_segments, x, -stretch);
    const auto start = [&](const MultibodyProvider& provider) {
        State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
        state.v[provider.velocity_offset(model.ropes[0].to_body)] = 2.0;
        return state;
    };

    MultibodyProvider reference(model);
    const std::unique_ptr<Integrator> reference_tier = make_integrator(tier_config(h), reference);
    State converged = start(reference);
    const StepHealth health = reference.step(*reference_tier, converged);
    std::printf("U37 cap: the snatch's step 0 at the default cap %d takes %d smooth iterations\n",
                MultibodyConfig::default_iteration_cap, health.smooth_iterations);
    REQUIRE(health.smooth_iterations > 3);

    MultibodyConfig config;
    config.iteration_cap = 3;
    MultibodyProvider provider(model, config);
    const std::unique_ptr<Integrator> tier = make_integrator(tier_config(h), provider);
    State state = start(provider);
    const State before = state;
    std::string cause;
    double time = -1.0;
    try {
        static_cast<void>(provider.step(*tier, state));
    } catch (const InvalidConfigError& error) {
        cause = error.cause();
        time = error.time();
    }
    std::printf("U37 cap 3: '%s'\n", cause.c_str());
    CHECK(cause.find("rope 0") != std::string::npos);
    CHECK(cause.find("did not converge within 3 iterations") != std::string::npos);
    CHECK(time == 0.0);
    const std::string change = "change of da ";
    const std::size_t at = cause.find(change);
    REQUIRE(at != std::string::npos);
    const std::string number = cause.substr(at + change.size(), cause.find(' ', at + change.size()) - at -
                                                                    change.size());
    CAPTURE(number);
    CHECK(number.find('e') != std::string::npos);
    CHECK(std::isfinite(std::stod(number)));
    CHECK(std::stod(number) > 0.0);
    CHECK(state.t == before.t);
    CHECK(state.q == before.q);
    CHECK(state.v == before.v);
}

// ===== Oracle 8: the default tier's bit identity ===========================

TEST_CASE("tier oracle 8: the default tier is bit-identical with the tier's elements compiled in", "[ENG-055]") {
    // ADR 0017 reference oracle 8 (invariant 6): 1000 state vectors of fixtures with a rope (and its drag and a body's
    // drag), a lossy transmission and a carried joint, stepped through make_integrator(backward_euler, provider)
    // against SemiImplicitEuler constructed directly: the configuration path selects the default tier unchanged and
    // the tier's code beside it does not touch it, so every state is equal bit for bit. One binary cannot see a
    // default-tier change a diff makes; that cross-commit check is done at review (spec, U28).
    std::vector<MultibodyModel> models;
    mechsim::engine::test::RopePendulum rope = mechsim::engine::test::rope_pendulum(4, 1.0, 0.01, 0.3, 0.0);
    rope.model.air_density = air;
    rope.model.ropes[0].drag_coefficient = 1.2;
    rope.model.ropes[0].diameter = 0.01;
    rope.model.bodies[static_cast<std::size_t>(rope.bob)].drag.shape = DragShape::Sphere;
    rope.model.bodies[static_cast<std::size_t>(rope.bob)].drag.coefficient = 0.47;
    rope.model.bodies[static_cast<std::size_t>(rope.bob)].drag.radius = 0.05;
    models.push_back(rope.model);
    MultibodyModel belt;
    belt.gravity = Eigen::Vector3d(0.0, 0.0, -g);
    Body shaft;
    shaft.name = "shaft";
    shaft.joint.type = JointType::Revolute;
    shaft.mass = 0.1;
    shaft.inertia = 1e-4 * Eigen::Matrix3d::Identity();
    belt.bodies.push_back(shaft);
    Body carriage;
    carriage.name = "carriage";
    carriage.joint.type = JointType::Prismatic;
    carriage.joint.axis = Eigen::Vector3d::UnitZ();
    carriage.mass = 1.0;
    belt.bodies.push_back(carriage);
    Transmission lossy;
    lossy.input_body = 0;
    lossy.output_body = 1;
    lossy.ratio = 0.01;
    lossy.efficiency = 0.9;
    lossy.back_efficiency = 0.8;
    belt.transmissions.push_back(lossy);
    models.push_back(belt);
    models.push_back(mechsim::engine::test::carried_rig(BeamEnds::Cantilever, 8, 1.0, 0.5, true).model);
    for (std::size_t i = 0; i < models.size(); ++i) {
        MultibodyProvider a(models[i]);
        MultibodyProvider b(models[i]);
        SemiImplicitEuler direct{StepConfig{}};
        const std::unique_ptr<Integrator> configured = make_integrator(StepConfig{}, b);
        State left{a.neutral_positions(), Eigen::VectorXd::Zero(a.velocity_size()), 0.0};
        State right = left;
        bool equal = true;
        int compared = 0;
        for (int n = 0; n < 1000 && equal; ++n) {
            a.step(direct, left);
            b.step(*configured, right);
            equal = left.q == right.q && left.v == right.v && left.t == right.t;
            ++compared;
        }
        std::printf("oracle 8 (U28) fixture %zu: %d states compared, all bit-identical %d (bound: 1000 of 1000)\n", i,
                    compared, static_cast<int>(equal));
        CAPTURE(i);
        CHECK(equal);
        CHECK(left.q.allFinite());
    }
}
