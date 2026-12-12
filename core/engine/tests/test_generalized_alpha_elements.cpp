#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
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
MultibodyModel drag_body(double mass, const Drag& drag, double gravity, double z0) {
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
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

// A 1 kg load on a Translation joint hung from a world anchor 2 m up by an undamped rope of rest length 1 m (mass
// ratio 0.01, N segments), released at rest with the rope slack by `drop` (nodes straight along the shortened line),
// axial x = omega_axial h, omega_axial^2 = EA / (L M).
MultibodyModel rope_drop(int segments, double x, double drop) {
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
    rope.mass_per_length = 0.01;
    rope.rest_length = 1.0;
    static_cast<void>(add_rope(model, rope, anchor, load));
    return model;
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
    std::printf("A2 tier position error %.4e %.4e %.4e m, velocity %.4e %.4e %.4e m/s; default tier at 1 ms %.4e m, "
                "%.3e m/s\n",
                errors[0][0], errors[1][0], errors[2][0], errors[0][1], errors[1][1], errors[2][1], euler[0], euler[1]);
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

TEST_CASE("tier rope B1: a load dropped onto a rope never rises above E_0 (ADR 0017 reference oracle 7, the gate)",
          "[ENG-047][ENG-055]") {
    // Slack to taut and back, one segment and the default chain, undamped. The transition is a row with backward
    // Euler's spring alone (dissipative: the row's work over the step is -(k / 2)(h u)^2 below the spring energy it
    // stores); taut at both ends a segment is a linear spring in the smooth class (the drop is vertical: no geometric
    // stiffness acts), where generalized-alpha at rho_inf 0.5 never gains energy; free fall is exact. So the total
    // energy never exceeds E_0: rise 1e-9 of E_0 (ADR item 7).
    for (const int segments : {1, Rope::default_segments}) {
        for (const double x : {0.1, 1.0, 10.0, 100.0}) {
            for (const double drop : {1e-4, 1e-2, 0.1}) {
                MultibodyProvider provider(rope_drop(segments, x, drop));
                const std::unique_ptr<Integrator> tier = make_integrator(tier_config(), provider);
                State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
                const std::vector<double> rest{1.0};
                const double e0 = rope_energy(provider, state, rest);
                double rise = 0.0;
                int taut_steps = 0;
                int slack_after_taut = 0;
                int rows = 0;
                for (int n = 0; n < 500; ++n) {
                    const StepHealth health = provider.step(*tier, state);
                    rise = std::max(rise, rope_energy(provider, state, rest) - e0);
                    if (provider.outputs().ropes[0].load_end_tension > 0.0) {
                        ++taut_steps;
                    } else if (taut_steps > 0) {
                        ++slack_after_taut;
                    }
                    if (health.unilateral_passes > 0) {
                        ++rows;
                    }
                }
                std::printf("B1 N %d x %g drop %g m: E_0 %.6f J, largest rise %.3e (%.3e of E_0), taut steps %d, slack "
                            "after taut %d, steps with a row %d\n",
                            segments, x, drop, e0, rise, rise / e0, taut_steps, slack_after_taut, rows);
                CHECK(rise <= 1e-9 * e0);
                CHECK(taut_steps > 0);
            }
        }
    }
}

TEST_CASE("tier rope B4: a snap mid-swing and a length change run on without a restart", "[ENG-034][ENG-047][ENG-055]") {
    // ADR 0017 Mid-run changes: a and lambda are carried through the snap (the removed segment carries no
    // multiplier: rope rows' impulses are per step) and through a winch's rest-length change. After the snap the bob
    // flies free (gravity alone: exact on the tier) and the remnant chain hangs from the anchor; the rope's damper and
    // the rows only remove energy, so E after the snap never exceeds E before it (the released bob counted); the snapped
    // segment's stored spring energy is lost with it. Round-off 1e-9 of E.
    mechsim::engine::test::RopePendulum p = mechsim::engine::test::rope_pendulum(4, 1.0, 0.01, 0.3, 0.0);
    p.model.ropes[0].breaking_tension = 1.05 * g * (p.bob_mass + p.rope_mass);
    MultibodyProvider provider(p.model);
    GeneralizedAlpha tier(tier_config());
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
    const std::vector<double> rest{1.0};
    double before = rope_energy(provider, state, rest);
    int snapped_at = -1;
    double largest = 0.0;
    for (int n = 0; n < 1500; ++n) {
        const StepHealth health = provider.step(tier, state);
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
    std::printf("B4 snap at step %d (t %.3f s): energy rise after it %.3e J on %.6f J; starts %d\n", snapped_at,
                0.001 * snapped_at, largest, before, tier.starts());
    REQUIRE(snapped_at > 0);
    CHECK(largest <= 1e-9 * std::abs(before));
    CHECK(tier.starts() == 1);
    CHECK(tier.restarts() == 0);

    const mechsim::engine::test::RopePendulum winch = mechsim::engine::test::rope_pendulum(4, 1.0, 0.01, 0.3, 0.0);
    MultibodyProvider paid(winch.model);
    GeneralizedAlpha second(tier_config());
    State swing{paid.neutral_positions(), Eigen::VectorXd::Zero(paid.velocity_size()), 0.0};
    for (int n = 0; n < 1000; ++n) {
        if (n == 400) {
            paid.set_rope_rest_length(0, 1.05);
        }
        const StepHealth health = paid.step(second, swing);
        CHECK(health.scheme_restarts == 0);
    }
    CHECK(second.starts() == 1);
    CHECK(paid.outputs().ropes[0].rest_length == 1.05);
    CHECK(paid.outputs().ropes[0].load_end_tension > 0.0);
}

TEST_CASE("tier rope B5: a rope case twice is bit-identical", "[ENG-047][ENG-055]") {
    std::vector<State> runs;
    for (int run = 0; run < 2; ++run) {
        MultibodyProvider provider(rope_drop(Rope::default_segments, 10.0, 1e-2));
        GeneralizedAlpha tier(tier_config());
        State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
        for (int n = 0; n < 300; ++n) {
            provider.step(tier, state);
        }
        runs.push_back(state);
    }
    CHECK(runs[0].q == runs[1].q);
    CHECK(runs[0].v == runs[1].v);
    CHECK(runs[0].t == runs[1].t);
}

// ===== Oracle 8: the default tier's bit identity ===========================

TEST_CASE("tier oracle 8: the default tier is bit-identical with the tier's elements compiled in", "[ENG-055]") {
    // ADR 0017 reference oracle 8 (invariant 6): 1000 state vectors of fixtures with a rope (and its drag and a body's
    // drag), a lossy transmission and a carried joint, stepped through make_integrator(backward_euler, provider)
    // against SemiImplicitEuler constructed directly: the E12b2 diff touches no default-tier path (spec, Second-order
    // tier: what bit identity rests on), so every state is equal bit for bit.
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
        for (int n = 0; n < 1000 && equal; ++n) {
            a.step(direct, left);
            b.step(*configured, right);
            equal = left.q == right.q && left.v == right.v && left.t == right.t;
        }
        CAPTURE(i);
        CHECK(equal);
        CHECK(left.q.allFinite());
    }
}
