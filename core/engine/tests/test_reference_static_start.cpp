#include <Eigen/Core>
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdio>
#include <vector>

#include "beam_helpers.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/lumped_beam.hpp"
#include "mechsim/engine/multibody_provider.hpp"
#include "mechsim/engine/rope.hpp"
#include "mechsim/engine/static_start.hpp"
#include "mechsim/engine/transmission.hpp"
#include "rope_helpers.hpp"

using mechsim::engine::BeamEnds;
using mechsim::engine::BeamPoint;
using mechsim::engine::BeamSpec;
using mechsim::engine::Body;
using mechsim::engine::JointType;
using mechsim::engine::LumpedBeam;
using mechsim::engine::MultibodyModel;
using mechsim::engine::MultibodyProvider;
using mechsim::engine::Rope;
using mechsim::engine::SemiImplicitEuler;
using mechsim::engine::State;
using mechsim::engine::StaticStartResult;
using mechsim::engine::StepConfig;
using mechsim::engine::Transmission;
using mechsim::engine::test::add_bob;
using mechsim::engine::test::flexural_rigidity;
using mechsim::engine::test::steel_bar;
using mechsim::engine::test::world_point;

// ENG-054 reference oracles (brief M4-E11, oracles 1 to 4). The static start solves r(q) + J^T lambda = 0 at v = 0
// (static_start.hpp); each oracle's closed form is the static balance of its model written out by hand, and every
// assertion is on the raw quantity at the spec's 1e-9 (ENG-054 row: the residual within 1e-9 of the largest applied
// force, so a linear spring's coordinate within 1e-9 relative of its static value).

namespace {

constexpr double g = 9.81;
constexpr double rel = 1e-9;

bool close(const char* what, double measured, double target, double tolerance) {
    std::printf("  %s: target %.15g measured %.15g\n", what, target, measured);
    return std::abs(measured - target) <= tolerance * std::abs(target);
}

State rest(const MultibodyProvider& provider) {
    return State{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
}

MultibodyModel sprung_mass(double mass, double stiffness) {
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -g);
    Body body;
    body.name = "mass";
    body.parent = -1;
    body.joint.type = JointType::Prismatic;
    body.joint.axis = Eigen::Vector3d::UnitZ();
    body.joint.stiffness = Eigen::VectorXd::Constant(1, stiffness);
    body.joint.rest = Eigen::VectorXd::Zero(1);
    body.mass = mass;
    model.bodies.push_back(body);
    return model;
}

// Shaft (body 0, Revolute about z, J), carriage (body 1, Prismatic along +z, m_c) behind a belt of radius n and
// stiffness k_b; gravity along -z. Engine convention (transmission.hpp): belt stretch E = n theta - x, belt force
// F = k_b E on the carriage along +z, -n F on the shaft.
struct Rig {
    double shaft_inertia = 1e-4;  // kg m^2
    double carriage = 2.0;        // m_c, kg
    double ratio = 0.02;          // n, m/rad
    double belt = 1e5;            // k_b, N/m
    double drive = 50.0;          // K_d, N m/rad
    double drive_damping = 0.05;  // N m s/rad
};

MultibodyModel rig_model(const Rig& rig) {
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -g);
    Body shaft;
    shaft.name = "shaft";
    shaft.parent = -1;
    shaft.joint.type = JointType::Revolute;
    shaft.joint.axis = Eigen::Vector3d::UnitZ();
    shaft.mass = 1.0;
    shaft.inertia = rig.shaft_inertia * Eigen::Matrix3d::Identity();
    model.bodies.push_back(shaft);
    Body carriage;
    carriage.name = "carriage";
    carriage.parent = -1;
    carriage.joint.type = JointType::Prismatic;
    carriage.joint.axis = Eigen::Vector3d::UnitZ();
    carriage.mass = rig.carriage;
    carriage.inertia = 1e-3 * Eigen::Matrix3d::Identity();
    model.bodies.push_back(carriage);
    Transmission t;
    t.input_body = 0;
    t.output_body = 1;
    t.ratio = rig.ratio;
    t.stiffness = rig.belt;
    t.damping = 2.0 * std::sqrt(rig.belt * rig.carriage);
    t.efficiency = 0.9;
    t.back_efficiency = 0.8;
    model.transmissions.push_back(t);
    return model;
}

struct Hung {
    double payload = 1.0;      // M, kg
    double rest = 1.0;         // L0, m
    int segments = 4;          // N
    double rigidity = 2e4;     // EA, N
    double per_length = 0.04;  // kg/m
};

Eigen::Index hang_rope(MultibodyModel& model, const Hung& hung) {
    const Eigen::Vector3d bottom(0.0, 0.0, -hung.rest);
    const Eigen::Index bob = add_bob(model, bottom, hung.payload);
    Rope rope;
    rope.from_body = 1;
    rope.to_body = bob;
    rope.segments = hung.segments;
    rope.axial_rigidity = hung.rigidity;
    rope.damping = 0.2 * std::sqrt(hung.rigidity * hung.payload * hung.rest);
    rope.mass_per_length = hung.per_length;
    rope.rest_length = hung.rest;
    static_cast<void>(mechsim::engine::add_rope(model, rope, Eigen::Vector3d::Zero(), bottom));
    return bob;
}

double peak_tension(MultibodyProvider& provider, State state, const Rig& rig, int steps) {
    SemiImplicitEuler integrator{StepConfig{}};
    double peak = 0.0;
    for (int n = 0; n < steps; ++n) {
        provider.set_joint_drive(0, 0, 0.0, rig.drive, rig.drive_damping);
        provider.step(integrator, state);
        peak = std::max(peak, provider.outputs().ropes.at(0).max_tension);
    }
    return peak;
}

}  // namespace

TEST_CASE("static_start: a sprung mass starts at -m g / k and stays there", "[ENG-054][reference]") {
    // Oracle 1. Prismatic DOF along +z, joint spring k about 0, gravity -g z: r(q) = -k q - m g, zero at
    // q_s = -m g / k. K = k is exact, so each iterate contracts the error by m / (m + s^2 k) <= 1 / 101 at s >= 1 s:
    // converged to the 1e-13 target in a handful of solves (exit (i), static_start.hpp: the rounding of q, 1e-16 of
    // |q_s|, leaves k 1e-16 |q_s| = 1e-16 m g, below the target, so no round-off floor stops it first). At q_s with v = 0 the step's fixed point (f = c) holds,
    // so the next steps move only by the residual: |b| <= 1e-13 m g gives |q - q_s| <= 1e-13 m g / k and a speed
    // of at most omega 1e-13 m g / k = 1e-13 sqrt(g) sqrt(g m / k), about 3e-13 sqrt(g m / k), inside the
    // 1e-9 sqrt(g m / k) the brief asks.
    // Control: unrequested, the mass released at the rest oscillates about q_s with amplitude m g / k; backward
    // Euler keeps (1 + x^2)^(-pi / (2 atan x)) of it per half period, x = omega h = 0.01: 0.9844, so the first
    // trough lies below q_s - 0.95 m g / k.
    const double m = 1.0;
    const double k = 100.0;
    const double static_q = -m * g / k;
    const double speed_scale = std::sqrt(g * m / k);
    MultibodyProvider provider(sprung_mass(m, k));
    SemiImplicitEuler integrator{StepConfig{}};
    State state = rest(provider);
    const StaticStartResult result = provider.static_start(state);
    std::printf("ENG-054 oracle 1: %d solves, largest change %.15g m\n", result.iterations, result.largest_change);
    REQUIRE(close("q after the static start", state.q[0], static_q, rel));
    REQUIRE(state.v[0] == 0.0);
    REQUIRE(state.t == 0.0);
    REQUIRE(result.coordinate == 0);
    REQUIRE(close("largest change", result.largest_change, m * g / k, rel));
    double fastest = 0.0;
    for (int n = 0; n < 1000; ++n) {
        provider.step(integrator, state);
        fastest = std::max(fastest, std::abs(state.v[0]));
    }
    std::printf("  fastest speed over 1000 steps %.3g m/s, bound %.3g\n", fastest, 1e-9 * speed_scale);
    REQUIRE(fastest < 1e-9 * speed_scale);

    MultibodyProvider control(sprung_mass(m, k));
    State released = rest(control);
    double lowest = 0.0;
    for (int n = 0; n < 1000; ++n) {
        control.step(integrator, released);
        lowest = std::min(lowest, released.q[0]);
    }
    std::printf("  unrequested: lowest q %.15g m against q_s - 0.95 m g / k = %.15g m\n", lowest,
                static_q - 0.95 * m * g / k);
    REQUIRE(lowest < static_q - 0.95 * m * g / k);
}

TEST_CASE("static_start: a cantilever under its own weight starts at its chain's static deflection",
          "[ENG-054][reference]") {
    // Oracle 2. Cantilever along x, gravity -y, bending about z (lumped_beam.hpp). The chain's linear system: node
    // joint i at x_i with spring k_i; at the straight pose the weight outboard of joint i gives the moment
    // tau_i = -sum_{j >= i} m_j g (x_cj - x_i) (x_cj the body's center along the beam), so theta_i = tau_i / k_i and
    // the tip deflection is y = sum_i theta_i (L - x_i). E is raised a million-fold over steel so the angles are of
    // order 1e-8 rad: the geometric nonlinearity (the moment arms shorten by theta^2 / 2) is 1e-16 relative, far below
    // the 1e-9 asserted. The continuum value w L^4 / (8 E I) must hold within the lumped chain's 2 % (ENG-038 row). At
    // the static state the step's fixed point holds; the elastic energy (1/2) sum k_i theta_i^2 then changes over 1000
    // steps only by the residual's motion, at most the exit residual relative (the 1e-13 target or the round-off
    // floor below the spec's 1e-9, static_start.hpp), asserted at 1e-9.
    BeamSpec spec = steel_bar(1.0, BeamEnds::Cantilever, 16);
    spec.youngs_modulus *= 1e6;
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, -g, 0.0);
    const LumpedBeam beam = mechsim::engine::add_lumped_beam(model, spec);
    const double length = spec.length;
    double chain = 0.0;
    for (std::size_t i = 0; i < beam.bodies.size(); ++i) {
        const Body& joint_body = model.bodies[static_cast<std::size_t>(beam.bodies[i])];
        if (joint_body.joint.type != JointType::Revolute || joint_body.joint.stiffness.size() == 0) {
            continue;
        }
        const double x_i = beam.starts[i];
        double moment = 0.0;
        for (std::size_t j = i; j < beam.bodies.size(); ++j) {
            const Body& outboard = model.bodies[static_cast<std::size_t>(beam.bodies[j])];
            moment -= outboard.mass * g * (beam.starts[j] + outboard.com.x() - x_i);
        }
        chain += moment / joint_body.joint.stiffness[0] * (length - x_i);
    }
    const double weight = spec.density * spec.area * g;
    const double continuum = -weight * std::pow(length, 4) / (8.0 * flexural_rigidity(spec));
    MultibodyProvider provider(model);
    SemiImplicitEuler integrator{StepConfig{}};
    State state = rest(provider);
    const BeamPoint tip = mechsim::engine::beam_point(beam, length);
    const StaticStartResult result = provider.static_start(state);
    std::printf("ENG-054 oracle 2: %d solves; continuum %.15g m\n", result.iterations, continuum);
    const double measured = world_point(provider, state, tip).y();
    REQUIRE(close("tip against the chain's linear value", measured, chain, rel));
    REQUIRE(close("tip against w L^4 / (8 E I)", measured, continuum, 0.02));
    const auto elastic = [&](const State& s) {
        double energy = 0.0;
        for (const Eigen::Index b : mechsim::engine::member_nodes(beam)) {
            const double angle = s.q[provider.position_offset(b)];
            energy += 0.5 * beam.node_stiffness * angle * angle;
        }
        return energy;
    };
    const double start_energy = elastic(state);
    double worst = 0.0;
    for (int n = 0; n < 1000; ++n) {
        provider.step(integrator, state);
        worst = std::max(worst, std::abs(elastic(state) - start_energy));
    }
    std::printf("  elastic energy %.15g J, largest change over 1000 steps %.3g J\n", start_energy, worst);
    REQUIRE(worst <= rel * start_energy);
}

TEST_CASE("static_start: a carriage behind a belt sags by the belt's and the drive's compliance in series",
          "[ENG-054][ENG-051][reference]") {
    // Oracle 3. At v = 0 the efficiency gain is the lossless n (s_w = 0; the loss is a Coulomb-like torque that
    // vanishes at rest), so with the drive a spring K_d about theta = 0: carriage F - m_c g = 0, shaft -K_d theta -
    // n F = 0. Hence F = m_c g, theta = -n m_c g / K_d, and x = n theta - F / k_b = -(m_c g / k_b + n^2 m_c g / K_d):
    // the belt and the drive in series, the drive's angular compliance 1 / K_d seen at the carriage as n^2 / K_d.
    const Rig rig;
    MultibodyProvider provider(rig_model(rig));
    provider.set_joint_drive(0, 0, 0.0, rig.drive, rig.drive_damping);
    State state = rest(provider);
    const StaticStartResult result = provider.static_start(state);
    const double sag = rig.carriage * g / rig.belt + rig.ratio * rig.ratio * rig.carriage * g / rig.drive;
    std::printf("ENG-054 oracle 3: %d solves\n", result.iterations);
    REQUIRE(close("carriage", state.q[provider.position_offset(1)], -sag, rel));
    REQUIRE(close("shaft", state.q[provider.position_offset(0)], -rig.ratio * rig.carriage * g / rig.drive, rel));
}

TEST_CASE("static_start: a rope below the carriage starts with each segment carrying the weight below it",
          "[ENG-054][ENG-047][reference]") {
    // Oracle 4. Payload M on a rope of N segments (segment mass m_s = mu L0 / N: interior nodes m_s, half-masses
    // m_s / 2 on the end bodies, ADR 0016) below oracle 3's carriage. Static balance node by node from the bottom:
    // segment k from the load end carries T_k = (M + m_s / 2 + k m_s) g (RopeOutput lists segments from the from end:
    // index i is k = N - 1 - i). At the static state with v = 0 the
    // step's fixed point holds, so over the first 0.1 s the largest tension stays within the residual's effect, at
    // most the exit residual relative (the 1e-13 target or the round-off floor below 1e-9, static_start.hpp),
    // asserted at the brief's 1e-6. Unrequested (rope straight at rest length, belt unstretched,
    // drive at its rest), the system starts below its static stretch everywhere: undamped, every coordinate's time
    // mean is its static value, so the top segment's tension, starting at zero, must rise above T_{N-1}; the peak in
    // the first 0.1 s (several rope periods) is printed and asserted above the static value.
    const Rig rig;
    const Hung hung;
    MultibodyModel model = rig_model(rig);
    static_cast<void>(hang_rope(model, hung));
    const double segment_mass = hung.per_length * hung.rest / hung.segments;
    MultibodyProvider provider(model);
    provider.set_joint_drive(0, 0, 0.0, rig.drive, rig.drive_damping);
    State state = rest(provider);
    const StaticStartResult result = provider.static_start(state);
    std::printf("ENG-054 oracle 4: %d solves\n", result.iterations);
    const std::vector<double> tension = provider.rope_states(state.q, state.v).at(0).tension;
    REQUIRE(static_cast<int>(tension.size()) == hung.segments);
    for (int k = 0; k < hung.segments; ++k) {
        const double expected = (hung.payload + 0.5 * segment_mass + k * segment_mass) * g;
        const auto from_top = static_cast<std::size_t>(hung.segments - 1 - k);
        REQUIRE(close("segment tension", tension[from_top], expected, rel));
    }
    const double top = (hung.payload + 0.5 * segment_mass + (hung.segments - 1) * segment_mass) * g;
    const double total = (hung.payload + hung.per_length * hung.rest + rig.carriage) * g;
    REQUIRE(close("belt carries carriage, rope and payload", provider.transmission_states(state.q, state.v)[0].force,
                  total, rel));
    const double peak = peak_tension(provider, state, rig, 100);
    REQUIRE(close("peak tension over 0.1 s", peak, top, 1e-6));

    MultibodyProvider control(model);
    control.set_joint_drive(0, 0, 0.0, rig.drive, rig.drive_damping);
    const double snatch = peak_tension(control, rest(control), rig, 100);
    std::printf("  unrequested: peak %.6g N against the static %.6g N\n", snatch, top);
    REQUIRE(snatch > top * (1.0 + 1e-3));
}
