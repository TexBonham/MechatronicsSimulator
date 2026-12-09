#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <numbers>
#include <vector>

#include "contact_helpers.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/multibody_provider.hpp"
#include "multibody_fixtures.hpp"

using mechsim::engine::Body;
using mechsim::engine::ConstraintType;
using mechsim::engine::JointType;
using mechsim::engine::LoopConstraint;
using mechsim::engine::MultibodyModel;
using mechsim::engine::MultibodyProvider;
using mechsim::engine::SemiImplicitEuler;
using mechsim::engine::State;
using mechsim::engine::StepConfig;
using mechsim::engine::test::solid_sphere_inertia;
using mechsim::engine::test::standard_gravity;

// Brief M4-E15 (ENG-011, ENG-003): the default tier's Free update. The rule (derivation in multibody_provider.cpp,
// section Dynamics, and in the ENG-011 row): the step solves for w = v_n + dv with the Free body's frame transport
// taken out of the bias, then sets the com's body-frame velocity to exp(-omega^ h) (w_o + omega x c) and moves the
// com by h R_{n+1} v_c,{n+1}. Since R_{n+1} = R_n exp(omega^ h), R_{n+1} v_c,{n+1} = R_n v_c(w): the world velocity
// gets exactly h times the world acceleration evaluated at the step start, as a particle's semi-implicit Euler step.

namespace {

constexpr double sphere_radius = 0.05;  // m
constexpr double sphere_mass = 1.0;     // kg

StepConfig step_of(double h) {
    StepConfig config;
    config.h = h;
    return config;
}

Eigen::Matrix3d rotation_of(const Eigen::VectorXd& q, Eigen::Index offset) {
    return Eigen::Quaterniond(q[offset], q[offset + 1], q[offset + 2], q[offset + 3]).toRotationMatrix();
}

Eigen::Vector3d com_position(const Body& body, const State& state) {
    return state.q.head<3>() + (rotation_of(state.q, 3) * body.com);
}

Eigen::Vector3d com_velocity(const Body& body, const State& state) {
    const Eigen::Vector3d omega = state.v.head<3>();
    return rotation_of(state.q, 3) * (state.v.segment<3>(3) + omega.cross(body.com));
}

Body sphere() {
    return mechsim::engine::test::free_body("sphere", sphere_mass, solid_sphere_inertia(sphere_mass, sphere_radius));
}

Body lopsided() {
    Body body = sphere();
    body.name = "lopsided";
    body.mass = 2.5;
    body.com = Eigen::Vector3d(0.03, -0.02, 0.01);
    Eigen::Matrix3d inertia;
    inertia << 0.30, 0.02, -0.01, 0.02, 0.25, 0.03, -0.01, 0.03, 0.40;
    body.inertia = inertia;
    return body;
}

State start_of(const MultibodyProvider& provider, const Eigen::Vector3d& omega, const Eigen::Vector3d& velocity) {
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
    state.v.head<3>() = omega;
    state.v.segment<3>(3) = velocity;
    return state;
}

struct Flight {
    double sideways = 0.0;   // largest distance of the com from the start line, m
    double speed = 0.0;      // largest relative change of the com speed
    double velocity = 0.0;   // largest change of the com's world velocity, m/s
    std::vector<Eigen::Vector3d> path;
};

Flight fly(const Body& body, const Eigen::Vector3d& gravity, const Eigen::Vector3d& omega,
           const Eigen::Vector3d& com_body_velocity, double h, double duration) {
    MultibodyModel model;
    model.gravity = gravity;
    model.bodies.push_back(body);
    MultibodyProvider provider(model);
    State state = start_of(provider, omega, com_body_velocity - omega.cross(body.com));
    SemiImplicitEuler integrator(step_of(h));
    const Eigen::Vector3d p0 = com_position(body, state);
    const Eigen::Vector3d v0 = com_velocity(body, state);
    const Eigen::Vector3d along = v0.normalized();
    Flight out;
    const auto steps = static_cast<int>(std::lround(duration / h));
    for (int n = 0; n < steps; ++n) {
        provider.step(integrator, state);
        const Eigen::Vector3d p = com_position(body, state);
        const Eigen::Vector3d d = p - p0;
        out.path.push_back(p);
        out.sideways = std::max(out.sideways, (d - (d.dot(along) * along)).norm());
        out.speed = std::max(out.speed, std::abs((com_velocity(body, state).norm() / v0.norm()) - 1.0));
        out.velocity = std::max(out.velocity, (com_velocity(body, state) - v0).norm());
    }
    return out;
}

double kinetic_energy(const Body& body, const State& state) {
    const Eigen::Vector3d omega = state.v.head<3>();
    const Eigen::Vector3d v = com_velocity(body, state);
    return (0.5 * body.mass * v.squaredNorm()) + (0.5 * omega.dot(body.inertia * omega));
}

std::uint64_t mix(std::uint64_t hash, const Eigen::VectorXd& x) {
    for (const double value : x) {
        std::uint64_t bits = 0;
        std::memcpy(&bits, &value, sizeof bits);
        for (int b = 0; b < 8; ++b) {
            hash ^= (bits >> (8 * b)) & 0xffU;
            hash *= 1099511628211ULL;
        }
    }
    return hash;
}

struct Swing {
    double period = 0.0;     // s, mean over the upward zero crossings
    double amplitude = 0.0;  // rad, largest |theta| over the last period
};

// Swing angle of the bob's origin about the anchor (z axis), theta = atan2(x, -y); upward crossings interpolated.
Swing swing_of(MultibodyProvider& provider, State state, double h, double duration) {
    SemiImplicitEuler integrator(step_of(h));
    std::vector<double> crossings;
    std::vector<double> times;
    std::vector<double> angles;
    double previous = std::atan2(provider.body_states(state.q, state.v)[1].position.x(),
                                 -provider.body_states(state.q, state.v)[1].position.y());
    double previous_t = state.t;
    const auto steps = static_cast<int>(std::lround(duration / h));
    for (int n = 0; n < steps; ++n) {
        provider.step(integrator, state);
        const Eigen::Vector3d p = provider.outputs().bodies[1].position;
        const double theta = std::atan2(p.x(), -p.y());
        if (previous < 0.0 && theta >= 0.0) {
            crossings.push_back(previous_t + ((state.t - previous_t) * (-previous / (theta - previous))));
        }
        times.push_back(state.t);
        angles.push_back(theta);
        previous = theta;
        previous_t = state.t;
    }
    Swing out;
    REQUIRE(crossings.size() >= 3);
    out.period = (crossings.back() - crossings.front()) / static_cast<double>(crossings.size() - 1);
    const double from = crossings.back() - out.period;
    for (std::size_t k = 0; k < times.size(); ++k) {
        if (times[k] >= from && times[k] <= crossings.back()) {
            out.amplitude = std::max(out.amplitude, std::abs(angles[k]));
        }
    }
    return out;
}

constexpr double pendulum_length = 1.0;  // m
constexpr double pendulum_theta = 0.1;   // rad
constexpr double bob_inertia = 1e-3;     // kg m^2, isotropic about the com

MultibodyModel pendulum(JointType bob_joint) {
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, -standard_gravity, 0.0);
    Body anchor;
    anchor.name = "anchor";
    anchor.joint.type = JointType::Fixed;
    model.bodies.push_back(anchor);
    Body bob;
    bob.name = "bob";
    bob.joint.type = bob_joint;
    bob.joint.axis = Eigen::Vector3d::UnitZ();
    bob.mass = 1.0;
    bob.inertia = bob_inertia * Eigen::Matrix3d::Identity();
    model.bodies.push_back(bob);
    LoopConstraint row;
    row.type = ConstraintType::Point;
    row.body_a = 1;
    row.body_b = 0;
    row.point_a = Eigen::Vector3d(0.0, pendulum_length, 0.0);
    model.constraints.push_back(row);
    return model;
}

}  // namespace

TEST_CASE("free_joint: a spinning body in free flight keeps a straight path and a constant speed",
          "[ENG-011][ENG-003]") {
    // No gravity, no force: the exact motion is p_0 + V_0 t with V_0 = R_0 v_0. Each step w = v_n (the sphere's bias
    // is its transport m omega x v alone: omega x I omega = 0 for an isotropic inertia), v_{n+1} = exp(-omega^ h) v_n,
    // R_{n+1} v_{n+1} = R_n v_n: the world velocity is V_0 at every step and the position p_0 + n h V_0, exact in
    // arithmetic. What is left is round-off: per step a few eps of |V| in the rotation products and of |p| in the sum,
    // a random walk well below 1e-12 m over 1e4 steps of at most 1e-3 m each. Asserted: sideways below 1e-12 m and
    // speed constant to 1e-12 relative, at omega = 19.4 and 411 rad/s, at h = 1 ms and 0.1 ms (10 substeps).
    // Before the brief (explicit transport v - h omega x v, position with R_n): 19.4 mm and 1.171 m/s at 19.4 rad/s,
    // 1 ms, 1 s (the brief's probe; this test on the parent commit e251951 reads the same).
    for (const double spin : {19.4, 411.0}) {
        for (const double h : {1e-3, 1e-4}) {
            const Flight flight = fly(sphere(), Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, spin),
                                      Eigen::Vector3d(0.97, 0.0, 0.0), h, 1.0);
            WARN("ENG-011 free flight at " << spin << " rad/s, h " << h << " s: sideways " << flight.sideways
                                           << " m, speed change " << flight.speed << " relative");
            CHECK(flight.sideways <= 1e-12);
            CHECK(flight.speed <= 1e-12);
        }
    }
}

TEST_CASE("free_joint: under gravity the spinning body follows the scheme's own parabola", "[ENG-011][ENG-003]") {
    // Semi-implicit Euler on a particle under constant g from V_0: V_n = V_0 + n h g and p_n = p_0 + h sum_{k<=n} V_k
    // = p_0 + V_0 t + g t^2 / 2 + g h t / 2 (t = n h): the scheme's own error is the lead g h t / 2 in position. The
    // Free update gives the com exactly that recursion whatever the spin (the gravity impulse h R_n^T g is formed in
    // the start frame and carried to the world by R_{n+1} exp(-omega^ h) = R_n), so the spinning and the
    // non-spinning runs differ by round-off only: below 1e-12 m over 1 s (positions up to 5 m: a few eps per step);
    // each against the closed form within 1e-12 of |p - p_0| + 1e-13 m.
    const Eigen::Vector3d gravity(0.0, 0.0, -standard_gravity);
    const Eigen::Vector3d v0(0.97, 0.0, 0.5);
    for (const double h : {1e-3, 1e-4}) {
        const Flight still = fly(sphere(), gravity, Eigen::Vector3d::Zero(), v0, h, 1.0);
        for (const double spin : {19.4, 411.0}) {
            const Flight spinning = fly(sphere(), gravity, Eigen::Vector3d(0.0, spin, spin), v0, h, 1.0);
            double difference = 0.0;
            double closed = 0.0;
            for (std::size_t n = 0; n < still.path.size(); ++n) {
                const double t = static_cast<double>(n + 1) * h;
                const Eigen::Vector3d expected = (v0 * t) + (0.5 * gravity * t * t) + (0.5 * gravity * h * t);
                difference = std::max(difference, (spinning.path[n] - still.path[n]).norm());
                closed = std::max(closed, (spinning.path[n] - expected).norm() - (1e-12 * expected.norm()));
            }
            WARN("ENG-011 fall at " << spin << " rad/s, h " << h << " s: spinning less still " << difference
                                    << " m; closed form excess " << closed << " m");
            CHECK(difference <= 1e-12);
            CHECK(closed <= 1e-13);
        }
    }
}

TEST_CASE("free_joint: a body spinning about an offset com keeps its com on a straight line", "[ENG-011][ENG-003]") {
    // Com offset c = (0.03, -0.02, 0.01) m, a full inertia tensor, omega off every principal axis (the body tumbles
    // under the explicit Euler equations). Derivation (multibody_provider.cpp): with the transport [m c x (omega x
    // v_c); m omega x v_c] taken out, the bias is [omega x I_c omega; 0], and the force-free solve of H = [I_c + m c^
    // c^T, m c^; m c^T, m I] gives dv_o = c x domega, so v_c(w) = w_o + omega_w x c = v_c,n exactly, whatever domega;
    // the transport makes R_{n+1} v_c,{n+1} = R_n v_c,n and the com moves by h times it. Exact in arithmetic; the
    // round-off of the 6 x 6 solve on v_c is a few eps of |omega| |c| per step, so the bound 1e-12 m and 1e-12 of
    // the speed holds the same as the centred sphere.
    for (const double h : {1e-3, 1e-4}) {
        const Flight flight = fly(lopsided(), Eigen::Vector3d::Zero(), Eigen::Vector3d(2.0, -5.0, 19.4),
                                  Eigen::Vector3d(0.97, 0.3, -0.2), h, 1.0);
        WARN("ENG-011 offset com, h " << h << " s: sideways " << flight.sideways << " m, speed change "
                                      << flight.speed << " relative, velocity change " << flight.velocity << " m/s");
        CHECK(flight.sideways <= 1e-12);
        CHECK(flight.speed <= 1e-12);
    }
}

TEST_CASE("free_joint: energy of a spinning body in free fall changes by the scheme's g h term only",
          "[ENG-011][ENG-003]") {
    // From the closed form above: E_n = (1/2) m |V_n|^2 - m g . p_n = E_0 - (1/2) m |g|^2 h t exactly for the com
    // (the cross terms cancel), and the rotational energy of the isotropic sphere is constant (no gyroscopic term).
    // Round-off: E holds terms up to 5e3 J at 10 s; 1e4 steps of a few eps each stay far below 1e-9 of the kinetic
    // energy (round 5 ruling 66: constant to 1e-9 apart from the scheme's own term).
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -standard_gravity);
    model.bodies.push_back(sphere());
    MultibodyProvider provider(model);
    State state = start_of(provider, Eigen::Vector3d(3.0, -7.0, 19.4), Eigen::Vector3d(0.97, 0.2, 3.0));
    SemiImplicitEuler integrator{StepConfig{}};
    const double h = integrator.config().h;
    const Body& body = provider.model().bodies[0];
    const auto energy = [&](const State& s) {
        return kinetic_energy(body, s) - (body.mass * model.gravity.dot(com_position(body, s)));
    };
    const double e0 = energy(state);
    double worst = 0.0;
    for (int n = 1; n <= 10000; ++n) {
        provider.step(integrator, state);
        const double expected = e0 - (0.5 * body.mass * model.gravity.squaredNorm() * h * state.t);
        worst = std::max(worst, std::abs(energy(state) - expected) / kinetic_energy(body, state));
    }
    WARN("ENG-011 spinning free fall, 10 s: energy off E_0 - m g^2 h t / 2 by at most " << worst
                                                                                       << " of the kinetic energy");
    CHECK(worst <= 1e-9);
}

TEST_CASE("free_joint: the angular part keeps the explicit gyroscopic term and its first-order energy rise",
          "[ENG-011][ENG-003]") {
    // Not changed by the brief, measured for the row. Torque-free, com at the origin: H = diag(I, m I), so the step
    // is I omega_{n+1} = I omega_n - h g with g = omega_n x I omega_n. Since omega . g = 0, T_{n+1} - T_n =
    // (1/2) h^2 g^T I^-1 g exactly: a rise per step, second order per step, first order over a fixed time (the
    // first-order tier's known behaviour, ADR 0017). Asserted per step against that closed form within 1e-12 of T
    // (the round-off of the difference of two energies of size T), and the linear velocity's com path straight.
    Body body = lopsided();
    body.com = Eigen::Vector3d::Zero();
    MultibodyModel model;
    model.gravity = Eigen::Vector3d::Zero();
    model.bodies.push_back(body);
    MultibodyProvider provider(model);
    State state = start_of(provider, Eigen::Vector3d(2.0, -5.0, 19.4), Eigen::Vector3d(0.97, 0.0, 0.0));
    SemiImplicitEuler integrator{StepConfig{}};
    const double h = integrator.config().h;
    const auto rotational = [&](const State& s) {
        const Eigen::Vector3d omega = s.v.head<3>();
        return 0.5 * omega.dot(body.inertia * omega);
    };
    const double t0 = rotational(state);
    double worst = 0.0;
    for (int n = 0; n < 1000; ++n) {
        const Eigen::Vector3d omega = state.v.head<3>();
        const Eigen::Vector3d g = omega.cross(body.inertia * omega);
        const double expected = 0.5 * h * h * g.dot(body.inertia.inverse() * g);
        const double before = rotational(state);
        provider.step(integrator, state);
        worst = std::max(worst, std::abs((rotational(state) - before) - expected) / before);
    }
    WARN("ENG-011 torque-free tumbling body (I = [0.30 0.02 -0.01; 0.02 0.25 0.03; -0.01 0.03 0.40] kg m^2, omega_0 "
         << "(2, -5, 19.4) rad/s), 1 s at 1 ms: rotational energy rise " << (rotational(state) - t0) / t0
         << " relative; per-step closed form met to " << worst << " of T");
    CHECK(worst <= 1e-12);
}

TEST_CASE("free_joint: a box tumbling to rest on a plane never gains energy", "[ENG-011][ENG-021]") {
    // A 1 kg box (0.2 x 0.1 x 0.06 m) dropped from 0.2 m above a level plane at 0.5 m/s with spin (5, 8, 12) rad/s,
    // mu 0.5, K_n 1e5 N/m, C_n 1e3 N s/m, 3 s. E = T + m g z (the contact's elastic energy left out). In flight E
    // changes by the scheme's own -m g^2 h t / 2 only (the test above). In contact the spring and the damper act from
    // the step after a corner enters, so the spring returns on rebound up to (1/2) K_n d_e^2 more than the approach
    // stored, d_e <= v h the entry depth; the damper removes at least C_n v^2 h over that first contact step, and
    // (1/2) K_n (v h)^2 / (C_n v^2 h) = K_n h / (2 C_n) = 0.05, so E cannot climb back above its value at entry,
    // and friction only dissipates. Asserted: E_n <= E_0 (1 + 1e-12) at every step, and the
    // box at rest at the end (kinetic energy below 1e-6 J: on level ground there is no tangential load for the
    // regularised friction to creep under).
    const Eigen::Vector3d half(0.1, 0.05, 0.03);
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -standard_gravity);
    model.bodies.push_back(
        mechsim::engine::test::free_body("box", 1.0, mechsim::engine::test::solid_box_inertia(1.0, half)));
    MultibodyProvider provider(model);
    mechsim::engine::Geometry box = mechsim::engine::test::geometry("box", 0);
    box.size = 2.0 * half;
    mechsim::engine::ContactModel contacts;
    contacts.geometries = {mechsim::engine::test::floor_plane(), box};
    contacts.default_parameters.stiffness = 1e5;
    contacts.default_parameters.damping = 1e3;
    contacts.default_parameters.friction = 0.5;
    provider.set_contact_model(contacts);
    State state = start_of(provider, Eigen::Vector3d(5.0, 8.0, 12.0), Eigen::Vector3d(0.5, 0.0, 0.0));
    state.q[2] = 0.2 + half.norm();
    const Body& body = provider.model().bodies[0];
    const auto energy = [&](const State& s) {
        return kinetic_energy(body, s) - (body.mass * model.gravity.dot(com_position(body, s)));
    };
    SemiImplicitEuler integrator{StepConfig{}};
    const double e0 = energy(state);
    double highest = -std::numeric_limits<double>::infinity();
    for (int n = 0; n < 3000; ++n) {
        provider.step(integrator, state);
        highest = std::max(highest, energy(state));
    }
    WARN("ENG-011 tumbling box: E_0 " << e0 << " J, highest after the start " << highest << " J, end " << energy(state)
                                      << " J, end kinetic energy " << kinetic_energy(body, state) << " J");
    CHECK(highest <= e0 * (1.0 + 1e-12));
    CHECK(kinetic_energy(body, state) <= 1e-6);
}

TEST_CASE("free_joint: a pendulum bob on a Free joint swings as the same bob on a Planar joint",
          "[ENG-011][ENG-003][ENG-012]") {
    // Bob 1 kg, I_c = 1e-3 kg m^2, on a point row 1 m from a fixed anchor, 0.1 rad, default tier, 20 periods. The
    // Planar joint's slide velocity is in the parent's (world) frame, so its step is u_{n+1} = u_n + h a_n, p += h
    // u_{n+1}, theta += h omega_{n+1}. The Free bob's step gives the world velocity R_{n+1} v_{n+1} = R_n w = V_n + h
    // R_n a_b, the same recursion, and the point row's impulse at q_n is the same physical impulse in either
    // coordinates (the linear coordinates differ by the orthogonal R_n, the minimum-norm solutions correspond). The
    // projection's retraction differs at second order in its correction (about 1e-8 m), below 1e-15. Expected
    // difference: zero in arithmetic; asserted within 1e-9 relative on the period and the amplitude.
    MultibodyProvider planar(pendulum(JointType::Planar));
    MultibodyProvider free(pendulum(JointType::Free));
    const double s = std::sin(pendulum_theta);
    const double c = std::cos(pendulum_theta);
    Eigen::VectorXd qp(3);
    qp << -pendulum_length * c, -pendulum_length * s, pendulum_theta;
    const Eigen::Quaterniond turn(Eigen::AngleAxisd(pendulum_theta, Eigen::Vector3d::UnitZ()));
    Eigen::VectorXd qf(7);
    qf << pendulum_length * s, -pendulum_length * c, 0.0, turn.w(), turn.x(), turn.y(), turn.z();
    const State planar_start{qp, Eigen::VectorXd::Zero(3), 0.0};
    const State free_start{qf, Eigen::VectorXd::Zero(6), 0.0};
    REQUIRE(planar.constraint_errors(qp)[0].translational <= 1e-15);
    REQUIRE(free.constraint_errors(qf)[0].translational <= 1e-15);
    REQUIRE((planar.body_states(qp, planar_start.v)[1].position - free.body_states(qf, free_start.v)[1].position)
                .norm() <= 1e-15);
    const double omega = std::sqrt(standard_gravity * pendulum_length /
                                   (bob_inertia + (pendulum_length * pendulum_length)));
    const double duration = 20.5 * 2.0 * std::numbers::pi / omega;
    const double h = StepConfig{}.h;
    const Swing a = swing_of(planar, planar_start, h, duration);
    const Swing b = swing_of(free, free_start, h, duration);
    WARN("ENG-011 pendulum, 20 periods: planar period " << a.period << " s amplitude " << a.amplitude
                                                        << " rad; free period " << b.period << " s amplitude "
                                                        << b.amplitude << " rad; relative differences "
                                                        << (b.period - a.period) / a.period << ", "
                                                        << (b.amplitude - a.amplitude) / a.amplitude);
    CHECK(std::abs(b.period - a.period) <= 1e-9 * a.period);
    CHECK(std::abs(b.amplitude - a.amplitude) <= 1e-9 * a.amplitude);
}

TEST_CASE("free_joint: a welded payload at rest steps as before (configuration-path hash)", "[ENG-011][ENG-035]") {
    // Oracle 8: a Free payload welded at its com to a fixed carrier under gravity, the weld at its rest pose: gravity
    // and the weld act at the com, so no moment and omega stays exactly 0; the Free update's rotation is then the
    // identity and its transport force m omega x v_c is exactly zero, and the step is the parent's bit for bit. The
    // printed hash (FNV-1a over q and v of 1000 steps) is compared against the parent commit's build (e251951).
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -standard_gravity);
    Body carrier;
    carrier.name = "carrier";
    carrier.joint.type = JointType::Fixed;
    carrier.mass = 3.0;
    carrier.inertia = 0.1 * Eigen::Matrix3d::Identity();
    model.bodies.push_back(carrier);
    const Body payload = mechsim::engine::test::free_body("payload", 2.0, 0.02 * Eigen::Matrix3d::Identity());
    model.bodies.push_back(payload);
    MultibodyProvider provider(model);
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
    state.q[provider.position_offset(1) + 2] = -0.5;
    provider.set_attachment(1, 0, true, state.q);
    SemiImplicitEuler integrator{StepConfig{}};
    std::uint64_t hash = 14695981039346656037ULL;
    for (int n = 0; n < 1000; ++n) {
        provider.step(integrator, state);
        hash = mix(mix(hash, state.q), state.v);
    }
    WARN("ENG-011 welded payload at rest: state-stream hash " << hash << ", omega " << state.v.head<3>().norm());
    CHECK(state.v.head<3>().norm() == 0.0);
}
