#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <numbers>
#include <vector>

#include "contact_helpers.hpp"
#include "mechsim/engine/collision.hpp"
#include "mechsim/engine/contact.hpp"
#include "mechsim/engine/engine_error.hpp"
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

// The tumbling oracle's contact points (brief M4-E15b item 1): each labelled by the box octant it lies in (the
// corner it belongs to), with its elastic energy (1/2) w K_n d^2.
struct BoxPoint {
    int corner = 0;
    double elastic = 0.0;  // J
};

std::vector<BoxPoint> box_points(const State& state, const mechsim::engine::ContactModel& contacts) {
    const Eigen::Matrix3d r = rotation_of(state.q, 3);
    const Eigen::Vector3d origin = state.q.head<3>();
    const mechsim::engine::Geometry& surface = contacts.geometries[0];
    const mechsim::engine::Geometry& box = contacts.geometries[1];
    std::vector<BoxPoint> out;
    for (const mechsim::engine::ContactPoint& p : mechsim::engine::collide(
             mechsim::engine::to_shape(surface, 0),
             mechsim::engine::test::pose_at(surface.position, surface.orientation.toRotationMatrix()),
             mechsim::engine::to_shape(box, 1), mechsim::engine::test::pose_at(origin, r))) {
        if (p.depth <= 0.0) {
            continue;
        }
        const Eigen::Vector3d local = r.transpose() * (p.point - origin);
        BoxPoint point;
        point.corner = static_cast<int>(local.x() > 0.0) + (2 * static_cast<int>(local.y() > 0.0)) +
                       (4 * static_cast<int>(local.z() > 0.0));
        point.elastic = 0.5 * p.weight * contacts.default_parameters.stiffness * p.depth * p.depth;
        out.push_back(point);
    }
    return out;
}

double elastic_of(const std::vector<BoxPoint>& points) {
    double sum = 0.0;
    for (const BoxPoint& p : points) {
        sum += p.elastic;
    }
    return sum;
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

TEST_CASE("free_joint: the gyroscopic energy rise per unit time scales as h omega^2", "[ENG-011][ENG-003]") {
    // Brief M4-E15b item 6, the default tier's limit stated in ENG-011. Torque-free, com at the origin, the step is
    // I omega_{n+1} = I omega_n - h g, g = omega_n x I omega_n, so T_{n+1} - T_n = (1/2) h^2 g^T I^-1 g exactly (the
    // test above); g scales as omega^2, so the rise per step relative to T scales as h^2 omega^2 and per unit time as
    // h omega^2. Asserted at moderate rates (|omega| 20.1 rad/s at 1 ms and 0.1 ms, 1 s): every step against the closed
    // form within 1e-12 of T (round-off of a difference of energies of size T). Printed, not asserted: the fast case
    // (411 rad/s, the G16 snap's spin): +366 percent over 1 s at 0.1 ms, divergent at 1 ms (the reviewer's numbers;
    // the second-order tier is the remedy, ENG-055).
    Body body = lopsided();
    body.com = Eigen::Vector3d::Zero();
    const Eigen::Vector3d direction(2.0, -5.0, 19.4);
    struct Case {
        double speed;
        double h;
        bool asserted;
    };
    for (const Case& c : {Case{direction.norm(), 1e-3, true}, Case{direction.norm(), 1e-4, true},
                          Case{411.0, 1e-4, false}, Case{411.0, 1e-3, false}}) {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d::Zero();
        model.bodies.push_back(body);
        MultibodyProvider provider(model);
        State state = start_of(provider, direction.normalized() * c.speed, Eigen::Vector3d::Zero());
        SemiImplicitEuler integrator(step_of(c.h));
        const auto rotational = [&](const State& s) {
            const Eigen::Vector3d omega = s.v.head<3>();
            return 0.5 * omega.dot(body.inertia * omega);
        };
        const double t0 = rotational(state);
        double worst = 0.0;
        bool diverged = false;
        const auto steps = static_cast<int>(std::lround(1.0 / c.h));
        for (int n = 0; n < steps && !diverged; ++n) {
            const Eigen::Vector3d omega = state.v.head<3>();
            const Eigen::Vector3d g = omega.cross(body.inertia * omega);
            const double expected = 0.5 * c.h * c.h * g.dot(body.inertia.inverse() * g);
            const double before = rotational(state);
            try {
                provider.step(integrator, state);
            } catch (const mechsim::engine::EngineError&) {
                diverged = true;
            }
            if (!diverged) {
                worst = std::max(worst, std::abs((rotational(state) - before) - expected) / before);
                if (!std::isfinite(rotational(state)) || rotational(state) > 1e12 * t0) {
                    diverged = true;
                }
            }
        }
        if (diverged) {
            WARN("ENG-011 gyroscopic rise at " << c.speed << " rad/s, h " << c.h << " s: divergent within 1 s");
        } else {
            WARN("ENG-011 gyroscopic rise at " << c.speed << " rad/s, h " << c.h << " s, 1 s: rotational energy +"
                                               << 100.0 * (rotational(state) - t0) / t0
                                               << " percent; per-step closed form met to " << worst << " of T");
        }
        if (c.asserted) {
            CHECK_FALSE(diverged);
            CHECK(worst <= 1e-12);
        }
    }
}

TEST_CASE("free_joint: a free-flying spinning body records no joint reaction", "[ENG-011]") {
    // Brief M4-E15b item 4. A Free root's recorded reaction is the Newton-Euler residual of the step: inverse dynamics
    // with qdd from the velocity before the carry, w - v_n, and the bias less its transport c_t, the split the step
    // solved (H dv = h (f - c + c_t)), so with no contact or constraint it is (H dv / h - (f - c + c_t)) = the solve's
    // residual: round-off, a few eps of the balance's terms. Bound 1e-12 of S = m |g| + |omega| (m |v_c| + |I_c
    // omega|) (the size of the terms; the 6 x 6 LU of an inertia with condition number below 1e2 leaves well under
    // 1e-13 of it). With the carried velocity instead, the residual gains m (h / 2) omega x (omega x v) - h omega x F
    // (the reviewer's derivation; 0.2 N for the sphere at 19.4 rad/s and 0.97 m/s on the parent commit).
    for (const bool offset : {false, true}) {
        for (const bool falling : {false, true}) {
            Body body = sphere();
            if (offset) {
                body = lopsided();
            }
            MultibodyModel model;
            model.gravity = Eigen::Vector3d::Zero();
            if (falling) {
                model.gravity = Eigen::Vector3d(0.0, 0.0, -standard_gravity);
            }
            model.bodies.push_back(body);
            MultibodyProvider provider(model);
            const Eigen::Vector3d omega(2.0, -5.0, 19.4);
            const Eigen::Vector3d com_velocity(0.97, 0.3, -0.2);
            State state = start_of(provider, omega, com_velocity - omega.cross(body.com));
            const double scale = (body.mass * model.gravity.norm()) +
                                 (omega.norm() * ((body.mass * com_velocity.norm()) + (body.inertia * omega).norm()));
            SemiImplicitEuler integrator{StepConfig{}};
            double largest = 0.0;
            for (int n = 0; n < 1000; ++n) {
                provider.step(integrator, state);
                largest = std::max(largest, provider.outputs().joints[0].reaction_wrench.cwiseAbs().maxCoeff());
            }
            WARN("ENG-011 free flight reaction (offset com " << offset << ", gravity " << falling << "): largest "
                                                             << largest << " against S " << scale);
            CHECK(largest <= 1e-12 * scale);
        }
    }
}

TEST_CASE("free_joint: a box tumbling to rest on a plane and on a box never gains energy", "[ENG-011][ENG-021]") {
    // A 1 kg box (0.2 x 0.1 x 0.06 m) dropped from 0.2 m above a level surface (a plane, or a fixed box whose top face
    // is at z = 0) at 0.5 m/s with spin (5, 8, 12) rad/s, mu 0.5, K_n 1e5 N/m, C_n 1e3 N s/m, 3 s. The oracle is
    // test_contact_manifold.cpp's (brief M4-E15b item 1, derivation there): E = T + m g z + sum (1/2) w_i K_n d_i^2;
    // per point the step is backward Euler from q_n and dissipates, a point entering in a step adds its (1/2) w K_n
    // d_e^2 with no force behind it and gives it back in its first force step ((1 + kappa theta^2) / (1 + kappa) <= 1).
    // Asserted per step: E_{n+1} - E_n <= the entry terms (points whose box octant had no point in contact at q_n) +
    // 1e-9 E_0; at every step T + m g z <= E_0 (1 + 1e-9); the box at rest at the end (kinetic energy below 1e-6 J:
    // level ground leaves no tangential load for the regularised friction to creep under). Five start heights a fifth
    // of the lowest corner's fall in the impact step apart cover the impact's phase within a step.
    const Eigen::Vector3d half(0.1, 0.05, 0.03);
    for (const bool on_box : {false, true}) {
        for (int phase = 0; phase < 5; ++phase) {
            MultibodyModel model;
            model.gravity = Eigen::Vector3d(0.0, 0.0, -standard_gravity);
            model.bodies.push_back(
                mechsim::engine::test::free_body("box", 1.0, mechsim::engine::test::solid_box_inertia(1.0, half)));
            MultibodyProvider provider(model);
            mechsim::engine::Geometry box = mechsim::engine::test::geometry("box", 0);
            box.size = 2.0 * half;
            mechsim::engine::Geometry surface = mechsim::engine::test::floor_plane();
            if (on_box) {
                surface = mechsim::engine::test::geometry("box", -1);
                surface.size = Eigen::Vector3d(0.8, 0.8, 0.1);
                surface.position = Eigen::Vector3d(0.0, 0.0, -0.05);
            }
            mechsim::engine::ContactModel contacts;
            contacts.geometries = {surface, box};
            contacts.default_parameters.stiffness = 1e5;
            contacts.default_parameters.damping = 1e3;
            contacts.default_parameters.friction = 0.5;
            provider.set_contact_model(contacts);
            SemiImplicitEuler integrator{StepConfig{}};
            const double h = integrator.config().h;
            State state = start_of(provider, Eigen::Vector3d(5.0, 8.0, 12.0), Eigen::Vector3d(0.5, 0.0, 0.0));
            const double height = 0.2 + half.norm();
            double lowest = std::numeric_limits<double>::infinity();
            double sink = 0.0;
            for (int k = 0; k < 8; ++k) {
                const Eigen::Vector3d corner(static_cast<double>((2 * (k & 1)) - 1),
                                             static_cast<double>((2 * ((k >> 1) & 1)) - 1),
                                             static_cast<double>((2 * ((k >> 2) & 1)) - 1));
                const Eigen::Vector3d arm = half.cwiseProduct(corner);
                if (height + arm.z() < lowest) {
                    lowest = height + arm.z();
                    sink = -(state.v.segment<3>(3) + state.v.head<3>().cross(arm)).z();
                }
            }
            const double impact = std::sqrt((sink * sink) + (2.0 * standard_gravity * lowest));
            state.q[2] = height + (0.2 * phase * impact * h);
            const Body& body = provider.model().bodies[0];
            const auto mechanical = [&](const State& s) {
                return kinetic_energy(body, s) - (body.mass * model.gravity.dot(com_position(body, s)));
            };
            std::vector<BoxPoint> points = box_points(state, contacts);
            const double e0 = mechanical(state) + elastic_of(points);
            double energy = e0;
            double worst_step = -std::numeric_limits<double>::infinity();
            double highest_mechanical = -std::numeric_limits<double>::infinity();
            double largest_entry = 0.0;
            for (int n = 0; n < 3000; ++n) {
                provider.step(integrator, state);
                const std::vector<BoxPoint> next = box_points(state, contacts);
                double entered = 0.0;
                for (const BoxPoint& p : next) {
                    bool held = false;
                    for (const BoxPoint& before : points) {
                        if (before.corner == p.corner) {
                            held = true;
                        }
                    }
                    if (!held) {
                        entered += p.elastic;
                    }
                }
                largest_entry = std::max(largest_entry, entered);
                const double next_energy = mechanical(state) + elastic_of(next);
                worst_step = std::max(worst_step, (next_energy - energy) - entered);
                highest_mechanical = std::max(highest_mechanical, mechanical(state));
                energy = next_energy;
                points = next;
            }
            WARN("ENG-011 tumbling box on box " << on_box << " phase " << phase << ": E_0 " << e0
                                                << " J, largest entry " << largest_entry
                                                << " J, worst step rise less entries " << worst_step
                                                << " J, highest T + V_g less E_0 " << highest_mechanical - e0
                                                << " J, end kinetic energy " << kinetic_energy(body, state) << " J");
            CHECK(worst_step <= 1e-9 * e0);
            CHECK(highest_mechanical <= e0 * (1.0 + 1e-9));
            CHECK(kinetic_energy(body, state) <= 1e-6);
        }
    }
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

namespace {

std::uint64_t welded_payload_hash(mechsim::engine::Integrator& integrator) {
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
    std::uint64_t hash = 14695981039346656037ULL;
    for (int n = 0; n < 1000; ++n) {
        provider.step(integrator, state);
        hash = mix(mix(hash, state.q), state.v);
        if (state.v.head<3>().norm() != 0.0) {
            return 0;
        }
    }
    return hash;
}

}  // namespace

TEST_CASE("free_joint: a welded payload at rest steps as before (configuration-path hash)", "[ENG-011][ENG-035]") {
    // Oracle 8: a Free payload welded at its com to a fixed carrier under gravity, the weld at its rest pose: gravity
    // and the weld act at the com, so no moment and omega stays exactly 0 at every step (the hash helper returns 0
    // otherwise); the Free update's rotation is then the identity, its transport force m omega x v_c is exactly zero
    // and DynamicsTerms::transport stays empty, so the step is the parent's bit for bit (the printed hash, FNV-1a over
    // q and v of 1000 steps, is compared by hand against the parent commit's build; no stored value is asserted).
    // Asserted: the configuration path (make_integrator) and direct construction give the same hash, and two runs do.
    SemiImplicitEuler direct{StepConfig{}};
    const std::uint64_t first = welded_payload_hash(direct);
    SemiImplicitEuler again{StepConfig{}};
    const std::uint64_t second = welded_payload_hash(again);
    const std::unique_ptr<mechsim::engine::Integrator> configured = mechsim::engine::make_integrator(StepConfig{});
    const std::uint64_t path = welded_payload_hash(*configured);
    WARN("ENG-011 welded payload at rest: state-stream hash " << first);
    CHECK(first != 0);
    CHECK(second == first);
    CHECK(path == first);
}

TEST_CASE("free_joint: a body at rest that gains a spin within the step omits the carry, an O(h^3) velocity error",
          "[ENG-011][ENG-003]") {
    // Brief M4-E15b item 7. A Free body (com at the origin, I = 1e-3 I kg m^2, 1 kg, no gravity) at rest at the step
    // start: every velocity coordinate is 0, so the step neither takes the transport out (it is 0) nor carries the
    // velocity to the end frame. Under a world torque tau and force F (perpendicular) for one step from R_0 = I:
    // omega_1 = h alpha (alpha = I^-1 tau), v_1 = h a (a = F / m), both in the start frame, and R_1 = exp(h omega_1^).
    // The particle's step is V_1 = h a; the engine's world com velocity is R_1 v_1, off it by |(R_1 - I) h a| =
    // 2 sin(theta / 2) h |a| with theta = h^2 |alpha| (a perpendicular to the axis): h^3 |alpha| |a| (1 - theta^2 /
    // 24). With alpha = 10 rad/s^2, a = 2 m/s^2: theta <= 1e-5, so the closed form h^3 |alpha| |a| holds to 1e-11
    // relative; round-off is eps |V| over the error, 2e-9 relative at h = 0.1 ms. Asserted within 1e-8 relative at
    // h = 1 ms and 0.1 ms: the omission is third order, once per start from rest.
    const Eigen::Vector3d tau(0.0, 0.0, 0.01);
    const Eigen::Vector3d force(2.0, 0.0, 0.0);
    for (const double h : {1e-3, 1e-4}) {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d::Zero();
        model.bodies.push_back(mechsim::engine::test::free_body("body", 1.0, 1e-3 * Eigen::Matrix3d::Identity()));
        MultibodyProvider provider(model);
        State state{provider.neutral_positions(), Eigen::VectorXd::Zero(6), 0.0};
        SemiImplicitEuler integrator(step_of(h));
        provider.apply_body_wrench(0, tau, force);
        provider.step(integrator, state);
        const Eigen::Vector3d world = rotation_of(state.q, 3) * state.v.segment<3>(3);
        const double error = (world - (h * force)).norm();
        const double closed = h * h * h * (tau.norm() / 1e-3) * force.norm();
        WARN("ENG-011 start from rest, h " << h << " s: world velocity off the particle's step by " << error
                                           << " m/s, h^3 |alpha| |a| = " << closed << " m/s");
        CHECK(std::abs(error - closed) <= 1e-8 * closed);
    }
}

namespace {

// One coordinate, H = 2, c = 3, f = 5; transport_size 0 leaves DynamicsTerms::transport empty.
class TransportProvider final : public mechsim::engine::DynamicsProvider {
public:
    TransportProvider(Eigen::Index transport_size, double transport) : size_(transport_size), transport_(transport) {}
    [[nodiscard]] Eigen::Index position_size() const override { return 1; }
    [[nodiscard]] Eigen::Index velocity_size() const override { return 1; }
    void evaluate(double /*t*/, const Eigen::VectorXd& /*q*/, const Eigen::VectorXd& /*v*/,
                  mechsim::engine::DynamicsTerms& terms) const override {
        terms.mass = Eigen::MatrixXd::Constant(1, 1, 2.0);
        terms.bias = Eigen::VectorXd::Constant(1, 3.0);
        terms.force = Eigen::VectorXd::Constant(1, 5.0);
        terms.stiffness = Eigen::MatrixXd::Zero(1, 1);
        terms.damping = Eigen::MatrixXd::Zero(1, 1);
        if (size_ > 0) {
            terms.transport = Eigen::VectorXd::Constant(size_, transport_);
        }
    }
    [[nodiscard]] Eigen::VectorXd integrate_positions(const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                                      double h) const override {
        return q + (h * v);
    }

private:
    Eigen::Index size_;
    double transport_;
};

}  // namespace

TEST_CASE("free_joint: the default integrator leaves DynamicsTerms::transport out of its solve", "[ENG-011][ENG-003]") {
    // Brief M4-E15b item 3. H dv = h (f - (c - c_t)): with H = 2, c = 3, f = 5, h = 1 ms, dv = h (2 + c_t) / 2:
    // 1e-3 without a transport (empty, the arithmetic h (f - c) as before), 1.5e-3 with c_t = 1, exact in binary up
    // to the one rounding of h. A transport of the wrong size is an invalid model, named.
    const double h = StepConfig{}.h;
    for (const double transport : {0.0, 1.0}) {
        const TransportProvider provider(static_cast<Eigen::Index>(transport != 0.0), transport);
        SemiImplicitEuler integrator{StepConfig{}};
        State state{Eigen::VectorXd::Zero(1), Eigen::VectorXd::Zero(1), 0.0};
        static_cast<void>(integrator.step(provider, state));
        CHECK(state.v[0] == h * (2.0 + transport) / 2.0);
    }
    const TransportProvider wrong(2, 1.0);
    SemiImplicitEuler integrator{StepConfig{}};
    State state{Eigen::VectorXd::Zero(1), Eigen::VectorXd::Zero(1), 0.0};
    CHECK_THROWS_AS(integrator.step(wrong, state), mechsim::engine::InvalidModelError);
    CHECK(state.v[0] == 0.0);
}
