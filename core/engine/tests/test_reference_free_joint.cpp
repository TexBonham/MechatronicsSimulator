#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <utility>
#include <vector>

#include "contact_helpers.hpp"
#include "mechsim/engine/contact.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/multibody_provider.hpp"

using mechsim::engine::ContactModel;
using mechsim::engine::Geometry;
using mechsim::engine::MultibodyModel;
using mechsim::engine::MultibodyProvider;
using mechsim::engine::SemiImplicitEuler;
using mechsim::engine::State;
using mechsim::engine::StepConfig;
using mechsim::engine::test::floor_plane;
using mechsim::engine::test::free_body;
using mechsim::engine::test::geometry;
using mechsim::engine::test::solid_sphere_inertia;

// Brief M4-E15 (ENG-011, ENG-020, ENG-021): a Free body against a contact. Before the brief the default tier's Free
// position moved along R_n v_{n+1} while the velocity's frame turned, so a contact had to cancel a position shift of
// h^2 omega x V per step: a force m omega x V that does not shrink with h (m v^2 / r for a rolling sphere).

namespace {

constexpr double g = 9.81;             // m/s^2
constexpr double radius = 0.05;        // m
constexpr double mass = 1.0;           // kg
constexpr double stiffness = 1e5;      // K_n, N/m
constexpr double damping = 1e3;        // C_n, N s/m
constexpr double friction = 0.5;       // mu
constexpr double slope = 20.0 * std::numbers::pi / 180.0;

struct Rig {
    MultibodyProvider provider;
    State state;
    Eigen::Vector3d normal;  // plane normal, world
};

Rig ball_on(const Eigen::Matrix3d& plane_rotation, const Eigen::Vector3d& centre, const Eigen::Vector3d& omega,
            const Eigen::Vector3d& velocity) {
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -g);
    model.bodies.push_back(free_body("ball", mass, solid_sphere_inertia(mass, radius)));
    MultibodyProvider provider(model);
    Geometry ball = geometry("sphere", 0);
    ball.radius = radius;
    ContactModel contacts;
    contacts.geometries = {floor_plane(plane_rotation), ball};
    contacts.default_parameters.stiffness = stiffness;
    contacts.default_parameters.damping = damping;
    contacts.default_parameters.friction = friction;
    provider.set_contact_model(contacts);
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
    state.q.head<3>() = centre;
    state.v.head<3>() = omega;
    state.v.segment<3>(3) = velocity;
    return {std::move(provider), state, plane_rotation * Eigen::Vector3d::UnitZ()};
}

double normal_force(const Rig& rig) {
    double total = 0.0;
    for (const auto& contact : rig.provider.outputs().contacts) {
        total += std::abs(contact.force.dot(rig.normal));
    }
    return total;
}

Rig rolling_rig() {
    const Eigen::Matrix3d tilt = Eigen::AngleAxisd(slope, Eigen::Vector3d::UnitY()).toRotationMatrix();
    const Eigen::Vector3d n = tilt * Eigen::Vector3d::UnitZ();
    const double depth = mass * g * std::cos(slope) / stiffness;
    return ball_on(tilt, (radius - depth) * n, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
}

}  // namespace

TEST_CASE("rolling sphere on a slope: normal force m g cos a and acceleration (5/7) g sin a",
          "[ENG-011][ENG-020][ENG-021][reference]") {
    // 1 kg solid sphere, r = 0.05 m, on a 20 degree plane (K_n 1e5 N/m, C_n 1e3 N s/m), released at rest at the
    // static depth m g cos a / K_n. Rolling needs the friction (2/7) m g sin a = 0.958 N, mu >= (2/7) tan a = 0.104;
    // mu = 0.5 holds it. Closed form: the normal force is m g cos a = 9.218 N throughout (the centre moves parallel
    // to the plane, so the depth is constant and the damper carries nothing), and the acceleration along the slope
    // is (5/7) g sin a = 2.396 m/s^2. Regularised friction: below the slip velocity v_s = 1e-4 m/s the friction is
    // a damper mu N / v_s, so the contact creeps at the slip speed F v_s / (mu N) = 2.1e-5 m/s; constant while the
    // load is, it changes the velocity once (the start transient, a few steps at mu N / v_s = 4.6e4 N s/m against
    // 1 kg) and not the acceleration. Asserted: normal force within 1 percent at every step over 1 s, the mean
    // acceleration from 0.1 s to 1 s within 2 percent. Before the brief: the normal force read m g cos a + m v^2 / r
    // (28 N at 0.97 m/s, the brief's probe).
    Rig rig = rolling_rig();
    const Eigen::Matrix3d tilt = Eigen::AngleAxisd(slope, Eigen::Vector3d::UnitY()).toRotationMatrix();
    const Eigen::Vector3d down = tilt * Eigen::Vector3d::UnitX();
    REQUIRE(down.dot(Eigen::Vector3d(0.0, 0.0, -g)) > 0.0);
    SemiImplicitEuler integrator{StepConfig{}};
    const double target = mass * g * std::cos(slope);
    double worst = 0.0;
    double early = 0.0;
    for (int n = 0; n < 1000; ++n) {
        rig.provider.step(integrator, rig.state);
        worst = std::max(worst, std::abs(normal_force(rig) - target) / target);
        if (n == 99) {
            early = rig.provider.outputs().bodies[0].origin_velocity.dot(down);
        }
    }
    const double late = rig.provider.outputs().bodies[0].origin_velocity.dot(down);
    const double acceleration = (late - early) / 0.9;
    const double expected = 5.0 / 7.0 * g * std::sin(slope);
    std::printf("rolling sphere: normal force target %.6f N, worst %.3e relative; acceleration target %.6f m/s^2, "
                "measured %.6f m/s^2; end speed %.4f m/s\n",
                target, worst, expected, acceleration, late);
    CHECK(worst <= 0.01);
    CHECK(std::abs(acceleration - expected) <= 0.02 * expected);
}

TEST_CASE("rolling sphere: two runs are bit-identical", "[ENG-011][ENG-023][reference]") {
    Rig first = rolling_rig();
    Rig second = rolling_rig();
    SemiImplicitEuler a{StepConfig{}};
    SemiImplicitEuler b{StepConfig{}};
    for (int n = 0; n < 1000; ++n) {
        first.provider.step(a, first.state);
        second.provider.step(b, second.state);
        REQUIRE((first.state.q.array() == second.state.q.array()).all());
        REQUIRE((first.state.v.array() == second.state.v.array()).all());
    }
}

TEST_CASE("rolling sphere: the recorded reaction is the step's Newton-Euler balance against the contact force",
          "[ENG-011][ENG-020][reference]") {
    // Brief M4-E15b item 4. A Free root carries no joint, so its recorded reaction_wrench (world-aligned, about the
    // body origin, here the centre) is what the step's motion leaves unexplained by the recorded forces: the
    // contact's force F_c at the step start (outputs().contacts, force on the plane, so -F_c on the ball) and gravity.
    // The step's world com velocity is R_{n+1} v_{n+1} = R_n w (the carry; the first step starts at rest and is not
    // carried, ENG-011, so there V_1 = R_0 w is read from v_1 in the start frame) and the sphere's omega x I omega is
    // 0, so
    //   force = m (V_{n+1} - V_n) / h - m g + F_c,   torque = R_n I (omega_{n+1} - omega_n) / h - (p - x) x (-F_c).
    // It is not zero: the step's contact is implicit (K, D at q_n acting on the end rate), the record explicit, and
    // their difference is a real part of the balance (about 0.9 N in the first step's friction transient, 1e-10 N
    // rolling). Asserted at every step over 1 s: the recorded wrench equals the balance within 1e-9 of m g (and of m
    // g r for the torque): round-off of velocity differences of a few m/s over h, about 1e-12 N. With the carried
    // velocity in qdd (the parent commit) the reaction gained m (h / 2) omega x (omega x v) - h omega x F: 2.8 N at
    // 2.4 m/s here.
    Rig rig = rolling_rig();
    SemiImplicitEuler integrator{StepConfig{}};
    const double h = integrator.config().h;
    const Eigen::Vector3d gravity(0.0, 0.0, -g);
    const Eigen::Matrix3d inertia = solid_sphere_inertia(mass, radius);
    double force_error = 0.0;
    double torque_error = 0.0;
    double end_reaction = 0.0;
    for (int n = 0; n < 1000; ++n) {
        const State before = rig.state;
        rig.provider.step(integrator, rig.state);
        const Eigen::Quaterniond r0(before.q[3], before.q[4], before.q[5], before.q[6]);
        const Eigen::Quaterniond r1(rig.state.q[3], rig.state.q[4], rig.state.q[5], rig.state.q[6]);
        const Eigen::Vector3d v0 = r0.toRotationMatrix() * before.v.segment<3>(3);
        Eigen::Vector3d v1 = r1.toRotationMatrix() * rig.state.v.segment<3>(3);
        if ((before.v.array() == 0.0).all()) {
            v1 = r0.toRotationMatrix() * rig.state.v.segment<3>(3);
        }
        Eigen::Vector3d contact_force = Eigen::Vector3d::Zero();
        Eigen::Vector3d contact_torque = Eigen::Vector3d::Zero();
        for (const auto& contact : rig.provider.outputs().contacts) {
            contact_force -= contact.force;
            contact_torque -= (contact.point - before.q.head<3>()).cross(contact.force);
        }
        const Eigen::Vector3d force = (mass * (v1 - v0) / h) - (mass * gravity) - contact_force;
        const Eigen::Vector3d torque =
            (r0.toRotationMatrix() * (inertia * (rig.state.v.head<3>() - before.v.head<3>()) / h)) - contact_torque;
        const auto& wrench = rig.provider.outputs().joints[0].reaction_wrench;
        force_error = std::max(force_error, (wrench.tail<3>() - force).norm());
        torque_error = std::max(torque_error, (wrench.head<3>() - torque).norm());
        end_reaction = wrench.norm();
    }
    std::printf("rolling sphere reaction: largest departure from the balance %.3e N, %.3e N m; at 1 s |reaction| "
                "%.3e\n",
                force_error, torque_error, end_reaction);
    CHECK(force_error <= 1e-9 * mass * g);
    CHECK(torque_error <= 1e-9 * mass * g * radius);
}

TEST_CASE("rolling sphere: a backspin drop lands with the non-spinning drop's peak normal force",
          "[ENG-011][ENG-021][reference]") {
    // The sphere drops 0.1 m onto a level plane moving at 1 m/s along x, once with 40 rad/s of backspin about -y
    // and once without. The normal force is set by the vertical motion alone (friction on a sphere is tangential
    // and passes through the centre's height not at all), and the vertical motions agree: in flight the com is a
    // particle whatever the spin (the free-flight test), and in contact the normal row sees the depth and its rate.
    // Asserted: the two peaks within 1 percent. Before the brief the spinning sphere's path drifted vertically by
    // the transport h omega x V (40 m/s^2 equivalent here) before it landed.
    const Eigen::Vector3d centre(0.0, 0.0, radius + 0.1);
    const Eigen::Vector3d forward(1.0, 0.0, 0.0);
    const auto peak = [&](const Eigen::Vector3d& omega) {
        Rig rig = ball_on(Eigen::Matrix3d::Identity(), centre, omega, forward);
        SemiImplicitEuler integrator{StepConfig{}};
        double most = 0.0;
        for (int n = 0; n < 400; ++n) {
            rig.provider.step(integrator, rig.state);
            most = std::max(most, normal_force(rig));
        }
        return most;
    };
    const double still = peak(Eigen::Vector3d::Zero());
    const double spinning = peak(Eigen::Vector3d(0.0, -40.0, 0.0));
    std::printf("backspin drop: peak normal force without spin %.6f N, with 40 rad/s backspin %.6f N (%.3e relative)\n",
                still, spinning, (spinning - still) / still);
    CHECK(std::abs(spinning - still) <= 0.01 * still);
}
