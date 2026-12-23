#include <Eigen/Core>
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

#include "mechsim/engine/engine_error.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/joint_backlash.hpp"
#include "mechsim/engine/multibody_provider.hpp"
#include "mechsim/engine/transmission.hpp"

using namespace mechsim::engine;
using Catch::Matchers::ContainsSubstring;

// Joint backlash (ENG-015, brief M7-B1): the definition and its derivation are in joint_backlash.hpp. Every case with a
// closed form prints the target and the measured value.

namespace {

constexpr double gravity = 9.81;

StepConfig scheme(IntegratorScheme kind, double h) {
    StepConfig config;
    config.h = h;
    config.scheme = kind;
    return config;
}

std::string label(IntegratorScheme kind) {
    if (kind == IntegratorScheme::GeneralizedAlpha) {
        return "tier";
    }
    return "default";
}

Body sliding(std::string name, double mass, double backlash) {
    Body body;
    body.name = std::move(name);
    body.joint.type = JointType::Prismatic;
    body.joint.axis = Eigen::Vector3d::UnitZ();
    body.joint.backlash = Eigen::VectorXd::Constant(1, backlash);
    body.mass = mass;
    body.inertia = 1e-3 * Eigen::Matrix3d::Identity();
    return body;
}

Body turning(std::string name, double inertia, double backlash) {
    Body body;
    body.name = std::move(name);
    body.joint.type = JointType::Revolute;
    body.joint.axis = Eigen::Vector3d::UnitZ();
    body.joint.backlash = Eigen::VectorXd::Constant(1, backlash);
    body.mass = 1.0;
    body.inertia = inertia * Eigen::Matrix3d::Identity();
    return body;
}

MultibodyModel one_body(const Body& body, double down) {
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -down);
    model.bodies.push_back(body);
    return model;
}

State start_of(const MultibodyProvider& provider) {
    return State{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
}

struct Rig {
    MultibodyProvider provider;
    std::unique_ptr<Integrator> integrator;
    State state;

    Rig(const MultibodyModel& model, const StepConfig& config)
        : provider(model), integrator(make_integrator(config, provider)), state(start_of(provider)) {}

    void step() {
        provider.step(*integrator, state);
    }

    void step_with(double force) {
        provider.set_generalized_forces(Eigen::VectorXd::Constant(1, force));
        step();
    }
};

}  // namespace

// ===== Rest on a flank ===================================================

// Oracle 1. At rest the drive carries the load: K (e - s b / 2) = s m g, e = -q, so q = -s (b / 2 + m g / K), s the
// side the load presses to. A static state is an exact fixed point of both schemes (spring and damper at the end
// state), so what is left is the transient: the damper is critical, omega = sqrt(K / m) = 70.7 1/s, and after 1 s
// the amplitude is below (1 + omega t) e^(-omega t) = 1e-29 of the start; 1e-9 relative leaves round-off alone.
TEST_CASE("joint_backlash: a driven body rests b / 2 and the spring's sag below its rest, mirrored with the load",
          "[ENG-015]") {
    const IntegratorScheme kind = GENERATE(IntegratorScheme::BackwardEuler, IntegratorScheme::GeneralizedAlpha);
    const double down = GENERATE(gravity, -gravity);
    const double mass = 2.0;
    const double stiffness = 1e4;
    const double backlash = 2e-3;
    Rig rig(one_body(sliding("slide", mass, backlash), down), scheme(kind, 1e-3));
    rig.provider.set_joint_drive(0, 0, 0.0, stiffness, 2.0 * std::sqrt(stiffness * mass));
    for (int n = 0; n < 1000; ++n) {
        rig.step();
    }
    const double target = -std::copysign((0.5 * backlash) + (mass * gravity / stiffness), down);
    std::printf("ENG-015 rest (%s, g %+.2f): %.15g m, target %.15g m\n", label(kind).c_str(), down, rig.state.q[0],
                target);
    REQUIRE(std::abs(rig.state.q[0] / target - 1.0) <= 1e-9);
    REQUIRE(std::abs(rig.state.v[0]) <= 1e-12);
}

// The same on a revolute joint and on a planar joint's rotation (a drive reaches each, ENG-051), under a torque T held
// as an input: an input acts on the body, not through the part (joint_backlash.hpp, 3), so theta = b / 2 + T / K.
TEST_CASE("joint_backlash: a torque holds a driven rotation on its flank at b / 2 + T / K", "[ENG-015]") {
    const IntegratorScheme kind = GENERATE(IntegratorScheme::BackwardEuler, IntegratorScheme::GeneralizedAlpha);
    const bool planar = GENERATE(false, true);
    const double inertia = 1e-3;
    const double stiffness = 20.0;
    const double backlash = 0.02;
    const double torque = 0.5;
    Body body = turning("arm", inertia, backlash);
    Eigen::Index dof = 0;
    if (planar) {
        body.joint.type = JointType::Planar;
        body.joint.backlash = Eigen::Vector3d(0.0, 0.0, backlash);
        dof = 2;
    }
    Rig rig(one_body(body, 0.0), scheme(kind, 1e-3));
    rig.provider.set_joint_drive(0, dof, 0.0, stiffness, 2.0 * std::sqrt(stiffness * inertia));
    for (int n = 0; n < 1000; ++n) {
        Eigen::VectorXd input = Eigen::VectorXd::Zero(rig.provider.velocity_size());
        input[dof] = torque;
        rig.provider.set_generalized_forces(input);
        rig.step();
    }
    const double target = (0.5 * backlash) + (torque / stiffness);
    std::printf("ENG-015 rotation (%s, planar %d): %.15g rad, target %.15g rad\n", label(kind).c_str(),
                static_cast<int>(planar), rig.state.q[dof], target);
    REQUIRE(std::abs(rig.state.q[dof] / target - 1.0) <= 1e-9);
}

// ===== Crossing the gap ==================================================

namespace {

struct Flight {
    double time = 0.0;   // from leaving one flank to meeting the other, s
    double speed = 0.0;  // at the flank it leaves, m/s
};

// The flight of a body under the constant acceleration a from its first to its last recorded state inside the gap (s
// measured from the flank it leaves, positive along a), continued to both flanks along the scheme's own parabola.
// Default tier: v' = v + a h, s' = s + h v', so s(t) = s + u t + a t^2 / 2 through every step with u = v + a h / 2.
// Tier: Newmark's step is exact for a constant acceleration, u = v.
Flight flight(const std::vector<State>& inside, double from, double direction, double a, double gap, double h,
              IntegratorScheme kind) {
    double shift = 0.5 * a * h;
    if (kind == IntegratorScheme::GeneralizedAlpha) {
        shift = 0.0;
    }
    const State& first = inside.front();
    const State& last = inside.back();
    const double s_first = direction * (first.q[0] - from);
    const double s_last = direction * (last.q[0] - from);
    const double u_first = (direction * first.v[0]) + shift;
    const double u_last = (direction * last.v[0]) + shift;
    Flight out;
    out.speed = std::sqrt((u_first * u_first) - (2.0 * a * s_first));
    const double meet = std::sqrt((u_last * u_last) + (2.0 * a * (gap - s_last)));
    out.time = (last.t - first.t) + ((u_first - out.speed) / a) + ((meet - u_last) / a);
    return out;
}

// Gravity down, the body at rest on the drive's far flank (q = b / 2, one unit in the last place inside the gap, so
// no spring acts), falling until it meets the near one at -b / 2.
Flight fall_across(double backlash, double h, IntegratorScheme kind) {
    Rig rig(one_body(sliding("slide", 2.0, backlash), gravity), scheme(kind, h));
    rig.provider.set_joint_drive(0, 0, 0.0, 1e4, 0.0);
    const double half = 0.5 * backlash;
    const double start = std::nextafter(half, 0.0);
    rig.state.q[0] = start;
    std::vector<State> inside;
    while (std::abs(rig.state.q[0]) < half) {
        inside.push_back(rig.state);
        REQUIRE(inside.size() < 100000);
        rig.step();
    }
    REQUIRE(rig.state.q[0] < 0.0);
    return flight(inside, start, -1.0, gravity, start + half, h, kind);
}

}  // namespace

// Oracle 2, from rest: t = sqrt(2 b / a). Default tier: the scheme's parabola a t^2 / 2 + a h t / 2 = b gives t_h =
// sqrt(t^2 + h^2 / 4) - h / 2, an error e(h) = -h / 2 + h^2 / (8 t) - ..., in (-h / 2, 0), and e(h) / e(h / 2) = 2 (1 -
// h / (4 t) + ...) / (1 - h / (8 t) + ...) between 2 (1 - h / (4 t)) and 2: first order. Tier: exact for a constant
// acceleration, 1e-9 relative for the round-off of the position sums.
TEST_CASE("joint_backlash: from rest a body crosses the gap in sqrt(2 b / a)", "[ENG-015]") {
    const double backlash = 2e-3;
    const double target = std::sqrt(2.0 * backlash / gravity);
    std::vector<double> errors;
    for (const double h : {1e-3, 5e-4, 2.5e-4}) {
        const double measured = fall_across(backlash, h, IntegratorScheme::BackwardEuler).time;
        const double error = measured - target;
        std::printf("ENG-015 crossing from rest, h %.3g s: %.12g s, target %.12g s, error %.6g s (h / 2 %.6g)\n", h,
                    measured, target, error, 0.5 * h);
        REQUIRE(error < 0.0);
        REQUIRE(error > -0.5 * h);
        if (!errors.empty()) {
            const double ratio = errors.back() / error;
            std::printf("ENG-015 crossing from rest, error ratio %.6g\n", ratio);
            REQUIRE(ratio > 2.0 * (1.0 - (2.0 * h / (4.0 * target))));
            REQUIRE(ratio < 2.0);
        }
        errors.push_back(error);
    }
    const double tier = fall_across(backlash, 1e-3, IntegratorScheme::GeneralizedAlpha).time;
    std::printf("ENG-015 crossing from rest, tier: %.15g s, target %.15g s\n", tier, target);
    REQUIRE(std::abs(tier / target - 1.0) <= 1e-9);
}

// Oracle 2, general form. The body rests on one flank under a force F (sag F / K), then the force reverses. The spring
// and the force both push it off: m v0^2 / 2 = K (F / K)^2 / 2 + F (F / K), v0 = sqrt(3 / (K m)) F, and with a = F / m
// it meets the other flank after t = (sqrt(v0^2 + 2 a b) - v0) / a. Flight: from the speed it did leave with, the
// default tier's parabola has u = v + a h / 2 where the closed form has v, so its time is short by at most h / 2 (dt /
// dv = -a t / (v + a t) / a, above -1 / a); the tier's is exact (1e-9). Speed: the contact phase is backward Euler's on
// both tiers (the drive's flank is a unilateral row on the tier), so the error of v0 is first order in x = omega h: c1
// x (1 + O(x)), and halving h halves it, the ratio within 4 x of 2 for coefficients of order one (omega t = pi / 3 in
// contact; x = 0.0316 at the largest step).
TEST_CASE("joint_backlash: after a load reversal the body leaves one flank and meets the other in free flight",
          "[ENG-015]") {
    const IntegratorScheme kind = GENERATE(IntegratorScheme::BackwardEuler, IntegratorScheme::GeneralizedAlpha);
    const double mass = 2.0;
    const double stiffness = 2e3;
    const double backlash = 4e-3;
    const double force = 5.0;
    const double a = force / mass;
    const double omega = std::sqrt(stiffness / mass);
    const double v0 = std::sqrt(3.0 / (stiffness * mass)) * force;
    std::vector<double> errors;
    for (const double h : {1e-3, 5e-4, 2.5e-4}) {
        Rig rig(one_body(sliding("slide", mass, backlash), 0.0), scheme(kind, h));
        rig.provider.set_joint_drive(0, 0, 0.0, stiffness, 0.0);
        const double half = 0.5 * backlash;
        rig.state.q[0] = -(half + (force / stiffness));
        for (int n = 0; n < 10; ++n) {
            rig.step_with(-force);
        }
        REQUIRE(std::abs(rig.state.q[0] + half + (force / stiffness)) <= 1e-15);
        std::vector<State> inside;
        for (int n = 0; n < 100000 && rig.state.q[0] < half; ++n) {
            rig.step_with(force);
            if (std::abs(rig.state.q[0]) < half) {
                inside.push_back(rig.state);
            }
        }
        REQUIRE(inside.size() > 2);
        const Flight measured = flight(inside, -half, 1.0, a, backlash, h, kind);
        const double left = measured.speed;
        const double closed = (std::sqrt((left * left) + (2.0 * a * backlash)) - left) / a;
        const double target = (std::sqrt((v0 * v0) + (2.0 * a * backlash)) - v0) / a;
        double state_speed = left;
        if (kind == IntegratorScheme::BackwardEuler) {
            state_speed -= 0.5 * a * h;
        }
        const double from_state = (std::sqrt((state_speed * state_speed) + (2.0 * a * backlash)) - state_speed) / a;
        const double error = (left / v0) - 1.0;
        std::printf(
            "ENG-015 reversal (%s, h %.3g s): v0 %.9g m/s, target %.9g; flight %.12g s, from that speed "
            "%.12g s, closed form %.12g s\n",
            label(kind).c_str(), h, left, v0, measured.time, from_state, target);
        REQUIRE(std::abs(measured.time / closed - 1.0) <= 1e-9);
        REQUIRE(from_state - measured.time <= 0.5 * h);
        REQUIRE(from_state - measured.time >= -1e-9 * target);
        if (!errors.empty()) {
            const double ratio = errors.back() / error;
            std::printf("ENG-015 reversal (%s): speed error ratio %.6g\n", label(kind).c_str(), ratio);
            REQUIRE(std::abs(ratio - 2.0) <= 4.0 * omega * 2.0 * h);
        }
        errors.push_back(error);
    }
}

// ===== In series with a transmission =====================================

namespace {

MultibodyModel belt_rig(double belt_backlash, double joint_backlash) {
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
    model.bodies.push_back(turning("shaft", 1e-4, 0.0));
    model.bodies.push_back(sliding("carriage", 1.0, joint_backlash));
    Transmission belt;
    belt.input_body = 0;
    belt.output_body = 1;
    belt.ratio = 0.01;
    belt.efficiency = 0.9;
    belt.back_efficiency = 0.9;
    belt.stiffness = 1e5;
    belt.damping = 60.0;
    belt.backlash = belt_backlash;
    model.transmissions.push_back(belt);
    return model;
}

}  // namespace

// Oracle 3. The free plays add (joint_backlash.hpp, 1) and the engine adds them once, at construction, so the two
// models step the same numbers: bit for bit. The second-order tier refuses the joint's backlash by name. The shaft
// swings the carriage back and forth past gravity (the drive's rest amplitude 0.6 rad, 6 mm at the carriage, at 7
// Hz: 1.2 g), so it crosses the band both ways.
TEST_CASE("joint_backlash: a belt with b_t on a joint with b is the belt with b_t + b bit for bit",
          "[ENG-015][ENG-043]") {
    const IntegratorScheme kind = IntegratorScheme::BackwardEuler;
    const double belt = 3e-4;
    const double joint = 7e-4;
    const double h = 1e-3;
    Rig split(belt_rig(belt, joint), scheme(kind, h));
    Rig whole(belt_rig(belt + joint, 0.0), scheme(kind, h));
    int upper = 0;
    int lower = 0;
    int free = 0;
    for (int n = 1; n <= 1000; ++n) {
        const double rest = 0.6 * std::sin(2.0 * std::numbers::pi * 7.0 * n * h);
        for (Rig* rig : {&split, &whole}) {
            rig->provider.set_joint_drive(0, 0, rest, 50.0, 0.05);
            rig->step();
        }
        REQUIRE((split.state.q.array() == whole.state.q.array()).all());
        REQUIRE((split.state.v.array() == whole.state.v.array()).all());
        const TransmissionOutput out = split.provider.transmission_states(split.state.q, split.state.v)[0];
        REQUIRE(out.backlash_position <= 0.5 * (belt + joint));
        REQUIRE(out.backlash_position >= -0.5 * (belt + joint));
        if (!out.in_contact) {
            ++free;
        } else if (out.stretch > 0.0) {
            ++upper;
        } else {
            ++lower;
        }
    }
    std::printf("ENG-015 series (%s): steps on the upper flank %d, the lower %d, free %d\n", label(kind).c_str(), upper,
                lower, free);
    REQUIRE(upper > 0);
    REQUIRE(lower > 0);
    REQUIRE(free > 0);
    REQUIRE(split.provider.model().transmissions[0].backlash == belt);
}

TEST_CASE("joint_backlash: the second-order tier refuses a backlash behind a transmission", "[ENG-015][ENG-055]") {
    const StepConfig config = scheme(IntegratorScheme::GeneralizedAlpha, 1e-3);
    const MultibodyProvider refused(belt_rig(0.0, 7e-4));
    REQUIRE_THROWS_WITH(make_integrator(config, refused),
                        ContainsSubstring("generalized_alpha does not carry this element") &&
                            ContainsSubstring("joint backlash of body 1: carriage") &&
                            ContainsSubstring("in series with transmission 0"));
    MultibodyModel shaft_play = belt_rig(0.0, 0.0);
    shaft_play.bodies[0].joint.backlash = Eigen::VectorXd::Constant(1, 0.01);
    const MultibodyProvider carried(shaft_play);
    REQUIRE_NOTHROW(make_integrator(config, carried));
}

// ===== Energy ============================================================

// Oracle 4, no load: a body bouncing between a drive's flanks (D = 0). In the gap nothing acts and its speed is
// constant, exactly. Default tier (joint_backlash.hpp, Energy): a step that starts on a flank scales m v^2 / 2 + K d^2
// / 2 by 1 / (1 + x^2) with the linear spring, and the true spring is empty where d < 0, so the energy never exceeds
// that; the step that crosses into the flank may record at most x^2 of the kinetic energy as spring energy not yet
// paid. Tier: the flank's force is the end state's, so no step gains. Round-off 1e-12.
TEST_CASE("joint_backlash: a body bouncing between the flanks never gains energy", "[ENG-015]") {
    const IntegratorScheme kind = GENERATE(IntegratorScheme::BackwardEuler, IntegratorScheme::GeneralizedAlpha);
    const double x = GENERATE(0.05, 0.5, 5.0, 50.0);
    const double h = 1e-3;
    const double mass = 2.0;
    const double backlash = 1e-3;
    const double stiffness = mass * (x / h) * (x / h);
    const double half = 0.5 * backlash;
    Rig rig(one_body(sliding("slide", mass, backlash), 0.0), scheme(kind, h));
    rig.provider.set_joint_drive(0, 0, 0.0, stiffness, 0.0);
    rig.state.v[0] = 0.0713;
    const auto depth = [half](double q) { return std::max(std::abs(q) - half, 0.0); };
    double energy = 0.5 * mass * rig.state.v[0] * rig.state.v[0];
    double flying = energy;
    double largest = 0.0;
    int met = 0;
    for (int n = 0; n < 2000; ++n) {
        const State before = rig.state;
        rig.step();
        const double d = depth(rig.state.q[0]);
        const double after = (0.5 * mass * rig.state.v[0] * rig.state.v[0]) + (0.5 * stiffness * d * d);
        const bool inside = std::abs(before.q[0]) < half;
        if (inside && d == 0.0) {
            REQUIRE(rig.state.v[0] == before.v[0]);
        }
        if (inside && d > 0.0) {
            ++met;
        }
        if (kind == IntegratorScheme::BackwardEuler) {
            if (inside) {
                REQUIRE(after <= energy * (1.0 + (x * x)) * (1.0 + 1e-12));
            } else {
                REQUIRE(after <= (energy / (1.0 + (x * x))) * (1.0 + 1e-12));
            }
        } else {
            REQUIRE(after <= energy * (1.0 + 1e-12));
        }
        if (d == 0.0) {
            REQUIRE(after <= flying * (1.0 + 1e-12));
            flying = after;
        }
        largest = std::max(largest, after);
        energy = after;
    }
    std::printf("ENG-015 bounce (%s, omega h %.3g): %d meetings, energy %.6g J of 5.08369e-3 J, largest %.6g J\n",
                label(kind).c_str(), x, met, flying, largest);
    REQUIRE(met > 0);
}

// Oracle 4, under a load: in the gap the default scheme loses m a^2 h^2 / 2 per step, exactly (v' = v + a h, the load's
// work m a h v'), the tier nothing (a constant acceleration is Newmark's own case); round-off 1e-12 of the energy that
// changes hands, m a b. Over the whole run, dropped from the far flank onto the near one and bouncing, the energy never
// rises above the start's (tier), nor by more than the load's work over one step's overshoot m a h v, v^2 <= 2 a b, at
// a meeting (default, joint_backlash.hpp).
TEST_CASE("joint_backlash: under a load the gap costs the scheme's own loss and a flank adds none", "[ENG-015]") {
    const IntegratorScheme kind = GENERATE(IntegratorScheme::BackwardEuler, IntegratorScheme::GeneralizedAlpha);
    const double h = 1e-3;
    const double mass = 2.0;
    const double backlash = 4e-3;
    const double stiffness = 1e4;
    const double half = 0.5 * backlash;
    Rig rig(one_body(sliding("slide", mass, backlash), gravity), scheme(kind, h));
    rig.provider.set_joint_drive(0, 0, 0.0, stiffness, 0.0);
    rig.state.q[0] = std::nextafter(half, 0.0);
    const auto total = [&](const State& s) {
        const double d = std::max(std::abs(s.q[0]) - half, 0.0);
        return (0.5 * mass * s.v[0] * s.v[0]) + (mass * gravity * (s.q[0] + half)) + (0.5 * stiffness * d * d);
    };
    const double work = mass * gravity * backlash;
    const double start = total(rig.state);
    double loss = 0.5 * mass * gravity * gravity * h * h;
    double margin = mass * gravity * h * std::sqrt(2.0 * gravity * backlash);
    if (kind == IntegratorScheme::GeneralizedAlpha) {
        loss = 0.0;
        margin = 1e-12 * work;
    }
    double worst = 0.0;
    double rise = -work;
    int flown = 0;
    for (int n = 0; n < 2000; ++n) {
        const State before = rig.state;
        rig.step();
        if (std::abs(before.q[0]) < half && std::abs(rig.state.q[0]) < half) {
            ++flown;
            worst = std::max(worst, std::abs(total(rig.state) - total(before) + loss));
        }
        rise = std::max(rise, total(rig.state) - start);
    }
    std::printf(
        "ENG-015 gap energy (%s): loss per step %.6g J, off by at most %.3g J over %d steps; largest rise %.6g "
        "J, bound %.6g J\n",
        label(kind).c_str(), loss, worst, flown, rise, margin);
    REQUIRE(flown > 10);
    REQUIRE(worst <= 1e-12 * work);
    REQUIRE(rise <= margin);
}

// ===== Static start ======================================================

// Oracle 5 (ENG-054): from inside the gap, from the wrong flank and from the loaded one the static start ends on the
// flank the load presses to, at the rest of oracle 1 within the solve's 1e-9; the unloaded body in the gap is static
// where it stands. The pose then steps at rest on both tiers.
TEST_CASE("joint_backlash: a static start rests on the loaded flank", "[ENG-015][ENG-054]") {
    const IntegratorScheme kind = GENERATE(IntegratorScheme::BackwardEuler, IntegratorScheme::GeneralizedAlpha);
    const double down = GENERATE(gravity, -gravity);
    const double from = GENERATE(0.0, -1.5e-3, 1.5e-3);
    const double mass = 2.0;
    const double stiffness = 1e4;
    const double backlash = 2e-3;
    Rig rig(one_body(sliding("slide", mass, backlash), down), scheme(kind, 1e-3));
    rig.provider.set_joint_drive(0, 0, 0.0, stiffness, 10.0);
    rig.state.q[0] = from;
    const StaticStartResult result = rig.provider.static_start(rig.state);
    rig.provider.mark_static_start(rig.state);
    const double target = -std::copysign((0.5 * backlash) + (mass * gravity / stiffness), down);
    std::printf("ENG-015 static start (g %+.2f from %+.4g m): %.15g m, target %.15g m, %d solves\n", down, from,
                rig.state.q[0], target, result.iterations);
    REQUIRE(std::abs(rig.state.q[0] / target - 1.0) <= 1e-9);
    for (int n = 0; n < 200; ++n) {
        rig.step();
    }
    REQUIRE(std::abs(rig.state.q[0] / target - 1.0) <= 1e-9);
}

TEST_CASE("joint_backlash: a static start leaves an unloaded body in the gap where it is", "[ENG-015][ENG-054]") {
    Rig rig(one_body(sliding("slide", 2.0, 2e-3), 0.0), scheme(IntegratorScheme::BackwardEuler, 1e-3));
    rig.provider.set_joint_drive(0, 0, 0.0, 1e4, 10.0);
    rig.state.q[0] = 7e-4;
    static_cast<void>(rig.provider.static_start(rig.state));
    REQUIRE(rig.state.q[0] == 7e-4);
}

// A belt's series dead band under the static start: the shaft held by K_d at theta = n m g / K_d below its rest and
// the carriage (b_t + b) / 2 + m g / k further down.
TEST_CASE("joint_backlash: a static start rests a belt-held carriage on the series dead band's flank",
          "[ENG-015][ENG-054][ENG-043]") {
    const MultibodyModel model = belt_rig(3e-4, 7e-4);
    Rig rig(model, scheme(IntegratorScheme::BackwardEuler, 1e-3));
    const double hold = 50.0;
    rig.provider.set_joint_drive(0, 0, 0.0, hold, 0.05);
    static_cast<void>(rig.provider.static_start(rig.state));
    const double n = 0.01;
    const double target = -((n * n * gravity / hold) + 5e-4 + (gravity / 1e5));
    std::printf("ENG-015 static start, belt: %.15g m, target %.15g m\n", rig.state.q[1], target);
    REQUIRE(std::abs(rig.state.q[1] / target - 1.0) <= 1e-9);
}

// ===== What reads the drive ==============================================

// A drive inside its dead band holds nothing, so the driven DOF's published mode (ENG-051, pi omega h with omega^2 = K
// / m) is the undriven one's there, zero, and the drive's on a flank.
TEST_CASE("joint_backlash: the driven mode's scheme decay is published on a flank only", "[ENG-015][ENG-051]") {
    const double mass = 2.0;
    const double stiffness = 1e4;
    const double h = 1e-3;
    Rig rig(one_body(sliding("slide", mass, 2e-3), 0.0), scheme(IntegratorScheme::BackwardEuler, h));
    rig.provider.set_joint_drive(0, 0, 0.0, stiffness, 0.0);
    rig.step();
    REQUIRE(rig.provider.outputs().joints[0].scheme_decay[0] == 0.0);
    rig.state.q[0] = 2e-3;
    rig.step();
    const double target = std::numbers::pi * std::sqrt(stiffness / mass) * h;
    REQUIRE(std::abs(rig.provider.outputs().joints[0].scheme_decay[0] / target - 1.0) <= 1e-12);
}

// A self-locking screw reads its shaft's own torque T (ENG-044): T along the back-driving side releases the nut. The
// carriage's weight presses the shaft to turn negative; a drive whose rest lies at -0.05 rad pushes it that way and
// would lower the load, but inside the shaft joint's dead band of 0.2 rad it pushes nothing, T = 0, and the row holds
// the shaft exactly.
TEST_CASE("joint_backlash: a self-locking screw holds while its shaft's drive is inside the dead band",
          "[ENG-015][ENG-044]") {
    const double backlash = GENERATE(0.0, 0.2);
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
    model.bodies.push_back(turning("shaft", 1e-4, backlash));
    model.bodies.push_back(sliding("carriage", 1.0, 0.0));
    Transmission screw;
    screw.type = TransmissionType::LeadScrew;
    screw.input_body = 0;
    screw.output_body = 1;
    screw.ratio = 5e-3;
    screw.stiffness = 1e6;
    screw.self_locking = true;
    model.transmissions.push_back(screw);
    Rig rig(model, scheme(IntegratorScheme::BackwardEuler, 1e-3));
    rig.state.q[1] = -gravity / 1e6;
    rig.provider.set_joint_drive(0, 0, -0.05, 0.1, 0.0);
    for (int n = 0; n < 100; ++n) {
        rig.step();
    }
    if (backlash > 0.0) {
        REQUIRE(rig.state.q[0] == 0.0);
    } else {
        REQUIRE(rig.state.q[0] < -0.01);
    }
}

// A drive with a damper and no spring still acts only beyond the gap: at the flank v' = v / (1 + h D / m), inside it v.
TEST_CASE("joint_backlash: a drive's damper alone acts on a flank and not in the gap", "[ENG-015]") {
    const IntegratorScheme kind = GENERATE(IntegratorScheme::BackwardEuler, IntegratorScheme::GeneralizedAlpha);
    const double h = 1e-3;
    const double mass = 2.0;
    const double damping = 100.0;
    Rig rig(one_body(sliding("slide", mass, 2e-3), 0.0), scheme(kind, h));
    rig.provider.set_joint_drive(0, 0, 0.0, 0.0, damping);
    rig.state.v[0] = 0.1;
    rig.step();
    REQUIRE(rig.state.v[0] == 0.1);
    rig.state.q[0] = 1.5e-3;
    rig.step();
    REQUIRE(std::abs(rig.state.v[0] / (0.1 / (1.0 + (h * damping / mass))) - 1.0) <= 1e-12);
}

// ===== No backlash =======================================================

// Invariant 6: a joint stating a backlash of zero steps the numbers of a joint stating none.
TEST_CASE("joint_backlash: a backlash of zero is bit-identical to none", "[ENG-015]") {
    const IntegratorScheme kind = GENERATE(IntegratorScheme::BackwardEuler, IntegratorScheme::GeneralizedAlpha);
    const MultibodyModel zero = belt_rig(3e-4, 0.0);
    MultibodyModel none = zero;
    for (Body& body : none.bodies) {
        body.joint.backlash.resize(0);
    }
    Rig a(zero, scheme(kind, 1e-3));
    Rig b(none, scheme(kind, 1e-3));
    for (int n = 1; n <= 500; ++n) {
        const double rest = 0.6 * std::sin(0.044 * n);
        for (Rig* rig : {&a, &b}) {
            rig->provider.set_joint_drive(0, 0, rest, 50.0, 0.05);
            rig->step();
        }
        REQUIRE((a.state.q.array() == b.state.q.array()).all());
        REQUIRE((a.state.v.array() == b.state.v.array()).all());
    }
}

// ===== Refusals ==========================================================

TEST_CASE("joint_backlash: only a joint a drive or a transmission reaches takes one", "[ENG-015]") {
    for (const JointType type : {JointType::Fixed, JointType::Spherical, JointType::Free, JointType::Translation}) {
        Body body = sliding("slide", 1.0, 1e-3);
        body.joint.type = type;
        Eigen::Index dofs = 3;
        if (type == JointType::Free) {
            dofs = 6;
        }
        if (type == JointType::Fixed) {
            dofs = 1;
        }
        body.joint.backlash = Eigen::VectorXd::Constant(dofs, 1e-3);
        REQUIRE_THROWS_AS(MultibodyProvider(one_body(body, 0.0)), InvalidModelError);
    }
    for (const double value :
         {-1e-3, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
        REQUIRE_THROWS_AS(MultibodyProvider(one_body(sliding("slide", 1.0, value), 0.0)), InvalidModelError);
    }
    Body two = sliding("slide", 1.0, 1e-3);
    two.joint.backlash = Eigen::Vector2d(1e-3, 1e-3);
    REQUIRE_THROWS_AS(MultibodyProvider(one_body(two, 0.0)), InvalidModelError);
}

// Two holders would meet at the massless part behind the backlash (joint_backlash.hpp): refused, and allowed again
// with no backlash on the joint.
TEST_CASE("joint_backlash: a joint with a backlash takes one holder", "[ENG-015]") {
    MultibodyModel model = belt_rig(0.0, 1e-3);
    MultibodyProvider driven(model);
    REQUIRE_THROWS_WITH(driven.set_joint_drive(1, 0, 0.0, 1e3, 0.0),
                        ContainsSubstring("body 1: carriage") && ContainsSubstring("output of transmission 0"));
    REQUIRE_NOTHROW(driven.set_joint_drive(0, 0, 0.0, 1e3, 0.0));
    model.bodies.push_back(turning("shaft two", 1e-4, 0.0));
    Transmission second = model.transmissions[0];
    second.input_body = 2;
    model.transmissions.push_back(second);
    REQUIRE_THROWS_WITH(MultibodyProvider(model),
                        ContainsSubstring("body 1") && ContainsSubstring("output of transmissions 0 and 1"));
    model.bodies[1].joint.backlash.resize(0);
    MultibodyProvider plain(model);
    REQUIRE_NOTHROW(plain.set_joint_drive(1, 0, 0.0, 1e3, 0.0));
}
