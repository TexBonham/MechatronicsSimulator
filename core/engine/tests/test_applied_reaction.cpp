#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <numbers>
#include <vector>

#include "carried_helpers.hpp"
#include "contact_helpers.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/multibody_model.hpp"
#include "mechsim/engine/multibody_provider.hpp"
#include "mechsim/engine/rope.hpp"
#include "mechsim/engine/transmission.hpp"
#include "reaction_helpers.hpp"
#include "rope_helpers.hpp"

using mechsim::engine::Body;
using mechsim::engine::ContactModel;
using mechsim::engine::ContactOutput;
using mechsim::engine::Drag;
using mechsim::engine::DragShape;
using mechsim::engine::Geometry;
using mechsim::engine::IntegratorScheme;
using mechsim::engine::JointOutput;
using mechsim::engine::JointType;
using mechsim::engine::MultibodyModel;
using mechsim::engine::MultibodyProvider;
using mechsim::engine::PayloadOutput;
using mechsim::engine::Rope;
using mechsim::engine::SemiImplicitEuler;
using mechsim::engine::State;
using mechsim::engine::StepConfig;
using mechsim::engine::WeldGains;
using mechsim::engine::test::add_bob;
using mechsim::engine::test::Balance;
using mechsim::engine::test::free_body;
using mechsim::engine::test::geometry;
using mechsim::engine::test::gravity;
using mechsim::engine::test::Inputs;
using mechsim::engine::test::joint_of;
using mechsim::engine::test::mass_of;
using mechsim::engine::test::slide;
using mechsim::engine::test::solid_box_inertia;
using mechsim::engine::test::start_of;
using mechsim::engine::test::Watch;
using mechsim::engine::test::watch_balance;

// What a step records of a payload weld's, a contact's and the air's force (ENG-020, ENG-035, ENG-053, brief M9-E2).
// The oracles are the balance of test_rope_reaction.cpp, (1) and (2) there, and closed forms of one backward Euler
// step.
//
// Round-off. The balance is an identity of the step's own equation, and solving that leaves at most about 3 n eps T of
// it (LU's backward error; n the velocity DOFs, eps = 2^-53, T the equation's largest term). The 1e-9 of the peak is a
// margin over that, with T and n in the tolerance cells of ENG-013, ENG-020, ENG-035 and ENG-053: the narrowest is the
// air's, 5.2e-11 N against 9.8e-9 N; the 2 kg weld at 1 kHz made at 1 m/s has T = m (1 + w h)^2 v / h = 1.1e5 N. The
// pose error's own rounding (1e-16 m times 7.9e7 N/m) is in the force the step applied and in the record alike.
//
// Closed forms, one degree of freedom, load M, h the step.
// (a) Weld (k = M w^2, d = 2 M w, no error at the start) made at relative speed v on a payload under the pull M a:
//     M (v_1 - v) / h = M a - d v_1 - k h v_1, so v_1 = (v + h a) / (1 + w h)^2; the weld applied M ((v_1 - v) / h -
//     a). The spin about a principal axis is the same equation with the inertia for M and no pull.
// (b) Contact point at depth z, opening rate u, pressed by M g: N = K (z - h u_1) - C u_1 and M (u_1 - u) / h = N - M g
//     give u_1 = (M u + h (K z - M g)) / (M + h C + h^2 K) while K z - C u > 0. Across it, on a body that cannot turn,
//     s_1 = s / (1 + h D_f / M), D_f = mu (K z - C u) / max(|s|, v_s), and the friction applied is -D_f s_1.
// (c) Air on a body held by a spring K_s from x, relative to a wind w along x, k = c |v - w|:
//     v_1 = (M v + h (k w - K_s x)) / (M + h k + h^2 K_s); the joint carries -K_s (x + h v_1) = M (v_1 - v) / h
//     + k (v_1 - w).

namespace {

constexpr double step_length = 1e-3;
constexpr double bound = 1e-9;
constexpr double rho = 1.2;                                // kg/m^3
const double weld_rate = 2.0 * std::numbers::pi * 1000.0;  // w of the default weld, 1/s

Eigen::Vector3d down() {
    return {0.0, 0.0, -gravity};
}

Drag area_drag(double area) {
    Drag drag;
    drag.shape = DragShape::Area;
    drag.coefficient = 1.0;
    drag.area = area;
    return drag;
}

void check(const char* what, const Balance& balance, double load) {
    std::printf("[M9-E2] %s: worst joint %.3e N or N m, roots %.3e N, bound %.3e\n", what, balance.joint, balance.root,
                bound * load);
    CHECK(balance.joint <= bound * load);
    CHECK(balance.root <= bound * load);
}

// Largest abs(recorded weld force - m (a - g)) of a payload that nothing else touches, and the largest recorded force.
struct WeldReading {
    double worst = 0.0;
    double peak = 0.0;
};

void read_weld(WeldReading& reading, const MultibodyProvider& provider, const std::vector<Eigen::Vector3d>& before,
               const std::vector<Eigen::Vector3d>& after, double h) {
    for (const PayloadOutput& p : provider.outputs().payloads) {
        const auto body = static_cast<std::size_t>(p.body);
        const Eigen::Vector3d load =
            mass_of(provider.model(), p.body) * ((after[body] - before[body]) / h - provider.model().gravity);
        reading.worst = std::max(reading.worst, (p.force - load).norm());
        reading.peak = std::max(reading.peak, p.force.norm());
    }
}

}  // namespace

// ===== Payload weld ======================================================

// A carriage driven along x, a hook on an undriven hinge (its center of mass on the hinge), a 2 kg payload on a Free
// joint 0.2 m below the hinge and off it, its center of mass off its origin, welded to the hook at the first step at
// relative speed v (and, for v > 0, spinning). All start at 0.2 m/s along x: a body on a Free joint that leaves rest
// while it turns is off its own reaction in that step by its frame's turn (ENG-011; tested in test_rope_reaction.cpp).
// The hinge's and the free joint's zeros take the weld's moment with its force on either side; the carriage holds the
// sum of m (a - g). Held 0.3 s, made 3.5 kg, held 0.2 s, released, 0.1 s of free fall.
TEST_CASE("applied reaction: a payload caught, held, changed and released balances in every step", "[ENG-035]") {
    for (const double speed : {0.0, 0.1, 1.0}) {
        for (const bool gains : {false, true}) {
            MultibodyModel model;
            model.gravity = down();
            model.bodies.push_back(slide("carriage", -1, Eigen::Vector3d::UnitX(), 2.0));
            Body hook;
            hook.name = "hook";
            hook.parent = 0;
            hook.joint.type = JointType::Revolute;
            hook.joint.axis = Eigen::Vector3d::UnitY();
            hook.mass = 0.5;
            hook.inertia = 5e-3 * Eigen::Matrix3d::Identity();
            model.bodies.push_back(hook);
            Body payload = free_body("payload", 2.0, Eigen::Vector3d(4e-3, 6e-3, 8e-3).asDiagonal());
            payload.joint.position = Eigen::Vector3d(0.03, 0.01, -0.2);
            payload.com = Eigen::Vector3d(0.01, 0.02, -0.03);
            model.bodies.push_back(payload);
            MultibodyProvider provider(model);
            State state = start_of(provider);
            const Eigen::Index v = provider.velocity_offset(2);
            state.v.segment<3>(v) = speed * Eigen::Vector3d(3.0, -2.0, 5.0);
            state.v[0] = 0.2;
            state.v.segment<3>(v + 3) = Eigen::Vector3d(0.2, 0.0, 0.0) + speed * Eigen::Vector3d(0.6, 0.0, -0.8);
            provider.set_attachment(2, 1, true, state.q);
            if (gains) {
                WeldGains stiff;
                stiff.stiffness = 5e5;
                stiff.damping = 700.0;
                stiff.rotational_stiffness = Eigen::Vector3d(900.0, 1100.0, 1300.0).asDiagonal();
                stiff.rotational_damping = Eigen::Vector3d(1.5, 1.7, 1.9).asDiagonal();
                provider.set_weld_gains(2, stiff);
            }
            WeldReading weld;
            Watch watch{{0}, {0}};
            watch.seen = [&weld](int, const MultibodyProvider& p, const std::vector<Eigen::Vector3d>& before,
                                 const std::vector<Eigen::Vector3d>& after) {
                read_weld(weld, p, before, after, step_length);
            };
            const Inputs drive = [&state](int n, MultibodyProvider& p, Eigen::VectorXd&) {
                p.set_joint_drive(0, 0, 0.02 * std::sin(0.02 * n), 4e3, 100.0);
                if (n == 300) {
                    p.set_body_mass(2, 3.5);
                }
                if (n == 500) {
                    p.set_attachment(2, 1, false, state.q);
                }
            };
            const Balance balance = watch_balance(provider, state, step_length, 600, watch, drive);
            const double load = std::max(2.0 * gravity, weld.peak);
            std::printf(
                "  relative speed %g m/s, explicit gains %d: peak weld force %.6g N, worst against m (a - g) %.3e N\n",
                speed, static_cast<int>(gains), weld.peak, weld.worst);
            check("payload weld", balance, load);
            CHECK(weld.worst <= bound * load);
            CHECK(weld.peak > 2.0 * gravity * 0.9);
            CHECK(provider.outputs().payloads[0].force.isZero());
        }
    }
}

TEST_CASE("applied reaction: the first step of a weld made at speed is backward Euler's closed form", "[ENG-035]") {
    for (const double h : {step_length, 0.1 * step_length}) {
        for (const double speed : {0.0, 0.1, 1.0}) {
            MultibodyModel model;
            model.gravity = down();
            Body carrier;
            carrier.name = "carrier";
            carrier.joint.type = JointType::Fixed;
            carrier.mass = 1.0;
            carrier.inertia = 1e-3 * Eigen::Matrix3d::Identity();
            model.bodies.push_back(carrier);
            Body payload = free_body("payload", 2.0, Eigen::Vector3d(4e-3, 6e-3, 8e-3).asDiagonal());
            payload.joint.position = Eigen::Vector3d(0.0, 0.0, -0.2);
            model.bodies.push_back(payload);
            MultibodyProvider provider(model);
            State state = start_of(provider);
            const double spin = 10.0 * speed;
            state.v[2] = spin;
            state.v[5] = -speed;
            provider.set_attachment(1, 0, true, state.q);
            SemiImplicitEuler integrator(StepConfig{h});
            static_cast<void>(provider.step(integrator, state));
            const double slow = 1.0 / ((1.0 + weld_rate * h) * (1.0 + weld_rate * h));
            const double solved = (-speed - h * gravity) * slow;
            const double force = 2.0 * ((solved + speed) / h + gravity);
            const double moment = -8e-3 * spin * (slow - 1.0) / h;
            const double reading = provider.outputs().payloads[0].force.z();
            const JointOutput& held = joint_of(provider, 0);
            const double load = std::max(2.0 * gravity, force);
            std::printf(
                "[ENG-035] weld made at %g m/s, h %g s: reads %.9g N, closed form %.9g N (at the step's start %.6g N); "
                "moment %.9g N m, closed form %.9g N m\n",
                speed, h, reading, force, 4.0 * weld_rate * speed, -held.reaction_wrench[2], moment);
            CHECK(std::abs(state.v[5] - solved) <= bound * std::abs(solved));
            CHECK(std::abs(reading - force) <= bound * load);
            CHECK(std::abs(held.reaction_wrench[5] - gravity - force) <= bound * load);
            CHECK(std::abs(held.reaction_wrench[2] + moment) <= bound * std::max(1.0, std::abs(moment)));
        }
    }
}

// INT-030 reads PayloadOutput::force against a fastening's breaking load. On a carrier at rest the relative rate's map
// does not change, so step n applied -k (e_n + h r_(n+1)) - d r_(n+1) = -k e_(n+1) - d r_(n+1), which is the law at the
// start of step n + 1: the readings are those of the step's start one step earlier, without the first, -d v, that never
// acted. So a limit no start reading passed is passed by none of these, and a limit between the largest force applied
// and -d v, which broke the fastening at the instant it was made, does not.
TEST_CASE("applied reaction: a fastening just under its limit holds a weld made at speed", "[ENG-035][INT-030]") {
    for (const double speed : {0.0, 0.1, 1.0}) {
        for (const bool explicit_gains : {false, true}) {
            double k = 2.0 * weld_rate * weld_rate;
            double d = 4.0 * weld_rate;
            MultibodyModel model;
            model.gravity = down();
            model.bodies.push_back(free_body("payload", 2.0, solid_box_inertia(2.0, {0.05, 0.05, 0.05})));
            MultibodyProvider provider(model);
            State state = start_of(provider);
            state.v[5] = -speed;
            provider.set_attachment(0, -1, true, state.q);
            if (explicit_gains) {
                k = 5e5;
                d = std::sqrt(2.0 * k *
                              2.0);  // damping ratio 1 / sqrt(2), the softest a composite weld takes (INT-030)
                WeldGains gains;
                gains.stiffness = k;
                gains.damping = d;
                gains.rotational_stiffness = 1e3 * Eigen::Matrix3d::Identity();
                gains.rotational_damping = 2.0 * Eigen::Matrix3d::Identity();
                provider.set_weld_gains(0, gains);
            }
            SemiImplicitEuler integrator(StepConfig{step_length});
            const double h = step_length;
            double offset = 0.0;
            double rate = -speed;
            const double made = -d * rate;
            double largest_law = made;
            double largest_applied = 0.0;
            double largest_reading = 0.0;
            double worst = 0.0;
            for (int n = 0; n < 200; ++n) {
                rate = (2.0 * rate - h * (2.0 * gravity + k * offset)) / (2.0 + h * d + h * h * k);
                offset += h * rate;
                const double law = -k * offset - d * rate;
                static_cast<void>(provider.step(integrator, state));
                const double reading = provider.outputs().payloads[0].force.norm();
                worst = std::max(worst, std::abs(reading - std::abs(law)));
                largest_law = std::max(largest_law, std::abs(law));
                largest_applied = std::max(largest_applied, std::abs(law));
                largest_reading = std::max(largest_reading, reading);
            }
            std::printf(
                "[ENG-035][INT-030] weld at %g m/s, explicit gains %d: largest reading %.9g N, largest the law reaches "
                "from the first step's end on %.9g N, with the start's %.9g N; worst %.3e N\n",
                speed, static_cast<int>(explicit_gains), largest_reading, largest_applied, largest_law, worst);
            CHECK(worst <= bound * std::max(2.0 * gravity, largest_applied));
            CHECK(largest_reading <= largest_law * (1.0 + bound));
            if (speed > 0.0) {
                CHECK(largest_reading < made);
            }
        }
    }
}

// ===== Contact ===========================================================

// A 1 kg box dropped with a turn and 0.6 m/s sideways onto a 3 kg plate that hangs by a spring on an undriven carriage
// free along x: the first contact, the ring, the slide until friction has brought the two together, rest, and at the
// low damping every step in which a contact opens. The carriage's zero along x is the friction, the box's zeros the
// contact points' force and moment; the carriage holds the sum of m (a - g).
TEST_CASE("applied reaction: a drop onto a hung plate balances from the first contact to rest", "[ENG-020]") {
    struct Pair {
        double damping;
        double drop;
    };
    for (const Pair& pair : {Pair{30.0, 0.02}, Pair{200.0, 0.02}, Pair{1000.0, 0.005}}) {
        MultibodyModel model;
        model.gravity = down();
        model.bodies.push_back(slide("carriage", -1, Eigen::Vector3d::UnitX(), 2.0));
        Body plate = slide("plate", 0, Eigen::Vector3d::UnitZ(), 3.0);
        plate.joint.stiffness = Eigen::VectorXd::Constant(1, 2e4);
        plate.joint.damping = Eigen::VectorXd::Constant(1, 60.0);
        model.bodies.push_back(plate);
        const Eigen::Vector3d half(0.05, 0.04, 0.03);
        Body box = free_body("box", 1.0, solid_box_inertia(1.0, half));
        box.joint.position = Eigen::Vector3d(-0.1, 0.0, 0.01 + pair.drop + half.z());
        model.bodies.push_back(box);
        MultibodyProvider provider(model);
        ContactModel contacts;
        Geometry top = geometry("box", 1);
        top.size = Eigen::Vector3d(1.0, 1.0, 0.02);
        contacts.geometries.push_back(top);
        Geometry block = geometry("box", 2);
        block.size = 2.0 * half;
        contacts.geometries.push_back(block);
        contacts.default_parameters = {1e5, pair.damping, 0.4};
        provider.set_contact_model(contacts);
        State state = start_of(provider);
        state.q[provider.position_offset(1)] = -3.0 * gravity / 2e4;
        const Eigen::Index v = provider.velocity_offset(2);
        state.v.segment<3>(v) = Eigen::Vector3d(0.8, 0.3, 0.2);
        state.v.segment<3>(v + 3) = Eigen::Vector3d(0.6, 0.1, 0.0);
        int touching = 0;
        int sliding = 0;
        int pulling = 0;
        int openings = 0;
        double peak = 0.0;
        double pull = 0.0;
        double worst = 0.0;
        double slip_end = 0.0;
        int pushing_before = 0;
        Watch watch{{1}, {0}};
        watch.seen = [&](int, const MultibodyProvider& p, const std::vector<Eigen::Vector3d>& before,
                         const std::vector<Eigen::Vector3d>& after) {
            Eigen::Vector3d on_box = Eigen::Vector3d::Zero();
            int acting = 0;
            for (const ContactOutput& c : p.outputs().contacts) {
                if (!c.force.isZero(0.0)) {
                    ++acting;
                }
                double side = 1.0;
                if (c.body_b == 2) {
                    side = -1.0;
                }
                on_box += side * c.force;
                // On body a along -n is a push, a to b.
                pull = std::max(pull, c.force.dot(c.normal));
            }
            const Eigen::Vector3d load = (after[2] - before[2]) / step_length - p.model().gravity;
            worst = std::max(worst, (on_box - load).norm());
            peak = std::max(peak, on_box.norm());
            if (acting > 0) {
                ++touching;
            }
            if (acting < pushing_before) {
                ++openings;
            }
            pushing_before = acting;
            if (on_box.z() < 0.0) {
                ++pulling;
            }
            slip_end = (after[2] - after[1]).head<2>().norm();
            if (acting > 0 && slip_end > 1e-2) {
                ++sliding;
            }
        };
        const Balance balance = watch_balance(provider, state, step_length, 2000, watch, {});
        const double load = std::max(gravity, peak);
        std::printf(
            "  C %g N s/m, drop %g m: %d steps touching, %d sliding, %d in which a point let go, %d pulling as a "
            "whole; peak %.6g N, "
            "largest pull of a point %.6g N, slip at the end %.3e m/s; contacts against m (a - g) %.3e N\n",
            pair.damping, pair.drop, touching, sliding, openings, pulling, peak, pull, slip_end, worst);
        check("drop onto a hung plate", balance, load);
        CHECK(worst <= bound * load);
        CHECK(touching > 1000);
        CHECK(sliding > 20);
        CHECK(openings > 0);
        CHECK(slip_end < 1e-3);
        CHECK(peak > 3.0 * gravity);
        if (pair.damping < 100.0) {
            CHECK(pull > 0.0);
        }
    }
}

// One contact step by (b): a 2 kg ball that cannot turn on a floor in the world, closing after a 20 mm drop, resting,
// and opening, where it pulls by less than h K u; the friction with it. The floor is the world, so the reading is the
// contact's own; the hung plate above carries it to a joint.
TEST_CASE("applied reaction: one contact step is backward Euler's closed form, the pull of an opening one included",
          "[ENG-020]") {
    struct Start {
        double depth;
        double rate;  // opening, m/s
        double slip;  // m/s
    };
    const double mass = 2.0;
    const double k = 1e5;
    const double c = 200.0;
    const double mu = 0.4;
    const double h = step_length;
    const double fall = std::sqrt(2.0 * gravity * 0.02);
    for (const Start& start : {Start{4e-4, -fall, 0.0}, Start{4e-4, -fall, 0.7}, Start{mass * gravity / k, 0.0, 5e-5},
                               Start{1e-3, 0.4, 0.0}, Start{1e-3, 0.4, 0.7}, Start{1e-3, 0.6, 0.0}}) {
        MultibodyModel model;
        model.gravity = down();
        const double radius = 0.05;
        static_cast<void>(add_bob(model, Eigen::Vector3d(0.0, 0.0, radius - start.depth), mass));
        MultibodyProvider provider(model);
        ContactModel contacts;
        contacts.geometries.push_back(mechsim::engine::test::floor_plane());
        Geometry ball = geometry("sphere", 0);
        ball.radius = radius;
        contacts.geometries.push_back(ball);
        contacts.default_parameters = {k, c, mu};
        provider.set_contact_model(contacts);
        State state = start_of(provider);
        state.v = Eigen::Vector3d(start.slip, 0.0, start.rate);
        SemiImplicitEuler integrator(StepConfig{h});
        static_cast<void>(provider.step(integrator, state));
        const double lambda = k * start.depth - c * start.rate;
        double normal = 0.0;
        double friction = 0.0;
        if (lambda > 0.0) {
            const double solved =
                (mass * start.rate + h * (k * start.depth - mass * gravity)) / (mass + h * c + h * h * k);
            normal = k * (start.depth - h * solved) - c * solved;
            const double rate = mu * lambda / std::max(start.slip, 1e-4);
            friction = -rate * start.slip / (1.0 + h * rate / mass);
        }
        REQUIRE(provider.outputs().contacts.size() == 1);
        const ContactOutput& out = provider.outputs().contacts[0];
        double side = 1.0;
        if (out.body_b == 0) {
            side = -1.0;
        }
        const Eigen::Vector3d reading = side * out.force;
        const double load = std::max(mass * gravity, std::abs(normal));
        std::printf(
            "[ENG-020] contact step, depth %g m, opening at %.4g m/s, slip %g m/s: normal %.9g N, closed form %.9g N "
            "(at the start %.6g N, a pull at most %.6g N); friction %.9g N, closed form %.9g N\n",
            start.depth, start.rate, start.slip, reading.z(), normal, std::max(lambda, 0.0),
            h * k * std::max(start.rate, 0.0), reading.x(), friction);
        CHECK(std::abs(reading.z() - normal) <= bound * load);
        CHECK(std::abs(reading.x() - friction) <= bound * load);
        CHECK(std::abs(reading.y()) <= bound * load);
        CHECK(reading.z() >= -h * k * std::max(start.rate, 0.0));
        CHECK(std::abs((state.v[2] - start.rate) * mass / h + mass * gravity - normal) <= bound * load);
        if (start.rate == 0.4) {
            CHECK(normal < -10.0);
        }
        if (start.rate == 0.6) {
            CHECK(reading.isZero());
        }
    }
}

// ===== Air ===============================================================

// A body on a Free joint, turning, its center of mass off its origin, falls through the air from rest or at its
// terminal speed: gravity and the air are all that act on it, so its joint reads zero. A second one hangs from a
// carriage on a rope with drag of eight segments; the carriage holds the sum of m (a - g) less the air's force, which
// the test forms itself from the motion.
TEST_CASE("applied reaction: a body in the air and a rope with drag balance in every step", "[ENG-053]") {
    for (const Eigen::Vector3d& wind : {Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(3.0, -1.0, 0.5)}) {
        for (const bool terminal : {false, true}) {
            const double area = 2.0 * gravity / (rho * 9.0);  // (1/2) rho A v_t^2 = m g at 3 m/s for 1 kg
            MultibodyModel model;
            model.gravity = down();
            model.air_density = rho;
            model.wind = wind;
            model.bodies.push_back(slide("carriage", -1, Eigen::Vector3d::UnitX(), 2.0));
            Body faller = free_body("faller", 1.0, Eigen::Vector3d(2e-3, 3e-3, 4e-3).asDiagonal());
            faller.com = Eigen::Vector3d(0.02, 0.0, 0.01);
            faller.drag = area_drag(area);
            model.bodies.push_back(faller);
            const Eigen::Vector3d end(0.4, 0.0, -0.9);
            const Eigen::Index load = add_bob(model, end, 1.0);
            model.bodies[static_cast<std::size_t>(load)].drag = area_drag(0.05);
            Rope rope;
            rope.from_body = 0;
            rope.to_body = load;
            rope.segments = 8;
            rope.axial_rigidity = 2e5;
            rope.damping = 20.0;
            rope.mass_per_length = 0.02;
            rope.rest_length = 1.0;
            rope.drag_coefficient = 1.2;
            rope.diameter = 0.01;
            static_cast<void>(add_rope(model, rope, Eigen::Vector3d::Zero(), end));
            MultibodyProvider provider(model);
            State state = start_of(provider);
            const Eigen::Index v = provider.velocity_offset(1);
            if (terminal) {
                state.v.segment<3>(v + 3) = wind + Eigen::Vector3d(0.0, 0.0, -3.0);
            } else {
                state.v.segment<3>(v) = Eigen::Vector3d(2.0, -1.0, 3.0);
            }
            const Eigen::Vector3d first = state.v.segment<3>(v + 3) - wind;
            const Balance balance = watch_balance(provider, state, step_length, 800, Watch{{}, {0}}, {});
            const std::vector<Eigen::Vector3d> now = mechsim::engine::test::com_velocities(provider, state);
            std::printf(
                "  wind (%g, %g, %g) m/s, terminal %d: relative speed %.6g m/s at the start, %.6g m/s at the end\n",
                wind.x(), wind.y(), wind.z(), static_cast<int>(terminal), first.norm(), (now[1] - wind).norm());
            check("in the air", balance, gravity);
            if (terminal) {
                CHECK(std::abs((now[1] - wind).norm() - 3.0) <= bound);
            }
        }
    }
}

TEST_CASE("applied reaction: one step in the air is backward Euler's closed form", "[ENG-053]") {
    for (const double wind : {0.0, -4.0}) {
        for (const double start_speed : {6.0, 0.0, -4.0}) {
            MultibodyModel model;
            model.gravity = Eigen::Vector3d::Zero();
            model.air_density = rho;
            model.wind = Eigen::Vector3d(wind, 0.0, 0.0);
            const double mass = 1.5;
            const double spring = 900.0;
            Body body = slide("body", -1, Eigen::Vector3d::UnitX(), mass);
            body.joint.stiffness = Eigen::VectorXd::Constant(1, spring);
            body.drag = area_drag(0.5);
            model.bodies.push_back(body);
            MultibodyProvider provider(model);
            State state = start_of(provider);
            state.q[0] = 0.01;
            state.v[0] = start_speed;
            const double h = step_length;
            SemiImplicitEuler integrator(StepConfig{h});
            static_cast<void>(provider.step(integrator, state));
            const double k = 0.5 * rho * 0.5 * std::abs(start_speed - wind);
            const double solved =
                (mass * start_speed + h * (k * wind - spring * 0.01)) / (mass + h * k + h * h * spring);
            const double force = -spring * (0.01 + h * solved);
            const double reading = joint_of(provider, 0).generalized_force[0];
            const double load = std::abs(force);
            std::printf(
                "[ENG-053] one step in the air, wind %g m/s, start %g m/s: the spring reads %.9g N, closed form %.9g "
                "N; "
                "the air %.6g N, at the start %.6g N\n",
                wind, start_speed, reading, force, -k * (solved - wind), -k * (start_speed - wind));
            CHECK(std::abs(reading - force) <= bound * load);
            CHECK(std::abs(state.v[0] - solved) <= bound * std::max(1.0, std::abs(solved)));
        }
    }
}

// ===== Together ==========================================================

// Weld, contact and drag with a rope, a member that carries the carriage (ENG-052), a loop (ENG-012) and a backlash
// (ENG-015), gravity along the member's -y. On the carriage a lift held by a drive through a backlash, its rest shaken,
// and a twin on a spring tied to it by a point; a payload welded to the lift at 0.3 m/s; a ball dropped onto the
// payload; a load on a rope with drag below the payload. The carriage's reaction is the sum of m (a - g) of all but the
// member's bodies, less the air; the member takes its negative one step later.
TEST_CASE("applied reaction: weld, contact and air balance beside a rope, a carried carriage, a loop and a backlash",
          "[ENG-020][ENG-035][ENG-053][ENG-052][ENG-012][ENG-015]") {
    mechsim::engine::test::CarriedRig rig =
        mechsim::engine::test::carried_rig(mechsim::engine::BeamEnds::SimplySupported, 8, 2.0, 0.0, true);
    MultibodyModel& model = rig.model;
    const double mid = 0.5 * rig.spec.length;
    Watch watch;
    for (Eigen::Index i = 0; i < rig.carriage; ++i) {
        watch.held.push_back(i);
        watch.left_out.push_back(i);
    }
    watch.roots.push_back(rig.carriage);
    model.air_density = rho;
    model.wind = Eigen::Vector3d(2.0, 0.0, -1.0);
    Body lift = slide("lift", rig.carriage, Eigen::Vector3d::UnitY(), 0.5);
    lift.joint.backlash = Eigen::VectorXd::Constant(1, 1e-3);
    model.bodies.push_back(lift);
    const Eigen::Index lift_body = rig.carriage + 1;
    Body twin = slide("twin", rig.carriage, Eigen::Vector3d::UnitY(), 0.4);
    twin.joint.stiffness = Eigen::VectorXd::Constant(1, 3e3);
    twin.joint.damping = Eigen::VectorXd::Constant(1, 10.0);
    model.bodies.push_back(twin);
    watch.held.push_back(lift_body);
    watch.held.push_back(lift_body + 1);
    mechsim::engine::LoopConstraint closure;
    closure.body_a = lift_body;
    closure.body_b = lift_body + 1;
    model.constraints.push_back(closure);
    const Eigen::Vector3d half(0.06, 0.02, 0.06);
    Body payload = free_body("payload", 1.0, solid_box_inertia(1.0, half));
    payload.joint.position = Eigen::Vector3d(mid, -0.1, 0.0);
    payload.drag = area_drag(0.2);
    model.bodies.push_back(payload);
    const Eigen::Index payload_body = lift_body + 2;
    const double radius = 0.02;
    const Eigen::Index ball = add_bob(model, Eigen::Vector3d(mid + 0.01, -0.1 + half.y() + radius + 0.01, 0.005), 0.3);
    model.bodies[static_cast<std::size_t>(ball)].drag = area_drag(0.1);
    const Eigen::Vector3d eye(mid + 0.03, -0.1 - half.y(), 0.02);
    const Eigen::Vector3d end = eye + Eigen::Vector3d(0.1, -0.47, 0.05);
    const Eigen::Index load = add_bob(model, end, 0.8);
    model.bodies[static_cast<std::size_t>(load)].drag = area_drag(0.05);
    Rope rope;
    rope.from_body = payload_body;
    rope.from_point = Eigen::Vector3d(0.03, -half.y(), 0.02);
    rope.to_body = load;
    rope.segments = 4;
    rope.axial_rigidity = 1e5;
    rope.damping = 10.0;
    rope.mass_per_length = 0.02;
    rope.rest_length = 0.5;
    rope.attachment_damping = 0.01;
    rope.drag_coefficient = 1.2;
    rope.diameter = 0.01;
    static_cast<void>(add_rope(model, rope, eye, end));

    MultibodyProvider provider(model);
    ContactModel contacts;
    Geometry slab = geometry("box", payload_body);
    slab.size = 2.0 * half;
    contacts.geometries.push_back(slab);
    Geometry shot = geometry("sphere", ball);
    shot.radius = radius;
    contacts.geometries.push_back(shot);
    contacts.default_parameters = {5e4, 40.0, 0.3};
    provider.set_contact_model(contacts);
    State state = mechsim::engine::test::start_state(provider, rig.carriage, mid);
    state.v[provider.velocity_offset(payload_body) + 4] = -0.3;
    provider.set_attachment(payload_body, lift_body, true, state.q);

    const Inputs shake = [&](int n, MultibodyProvider& p, Eigen::VectorXd& input) {
        input[p.velocity_offset(rig.carriage)] = 2.0 * std::sin(0.02 * n);
        p.set_joint_drive(lift_body, 0, 2e-3 * std::sin(0.1 * n), 4e4, 80.0);
    };
    double weld_peak = 0.0;
    double looped = 0.0;
    double member_worst = 0.0;
    double handed = 0.0;
    int touching = 0;
    int open = 0;
    int driven = 0;
    watch.seen = [&](int n, const MultibodyProvider& p, const std::vector<Eigen::Vector3d>&,
                     const std::vector<Eigen::Vector3d>&) {
        weld_peak = std::max(weld_peak, p.outputs().payloads[0].force.norm());
        looped = std::max(looped, p.outputs().constraints[0].force.norm());
        if (!p.outputs().contacts.empty()) {
            ++touching;
        }
        if (p.joint_drive_force(lift_body, 0) == 0.0) {
            ++open;
        } else {
            ++driven;
        }
        if (n > 0) {
            member_worst = std::max(member_worst, std::abs(p.outputs().carried[0].force - handed));
        }
        handed = -joint_of(p, rig.carriage).reaction_wrench[4];
    };
    const Balance balance = watch_balance(provider, state, step_length, 800, watch, shake);
    const double load_all = std::max(gravity, weld_peak);
    std::printf(
        "  peak weld force %.6g N, tension %.6g N, loop %.6g N; %d steps touching, drive open %d and closed %d, %d "
        "solved again; the member's force against the carriage's reaction one step before %.3e N\n",
        weld_peak, balance.peak, looped, touching, open, driven, balance.solved_again, member_worst);
    check("all together", balance, load_all);
    CHECK(member_worst <= bound * load_all);
    CHECK(weld_peak > 100.0);
    CHECK(balance.peak > gravity);
    CHECK(looped > 1.0);
    CHECK(touching > 100);
    CHECK(open > 0);
    CHECK(driven > 0);
    CHECK(balance.solved_again > 0);
}

// ===== Landing on a travel limit ==========================================

namespace {

enum class Hung : std::uint8_t { Nothing, Weld, OneSegment, Chain };

// What a carriage's joint reads around the step a joint below it lands on its limit.
struct Landing {
    int step = -1;             // the first in which the limit pushes
    double limit = 0.0;        // its force in that step, N
    double worst_lift = 0.0;   // largest abs(the lift's joint force along its axis less the limit's), N
    double peak = 0.0;         // largest root reaction, N
    std::vector<double> root;  // vertical root reaction per step, N
};

}  // namespace

// A lift on a carriage falls onto its lower travel limit (ENG-013) with nothing, a welded payload or a payload on a
// rope on it, let go at the start or, on a belt, when its motor's drive is cut. The limit is a row of the solve, so its
// impulse is in the velocity the step ends with and not among the recorded external forces: it reaches the reaction
// through m (a - g) alone. The lift on its own has a closed form: the step that would pass the bound ends on it, at
// v = -gap / h, and the next at 0, so the limit carries m ((v_1 - v_0) / h + g) in both and m g after them.
TEST_CASE("applied reaction: a joint that lands on its travel limit balances in that step, around it and at rest",
          "[ENG-013][ENG-035]") {
    for (const double h : {step_length, 0.1 * step_length}) {
        for (const Hung hung : {Hung::Nothing, Hung::Weld, Hung::OneSegment, Hung::Chain}) {
            for (const bool motor : {false, true}) {
                MultibodyModel model;
                model.gravity = down();
                model.bodies.push_back(slide("carriage", -1, Eigen::Vector3d::UnitX(), 2.0));
                Body lift = slide("lift", 0, Eigen::Vector3d::UnitZ(), 0.4);
                const double drop = 1.23e-3;
                lift.joint.lower = Eigen::VectorXd::Constant(1, -drop);
                model.bodies.push_back(lift);
                Watch watch{{1}, {0}};
                Eigen::Index shaft = -1;
                if (motor) {
                    Body rotor;
                    rotor.name = "shaft";
                    rotor.joint.axis = Eigen::Vector3d::UnitY();
                    rotor.inertia = 1e-5 * Eigen::Matrix3d::Identity();
                    model.bodies.push_back(rotor);
                    shaft = 2;
                    mechsim::engine::Transmission belt;
                    belt.input_body = shaft;
                    belt.output_body = 1;
                    belt.ratio = 0.01;
                    belt.stiffness = 1e5;
                    belt.damping = 20.0;
                    model.transmissions.push_back(belt);
                    watch.held.push_back(shaft);
                    watch.roots.push_back(shaft);
                }
                const auto load = static_cast<Eigen::Index>(model.bodies.size());
                const Eigen::Vector3d below(0.0, 0.0, -0.3);
                if (hung == Hung::Weld) {
                    Body payload = free_body("payload", 2.0, Eigen::Vector3d(4e-3, 6e-3, 8e-3).asDiagonal());
                    payload.joint.position = below;
                    model.bodies.push_back(payload);
                } else if (hung != Hung::Nothing) {
                    static_cast<void>(add_bob(model, below, 2.0));
                    Rope rope;
                    rope.from_body = 1;
                    rope.to_body = load;
                    rope.segments = 1;
                    if (hung == Hung::Chain) {
                        rope.segments = 8;
                    }
                    rope.axial_rigidity = 2e5;
                    rope.damping = 20.0;
                    rope.mass_per_length = 0.02;
                    rope.rest_length =
                        0.3002;  // 0.2 mm slack: laid at rest length it falls on the edge of its taut set
                    static_cast<void>(add_rope(model, rope, Eigen::Vector3d::Zero(), below));
                }
                MultibodyProvider provider(model);
                State state = start_of(provider);
                // Everything at one speed along x: a payload on a Free joint does not leave rest (ENG-011).
                state.v[0] = 0.2;
                if (hung == Hung::Weld) {
                    state.v[provider.velocity_offset(load) + 3] = 0.2;
                    provider.set_attachment(load, 1, true, state.q);
                } else if (hung != Hung::Nothing) {
                    for (Eigen::Index b = load; b < static_cast<Eigen::Index>(model.bodies.size()); ++b) {
                        state.v[provider.velocity_offset(b)] = 0.2;
                    }
                }
                Landing seen;
                watch.seen = [&](int n, const MultibodyProvider& p, const std::vector<Eigen::Vector3d>&,
                                 const std::vector<Eigen::Vector3d>&) {
                    const JointOutput& held = joint_of(p, 1);
                    if (held.limit_force[0] > 0.0 && seen.step < 0) {
                        seen.step = n;
                        seen.limit = held.limit_force[0];
                    }
                    double along = held.generalized_force[0] - held.limit_force[0];
                    if (motor) {
                        along -= p.outputs().transmissions[0].force;
                    }
                    seen.worst_lift = std::max(seen.worst_lift, std::abs(along));
                    seen.root.push_back(joint_of(p, 0).reaction_wrench[5]);
                    seen.peak = std::max(seen.peak, std::abs(seen.root.back()));
                };
                const int cut = static_cast<int>(std::lround(0.03 / h));
                const Inputs drive = [&](int n, MultibodyProvider& p, Eigen::VectorXd&) {
                    if (!motor) {
                        return;
                    }
                    if (n < cut) {
                        p.set_joint_drive(shaft, 0, 0.0, 200.0, 0.1);
                    }
                    if (n == cut) {
                        p.clear_joint_drive(shaft, 0);
                    }
                };
                const int steps = static_cast<int>(std::lround(0.4 / h));
                const Balance balance = watch_balance(provider, state, h, steps, watch, drive);
                double weight = 0.0;  // on the carriage's joint; the shaft has its own to the world
                for (std::size_t b = 0; b < model.bodies.size(); ++b) {
                    if (static_cast<Eigen::Index>(b) != shaft) {
                        weight += gravity * model.bodies[b].mass;
                    }
                }
                REQUIRE(seen.step > 0);
                const auto at_step = static_cast<std::size_t>(seen.step);
                std::printf(
                    "  h %g s, hung %d, motor %d: lands in step %d, limit %.6g N; root %.6g, %.6g, %.6g, %.6g N, at "
                    "the "
                    "end %.6g N of weight %.6g N; the lift's joint less its limit and belt %.3e N\n",
                    h, static_cast<int>(hung), static_cast<int>(motor), seen.step, seen.limit, seen.root[at_step - 1],
                    seen.root[at_step], seen.root[at_step + 1], seen.root[at_step + 2], seen.root.back(), weight,
                    seen.worst_lift);
                check("landing on a limit", balance, seen.peak);
                CHECK(seen.worst_lift <= bound * seen.peak);
                CHECK(seen.root[at_step] > weight);
                if (hung == Hung::Nothing && !motor) {
                    const double fallen = -gravity * h * seen.step;
                    const double gap = drop - gravity * h * h * seen.step * (seen.step + 1) / 2.0;
                    const double lands = 0.4 * ((-gap / h - fallen) / h + gravity);
                    const double stops = 0.4 * (gap / (h * h) + gravity);
                    CHECK(std::abs(seen.limit - lands) <= bound * seen.peak);
                    CHECK(std::abs(seen.root[at_step + 1] - 2.0 * gravity - stops) <= bound * seen.peak);
                    CHECK(std::abs(seen.root[at_step + 2] - weight) <= bound * seen.peak);
                }
            }
        }
    }
}

// The same landing on a carriage a member carries (ENG-052), the member's parent fixed to the world: the parent's
// reaction is the sum of m (a - g) over all bodies, the member's own among them, a = J_0 (v_1 - v_0) / h + J' v_0 at
// the step's start (their joints turn, so the difference of their end velocities is not it). The lift's stop strikes
// the member one step later (ENG-052) and the member rings: its bodies' m a, which is no error, takes the reading below
// the weight and above it again.
TEST_CASE("applied reaction: a landing on a carried carriage balances, the member's own inertia with it",
          "[ENG-013][ENG-052]") {
    mechsim::engine::test::CarriedRig rig = mechsim::engine::test::carried_rig(
        mechsim::engine::BeamEnds::SimplySupported, 8, 2.0, 0.0, true, mechsim::engine::test::ParentKind::Fixed, 0.02);
    Body lift = slide("lift", rig.carriage, Eigen::Vector3d::UnitY(), 0.4);
    lift.joint.lower = Eigen::VectorXd::Constant(1, -1.23e-3);
    rig.model.bodies.push_back(lift);
    const Eigen::Index lift_body = rig.carriage + 1;
    MultibodyProvider provider(rig.model);
    State state = mechsim::engine::test::start_state(provider, rig.carriage, 0.5 * rig.spec.length);
    const double h = 0.1 * step_length;
    SemiImplicitEuler integrator(StepConfig{h});
    const std::vector<Body>& bodies = rig.model.bodies;
    double weight = 0.0;
    for (const Body& body : bodies) {
        weight += gravity * body.mass;
    }
    int landed = -1;
    double worst = 0.0;
    double peak = 0.0;
    double least = std::numeric_limits<double>::infinity();
    double least_carriage = 0.0;
    for (int n = 0; n < 3000; ++n) {
        const State start = state;
        static_cast<void>(provider.step(integrator, state));
        const double turn = 1e-4;
        State ahead = start;
        State behind = start;
        ahead.q = provider.integrate_positions(start.q, start.v, turn);
        behind.q = provider.integrate_positions(start.q, start.v, -turn);
        State solved = start;
        solved.v = state.v;
        const std::vector<Eigen::Vector3d> v_0 = mechsim::engine::test::com_velocities(provider, start);
        const std::vector<Eigen::Vector3d> v_1 = mechsim::engine::test::com_velocities(provider, solved);
        const std::vector<Eigen::Vector3d> v_a = mechsim::engine::test::com_velocities(provider, ahead);
        const std::vector<Eigen::Vector3d> v_b = mechsim::engine::test::com_velocities(provider, behind);
        Eigen::Vector3d sum = Eigen::Vector3d::Zero();
        for (std::size_t b = 0; b < bodies.size(); ++b) {
            sum += bodies[b].mass * ((v_1[b] - v_0[b]) / h + (v_a[b] - v_b[b]) / (2.0 * turn) - rig.model.gravity);
        }
        const Eigen::Vector3d held = joint_of(provider, 0).reaction_wrench.tail<3>();
        worst = std::max(worst, (held - sum).norm());
        peak = std::max(peak, held.norm());
        if (landed < 0 && joint_of(provider, lift_body).limit_force[0] > 0.0) {
            landed = n;
        }
        if (landed >= 0 && n > landed + 2 && held.y() < least) {
            least = held.y();
            least_carriage = joint_of(provider, rig.carriage).reaction_wrench[4];
        }
    }
    std::printf(
        "[ENG-013][ENG-052] landing over a member: lands in step %d; root peak %.6g N, least after it %.6g N of weight "
        "%.6g N, where the carriage's joint reads %.6g N; worst against m (a - g) %.3e N\n",
        landed, peak, least, weight, least_carriage, worst);
    CHECK(landed > 0);
    CHECK(worst <= bound * peak);
    CHECK(least < weight - 1.0);
}

// ===== Idle weld, contact and drag =======================================

namespace {

bool same(const Eigen::VectorXd& a, const Eigen::VectorXd& b) {
    return a.size() == b.size() && (a.array() == b.array()).all();
}

// A pendulum, or a load on a rope of `segments`, and beside it a point far off.
MultibodyModel quiet_model(int segments) {
    MultibodyModel model;
    model.gravity = down();
    Body arm;
    arm.name = "arm";
    arm.joint.axis = Eigen::Vector3d::UnitY();
    arm.mass = 1.0;
    arm.com = Eigen::Vector3d(0.1, 0.0, -0.4);
    arm.inertia = 1e-2 * Eigen::Matrix3d::Identity();
    model.bodies.push_back(arm);
    static_cast<void>(add_bob(model, Eigen::Vector3d(50.0, 0.0, 0.0), 1.0));
    if (segments > 0) {
        const Eigen::Vector3d end(0.3, 0.0, -1.2);
        const Eigen::Index load = add_bob(model, end, 1.0);
        Rope rope;
        rope.from_body = 0;
        rope.from_point = Eigen::Vector3d(0.0, 0.0, -0.4);
        rope.to_body = load;
        rope.segments = segments;
        rope.axial_rigidity = 2e5;
        rope.damping = 20.0;
        rope.mass_per_length = 0.02;
        rope.rest_length = 0.86;
        static_cast<void>(add_rope(model, rope, Eigen::Vector3d(0.0, 0.0, -0.4), end));
    }
    return model;
}

}  // namespace

// Two models on one build: terms that apply nothing (shapes that never touch, a weld that was released before the first
// step, an air density with no drag data) leave every output as the model without them, bit for bit. That a model
// without them records what it did before brief M9-E2 is not tested here; it rests on the stored digests of G1 and P1
// (INV-022).
TEST_CASE("applied reaction: a model without weld, contact or drag records bit for bit as one that has them idle",
          "[ENG-020][ENG-035][ENG-053]") {
    for (const int segments : {0, 1, 8}) {
        const MultibodyModel bare = quiet_model(segments);
        MultibodyModel idle = bare;
        idle.air_density = rho;
        idle.wind = Eigen::Vector3d(1.0, 2.0, 3.0);
        MultibodyProvider a(bare);
        MultibodyProvider b(idle);
        ContactModel contacts;
        Geometry one = geometry("sphere", 0);
        one.radius = 0.1;
        contacts.geometries.push_back(one);
        Geometry other = geometry("sphere", 1);
        other.radius = 0.1;
        contacts.geometries.push_back(other);
        b.set_contact_model(contacts);
        State at_a = start_of(a);
        State at_b = start_of(b);
        b.set_attachment(1, 0, true, at_b.q);
        b.set_attachment(1, 0, false, at_b.q);
        SemiImplicitEuler integrate_a(StepConfig{step_length});
        SemiImplicitEuler integrate_b(StepConfig{step_length});
        bool equal = true;
        for (int n = 0; n < 1000 && equal; ++n) {
            static_cast<void>(a.step(integrate_a, at_a));
            static_cast<void>(b.step(integrate_b, at_b));
            equal = same(at_a.q, at_b.q) && same(at_a.v, at_b.v);
            for (std::size_t i = 0; i < bare.bodies.size(); ++i) {
                equal = equal && same(a.outputs().joints[i].generalized_force, b.outputs().joints[i].generalized_force);
                equal = equal && same(a.outputs().joints[i].reaction_wrench, b.outputs().joints[i].reaction_wrench);
            }
            for (std::size_t r = 0; r < bare.ropes.size(); ++r) {
                equal = equal && a.outputs().ropes[r].tension == b.outputs().ropes[r].tension;
            }
        }
        CHECK(equal);
        CHECK(b.outputs().contacts.empty());
        CHECK(b.outputs().payloads.size() == 1);
    }
}

// The second-order tier (ENG-055) solves another step equation: a weld and the air are recorded at the step's start, a
// contact by its rows' impulse / h, which is what its step applied (its velocity takes the impulse whole), never a
// pull.
TEST_CASE(
    "applied reaction: the second-order tier records a weld and the air at the start and a contact by its impulse",
    "[ENG-020][ENG-035][ENG-053][ENG-055]") {
    StepConfig config;
    config.h = 1e-4;
    config.scheme = IntegratorScheme::GeneralizedAlpha;
    config.rho_inf = 0.5;
    SECTION("weld") {
        MultibodyModel model;
        model.gravity = down();
        model.bodies.push_back(free_body("payload", 2.0, solid_box_inertia(2.0, {0.05, 0.05, 0.05})));
        MultibodyProvider provider(model);
        State state = start_of(provider);
        state.v[5] = -0.1;
        provider.set_attachment(0, -1, true, state.q);
        const auto integrator = mechsim::engine::make_integrator(config, provider);
        double law = 4.0 * weld_rate * 0.1;
        double worst = 0.0;
        double change = 0.0;
        for (int n = 0; n < 50; ++n) {
            static_cast<void>(provider.step(*integrator, state));
            const double reading = provider.outputs().payloads[0].force.z();
            worst = std::max(worst, std::abs(reading - law));
            const double next = -2.0 * weld_rate * (weld_rate * state.q[2] + 2.0 * state.v[5]);
            change = std::max(change, std::abs(next - law));
            law = next;
        }
        std::printf(
            "[ENG-035][ENG-055] tier weld: worst against the start's law %.3e N, which changes by up to %.4g N\n",
            worst, change);
        CHECK(worst <= bound * 4.0 * weld_rate * 0.1);
        CHECK(change > gravity);
    }
    SECTION("air") {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d::Zero();
        model.air_density = rho;
        Body body = slide("body", -1, Eigen::Vector3d::UnitX(), 0.1);
        body.drag = area_drag(0.5);
        model.bodies.push_back(body);
        MultibodyProvider provider(model);
        State state = start_of(provider);
        state.v[0] = 5.0;
        const auto integrator = mechsim::engine::make_integrator(config, provider);
        static_cast<void>(provider.step(*integrator, state));
        // The joint's reading is m dv / h less the recorded drag, -(1/2) rho C_d A 25.
        const double reading = 0.1 * (state.v[0] - 5.0) / config.h - joint_of(provider, 0).generalized_force[0];
        CHECK(std::abs(reading + 0.5 * rho * 0.5 * 25.0) <= bound * 7.5);
        CHECK(std::abs(0.1 * (state.v[0] - 5.0) / config.h - reading) > 1e-4);
    }
    SECTION("contact") {
        MultibodyModel model;
        model.gravity = down();
        const double radius = 0.05;
        static_cast<void>(add_bob(model, Eigen::Vector3d(0.0, 0.0, radius + 0.005), 2.0));
        MultibodyProvider provider(model);
        ContactModel contacts;
        contacts.geometries.push_back(mechsim::engine::test::floor_plane());
        Geometry ball = geometry("sphere", 0);
        ball.radius = radius;
        contacts.geometries.push_back(ball);
        contacts.default_parameters = {1e5, 200.0, 0.4};
        provider.set_contact_model(contacts);
        State state = start_of(provider);
        const auto integrator = mechsim::engine::make_integrator(config, provider);
        double worst = 0.0;
        double least = 0.0;
        double peak = 0.0;
        for (int n = 0; n < 2000; ++n) {
            const double rate = state.v[2];
            static_cast<void>(provider.step(*integrator, state));
            double force = 0.0;
            for (const ContactOutput& c : provider.outputs().contacts) {
                double side = 1.0;
                if (c.body_b == 0) {
                    side = -1.0;
                }
                force += side * c.force.z();
            }
            least = std::min(least, force);
            peak = std::max(peak, force);
            worst = std::max(worst, std::abs(force - 2.0 * ((state.v[2] - rate) / config.h + gravity)));
        }
        std::printf("[ENG-020][ENG-055] tier contact: peak %.6g N, least %.3g N, worst against m (a - g) %.3e N\n",
                    peak, least, worst);
        CHECK(peak > 5.0 * gravity);
        CHECK(least == 0.0);
        CHECK(worst <= bound * peak);
    }
}
