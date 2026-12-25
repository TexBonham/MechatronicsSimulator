#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdio>
#include <iomanip>
#include <limits>
#include <memory>
#include <numbers>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "json.hpp"
#include "mechsim/kernel/physics_adapter.hpp"
#include "mechsim/kernel/physics_types.hpp"
#include "mechsim/kernel/time.hpp"
#include "mechsim/physics/native/native_adapter.hpp"

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
using mechsim::kernel::AdapterError;
using mechsim::kernel::JointDrive;
using mechsim::kernel::PhysicsInputs;
using mechsim::kernel::PreparedModel;
using mechsim::kernel::Rate;
using mechsim::physics::native::NativeAdapter;

// ===== Fixtures and helpers ==============================================

namespace {

constexpr double g = 9.81;

struct DofSpec {
    std::string friction = "0.0";
    std::string lower = "null";
    std::string upper = "null";
};

std::string body(const std::string& name, int parent, const std::string& type, const std::string& axis, double mass,
                 const std::string& stiffness = "[]", const std::string& damping = "[]", const DofSpec& dof = {},
                 const std::string& position = "[0, 0, 0]", const std::string& com = "[0, 0, 0]",
                 const std::string& inertia = "[0.01, 0, 0, 0, 0.01, 0, 0, 0, 0.01]") {
    std::string extras = R"("friction": [], "lower": [], "upper": [])";
    if (type == "revolute" || type == "prismatic") {
        extras = R"("friction": [)" + dof.friction + R"(], "lower": [)" + dof.lower + R"(], "upper": [)" + dof.upper + "]";
    }
    return R"({"name": ")" + name + R"(", "parent": )" + std::to_string(parent) + R"(, "mass": )" + std::to_string(mass) +
           R"(, "com": )" + com + R"(, "inertia": )" + inertia + R"(, "joint": {"type": ")" + type +
           R"(", "position": )" + position + R"(, "orientation": [1, 0, 0, 0], "axis": )" + axis +
           R"(, "stiffness": )" + stiffness + R"(, "damping": )" + damping + R"(, "rest": [], )" + extras + "}}";
}

struct Doc {
    std::string elements = R"(["body", "joint.prismatic"])";
    std::string gravity = "[0, 0, -9.81]";
    std::vector<std::string> bodies;
    int neutral_bodies = -1;
    std::string constraints = "[]";
    std::string members = "[]";
    std::string transmissions = "[]";
    std::string ropes = "[]";
    std::string contact = "null";
    std::string payloads = "[]";
    std::string rope_payloads = "[]";  // empty string: the key is left out (an older document)
    std::string fixed_payloads;        // empty: the key is left out (no fixed payload named)
    std::string starts = "[]";
    int substeps = 0;  // 0: the key is left out (one engine step per adapter step)
    std::string evaluation_start;  // empty: the key is left out (the carried-load flag evaluated from 0)
    std::string snap_start;        // empty: rope_snap_evaluation_start left out (the snap from 0)
    std::string static_start;      // empty: static_start left out (no static start, ENG-054)
    std::string tier;              // appended verbatim: the integrator keys (PHY-038), empty for none

    [[nodiscard]] std::string text() const {
        std::string list;
        for (std::size_t i = 0; i < bodies.size(); ++i) {
            if (i > 0) {
                list += ", ";
            }
            list += bodies[i];
        }
        int neutral = neutral_bodies;
        if (neutral < 0) {
            neutral = static_cast<int>(bodies.size());
        }
        return R"({"format": "mechsim-native-1", "elements": )" + elements + R"(, "gravity": )" + gravity +
               R"(, "config": {"iteration_cap": 50, "velocity_tolerance": 1e-9, "projection_iterations": 3, )"
               R"("drift_threshold_m": 1e-6, "drift_threshold_rad": 1e-6, "unit_tolerance": 1e-12, )"
               R"("symmetry_tolerance": 1e-12}, "bodies": [)" +
               list + R"(], "neutral_bodies": )" + std::to_string(neutral) + R"(, "constraints": )" + constraints +
               R"(, "members": )" + members + R"(, "transmissions": )" + transmissions + R"(, "ropes": )" + ropes +
               R"(, "contact": )" + contact + R"(, "payloads": )" + payloads + R"(, "starts": )" + starts +
               rope_payloads_key() + fixed_payloads_key() + substeps_key() + evaluation_key() + snap_key() +
               static_start_key() + tier + "}";
    }

    [[nodiscard]] std::string rope_payloads_key() const {
        if (rope_payloads.empty()) {
            return "";
        }
        return R"(, "rope_payloads": )" + rope_payloads;
    }

    [[nodiscard]] std::string fixed_payloads_key() const {
        if (fixed_payloads.empty()) {
            return "";
        }
        return R"(, "fixed_payloads": )" + fixed_payloads;
    }

    [[nodiscard]] std::string substeps_key() const {
        if (substeps == 0) {
            return "";
        }
        return R"(, "substeps": )" + std::to_string(substeps);
    }

    [[nodiscard]] std::string evaluation_key() const {
        if (evaluation_start.empty()) {
            return "";
        }
        return R"(, "carried_evaluation_start": )" + evaluation_start;
    }

    [[nodiscard]] std::string static_start_key() const {
        if (static_start.empty()) {
            return "";
        }
        return R"(, "static_start": )" + static_start;
    }

    [[nodiscard]] std::string snap_key() const {
        if (snap_start.empty()) {
            return "";
        }
        return R"(, "rope_snap_evaluation_start": )" + snap_start;
    }
};

void load(NativeAdapter& adapter, const Doc& doc, std::int64_t hz = 1000) {
    adapter.load(PreparedModel{doc.text(), "", "1.0.0"}, Rate(hz));
}

Doc slider(double mass, const DofSpec& dof = {}) {
    Doc doc;
    doc.bodies.push_back(body("slider", -1, "prismatic", "[0, 0, 1]", mass, "[]", "[]", dof));
    return doc;
}

void drive(NativeAdapter& adapter, double rest, double stiffness, double damping) {
    PhysicsInputs inputs;
    inputs.joint_drives.push_back(JointDrive{0, rest, stiffness, damping, true});
    adapter.set_inputs(inputs);
}

}  // namespace

// ===== Load and step =====================================================

TEST_CASE("native adapter: load refuses an artifact, a second load and unknown elements", "[PHY-001][PHY-019]") {
    NativeAdapter adapter;
    const Doc doc = slider(1.0);
    CHECK_THROWS_AS(adapter.load(PreparedModel{doc.text(), "<artifact/>", "1.0.0"}, Rate(1000)), AdapterError);
    Doc unknown = slider(1.0);
    unknown.elements = R"(["body", "joint.prismatic", "tendon"])";
    CHECK_THROWS_AS(load(adapter, unknown), AdapterError);
    Doc malformed = slider(1.0);
    malformed.gravity = "[0, 0]";
    CHECK_THROWS_AS(load(adapter, malformed), AdapterError);
    CHECK_THROWS_AS(adapter.load(PreparedModel{"{", "", "1.0.0"}, Rate(1000)), AdapterError);
    load(adapter, doc);
    CHECK_THROWS_AS(load(adapter, doc), AdapterError);
    adapter.reset();
    load(adapter, doc);
    CHECK(adapter.integrator() == "backward_euler");
    CHECK(adapter.timestep() == 1e-3);
}

TEST_CASE("native adapter: calls before load throw and outputs are empty", "[PHY-002]") {
    NativeAdapter adapter;
    CHECK_THROWS_AS(adapter.step(), AdapterError);
    CHECK_THROWS_AS(adapter.set_inputs(PhysicsInputs{}), AdapterError);
    CHECK_THROWS_AS(adapter.disable_constraint(0), AdapterError);
    CHECK_THROWS_AS(adapter.set_transmission_slip(0, 0.5), AdapterError);
    CHECK(adapter.outputs().bodies.empty());
    CHECK(adapter.health().steps == 0);
    CHECK(adapter.supported_elements().size() == 22);
}

TEST_CASE("native adapter: free fall advances one step per call with the step's time", "[PHY-002][PHY-032][PHY-031]") {
    // Semi-implicit Euler under constant g: v_n = -g n h, z_n = -g h^2 n (n + 1) / 2 (exact recurrence).
    NativeAdapter adapter;
    load(adapter, slider(2.0), 500);
    const double h = 1.0 / 500.0;
    REQUIRE(adapter.outputs().bodies.size() == 1);
    for (int n = 1; n <= 10; ++n) {
        adapter.step();
        CHECK(adapter.outputs().steps == n);
        CHECK(adapter.health().steps == n);
    }
    CHECK_THAT(adapter.outputs().joint_positions[0], WithinRel(-g * h * h * 10.0 * 11.0 / 2.0, 1e-12));
    CHECK_THAT(adapter.outputs().bodies[0].linear_velocity[2], WithinRel(-g * h * 10.0, 1e-12));
    CHECK(adapter.health().physics_rate.numerator() == 500);
}

TEST_CASE("native adapter: two runs are bitwise identical", "[PHY-010]") {
    std::vector<double> first;
    std::vector<double> second;
    for (std::vector<double>* out : {&first, &second}) {
        NativeAdapter adapter;
        Doc doc;
        doc.elements = R"(["body", "joint.revolute"])";
        doc.bodies.push_back(body("arm", -1, "revolute", "[1, 0, 0]", 1.0, "[]", "[]", {}, "[0, 0, 0]",
                                  "[0, 0, -0.5]"));
        doc.starts = R"([{"body": 0, "value": 0.3}])";
        load(adapter, doc);
        for (int n = 0; n < 200; ++n) {
            adapter.step();
            out->push_back(adapter.outputs().joint_positions[0]);
            out->push_back(adapter.outputs().joints[0].generalized_force[0]);
        }
    }
    CHECK(first == second);
}

TEST_CASE("native adapter: an engine error ends the run as AdapterError", "[PHY-009]") {
    NativeAdapter adapter;
    load(adapter, slider(1.0));
    PhysicsInputs inputs;
    inputs.generalized_forces = {std::numeric_limits<double>::quiet_NaN()};
    CHECK_THROWS_AS(adapter.set_inputs(inputs), AdapterError);
    PhysicsInputs wrong;
    wrong.generalized_forces = {1.0, 2.0};
    CHECK_THROWS_AS(adapter.set_inputs(wrong), AdapterError);
}

// ===== Joint drives (PHY-034) ============================================

TEST_CASE("native adapter: a drive's static sag and torque are exact", "[PHY-034]") {
    // Backward Euler holds the spring at the end state: at rest K (rest - q) = m g, so q = rest - m g / K, and the
    // read-back torque K (rest - q') - D v' = m g. Damping D = 2 sqrt(K m) (critical) settles it.
    NativeAdapter adapter;
    const double m = 2.0;
    const double k = 4.0e4;
    load(adapter, slider(m));
    for (int n = 0; n < 3000; ++n) {
        drive(adapter, 0.1, k, 2.0 * std::sqrt(k * m));
        adapter.step();
    }
    CHECK_THAT(adapter.outputs().joint_positions[0], WithinAbs(0.1 - m * g / k, 1e-12));
    REQUIRE(adapter.outputs().joint_drive_torques.size() == 1);
    CHECK_THAT(adapter.outputs().joint_drive_torques[0].torque, WithinRel(m * g, 1e-9));
}

TEST_CASE("native adapter: a drive's steady lag behind a moving rest is D u / K", "[PHY-034]") {
    // Rest r_n = u t_n with zero gravity: the steady state v = u, a = 0 needs K (r - q') - D u = 0 at the end state,
    // so q' = r - D u / K behind the same step's rest; any start transient decays.
    NativeAdapter adapter;
    Doc doc = slider(1.0);
    doc.gravity = "[0, 0, 0]";
    load(adapter, doc);
    const double k = 1.0e4;
    const double d = 200.0;
    const double u = 0.05;
    double rest = 0.0;
    for (int n = 1; n <= 4000; ++n) {
        rest = u * n * 1e-3;
        drive(adapter, rest, k, d);
        adapter.step();
    }
    CHECK_THAT(rest - adapter.outputs().joint_positions[0], WithinRel(d * u / k, 1e-9));
    CHECK_THAT(adapter.outputs().joint_drive_torques[0].torque, WithinAbs(0.0, 1e-9));
}

TEST_CASE("native adapter: a drive is refused on a non-coordinate joint and twice on one joint", "[PHY-034]") {
    NativeAdapter adapter;
    load(adapter, slider(1.0));
    PhysicsInputs twice;
    twice.joint_drives = {JointDrive{0, 0.0, 1.0, 0.0, true}, JointDrive{0, 0.0, 1.0, 0.0, true}};
    CHECK_THROWS_AS(adapter.set_inputs(twice), AdapterError);
    PhysicsInputs negative;
    negative.joint_drives = {JointDrive{0, 0.0, -1.0, 0.0, true}};
    CHECK_THROWS_AS(adapter.set_inputs(negative), AdapterError);
    PhysicsInputs outside;
    outside.joint_drives = {JointDrive{3, 0.0, 1.0, 0.0, true}};
    CHECK_THROWS_AS(adapter.set_inputs(outside), AdapterError);
    PhysicsInputs disabled;
    disabled.joint_drives = {JointDrive{0, 0.5, 1.0e4, 0.0, false}};
    adapter.set_inputs(disabled);
    adapter.step();
    CHECK(adapter.outputs().joint_drive_torques[0].torque == 0.0);
}

// ===== Friction and limits (PHY-027, PHY-030; engine ENG-013, ENG-014) ======

TEST_CASE("native adapter: a joint loaded below its friction creeps at v_s L / F", "[PHY-027]") {
    // Engine friction (ruling 38): below the slip threshold v_s the friction is the damper c = F / v_s, so a vertical
    // slider loaded by L = m g < F solves (m + h c) v' = m v - h m g each step: fixed point v* = -v_s m g / F, reached
    // geometrically with ratio m / (m + h c) = 1 / 201 per step (m = 1, F = 20, h = 1 ms): 50 steps leave 1e-115.
    NativeAdapter adapter;
    const double m = 1.0;
    const double f = 20.0;
    const double vs = 1e-4;
    load(adapter, slider(m, DofSpec{"20.0", "null", "null"}));
    for (int n = 0; n < 50; ++n) {
        adapter.step();
    }
    CHECK_THAT(adapter.outputs().bodies[0].linear_velocity[2], WithinRel(-vs * m * g / f, 1e-9));
}

TEST_CASE("native adapter: a sliding joint stops within the engine's frozen-rate bounds", "[PHY-027][PHY-030]") {
    // Horizontal slider, m = 3, F = 1.5, a = F / m. One push step from rest (c = F / v_s): v1 = h P / (m + h F / v_s).
    // Sliding (|v| >= v_s) the engine freezes c = F / |v| at the step start, so with u = |v| / (a h) one step gives
    // u' = u^2 / (u + 1): the speed drops by a h u / (u + 1) (exact Coulomb drops a h). Derivation of the bounds:
    // the decrement d_k = u_k / (u_k + 1) < 1 and 1 - d_k = d_k / u_k <= the integral of du / u over the step, so
    // the steps to fall from u_1 to below u_s = v_s / (a h) number N with u_1 - u_s <= N <= u_1 - u_s +
    // ln(u_1 / u_s) + 1. Distance: x advances h v_{k+1} = a h^2 u_k d_k = a h^2 ((u_k^2 - u_{k+1}^2) / 2 + d_k^2 / 2),
    // so over those steps the excess over (v_1^2 - v_N^2) / (2 a) is a h^2 sum d_k^2 / 2 in [0, h (v_1 - v_N) / 2].
    NativeAdapter adapter;
    const double m = 3.0;
    const double f = 1.5;
    const double a = f / m;
    const double h = 1e-3;
    const double vs = 1e-4;
    Doc doc;
    doc.bodies.push_back(body("slider", -1, "prismatic", "[1, 0, 0]", m, "[]", "[]", DofSpec{"1.5", "null", "null"}));
    load(adapter, doc);
    PhysicsInputs push;
    push.generalized_forces = {3000.0};
    adapter.set_inputs(push);
    adapter.step();
    const double v1 = adapter.outputs().bodies[0].linear_velocity[0];
    const double x1 = adapter.outputs().joint_positions[0];
    CHECK_THAT(v1, WithinRel(h * 3000.0 / (m + h * f / vs), 1e-12));
    double v = v1;
    int steps = 0;
    while (v >= vs && steps < 100000) {
        adapter.step();
        ++steps;
        const double next = adapter.outputs().bodies[0].linear_velocity[0];
        const double u = v / (a * h);
        CHECK_THAT(v - next, WithinRel(a * h * u / (u + 1.0), 1e-9));
        v = next;
    }
    const double u1 = v1 / (a * h);
    const double us = vs / (a * h);
    INFO("steps " << steps << ", bounds [" << u1 - us << ", " << u1 - us + std::log(u1 / us) + 1.0 << "]");
    CHECK(static_cast<double>(steps) >= u1 - us);
    CHECK(static_cast<double>(steps) <= u1 - us + std::log(u1 / us) + 1.0);
    const double excess = (adapter.outputs().joint_positions[0] - x1) - ((v1 * v1) - (v * v)) / (2.0 * a);
    INFO("distance excess " << excess << " of at most " << h * (v1 - v) / 2.0);
    CHECK(excess >= -1e-12);
    CHECK(excess <= (h * (v1 - v) / 2.0) + 1e-12);
}

TEST_CASE("native adapter: a lower limit holds a body on the bound with reaction m g, then releases",
          "[PHY-027]") {
    // Engine limit row (ENG-013, ruling 43): at rest on the bound the row carries m g, the joint coordinate is the
    // bound (no penetration, no projection), and the joint's generalized force S^T f at zero acceleration is m g.
    // An upward force P > m g releases it from the first step: v = h (P - m g) / m.
    NativeAdapter adapter;
    const double m = 2.0;
    const double h = 1e-3;
    load(adapter, slider(m, DofSpec{"0.0", "0.0", "1.0"}));
    for (int n = 0; n < 100; ++n) {
        adapter.step();
    }
    CHECK_THAT(adapter.outputs().joint_positions[0], WithinAbs(0.0, 1e-12));
    CHECK_THAT(adapter.outputs().joints[0].generalized_force[0], WithinRel(m * g, 1e-9));
    PhysicsInputs lift;
    lift.generalized_forces = {3.0 * m * g};
    adapter.set_inputs(lift);
    adapter.step();
    CHECK_THAT(adapter.outputs().bodies[0].linear_velocity[2], WithinRel(h * 2.0 * g, 1e-9));
}

TEST_CASE("native adapter: an upper limit holds a body pushed up against it with reaction -m g", "[PHY-027]") {
    NativeAdapter adapter;
    const double m = 2.0;
    Doc doc = slider(m, DofSpec{"0.0", "-1.0", "0.0"});
    doc.gravity = "[0, 0, 9.81]";
    load(adapter, doc);
    for (int n = 0; n < 100; ++n) {
        adapter.step();
    }
    CHECK_THAT(adapter.outputs().joint_positions[0], WithinAbs(0.0, 1e-12));
    CHECK_THAT(adapter.outputs().joints[0].generalized_force[0], WithinRel(-m * g, 1e-9));
}

TEST_CASE("native adapter: an impact lands on the limit, stops on the next step and gains no energy", "[PHY-027]") {
    // From q0 = 0.1 m above a lower bound at 0 under gravity. Semi-implicit free fall loses g^2 h^2 / 2 per unit mass
    // each step (E_n = g q0 - g^2 h^2 n / 2); the anticipatory row s v >= -gap / h only removes speed and lands the
    // crossing step on the bound (ruling 43), so E = v^2 / 2 + g q never rises; the next step stops it (v = 0).
    NativeAdapter adapter;
    Doc doc = slider(1.0, DofSpec{"0.0", "0.0", "null"});
    doc.starts = R"([{"body": 0, "value": 0.1}])";
    load(adapter, doc);
    double energy = g * 0.1;
    int landed = -1;
    for (int n = 0; n < 400; ++n) {
        adapter.step();
        const double q = adapter.outputs().joint_positions[0];
        const double v = adapter.outputs().bodies[0].linear_velocity[2];
        const double now = (0.5 * v * v) + (g * q);
        CHECK(now <= energy + 1e-12);
        energy = now;
        if (landed < 0 && q <= 1e-12) {
            landed = n;
            CHECK_THAT(q, WithinAbs(0.0, 1e-12));
        } else if (landed >= 0 && n == landed + 1) {
            CHECK_THAT(v, WithinAbs(0.0, 1e-12));
            CHECK_THAT(q, WithinAbs(0.0, 1e-12));
        }
        CHECK(q >= -1e-12);
    }
    CHECK(landed > 0);
}

TEST_CASE("native adapter: limits on a planar joint or start outside a bound are load errors", "[PHY-027][PHY-019]") {
    NativeAdapter adapter;
    Doc outside = slider(1.0, DofSpec{"0.0", "0.0", "1.0"});
    outside.starts = R"([{"body": 0, "value": -0.5}])";
    CHECK_THROWS_AS(load(adapter, outside), AdapterError);
    Doc planar;
    planar.elements = R"(["body", "joint.planar"])";
    std::string plane = body("plate", -1, "planar", "[0, 0, 1]", 1.0);
    plane.replace(plane.find(R"("lower": [])"), 11, R"("lower": [0.0, null, null])");
    plane.replace(plane.find(R"("upper": [])"), 11, R"("upper": [null, null, null])");
    plane.replace(plane.find(R"("friction": [])"), 14, R"("friction": [0.0, 0.0, 0.0])");
    planar.bodies.push_back(plane);
    CHECK_THROWS_AS(load(adapter, planar), AdapterError);
}

// ===== Transmissions (PHY-006, PHY-018, PHY-033) =========================

namespace {

Doc belt(const std::string& slip = "0.0", const std::string& efficiency = "0.8") {
    // Shaft (revolute about z, J = 1e-4) drives a carriage on a vertical prismatic through a belt of radius r.
    Doc doc;
    doc.elements = R"(["body", "joint.revolute", "joint.prismatic", "transmission.belt_pulley"])";
    doc.bodies.push_back(body("shaft", -1, "revolute", "[0, 0, 1]", 0.1, "[]", "[]", {}, "[0, 0, 0]", "[0, 0, 0]",
                              "[1e-4, 0, 0, 0, 1e-4, 0, 0, 0, 1e-4]"));
    doc.bodies.push_back(body("carriage", -1, "prismatic", "[0, 0, 1]", 2.0, "[]", "[]", {}, "[0.5, 0, 0]"));
    doc.transmissions = R"([{"type": "belt_pulley", "input_body": 0, "output_body": 1, "ratio": 0.01, )"
                        R"("reverses": false, "efficiency": )" + efficiency + R"(, "back_efficiency": )" + efficiency +
                        R"(, "self_locking": false, "stiffness": 1e5, "damping": 50.0, "backlash": 0.0, )"
                        R"("slip": )" + slip + "}]";
    return doc;
}

}  // namespace

TEST_CASE("native adapter: a held belt publishes the shaft load torque r m g", "[PHY-033][PHY-018]") {
    // Static hold: power flow Static gives gain n = r, so the shaft must supply r F with F = m g on the belt; the
    // shaft joint's generalized force is that load torque (PHY-033), and the drive holds it.
    NativeAdapter adapter;
    load(adapter, belt("0.0", "1.0"));
    const double k = 50.0;
    for (int n = 0; n < 4000; ++n) {
        drive(adapter, 0.0, k, 0.5);
        adapter.step();
    }
    const auto& out = adapter.outputs();
    REQUIRE(out.transmissions.size() == 1);
    CHECK_THAT(out.transmissions[0].force, WithinRel(2.0 * g, 1e-6));
    CHECK_THAT(out.transmissions[0].shaft_load_torque, WithinRel(0.01 * 2.0 * g, 1e-6));
    CHECK(out.joints[0].generalized_force[0] == out.transmissions[0].shaft_load_torque);
    CHECK_THAT(out.joint_drive_torques[0].torque, WithinRel(0.01 * 2.0 * g, 1e-6));
}

TEST_CASE("native adapter: two transmissions on one shaft are refused", "[PHY-018]") {
    NativeAdapter adapter;
    Doc doc = belt();
    doc.bodies.push_back(body("other", -1, "prismatic", "[1, 0, 0]", 1.0, "[]", "[]", {}, "[1, 0, 0]"));
    doc.transmissions = doc.transmissions.substr(0, doc.transmissions.size() - 1) + ", " +
                        doc.transmissions.substr(1, doc.transmissions.size() - 2) + "]";
    CHECK_THROWS_AS(load(adapter, doc), AdapterError);
}

TEST_CASE("native adapter: scheduled slip loses the fraction of the shaft travel", "[PHY-006]") {
    // Gravity off; the shaft turns at a constant drive rate; with slip s the engine's offset grows by s n dtheta,
    // published back in shaft units as s dtheta.
    NativeAdapter adapter;
    Doc doc = belt();
    doc.gravity = "[0, 0, 0]";
    load(adapter, doc);
    CHECK_THROWS_AS(adapter.set_transmission_slip(0, 1.5), AdapterError);
    CHECK_THROWS_AS(adapter.set_transmission_slip(3, 0.5), AdapterError);
    adapter.set_transmission_slip(0, 0.25);
    for (int n = 1; n <= 200; ++n) {
        drive(adapter, 0.002 * n, 10.0, 0.2);
        adapter.step();
    }
    const double shaft = adapter.outputs().joint_positions[0];
    CHECK(adapter.outputs().transmissions[0].slipping);
    CHECK_THAT(adapter.outputs().transmissions[0].slip, WithinRel(0.25 * shaft, 1e-9));
}

// ===== Energy through a limit, a belt and a drive hand-off (PHY-034, ruling 49; ENG-013) =====

namespace {

// Mechanical energy of the belt fixture with the carriage on a lower limit at 0: kinetic, gravitational (m g x),
// the belt's elastic energy k (n theta - x)^2 / 2 (no backlash, no slip) and a drive's potential K (theta - rest)^2 / 2.
struct BeltEnergy {
    double shaft_inertia = 1e-4;
    double carriage_mass = 2.0;
    double n = 0.01;
    double k = 1e5;

    [[nodiscard]] double mechanical(const NativeAdapter& adapter) const {
        const auto& out = adapter.outputs();
        const double theta = out.joint_positions[0];
        const double x = out.joint_positions[1];
        const double omega = out.bodies[0].angular_velocity[2];
        const double v = out.bodies[1].linear_velocity[2];
        const double stretch = (n * theta) - x;
        return (0.5 * shaft_inertia * omega * omega) + (0.5 * carriage_mass * v * v) + (carriage_mass * g * x) +
               (0.5 * k * stretch * stretch);
    }

    [[nodiscard]] static double drive(double stiffness, double rest, double theta) {
        return 0.5 * stiffness * (theta - rest) * (theta - rest);
    }
};

}  // namespace

TEST_CASE("native adapter: a drive law handed over between ticks adds no energy and keeps a limit seated",
          "[PHY-034][ENG-013]") {
    // A brake's hand-off (G12's E-stop, brief M3-E6): tick law A is a soft spring K0 whose rest r0 lies far below the
    // shaft (a slipping brake's rest theta + T_b / K_s), pressing the carriage into its lower limit through the belt;
    // law B is a stiff hold K1 at the shaft's angle r1 at the end of law A. Oracle: each engine step under a fixed
    // spring law is backward Euler on a conservative system with dampers and an inelastic limit row, so
    // E(q') + V(q') <= E(q) + V(q) for that law V. Across the hand-off the substep law moves from A to B over the tick;
    // when the substep law is the convex blend V_f = (1 - f) V0 + f V1, the energy put in by each law change is
    // (f_k - f_k-1) (V1 - V0)(q) at the substep's start state, and V1 - V0 < 0 while the shaft stays within
    // sqrt(K0 / K1) |r1 - r0| = 0.29 rad of r1 (it moves by microradians), so
    // E(end of B) + V1(end of B) <= E(end of A) + V0(end of A). From then on law B is fixed: E + V1 never rises.
    // A rest interpolated from r0 under the stiffness K1 instead stores K1 (0.9 |r1 - r0|)^2 / 2 = 3.0e4 J in one
    // substep. The carriage is pushed into its bound by gravity and the belt throughout, and the anticipatory limit
    // row (ruling 43) lands it on the bound exactly: x == 0 bitwise every tick. Round-off: energies of order 1 J
    // carry about 1e-15 relative per step, so 1e-9 J is far above it and far below any injection.
    const double k0 = 1e-3;
    const double r0 = -50.0;
    const double k1 = 30.0;
    const double round_off = 1e-9;
    const BeltEnergy energy;
    for (const int substeps : {1, 10}) {
        CAPTURE(substeps);
        NativeAdapter adapter;
        Doc doc = belt();
        doc.bodies[1] = body("carriage", -1, "prismatic", "[0, 0, 1]", 2.0, "[]", "[]", DofSpec{"0.0", "0.0", "null"},
                             "[0.5, 0, 0]");
        doc.substeps = substeps;
        load(adapter, doc);
        for (int n = 0; n < 300; ++n) {
            drive(adapter, r0, k0, 0.0);
            adapter.step();
            REQUIRE(adapter.outputs().joint_positions[1] == 0.0);
        }
        const double r1 = adapter.outputs().joint_positions[0];
        double before = energy.mechanical(adapter) + BeltEnergy::drive(k0, r0, r1);
        for (int n = 0; n < 300; ++n) {
            drive(adapter, r1, k1, 0.0);
            adapter.step();
            const double theta = adapter.outputs().joint_positions[0];
            const double after = energy.mechanical(adapter) + BeltEnergy::drive(k1, r1, theta);
            CAPTURE(n, before, after);
            REQUIRE(adapter.outputs().joint_positions[1] == 0.0);
            REQUIRE(after <= before + round_off);
            before = after;
        }
    }
}

TEST_CASE("native adapter: a belt shaft released from rest loses its stated efficiency loss", "[ENG-056][PHY-031]") {
    // E9 (transmission.hpp (iv), briefs M3-X2i, M4-E10). The carriage (m = 2 kg) starts on a belt stretched to the
    // document's start value x_0 (m g / k as printed, so F_0 = -k x_0 is m g to the print's six digits), the shaft
    // (J = 1e-4) at rest with no drive: the first step releases it. Pass 1 takes the larger loss at rest and ends near
    // omega_s / beta = 19 omega_s (the frozen form M3-X2i measured), outside the band, so the step is re-solved with
    // the loss as the torque (1 - eta_b) n F_0 against the pass-1 direction (the load back-drives the shaft), no c.
    // The re-solve is backward Euler on (shaft, carriage) with a = b = [n, -1], s = h c_b + h^2 k:
    //   S = [[J + n^2 s, -n s], [-n s, m + s]],  f = [-n F_0 eta_b, F_0 - m g],  omega_1 = h (S^-1 f)_0
    // exactly (start at rest, so the -h^2 K v term is zero); asserted to 1e-9 relative (round-off only).
    // The record: over the first steps the belt unloads while the shaft turns, so the re-solved steps sum a loss
    // energy E > 0 and a bound B > 0 (evaluation start 0 here; whether B exceeds 0.05 E is the line's business, tested
    // in Python); a reload clears the record.
    NativeAdapter adapter;
    Doc doc = belt("0.0", "0.95");
    const double m = 2.0;
    const double k = 1e5;
    const double c_b = 50.0;
    const double n = 0.01;
    const double h = 1e-3;
    const double J = 1e-4;
    const std::string start = std::to_string(-m * g / k);
    doc.starts = R"([{"body": 1, "value": )" + start + "}]";
    load(adapter, doc);
    REQUIRE(adapter.efficiency_damping_record()->values.empty());
    adapter.step();
    const double f0 = -k * std::stod(start);
    const double s = h * c_b + h * h * k;
    const double s00 = J + n * n * s;
    const double s01 = -n * s;
    const double s11 = m + s;
    const double f_shaft = -n * f0 * 0.95;
    const double f_carriage = f0 - m * g;
    const double predicted = std::abs(h * (s11 * f_shaft - s01 * f_carriage) / (s00 * s11 - s01 * s01));
    const double omega_1 = std::abs(adapter.outputs().bodies[0].angular_velocity[2]);
    std::printf("E9 release, end-rate form: omega_1 predicted %.9g, measured %.9g rad/s\n", predicted, omega_1);
    CHECK_THAT(omega_1, WithinRel(predicted, 1e-9));
    for (int step = 0; step < 50; ++step) {
        adapter.step();
    }
    const auto record = adapter.efficiency_damping_record();
    REQUIRE(record->values.size() == 1);
    CHECK(record->values[0].transmission == 0);
    std::printf("E9 release: loss energy %.6g J, bound %.6g J, ratio %.4g\n", record->values[0].energy,
                record->values[0].error, record->values[0].error / record->values[0].energy);
    CHECK(record->values[0].energy > 0.0);
    CHECK(record->values[0].error > 0.0);
    adapter.reset();
    load(adapter, doc);
    CHECK(adapter.efficiency_damping_record()->values.empty());
}

TEST_CASE("native adapter: a steadily turning belt shaft keeps paying its efficiency loss", "[ENG-056][PHY-031]") {
    // The shaft lifts the carriage at 2 rad/s under a drive whose rest runs at that rate, offset by the forward load
    // torque n m g / (eta K). From 0.5 s on the rate stays within [1.5, 2.5] rad/s (checked) and the motion is steady
    // to the band's 1e-9 (transmission.hpp (iv)): every step stands (the frozen form, exact there), none is re-solved,
    // so the sums the spin-up left in the record do not move.
    NativeAdapter adapter;
    load(adapter, belt("0.0", "0.95"));
    const double rate = 2.0;
    const double k_drive = 50.0;
    const double offset = 0.01 * 2.0 * g / (0.95 * k_drive);
    for (int step = 1; step <= 500; ++step) {
        drive(adapter, rate * 1e-3 * step + offset, k_drive, 0.5);
        adapter.step();
    }
    const auto record = adapter.efficiency_damping_record();
    const std::vector<mechsim::physics::native::EfficiencyDamping> spin_up = record->values;
    double lowest = rate;
    double highest = rate;
    for (int step = 501; step <= 1500; ++step) {
        drive(adapter, rate * 1e-3 * step + offset, k_drive, 0.5);
        adapter.step();
        const double omega = adapter.outputs().bodies[0].angular_velocity[2];
        lowest = std::min(lowest, omega);
        highest = std::max(highest, omega);
    }
    REQUIRE(lowest >= 1.5);
    REQUIRE(highest <= 2.5);
    REQUIRE(record->values.size() == spin_up.size());
    for (std::size_t i = 0; i < spin_up.size(); ++i) {
        CHECK(record->values[i].energy == spin_up[i].energy);
        CHECK(record->values[i].error == spin_up[i].error);
    }
}

TEST_CASE("native adapter: efficiency loss before the evaluation start is not summed", "[ENG-056][PHY-031]") {
    // The release fixture above (carriage on a belt stretched to m g / k, shaft at rest, no drive). Its large force
    // change is the release: the belt unloads over the first steps while the shaft spins up, which is where the
    // start-force bound is large against the loss (B / E per step 0.12 to 0.4 over steps 1 to 12, recorded); later
    // the carriage and shaft fall together at a nearly steady belt force (per step 0.01 to 0.05, recorded). Run for
    // 36 steps: evaluated from 0 the sums hold the release, B / E about 0.07, above PHY-031's 0.05 limit
    // (EFFICIENCY_LOSS_ERROR_LIMIT, translate.py), so a line is stated; evaluated from 0.02 s the same run sums only
    // the fall, about 0.03, no line. The gate is on the engine step's end time (`carried_evaluation_start`).
    const std::string start = std::to_string(-2.0 * g / 1e5);
    NativeAdapter early;
    Doc open = belt("0.0", "0.95");
    open.starts = R"([{"body": 1, "value": )" + start + "}]";
    open.evaluation_start = "0.0";
    load(early, open);
    NativeAdapter late;
    Doc gated = open;
    gated.evaluation_start = "0.02";
    load(late, gated);
    for (int step = 1; step <= 36; ++step) {
        early.step();
        late.step();
    }
    const auto from_zero = early.efficiency_damping_record();
    const auto from_late = late.efficiency_damping_record();
    REQUIRE(from_zero->values.size() == 1);
    REQUIRE(from_late->values.size() == 1);
    const double zero_ratio = from_zero->values[0].error / from_zero->values[0].energy;
    const double late_ratio = from_late->values[0].error / from_late->values[0].energy;
    std::printf("E9 gate: B / E from 0 %.4g (E %.6g J), from 0.02 s %.4g (E %.6g J)\n", zero_ratio,
                from_zero->values[0].energy, late_ratio, from_late->values[0].energy);
    CHECK(from_late->values[0].energy < from_zero->values[0].energy);
    CHECK(zero_ratio > 0.05);
    CHECK(late_ratio <= 0.05);
}

TEST_CASE("native adapter: a lossless or unloaded belt publishes no efficiency damping", "[ENG-043][PHY-031]") {
    // Efficiency 1: the loss and c are zero, so no step applies efficiency damping. Gravity off and nothing applied:
    // F = 0, so c = beta n abs(F) / omega_s = 0 as well.
    NativeAdapter adapter;
    Doc released = belt("0.0", "1.0");
    released.starts = R"([{"body": 1, "value": -1.962e-4}])";
    load(adapter, released);
    for (int step = 0; step < 50; ++step) {
        adapter.step();
    }
    CHECK(adapter.efficiency_damping_record()->values.empty());
    NativeAdapter idle;
    Doc unloaded = belt("0.0", "0.95");
    unloaded.gravity = "[0, 0, 0]";
    load(idle, unloaded);
    for (int step = 0; step < 50; ++step) {
        idle.step();
    }
    CHECK(idle.efficiency_damping_record()->values.empty());
}

// ===== Drives through transmissions (PHY-034, ruling 39; PHY-006, PHY-018) ===

namespace {

Doc screw(const std::string& inertia = "1e-2") {
    // Self-locking lead screw (lead 8 mm, n = 1.27e-3 m/rad): shaft J about z, a 2 kg carriage on a vertical prismatic,
    // k = 1e6 N/m, critical damping 2 sqrt(k m). The engine holds it by a one-sided velocity row on the shaft (ruling
    // 48), so the hold does not depend on J (run at 1e-5 and 1e-2).
    Doc doc;
    doc.elements = R"(["body", "joint.revolute", "joint.prismatic", "transmission.lead_screw"])";
    doc.bodies.push_back(body("shaft", -1, "revolute", "[0, 0, 1]", 0.1, "[]", "[]", {}, "[0, 0, 0]", "[0, 0, 0]",
                              "[" + inertia + ", 0, 0, 0, " + inertia + ", 0, 0, 0, " + inertia + "]"));
    doc.bodies.push_back(body("carriage", -1, "prismatic", "[0, 0, 1]", 2.0, "[]", "[]", {}, "[0.5, 0, 0]"));
    doc.transmissions = R"([{"type": "lead_screw", "input_body": 0, "output_body": 1, "ratio": 0.008, )"
                        R"("reverses": false, "efficiency": 0.4, "back_efficiency": 0.4, "self_locking": true, )"
                        R"("stiffness": 1e6, "damping": 2828.42712474619, "backlash": 0.0, "slip": 0.0}])";
    return doc;
}

Doc gear() {
    // Gear pair, ratio 4 (n = 1 / 4), efficiency 0.9: shaft J = 1e-4 and an output of 1e-2 kg m^2, both about z.
    Doc doc;
    doc.elements = R"(["body", "joint.revolute", "transmission.gear_pair"])";
    doc.bodies.push_back(body("shaft", -1, "revolute", "[0, 0, 1]", 0.1, "[]", "[]", {}, "[0, 0, 0]", "[0, 0, 0]",
                              "[1e-4, 0, 0, 0, 1e-4, 0, 0, 0, 1e-4]"));
    doc.bodies.push_back(body("output", -1, "revolute", "[0, 0, 1]", 1.0, "[]", "[]", {}, "[0.5, 0, 0]", "[0, 0, 0]",
                              "[1e-2, 0, 0, 0, 1e-2, 0, 0, 0, 1e-2]"));
    doc.transmissions = R"([{"type": "gear_pair", "input_body": 0, "output_body": 1, "ratio": 4.0, )"
                        R"("reverses": false, "efficiency": 0.9, "back_efficiency": 0.9, "self_locking": false, )"
                        R"("stiffness": 1e3, "damping": 1.0, "backlash": 0.0, "slip": 0.0}])";
    return doc;
}

// Static sag through a lossy transmission (ruling 47, PHY-034 tolerance row). The coupling starts stretched to its
// static force F (the output's start coordinate), the shaft at rest at 0, held by a drive K, D at rest 0; the sag is
// n F / K. Below omega_s the efficiency loss is the shaft damping c = |alpha| n F / omega_s (alpha = 1 / eta - 1
// forward, 1 - eta backward) at the gain n, so while |omega| < omega_s (asserted every step; the start speed is at
// most K (n F / K) / D < omega_s by the choice of D) the scheme is backward Euler on the linear two-DOF system: mass
// diag(J, m_out), stiffness k a a^T + diag(K, 0), damping c_t a a^T + diag(D + c, 0), a = [n, -1]. settling_steps
// returns N with rho^N <= 1e-20 over its step matrix; 1e-20 against the asserted 1e-6 leaves 1e14 for the start
// amplitude and conditioning. The run takes 1 step (the first, at the larger loss) + the larger of the two sides' N,
// the creep time constant tau = (c + D) / K setting the slow root.
constexpr double omega_s = 1e-4;

std::string number(double value) {
    std::array<char, 32> text{};
    std::snprintf(text.data(), text.size(), "%.17g", value);
    return text.data();
}
constexpr double sag_tolerance = 1e-6;

long settling_steps(const Eigen::Matrix2d& m, const Eigen::Matrix2d& k, const Eigen::Matrix2d& d, double h) {
    const Eigen::Matrix2d s = m + (h * d) + (h * h * k);
    const Eigen::Matrix2d si = s.inverse();
    Eigen::Matrix4d a;
    a.topLeftCorner<2, 2>() = Eigen::Matrix2d::Identity() - (h * h * si * k);
    a.topRightCorner<2, 2>() = h * si * m;
    a.bottomLeftCorner<2, 2>() = -h * si * k;
    a.bottomRightCorner<2, 2>() = si * m;
    const Eigen::EigenSolver<Eigen::Matrix4d> solver(a);
    double rho = 0.0;
    for (Eigen::Index i = 0; i < 4; ++i) {
        rho = std::max(rho, std::abs(solver.eigenvalues()[i]));
    }
    REQUIRE(rho < 1.0);
    return static_cast<long>(std::ceil(std::log(1e-20) / std::log(rho)));
}

struct SagCase {
    Doc doc;
    double n = 0.0;
    double force = 0.0;
    double eta = 1.0;
    double shaft_inertia = 0.0;
    double output_inertia = 0.0;
    double coupling_stiffness = 0.0;
    double coupling_damping = 0.0;
    std::vector<double> forces;
};

long sag_settling(const SagCase& c, double k, double d) {
    const double h = 1e-3;
    Eigen::Matrix2d ab;
    ab << c.n * c.n, -c.n, -c.n, 1.0;
    long longest = 0;
    for (const double alpha : {(1.0 / c.eta) - 1.0, 1.0 - c.eta}) {
        const double loss = alpha * c.n * c.force / omega_s;
        Eigen::Matrix2d stiffness = c.coupling_stiffness * ab;
        stiffness(0, 0) += k;
        Eigen::Matrix2d damping = c.coupling_damping * ab;
        damping(0, 0) += d + loss;
        longest = std::max(longest, settling_steps(Eigen::Vector2d(c.shaft_inertia, c.output_inertia).asDiagonal(),
                                                   stiffness, damping, h));
    }
    return 1 + longest;
}

void check_static_sag(const char* name, const SagCase& c, double k, double d) {
    const double target = c.n * c.force / k;
    REQUIRE(k * target / d < omega_s);
    const long derived = sag_settling(c, k, d);
    NativeAdapter adapter;
    load(adapter, c.doc);
    long observed = -1;
    double lag = 0.0;
    for (long i = 0; i < derived; ++i) {
        PhysicsInputs inputs;
        inputs.generalized_forces = c.forces;
        inputs.joint_drives.push_back(JointDrive{0, 0.0, k, d, true});
        adapter.set_inputs(inputs);
        adapter.step();
        REQUIRE(std::abs(adapter.outputs().bodies[0].angular_velocity[2]) < omega_s);
        lag = -adapter.outputs().joint_positions[0];
        if (observed < 0 && std::abs(lag - target) <= sag_tolerance * target) {
            observed = i + 1;
        }
    }
    std::printf("  %s static sag: n F / K %.15g measured %.15g; settling derived %ld steps, observed %ld\n", name,
                target, lag, derived, observed);
    CHECK_THAT(lag, WithinRel(target, sag_tolerance));
}

// Move then stop (ruling 47): the rest ramps at u = 100 omega_s for `ramp` steps (the shaft runs at u, the gain at
// n / eta exactly), then holds. Let L be the last step of the run whose shaft speed is at or above omega_s; from L on
// every step is below omega_s, so the scheme is the linear backward Euler of sag_settling and its count N (rho^N <=
// 1e-20, set by the creep tau = (n F (1 / eta - 1) / omega_s + D) / K) applies from the state at L, whose deviation
// is at most of the order of the moving lag (D u + n F / eta) / K, about 1e2 of the sag, inside the 1e14 margin. The
// run lasts ramp + 4 N steps and asserts L + N within it, then the sag n F / K (1e-6) at L + N and at the end.
void check_stop_sag(const char* name, const SagCase& c, double k, double d, int ramp) {
    const double h = 1e-3;
    const double u = 100.0 * omega_s;
    const double target = c.n * c.force / k;
    const long derived = sag_settling(c, k, d);
    const long horizon = ramp + (4 * derived);
    NativeAdapter adapter;
    load(adapter, c.doc);
    std::vector<double> lags;
    long last_fast = -1;
    for (long i = 0; i < horizon; ++i) {
        const double rest = u * h * static_cast<double>(std::min<long>(i + 1, ramp));
        PhysicsInputs inputs;
        inputs.generalized_forces = c.forces;
        inputs.joint_drives.push_back(JointDrive{0, rest, k, d, true});
        adapter.set_inputs(inputs);
        adapter.step();
        if (std::abs(adapter.outputs().bodies[0].angular_velocity[2]) >= omega_s) {
            last_fast = i;
        }
        lags.push_back(rest - adapter.outputs().joint_positions[0]);
    }
    REQUIRE(last_fast >= ramp / 2);
    REQUIRE(last_fast + derived < horizon);
    long observed = -1;
    for (long i = last_fast + 1; i < horizon && observed < 0; ++i) {
        if (std::abs(lags[static_cast<std::size_t>(i)] - target) <= sag_tolerance * target) {
            observed = i - last_fast;
        }
    }
    const double settled = lags[static_cast<std::size_t>(last_fast + derived)];
    std::printf("  %s stop sag: n F / K %.15g measured %.15g; last step above omega_s %ld, derived %ld more, "
                "observed %ld\n",
                name, target, settled, last_fast + 1, derived, observed);
    CHECK_THAT(settled, WithinRel(target, sag_tolerance));
    CHECK_THAT(lags.back(), WithinRel(target, sag_tolerance));
}

// Runs a drive on joint 0 at rest rate u (end-of-step rest u t_n) for steps; returns rest - q at the end.
double drive_lag(NativeAdapter& adapter, double u, double k, double d, int steps, const std::vector<double>& forces = {}) {
    double rest = 0.0;
    for (int n = 1; n <= steps; ++n) {
        rest = u * n * 1e-3;
        PhysicsInputs inputs;
        inputs.generalized_forces = forces;
        inputs.joint_drives.push_back(JointDrive{0, rest, k, d, true});
        adapter.set_inputs(inputs);
        adapter.step();
    }
    return rest - adapter.outputs().joint_positions[0];
}

}  // namespace

TEST_CASE("native adapter: a belt drive is lossless at rest and follows the efficiency by power direction",
          "[PHY-034]") {
    // Belt n = r = 0.01, eta = 0.8, carriage m = 2 under g, drive K = 50, D = 0.5 on the shaft. At steady state the
    // carriage moves at constant speed, so the belt carries F = m g (its damper sees dE/dt = 0) and the shaft balances
    // K (rest - q') - D w = gain F at the end state (backward Euler on the drive, ruling 42), the gain at or above
    // omega_s exactly (ruling 47):
    //   lifting (w = u > 0, shaft drives the load, P < 0): gain n / eta, lag (D u + n m g / eta) / K;
    //   lowering (w = -u, load drives the shaft, P > 0): gain n eta, lag (-D u + n eta m g) / K.
    // Settling: reflected inertia J + m n^2 = 3e-4 with K = 50, D = 0.5 is overdamped, slow root about 100 1/s, so
    // 3 s leave e^-300 of the start transient. Static sag n m g / K: check_static_sag, at K = 1e5 and D = 2500 so the
    // creep (tau = (c + D) / K, 30 ms) settles within its derived count and the start speed stays below omega_s.
    const double n = 0.01;
    const double eta = 0.8;
    const double m = 2.0;
    const double k = 50.0;
    const double d = 0.5;
    const double u = 1.0;
    {
        SagCase c;
        c.doc = belt("0.0", "0.8");
        c.doc.starts = R"([{"body": 1, "value": )" + number(-m * g / 1e5) + "}]";
        c.n = n;
        c.force = m * g;
        c.eta = eta;
        c.shaft_inertia = 1e-4;
        c.output_inertia = m;
        c.coupling_stiffness = 1e5;
        c.coupling_damping = 50.0;
        check_static_sag("belt", c, 1e5, 2500.0);
        check_stop_sag("belt", c, 1e5, 2500.0, 1000);
    }
    {
        NativeAdapter adapter;
        load(adapter, belt("0.0", "0.8"));
        const double lag = drive_lag(adapter, u, k, d, 3000);
        INFO("lifting lag " << lag << " closed form " << ((d * u) + (n * m * g / eta)) / k);
        CHECK_THAT(lag, WithinRel(((d * u) + (n * m * g / eta)) / k, 1e-6));
    }
    {
        NativeAdapter adapter;
        load(adapter, belt("0.0", "0.8"));
        const double lag = drive_lag(adapter, -u, k, d, 3000);
        INFO("lowering lag " << lag << " closed form " << ((-d * u) + (n * eta * m * g)) / k);
        CHECK_THAT(lag, WithinRel(((-d * u) + (n * eta * m * g)) / k, 1e-6));
    }
}

TEST_CASE("native adapter: a self-locking lead screw holds, lowers under a drive and lifts at n F / eta",
          "[PHY-006][PHY-018][PHY-034]") {
    // ENG-044, ruling 48, at rotor inertia 1e-5 and 1e-2 kg m^2. Hold: with no shaft torque the lock row binds every
    // step, so the shaft stays at exactly 0 (drift exactly zero) and the carriage hangs on the screw's stiffness at
    // -m g / k (critically damped carriage, 707 rad/s: 2 s leave e^-1400; 1e-6). Under a drive K = 10, D = 0.5
    // moving its rest at u = 1 rad/s, the carriage moves at constant speed, so the screw carries F = m g:
    //   lowering (rest -u t): the load would back-drive, the drive pushes the same way, no row, gain 0 (unresisted in
    //   this tier, ENG-044 as written): K (rest - q') + D u = 0, lag -D u / K;
    //   lifting (rest +u t): gain n / eta (u above omega_s), lag (D u + n m g / eta) / K.
    // Settling (both lags 1e-6): J + m n^2 is 1.3e-5 or 1e-2; at 1e-5 the drive mode is overdamped with slow root
    // K / D = 20 1/s, at 1e-2 it decays at D / 2 J = 25 1/s; 3 s leave at most e^-60.
    const double n = 0.008 / (2.0 * std::numbers::pi);
    const double m = 2.0;
    const double eta = 0.4;
    const double k = 10.0;
    const double d = 0.5;
    const double u = 1.0;
    for (const char* inertia : {"1e-5", "1e-2"}) {
        INFO("rotor inertia " << inertia);
        {
            NativeAdapter adapter;
            load(adapter, screw(inertia));
            for (int i = 0; i < 2000; ++i) {
                adapter.step();
                REQUIRE(adapter.outputs().joint_positions[0] == 0.0);
            }
            CHECK_THAT(adapter.outputs().joint_positions[1], WithinRel(-m * g / 1e6, 1e-6));
        }
        {
            NativeAdapter adapter;
            load(adapter, screw(inertia));
            const double lag = drive_lag(adapter, -u, k, d, 3000);
            std::printf("  J %s lowering lag %.15g closed form %.15g\n", inertia, lag, -d * u / k);
            CHECK_THAT(lag, WithinRel(-d * u / k, 1e-6));
        }
        {
            NativeAdapter adapter;
            load(adapter, screw(inertia));
            const double lag = drive_lag(adapter, u, k, d, 3000);
            const double target = ((d * u) + (n * m * g / eta)) / k;
            std::printf("  J %s lifting lag %.15g closed form %.15g\n", inertia, lag, target);
            CHECK_THAT(lag, WithinRel(target, 1e-6));
        }
    }
}

TEST_CASE("native adapter: a belt's backlash is a dead band equal to the lash on reversal", "[PHY-018]") {
    // Gravity off; the shaft is held by a drive at rest 0 (K = 50, D = 0.5) and the carriage pushed by a constant P,
    // first along -z, then reversed to +z. At static equilibrium the belt carries F = P on the side the load presses:
    // E = n theta - x = b / 2 + P / k, then E = -(b / 2 + P / k), so the reversal moves the carriage relative to the
    // shaft by b + 2 P / k: (x_B - x_A) - n (theta_B - theta_A) - 2 P / k = b exactly (no friction, no slip). The belt
    // mode (k = 1e5, m = 2, damping 50, backward Euler at x = 0.22) and the drive mode settle within 2 s to e^-30.
    const double n = 0.01;
    const double b = 0.002;
    const double p = 1.0;
    const double k = 1e5;
    Doc doc = belt("0.0", "1.0");
    doc.gravity = "[0, 0, 0]";
    doc.transmissions.replace(doc.transmissions.find(R"("backlash": 0.0)"), 15, R"("backlash": 0.002)");
    NativeAdapter adapter;
    load(adapter, doc);
    const auto hold = [&adapter](double force) {
        for (int i = 0; i < 2000; ++i) {
            PhysicsInputs inputs;
            inputs.generalized_forces = {0.0, force};
            inputs.joint_drives.push_back(JointDrive{0, 0.0, 50.0, 0.5, true});
            adapter.set_inputs(inputs);
            adapter.step();
        }
    };
    hold(-p);
    const double theta_a = adapter.outputs().joint_positions[0];
    const double x_a = adapter.outputs().joint_positions[1];
    CHECK_THAT((n * theta_a) - x_a, WithinAbs((b / 2.0) + (p / k), 1e-9));
    hold(p);
    const double theta_b = adapter.outputs().joint_positions[0];
    const double x_b = adapter.outputs().joint_positions[1];
    const double band = (x_b - x_a) - (n * (theta_b - theta_a)) - (2.0 * p / k);
    INFO("dead band " << band << " lash " << b);
    CHECK_THAT(band, WithinAbs(b, 1e-9));
}

TEST_CASE("native adapter: a joint's backlash is in series with its belt's", "[PHY-040][ENG-015]") {
    // The case above with the free play split between the belt (0.0005) and the carriage's joint (0.0015): one dead
    // band of their sum (joint_backlash.hpp, 1). The joint's field is optional in the document; a negative, a wrongly
    // sized and a non-numeric one are load errors.
    const auto split = [](const std::string& joint) {
        Doc doc = belt("0.0", "1.0");
        doc.gravity = "[0, 0, 0]";
        doc.transmissions.replace(doc.transmissions.find(R"("backlash": 0.0)"), 15, R"("backlash": 0.0005)");
        std::string& carriage = doc.bodies.at(1);
        const std::size_t upper = carriage.find(R"("upper": [)");
        REQUIRE(upper != std::string::npos);
        carriage.insert(carriage.find(']', upper) + 1, R"(, "backlash": )" + joint);
        return doc;
    };
    const double b = 0.002;
    const double p = 1.0;
    const double k = 1e5;
    NativeAdapter adapter;
    load(adapter, split("[0.0015]"));
    for (const double side : {-1.0, 1.0}) {
        for (int i = 0; i < 2000; ++i) {
            PhysicsInputs inputs;
            inputs.generalized_forces = {0.0, side * p};
            inputs.joint_drives.push_back(JointDrive{0, 0.0, 50.0, 0.5, true});
            adapter.set_inputs(inputs);
            adapter.step();
        }
        const double stretch = (0.01 * adapter.outputs().joint_positions[0]) - adapter.outputs().joint_positions[1];
        std::printf("  joint and belt backlash, stretch %.15g m, target %.15g m\n", stretch,
                    -side * ((b / 2.0) + (p / k)));
        CHECK_THAT(stretch, WithinAbs(-side * ((b / 2.0) + (p / k)), 1e-9));
    }
    for (const char* bad : {"[-0.001]", "[0.001, 0.001]", R"(["wide"])"}) {
        NativeAdapter refused;
        INFO(bad);
        CHECK_THROWS_AS(load(refused, split(bad)), AdapterError);
    }
    // Two holders: a drive on the belt's output, refused where the drive is set.
    PhysicsInputs inputs;
    inputs.joint_drives.push_back(JointDrive{1, 0.0, 50.0, 0.5, true});
    const auto drive_the_output = [&adapter, &inputs] {
        adapter.set_inputs(inputs);
        adapter.step();
    };
    CHECK_THROWS_AS(drive_the_output(), AdapterError);
}

TEST_CASE("native adapter: a gear pair turns the output at the ratio and loses the efficiency when driving",
          "[PHY-018][PHY-034]") {
    // n = 1 / 4, eta = 0.9, output load torque tau_L = -0.5 N m. Static hold: the gear carries F = 0.5 at gain n, so
    // the shaft sags n F / K (check_static_sag, K = 1e5, D = 1500: creep tau 16 ms). Driving at u = 2 rad/s under
    // K = 1, D = 0.05: the output turns at n u, and the shaft lags (D u + n F / eta) / K. Settling: J + I n^2 =
    // 7.25e-4 with K = 1, D = 0.05 is damped at zeta 0.93 (decay about 34 1/s); 3 s leave e^-100.
    const double n = 0.25;
    const double f = 0.5;
    const double k = 1.0;
    const double d = 0.05;
    const double u = 2.0;
    {
        SagCase c;
        c.doc = gear();
        c.doc.starts = R"([{"body": 1, "value": )" + number(-f / 1e3) + "}]";
        c.n = n;
        c.force = f;
        c.eta = 0.9;
        c.shaft_inertia = 1e-4;
        c.output_inertia = 1e-2;
        c.coupling_stiffness = 1e3;
        c.coupling_damping = 1.0;
        c.forces = {0.0, -f};
        check_static_sag("gear", c, 1e5, 1500.0);
        check_stop_sag("gear", c, 1e5, 1500.0, 1000);
    }
    NativeAdapter adapter;
    load(adapter, gear());
    const double lag = drive_lag(adapter, u, k, d, 3000, {0.0, -f});
    INFO("driving lag " << lag << " closed form " << ((d * u) + (n * f / 0.9)) / k);
    CHECK_THAT(lag, WithinRel(((d * u) + (n * f / 0.9)) / k, 1e-6));
    CHECK_THAT(adapter.outputs().bodies[1].angular_velocity[2], WithinRel(n * u, 1e-6));
}

TEST_CASE("native adapter: substeps interpolate the drive rest so the steady lag is exact", "[PHY-034][PHY-031]") {
    // Ruling 49. A 1 kg slider under g on a drive K = 100, D = 20 whose rest ramps at u = 0.1 m/s (end-of-tick rest
    // u t_n). Each engine step drives toward the rest at its own end time (interpolated from the previous tick's), so
    // backward Euler's steady state K (rest - q') - D u = m g holds at every engine step: lag (D u + m g) / K at 1 and
    // 4 substeps alike (1e-6). Taking the tick's rest at every substep would put the rest u h (S - s) / S ahead and
    // raise the lag by about 3 u h / 8 = 4e-5 m (3e-4 relative). Settling: critically damped at 10 rad/s, 3 s leave
    // 31 e^-30 of the start transient.
    const double m = 1.0;
    const double k = 100.0;
    const double d = 20.0;
    const double u = 0.1;
    for (const int substeps : {1, 4}) {
        Doc doc = slider(m);
        doc.substeps = substeps;
        NativeAdapter adapter;
        load(adapter, doc);
        CHECK(adapter.timestep() == 1e-3 / substeps);
        const double lag = drive_lag(adapter, u, k, d, 3000);
        std::printf("  substeps %d: lag %.15g closed form %.15g\n", substeps, lag, ((d * u) + (m * g)) / k);
        CHECK_THAT(lag, WithinRel(((d * u) + (m * g)) / k, 1e-6));
    }
}

TEST_CASE("native adapter: a joint undriven in the previous tick takes the tick-end rest on every substep",
          "[PHY-034][PHY-031]") {
    // Ruling 49, PHY-034 row. A 1 kg slider without gravity at 4 substeps (h = 2.5e-4): a tick without a drive, then
    // a tick driven to r1 = 0.01 (no previous rest: r1 on all four substeps), then one driven to r2 = 0.02 (rest
    // r1 + (r2 - r1) s / 4 on substep s). Each engine step is the scheme's own recurrence for a drive K = 100, D = 0:
    // (m + h^2 K) dv = h K (r - q) - h^2 K v, v += dv, q += h v (1e-12).
    const double m = 1.0;
    const double k = 100.0;
    const double h = 2.5e-4;
    Doc doc = slider(m);
    doc.gravity = "[0, 0, 0]";
    doc.substeps = 4;
    NativeAdapter adapter;
    load(adapter, doc);
    adapter.step();
    double q = 0.0;
    double v = 0.0;
    const auto engine_step = [&](double rest) {
        v += ((h * k * (rest - q)) - (h * h * k * v)) / (m + (h * h * k));
        q += h * v;
    };
    drive(adapter, 0.01, k, 0.0);
    adapter.step();
    for (int s = 1; s <= 4; ++s) {
        engine_step(0.01);
    }
    CHECK_THAT(adapter.outputs().joint_positions[0], WithinRel(q, 1e-12));
    drive(adapter, 0.02, k, 0.0);
    adapter.step();
    for (int s = 1; s <= 4; ++s) {
        engine_step(0.01 + (0.01 * s / 4.0));
    }
    CHECK_THAT(adapter.outputs().joint_positions[0], WithinRel(q, 1e-12));
}

TEST_CASE("native adapter: the scheme decay record outlives the adapter", "[PHY-031]") {
    std::shared_ptr<const mechsim::physics::native::DrivenSchemeDecayRecord> record;
    {
        const Doc doc = slider(1.0);
        NativeAdapter adapter;
        load(adapter, doc);
        record = adapter.scheme_decay_record();
        drive(adapter, 0.0, 1e4, 0.0);
        adapter.step();
    }
    REQUIRE(record->values.size() == 1);
    CHECK_THAT(record->values[0].decay, WithinRel(std::numbers::pi * 0.1, 1e-12));
}

TEST_CASE("native adapter: the largest scheme decay per driven joint is kept over the run", "[PHY-031][PHY-034]") {
    // Rulings 44, 45: a 1 kg slider on a drive K publishes pi omega h, omega = sqrt(K / m). K = 1e4 gives x = 0.1, then
    // K = 100 (x = 0.01): the kept value stays pi 0.1 (1e-12). At 2 substeps h halves, so x = 0.05. An undriven model
    // keeps nothing; the accessor needs a loaded model.
    const NativeAdapter unloaded;
    CHECK_THROWS_AS(unloaded.driven_scheme_decay(), AdapterError);
    for (const int substeps : {1, 2}) {
        Doc doc = slider(1.0);
        doc.substeps = substeps;
        NativeAdapter adapter;
        load(adapter, doc);
        adapter.step();
        CHECK(adapter.driven_scheme_decay().empty());
        for (int i = 0; i < 5; ++i) {
            drive(adapter, 0.0, 1e4, 0.0);
            adapter.step();
        }
        for (int i = 0; i < 5; ++i) {
            drive(adapter, 0.0, 100.0, 0.0);
            adapter.step();
        }
        const auto decay = adapter.driven_scheme_decay();
        REQUIRE(decay.size() == 1);
        CHECK(decay[0].joint == 0);
        CHECK_THAT(decay[0].decay, WithinRel(std::numbers::pi * 0.1 / substeps, 1e-12));
    }
}

// ===== Payloads and mid-run changes (PHY-006, PHY-008) ===================

TEST_CASE("native adapter: payload mass change, release and a second release", "[PHY-006][PHY-008]") {
    NativeAdapter adapter;
    Doc doc;
    doc.elements = R"(["body", "joint.prismatic", "joint.free"])";
    doc.bodies.push_back(body("carrier", -1, "prismatic", "[1, 0, 0]", 5.0));
    doc.bodies.push_back(body("payload", -1, "free", "[0, 0, 1]", 1.0, "[]", "[]", {}, "[0, 0, -0.2]"));
    doc.payloads = R"([{"body": 1, "carrier": 0}])";
    load(adapter, doc);
    REQUIRE(adapter.outputs().payloads.size() == 1);
    CHECK(adapter.outputs().payloads[0].attached);
    for (int n = 0; n < 200; ++n) {
        adapter.step();
    }
    // The weld is critically damped at 1 kHz: at rest it carries m g exactly (ENG-035).
    CHECK_THAT(adapter.outputs().payloads[0].force[2], WithinRel(g, 1e-6));
    CHECK_THROWS_AS(adapter.set_payload_mass(0, 2.0), AdapterError);
    adapter.set_payload_mass(1, 2.0);
    adapter.step();
    CHECK(adapter.events().size() == 1);
    CHECK(adapter.events()[0].kind == "payload_mass");
    adapter.release_load(1);
    adapter.step();
    REQUIRE(adapter.events().size() == 1);
    CHECK(adapter.events()[0].kind == "load_released");
    CHECK(adapter.events()[0].source == "payload");
    CHECK_FALSE(adapter.outputs().payloads[0].attached);
    CHECK(adapter.outputs().payloads[0].carrier == mechsim::kernel::kWorldBody);
    CHECK_THROWS_AS(adapter.release_load(1), AdapterError);
    CHECK_THROWS_AS(adapter.release_load(7), AdapterError);
}

namespace {

TEST_CASE("native adapter: a payload entry's explicit weld gains set its static compliance", "[PHY-006][INT-030]") {
    // The entry's weld (a breakable fastening's, sized by the build for the composite it holds) replaces the default
    // m w^2 gains: with k = 4 m w^2 the 1 kg payload sags m g / k = g / (4 w^2) = 6.2122e-8 m below
    // its start, a quarter of the default weld's g / w^2 (the default entry beside it, unchanged). At rest the weld
    // force is m g exactly; the 4x weld is overdamped (zeta 2), settled to far below 1e-12 m in 300 steps.
    const double w = 2.0 * std::numbers::pi * 1000.0;
    const std::string k = std::to_string(4.0 * w * w);
    const std::string c = std::to_string(2.0 * 4.0 * w);
    for (const bool explicit_gains : {false, true}) {
        NativeAdapter adapter;
        Doc doc;
        doc.elements = R"(["body", "joint.prismatic", "joint.free"])";
        doc.bodies.push_back(body("carrier", -1, "prismatic", "[1, 0, 0]", 5.0));
        doc.bodies.push_back(body("payload", -1, "free", "[0, 0, 1]", 1.0, "[]", "[]", {}, "[0, 0, -0.2]"));
        doc.payloads = R"([{"body": 1, "carrier": 0}])";
        if (explicit_gains) {
            doc.payloads = R"([{"body": 1, "carrier": 0, "weld": {"frequency": 1000.0, "stiffness": )";
            doc.payloads += k;
            doc.payloads += R"(, "damping": )";
            doc.payloads += c;
            doc.payloads +=
                R"(, "rotational_stiffness": [1, 0, 0, 0, 1, 0, 0, 0, 1], "rotational_damping": [0, 0, 0, 0, 0, 0, 0, 0, 0]}}])";
        }
        load(adapter, doc);
        const double z0 = adapter.outputs().bodies[1].position[2];
        for (int n = 0; n < 300; ++n) {
            adapter.step();
        }
        const double sag = z0 - adapter.outputs().bodies[1].position[2];
        double expected = g / (w * w);
        if (explicit_gains) {
            expected = g / std::stod(k);
        }
        std::printf("weld sag (explicit %d): target %.6e m, measured %.6e m\n", static_cast<int>(explicit_gains),
                    expected, sag);
        CHECK(std::abs(sag - expected) <= 1e-12);
        CHECK_THAT(adapter.outputs().payloads[0].force[2], WithinRel(g, 1e-9));
    }
}

TEST_CASE("native adapter: a malformed payload weld entry is refused", "[PHY-006][INT-030]") {
    const std::vector<std::string> welds = {
        R"({"stiffness": 1e6, "damping": 1e3, "rotational_stiffness": [1, 0, 0, 0, 1, 0, 0, 0, 1], "rotational_damping": [0, 0, 0, 0, 0, 0, 0, 0, 0]})",
        R"({"frequency": 1000, "stiffness": 1e6, "damping": 1e3, "rotational_stiffness": [1, 0, 0, 0, 1, 0, 0, 0], "rotational_damping": [0, 0, 0, 0, 0, 0, 0, 0, 0]})",
        R"({"frequency": 1000, "stiffness": -1, "damping": 1e3, "rotational_stiffness": [1, 0, 0, 0, 1, 0, 0, 0, 1], "rotational_damping": [0, 0, 0, 0, 0, 0, 0, 0, 0]})",
        R"({"frequency": 1000, "stiffness": 1e6, "damping": 1e3, "rotational_stiffness": [1, 2, 0, 0, 1, 0, 0, 0, 1], "rotational_damping": [0, 0, 0, 0, 0, 0, 0, 0, 0]})",
    };
    for (const std::string& weld : welds) {
        NativeAdapter adapter;
        Doc doc;
        doc.elements = R"(["body", "joint.prismatic", "joint.free"])";
        doc.bodies.push_back(body("carrier", -1, "prismatic", "[1, 0, 0]", 5.0));
        doc.bodies.push_back(body("payload", -1, "free", "[0, 0, 1]", 1.0, "[]", "[]", {}, "[0, 0, -0.2]"));
        doc.payloads = R"([{"body": 1, "carrier": 0, "weld": )";
        doc.payloads += weld;
        doc.payloads += "}]";
        CHECK_THROWS_AS(load(adapter, doc), AdapterError);
    }
}

// A load hung on a 4-segment rope from a fitting fixed to the world (no weld, no payloads entry): the rope starts
// straight at its rest length. Body 0 the fitting, body 1 the load.
constexpr double kFittingMass = 0.25;
constexpr double kRopeMu = 0.01;
constexpr double kRopeLength = 1.0;
constexpr double kRopeSegments = 4.0;
constexpr double kRopeEA = 1e5;

Doc hung_load(double mass) {
    Doc doc;
    doc.elements = R"(["body", "joint.free", "joint.fixed", "rope"])";
    doc.bodies.push_back(body("fitting", -1, "fixed", "[0, 0, 1]", kFittingMass));
    doc.bodies.push_back(body("load", -1, "free", "[0, 0, 1]", mass, "[]", "[]", {}, "[0, 0, -1]"));
    doc.ropes = R"([{"from_body": 0, "from_point": [0, 0, 0], "to_body": 1, "to_point": [0, 0, 0], )"
                R"("segments": 4, "axial_rigidity": 1e5, "damping": 200.0, "mass_per_length": 0.01, )"
                R"("rest_length": 1.0, "breaking_tension": null, "attachment_damping": 0.0, )"
                R"("attachment_friction": 0.0}])";
    doc.rope_payloads = "[1]";
    return doc;
}

std::string rope_json(int from_body, const std::string& from_point, int to_body, const std::string& to_point) {
    return R"({"from_body": )" + std::to_string(from_body) + R"(, "from_point": )" + from_point +
           R"(, "to_body": )" + std::to_string(to_body) + R"(, "to_point": )" + to_point +
           R"(, "segments": 4, "axial_rigidity": 1e5, "damping": 200.0, "mass_per_length": 0.01, )"
           R"("rest_length": 1.0, "breaking_tension": null, "attachment_damping": 0.0, "attachment_friction": 0.0})";
}

struct HungReading {
    double load_end_tension = 0.0;
    double load_z = 0.0;
    double fitting_reaction = 0.0;
};

HungReading hung_reading(const NativeAdapter& adapter) {
    return HungReading{adapter.rope_load_end_tensions()[0], adapter.outputs().bodies[1].position[2],
                       adapter.outputs().joints[0].reaction.force[2]};
}

}  // namespace

TEST_CASE("native adapter: a rope-hung payload takes a mass change mid-run", "[PHY-008][BLD-032][ENG-047]") {
    // Statics of the chain at rest (ADR 0016): the load end carries the load plus its end half-mass
    // s = mu L / (2 N), which the engine keeps on a mass change (the end fitting's share stays), so the load-end
    // tension goes from (m1 + s) g to (m2 + s) g. Every segment's tension rises by (m2 - m1) g, so the summed
    // stretch sum T_i (L / N) / EA rises by (m2 - m1) g L / EA and the load drops by that much. The fitting's joint
    // reaction (parent on child, +z up) carries the fitting, the whole rope and the load: (m_f + mu L + m) g.
    // Settling: the load's axial mode omega = sqrt(EA / (L m)) >= 223 rad/s with strain-rate damping 200 N s, a
    // damping rate (D / L) / (2 m) >= 50 1/s, so the 1e-4 m step transient falls below 1e-13 m (1e-9 relative of
    // the tension) in ln(1e9) / 50 = 0.42 s; 3 s is used (backward Euler damps further).
    constexpr double m1 = 1.0;
    constexpr double m2 = 2.0;
    constexpr int settle = 3000;
    const double share = kRopeMu * kRopeLength / (2.0 * kRopeSegments);
    std::array<std::vector<double>, 2> runs;
    for (std::vector<double>& out : runs) {
        NativeAdapter adapter;
        load(adapter, hung_load(m1));
        for (int n = 0; n < settle; ++n) {
            adapter.step();
        }
        const HungReading before = hung_reading(adapter);
        std::printf("hung load m1: tension %.12g target %.12g; fitting reaction %.12g target %.12g\n",
                    before.load_end_tension, (m1 + share) * g, before.fitting_reaction,
                    (kFittingMass + kRopeMu * kRopeLength + m1) * g);
        CHECK_THAT(before.load_end_tension, WithinRel((m1 + share) * g, 1e-9));
        CHECK_THAT(before.fitting_reaction, WithinRel((kFittingMass + kRopeMu * kRopeLength + m1) * g, 1e-9));

        CHECK_THROWS_AS(adapter.set_payload_mass(0, m2), AdapterError);
        adapter.set_payload_mass(1, m2);
        std::vector<mechsim::kernel::ModelChangeEvent> listed;
        std::int64_t listed_tick = -1;
        const std::int64_t change_tick = adapter.outputs().steps + 1;
        for (int n = 0; n < settle; ++n) {
            adapter.step();
            for (const mechsim::kernel::ModelChangeEvent& change : adapter.outputs().model_changes) {
                listed.push_back(change);
                listed_tick = adapter.outputs().steps;
            }
        }
        REQUIRE(listed.size() == 1);
        CHECK(listed[0].kind == mechsim::kernel::ModelChangeKind::PayloadMass);
        CHECK(listed[0].index == 1);
        CHECK(listed[0].value == m2);
        CHECK(listed_tick == change_tick);

        const HungReading after = hung_reading(adapter);
        const double stretch = (m2 - m1) * g * kRopeLength / kRopeEA;
        std::printf("hung load m2: tension %.12g target %.12g; extra stretch %.12g target %.12g; fitting reaction "
                    "%.12g target %.12g\n",
                    after.load_end_tension, (m2 + share) * g, before.load_z - after.load_z, stretch,
                    after.fitting_reaction, (kFittingMass + kRopeMu * kRopeLength + m2) * g);
        CHECK_THAT(after.load_end_tension, WithinRel((m2 + share) * g, 1e-9));
        CHECK_THAT(before.load_z - after.load_z, WithinRel(stretch, 1e-9));
        CHECK_THAT(after.fitting_reaction, WithinRel((kFittingMass + kRopeMu * kRopeLength + m2) * g, 1e-9));
        out = {before.load_end_tension, before.load_z, after.load_end_tension, after.load_z, after.fitting_reaction};
    }
    CHECK(runs[0] == runs[1]);
}

TEST_CASE("native adapter: a rope-hung payload releases with its rope and takes no carrier", "[PHY-008][BLD-032]") {
    SECTION("release through release_load: the rope's load end, once") {
        NativeAdapter adapter;
        load(adapter, hung_load(1.0));
        adapter.step();
        CHECK_THROWS_AS(adapter.set_payload_attachment(1, 0), AdapterError);
        CHECK_THROWS_AS(adapter.release_load(0), AdapterError);
        adapter.release_load(1);
        adapter.step();
        REQUIRE(adapter.events().size() == 1);
        CHECK(adapter.events()[0].kind == "load_released");
        CHECK(adapter.events()[0].source == "rope");
        CHECK_THROWS_AS(adapter.release_load(1), AdapterError);
        CHECK_THROWS_AS(adapter.release_load(2), AdapterError);
    }
    SECTION("release through an attachment to the world") {
        NativeAdapter adapter;
        load(adapter, hung_load(1.0));
        adapter.step();
        adapter.set_payload_attachment(1, mechsim::kernel::kWorldBody);
        adapter.step();
        REQUIRE(adapter.events().size() == 1);
        CHECK(adapter.events()[0].source == "rope");
        CHECK_THROWS_AS(adapter.set_payload_attachment(1, mechsim::kernel::kWorldBody), AdapterError);
    }
    SECTION("the payload list stays the welded payloads") {
        NativeAdapter adapter;
        load(adapter, hung_load(1.0));
        CHECK(adapter.outputs().payloads.empty());
    }
}

TEST_CASE("native adapter: the rope payloads are the document's list, never inferred", "[DES-050][PHY-006][PHY-008]") {
    SECTION("a document without the list is refused at load, naming the key") {
        NativeAdapter adapter;
        Doc doc = hung_load(1.0);
        doc.rope_payloads.clear();
        CHECK_THROWS_WITH(load(adapter, doc), Catch::Matchers::ContainsSubstring("rope_payloads"));
    }
    SECTION("an empty list: the hung free body is no payload") {
        NativeAdapter adapter;
        Doc doc = hung_load(1.0);
        doc.rope_payloads = "[]";
        load(adapter, doc);
        adapter.step();
        CHECK_THROWS_WITH(adapter.set_payload_mass(1, 2.0), Catch::Matchers::ContainsSubstring("'load'"));
        CHECK_THROWS_WITH(adapter.release_load(1), Catch::Matchers::ContainsSubstring("release_load: body 1 'load'"));
        CHECK_THROWS_AS(adapter.set_payload_attachment(1, mechsim::kernel::kWorldBody), AdapterError);
        adapter.release_load(2);
        adapter.step();
        REQUIRE(adapter.events().size() == 1);
        CHECK(adapter.events()[0].source == "rope");
    }
    SECTION("a listed body must be a free body under world at the load end of a rope, and not welded") {
        Doc fixed = hung_load(1.0);
        fixed.rope_payloads = "[0]";
        NativeAdapter a;
        CHECK_THROWS_WITH(load(a, fixed), Catch::Matchers::ContainsSubstring("'fitting'"));
        Doc ropeless = hung_load(1.0);
        ropeless.bodies.push_back(body("loose", -1, "free", "[0, 0, 1]", 1.0, "[]", "[]", {}, "[2, 0, 0]"));
        ropeless.rope_payloads = "[2]";
        NativeAdapter b;
        CHECK_THROWS_WITH(load(b, ropeless), Catch::Matchers::ContainsSubstring("no rope"));
        Doc twice = hung_load(1.0);
        twice.rope_payloads = "[1, 1]";
        NativeAdapter c;
        CHECK_THROWS_WITH(load(c, twice), Catch::Matchers::ContainsSubstring("twice"));
        Doc welded = hung_load(1.0);
        welded.payloads = R"([{"body": 1, "carrier": 0}])";
        NativeAdapter d;
        CHECK_THROWS_WITH(load(d, welded), Catch::Matchers::ContainsSubstring("welded"));
        Doc outside = hung_load(1.0);
        outside.rope_payloads = "[5]";
        NativeAdapter f;
        CHECK_THROWS_AS(load(f, outside), AdapterError);
    }
}

namespace {

Doc fixed_load(double carrier_mass, double payload_mass) {
    Doc doc;
    doc.elements = R"(["body", "joint.prismatic", "joint.fixed"])";
    doc.bodies.push_back(body("carrier", -1, "prismatic", "[1, 0, 0]", carrier_mass));
    doc.bodies.push_back(body("payload", 0, "fixed", "[0, 0, 1]", payload_mass, "[]", "[]", {}, "[0, 0, -0.2]"));
    doc.fixed_payloads = "[1]";
    return doc;
}

}  // namespace

// Ruling 24: a payload attached at t = 0 that no fault releases is a fixed child of its carrier, and a mass change
// on it is a mass change on that child (TST-052). The carrier slides on x under gravity along -z, so neither gravity
// nor the payload's weight does work on the one DOF and the system stays at rest whatever the payload's mass. At rest
// the fixed joint carries the payload's weight, reaction (parent on child, world-aligned) = (0, 0, m g), and the
// carrier's joint carries the subtree, (0, 0, (m_c + m) g). Both are Newton-Euler recursions of a few products on
// magnitudes near 50 N, exact to round-off; 1e-12 relative is ~10^4 ulp, far below any physical term.
TEST_CASE("native adapter: a fixed payload named by the document takes a mass change", "[TST-052][PHY-008]") {
    const double mc = 3.0;
    const double m1 = 2.5;
    const double m2 = 5.216;
    NativeAdapter adapter;
    load(adapter, fixed_load(mc, m1));
    CHECK(adapter.outputs().payloads.empty());
    for (int n = 0; n < 20; ++n) {
        adapter.step();
    }
    CHECK_THAT(adapter.outputs().joints[1].reaction.force[2], WithinRel(m1 * g, 1e-12));
    CHECK_THAT(adapter.outputs().joints[0].reaction.force[2], WithinRel((mc + m1) * g, 1e-12));
    adapter.set_payload_mass(1, m2);
    adapter.step();
    REQUIRE(adapter.events().size() == 1);
    CHECK(adapter.events()[0].kind == "payload_mass");
    CHECK_THAT(adapter.outputs().joints[1].reaction.force[2], WithinRel(m2 * g, 1e-12));
    CHECK_THAT(adapter.outputs().joints[0].reaction.force[2], WithinRel((mc + m2) * g, 1e-12));
    CHECK(adapter.outputs().bodies[0].linear_velocity[0] == 0.0);
    CHECK_THROWS_AS(adapter.set_payload_mass(0, 2.0), AdapterError);
    CHECK_THROWS_AS(adapter.set_payload_mass(1, 0.0), AdapterError);
    CHECK_THROWS_AS(adapter.set_payload_attachment(1, mechsim::kernel::kWorldBody), AdapterError);
    CHECK_THROWS_AS(adapter.release_load(1), AdapterError);
}

TEST_CASE("native adapter: the fixed payloads are the document's list, never inferred", "[TST-052][DES-050]") {
    SECTION("without the key a fixed child takes no mass change, as before") {
        NativeAdapter adapter;
        Doc doc = fixed_load(3.0, 2.5);
        doc.fixed_payloads.clear();
        load(adapter, doc);
        adapter.step();
        CHECK_THROWS_WITH(adapter.set_payload_mass(1, 5.0), Catch::Matchers::ContainsSubstring("'payload'"));
    }
    SECTION("a listed body must be on a fixed joint to a carrier body, listed once, and no other payload") {
        Doc free_body = fixed_load(3.0, 2.5);
        free_body.elements = R"(["body", "joint.prismatic", "joint.fixed", "joint.free"])";
        free_body.bodies.push_back(body("loose", -1, "free", "[0, 0, 1]", 1.0, "[]", "[]", {}, "[2, 0, 0]"));
        free_body.fixed_payloads = "[2]";
        NativeAdapter a;
        CHECK_THROWS_WITH(load(a, free_body), Catch::Matchers::ContainsSubstring("'loose' is not on a fixed joint"));
        Doc slider = fixed_load(3.0, 2.5);
        slider.fixed_payloads = "[0]";
        NativeAdapter b;
        CHECK_THROWS_WITH(load(b, slider), Catch::Matchers::ContainsSubstring("'carrier' is not on a fixed joint"));
        Doc to_world = fixed_load(3.0, 2.5);
        to_world.bodies.push_back(body("anchor", -1, "fixed", "[0, 0, 1]", 1.0, "[]", "[]", {}, "[2, 0, 0]"));
        to_world.fixed_payloads = "[2]";
        NativeAdapter c;
        CHECK_THROWS_WITH(load(c, to_world), Catch::Matchers::ContainsSubstring("'anchor' is not on a fixed joint"));
        Doc twice = fixed_load(3.0, 2.5);
        twice.fixed_payloads = "[1, 1]";
        NativeAdapter d;
        CHECK_THROWS_WITH(load(d, twice), Catch::Matchers::ContainsSubstring("twice"));
        Doc outside = fixed_load(3.0, 2.5);
        outside.fixed_payloads = "[5]";
        NativeAdapter f;
        CHECK_THROWS_AS(load(f, outside), AdapterError);
    }
}

TEST_CASE("native adapter: a counterweight on an unnamed rope is no payload; the named payload still changes",
          "[DES-050][PHY-006][PHY-008][BLD-032]") {
    // Body 0 a fitting fixed to the world; body 1 the named payload (m1 = 1 kg) on rope 0 from the fitting's origin;
    // body 2 a counterweight (m_c = 3 kg) on rope 1 from the fitting's point 0.5 m along x, both straight down at rest
    // length. Each rope's statics are the one-rope oracle's (brief M3-N5): the load end carries its body plus its end
    // half-mass s = mu L / (2 N) = 1.25e-3 kg, (m + s) g. A mass change on the counterweight is refused naming it, so
    // its rope still reads (m_c + s) g = 29.4422625 N after the payload goes to m2 = 2 kg, whose rope reads (m2 + s) g
    // = 19.6322625 N. Settling as in the one-rope case: the slowest axial mode is the counterweight's,
    // omega = sqrt(EA / (L m_c)) = 183 rad/s, damping rate (D / L) / (2 m_c) = 33 1/s, so the 1e-4 m step transient
    // falls under 1e-9 relative in ln(1e9) / 33 = 0.62 s; 3 s is used before and after the change.
    constexpr double m1 = 1.0;
    constexpr double m2 = 2.0;
    constexpr double counterweight = 3.0;
    constexpr int settle = 3000;
    const double share = kRopeMu * kRopeLength / (2.0 * kRopeSegments);
    Doc doc = hung_load(m1);
    doc.bodies.push_back(body("counterweight", -1, "free", "[0, 0, 1]", counterweight, "[]", "[]", {}, "[0.5, 0, -1]"));
    doc.ropes = "[" + rope_json(0, "[0, 0, 0]", 1, "[0, 0, 0]") + ", " + rope_json(0, "[0.5, 0, 0]", 2, "[0, 0, 0]") +
                "]";
    NativeAdapter adapter;
    load(adapter, doc);
    for (int n = 0; n < settle; ++n) {
        adapter.step();
    }
    CHECK_THROWS_WITH(adapter.set_payload_mass(2, 5.0), Catch::Matchers::ContainsSubstring("'counterweight'"));
    CHECK_THROWS_WITH(adapter.release_load(2), Catch::Matchers::ContainsSubstring("'counterweight'"));
    adapter.set_payload_mass(1, m2);
    for (int n = 0; n < settle; ++n) {
        adapter.step();
    }
    const std::vector<double> tensions = adapter.rope_load_end_tensions();
    REQUIRE(tensions.size() == 2);
    std::printf("named payload %.12g target %.12g; counterweight %.12g target %.12g\n", tensions[0],
                (m2 + share) * g, tensions[1], (counterweight + share) * g);
    CHECK_THAT(tensions[0], WithinRel((m2 + share) * g, 1e-9));
    CHECK_THAT(tensions[1], WithinRel((counterweight + share) * g, 1e-9));
}

TEST_CASE("native adapter: a payload on two ropes shares the load and releases both ropes in one step",
          "[DES-050][PHY-008][BLD-032][ENG-047]") {
    // Two identical vertical ropes from a world-fixed fitting's points (+-0.2, 0, 0) to the payload's points
    // (+-0.2, 0, 0), payload m = 1 kg at rest length below: by symmetry each rope carries half the payload plus its own
    // end half-mass s = mu L / (2 N) = 1.25e-3 kg, as the one-rope oracle counts it (9.8222625 N for 1 kg on one
    // rope), so each load-end tension is (m / 2 + s) g = 4.9172625 N. Settling: each rope's axial mode on half the
    // mass, omega = sqrt(EA / (L m / 2)) = 447 rad/s, damping rate (D / L) / m = 200 1/s: 3 s is far past rounding.
    // release_load(payload) releases both ropes in the step that follows: two rope events, both read slack, and the
    // payload falls freely from rest. Semi-implicit Euler from z0 at rest: v_k = -g h k,
    // z_n = z0 - h sum_{k=1..n} g h k = z0 - g h^2 n (n + 1) / 2, exact to rounding (no other force acts: no contact, no drag). A second release ends
    // the run.
    constexpr double mass = 1.0;
    constexpr int settle = 3000;
    constexpr double h = 1e-3;
    const double share = kRopeMu * kRopeLength / (2.0 * kRopeSegments);
    Doc doc = hung_load(mass);
    doc.ropes = "[" + rope_json(0, "[0.2, 0, 0]", 1, "[0.2, 0, 0]") + ", " +
                rope_json(0, "[-0.2, 0, 0]", 1, "[-0.2, 0, 0]") + "]";
    NativeAdapter adapter;
    load(adapter, doc);
    for (int n = 0; n < settle; ++n) {
        adapter.step();
    }
    const std::vector<double> held = adapter.rope_load_end_tensions();
    REQUIRE(held.size() == 2);
    std::printf("two ropes: tensions %.12g, %.12g target %.12g\n", held[0], held[1], (mass / 2.0 + share) * g);
    CHECK_THAT(held[0], WithinRel((mass / 2.0 + share) * g, 1e-9));
    CHECK_THAT(held[1], WithinRel((mass / 2.0 + share) * g, 1e-9));
    const double z0 = adapter.outputs().bodies[1].position[2];
    adapter.release_load(1);
    adapter.step();
    REQUIRE(adapter.events().size() == 2);
    CHECK(adapter.events()[0].kind == "load_released");
    CHECK(adapter.events()[0].source == "rope");
    CHECK(adapter.events()[1].kind == "load_released");
    CHECK(adapter.events()[1].source == "rope");
    REQUIRE(adapter.outputs().ropes.size() == 2);
    CHECK(adapter.outputs().ropes[0].slack);
    CHECK(adapter.outputs().ropes[1].slack);
    constexpr int fall = 99;
    for (int n = 0; n < fall; ++n) {
        adapter.step();
    }
    const double steps = fall + 1.0;
    const double drop = g * h * h * steps * (steps + 1.0) / 2.0;
    std::printf("free fall after %g steps: %.15g target %.15g\n", steps, z0 - adapter.outputs().bodies[1].position[2],
                drop);
    CHECK_THAT(z0 - adapter.outputs().bodies[1].position[2], WithinRel(drop, 1e-12));
    CHECK_THROWS_AS(adapter.release_load(1), AdapterError);
}

TEST_CASE("native adapter: a joint spring offset and stiffness change move the rest", "[PHY-008]") {
    // A revolute spring K0 = 10 with rest 0, heavy damping, no gravity: after set_spring_stiffness(0, 40) and
    // set_spring_offset(0, 0.2) the static rest is 0.2 (the force -K1 (q - 0.2) vanishes there).
    NativeAdapter adapter;
    Doc doc;
    doc.elements = R"(["body", "joint.revolute"])";
    doc.gravity = "[0, 0, 0]";
    doc.bodies.push_back(body("arm", -1, "revolute", "[0, 0, 1]", 1.0, "[10.0]", "[1.0]"));
    load(adapter, doc);
    CHECK_THROWS_AS(adapter.set_spring_offset(1, 0.1), AdapterError);
    CHECK_THROWS_AS(adapter.set_spring_stiffness(0, -1.0), AdapterError);
    adapter.set_spring_stiffness(0, 40.0);
    adapter.set_spring_offset(0, 0.2);
    for (int n = 0; n < 20000; ++n) {
        adapter.step();
    }
    CHECK_THAT(adapter.outputs().joint_positions[0], WithinAbs(0.2, 1e-9));
}

TEST_CASE("native adapter: constraint disable and its index check", "[PHY-008]") {
    NativeAdapter adapter;
    Doc doc;
    doc.elements = R"(["body", "joint.free", "joint.fixed", "constraint.point"])";
    doc.bodies.push_back(body("ball", -1, "free", "[0, 0, 1]", 1.0));
    doc.bodies.push_back(body("world_anchor", -1, "fixed", "[0, 0, 1]", 1.0));
    doc.neutral_bodies = 1;
    doc.constraints = R"([{"type": "point", "body_a": 0, "body_b": 1, "point_a": [0, 0, 0], )"
                      R"("point_b": [0, 0, 0]}])";
    load(adapter, doc);
    adapter.step();
    REQUIRE(adapter.outputs().constraints.size() == 1);
    CHECK_THAT(adapter.outputs().constraints[0].force[2], WithinRel(g, 1e-6));
    CHECK_THROWS_AS(adapter.disable_constraint(1), AdapterError);
    adapter.disable_constraint(0);
    adapter.step();
    CHECK(adapter.events()[0].kind == "constraint_disabled");
    CHECK_THROWS_AS(adapter.disable_constraint(0), AdapterError);
}

// ===== Members and ropes (PHY-004, PHY-007) ==============================

namespace {

// A pinned-pinned steel bar along world x on the world (8 segments, l = 1 / 8), gravity -y in its bending plane, and a
// 2 kg carriage on a world prismatic joint along x carried by it (ENG-052, PHY-035): neutral body 0 is the carriage.
struct CarriedBar {
    double ei = 2e11 * 1e-8;
    double rho_a = 7800.0 * 1e-4;
    double carriage = 2.0;
    int segments = 8;

    [[nodiscard]] Doc doc(int substeps) const {
        Doc d;
        d.elements = R"(["body", "joint.prismatic", "lumped_member"])";
        d.gravity = "[0, -9.81, 0]";
        d.bodies.push_back(body("carriage", -1, "prismatic", "[1, 0, 0]", carriage));
        d.members = R"([{"parent": -1, "position": [0, 0, 0], "orientation": [1, 0, 0, 0], "youngs_modulus": 2e11, )"
                    R"("area_moment": 1e-8, "density": 7800, "area": 1e-4, "length": 1.0, "node_damping": 0.0, )"
                    R"("roller_mass_fraction": 0.001, "segments": 8, "ends": "simply_supported", "carried": [0]}])";
        d.starts = R"([{"body": 0, "value": 0.35}])";
        d.substeps = substeps;
        return d;
    }

    // Kinetic, gravitational (m g y) and elastic energy of the carriage and the member's chain bodies (the pin segment
    // and the eight segments, published after the neutral body), plus the carried weight's potential m_c g u(x_c), u
    // the lever-rule interpolation of the load nodes' heights (ENG-052: the pair's work with a constant load). The
    // roller (1e-3 of the member's mass, moving along x at second order in the deflection, about 1e-5 m/s here) holds
    // below 1e-13 J and is left out. The carried mass's kinetic energy m_c u'(x_c)^2 / 2 (brief M3-E7d: the carriage's
    // mass loads the member's deflection motion), u' the same interpolation of the load nodes' vertical speeds.
    [[nodiscard]] double energy(const NativeAdapter& adapter) const {
        const auto& out = adapter.outputs();
        const double l = 1.0 / segments;
        const double v = out.bodies[0].linear_velocity[0];
        double total = 0.5 * carriage * v * v;
        std::vector<double> angles;
        std::vector<double> xs{0.0};
        std::vector<double> ys{out.bodies[1].position[1]};
        std::vector<double> rates{out.bodies[1].linear_velocity[1]};
        for (std::size_t b = 1; b < out.bodies.size(); ++b) {
            const auto& pose = out.bodies[b];
            double span = l;
            if (b == 1 || b + 1 == out.bodies.size()) {
                span = 0.5 * l;
            }
            const double theta = 2.0 * std::atan2(pose.orientation[3], pose.orientation[0]);
            angles.push_back(theta);
            const Eigen::Vector3d half(0.5 * span * std::cos(theta), 0.5 * span * std::sin(theta), 0.0);
            const Eigen::Vector3d omega(pose.angular_velocity[0], pose.angular_velocity[1], pose.angular_velocity[2]);
            const Eigen::Vector3d origin(pose.linear_velocity[0], pose.linear_velocity[1], pose.linear_velocity[2]);
            const Eigen::Vector3d com_velocity = origin + omega.cross(half);
            const double m = rho_a * span;
            total += (0.5 * m * com_velocity.squaredNorm()) + (0.5 * m * span * span / 12.0 * omega.z() * omega.z()) +
                     (m * g * (pose.position[1] + half.y()));
            if (b > 1) {
                xs.push_back((static_cast<double>(b) - 1.5) * l);
                ys.push_back(pose.position[1]);
                rates.push_back(origin.y());
            }
            if (b + 1 == out.bodies.size()) {
                xs.push_back(1.0);
                ys.push_back(pose.position[1] + (2.0 * half.y()));
                rates.push_back(origin.y() + (2.0 * omega.cross(half).y()));
            }
        }
        const double k = ei / l;
        for (std::size_t j = 1; j < angles.size(); ++j) {
            const double bend = angles[j] - angles[j - 1];
            total += 0.5 * k * bend * bend;
        }
        const double x = out.joint_positions[0];
        std::size_t node = 0;
        while (node + 2 < xs.size() && xs[node + 1] <= x) {
            ++node;
        }
        const double w = (xs[node + 1] - x) / (xs[node + 1] - xs[node]);
        total += carriage * g * ((w * ys[node]) + ((1.0 - w) * ys[node + 1]));
        const double rate = (w * rates[node]) + ((1.0 - w) * rates[node + 1]);
        total += 0.5 * carriage * rate * rate;
        return total;
    }
};

}  // namespace

TEST_CASE("native adapter: a drive vanishing on a carried carriage at ten substeps adds no energy",
          "[PHY-035][ENG-052][PHY-034]") {
    // The stop path (brief M3-E7 from the E6 review): a drive (K 2000 N/m, D 100 N s/m, rest 0.4 m) moves the carriage
    // from 0.35 m and holds it for 500 ticks; then no tick sets inputs, so the drive is gone from the next tick's first
    // substep on. The carriage's load on the member is its weight, constant (no moment: its origin is on the axis, no
    // axial force once the drive is gone), so the pair is a constant force and E + m_c g u(x_c) is the energy of a
    // conservative system stepped by backward Euler (the member carries no node damping): it never rises, from the
    // tick before the drive vanished (whose stored K (x - rest)^2 / 2 is counted there) on. The carriage keeps the
    // speed it had when the drive vanished (asserted below 1e-5 m/s, under 5e-6 m in the 0.5 s); the lever weights
    // then move without the pair doing work, changing m_c g u(x_c) by at most m_c g max|u'| dx = 19.6 N x 2e-4 x
    // 5e-6 m = 2e-8 J over the run, below 1e-10 J per tick. Round-off: energies of a few J, 1e-15 relative per step:
    // 1e-9 J is far above both. Run at 10 substeps (h = 0.1 ms) and at 1.
    const CarriedBar bar;
    for (const int substeps : {1, 10}) {
        CAPTURE(substeps);
        NativeAdapter adapter;
        load(adapter, bar.doc(substeps));
        for (int n = 0; n < 500; ++n) {
            drive(adapter, 0.4, 2000.0, 100.0);
            adapter.step();
        }
        const double x = adapter.outputs().joint_positions[0];
        const double speed = adapter.outputs().bodies[0].linear_velocity[0];
        double before = bar.energy(adapter) + (0.5 * 2000.0 * (x - 0.4) * (x - 0.4));
        double worst = -std::numeric_limits<double>::infinity();
        for (int n = 0; n < 500; ++n) {
            adapter.step();
            const double after = bar.energy(adapter);
            worst = std::max(worst, after - before);
            before = after;
        }
        CAPTURE(worst, x, speed);
        CHECK(worst <= 1e-9);
        CHECK(std::abs(speed) <= 1e-5);
        CHECK(adapter.carried_deflection().size() == 1);
        CHECK(adapter.carried_deflection()[0] > 0.0);
    }
}

namespace {

// A boom free to turn about z, 1 kg and 0.1 kg m^2 about its pivot, with a steel bar of 1 m in one segment (a hinge at
// 0.5 m of stiffness k = E I / L) that carries a 1 kg load of inertia `spin` fixed at 0.75 m, no gravity.
Doc turning_boom(double spin) {
    Doc doc;
    doc.elements = R"(["body", "joint.revolute", "joint.fixed", "lumped_member"])";
    doc.gravity = "[0, 0, 0]";
    doc.bodies.push_back(body("boom", -1, "revolute", "[0, 0, 1]", 1.0, "[]", "[]", {}, "[0, 0, 0]", "[0, 0, 0]",
                              "[0.1, 0, 0, 0, 0.1, 0, 0, 0, 0.1]"));
    std::ostringstream inertia;
    inertia << std::setprecision(17) << "[1e-4, 0, 0, 0, 1e-4, 0, 0, 0, " << spin << "]";
    doc.bodies.push_back(
        body("load", 0, "fixed", "[0, 0, 1]", 1.0, "[]", "[]", {}, "[0.75, 0, 0]", "[0, 0, 0]", inertia.str()));
    doc.members = R"([{"parent": 0, "position": [0, 0, 0], "orientation": [1, 0, 0, 0], "youngs_modulus": 2e11, )"
                  R"("area_moment": 1e-8, "density": 7800, "area": 1e-4, "length": 1.0, "node_damping": 0.0, )"
                  R"("roller_mass_fraction": 0.001, "segments": 1, "ends": "cantilever", "carried": [1], )"
                  R"("name": "boom", "carried_joints": ["load_mount"]}])";
    return doc;
}

// Its most engine steps per 1 ms by hand (member_loads.hpp, One mode and one parent rotation): the mode grows when
// r > (1 + x^2) / 2, r free of the step and x = w h, so the shortest step taken has x = sqrt(2 r - 1).
double most_steps(double spin) {
    const double bar = 7800.0 * 1e-4 * 0.5;
    const double bar_spin = bar * 0.25 / 12.0;
    const double theta = 0.1 + (bar * 0.5625) + bar_spin + 0.5625 + spin;
    const double cross = (bar * 0.75 * 0.25) + bar_spin;
    const double hinge = (bar * 0.0625) + bar_spin + 0.0625;
    const double reduced = (theta * hinge) - (cross * cross);
    const double r = ((0.75 * 0.25) + (0.75 * spin)) * cross / reduced;
    return 1e-3 * std::sqrt(2e11 * 1e-8 * theta / reduced / ((2.0 * r) - 1.0));
}

// The load's spin at which `most_steps` is `target`, from which on it falls.
double spin_for(double target) {
    double low = 0.0;
    double high = 100.0;
    for (int i = 0; i < 200; ++i) {
        const double middle = 0.5 * (low + high);
        const double most = most_steps(middle);
        if (!(most > 0.0) || most > target) {
            low = middle;
        } else {
            high = middle;
        }
    }
    return high;
}

// The message of the first step's error, empty when it runs.
std::string first_step_error(const Doc& doc, bool driven) {
    NativeAdapter adapter;
    load(adapter, doc);
    if (driven) {
        drive(adapter, 0.0, 500.0, 0.0);
    }
    try {
        adapter.step();
    } catch (const AdapterError& error) {
        return error.cause();
    }
    return "";
}

}  // namespace

TEST_CASE("native adapter: the counts a carried start takes are the ones that run, and the refusal names the sure ones",
          "[PHY-035][ENG-052][PHY-009]") {
    // Brief M9-P1. The boom's load is spun up until its hand count is 5.5: 5 engine steps per step run and 6 do not.
    const double spin = spin_for(5.5);
    std::printf("carried start: spin %.9g kg m^2, most steps by hand %.9g\n", spin, most_steps(spin));
    Doc doc = turning_boom(spin);
    // Free, and with a drive of 500 N m/rad on the boom: the answer is that of the drives the first step had.
    std::array<int, 2> taken{};
    for (const bool driven : {false, true}) {
        CAPTURE(driven);
        NativeAdapter adapter;
        load(adapter, doc);
        CHECK_FALSE(adapter.carried_record()->takes);
        if (driven) {
            drive(adapter, 0.0, 500.0, 0.0);
        }
        adapter.step();
        const auto record = adapter.carried_record();
        REQUIRE(record->takes);
        for (int count = 1; count <= 12; ++count) {
            CAPTURE(count);
            Doc other = doc;
            other.substeps = count;
            const bool runs = first_step_error(other, driven).empty();
            CHECK(record->takes(count) == runs);
            if (runs) {
                ++taken.at(static_cast<std::size_t>(driven));
            }
        }
        // It outlives the adapter's model, and goes with the next load.
        adapter.reset();
        CHECK(record->takes(1));
        load(adapter, slider(1.0));
        CHECK_FALSE(record->takes);
    }
    CHECK(taken[0] == 5);
    CHECK(taken[1] != taken[0]);
    doc.substeps = 9;
    const std::string refused = first_step_error(doc, false);
    std::printf("  %s\n", refused.c_str());
    CHECK(
        refused.find("engine: flexible body 'boom', which carries joint 'load_mount': the time step of 0.111 ms is too "
                     "short for how this body carries its load. Every number up to `physics: {substeps: 5}` runs "
                     "(member 0: carried joint of body 1 at s = 0.75") == 0);

    // Spun up to 1.5 one step per step is all that runs (brief M9-P3).
    Doc single = turning_boom(spin_for(1.5));
    single.substeps = 2;
    const std::string one = first_step_error(single, false);
    std::printf("  %s\n", one.c_str());
    CHECK(one.find("carries its load. `physics: {substeps: 1}` runs (member 0: ") != std::string::npos);
    CHECK(one.find("very number up to") == std::string::npos);

    // Spun up a hundredfold not even one step per step runs, and there is no count to name.
    const std::string none = first_step_error(turning_boom(100.0 * spin), false);
    std::printf("  %s\n", none.c_str());
    CHECK(none.find("Not even `substeps: 1` runs: leave `flexible` out of this body (member 0: ") != std::string::npos);
    CHECK(none.find("very number up to") == std::string::npos);
}

TEST_CASE("native adapter: a static start that finds no static state says why and what to do", "[PHY-038][ENG-054]") {
    // Brief M9-P1. Nothing holds the free slider: that is said. Gravity of 1e-8 m/s^2 holds the rod, but too weakly for
    // 400 solves (the engine's own test): "no stiffness" is not said. Both end with what to do.
    Doc weak;
    weak.gravity = "[0, 0, -1e-8]";
    weak.elements = R"(["body", "joint.revolute"])";
    weak.bodies.push_back(body("rod", -1, "revolute", "[1, 0, 0]", 1.0, "[]", "[]", {}, "[0, 0, 0]", "[0, 0, -0.5]"));
    weak.starts = R"([{"body": 0, "value": 0.3}])";
    const std::string advice =
        ". Leave `static_start` out of the case and set `evaluate_from`, under its `integrity`, to a time when the "
        "machine has come to rest";
    const std::string unheld = "no stiffness, support or limit holds it at the start pose (ENG-054)";
    for (const auto& [doc, held] : {std::pair{slider(1.0), false}, std::pair{weak, true}}) {
        NativeAdapter adapter;
        Doc asked = doc;
        asked.static_start = "true";
        load(adapter, asked);
        adapter.step();
        std::string cause;
        try {
            adapter.step();
        } catch (const AdapterError& error) {
            CHECK(error.step() == 1);
            cause = error.cause();
        }
        std::printf("  %s\n", cause.c_str());
        CHECK(cause.find("engine: static start") == 0);
        CHECK(cause.ends_with(advice));
        CHECK((cause.find("did not converge within") != std::string::npos) == held);
        CHECK((cause.find(unheld) != std::string::npos) == !held);
    }
}

TEST_CASE("native adapter: carried bodies outside the neutral list are refused", "[PHY-035]") {
    const CarriedBar bar;
    Doc doc = bar.doc(1);
    doc.members.replace(doc.members.find(R"("carried": [0])"), 14, R"("carried": [3])");
    NativeAdapter adapter;
    CHECK_THROWS_AS(load(adapter, doc), AdapterError);
}


TEST_CASE("native adapter: a clamped member below eight segments is refused", "[PHY-007][PHY-018]") {
    NativeAdapter adapter;
    Doc doc;
    doc.elements = R"(["body", "joint.fixed", "lumped_member"])";
    doc.bodies.push_back(body("base", -1, "fixed", "[0, 0, 1]", 1.0));
    const std::string member = R"({"parent": 0, "position": [0, 0, 0], "orientation": [1, 0, 0, 0], )"
                               R"("youngs_modulus": 2e11, "area_moment": 1e-8, "density": 7800, "area": 1e-4, )"
                               R"("length": 1.0, "node_damping": 0.0, "roller_mass_fraction": 0.001, )";
    doc.members = "[" + member + R"("segments": 4, "ends": "clamped"}])";
    CHECK_THROWS_AS(load(adapter, doc), AdapterError);
    doc.members = "[" + member + R"("segments": 8, "ends": "cantilever"}])";
    load(adapter, doc);
    adapter.step();
    CHECK(adapter.outputs().members.size() == 1);
    // The neutral body, then the member's eight chain bodies root to tip (member node poses, BLD-017).
    REQUIRE(adapter.outputs().bodies.size() == 9);
    CHECK_THAT(adapter.outputs().bodies[1].position[0], WithinAbs(0.5 / 8.0, 1e-12));
    CHECK_THAT(adapter.outputs().bodies[8].position[0], WithinAbs(7.5 / 8.0, 1e-9));
    PhysicsInputs tip;
    tip.body_wrenches.push_back(mechsim::kernel::BodyWrench{8, {}});
    adapter.set_inputs(tip);
    tip.body_wrenches[0].body = 9;
    CHECK_THROWS_AS(adapter.set_inputs(tip), AdapterError);
}

TEST_CASE("native adapter: a rope holding a load publishes its tensions", "[PHY-004]") {
    // A 1 kg load on a 4-segment rope from the world; at rest every segment carries the load plus the rope below it.
    NativeAdapter adapter;
    Doc doc;
    doc.elements = R"(["body", "joint.free", "rope"])";
    doc.bodies.push_back(body("load", -1, "free", "[0, 0, 1]", 1.0, "[]", "[]", {}, "[0, 0, -1]"));
    doc.ropes = R"([{"from_body": -1, "from_point": [0, 0, 0], "to_body": 0, "to_point": [0, 0, 0], )"
                R"("segments": 4, "axial_rigidity": 1e5, "damping": 50.0, "mass_per_length": 0.01, )"
                R"("rest_length": 1.0, "breaking_tension": null, "attachment_damping": 0.0, )"
                R"("attachment_friction": 0.0}])";
    load(adapter, doc);
    for (int n = 0; n < 3000; ++n) {
        adapter.step();
    }
    REQUIRE(adapter.outputs().ropes.size() == 1);
    const std::vector<double> loads = adapter.rope_load_end_tensions();
    // Load end: the load plus half the last segment's mass (the end half-mass sits on the load body).
    CHECK_THAT(loads[0], WithinRel((1.0 + 0.01 * 0.125) * g, 1e-3));
    CHECK(adapter.rope_segment_tensions()[0].size() == 4);
    // Ruling 40: tension is the load end, max_tension the largest segment (the top one: load plus 3.5 segments).
    CHECK_THAT(adapter.outputs().ropes[0].tension, WithinRel((1.0 + 0.01 * 0.125) * g, 1e-3));
    CHECK(adapter.outputs().ropes[0].tension == loads[0]);
    CHECK_THAT(adapter.outputs().ropes[0].max_tension, WithinRel((1.0 + 0.01 * 0.875) * g, 1e-3));
    CHECK_FALSE(adapter.outputs().ropes[0].slack);
    CHECK_THROWS_AS(adapter.release_load(2), AdapterError);
    adapter.release_load(1);
    adapter.step();
    CHECK(adapter.events()[0].source == "rope");
}

// ===== Model change events (PHY-008, ruling 40) ===========================

namespace {

using mechsim::kernel::ModelChangeEvent;
using mechsim::kernel::ModelChangeKind;
using mechsim::kernel::ModelChangeSource;

// A 1 kg load hanging from the world on a 4-segment rope that starts unstretched: the load falls, the rope stretches
// and the tension passes 9.5 N (just under the load's weight; the first stretch overshoots to about 2 m g) a few
// steps in, so the rope snaps. Beside it a free ball held to the world by a point constraint, independent of the
// rope, so a constraint can be disabled at the start of a tick.
Doc snapping_rope(int substeps) {
    Doc doc;
    doc.elements = R"(["body", "joint.free", "joint.fixed", "constraint.point", "rope"])";
    doc.bodies.push_back(body("load", -1, "free", "[0, 0, 1]", 1.0, "[]", "[]", {}, "[0, 0, -1]"));
    doc.bodies.push_back(body("ball", -1, "free", "[0, 0, 1]", 1.0, "[]", "[]", {}, "[2, 0, 0]"));
    doc.bodies.push_back(body("world_anchor", -1, "fixed", "[0, 0, 1]", 1.0, "[]", "[]", {}, "[2, 0, 0]"));
    doc.neutral_bodies = 2;
    doc.constraints = R"([{"type": "point", "body_a": 1, "body_b": 2, "point_a": [0, 0, 0], )"
                      R"("point_b": [0, 0, 0]}])";
    doc.ropes = R"([{"from_body": -1, "from_point": [0, 0, 0], "to_body": 0, "to_point": [0, 0, 0], )"
                R"("segments": 4, "axial_rigidity": 1e5, "damping": 50.0, "mass_per_length": 0.01, )"
                R"("rest_length": 1.0, "breaking_tension": 9.5, "attachment_damping": 0.0, )"
                R"("attachment_friction": 0.0}])";
    doc.substeps = substeps;
    return doc;
}

struct Tick {
    std::int64_t tick = 0;
    ModelChangeEvent change;
};

std::vector<Tick> run_ticks(NativeAdapter& adapter, int ticks) {
    std::vector<Tick> out;
    for (int n = 1; n <= ticks; ++n) {
        adapter.step();
        for (const ModelChangeEvent& change : adapter.outputs().model_changes) {
            out.push_back(Tick{n, change});
        }
    }
    return out;
}

}  // namespace

TEST_CASE("native adapter: a snap lists RopeSnapped then LoadReleased, each once", "[PHY-004][PHY-008]") {
    // The engine detects the snap at the end of engine step k and releases the load in the same call (one
    // release_load path, ENG-047): both events belong to step k, RopeSnapped first.
    NativeAdapter reference;
    load(reference, snapping_rope(0));
    const std::vector<Tick> events = run_ticks(reference, 400);
    REQUIRE(events.size() == 2);
    CHECK(events[0].change.kind == ModelChangeKind::RopeSnapped);
    CHECK(events[0].change.source == ModelChangeSource::Rope);
    CHECK(events[0].change.index == 0);
    CHECK(events[0].change.value > 9.5);
    CHECK(events[1].change.kind == ModelChangeKind::LoadReleased);
    CHECK(events[1].change.source == ModelChangeSource::Rope);
    CHECK(events[1].change.index == 0);
    CHECK(events[1].tick == events[0].tick);
    const std::int64_t k = events[0].tick;
    REQUIRE(k >= 2);

    SECTION("two engine steps per tick: each event once, in the tick holding its engine step") {
        NativeAdapter adapter;
        adapter.load(PreparedModel{snapping_rope(2).text(), "", "1.0.0"}, Rate(500));
        CHECK(adapter.timestep() == 1e-3);
        const std::vector<Tick> paired = run_ticks(adapter, 200);
        REQUIRE(paired.size() == 2);
        CHECK(paired[0].change.kind == ModelChangeKind::RopeSnapped);
        CHECK(paired[0].change.value == events[0].change.value);
        CHECK(paired[0].tick == (k + 1) / 2);
        CHECK(paired[1].change.kind == ModelChangeKind::LoadReleased);
        CHECK(paired[1].tick == (k + 1) / 2);
    }
    SECTION("events from the first and the last engine step of one tick are both listed, in step order") {
        const int substeps = static_cast<int>(k);
        NativeAdapter adapter;
        adapter.load(PreparedModel{snapping_rope(substeps).text(), "", "1.0.0"}, Rate(1000, substeps));
        CHECK(adapter.timestep() == 1e-3);
        adapter.disable_constraint(0);
        adapter.step();
        const std::vector<ModelChangeEvent> first = adapter.outputs().model_changes;
        REQUIRE(first.size() == 3);
        CHECK(first[0].kind == ModelChangeKind::ConstraintDisabled);
        CHECK(first[0].source == ModelChangeSource::Constraint);
        CHECK(first[0].index == 0);
        CHECK(first[1].kind == ModelChangeKind::RopeSnapped);
        CHECK(first[1].value == events[0].change.value);
        CHECK(first[2].kind == ModelChangeKind::LoadReleased);
        CHECK(adapter.events().size() == 3);
        adapter.step();
        CHECK(adapter.outputs().model_changes.empty());
        CHECK(adapter.events().empty());
    }
    SECTION("run twice bitwise") {
        std::array<std::vector<double>, 2> runs;
        for (std::vector<double>& out : runs) {
            NativeAdapter adapter;
            adapter.load(PreparedModel{snapping_rope(2).text(), "", "1.0.0"}, Rate(500));
            for (int n = 0; n < 100; ++n) {
                adapter.step();
                out.push_back(adapter.outputs().ropes[0].tension);
                out.push_back(adapter.outputs().ropes[0].max_tension);
                out.push_back(adapter.outputs().bodies[0].position[2]);
                for (const ModelChangeEvent& change : adapter.outputs().model_changes) {
                    out.push_back(static_cast<double>(change.kind));
                    out.push_back(change.value);
                }
            }
        }
        CHECK(runs[0] == runs[1]);
    }
}

TEST_CASE("native adapter: substeps below one are refused", "[PHY-031]") {
    NativeAdapter adapter;
    Doc doc = slider(1.0);
    doc.substeps = -1;
    CHECK_THROWS_AS(load(adapter, doc), AdapterError);
}

TEST_CASE("native adapter: a carried evaluation start is read in seconds and refused below zero", "[PHY-035]") {
    // Ruling 74, member_loads.hpp Definition (d): the key is optional, a finite time at least 0.
    for (const char* good : {"0", "8.0"}) {
        NativeAdapter adapter;
        Doc doc = slider(1.0);
        doc.evaluation_start = good;
        CHECK_NOTHROW(load(adapter, doc));
    }
    NativeAdapter adapter;
    Doc doc = slider(1.0);
    doc.evaluation_start = "-0.5";
    CHECK_THROWS_AS(load(adapter, doc), AdapterError);
}

TEST_CASE("native adapter: a rope snap evaluation start is read in seconds and refused below zero", "[ENG-047]") {
    // INT-031, ruling 75 (rope.hpp, Snap): the key is optional, a finite time at least 0.
    for (const char* good : {"0", "8.0"}) {
        NativeAdapter adapter;
        Doc doc = slider(1.0);
        doc.snap_start = good;
        CHECK_NOTHROW(load(adapter, doc));
    }
    NativeAdapter adapter;
    Doc doc = slider(1.0);
    doc.snap_start = "-0.5";
    CHECK_THROWS_AS(load(adapter, doc), AdapterError);
}

TEST_CASE("native adapter: joint and member spring changes are listed once, in the next tick", "[PHY-008]") {
    NativeAdapter adapter;
    Doc doc;
    doc.elements = R"(["body", "joint.revolute", "joint.fixed", "lumped_member"])";
    doc.gravity = "[0, 0, 0]";
    doc.bodies.push_back(body("arm", -1, "revolute", "[0, 0, 1]", 1.0, "[10.0]", "[1.0]"));
    doc.bodies.push_back(body("base", -1, "fixed", "[0, 0, 1]", 1.0));
    doc.members = R"([{"parent": 1, "position": [0, 0, 0], "orientation": [1, 0, 0, 0], "youngs_modulus": 2e11, )"
                  R"("area_moment": 1e-8, "density": 7800, "area": 1e-4, "length": 1.0, "node_damping": 0.0, )"
                  R"("roller_mass_fraction": 0.001, "segments": 8, "ends": "cantilever"}])";
    doc.substeps = 2;
    adapter.load(PreparedModel{doc.text(), "", "1.0.0"}, Rate(500));
    adapter.set_spring_stiffness(0, 40.0);
    adapter.set_spring_offset(0, 0.2);
    adapter.set_spring_offset(3, 0.01);
    adapter.step();
    const std::vector<ModelChangeEvent> changes = adapter.outputs().model_changes;
    REQUIRE(changes.size() == 3);
    CHECK(changes[0].kind == ModelChangeKind::SpringStiffness);
    CHECK(changes[0].source == ModelChangeSource::Spring);
    CHECK(changes[0].index == 0);
    CHECK(changes[0].value == 40.0);
    CHECK(changes[1].kind == ModelChangeKind::SpringOffset);
    CHECK(changes[1].value == 0.2);
    CHECK(changes[2].kind == ModelChangeKind::SpringOffset);
    CHECK(changes[2].index == 3);
    CHECK(changes[2].value == 0.01);
    // The engine's own per-node event stays on events() only.
    REQUIRE(adapter.events().size() == 1);
    CHECK(adapter.events()[0].kind == "spring_offset");
    adapter.step();
    CHECK(adapter.outputs().model_changes.empty());
}

// ===== JSON reader =======================================================

TEST_CASE("native adapter: the JSON reader takes the translation's subset and refuses the rest", "[PHY-001]") {
    using mechsim::physics::native::json::ParseError;
    using mechsim::physics::native::json::Value;
    const Value v = Value::parse(R"({"a": [1, -2.5e-3, true, false, null], "b": "x\"\u0041"})");
    CHECK(v.at("a").array("a").size() == 5);
    CHECK(v.at("a").array("a")[1].number("n") == -2.5e-3);
    CHECK(v.at("b").string("b") == R"(x"A)");
    CHECK(v.at("a").array("a")[4].is_null());
    CHECK_THROWS_AS(Value::parse("[1, 2"), ParseError);
    CHECK_THROWS_AS(Value::parse("{} x"), ParseError);
    CHECK_THROWS_AS(Value::parse("[nan]"), ParseError);
    CHECK_THROWS_AS(v.at("missing"), ParseError);
    CHECK_THROWS_AS(v.at("b").number("b"), ParseError);
    CHECK_THROWS_AS(Value::parse("[1.5]").array("x")[0].integer("x"), ParseError);
}

TEST_CASE("native adapter: the JSON reader refuses duplicate keys and non-JSON numbers", "[PHY-009]") {
    using mechsim::physics::native::json::ParseError;
    using mechsim::physics::native::json::Value;
    CHECK_THROWS_AS(Value::parse(R"({"a": 1, "a": 2})"), ParseError);
    CHECK_THROWS_AS(Value::parse(R"({"a": {"b": 1, "b": 1}})"), ParseError);
    for (const char* bad : {"[+1]", "[01]", "[-01]", "[.5]", "[1.]", "[-.5]", "[0x10]", "[NaN]", "[nan]", "[Infinity]",
                            "[-Infinity]", "[inf]", "[1e]", "[1e+]", "[--1]", "[-]", "[1e999]", R"(["\x"])",
                            "[\"a\tb\"]"}) {
        CAPTURE(bad);
        CHECK_THROWS_AS(Value::parse(bad), ParseError);
    }
    for (const char* good : {"[0]", "[-0]", "[10]", "[0.5]", "[-0.5e-3]", "[1E+2]", "[1e2]", R"(["\/\\\""])"}) {
        CAPTURE(good);
        CHECK_NOTHROW(Value::parse(good));
    }
    CHECK(Value::parse("[1E+2]").array("x")[0].number("x") == 100.0);
}

TEST_CASE("native adapter: the JSON reader refuses empty, truncated and too deeply nested input", "[PHY-009]") {
    using mechsim::physics::native::json::ParseError;
    using mechsim::physics::native::json::Value;
    CHECK_THROWS_AS(Value::parse(""), ParseError);
    CHECK_THROWS_AS(Value::parse("   "), ParseError);
    const std::string text = slider(1.0).text();
    for (const std::size_t cut : {std::size_t{1}, text.size() / 2, text.size() - 1}) {
        CAPTURE(cut);
        CHECK_THROWS_AS(Value::parse(text.substr(0, cut)), ParseError);
    }
    // Depth cap: 64 nested arrays parse, 65 are refused.
    const std::string deep64 = std::string(64, '[') + std::string(64, ']');
    const std::string deep65 = std::string(65, '[') + std::string(65, ']');
    CHECK_NOTHROW(Value::parse(deep64));
    CHECK_THROWS_AS(Value::parse(deep65), ParseError);
    NativeAdapter adapter;
    CHECK_THROWS_AS(adapter.load(PreparedModel{"", "", "1.0.0"}, Rate(1000)), AdapterError);
    CHECK_THROWS_AS(adapter.load(PreparedModel{text.substr(0, text.size() - 1), "", "1.0.0"}, Rate(1000)),
                    AdapterError);
}

TEST_CASE("native adapter: every body index in the document is range-checked with the field named", "[PHY-009]") {
    // Each case swaps one index for one outside its range; the load ends with AdapterError naming the field.
    const auto refused = [](const Doc& doc, const std::string& field) {
        NativeAdapter adapter;
        try {
            load(adapter, doc);
        } catch (const AdapterError& error) {
            CAPTURE(error.cause());
            CHECK(error.cause().find(field) != std::string::npos);
            return;
        }
        FAIL("loaded a document with a bad " + field);
    };
    Doc parent = slider(1.0);
    parent.bodies[0] = body("slider", 0, "prismatic", "[0, 0, 1]", 1.0);
    refused(parent, "body parent");
    Doc neutral = slider(1.0);
    neutral.neutral_bodies = 2;
    refused(neutral, "neutral_bodies");
    Doc start = slider(1.0);
    start.starts = R"([{"body": 1, "value": 0.1}])";
    refused(start, "start body");
    Doc negative = slider(1.0);
    negative.starts = R"([{"body": -1, "value": 0.1}])";
    refused(negative, "start body");
    Doc constraint = slider(1.0);
    constraint.elements = R"(["body", "joint.prismatic", "constraint.point"])";
    constraint.constraints = R"([{"type": "point", "body_a": 0, "body_b": 5, "point_a": [0, 0, 0], )"
                             R"("point_b": [0, 0, 0]}])";
    refused(constraint, "constraint body_b");
    Doc member = slider(1.0);
    member.elements = R"(["body", "joint.prismatic", "lumped_member"])";
    member.members = R"([{"parent": 3, "position": [0, 0, 0], "orientation": [1, 0, 0, 0], "youngs_modulus": 2e11, )"
                     R"("area_moment": 1e-8, "density": 7800, "area": 1e-4, "length": 1.0, "node_damping": 0.0, )"
                     R"("roller_mass_fraction": 0.001, "segments": 8, "ends": "cantilever"}])";
    refused(member, "member parent");
    Doc rope = slider(1.0);
    rope.elements = R"(["body", "joint.prismatic", "rope"])";
    rope.ropes = R"([{"from_body": -2, "from_point": [0, 0, 0], "to_body": 0, "to_point": [0, 0, 0], )"
                 R"("segments": 4, "axial_rigidity": 1e5, "damping": 50.0, "mass_per_length": 0.01, )"
                 R"("rest_length": 1.0, "breaking_tension": null, "attachment_damping": 0.0, )"
                 R"("attachment_friction": 0.0}])";
    refused(rope, "rope from_body");
    Doc payload = slider(1.0);
    payload.payloads = R"([{"body": 4, "carrier": 0}])";
    refused(payload, "payload body");
    Doc geometry = slider(1.0);
    geometry.elements = R"(["body", "joint.prismatic", "contacts"])";
    geometry.contact = R"({"default": {"stiffness": 1e5, "damping": 10, "friction": 0.5}, "pairs": [], )"
                       R"("exclusions": [], "slip_velocity": 1e-4, "geometries": [{"kind": "sphere", "body": 7, )"
                       R"("position": [0, 0, 0], "orientation": [1, 0, 0, 0], "radius": 0.1, "length": 0, )"
                       R"("size": [0, 0, 0], "vertices": [], "material": "steel"}]})";
    refused(geometry, "geometry body");
}

// ===== Static start (PHY-038; ENG-054) =====================================
// The first adapter step of a static start is held: the start pose at rest, time advancing by the step. The solve runs
// at the start of the second step with the drives published at tick 0 (set_inputs between the two steps here, as the
// kernel's tick-0 exchange delivers them), then that step integrates from the solved state.

TEST_CASE("native adapter: a static start holds the first step and starts the second from the static state",
          "[PHY-038][ENG-054]") {
    // Slider m along +z on a joint spring k about 0 under gravity -z: the held first row is the start pose exactly
    // with zero velocity; the static state is q = -m g / k at v = 0, the step from it its own fixed point (f = c), so
    // the second row reads -m g / k to the spec's 1e-9 and the speed is the residual's, below 1e-9 sqrt(g m / k).
    const double m = 2.0;
    const double k = 100.0;
    NativeAdapter adapter;
    Doc doc;
    doc.bodies.push_back(body("slider", -1, "prismatic", "[0, 0, 1]", m, "[100]"));
    doc.static_start = "true";
    load(adapter, doc);
    const auto record = adapter.static_start_record();
    CHECK(record->requested);
    adapter.step();
    CHECK_FALSE(record->applied);
    CHECK(adapter.outputs().steps == 1);
    CHECK(adapter.outputs().joint_positions[0] == 0.0);
    CHECK(adapter.outputs().bodies[0].linear_velocity[2] == 0.0);
    adapter.step();
    CHECK(record->applied);
    CHECK(record->iterations > 0);
    CHECK(record->undriven.empty());
    CHECK_THAT(record->largest_change, WithinRel(m * g / k, 1e-9));
    CHECK_THAT(record->coordinate, Catch::Matchers::ContainsSubstring("slider"));
    CHECK_THAT(adapter.outputs().joint_positions[0], WithinRel(-m * g / k, 1e-9));
    CHECK(std::abs(adapter.outputs().bodies[0].linear_velocity[2]) < 1e-9 * std::sqrt(g * m / k));
    const int solves = record->iterations;
    adapter.step();
    CHECK(record->iterations == solves);
}

TEST_CASE("native adapter: the static start holds the tick-0 drive as a spring about its rest",
          "[PHY-038][PHY-034][ENG-054][ENG-051]") {
    // No model spring; the drive published at tick 0 (rest r, K) is the only stiffness: K (r - q) = m g.
    const double m = 1.5;
    const double stiffness = 300.0;
    const double rest = 0.02;
    NativeAdapter adapter;
    Doc doc = slider(m);
    doc.static_start = "true";
    load(adapter, doc);
    adapter.step();
    drive(adapter, rest, stiffness, 1.0);
    adapter.step();
    CHECK_THAT(adapter.outputs().joint_positions[0], WithinRel(rest - m * g / stiffness, 1e-9));
}

TEST_CASE("native adapter: a belt carriage held by its shaft's tick-0 drive sags by the series compliance",
          "[PHY-038][ENG-054][ENG-051][PHY-033]") {
    // Oracle 3 through the adapter. Belt E = n theta - x, F = k_b E on the carriage (+z), -n F on the shaft; at rest
    // the efficiency gain is the lossless n (the loss is Coulomb-like and vanishes at zero speed). With the drive a
    // spring K_d about 0: F = m g, theta = -n m g / K_d, x = -(m g / k_b + n^2 m g / K_d). Held first row: the start
    // pose exactly at zero speed, the belt unstretched so its force and the shaft's load torque (what a sensor
    // latches) are 0. After the solve, every step re-publishing the drive stays at the static state: the speed is
    // the residual's, below 1e-9 sqrt(g m / k_b), over 200 steps.
    const double m = 2.0;
    const double n = 0.01;
    const double belt_k = 1e5;
    const double drive_k = 50.0;
    NativeAdapter adapter;
    Doc doc = belt("0.0", "0.9");
    doc.static_start = "true";
    load(adapter, doc);
    adapter.step();
    const auto& held = adapter.outputs();
    CHECK(held.joint_positions[0] == 0.0);
    CHECK(held.joint_positions[1] == 0.0);
    CHECK(held.bodies[1].linear_velocity[2] == 0.0);
    CHECK(held.bodies[0].angular_velocity[2] == 0.0);
    CHECK(held.transmissions[0].force == 0.0);
    CHECK(held.joints[0].generalized_force[0] == 0.0);
    drive(adapter, 0.0, drive_k, 0.5);
    adapter.step();
    const double sag = m * g / belt_k + n * n * m * g / drive_k;
    CHECK_THAT(adapter.outputs().joint_positions[1], WithinRel(-sag, 1e-9));
    CHECK_THAT(adapter.outputs().joint_positions[0], WithinRel(-n * m * g / drive_k, 1e-9));
    CHECK(adapter.static_start_record()->undriven.empty());
    double fastest = 0.0;
    for (int step = 0; step < 200; ++step) {
        drive(adapter, 0.0, drive_k, 0.5);
        adapter.step();
        fastest = std::max(fastest, std::abs(adapter.outputs().bodies[1].linear_velocity[2]));
    }
    std::printf("  belt carriage: fastest %.3g m/s after the static start\n", fastest);
    CHECK(fastest < 1e-9 * std::sqrt(g * m / belt_k));
}

TEST_CASE("native adapter: a drive published one tick late leaves its shaft free in the solve and listed",
          "[PHY-038][ENG-054][ENG-013]") {
    // The same belt carriage with a lower travel bound at -0.05 m and no drive at tick 0: the shaft is free, so the
    // carriage's only support is the bound; the solve puts it on the bound exactly (the active limit row's
    // coordinate is set to the bound, asserted ==), the shaft follows with the belt unstretched, and the record lists
    // the shaft as solved free. The limit row then keeps it there in the step (v = 0 against the bound, ENG-013).
    NativeAdapter adapter;
    Doc doc = belt("0.0", "0.9");
    doc.bodies[1] = body("carriage", -1, "prismatic", "[0, 0, 1]", 2.0, "[]", "[]", DofSpec{"0.0", "-0.05", "null"},
                         "[0.5, 0, 0]");
    doc.static_start = "true";
    load(adapter, doc);
    adapter.step();
    adapter.step();
    const auto record = adapter.static_start_record();
    REQUIRE(record->undriven.size() == 1);
    CHECK(record->undriven[0] == "shaft");
    CHECK(adapter.outputs().joint_positions[1] == -0.05);
    drive(adapter, adapter.outputs().joint_positions[0], 50.0, 0.5);
    adapter.step();
    CHECK(adapter.outputs().joint_positions[1] == -0.05);
}

TEST_CASE("native adapter: two static starts are bit-identical", "[PHY-038][PHY-010][ENG-054]") {
    std::vector<double> first;
    std::vector<double> second;
    for (std::vector<double>* out : {&first, &second}) {
        NativeAdapter adapter;
        Doc doc = belt("0.0", "0.9");
        doc.static_start = "true";
        load(adapter, doc);
        for (int step = 0; step < 50; ++step) {
            adapter.step();
            out->push_back(adapter.outputs().joint_positions[0]);
            out->push_back(adapter.outputs().joint_positions[1]);
            drive(adapter, 0.0, 50.0, 0.5);
        }
    }
    CHECK(first == second);
}

TEST_CASE("native adapter: static_start false steps bit-identically to a document without the key",
          "[PHY-038][ENG-054]") {
    // Oracle 7: without the request nothing changes, bit for bit, over 1000 steps of a sprung slider released at its
    // spring's rest (the oscillation the static start would remove).
    std::vector<double> absent;
    std::vector<double> off;
    for (std::vector<double>* out : {&absent, &off}) {
        NativeAdapter adapter;
        Doc doc;
        doc.bodies.push_back(body("slider", -1, "prismatic", "[0, 0, 1]", 1.0, "[100]", "[0.1]"));
        if (out == &off) {
            doc.static_start = "false";
        }
        load(adapter, doc);
        for (int n = 0; n < 1000; ++n) {
            adapter.step();
            out->push_back(adapter.outputs().joint_positions[0]);
            out->push_back(adapter.outputs().bodies[0].linear_velocity[2]);
        }
        CHECK_FALSE(adapter.static_start_record()->requested);
        CHECK_FALSE(adapter.static_start_record()->applied);
    }
    CHECK(absent == off);
}

TEST_CASE("native adapter: a static start at four substeps holds every substep of the first adapter step",
          "[PHY-038][ENG-054]") {
    // The hold is one adapter step, all its substeps (PHY-038): after the first step the slider is at its start pose
    // exactly with zero speed; the solve runs once, at the second step's first substep, and the second row reads
    // -m g / k to the spec's 1e-9 (a residual within 1e-9 of the scale m g puts a linear spring within 1e-9 relative).
    const double m = 2.0;
    const double k = 100.0;
    NativeAdapter adapter;
    Doc doc;
    doc.bodies.push_back(body("slider", -1, "prismatic", "[0, 0, 1]", m, "[100]"));
    doc.substeps = 4;
    doc.static_start = "true";
    load(adapter, doc);
    adapter.step();
    const auto record = adapter.static_start_record();
    CHECK_FALSE(record->applied);
    CHECK(adapter.outputs().steps == 1);
    CHECK(adapter.outputs().joint_positions[0] == 0.0);
    CHECK(adapter.outputs().bodies[0].linear_velocity[2] == 0.0);
    adapter.step();
    CHECK(record->applied);
    const int solves = record->iterations;
    CHECK_THAT(adapter.outputs().joint_positions[0], WithinRel(-m * g / k, 1e-9));
    adapter.step();
    CHECK(record->iterations == solves);
}

TEST_CASE("native adapter: after the hold and the solve a carried member starts at its static deflection",
          "[PHY-038][ENG-054][ENG-052][PHY-035]") {
    // The carried bar (2 kg carriage at x = 0.35 m on the pinned-pinned steel bar, node damping 0). The hold sets the
    // carried pair's load to the held pose's reaction; the solve reads the static carried load at each iterate, so the
    // static state carries the carriage's weight with no lag. The undamped chain would ring at the full static
    // deflection if the pair's load at the second step differed from the static one by a fraction of the weight;
    // from the static state a residual b within 1e-9 of the scale (the weight) moves it by at most 2 b / k (a
    // constant force's oscillation about its own offset), 2e-9 of the static deflection: the deflection under the
    // carriage at the second row equals the one 300 rows later to 2e-9 (ENG-054 row). A dropped carried load would
    // hold that too (the chain would sit at its own-weight deflection), so the deflection is also held to the
    // continuum value P a^2 b^2 / (3 E I L) + w a (L^3 - 2 L a^2 + a^3) / (24 E I) within the lumped chain's 2 %
    // (ENG-022): the carriage's term is 79 % of it. The carriage, undriven and unsprung on its prismatic joint, has
    // nothing acting along it (the carried pair is one-way: the member's rows see the carriage, the carriage's row of
    // the tangent is zero), so its axis is an unloaded neutral direction of the constrained tangent (static_start.hpp,
    // Neutrality (e)): no step, and the second row has it exactly at its start, 0.35 m (ENG-054). The member's
    // roller, named by the roller constraint, is not neutral in the loop rows' null space (it rides the chain's
    // shortening) and moves with the chain: the deflection 300 rows later equals the second row's to 2e-9 (with the
    // roller held at its start instead, the chain drifted 3.9e-8 m, brief M4-E11e).
    const CarriedBar bar;
    NativeAdapter adapter;
    Doc doc = bar.doc(1);
    doc.static_start = "true";
    load(adapter, doc);
    adapter.step();
    const double held = adapter.carried_record()->members.at(0).deflection;
    adapter.step();
    REQUIRE(adapter.static_start_record()->applied);
    const double second = adapter.carried_record()->members.at(0).deflection;
    const double carriage_x = adapter.outputs().joint_positions[0];
    for (int n = 0; n < 300; ++n) {
        adapter.step();
    }
    const double later = adapter.carried_record()->members.at(0).deflection;
    std::printf("  carried bar: carriage 300 rows later %.17g m, speed %.3e m/s\n", adapter.outputs().joint_positions[0],
                adapter.outputs().bodies[0].linear_velocity[0]);
    const double a = 0.35;
    const double continuum = (bar.carriage * g * a * a * (1.0 - a) * (1.0 - a) / (3.0 * bar.ei)) +
                             (bar.rho_a * g * a * (1.0 - (2.0 * a * a) + (a * a * a)) / (24.0 * bar.ei));
    std::printf("  carried bar: held row %.6e m, second row %.15g m, 300 rows later %.15g m, continuum %.6e m\n", held,
                second, later, continuum);
    std::printf("  carried bar: %d solves, residual %.3e, coordinate %s\n", adapter.static_start_record()->iterations,
                adapter.static_start_record()->residual, adapter.static_start_record()->coordinate.c_str());
    CHECK_THAT(second, WithinRel(continuum, 0.02));
    CHECK(carriage_x == 0.35);
    CHECK_THAT(later, WithinRel(second, 2e-9));
}

TEST_CASE("native adapter: after the hold and the solve a rope at its rest length is taut with the static tensions",
          "[PHY-038][ENG-054][ENG-047][PHY-004]") {
    // A 1 kg load on a 4-segment rope from the world, the rope's length equal to its rest length: the held row is
    // the start pose (zero stretch, the load end reads zero), and ENG-047's end-state rule counts the segments taut in
    // the solve, so the second row has the taut set and the static tensions: the load end carries the load plus half
    // the last segment, (1 + 0.01 * 0.125) g, the top segment the load plus 3.5 segments, each to the spec's 1e-9 (a
    // residual within 1e-9 of the weight leaves a tension within 1e-9 relative).
    NativeAdapter adapter;
    Doc doc;
    doc.elements = R"(["body", "joint.free", "rope"])";
    doc.bodies.push_back(body("load", -1, "free", "[0, 0, 1]", 1.0, "[]", "[]", {}, "[0, 0, -1]"));
    doc.ropes = R"([{"from_body": -1, "from_point": [0, 0, 0], "to_body": 0, "to_point": [0, 0, 0], )"
                R"("segments": 4, "axial_rigidity": 1e5, "damping": 50.0, "mass_per_length": 0.01, )"
                R"("rest_length": 1.0, "breaking_tension": null, "attachment_damping": 0.0, )"
                R"("attachment_friction": 0.0}])";
    doc.static_start = "true";
    load(adapter, doc);
    adapter.step();
    CHECK(adapter.outputs().ropes.at(0).tension == 0.0);
    adapter.step();
    REQUIRE(adapter.static_start_record()->applied);
    CHECK_FALSE(adapter.outputs().ropes[0].slack);
    CHECK_THAT(adapter.outputs().ropes[0].tension, WithinRel((1.0 + 0.01 * 0.125) * g, 1e-9));
    CHECK_THAT(adapter.outputs().ropes[0].max_tension, WithinRel((1.0 + 0.01 * 0.875) * g, 1e-9));
    const std::vector<std::vector<double>> segments = adapter.rope_segment_tensions();
    for (const double tension : segments.at(0)) {
        CHECK(tension > 0.0);
    }
}

TEST_CASE("native adapter: a static start with nothing holding a coordinate ends the run naming it",
          "[PHY-038][PHY-009][ENG-054]") {
    // Oracle 6 through the adapter: a free slider under gravity has no static state; the held first step passes and
    // the second throws AdapterError naming the body (invariant 7).
    NativeAdapter adapter;
    Doc doc = slider(1.0);
    doc.static_start = "true";
    load(adapter, doc);
    adapter.step();
    CHECK(adapter.outputs().joint_positions[0] == 0.0);
    try {
        adapter.step();
        FAIL("the static start of a free slider must fail");
    } catch (const AdapterError& error) {
        const std::string what = error.what();
        CHECK_THAT(what, Catch::Matchers::ContainsSubstring("static start"));
        CHECK_THAT(what, Catch::Matchers::ContainsSubstring("slider"));
    }
}

TEST_CASE("native adapter: static_start must be a boolean", "[PHY-038]") {
    NativeAdapter adapter;
    Doc doc = slider(1.0);
    doc.static_start = "1";
    CHECK_THROWS_AS(load(adapter, doc), AdapterError);
}

TEST_CASE("native adapter: a static start refuses a rope's or its hung body's drag in a wind by name", "[ENG-053][ENG-054]") {
    // ENG-054's limit: the static start does not hold a stiff rope under a side load, so a rope with drag in a wind
    // under a static start is refused at load, naming the rope and the wind (invariant 7), not left to the solve's
    // generic "no stiffness holds it". Still air, no request, or no rope drag: the document loads.
    const auto document = [](bool requested, const std::string& wind, bool rope_drag) {
        Doc doc = hung_load(1.0);
        doc.elements = R"(["body", "joint.free", "joint.fixed", "rope", "drag"])";
        std::string drag;
        if (rope_drag) {
            drag = R"(, "drag_coefficient": 1.2, "diameter": 0.003)";
        }
        doc.ropes = R"([{"from_body": 0, "from_point": [0, 0, 0], "to_body": 1, "to_point": [0, 0, 0], )"
                    R"("segments": 4, "axial_rigidity": 1e5, "damping": 200.0, "mass_per_length": 0.01, )"
                    R"("rest_length": 1.0, "breaking_tension": null, "attachment_damping": 0.0, )"
                    R"("attachment_friction": 0.0)" +
                    drag + "}]";
        if (requested) {
            doc.static_start = "true";
        }
        std::string text = doc.text();
        text.pop_back();
        return text + R"(, "air_density": 1.2, "wind": )" + wind + "}";
    };
    const auto load_text = [](NativeAdapter& adapter, const std::string& text) {
        adapter.load(PreparedModel{text, "", "1.0.0"}, Rate(1000));
    };
    {
        NativeAdapter adapter;
        try {
            load_text(adapter, document(true, "[0.5, 0, 0]", true));
            FAIL("a rope's drag in a wind under a static start loaded");
        } catch (const AdapterError& error) {
            const std::string what = error.what();
            CAPTURE(what);
            CHECK(what.find("rope 0 (from body 'fitting' to body 'load')") != std::string::npos);
            CHECK(what.find("wind (0.5, 0, 0) m/s") != std::string::npos);
            CHECK(what.find("static start") != std::string::npos);
        }
    }
    {
        Doc doc = hung_load(1.0);
        doc.elements = R"(["body", "joint.free", "joint.fixed", "rope", "drag"])";
        doc.bodies[1] = body("load", -1, "free", "[0, 0, 1]", 1.0, "[]", "[]", {}, "[0, 0, -1]");
        doc.bodies[1].insert(doc.bodies[1].size() - 1,
                             R"(, "drag": {"shape": "area", "coefficient": 1.05, "area": 0.01, )"
                             R"("orientation": [1, 0, 0, 0]})");
        doc.static_start = "true";
        std::string text = doc.text();
        text.pop_back();
        NativeAdapter adapter;
        try {
            load_text(adapter, text + R"(, "air_density": 1.2, "wind": [10, 0, 0]})");
            FAIL("a rope-hung body's drag in a wind under a static start loaded");
        } catch (const AdapterError& error) {
            const std::string what = error.what();
            CAPTURE(what);
            CHECK(what.find("rope 0 (from body 'fitting' to body 'load') has a hung body with air drag ('load') in "
                            "the wind (10, 0, 0) m/s") != std::string::npos);
        }
    }
    for (const auto& [requested, wind, rope_drag] :
         {std::tuple{true, std::string("[0, 0, 0]"), true}, std::tuple{false, std::string("[0.5, 0, 0]"), true},
          std::tuple{true, std::string("[0.5, 0, 0]"), false}}) {
        NativeAdapter adapter;
        CAPTURE(requested, wind, rope_drag);
        CHECK_NOTHROW(load_text(adapter, document(requested, wind, rope_drag)));
    }
}

// ===== Integrator tier (PHY-038, TST-051; ENG-055) ===========================

TEST_CASE("native adapter: the document's integrator selects the second-order tier and names it",
          "[PHY-038][ENG-055]") {
    // A free slider along z under gravity from rest, 100 steps of 1 ms. The tier's start rule takes a_0 = -g (no K,
    // no D) and generalized-alpha is exact for a constant acceleration: q_100 = -g t^2 / 2 at t = 0.1 s, to rounding
    // (1e-12 m). Backward Euler with gravity explicit (symplectic Euler) gives -g h^2 n (n + 1) / 2, h g / 2 t =
    // 4.9e-4 m lower: the two tiers are told apart by 4.9e-4 m, so the selection is seen in the state.
    NativeAdapter plain;
    NativeAdapter stated;
    NativeAdapter tier;
    Doc doc = slider(2.0);
    load(plain, doc);
    doc.tier = R"(, "integrator": "backward_euler")";
    load(stated, doc);
    doc.tier = R"(, "integrator": "generalized_alpha", "rho_inf": 0.5)";
    load(tier, doc);
    CHECK(plain.integrator() == "backward_euler");
    CHECK(stated.integrator() == "backward_euler");
    CHECK(tier.integrator() == "generalized_alpha");
    for (int n = 0; n < 100; ++n) {
        plain.step();
        stated.step();
        tier.step();
    }
    const double t = 0.1;
    const double h = 1e-3;
    CHECK(std::abs(tier.outputs().joint_positions[0] + (g * t * t / 2.0)) <= 1e-12);
    CHECK(std::abs(plain.outputs().joint_positions[0] + (g * h * h * 100.0 * 101.0 / 2.0)) <= 1e-12);
    CHECK(plain.outputs().joint_positions[0] == stated.outputs().joint_positions[0]);
    const auto record = tier.tier_record();
    CHECK(record->integrator == "generalized_alpha");
    CHECK(record->rho_inf == 0.5);
    CHECK(record->steps == 100);
    CHECK(record->class_changes == 0);
    CHECK(record->gravity_omega == 0.0);
    CHECK(record->h == h);
    CHECK(plain.tier_record()->integrator == "backward_euler");
    CHECK(plain.tier_record()->rho_inf == 0.0);
}

TEST_CASE("native adapter: a tier the engine does not carry is refused at load by name", "[PHY-038][ENG-055]") {
    const std::vector<std::pair<std::string, std::string>> cases{
        {R"(, "integrator": "generalized_alpha", "rho_inf": 0.4)", "rho_inf"},
        {R"(, "integrator": "backward_euler", "rho_inf": 0.5)", "rho_inf"},
        {R"(, "rho_inf": 0.5)", "rho_inf"},
        {R"(, "integrator": "trapezoidal")", "integrator"},
        {R"(, "integrator": 2)", "integrator"},
        {R"(, "integrator": "generalized_alpha", "rho_inf": "0.5")", "rho_inf"},
    };
    for (const auto& [keys, named] : cases) {
        NativeAdapter adapter;
        Doc doc = slider(1.0);
        doc.tier = keys;
        try {
            load(adapter, doc);
            FAIL("loaded: " + keys);
        } catch (const mechsim::kernel::AdapterError& error) {
            CHECK(std::string(error.what()).find(named) != std::string::npos);
        }
    }
}
