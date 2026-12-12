#include <Eigen/Core>
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdio>
#include <numbers>

#include "beam_helpers.hpp"
#include "carried_helpers.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/lumped_beam.hpp"
#include "mechsim/engine/member_loads.hpp"
#include "mechsim/engine/multibody_provider.hpp"

using mechsim::engine::BeamEnds;
using mechsim::engine::CarriedLoadOutput;
using mechsim::engine::MemberOutput;
using mechsim::engine::MultibodyProvider;
using mechsim::engine::SemiImplicitEuler;
using mechsim::engine::State;
using mechsim::engine::StepConfig;
using mechsim::engine::test::carried_rig;
using mechsim::engine::test::CarriedRig;
using mechsim::engine::test::flexural_rigidity;
using mechsim::engine::test::pinned_chain_compliance;
using mechsim::engine::test::point_height;
using mechsim::engine::test::settling_steps;
using mechsim::engine::test::start_state;

// Load-path coupling (ENG-052, ruling 63), static and quasi-static references. The carriage's load is P = 0.05 N
// along world -y (a constant body force on it, gravity off): the member's own weight would deflect it by
// 5 rho A g L^4 / (384 E I) = 0.6 mm, and geometric nonlinearity enters the static quantities at (delta / L)^2;
// with P the largest deflection is P L^3 / (48 E I) = 6.25e-6 m, delta / L <= 1e-5, so it stays below 1e-10, under
// every tolerance here. Settling: carried_helpers.hpp (40 beta after the load starts).
//
// Closed forms (Euler-Bernoulli, load P at a, b = L - a):
//   pinned-pinned deflection under the load P a^2 b^2 / (3 E I L); support shear P b / L (x = 0), P a / L (x = L);
//   clamped-clamped at midspan P L^3 / (192 E I), end moments P L / 8; cantilever with the load at the tip
//   P L^3 / (3 E I).
// The chain's own values (lumped_beam.hpp; the lever rule puts P on the two load nodes around a, and the member
// point at a is the same interpolation of the node points, so by reciprocity the deflection under the load is the
// unit-load sum over the springs with both moment diagrams from the lever-distributed load):
//   pinned-pinned, N = 8: a = L / 2 -1.5625 % (both load nodes at 3.5 l and 4.5 l, symmetric), a = L / 4 -2.083 %,
//   a = 0.1 L -3.067 %; N = 16: -0.391 %, -0.521 %, +0.911 % (pinned_chain_compliance, the same sum). The 2 % row
//   (docs/spec/eng.md, ENG-022) therefore holds at eight segments only at midspan: L / 4 and 0.1 L are asserted
//   against the row at sixteen segments and against the chain's own value at eight.
//   clamped-clamped, N = 16, a = L / 2 (load nodes 7.5 l and 8.5 l, half each): the far rotation lock sum M(x_j) = 0
//   gives the end moment -P L / 8 exactly and the midspan deflection P L^3 / (192 E I) (1 - 4 / N^2), -1.5625 %.
//   cantilever, N = 8, the load on the tip node (weight 1): P L^3 / (3 E I) (1 - 1 / (4 N^2)), -0.39 %.
// Support shear is statics: with weights w and 1 - w at x_k and x_{k+1}, the far support takes
// P (w x_k + (1 - w) x_{k+1}) / L = P a / L for every N; the tolerance 1e-9 relative (ENG-030's unit tolerance) holds
// once the transient is below it.

namespace {

constexpr double load = 0.05;
constexpr double row = 0.02;
constexpr double chain_tolerance = 1e-6;  // ruling 57: against the chain's own value
constexpr double statics_tolerance = 1e-9;

struct Settled {
    double deflection = 0.0;  // downward, at a, m
    MemberOutput member;
    CarriedLoadOutput carried;
};

Settled settle(BeamEnds ends, int segments, double a) {
    CarriedRig rig = carried_rig(ends, segments, 1.0, 0.0, true);
    rig.model.gravity = Eigen::Vector3d::Zero();
    MultibodyProvider provider(rig.model);
    State state = start_state(provider, rig.carriage, a);
    SemiImplicitEuler integrator(StepConfig{1e-3});
    const int steps = settling_steps(rig);
    for (int n = 0; n < steps; ++n) {
        provider.apply_body_wrench(rig.carriage, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, -load, 0.0));
        static_cast<void>(provider.step(integrator, state));
    }
    const State before = state;
    provider.apply_body_wrench(rig.carriage, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, -load, 0.0));
    static_cast<void>(provider.step(integrator, state));
    Settled out;
    out.deflection = -point_height(provider, before, a);
    out.member = provider.outputs().members.front();
    out.carried = provider.outputs().carried.front();
    return out;
}

double relative(double measured, double target) { return std::abs(measured / target - 1.0); }

}  // namespace

TEST_CASE("reference: a carried load on a pinned-pinned member deflects and loads its supports as the closed forms",
          "[ENG-052][ENG-022][ENG-030]") {
    const double ei = flexural_rigidity(mechsim::engine::test::steel_bar(1.0, BeamEnds::SimplySupported, 8));
    for (const double a : {0.5, 0.25, 0.1}) {
        for (const int segments : {8, 16}) {
            const Settled s = settle(BeamEnds::SimplySupported, segments, a);
            const double b = 1.0 - a;
            const double continuum = load * a * a * b * b / (3.0 * ei);
            const double chain = load * pinned_chain_compliance(segments, a, 1.0) / ei;
            std::printf("carried pinned-pinned N=%d a=%.2f: deflection %.9e, chain %.9e, continuum %.9e (%+.4f %%)\n",
                        segments, a, s.deflection, chain, continuum, 100.0 * (s.deflection / continuum - 1.0));
            std::printf("  shear start %.12e (P b / L %.12e), end %.12e (P a / L %.12e)\n", s.member.start_force.y(),
                        load * b, s.member.end_force.y(), load * a);
            CAPTURE(a, segments);
            CHECK(relative(s.deflection, chain) <= chain_tolerance);
            if (segments == 16 || a == 0.5) {
                CHECK(relative(s.deflection, continuum) <= row);
            }
            CHECK(relative(s.member.start_force.y(), load * b) <= statics_tolerance);
            CHECK(relative(s.member.end_force.y(), load * a) <= statics_tolerance);
            CHECK(relative(-s.carried.deflection, s.deflection) <= chain_tolerance);
            CHECK(s.carried.force == -load);
            CHECK(s.carried.position == a);
        }
    }
}

TEST_CASE("reference: a carried load at midspan of a clamped-clamped member, sixteen segments",
          "[ENG-052][ENG-022][ENG-030]") {
    const Settled s = settle(BeamEnds::Clamped, 16, 0.5);
    const double ei = flexural_rigidity(mechsim::engine::test::steel_bar(1.0, BeamEnds::Clamped, 16));
    const double continuum = load / (192.0 * ei);
    const double chain = continuum * (1.0 - 4.0 / 256.0);
    const double moment = load / 8.0;
    std::printf("carried clamped-clamped N=16: deflection %.9e, chain %.9e, continuum %.9e; end moments %.9e %.9e "
                "(P L / 8 %.9e)\n",
                s.deflection, chain, continuum, s.member.start_moment.z(), s.member.end_moment.z(), moment);
    CHECK(relative(s.deflection, continuum) <= row);
    CHECK(relative(s.deflection, chain) <= chain_tolerance);
    CHECK(relative(std::abs(s.member.start_moment.z()), moment) <= row);
    CHECK(relative(std::abs(s.member.end_moment.z()), moment) <= row);
    CHECK(relative(std::abs(s.member.start_moment.z()), moment) <= chain_tolerance);
    CHECK(relative(std::abs(s.member.end_moment.z()), moment) <= chain_tolerance);
}

TEST_CASE("reference: a carriage at the tip of a cantilever member", "[ENG-052][ENG-022]") {
    const Settled s = settle(BeamEnds::Cantilever, 8, 1.0);
    const double ei = flexural_rigidity(mechsim::engine::test::steel_bar(1.0, BeamEnds::Cantilever, 8));
    const double continuum = load / (3.0 * ei);
    const double chain = continuum * (1.0 - 1.0 / 256.0);
    std::printf("carried cantilever tip N=8: deflection %.9e, chain %.9e, continuum %.9e\n", s.deflection, chain,
                continuum);
    CHECK(relative(s.deflection, continuum) <= row);
    CHECK(relative(s.deflection, chain) <= chain_tolerance);
    CHECK(s.carried.weight == 0.0);
}

TEST_CASE("reference: an axial load through a locked carriage above the axis reaches the supports as a couple",
          "[ENG-052][ENG-013][ENG-030]") {
    // The carriage is locked at a = L / 4 (lower == upper, ENG-013), its origin d = 0.05 m above the member axis, and
    // pushed along +x by F = 1 N. Its load on the member is F x at height d: the axial force stays on the parent,
    // the couple about the foot point M_z = (d y) x (F x) . z = -d F is rerouted. A pinned-pinned member under a
    // couple M at any a has support shears R_L = -M / L at x = L (moments about the root: R_L L + M = 0) and
    // R_0 = -R_L = M / L at x = 0, here -d F / L at the root and +d F / L at the roller: statics, 1e-9 relative. The load reaches the carriage's joint
    // only through the lock rows, so this also shows the rerouted reaction carries the limit impulses.
    const double d = 0.05;
    const double push = 1.0;
    CarriedRig rig = carried_rig(BeamEnds::SimplySupported, 8, 1.0, d, true);
    rig.model.gravity = Eigen::Vector3d::Zero();
    rig.model.bodies.back().joint.lower = Eigen::VectorXd::Constant(1, 0.25);
    rig.model.bodies.back().joint.upper = Eigen::VectorXd::Constant(1, 0.25);
    MultibodyProvider provider(rig.model);
    State state = start_state(provider, rig.carriage, 0.25);
    SemiImplicitEuler integrator(StepConfig{1e-3});
    const int steps = settling_steps(rig) + 1;
    for (int n = 0; n < steps; ++n) {
        provider.apply_body_wrench(rig.carriage, Eigen::Vector3d::Zero(), Eigen::Vector3d(push, 0.0, 0.0));
        static_cast<void>(provider.step(integrator, state));
    }
    const MemberOutput& member = provider.outputs().members.front();
    const CarriedLoadOutput& carried = provider.outputs().carried.front();
    const double shear = d * push;
    std::printf("carried couple: moment %.12e (-d F %.12e), shear start %.12e end %.12e (d F / L %.12e), axial %.3e\n",
                carried.moment, -shear, member.start_force.y(), member.end_force.y(), shear,
                member.start_force.x());
    CHECK(relative(carried.moment, -shear) <= statics_tolerance);
    CHECK(carried.force == 0.0);
    CHECK(relative(member.start_force.y(), -shear) <= statics_tolerance);
    CHECK(relative(member.end_force.y(), shear) <= statics_tolerance);
    CHECK(std::abs(member.start_force.x()) <= statics_tolerance * push);
}

TEST_CASE("reference: a carriage crossing a pinned-pinned member slowly follows the static deflection",
          "[ENG-052][ENG-022]") {
    // Quasi-static response. Each mode of the chain obeys q'' + beta omega^2 q' + omega^2 q = omega^2 q_s(t) (Rayleigh
    // damping, carried_helpers.hpp); backward Euler's steady response to a ramp q_s = r t is q = q_s - beta r exactly
    // (v = r in v' = v + h(-c v' - omega^2 (q' - q_s')) gives omega^2 (q - q_s) = -c r, c = beta omega^2), the same
    // beta in every mode, so the deflection under a load moving at speed v lags the chain's static value by
    //   beta v |d delta / da|  plus the curvature term v^2 |delta''(a)| / omega_1^2,
    // delta''(a) <= 2 P L / (3 E I) (the continuum's largest, at the ends; the chain's is the same piecewise). The
    // load's own value is constant (a body force on the carriage), so the one-step reaction lag adds nothing.
    // The slope is the chain's: finite differences of the unit-load sum on a 1 mm grid, the largest over the span
    // (a kink at each load node: the lever rule is piecewise linear in a, the chain's deflection piecewise quadratic).
    // Assert from a = 0.1 L (0.8 s, over 50 beta after the start, the start transient e^(-50)) to 0.9 L: the chain's
    // value within the dynamic term, the continuum within the 2 % row (N = 16, the chain within 1.45 % on [0.1 L,
    // 0.9 L]) plus the dynamic term. Node force jumps: node k carries w_k F_y; per step w changes by at most
    // v h / l_k (l_k >= l / 2, the end intervals), so no node's force may change by more than |F| v h / (l / 2) plus
    // the change of F (zero here) and round-off.
    const int segments = 16;
    const double speed = 0.1;
    const double h = 1e-3;
    CarriedRig rig = carried_rig(BeamEnds::SimplySupported, segments, 1.0, 0.0, true);
    rig.model.gravity = Eigen::Vector3d::Zero();
    const double ei = flexural_rigidity(rig.spec);
    const double omega = mechsim::engine::test::first_mode_factor(BeamEnds::SimplySupported) *
                         mechsim::engine::test::frequency_scale(rig.spec);
    double slope = 0.0;
    for (int i = 0; i < 1000; ++i) {
        const double x0 = i * 1e-3;
        const double x1 = x0 + 1e-3;
        const double d0 = pinned_chain_compliance(segments, x0, 1.0);
        const double d1 = pinned_chain_compliance(segments, x1, 1.0);
        slope = std::max(slope, std::abs(d1 - d0) / 1e-3);
    }
    slope *= load / ei;
    const double dynamic = (rig.beta * speed * slope) + (speed * speed * 2.0 * load / (3.0 * ei * omega * omega));
    MultibodyProvider provider(rig.model);
    State state = start_state(provider, rig.carriage, 0.02);
    state.v[provider.velocity_offset(rig.carriage)] = speed;
    SemiImplicitEuler integrator(StepConfig{h});
    const double l = 1.0 / segments;
    const double jump_bound = (load * speed * h / (0.5 * l)) * (1.0 + 1e-9);
    std::vector<double> previous;
    double worst_chain = 0.0;
    double worst_continuum = 0.0;
    double worst_jump = 0.0;
    while (state.q[provider.position_offset(rig.carriage)] < 0.9) {
        const State before = state;
        provider.apply_body_wrench(rig.carriage, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, -load, 0.0));
        static_cast<void>(provider.step(integrator, state));
        const CarriedLoadOutput& c = provider.outputs().carried.front();
        std::vector<double> nodes(static_cast<std::size_t>(segments) + 2, 0.0);
        nodes[static_cast<std::size_t>(c.node)] = c.weight * c.force;
        nodes[static_cast<std::size_t>(c.node) + 1] = (1.0 - c.weight) * c.force;
        if (!previous.empty()) {
            for (std::size_t k = 0; k < nodes.size(); ++k) {
                worst_jump = std::max(worst_jump, std::abs(nodes[k] - previous[k]));
            }
        }
        previous = nodes;
        const double a = before.q[provider.position_offset(rig.carriage)];
        if (a < 0.1) {
            continue;
        }
        const double deflection = -point_height(provider, before, a);
        const double chain = load * pinned_chain_compliance(segments, a, 1.0) / ei;
        const double b = 1.0 - a;
        const double continuum = load * a * a * b * b / (3.0 * ei);
        worst_chain = std::max(worst_chain, std::abs(deflection - chain));
        worst_continuum = std::max(worst_continuum, std::abs(deflection - continuum) - (row * continuum));
    }
    std::printf("carried moving N=16 v=%.2f: worst |delta - chain| %.3e (dynamic term %.3e), worst excess over the "
                "row %.3e, worst node jump %.3e (bound %.3e)\n",
                speed, worst_chain, dynamic, worst_continuum, worst_jump, jump_bound);
    CHECK(worst_chain <= dynamic);
    CHECK(worst_continuum <= dynamic);
    CHECK(worst_jump <= jump_bound);
}

namespace {

namespace rail = mechsim::engine::test::couple_rig;

// The continuum's mid-span deflection along -y of a pinned-pinned span (Euler-Bernoulli, x = L / 2): a force F along
// -y at s (the classic point-load form), a couple C_z at s and the own weight w per length. With G(xi) = xi / 2
// left of mid-span and (L - xi) / 2 right of it (the deflection at L / 2 per unit kink at xi) and the sagging
// moment of the couple M_C = C_z xi / L - C_z H(xi - s) (reaction C_z / L at the root, the jump -C_z at s),
// u_C = (1 / E I) int M_C G = (C_z / E I) (L^2 / 16 - int_s^L G), int_s^L G = (L - s)^2 / 4 for s >= L / 2 and
// L^2 / 8 - s^2 / 4 below: zero at s = L / 2, -C_z L^2 / (16 E I) at s = 0. The weight 5 w L^4 / (384 E I).
double continuum_midspan(double force, double couple, double s, double w) {
    const double length = rail::length;
    const double x = 0.5 * length;
    double from_force = 0.0;
    if (x <= s) {
        const double b = length - s;
        from_force = force * b * x * ((length * length) - (b * b) - (x * x)) / (6.0 * length);
    } else {
        from_force = force * s * (length - x) * ((length * length) - (s * s) - ((length - x) * (length - x))) /
                     (6.0 * length);
    }
    double tail = (0.125 * length * length) - (0.25 * s * s);
    if (s >= x) {
        tail = 0.25 * (length - s) * (length - s);
    }
    const double from_couple = couple * ((length * length / 16.0) - tail);
    const double from_weight = 5.0 * w * length * length * length * length / 384.0;
    return (from_force + from_couple + from_weight) / rail::flexural;
}

// The chain's lumping error at mid-span (member_loads.hpp, The couple's share, (c) and (d); N even): t the hinge whose
// tributary [t l, (t + 1) l] holds s, delta = s - x_t, G' = +-1 / 2 on that tributary, s_b = min(s, L - s):
//   e_C = (C_z / (2 E I)) G' (l^2 / 4 - delta^2),
//   e_F = (F / E I) (-s_b l^2 / 24 + (s_b / 4) (l / 2 - abs(delta))^2) + R,   abs(R) <= F l^3 / (72 sqrt 3 E I),
//   e_W = -w L^2 l^2 / (192 E I).
// The force's form is the midpoint rule of int M_F G over the tributaries, exact per tributary up to its kink at s
// (the remainder R is cubic in l with that bound), the couple's the one tributary's jump term, the weight's the
// midpoint rule of a cubic (G linear, M quadratic, the kink of G at L / 2 on a tributary edge).
struct LumpingError {
    double leading = 0.0;    // e_C + e_F without R + e_W, m
    double remainder = 0.0;  // the bound on abs(R), m
    double bound = 0.0;      // a bound on the whole error, all delta: (l^2 / E I)(|C| / 16 + F s_b / 24 + w L^2 / 192) + R
};

LumpingError lumping_error(int segments, double force, double couple, double s, double w) {
    const double length = rail::length;
    const double l = length / segments;
    double t = std::floor(s / l);
    t = std::min(std::max(t, 0.0), static_cast<double>(segments - 1));
    const double hinge = (t + 0.5) * l;
    const double delta = s - hinge;
    double slope = 0.5;
    if (hinge > 0.5 * length) {
        slope = -0.5;
    }
    const double s_b = std::min(s, length - s);
    const double edge = (0.5 * l) - std::abs(delta);
    LumpingError out;
    const double from_couple = couple * slope * ((0.25 * l * l) - (delta * delta)) / 2.0;
    const double from_force = force * ((-s_b * l * l / 24.0) + (0.25 * s_b * edge * edge));
    const double from_weight = -w * length * length * l * l / 192.0;
    out.leading = (from_couple + from_force + from_weight) / rail::flexural;
    out.remainder = force * l * l * l / (72.0 * std::numbers::sqrt3 * rail::flexural);
    out.bound = (l * l / rail::flexural) *
                    ((std::abs(couple) / 16.0) + (force * s_b / 24.0) + (w * length * length / 192.0)) +
                out.remainder;
    return out;
}

}  // namespace

TEST_CASE("reference: a carried couple converges to the continuum at second order, at the stated lumping error",
          "[ENG-052][ENG-022]") {
    // Oracle 3 (brief M4-E16). G15's rail span and section (carried_helpers.hpp, couple_rig: L = 0.5 m, E I =
    // 3116.18 N m^2, w = 7.529 N/m), gravity on, the force F = 60.215891 N along -y and the couple C_z = -1.6560697 N m
    // at s. The settled mid-span deflection against the continuum (continuum_midspan) plus the chain's lumping error
    // (lumping_error, the row's statement): within the remainder bound plus 1e-6 of the deflection (ruling 57's tolerance
    // against the chain's own value: geometric nonlinearity (u / L)^2 = 1e-8, the transient below 1e-24). The error
    // falls as l^2: below the all-delta bound at every N (it is O(N^-2) with an O(N^-3) remainder) and printed times N^2.
    // s = L / 3: delta = +-l / 6 alternately for N = 8 .. 64, so the couple's term is the same -C_z l^2 / (18 E I) times
    // 1 / 2 each N, nonzero (a station would make it vanish). G15's configuration, s = 0.250024 m at N = 8, against the
    // continuum's 5.2287e-5 m within the 2 percent row (the chain's -1.53 percent: the force at a station -1 / N^2, the
    // weight -0.4 / N^2, the couple's term a hundredth of that).
    const double lever = rail::couple / rail::force;
    const double couple = -rail::couple;
    double previous = 0.0;
    for (const int segments : {8, 16, 32, 64}) {
        const double s = rail::length / 3.0;
        const mechsim::engine::test::CoupleSettled settled = mechsim::engine::test::settle_couple(segments, s, lever);
        const double continuum = continuum_midspan(rail::force, couple, s, rail::weight_per_length);
        const LumpingError stated = lumping_error(segments, rail::force, couple, s, rail::weight_per_length);
        const double error = settled.midspan - continuum;
        double order = 0.0;
        if (previous != 0.0) {
            order = std::log2(previous / error);
        }
        std::printf("carried couple convergence N=%d s=L/3: deflection %.10e, continuum %.10e, error %+.6e (stated "
                    "%+.6e, remainder bound %.3e), error N^2 %+.6e, observed order %.3f\n",
                    segments, settled.midspan, continuum, error, stated.leading, stated.remainder,
                    error * segments * segments, order);
        CAPTURE(segments);
        CHECK(std::abs(settled.moment - couple) <= 1e-12 * rail::couple);
        CHECK(std::abs(settled.force + rail::force) <= 1e-14 * rail::force);
        CHECK(std::abs(error - stated.leading) <= stated.remainder + (chain_tolerance * continuum));
        CHECK(std::abs(error) <= stated.bound + (chain_tolerance * continuum));
        previous = error;
    }
    const double s = 0.250024;
    const mechsim::engine::test::CoupleSettled g15 = mechsim::engine::test::settle_couple(8, s, lever);
    const double continuum = continuum_midspan(rail::force, couple, s, rail::weight_per_length);
    const LumpingError stated = lumping_error(8, rail::force, couple, s, rail::weight_per_length);
    std::printf("carried couple G15 configuration N=8 s=%.6f: deflection %.10e, continuum %.10e (%+.4f %%), stated "
                "error %+.6e, measured %+.6e\n",
                s, g15.midspan, continuum, 100.0 * (g15.midspan / continuum - 1.0), stated.leading,
                g15.midspan - continuum);
    CHECK(relative(g15.midspan, continuum) <= row);
    CHECK(std::abs((g15.midspan - continuum) - stated.leading) <= stated.remainder + (chain_tolerance * continuum));
}

TEST_CASE("reference: a carried couple's settled deflection is continuous in the foot point", "[ENG-052]") {
    // Oracle 2 (brief M4-E16). The rail rig at N = 8 with F and C_z, the foot at 201 points over [0.2 L, 0.8 L] (step
    // ds = 0.003 L) and 1e-6 m either side of every hinge and station inside. The chain's mid-span deflection is
    // sum_j (l / E I) M_j(s) G(x_j): the force's part is F times the lever interpolation in s of the chain's node
    // deflections under a unit load at mid-span (reciprocity), whose slope between two nodes is the rotation of the
    // rigid segment joining them, at most the end segments' sum_j (l / E I) M_j (L - x_j) / L = L^2 / (16 E I) (the
    // kinks share one sign; M_j = x_j / 2); the couple's part changes with s only through the tributary t holding s,
    // d/ds = -J G(x_t) / E I, abs at most abs(C_z) L / (4 E I); the weight's not at all. So between any two foot points
    // abs(du) <= ds (F L^2 / 16 + abs(C_z) L / 4) / E I, a smooth function's step, and across a hinge or station
    // (2e-6 m apart) the same with ds = 2e-6 m: 7.4e-10 m, where a couple moved whole from one segment to the next
    // would jump by C_z l G(x_t) / E I, about 3.6e-6 m. Plus twice the transient and round-off (1e-16 and 1e-15 of the
    // deflection: settled at h = 10 ms, a few times beta, to (1 + n) rho^n <= 1e-16, carried_helpers.hpp; round-off as
    // in the mirror test), asserted as 2e-15 of the largest deflection.
    const double lever = rail::couple / rail::force;
    const double length = rail::length;
    const double slope = ((rail::force * length * length / 16.0) + (rail::couple * length / 4.0)) / rail::flexural;
    const double spacing = 0.6 * length / 200.0;
    const double coarse = 1e-2;
    double worst = 0.0;
    double previous = 0.0;
    double largest = 0.0;
    for (int i = 0; i <= 200; ++i) {
        const double s = (0.2 * length) + (spacing * i);
        const double here = mechsim::engine::test::settle_couple(8, s, lever, coarse, 1e-16).midspan;
        largest = std::max(largest, std::abs(here));
        if (i > 0) {
            worst = std::max(worst, std::abs(here - previous));
        }
        previous = here;
    }
    const double l = length / 8.0;
    double worst_across = 0.0;
    for (int k = 3; k <= 13; ++k) {
        const double x = 0.5 * k * l;
        if (x < 0.2 * length || x > 0.8 * length) {
            continue;
        }
        const double below = mechsim::engine::test::settle_couple(8, x - 1e-6, lever, coarse, 1e-16).midspan;
        const double above = mechsim::engine::test::settle_couple(8, x + 1e-6, lever, coarse, 1e-16).midspan;
        worst_across = std::max(worst_across, std::abs(above - below));
    }
    std::printf("carried couple continuity: worst neighbour step %.6e m (bound %.6e), worst across a hinge or station "
                "%.6e m (bound %.6e)\n",
                worst, spacing * slope, worst_across, 2e-6 * slope);
    CHECK(worst <= (spacing * slope) + (2e-15 * largest));
    CHECK(worst_across <= (2e-6 * slope) + (2e-15 * largest));
}
