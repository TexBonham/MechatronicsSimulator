#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/LU>
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <numbers>
#include <string>
#include <vector>

#include "beam_helpers.hpp"
#include "carried_helpers.hpp"
#include "mechsim/engine/engine_error.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/lumped_beam.hpp"
#include "mechsim/engine/member_loads.hpp"
#include "mechsim/engine/multibody_provider.hpp"

using mechsim::engine::BeamEnds;
using mechsim::engine::CarriedLoadOutput;
using mechsim::engine::InvalidModelError;
using mechsim::engine::lag_growth_factor;
using mechsim::engine::lag_spectral_radius;
using mechsim::engine::lag_stability_boundary;
using mechsim::engine::MultibodyConfig;
using mechsim::engine::MultibodyProvider;
using mechsim::engine::SemiImplicitEuler;
using mechsim::engine::State;
using mechsim::engine::StepConfig;
using mechsim::engine::test::carried_rig;
using mechsim::engine::test::CarriedRig;
using mechsim::engine::test::ParentKind;
using mechsim::engine::test::point_height;
using mechsim::engine::test::run_steps;
using mechsim::engine::test::start_state;

// The lagged pair's stability (ENG-052, brief M3-E7b; derivation in member_loads.hpp, Stability): per bending mode
// (z - r)(z - 1)^2 + 2 zeta x z^2 (z - 1) + x^2 z^3 = 0, growth exactly when r > (1 + x^2) / 2 undamped.
// With the carried mass on the member (brief M3-E7d) the same cubic holds on the modes of K and H + B, and
// |r| <= 1/2 below every boundary: the refusal is out of reach of a single mode. The E7b cases that reach and cross
// the boundary therefore run the one-way pair without the carried mass (MultibodyConfig::carried_added_mass, a test
// seam): they test the lag's recursion and the refusal, which the engine keeps as a guard.

namespace {

constexpr double step = 1e-3;

// The free-parent rig: a 5 kg parent on a world prismatic joint along y (free across the member, in its bending
// plane), a pinned-pinned steel bar of 8 segments without node damping, the carriage at midspan, gravity off.
CarriedRig free_rig(double carriage_mass) {
    CarriedRig rig = carried_rig(BeamEnds::SimplySupported, 8, carriage_mass, 0.0, true, ParentKind::Sliding, 0.0);
    rig.model.gravity = Eigen::Vector3d::Zero();
    return rig;
}

MultibodyConfig one_way() {
    MultibodyConfig config;
    config.carried_added_mass = false;
    return config;
}

MultibodyConfig unchecked() {
    MultibodyConfig config = one_way();
    config.refuse_unstable_carried = false;
    return config;
}

CarriedLoadOutput lag_at(double carriage_mass, const MultibodyConfig& config = unchecked()) {
    const CarriedRig rig = free_rig(carriage_mass);
    MultibodyProvider provider(rig.model, config);
    State state = start_state(provider, rig.carriage, 0.5);
    run_steps(provider, state, 1, step);
    return provider.outputs().carried.front();
}

// The carriage mass whose undamped per-step factor (the spectral radius of the linear step, member_loads.hpp) is
// `factor`; it grows with the carried mass, so bisection.
double mass_at_factor(double factor) {
    double low = 0.01;
    double high = 100.0;
    for (int i = 0; i < 60; ++i) {
        const double mid = std::sqrt(low * high);
        if (lag_at(mid).lag_factor < factor) {
            low = mid;
        } else {
            high = mid;
        }
    }
    return std::sqrt(low * high);
}

// Steps per period of the critical mode: to leading order the root's phase per step is x / sqrt(1 - r).
int period_steps(const CarriedLoadOutput& lag) {
    return static_cast<int>(std::ceil(2.0 * std::numbers::pi * std::sqrt(1.0 - lag.lag_ratio) / lag.lag_omega_h));
}

// Deflection at midspan relative to the parent after a one-step 1 N pulse on the parent; the largest |u| of
// each window of `window` steps.
std::vector<double> envelope(double carriage_mass, const MultibodyConfig& config, int windows, int window) {
    const CarriedRig rig = free_rig(carriage_mass);
    MultibodyProvider provider(rig.model, config);
    State state = start_state(provider, rig.carriage, 0.5);
    SemiImplicitEuler integrator(StepConfig{step});
    provider.apply_body_wrench(rig.parent, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 1.0, 0.0));
    static_cast<void>(provider.step(integrator, state));
    std::vector<double> out;
    for (int w = 0; w < windows; ++w) {
        double largest = 0.0;
        for (int n = 0; n < window; ++n) {
            static_cast<void>(provider.step(integrator, state));
            const double parent = state.q[provider.position_offset(rig.parent)];
            largest = std::max(largest, std::abs(point_height(provider, state, 0.5) - parent));
        }
        out.push_back(largest);
    }
    return out;
}

}  // namespace

TEST_CASE("carried: the lag's growth factor against its closed forms", "[ENG-052]") {
    // r = 0, undamped: the cubic is z ((z - 1)^2 + x^2 z^2), backward Euler's |z| = 1 / sqrt(1 + x^2).
    for (const double x : {1e-3, 0.1, 1.0, 3.0}) {
        CAPTURE(x);
        CHECK(std::abs(lag_growth_factor(0.0, x, 0.0) - (1.0 / std::sqrt(1.0 + (x * x)))) <= 1e-12);
        // On the boundary a root is on the unit circle (cos theta = 1 / (1 + x^2)); 1e-9 for the eigen solve.
        const double boundary = lag_stability_boundary(x);
        CHECK(boundary == 0.5 * (1.0 + (x * x)));
        CHECK(std::abs(lag_growth_factor(boundary, x, 0.0) - 1.0) <= 1e-9);
        CHECK(lag_growth_factor(boundary - 1e-3, x, 0.0) < 1.0);
        CHECK(lag_growth_factor(boundary + 1e-3, x, 0.0) > 1.0);
        // Damping only adds decay: z^3 and z^2 terms grow with zeta.
        CHECK(lag_growth_factor(0.3, x, 0.5) < lag_growth_factor(0.3, x, 0.0));
    }
    // Leading order |z| - 1 = x^2 (2 r - 1) / (2 (1 - r)^2); the next term is O(x / sqrt(1 - r)) relative: at x = 1e-3,
    // r = 0.9 that is 3e-3, asserted within 1 %.
    const double x = 1e-3;
    const double r = 0.9;
    const double leading = x * x * (2.0 * r - 1.0) / (2.0 * (1.0 - r) * (1.0 - r));
    CHECK(std::abs((lag_growth_factor(r, x, 0.0) - 1.0) / leading - 1.0) <= 0.01);
    // One mode through the full linear step is the same cubic (the step's state (u, v, a_{n-1}) has three roots).
    for (const double zeta : {0.0, 0.2}) {
        const Eigen::MatrixXd lag = Eigen::MatrixXd::Constant(1, 1, 0.6);
        const Eigen::VectorXd omega_squared = Eigen::VectorXd::Constant(1, 150.0 * 150.0);
        const Eigen::MatrixXd damping = Eigen::MatrixXd::Constant(1, 1, 2.0 * zeta * 150.0);
        CHECK(std::abs(lag_spectral_radius(lag, omega_squared, damping, step) -
                       lag_growth_factor(0.6, 150.0 * step, zeta)) <= 1e-9);
    }
    // r = 0, x = 0: a double root at 1 (a rigid mode), the largest |z| exactly 1 up to the eigen solve.
    CHECK(std::abs(lag_growth_factor(0.0, 0.0, 0.0) - 1.0) <= 1e-7);
}

TEST_CASE("carried: a parent fixed across the member is feed-forward and publishes no lag", "[ENG-052]") {
    // A fixed parent (and the world) has no velocity across the member: J_P = 0, the inverse inertia is zero.
    for (const ParentKind kind : {ParentKind::World, ParentKind::Fixed}) {
        const CarriedRig rig = carried_rig(BeamEnds::SimplySupported, 8, 50.0, 0.0, true, kind, 0.0);
        MultibodyProvider provider(rig.model);
        State state = start_state(provider, rig.carriage, 0.5);
        run_steps(provider, state, 1, step);
        const CarriedLoadOutput& c = provider.outputs().carried.front();
        CHECK(c.inverse_inertia == 0.0);
        CHECK(c.lag_ratio == 0.0);
        CHECK(c.lag_factor == 0.0);
    }
}

TEST_CASE("carried: a free parent above the boundary is refused naming member, joint and r", "[ENG-052]") {
    const double mass = mass_at_factor(1.01);
    const CarriedRig rig = free_rig(mass);
    MultibodyProvider provider(rig.model, one_way());
    State state = start_state(provider, rig.carriage, 0.5);
    SemiImplicitEuler integrator(StepConfig{step});
    try {
        static_cast<void>(provider.step(integrator, state));
        FAIL("accepted");
    } catch (const InvalidModelError& error) {
        CAPTURE(error.cause());
        CHECK(error.cause().find("member 0") != std::string::npos);
        CHECK(error.cause().find("carried joint of body " + std::to_string(rig.carriage)) != std::string::npos);
        CHECK(error.cause().find("r = ") != std::string::npos);
        CHECK(error.cause().find("grows") != std::string::npos);
    }
    CHECK(state.t == 0.0);
}

TEST_CASE("carried: a free parent just below the boundary stays within its derived envelope", "[ENG-052]") {
    // Just below: the undamped factor 1 - 1e-4, so a thousand periods decay by about e^-3 and stay well above the
    // loop solve's residual.
    const double mass = mass_at_factor(1.0 - 1e-4);
    const CarriedLoadOutput lag = lag_at(mass);
    const double boundary = lag_stability_boundary(lag.lag_omega_h);
    const int period = period_steps(lag);
    const int windows = 1000;
    std::printf("carried below: m_c %.6g kg, inverse inertia %.6g, r %.6g, boundary %.6g, x %.6g, factor %.12g, "
                "period %d steps\n",
                mass, lag.inverse_inertia, lag.lag_ratio, boundary, lag.lag_omega_h, lag.lag_factor, period);
    REQUIRE(lag.lag_factor < 1.0);
    const std::vector<double> amplitude = envelope(mass, one_way(), windows, period);
    // Envelope, not a per-step inequality: window w starts (w - 1) periods after the end of window 0, so the
    // slowest eigenvector's amplitude there is at most A_0 factor^((w - 1) period), A_0 at most window 0's largest
    // sample divided by cos(theta / 2) (a sampled sinusoid with phase step theta = x / sqrt(1 - r) peaks within
    // theta / 2 of a sample). The faster eigenvectors start in window 0 and decay faster: they only raise window 0.
    const double theta = lag.lag_omega_h / std::sqrt(1.0 - lag.lag_ratio);
    const double start = amplitude.front() / std::cos(0.5 * theta);
    for (int w = 1; w < windows; ++w) {
        const double bound = start * std::pow(lag.lag_factor, static_cast<double>((w - 1) * period));
        const double measured = amplitude[static_cast<std::size_t>(w)];
        if (w % 100 == 0 || measured > bound) {
            std::printf("  window %d: %.6e, bound %.6e\n", w, measured, bound);
        }
        CHECK(measured <= bound);
    }
}

TEST_CASE("carried: above the boundary, unchecked, the member grows at the derived rate", "[ENG-052]") {
    // Undamped factor 1.01: 20 periods grow the 1 N pulse's response by about e^6, still a small deflection.
    const double mass = mass_at_factor(1.01);
    const CarriedLoadOutput lag = lag_at(mass);
    const int period = period_steps(lag);
    const int windows = 20;
    const std::vector<double> amplitude = envelope(mass, unchecked(), windows, period);
    const double predicted = std::log(lag.lag_factor);
    const int first = windows / 2;
    const double measured = std::log(amplitude[windows - 1] / amplitude[first]) /
                            static_cast<double>((windows - 1 - first) * period);
    std::printf("carried above: m_c %.6g kg, r %.6g, boundary %.6g, x %.6g, factor %.12g; growth per step "
                "predicted %.6e, measured %.6e; amplitude %.3e -> %.3e\n",
                mass, lag.lag_ratio, lag_stability_boundary(lag.lag_omega_h), lag.lag_omega_h, lag.lag_factor,
                predicted, measured, amplitude[first], amplitude[windows - 1]);
    CHECK(std::abs(measured / predicted - 1.0) <= 0.05);
}

TEST_CASE("carried: with the carried mass a free parent's lag stays below one half for any mass and decays",
          "[ENG-052]") {
    // member_loads.hpp, Stability, with the carried mass: |r| <= a b <= (a^2 + b^2) / 2 <= 1/2 on every mode of K and
    // H + B, so every published r is at most 1/2 (the bound, not a fit), below its boundary (1 + x^2) / 2, and the
    // coupled undamped step (lag_factor, no node damping here) stays below 1. Masses from 1/500 to 200 times the
    // parent's, through E7b's refusal at about one parent mass. A 20 kg carriage (four parent masses, E7b's growth
    // well past the boundary) then runs a hundred periods of the E7b envelope check (window w bounded by window 0
    // times factor^((w - 1) period), period from the root's phase).
    for (const double mass : {0.01, 1.0, 5.0, 20.0, 100.0, 1000.0}) {
        const CarriedLoadOutput lag = lag_at(mass, MultibodyConfig{});
        std::printf("carried mass %.6g kg: r %.6g, x %.6g, boundary %.6g, undamped factor %.12g\n", mass,
                    lag.lag_ratio, lag.lag_omega_h, lag_stability_boundary(lag.lag_omega_h), lag.lag_factor);
        CAPTURE(mass, lag.lag_ratio, lag.lag_factor);
        CHECK(lag.inverse_inertia > 0.0);
        CHECK(std::abs(lag.lag_ratio) <= 0.5);
        CHECK(lag.lag_ratio < lag_stability_boundary(lag.lag_omega_h));
        CHECK(lag.lag_factor < 1.0);
    }
    const double mass = 20.0;
    const CarriedLoadOutput lag = lag_at(mass, MultibodyConfig{});
    const int period = period_steps(lag);
    const int windows = 100;
    const std::vector<double> amplitude = envelope(mass, MultibodyConfig{}, windows, period);
    const double theta = lag.lag_omega_h / std::sqrt(1.0 - lag.lag_ratio);
    const double start = amplitude.front() / std::cos(0.5 * theta);
    for (int w = 1; w < windows; ++w) {
        const double bound = start * std::pow(lag.lag_factor, static_cast<double>((w - 1) * period));
        CHECK(amplitude[static_cast<std::size_t>(w)] <= bound);
    }
}

// ===== Travel and the moment channel (brief M4-C4) ======================================================

// member_loads.hpp, Travel and Moment channel. The decision is the undamped spectral radius of the linear step on the
// elastic modes with the pair's lag through both rerouted components, at the load configuration and at each sampled
// foot point (the interval's ends and every load node inside it) of a coupled prismatic joint along the member.

using mechsim::engine::Body;
using mechsim::engine::CarriedTravel;
using mechsim::engine::JointType;
using mechsim::engine::MultibodyModel;
using mechsim::engine::test::point_height;

namespace {

// The quadratic invariant of a single complex pair: for u_n = A rho^n cos(n theta + c),
// u_n^2 - u_{n-1} u_{n+1} = A^2 rho^(2n) sin^2(theta) exactly, so its ratio over N steps is rho^(2N) whatever the
// phase. Faster-decaying eigenvectors are gone after the warm-up (their share falls by (|z| / rho)^n).
double pair_invariant(double before, double now, double after) { return (now * now) - (before * after); }

double measured_factor(const std::vector<double>& u, std::size_t first, std::size_t last) {
    const double start = pair_invariant(u[first - 1], u[first], u[first + 1]);
    const double end = pair_invariant(u[last - 1], u[last], u[last + 1]);
    return std::pow(end / start, 0.5 / static_cast<double>(last - first));
}

constexpr double node_spacing = 0.125;

CarriedRig light_parent_rig(double parent, double carriage) {
    CarriedRig rig = free_rig(carriage);
    rig.model.bodies[static_cast<std::size_t>(rig.parent)].mass = parent;
    return rig;
}

// The published r / boundary of the mode closest to its boundary at a carriage locked at s (no travel).
double ratio_at(double parent, double carriage, double s) {
    CarriedRig rig = light_parent_rig(parent, carriage);
    auto& joint = rig.model.bodies[static_cast<std::size_t>(rig.carriage)].joint;
    joint.lower = Eigen::VectorXd::Constant(1, s);
    joint.upper = Eigen::VectorXd::Constant(1, s);
    MultibodyProvider provider(rig.model, unchecked());
    State state = start_state(provider, rig.carriage, s);
    run_steps(provider, state, 1, step);
    const CarriedLoadOutput& c = provider.outputs().carried.front();
    return c.lag_ratio / lag_stability_boundary(c.lag_omega_h);
}

// m_c with r / boundary = target at mid-span for a parent of mass m_p (r grows with m_c).
double carriage_for(double parent, double target) {
    double low = 1e-3;
    double high = 100.0;
    for (int i = 0; i < 40; ++i) {
        const double mid = std::sqrt(low * high);
        if (ratio_at(parent, mid, 0.5) < target) {
            low = mid;
        } else {
            high = mid;
        }
    }
    return std::sqrt(low * high);
}

struct TravelRig {
    double parent = 0.0;
    double carriage = 0.0;
    double start = 0.0;
};

// Oracle 1's parameters. Here r(s) = -m_c (J_P phi) delta_phi(s): the carriage rides the parent, so J_c = J_P, and
// (J_P - J_n) phi is minus the mode's deflection relative to the parent at the foot, the lever rule's interpolation
// of the node values. So r(s) / r(mid) is the first mode's shape ratio, whatever the masses: near a pin it is small
// (sin(pi / 16) = 0.2 at the first node), and r cannot be 10 percent below the boundary there while 10 percent above
// at mid-span. The start is therefore where the shape ratio is 0.9 / 1.1 (near 0.3 L): m_c (the 5 kg parent) puts
// r / boundary at 1.1 at mid-span, then bisection on s in [0, 0.5] (r grows toward mid-span) puts it at 0.9.
TravelRig travel_rig() {
    TravelRig out;
    out.parent = mechsim::engine::test::parent_mass;
    out.carriage = carriage_for(out.parent, 1.1);
    double low = 0.0;
    double high = 0.5;
    for (int i = 0; i < 40; ++i) {
        const double mid = 0.5 * (low + high);
        if (ratio_at(out.parent, out.carriage, mid) < 0.9) {
            low = mid;
        } else {
            high = mid;
        }
    }
    out.start = 0.5 * (low + high);
    return out;
}

// The refusal's fields (oracle 7): member, carried body, s and the radius, read back as numbers.
struct Refusal {
    long member = -1;
    long body = -1;
    double position = -1.0;
    double radius = -1.0;
};

Refusal parse_refusal(const std::string& cause) {
    Refusal out;
    const auto number_after = [&cause](const std::string& key) {
        const std::size_t at = cause.find(key);
        REQUIRE(at != std::string::npos);
        return cause.substr(at + key.size());
    };
    out.member = std::stol(number_after("member "));
    out.body = std::stol(number_after("carried joint of body "));
    out.position = std::stod(number_after(" at s = "));
    out.radius = std::stod(number_after("undamped spectral radius "));
    return out;
}

}  // namespace

TEST_CASE("carried travel: one-way, a free parent stable at the start is refused at mid-span and grows there by the "
          "cubic's root",
          "[ENG-052]") {
    // Oracle 1. One-way (carried_added_mass false), the parent sliding across the member: the modes do not depend on
    // the carriage's position (its inertia sits in the parent's translation row), and per mode r(s) = m_c (J_P phi)
    // ((J_P - J_n(s)) phi) is affine in s between load nodes, largest on the first mode where its deflection is,
    // the span's middle segment [0.4375, 0.5625] (the symmetric first mode has equal node values there). Parameters
    // (travel_rig) put r / boundary at 0.9 at the start and 1.1 at mid-span.
    const TravelRig parameters = travel_rig();
    const double start = ratio_at(parameters.parent, parameters.carriage, parameters.start);
    const double middle = ratio_at(parameters.parent, parameters.carriage, 0.5);
    std::printf("carried travel: m_p %.6g kg, m_c %.6g kg; r / boundary %.6f at s = %.4f, %.6f at mid-span\n",
                parameters.parent, parameters.carriage, start, parameters.start, middle);
    CHECK(std::abs(start - 0.9) <= 1e-3);
    CHECK(std::abs(middle - 1.1) <= 1e-3);

    const CarriedRig rig = light_parent_rig(parameters.parent, parameters.carriage);
    {
        MultibodyProvider provider(rig.model, unchecked());
        State state = start_state(provider, rig.carriage, parameters.start);
        run_steps(provider, state, 1, step);
        const CarriedLoadOutput& c = provider.outputs().carried.front();
        std::printf("  published: start r %.6f x %.6f factor %.9f; worst s %.4f r %.6f radius %.9f over %ld samples\n",
                    c.lag_ratio, c.lag_omega_h, c.lag_factor, c.travel.position, c.travel.lag_ratio, c.travel.radius,
                    static_cast<long>(c.travel.samples));
        CHECK(c.lag_factor < 1.0);
        CHECK(c.travel.samples == 11);
        CHECK(std::abs(c.travel.position - 0.5) <= node_spacing);
        CHECK(c.travel.radius > 1.0);
    }
    {
        // The engine refuses at load, naming the foot point of the worst case (oracle 7: the fields, not the wording).
        MultibodyProvider provider(rig.model, one_way());
        State state = start_state(provider, rig.carriage, parameters.start);
        SemiImplicitEuler integrator(StepConfig{step});
        try {
            static_cast<void>(provider.step(integrator, state));
            FAIL("accepted");
        } catch (const InvalidModelError& error) {
            CAPTURE(error.cause());
            const Refusal refusal = parse_refusal(error.cause());
            CHECK(refusal.member == 0);
            CHECK(refusal.body == static_cast<long>(rig.carriage));
            CHECK(std::abs(refusal.position - 0.5) <= node_spacing);
            CHECK(refusal.radius > 1.0);
        }
    }
    // Unchecked, the carriage placed at mid-span after the load step and held there; a 1 N pulse on the parent. The
    // measured per-step growth over 200 steps (after 200 of warm-up) against the cubic's largest root at the r and x
    // published for mid-span within 1 percent of the factor, and against the engine's coupled radius within 1 percent
    // of its logarithm: the cubic drops the lag's coupling between modes (member_loads.hpp, Stability: about 0.7
    // percent in r near the boundary), which the coupled radius keeps.
    MultibodyProvider provider(rig.model, unchecked());
    State state = start_state(provider, rig.carriage, parameters.start);
    SemiImplicitEuler integrator(StepConfig{step});
    static_cast<void>(provider.step(integrator, state));
    const CarriedTravel worst = provider.outputs().carried.front().travel;
    state.q[provider.position_offset(rig.carriage)] = 0.5;
    state.v[provider.velocity_offset(rig.carriage)] = 0.0;
    provider.apply_body_wrench(rig.parent, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 1.0, 0.0));
    std::vector<double> u;
    for (int n = 0; n < 402; ++n) {
        static_cast<void>(provider.step(integrator, state));
        u.push_back(point_height(provider, state, 0.5) - state.q[provider.position_offset(rig.parent)]);
    }
    const double measured = measured_factor(u, 200, 400);
    const double cubic = lag_growth_factor(worst.lag_ratio, worst.lag_omega_h, 0.0);
    std::printf("  mid-span growth per step: measured %.9f, cubic %.9f (r %.6f, x %.6f), coupled radius %.9f\n",
                measured, cubic, worst.lag_ratio, worst.lag_omega_h, worst.radius);
    CHECK(std::abs(measured / cubic - 1.0) <= 0.01);
    CHECK(std::abs(std::log(measured) / std::log(worst.radius) - 1.0) <= 0.01);
}

TEST_CASE("carried travel: with the carried mass the same rig is accepted at every foot point, r within one half",
          "[ENG-052]") {
    // Oracle 2 and A (i) (member_loads.hpp, With the carried mass): on the modes of K and H + B, B at the foot point
    // s, 1 = phi^T (H + B) phi >= m_c (J_c phi)^2 + m_c (G phi)^2, so |r| <= 1/2 at every s, between nodes included
    // (nothing in the bound uses the lever weights). 101 foot points, each a start position with the whole span as
    // its travel: accepted (the guard), every published r within 1/2, the worst radius over the travel at most 1.
    const TravelRig parameters = travel_rig();
    const CarriedRig rig = light_parent_rig(parameters.parent, parameters.carriage);
    double largest_r = 0.0;
    double largest_radius = 0.0;
    double worst_position = -1.0;
    for (int j = 0; j <= 100; ++j) {
        const double s = 0.01 * j;
        MultibodyProvider provider(rig.model);
        State state = start_state(provider, rig.carriage, s);
        run_steps(provider, state, 1, step);
        const CarriedLoadOutput& c = provider.outputs().carried.front();
        CAPTURE(s, c.lag_ratio, c.travel.radius);
        CHECK(std::abs(c.lag_ratio) <= 0.5);
        CHECK(std::abs(c.travel.lag_ratio) <= 0.5);
        CHECK(c.travel.radius <= 1.0);
        CHECK(c.travel.position >= 0.0);
        CHECK(c.travel.position <= 1.0);
        largest_r = std::max(largest_r, std::abs(c.lag_ratio));
        if (c.travel.radius > largest_radius) {
            largest_radius = c.travel.radius;
            worst_position = c.travel.position;
        }
    }
    std::printf("carried travel, carried mass on: largest |r| %.6f over 101 foot points; worst radius %.12f at s = "
                "%.4f\n",
                largest_r, largest_radius, worst_position);
}

namespace {

// Oracles 3 and 4: a one-segment cantilever (one elastic mode: the hinge angle phi at L / 2, spring k = E I / L, the
// segment of mass m_s = rho A L / 2 from L / 2 to L) clamped to a parent that turns about the bending axis z through
// its origin (revolute, inertia I_p) or also slides across the member (planar), and a carried body welded to the
// parent at x = d on the member axis (mass m_c, inertia I_c about z). Gravity off, no node damping.
struct PivotRig {
    double parent_mass = 1.0;
    double parent_inertia = 0.1;
    double carried_mass = 1.0;
    double carried_inertia = 0.0;
    double offset = 0.75;  // d, on the deflecting half: the foot point s = d
    bool planar = false;
};

constexpr double inertia_floor = 1e-12;  // keeps the carried body's inertia positive at I_c = 0

struct PivotModel {
    MultibodyModel model;
    Eigen::Index segment = -1;
    double length = 1.0;
    double segment_mass = 0.0;
    double stiffness = 0.0;
};

PivotModel pivot_model(const PivotRig& rig) {
    PivotModel out;
    out.model.gravity = Eigen::Vector3d::Zero();
    Body parent;
    parent.parent = -1;
    parent.joint.type = JointType::Revolute;
    if (rig.planar) {
        parent.joint.type = JointType::Planar;
    }
    parent.joint.axis = Eigen::Vector3d::UnitZ();
    parent.mass = rig.parent_mass;
    parent.inertia = rig.parent_inertia * Eigen::Matrix3d::Identity();
    out.model.bodies.push_back(parent);
    mechsim::engine::BeamSpec spec = mechsim::engine::test::steel_bar(out.length, BeamEnds::Cantilever, 1);
    spec.node_damping = 0.0;
    static_cast<void>(mechsim::engine::add_lumped_beam(out.model, spec, 0));
    out.segment = static_cast<Eigen::Index>(out.model.bodies.size()) - 1;
    out.segment_mass = spec.density * spec.area * 0.5 * out.length;
    out.stiffness = mechsim::engine::test::flexural_rigidity(spec) / out.length;
    Body carried;
    carried.parent = 0;
    carried.joint.type = JointType::Fixed;
    carried.joint.position = Eigen::Vector3d(rig.offset, 0.0, 0.0);
    carried.mass = rig.carried_mass;
    carried.inertia = Eigen::Vector3d(1e-4, 1e-4, rig.carried_inertia + inertia_floor).asDiagonal();
    out.model.bodies.push_back(carried);
    out.model.members.back().carried.push_back(static_cast<Eigen::Index>(out.model.bodies.size()) - 1);
    return out;
}

// The test's own linear step, independent of the engine's code. Coordinates (Y,) theta, phi: Y the parent across the
// member (planar only), theta its turn, phi the hinge. Transverse velocities at the straight configuration: parent
// com Y', carried body Y' + d theta', segment com Y' + (3L / 4) theta' + (L / 4) phi'; angular theta', theta',
// theta' + phi'. M = sum m J_y^T J_y + I J_w^T J_w, plus the carried mass B = m_c (s - L / 2)^2 on phi (G v, the foot's
// deflection rate relative to the parent, is the tip's L / 2 phi' times the lever weight (s - L / 2) / (L / 2)).
// K = k on phi. The lag: the carried body's reaction one step late on the member, F_y = -m_c a_c,y at the foot and
// M_p,z = -I_c theta'' (its com on the axis at the foot), both onto the segment by the lever rule and the opposite on
// the parent; their generalized force is on phi only: Q_phi = -m_c (s - L / 2) a_c,y - I_c theta''_{n-1}.
// The scheme: (M + h^2 K) a_n = Q(a_{n-1}) - K q_n - h K v_n, v_{n+1} = v_n + h a_n, q_{n+1} = q_n + h v_{n+1} on
// (q, v, a_{n-1}). The rigid motions (no stiffness, no lag on their rows: the pair is internal) keep eigenvalues 1
// (and 0), excluded; the elastic mode's roots are the rest.
struct PivotStep {
    Eigen::MatrixXd mass;
    Eigen::MatrixXd stiffness;
    Eigen::MatrixXd lag;
};

PivotStep pivot_step(const PivotRig& rig, const PivotModel& model) {
    const double length = model.length;
    const double ms = model.segment_mass;
    const double is = ms * (0.5 * length) * (0.5 * length) / 12.0;
    Eigen::Index n = 2;
    if (rig.planar) {
        n = 3;
    }
    const Eigen::Index theta = n - 2;
    const Eigen::Index phi = n - 1;
    const auto row = [n](double y_rate, double theta_rate, double phi_rate) {
        Eigen::RowVectorXd out = Eigen::RowVectorXd::Zero(n);
        if (n == 3) {
            out[0] = y_rate;
        }
        out[n - 2] = theta_rate;
        out[n - 1] = phi_rate;
        return out;
    };
    const Eigen::RowVectorXd parent_y = row(1.0, 0.0, 0.0);
    const Eigen::RowVectorXd carried_y = row(1.0, rig.offset, 0.0);
    const Eigen::RowVectorXd segment_y = row(1.0, 0.75 * length, 0.25 * length);
    const Eigen::RowVectorXd turn = row(0.0, 1.0, 0.0);
    const Eigen::RowVectorXd segment_turn = row(0.0, 1.0, 1.0);
    PivotStep out;
    out.mass = rig.parent_mass * parent_y.transpose() * parent_y;
    out.mass += rig.carried_mass * carried_y.transpose() * carried_y;
    out.mass += ms * segment_y.transpose() * segment_y;
    out.mass += (rig.parent_inertia + rig.carried_inertia + inertia_floor) * turn.transpose() * turn;
    out.mass += is * segment_turn.transpose() * segment_turn;
    const double lever = rig.offset - (0.5 * length);
    out.mass(phi, phi) += rig.carried_mass * lever * lever;
    out.stiffness = Eigen::MatrixXd::Zero(n, n);
    out.stiffness(phi, phi) = model.stiffness;
    out.lag = Eigen::MatrixXd::Zero(n, n);
    out.lag.row(phi) = -(rig.carried_mass * lever * carried_y);
    out.lag(phi, theta) -= rig.carried_inertia + inertia_floor;
    return out;
}

double pivot_radius(const PivotStep& s, double h) {
    const Eigen::Index n = s.mass.rows();
    const Eigen::MatrixXd system = s.mass + ((h * h) * s.stiffness);
    Eigen::MatrixXd from(n, 3 * n);
    from.leftCols(n) = -s.stiffness;
    from.middleCols(n, n) = -h * s.stiffness;
    from.rightCols(n) = s.lag;
    const Eigen::MatrixXd a = system.lu().solve(from);
    Eigen::MatrixXd recurrence = Eigen::MatrixXd::Zero(3 * n, 3 * n);
    recurrence.block(n, n, n, n).setIdentity();
    recurrence.middleRows(n, n) += h * a;
    recurrence.topRows(n) = recurrence.middleRows(n, n) * h;
    recurrence.topLeftCorner(n, n) += Eigen::MatrixXd::Identity(n, n);
    recurrence.bottomRows(n) = a;
    const Eigen::EigenSolver<Eigen::MatrixXd> solver(recurrence, false);
    double largest = 0.0;
    for (const std::complex<double>& z : solver.eigenvalues()) {
        if (std::abs(z - 1.0) > 1e-6) {
            largest = std::max(largest, std::abs(z));
        }
    }
    return largest;
}

// A (ii) in closed form for the revolute parent: the theta row has no stiffness and no lag, so theta''_n = -(c /
// I_theta) phi''_n at every step (c = M(theta, phi)), and phi obeys the force channel's recursion with
// r = lambda c / (I_theta mu - c^2), lambda = m_c d (s - L / 2) + I_c, mu = M(phi, phi), x^2 = k h^2 I_theta /
// (I_theta mu - c^2): the same cubic.
struct PivotCubic {
    double r = 0.0;
    double x = 0.0;
};

PivotCubic pivot_cubic(const PivotStep& s, double h) {
    const double i_theta = s.mass(0, 0);
    const double c = s.mass(0, 1);
    const double mu = s.mass(1, 1);
    const double lambda = -s.lag(1, 0);
    const double reduced = (i_theta * mu) - (c * c);
    return PivotCubic{lambda * c / reduced, std::sqrt(s.stiffness(1, 1) * h * h * i_theta / reduced)};
}

double pivot_ratio(PivotRig rig, double inertia) {
    rig.carried_inertia = inertia;
    const PivotModel model = pivot_model(rig);
    const PivotCubic cubic = pivot_cubic(pivot_step(rig, model), step);
    return cubic.r / lag_stability_boundary(cubic.x);
}

// I_c with r / boundary = target (r grows with I_c: d r / d I_c has the sign of mu (I_theta,0 - lambda_0) - c^2 > 0
// for these parameters, checked by the bisection's own bracket).
double inertia_for(const PivotRig& rig, double target) {
    double low = 0.0;
    double high = 100.0;
    REQUIRE(pivot_ratio(rig, low) < target);
    REQUIRE(pivot_ratio(rig, high) > target);
    for (int i = 0; i < 200; ++i) {
        const double mid = 0.5 * (low + high);
        if (pivot_ratio(rig, mid) < target) {
            low = mid;
        } else {
            high = mid;
        }
    }
    return 0.5 * (low + high);
}

}  // namespace

TEST_CASE("carried moment channel: a pivoting parent's decision and radius against the test's own recurrence",
          "[ENG-052]") {
    // Oracle 3. Three carried inertias put the closed form's r / boundary at 0.5, 0.95 and 1.05. The engine's
    // published lag_factor (no damping: the undamped radius) and r against the test's step matrix and the closed
    // form, 1e-9; accepted inside, refused outside (oracle 7's fields); outside and unchecked, the hinge angle's
    // growth per step over 200 steps (after 100 of warm-up) against the radius within 1 percent of its logarithm.
    const PivotRig base;
    for (const double target : {0.5, 0.95, 1.05}) {
        PivotRig rig = base;
        rig.carried_inertia = inertia_for(base, target);
        const PivotModel model = pivot_model(rig);
        const PivotStep own = pivot_step(rig, model);
        const double radius = pivot_radius(own, step);
        const PivotCubic cubic = pivot_cubic(own, step);
        MultibodyConfig config;
        config.refuse_unstable_carried = false;
        MultibodyProvider provider(model.model, config);
        State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
        SemiImplicitEuler integrator(StepConfig{step});
        static_cast<void>(provider.step(integrator, state));
        const CarriedLoadOutput c = provider.outputs().carried.front();
        std::printf("carried moment channel at %.2f of the boundary: I_c %.9g kg m^2; r %.12f (closed form %.12f), "
                    "x %.9f; radius engine %.12f, own step %.12f, cubic %.12f\n",
                    target, rig.carried_inertia, c.lag_ratio, cubic.r, c.lag_omega_h, c.lag_factor, radius,
                    lag_growth_factor(cubic.r, cubic.x, 0.0));
        CHECK(c.rotational_inverse_inertia > 0.0);
        CHECK(std::abs(c.lag_ratio - cubic.r) <= 1e-9);
        CHECK(std::abs(c.lag_omega_h - cubic.x) <= 1e-9);
        CHECK(std::abs(radius - lag_growth_factor(cubic.r, cubic.x, 0.0)) <= 1e-9);
        CHECK(std::abs(c.lag_factor - radius) <= 1e-9);
        CHECK(std::abs(c.travel.radius - c.lag_factor) <= 1e-12);
        CHECK(c.travel.samples == 1);
        CHECK((radius > 1.0) == (target > 1.0));

        MultibodyProvider checked(model.model);
        State fresh{checked.neutral_positions(), Eigen::VectorXd::Zero(checked.velocity_size()), 0.0};
        bool refused = false;
        try {
            static_cast<void>(checked.step(integrator, fresh));
        } catch (const InvalidModelError& error) {
            refused = true;
            CAPTURE(error.cause());
            const Refusal refusal = parse_refusal(error.cause());
            CHECK(refusal.member == 0);
            CHECK(refusal.body == 2);
            CHECK(std::abs(refusal.position - rig.offset) <= 1e-6);
            CHECK(std::abs(refusal.radius - radius) <= 1e-6);
        }
        CHECK(refused == (target > 1.0));

        if (target > 1.0) {
            // An internal couple on the hinge for one step: no net angular momentum, so no rigid spin.
            provider.apply_body_wrench(model.segment, Eigen::Vector3d(0.0, 0.0, 1e-3), Eigen::Vector3d::Zero());
            provider.apply_body_wrench(0, Eigen::Vector3d(0.0, 0.0, -1e-3), Eigen::Vector3d::Zero());
            std::vector<double> u;
            for (int n = 0; n < 302; ++n) {
                static_cast<void>(provider.step(integrator, state));
                u.push_back(state.q[provider.position_offset(model.segment)]);
            }
            const double measured = measured_factor(u, 100, 300);
            std::printf("  growth per step: measured %.12f, radius %.12f\n", measured, radius);
            CHECK(std::abs(std::log(measured) / std::log(radius) - 1.0) <= 0.01);
        }
    }
}

TEST_CASE("carried moment channel: a parent free across the member and in rotation, both channels together",
          "[ENG-052]") {
    // Oracle 4. The planar parent: the force channel through Y and theta, the moment channel through theta, coupled
    // through the one elastic mode. The engine's radius against the test's step matrix, 1e-9, at three carried
    // inertias (none: the force channel alone, within one half by A (i); and two with the moment channel).
    for (const double inertia : {0.0, 0.02, 0.2}) {
        PivotRig rig;
        rig.planar = true;
        rig.parent_mass = 0.5;
        rig.parent_inertia = 0.05;
        rig.carried_inertia = inertia;
        const PivotModel model = pivot_model(rig);
        const double radius = pivot_radius(pivot_step(rig, model), step);
        MultibodyConfig config;
        config.refuse_unstable_carried = false;
        MultibodyProvider provider(model.model, config);
        State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
        SemiImplicitEuler integrator(StepConfig{step});
        static_cast<void>(provider.step(integrator, state));
        const CarriedLoadOutput& c = provider.outputs().carried.front();
        std::printf("carried both channels, I_c %.3g: r %.12f, radius engine %.12f, own step %.12f\n", inertia,
                    c.lag_ratio, c.lag_factor, radius);
        CHECK(c.inverse_inertia > 0.0);
        CHECK(c.rotational_inverse_inertia > 0.0);
        CHECK(std::abs(c.lag_factor - radius) <= 1e-9);
    }
}

TEST_CASE("carried travel: a foot that cannot move along the member keeps the start's decision; a prismatic's limits "
          "set the samples",
          "[ENG-052]") {
    // Oracle 5. A prismatic axis across the member (z) and a revolute carried joint do not move the foot point: the
    // travel record is the start's, one sample. A prismatic along the member limited to [0.2, 0.7] m samples its two
    // ends and the four load nodes inside (0.3125, 0.4375, 0.5625, 0.6875), the start (0.3 m) evaluated once.
    for (const JointType type : {JointType::Prismatic, JointType::Revolute}) {
        CarriedRig rig = carried_rig(BeamEnds::SimplySupported, 8, 2.0, 0.0, true, ParentKind::Sliding, 0.0);
        rig.model.gravity = Eigen::Vector3d::Zero();
        auto& joint = rig.model.bodies[static_cast<std::size_t>(rig.carriage)].joint;
        joint.type = type;
        joint.axis = Eigen::Vector3d::UnitZ();
        joint.position = Eigen::Vector3d(0.3, 0.0, 0.0);
        MultibodyProvider provider(rig.model);
        State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
        run_steps(provider, state, 1, step);
        const CarriedLoadOutput& c = provider.outputs().carried.front();
        CAPTURE(static_cast<int>(type));
        CHECK(c.lag_factor > 0.0);
        CHECK(c.travel.samples == 1);
        CHECK(c.travel.position == c.position);
        CHECK(c.travel.lag_ratio == c.lag_ratio);
        CHECK(c.travel.lag_omega_h == c.lag_omega_h);
        CHECK(c.travel.lag_factor == c.lag_factor);
        CHECK(c.travel.radius > 0.0);
        CHECK(c.travel.radius < 1.0);
    }
    CarriedRig rig = carried_rig(BeamEnds::SimplySupported, 8, 2.0, 0.0, true, ParentKind::Sliding, 0.0);
    rig.model.gravity = Eigen::Vector3d::Zero();
    auto& joint = rig.model.bodies[static_cast<std::size_t>(rig.carriage)].joint;
    joint.lower = Eigen::VectorXd::Constant(1, 0.2);
    joint.upper = Eigen::VectorXd::Constant(1, 0.7);
    MultibodyProvider provider(rig.model);
    State state = start_state(provider, rig.carriage, 0.3);
    run_steps(provider, state, 1, step);
    const CarriedLoadOutput& c = provider.outputs().carried.front();
    CHECK(c.travel.samples == 7);
    CHECK(c.travel.position >= 0.2);
    CHECK(c.travel.position <= 0.7);
    CHECK(c.travel.radius >= c.lag_factor);
}

namespace {

// FNV-1a over the bytes of q and v after every step: a hash of the whole state stream.
std::uint64_t stream_hash(MultibodyProvider& provider, State& state, int steps, double h) {
    SemiImplicitEuler integrator(StepConfig{h});
    std::uint64_t hash = 14695981039346656037ULL;
    const auto mix = [&hash](const Eigen::VectorXd& values) {
        for (const double value : values) {
            std::uint64_t bits = 0;
            std::memcpy(&bits, &value, sizeof(bits));
            for (int b = 0; b < 8; ++b) {
                hash ^= (bits >> (8 * b)) & 0xffU;
                hash *= 1099511628211ULL;
            }
        }
    };
    for (int n = 0; n < steps; ++n) {
        static_cast<void>(provider.step(integrator, state));
        mix(state.q);
        mix(state.v);
    }
    return hash;
}

}  // namespace

TEST_CASE("carried travel: accepted fixtures step as before (state-stream hashes)", "[ENG-052]") {
    // Oracle 6. The check changes what is refused and published at load, never the step: three accepted fixtures
    // over 1000 steps print a hash of their state stream, compared by hand against the same test compiled with the
    // engine sources of the commit before (a122a41, debug preset: 158f75e68481a32c, 2a2a77e4f7e220e6,
    // 1aa5a2f0e045536e, equal to this build's); here each must be accepted and repeat itself bit for bit.
    // (a) A standing carriage on a sliding parent (coupled: the travel is sampled), shipped form, under gravity.
    // (b) The moving carriage of brief M3-E7e: world parent, 0.2 m/s from 0.3 m, momentum form, h = 1e-4.
    // (c) A G15-like rig: a clamped-clamped 16-segment rail on a fixed parent (feed-forward, unchecked), a trolley
    //     at mid-span carrying 5.216 kg (the gantry's overload limit) with a pendulum load hung from it, gravity on.
    const auto fixture = [](int which) {
        std::uint64_t hash = 0;
        if (which == 0) {
            const CarriedRig rig = carried_rig(BeamEnds::SimplySupported, 8, 2.0, 0.05, true, ParentKind::Sliding);
            MultibodyProvider provider(rig.model);
            State state = start_state(provider, rig.carriage, 0.3);
            hash = stream_hash(provider, state, 1000, 1e-3);
        } else if (which == 1) {
            const CarriedRig rig = carried_rig(BeamEnds::SimplySupported, 8, 1.0, 0.0, true, ParentKind::World, 0.0);
            MultibodyProvider provider(rig.model);
            State state = start_state(provider, rig.carriage, 0.3);
            state.v[provider.velocity_offset(rig.carriage)] = 0.2;
            hash = stream_hash(provider, state, 1000, 1e-4);
        } else {
            CarriedRig rig = carried_rig(BeamEnds::Clamped, 16, 5.216, 0.05, true, ParentKind::Fixed);
            Body load;
            load.parent = rig.carriage;
            load.joint.type = JointType::Revolute;
            load.joint.axis = Eigen::Vector3d::UnitZ();
            load.mass = 1.0;
            load.com = Eigen::Vector3d(0.0, -0.5, 0.0);
            load.inertia = 1e-3 * Eigen::Matrix3d::Identity();
            rig.model.bodies.push_back(load);
            MultibodyProvider provider(rig.model);
            State state = start_state(provider, rig.carriage, 0.5);
            state.q[provider.position_offset(rig.carriage + 1)] = 0.1;
            hash = stream_hash(provider, state, 1000, 1e-3);
        }
        return hash;
    };
    for (int which = 0; which < 3; ++which) {
        const std::uint64_t first = fixture(which);
        std::printf("carried state-stream hash, fixture %d: %016llx\n", which, static_cast<unsigned long long>(first));
        CHECK(fixture(which) == first);
    }
}
