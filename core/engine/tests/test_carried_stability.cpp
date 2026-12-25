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
#include <utility>
#include <vector>

#include "beam_helpers.hpp"
#include "carried_helpers.hpp"
#include "mechsim/engine/engine_error.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/lumped_beam.hpp"
#include "mechsim/engine/member_loads.hpp"
#include "mechsim/engine/multibody_provider.hpp"

using mechsim::engine::BeamEnds;
using mechsim::engine::CarriedLagError;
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
// plane), a pinned-pinned steel bar of 8 segments without node damping, the carriage locked at midspan (its foot
// does not move, so the decision is the load position's: brief M4-C4's travel search is not run), gravity off.
CarriedRig free_rig(double carriage_mass) {
    CarriedRig rig = carried_rig(BeamEnds::SimplySupported, 8, carriage_mass, 0.0, true, ParentKind::Sliding, 0.0);
    rig.model.gravity = Eigen::Vector3d::Zero();
    auto& joint = rig.model.bodies[static_cast<std::size_t>(rig.carriage)].joint;
    joint.lower = Eigen::VectorXd::Constant(1, 0.5);
    joint.upper = Eigen::VectorXd::Constant(1, 0.5);
    return rig;
}

// The travel search's largest evaluation count for one carried joint over the interval [low, high] of a member
// whose load nodes are `nodes` (Travel, member_loads.hpp): the load linearisation, the first end, per node interval
// travel_grid uniform samples, two golden-section starts and ceil(ln(w / tol) / ln(1 / g)) refinements with w the
// bracket (two grid widths at most) and tol 1e-6 L.
long search_bound(const std::vector<double>& nodes, double low, double high, double length) {
    std::vector<double> bounds{low};
    for (const double x : nodes) {
        if (x > low && x < high) {
            bounds.push_back(x);
        }
    }
    bounds.push_back(high);
    const double golden = 0.5 * (std::sqrt(5.0) - 1.0);
    long total = 2;
    for (std::size_t k = 0; k + 1 < bounds.size(); ++k) {
        const double bracket = 2.0 * (bounds[k + 1] - bounds[k]) / 16.0;
        total += 16 + 2 + static_cast<long>(std::ceil(std::log(bracket / (1e-6 * length)) / std::log(1.0 / golden)));
    }
    return total;
}

std::vector<double> pinned_nodes() {
    std::vector<double> out{0.0};
    for (int j = 0; j < 8; ++j) {
        out.push_back((j + 0.5) * 0.125);
    }
    out.push_back(1.0);
    return out;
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
    auto& joint = rig.model.bodies[static_cast<std::size_t>(rig.carriage)].joint;
    joint.lower.resize(0);
    joint.upper.resize(0);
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
        const long bound = search_bound(pinned_nodes(), 0.0, 1.0, 1.0);
        std::printf("  radius evaluations: %ld (bound %ld)\n", static_cast<long>(c.travel.samples), bound);
        CHECK(c.travel.samples > 1);
        CHECK(c.travel.samples <= bound);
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
    // measured per-step growth over 200 steps (after 200 of warm-up) against the engine's coupled radius there within
    // 1e-4 of its logarithm (the pair invariant is exact for one complex pair; what is left is the decayed share of the
    // other eigenvectors and round-off). The single-mode cubic at the published r and x is printed as the estimate it
    // is: it drops the lag's coupling between modes and is about 10 percent off in the logarithm here.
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
    std::printf("  single-mode cubic off by %.2f %% of the logarithm\n",
                100.0 * (std::log(measured) / std::log(cubic) - 1.0));
    CHECK(std::abs(std::log(measured) / std::log(worst.radius) - 1.0) <= 1e-4);
}

TEST_CASE("carried travel: with the carried mass the same rig is accepted at every foot point, r within one half",
          "[ENG-052]") {
    // Oracle 2 and A (i) (member_loads.hpp, With the carried mass): on the modes of K and H + B, B at the foot point
    // s, 1 = phi^T (H + B) phi >= m_c (J_c phi)^2 + m_c (G phi)^2, so |r| <= 1/2 at every s, between nodes included
    // (nothing in the bound uses the lever weights). 101 foot points, each a carriage locked there: every published r
    // within 1/2 (a property of each mode). Then the carriage free over the whole span: accepted, the searched worst
    // radius at most 1 (the coupled radius is the decision, a guard: the bound does not cover it).
    const TravelRig parameters = travel_rig();
    const CarriedRig rig = light_parent_rig(parameters.parent, parameters.carriage);
    double largest_r = 0.0;
    for (int j = 0; j <= 100; ++j) {
        const double s = 0.01 * j;
        CarriedRig locked = rig;
        auto& joint = locked.model.bodies[static_cast<std::size_t>(locked.carriage)].joint;
        joint.lower = Eigen::VectorXd::Constant(1, s);
        joint.upper = Eigen::VectorXd::Constant(1, s);
        MultibodyProvider provider(locked.model);
        State state = start_state(provider, locked.carriage, s);
        run_steps(provider, state, 1, step);
        const CarriedLoadOutput& c = provider.outputs().carried.front();
        CAPTURE(s, c.lag_ratio);
        CHECK(std::abs(c.lag_ratio) <= 0.5);
        CHECK(c.lag_factor <= 1.0);
        largest_r = std::max(largest_r, std::abs(c.lag_ratio));
    }
    MultibodyProvider provider(rig.model);
    State state = start_state(provider, rig.carriage, parameters.start);
    run_steps(provider, state, 1, step);
    const CarriedLoadOutput& c = provider.outputs().carried.front();
    CHECK(std::abs(c.travel.lag_ratio) <= 0.5);
    CHECK(c.travel.radius <= 1.0);
    CHECK(c.travel.position >= 0.0);
    CHECK(c.travel.position <= 1.0);
    const double largest_radius = c.travel.radius;
    const double worst_position = c.travel.position;
    std::printf("carried travel, carried mass on: largest |r| %.6f over 101 foot points; worst radius %.12f at s = "
                "%.4f\n",
                largest_r, largest_radius, worst_position);
}

namespace {

// Oracles 3 and 4: a one-segment cantilever (one elastic mode: the hinge angle phi at L / 2, spring k = E I / L, the
// segment of mass m_s = rho A L / 2 from L / 2 to L) clamped to a parent that turns about the bending axis z through
// its origin (revolute, inertia I_p) or also slides across the member (planar), and carried bodies on the member axis
// at x = s (mass m_c, inertia I_c about z, com at the foot): welded (Fixed), on a prismatic along the member, or on
// a planar joint whose plane holds the member (axis y: it slides along x and z and turns about y only). Gravity off,
// no node damping.
enum class CarriedKind : std::uint8_t { Fixed, Prismatic, Planar, Free, Translation };

struct PivotLoad {
    double mass = 1.0;
    double inertia = 0.0;
    double offset = 0.75;  // s, the foot point
    CarriedKind kind = CarriedKind::Fixed;
    double lower = 0.0;    // prismatic limits (open when lower >= upper)
    double upper = 0.0;
};

struct PivotRig {
    double parent_mass = 1.0;
    double parent_inertia = 0.1;
    bool planar = false;
    int segments = 1;
    std::vector<PivotLoad> loads{PivotLoad{}};
};

constexpr double inertia_floor = 1e-12;  // keeps a carried body's inertia positive at I_c = 0

struct PivotModel {
    MultibodyModel model;
    Eigen::Index segment = -1;
    std::vector<Eigen::Index> carried;
    double length = 1.0;
    double segment_mass = 0.0;
    double stiffness = 0.0;
    double line_density = 0.0;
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
    mechsim::engine::BeamSpec spec =
        mechsim::engine::test::steel_bar(out.length, BeamEnds::Cantilever, rig.segments);
    spec.node_damping = 0.0;
    static_cast<void>(mechsim::engine::add_lumped_beam(out.model, spec, 0));
    out.segment = static_cast<Eigen::Index>(out.model.bodies.size()) - 1;
    out.segment_mass = spec.density * spec.area * 0.5 * out.length;
    out.line_density = spec.density * spec.area;
    out.stiffness = mechsim::engine::test::flexural_rigidity(spec) * static_cast<double>(rig.segments) / out.length;
    for (const PivotLoad& load : rig.loads) {
        Body carried;
        carried.parent = 0;
        carried.joint.type = JointType::Fixed;
        carried.joint.position = Eigen::Vector3d(load.offset, 0.0, 0.0);
        if (load.kind == CarriedKind::Prismatic) {
            carried.joint.type = JointType::Prismatic;
            carried.joint.axis = Eigen::Vector3d::UnitX();
            carried.joint.position = Eigen::Vector3d::Zero();
            if (load.lower < load.upper) {
                carried.joint.lower = Eigen::VectorXd::Constant(1, load.lower);
                carried.joint.upper = Eigen::VectorXd::Constant(1, load.upper);
            }
        }
        if (load.kind == CarriedKind::Planar) {
            carried.joint.type = JointType::Planar;
            carried.joint.axis = Eigen::Vector3d::UnitY();
        }
        if (load.kind == CarriedKind::Free) {
            carried.joint.type = JointType::Free;
        }
        if (load.kind == CarriedKind::Translation) {
            carried.joint.type = JointType::Translation;
        }
        carried.mass = load.mass;
        carried.inertia = Eigen::Vector3d(1e-4, 1e-4, load.inertia + inertia_floor).asDiagonal();
        out.model.bodies.push_back(carried);
        out.carried.push_back(static_cast<Eigen::Index>(out.model.bodies.size()) - 1);
        out.model.members.back().carried.push_back(out.carried.back());
    }
    return out;
}

State pivot_start(const MultibodyProvider& provider, const PivotRig& rig, const PivotModel& model) {
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
    for (std::size_t i = 0; i < rig.loads.size(); ++i) {
        if (rig.loads[i].kind == CarriedKind::Prismatic) {
            state.q[provider.position_offset(model.carried[i])] = rig.loads[i].offset;
        }
    }
    return state;
}

// The test's own linear step, independent of the engine's code. Coordinates (Y,) theta, phi: Y the parent across the
// member (planar only), theta its turn, phi the hinge; a carriage's own free coordinates (the slide along x, the
// planar's z and turn about y) are rigid and decoupled at the straight configuration and left out. Transverse
// velocities: parent com Y', carried body Y' + s theta', segment com Y' + (3L / 4) theta' + (L / 4) phi'; angular
// theta', theta', theta' + phi'. M = sum m J_y^T J_y + I J_w^T J_w, plus the carried mass B = m_c psi^2 on phi, psi the
// foot's deflection per unit phi relative to the parent: s - L / 2 beyond the hinge (the tip's L / 2 times the lever
// weight (s - L / 2) / (L / 2)), 0 before it (the nodes x = 0, the parent, and x = L / 2, the hinge, do not deflect).
// K = k on phi. The lag: each carried body's reaction one step late, F_y = -m_c a_c,y at the foot and M_p,z = -I_c
// theta'' (com at the foot), the force by the lever rule onto the nodes and the moment by the couple's share
// (member_loads.hpp, brief M4-E16) onto the stations x = 0 (the parent) and x = L (the segment), with the opposite on
// the parent; the force's generalized force on phi is psi F_y, the moment's is the segment's share of it, s / L at
// every s (the rest lands on the parent itself and cancels; the E7 rule gave the segment 1 beyond the hinge and
// s / (L / 2) before it): Q_phi = -sum (m_c psi a_c,y + I_c slope theta'')_{n-1}.
// The scheme: (M + h^2 K) a_n = Q(a_{n-1}) - K q_n - h K v_n, v_{n+1} = v_n + h a_n, q_{n+1} = q_n + h v_{n+1} on
// (q, v, a_{n-1}). The rigid motions (no stiffness, no lag on their rows: the pair is internal) keep eigenvalues 1
// (and 0), excluded; the elastic mode's roots are the rest.
struct PivotStep {
    Eigen::MatrixXd mass;
    Eigen::MatrixXd stiffness;
    Eigen::MatrixXd lag;
};

PivotStep pivot_step(const PivotRig& rig, const PivotModel& model, const std::vector<double>& positions) {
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
    const Eigen::RowVectorXd segment_y = row(1.0, 0.75 * length, 0.25 * length);
    const Eigen::RowVectorXd turn = row(0.0, 1.0, 0.0);
    const Eigen::RowVectorXd segment_turn = row(0.0, 1.0, 1.0);
    PivotStep out;
    out.mass = rig.parent_mass * parent_y.transpose() * parent_y;
    out.mass += ms * segment_y.transpose() * segment_y;
    out.mass += rig.parent_inertia * turn.transpose() * turn;
    out.mass += is * segment_turn.transpose() * segment_turn;
    out.stiffness = Eigen::MatrixXd::Zero(n, n);
    out.stiffness(phi, phi) = model.stiffness;
    out.lag = Eigen::MatrixXd::Zero(n, n);
    for (std::size_t i = 0; i < rig.loads.size(); ++i) {
        const PivotLoad& load = rig.loads[i];
        const double s = positions[i];
        const double inertia = load.inertia + inertia_floor;
        double psi = 0.0;
        const double slope = s / length;
        if (s >= 0.5 * length) {
            psi = s - (0.5 * length);
        }
        const Eigen::RowVectorXd carried_y = row(1.0, s, 0.0);
        // A Translation joint leaves the body free to translate: its mass rides neither the parent nor the force
        // channel (its elastic-mode velocity is zero); its turn is the parent's, so I_c and the moment channel stay,
        // and the carried mass B = m_c psi^2 counts the subtree's mass whatever the joint.
        double riding = load.mass;
        if (load.kind == CarriedKind::Translation) {
            riding = 0.0;
        }
        out.mass += riding * carried_y.transpose() * carried_y;
        out.mass += inertia * turn.transpose() * turn;
        out.mass(phi, phi) += load.mass * psi * psi;
        out.lag.row(phi) -= riding * psi * carried_y;
        out.lag(phi, theta) -= inertia * slope;
    }
    return out;
}

// The two-segment rig (brief M4-E16b): the same parent and one welded carried body, the member in two segments, l =
// L / 2: springs at l / 2 and 3 l / 2 (coordinates phi_0, phi_1, after theta), segment 0 over [l / 2, 3 l / 2] (mass
// rho A l, com at l, inertia m l^2 / 12), segment 1 over [3 l / 2, L] (rho A l / 2, com at 7 l / 4, m (l / 2)^2 / 12),
// by lumped_beam's build. Transverse velocity of a point x on segment 0: x theta' + (x - l / 2) phi_0'; on segment 1
// also + (x - 3 l / 2) phi_1'; turns theta' + phi_0' and theta' + phi_0' + phi_1'. Rows relative to the parent (its
// rigid turn x theta' taken off): load nodes x = 0 (the parent), l / 2 (segment 0's origin), 3 l / 2 (segment 1's
// origin, l phi_0) and L (its tip, (3 l / 2) phi_0 + (l / 2) phi_1); the force's psi is the lever rule between the
// two nodes around s. The couple's stations (member_loads.hpp, The couple's share): X_0 = 0 on the parent (no row),
// X_1 = l on segment 0 (turn row phi_0) and X_2 = L on segment 1 (phi_0 + phi_1), v_c = (X_{c+1} - s) / l on station
// c's body and the rest on c + 1's, so the moment's generalized force is the turn rows interpolated by v at s; the E7
// share used the force's lever weights on the two nodes' bodies instead. K = k on phi_0 and phi_1, k = E I / l; the
// carried mass m_c psi psi^T; the lag rows -(m_c psi^T J_c + I_c slope^T turn), J_c = s theta' at the straight
// configuration; the scheme and the radius as pivot_step's.
PivotStep two_segment_step(const PivotRig& rig, const PivotModel& model, double s, bool station_share) {
    const double length = model.length;
    const double l = 0.5 * length;
    const auto row = [](double theta, double first, double second) {
        Eigen::RowVectorXd out(3);
        out << theta, first, second;
        return out;
    };
    const double m0 = model.line_density * l;
    const double m1 = model.line_density * 0.5 * l;
    const Eigen::RowVectorXd turn = row(1.0, 0.0, 0.0);
    PivotStep out;
    out.mass = rig.parent_inertia * turn.transpose() * turn;
    const Eigen::RowVectorXd first_y = row(l, 0.5 * l, 0.0);
    const Eigen::RowVectorXd first_turn = row(1.0, 1.0, 0.0);
    out.mass += m0 * first_y.transpose() * first_y + (m0 * l * l / 12.0) * first_turn.transpose() * first_turn;
    const Eigen::RowVectorXd second_y = row(1.75 * l, 1.25 * l, 0.25 * l);
    const Eigen::RowVectorXd second_turn = row(1.0, 1.0, 1.0);
    out.mass += m1 * second_y.transpose() * second_y +
                (m1 * 0.25 * l * l / 12.0) * second_turn.transpose() * second_turn;
    out.stiffness = Eigen::MatrixXd::Zero(3, 3);
    out.stiffness(1, 1) = model.stiffness;
    out.stiffness(2, 2) = model.stiffness;

    const std::vector<double> node_x{0.0, 0.5 * l, 1.5 * l, length};
    const std::vector<Eigen::RowVectorXd> node_rows{row(0.0, 0.0, 0.0), row(0.0, 0.0, 0.0), row(0.0, l, 0.0),
                                                    row(0.0, 1.5 * l, 0.5 * l)};
    const std::vector<Eigen::RowVectorXd> node_turns{row(0.0, 0.0, 0.0), row(0.0, 1.0, 0.0), row(0.0, 1.0, 1.0),
                                                     row(0.0, 1.0, 1.0)};
    std::size_t k = 0;
    while (k + 2 < node_x.size() && node_x[k + 1] <= s) {
        ++k;
    }
    const double w = (node_x[k + 1] - s) / (node_x[k + 1] - node_x[k]);
    const Eigen::RowVectorXd psi = w * node_rows[k] + (1.0 - w) * node_rows[k + 1];
    Eigen::RowVectorXd slope = w * node_turns[k] + (1.0 - w) * node_turns[k + 1];
    if (station_share) {
        const std::vector<Eigen::RowVectorXd> station_turns{row(0.0, 0.0, 0.0), row(0.0, 1.0, 0.0), row(0.0, 1.0, 1.0)};
        std::size_t c = 0;
        if (s >= l) {
            c = 1;
        }
        const double v = (static_cast<double>(c + 1) * l - s) / l;
        slope = v * station_turns[c] + (1.0 - v) * station_turns[c + 1];
    }
    const PivotLoad& load = rig.loads.front();
    const double inertia = load.inertia + inertia_floor;
    const Eigen::RowVectorXd carried_y = row(s, 0.0, 0.0);
    out.mass += load.mass * carried_y.transpose() * carried_y + inertia * turn.transpose() * turn;
    out.mass += load.mass * psi.transpose() * psi;
    out.lag = -(load.mass * psi.transpose() * carried_y) - (inertia * slope.transpose() * turn);
    return out;
}

std::vector<double> rig_positions(const PivotRig& rig) {
    std::vector<double> out;
    out.reserve(rig.loads.size());
    for (const PivotLoad& load : rig.loads) {
        out.push_back(load.offset);
    }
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

// A (ii) in closed form for the revolute parent and one carried body: the theta row has no stiffness and no lag, so
// theta''_n = -(c / I_theta) phi''_n at every step (c = M(theta, phi)), and phi obeys the force channel's recursion
// with r = lambda c / (I_theta mu - c^2), lambda = -Lag(phi, theta) = m_c s psi + I_c slope, mu = M(phi, phi),
// x^2 = k h^2 I_theta / (I_theta mu - c^2): the same cubic.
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
    rig.loads.front().inertia = inertia;
    const PivotModel model = pivot_model(rig);
    const PivotCubic cubic = pivot_cubic(pivot_step(rig, model, rig_positions(rig)), step);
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

MultibodyConfig unrefused() {
    MultibodyConfig config;
    config.refuse_unstable_carried = false;
    return config;
}

const CarriedLoadOutput& first_step(MultibodyProvider& provider, State& state) {
    SemiImplicitEuler integrator(StepConfig{step});
    static_cast<void>(provider.step(integrator, state));
    return provider.outputs().carried.front();
}

}  // namespace

TEST_CASE("carried: what step lengths a start takes is asked without a step, by the check that ends the run",
          "[ENG-052]") {
    // Brief M9-P1. One mode, r free of the step and x = omega h, so the mode grows exactly below h* = h sqrt(2 r - 1) /
    // x(h). r / boundary = 0.999 at 1 ms and x = 0.04 leave 2 r - 1 above 5e-4. The engine's r is the closed form's to
    // 1e-9 (the case below), which moves h* by 1e-9 / 5e-4 = 2e-6 of it at most: 1e-2 on either side is well clear. The
    // radius there is off 1 by x^2 (2 r - 1 - x^2) / (2 (1 - r)^2) = 2 (5e-4)^2 2e-2 = 1e-8, far above round-off.
    PivotRig rig;
    rig.loads.front().inertia = inertia_for(rig, 0.999);
    const PivotModel model = pivot_model(rig);
    const PivotCubic cubic = pivot_cubic(pivot_step(rig, model, rig_positions(rig)), step);
    REQUIRE((2.0 * cubic.r) - 1.0 > 5e-4);
    const double shortest = step * std::sqrt((2.0 * cubic.r) - 1.0) / cubic.x;
    std::printf("carried start: r %.9f, x %.9f at 1 ms, shortest step taken %.6g s\n", cubic.r, cubic.x, shortest);
    MultibodyProvider asked(model.model);
    MultibodyProvider plain(model.model);
    State first = pivot_start(asked, rig, model);
    State second = first;
    for (const double h : {step, shortest * 1.01, shortest * 0.99, 0.1 * shortest}) {
        CAPTURE(h);
        const bool taken = asked.carried_start_taken(first, h);
        CHECK(taken == (h > shortest));
        MultibodyProvider run(model.model);
        State state = pivot_start(run, rig, model);
        SemiImplicitEuler integrator(StepConfig{h});
        if (taken) {
            CHECK_NOTHROW(run.step(integrator, state));
        } else {
            CHECK_THROWS_AS(run.step(integrator, state), CarriedLagError);
        }
    }
    // The question leaves the provider as it was: its run is the other's to the bit.
    SemiImplicitEuler integrator(StepConfig{step});
    for (int n = 0; n < 50; ++n) {
        for (MultibodyProvider* provider : {&asked, &plain}) {
            provider->apply_body_wrench(0, Eigen::Vector3d(0.0, 0.0, 0.1), Eigen::Vector3d::Zero());
        }
        static_cast<void>(asked.step(integrator, first));
        static_cast<void>(plain.step(integrator, second));
        static_cast<void>(asked.carried_start_taken(first, 0.5 * shortest));
    }
    CHECK(first.q == second.q);
    CHECK(first.v == second.v);

    MultibodyModel without;
    without.bodies.push_back(model.model.bodies.front());
    const MultibodyProvider nothing(without);
    CHECK(nothing.carried_start_taken(
        State{nothing.neutral_positions(), Eigen::VectorXd::Zero(nothing.velocity_size()), 0.0}, 1e-9));
}

TEST_CASE("carried: the refusal names the flexible body and the joint where the model has their names", "[ENG-052]") {
    PivotRig rig;
    rig.loads.front().inertia = inertia_for(rig, 1.05);
    PivotModel named = pivot_model(rig);
    named.model.members.front().name = "boom";
    named.model.members.front().carried_joints = {"load_pivot"};
    PivotModel bodies = pivot_model(rig);
    bodies.model.bodies.back().name = "load";
    const std::vector<std::pair<MultibodyModel, std::string>> cases{
        {named.model, "flexible body 'boom', which carries joint 'load_pivot': the time step of 1 ms is too short"},
        {bodies.model, "member 0, which carries the joint of body 'load': the time step of 1 ms is too short"},
        {pivot_model(rig).model, "member 0, which carries the joint of body 2: the time step of 1 ms is too short"}};
    for (const auto& [model, subject] : cases) {
        MultibodyProvider provider(model);
        State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
        std::string cause;
        try {
            static_cast<void>(first_step(provider, state));
        } catch (const CarriedLagError& error) {
            cause = error.cause();
            CHECK(cause == error.subject() + "; take a longer step (" + error.numbers() + ")");
        }
        CAPTURE(cause);
        CHECK(cause.find(subject + " for how this body carries its load; take a longer step (member 0: ") == 0);
        CHECK(cause.find("ENG-052") != std::string::npos);
    }
}

TEST_CASE("carried: the lag's radius against 60 digits on stiff modes, the same at every step", "[ENG-052]") {
    // The eight modes and the one joint's lag a b^T of a 400 mm aluminium tube in eight segments with 2.8 kg on a hook
    // at its end (milestone 9's jib arm), rounded to five digits: omega^2 up to 1.3e10 1/s^2. The radius by mpmath's
    // eigenvalues at 60 digits. On (u, v, a) the solve read 3.4 at 1/28 ms and 15.5 at 1/100, and refused 488 of the 500
    // steps below. 1e-11: the eigen solve's round-off, 2e-16 of entries up to 1e4, on roots 1e-2 apart.
    Eigen::VectorXd omega_squared(8);
    omega_squared << 11024.0, 1.6519e7, 1.7345e8, 7.6357e8, 2.2325e9, 5.0426e9, 9.0901e9, 1.2584e10;
    Eigen::VectorXd force(8);
    force << -0.12995, 0.010545, 0.0061338, 0.0042781, 0.0033421, 0.002818, 0.0025437, 0.0024399;
    Eigen::VectorXd motion(8);
    motion << -0.11368, -0.84907, -0.28531, -0.28582, -0.17455, -0.17767, -0.14134, -0.14508;
    const Eigen::MatrixXd lag = force * motion.transpose();
    const Eigen::MatrixXd none = Eigen::MatrixXd::Zero(8, 8);
    const std::vector<std::pair<int, double>> exact{{1, 0.994534391552663},
                                                    {11, 0.999954459639186},
                                                    {14, 0.999971885062547},
                                                    {100, 0.999999448924435},
                                                    {1000, 0.99999999448924}};
    for (const auto& [count, radius] : exact) {
        const double h = step / static_cast<double>(count);
        const double found = lag_spectral_radius(lag, omega_squared, none, h);
        std::printf("  1/%d ms: radius %.15f, 60 digits %.15f\n", count, found, radius);
        CHECK(std::abs(found - radius) <= 1e-11);
        // A step that differs in its last bit has the same answer.
        CHECK(std::abs(lag_spectral_radius(lag, omega_squared, none, std::nextafter(h, 0.0)) - found) <= 1e-11);
    }
    // The finer the step the closer to 1 from below: no count is refused between two that are taken.
    double before = 0.0;
    int falls = 0;
    for (int count = 1; count <= 500; ++count) {
        const double radius = lag_spectral_radius(lag, omega_squared, none, step / static_cast<double>(count));
        if (!(radius > before && radius < 1.0)) {
            ++falls;
        }
        before = radius;
    }
    CHECK(falls == 0);
}

TEST_CASE("carried: the lag's check is not monotone in the step", "[ENG-052]") {
    // A lag of two coupled modes, one joint's force form a b^T, picked by hand from random ones: growing at 1/8 ms and
    // decaying at 1/13 ms. So the longest step that is refused does not bound the ones that are taken, and a search
    // by halving can end past the first refusal (the adapter's advice asks every count from the run's own up).
    Eigen::VectorXd omega_squared(2);
    omega_squared << 150.0 * 150.0, 11320.0 * 11320.0;
    const Eigen::MatrixXd lag = Eigen::Vector2d(-1.9, 0.8) * Eigen::Vector2d(1.6, 3.1).transpose();
    const Eigen::MatrixXd none = Eigen::MatrixXd::Zero(2, 2);
    CHECK(lag_spectral_radius(lag, omega_squared, none, step / 8.0) > 1.0);
    CHECK(lag_spectral_radius(lag, omega_squared, none, step / 13.0) < 1.0);
}

TEST_CASE("carried moment channel: a pivoting parent's decision and radius against the test's own recurrence",
          "[ENG-052]") {
    // Oracle 3. Three carried inertias put the closed form's r / boundary at 0.5, 0.95 and 1.05. The engine's
    // published lag_factor (no damping: the undamped radius) and r against the test's step matrix and the closed
    // form, 1e-9; accepted inside, refused outside (oracle 7's fields); outside and unchecked, the hinge angle's
    // growth per step over 200 steps (after 100 of warm-up) against the engine's radius within 1e-4 of its logarithm.
    const PivotRig base;
    for (const double target : {0.5, 0.95, 1.05}) {
        PivotRig rig = base;
        rig.loads.front().inertia = inertia_for(base, target);
        const PivotModel model = pivot_model(rig);
        const PivotStep own = pivot_step(rig, model, rig_positions(rig));
        const double radius = pivot_radius(own, step);
        const PivotCubic cubic = pivot_cubic(own, step);
        MultibodyProvider provider(model.model, unrefused());
        State state = pivot_start(provider, rig, model);
        const CarriedLoadOutput c = first_step(provider, state);
        std::printf("carried moment channel at %.2f of the boundary: I_c %.9g kg m^2; r %.12f (closed form %.12f), "
                    "x %.9f; radius engine %.12f, own step %.12f, cubic %.12f\n",
                    target, rig.loads.front().inertia, c.lag_ratio, cubic.r, c.lag_omega_h, c.lag_factor, radius,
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
        State fresh = pivot_start(checked, rig, model);
        bool refused = false;
        try {
            static_cast<void>(first_step(checked, fresh));
        } catch (const InvalidModelError& error) {
            refused = true;
            CAPTURE(error.cause());
            const Refusal refusal = parse_refusal(error.cause());
            CHECK(refusal.member == 0);
            CHECK(refusal.body == 2);
            CHECK(std::abs(refusal.position - rig.loads.front().offset) <= 1e-6);
            CHECK(std::abs(refusal.radius - radius) <= 1e-6);
            CHECK(error.cause().find("boundary above") != std::string::npos);
        }
        CHECK(refused == (target > 1.0));

        if (target > 1.0) {
            // An internal couple on the hinge for one step: no net angular momentum, so no rigid spin.
            SemiImplicitEuler integrator(StepConfig{step});
            provider.apply_body_wrench(model.segment, Eigen::Vector3d(0.0, 0.0, 1e-3), Eigen::Vector3d::Zero());
            provider.apply_body_wrench(0, Eigen::Vector3d(0.0, 0.0, -1e-3), Eigen::Vector3d::Zero());
            std::vector<double> u;
            for (int n = 0; n < 302; ++n) {
                static_cast<void>(provider.step(integrator, state));
                u.push_back(state.q[provider.position_offset(model.segment)]);
            }
            const double measured = measured_factor(u, 100, 300);
            std::printf("  growth per step: measured %.12f, engine radius %.12f\n", measured, c.lag_factor);
            CHECK(std::abs(std::log(measured) / std::log(c.lag_factor) - 1.0) <= 1e-4);
        }
    }
}

TEST_CASE("carried moment channel: a parent free across the member and in rotation, both channels together",
          "[ENG-052]") {
    // Oracle 4. The planar parent: the force channel through Y and theta, the moment channel through theta, coupled
    // through the one elastic mode. The engine's radius against the test's step matrix, 1e-9, at three carried
    // inertias (none: the force channel alone; and two with the moment channel).
    for (const double inertia : {0.0, 0.02, 0.2}) {
        PivotRig rig;
        rig.planar = true;
        rig.parent_mass = 0.5;
        rig.parent_inertia = 0.05;
        rig.loads.front().inertia = inertia;
        const PivotModel model = pivot_model(rig);
        const double radius = pivot_radius(pivot_step(rig, model, rig_positions(rig)), step);
        MultibodyProvider provider(model.model, unrefused());
        State state = pivot_start(provider, rig, model);
        const CarriedLoadOutput& c = first_step(provider, state);
        std::printf("carried both channels, I_c %.3g: r %.12f, radius engine %.12f, own step %.12f\n", inertia,
                    c.lag_ratio, c.lag_factor, radius);
        CHECK(c.inverse_inertia > 0.0);
        CHECK(c.rotational_inverse_inertia > 0.0);
        CHECK(std::abs(c.lag_factor - radius) <= 1e-9);
    }
}

namespace {

// The reviewer's case (M4-C4 review, item 2): on the revolute pivot, I_p 0.001573, m_c 0.1294, the radius below 1 at
// the load nodes 0.5 and 1.0 and above it between them. The review's I_c 0.01492 did that under the E7 couple rule
// (1.0044 near s = 0.6); under the couple's share (brief M4-E16) its radius rises monotonically to 0.99883 at the tip
// node, so I_c is re-chosen on the test's own recurrence (pivot_step): at I_c 0.035 the radius is 0.99793 at 0.5 and
// 0.99924 at 1.0, its peak 1.0069 near s = 0.632 (a scan of I_c in steps of 0.005: from 0.025 to 0.035 both nodes stay
// below 1 with the peak above it, 0.040 puts the node 0.5 at 1.000001). The test asserts the same three facts.
TEST_CASE("carried moment channel: a couple near an interior station on a two-segment member, against the test's own "
          "recurrence", "[ENG-052]") {
    // Brief M4-E16b. The lag's moment rows follow the couple's station share (member_loads.hpp, Moment channel): on
    // the two-segment rig (two_segment_step) a carried inertia whose foot lies 0.05 L either side of the interior
    // station X_1 = l = L / 2 gives the engine's published radius (no damping: the undamped one) against the test's
    // own linear step built from the station share, 1e-9. The carried inertia, 2 kg m^2 on the 0.1 kg m^2 parent, makes
    // the moment channel the larger part of the lag, so the share decides the radius: the E7 share (the force's lever
    // weights, 0.6 and 0.4 of the turn rows at 0.45 L, 0.2 and 0.8 at 0.55 L, against the station share's 0.9 on
    // segment 0 at 0.45 L and 0.9 and 0.1 at 0.55 L) is printed beside it and must differ by more than the tolerance.
    for (const double s : {0.45, 0.55}) {
        CAPTURE(s);
        PivotRig rig;
        rig.segments = 2;
        rig.loads.front().offset = s;
        rig.loads.front().inertia = 2.0;
        const PivotModel model = pivot_model(rig);
        const double radius = pivot_radius(two_segment_step(rig, model, s, true), step);
        const double biased = pivot_radius(two_segment_step(rig, model, s, false), step);
        MultibodyProvider provider(model.model, unrefused());
        State state = pivot_start(provider, rig, model);
        const CarriedLoadOutput c = first_step(provider, state);
        std::printf("two-segment moment channel at s = %.2f: radius engine %.12f, own step %.12f, E7 share %.12f\n", s,
                    c.lag_factor, radius, biased);
        CHECK(std::abs(c.lag_factor - radius) <= 1e-9);
        CHECK(std::abs(biased - radius) > 1e-6);
    }
}

PivotRig between_nodes_rig(CarriedKind kind) {
    PivotRig rig;
    rig.parent_inertia = 0.001573;
    PivotLoad& load = rig.loads.front();
    load.mass = 0.1294;
    load.inertia = 0.035;
    load.offset = 0.5;
    load.kind = kind;
    if (kind == CarriedKind::Prismatic) {
        load.lower = 0.5;
        load.upper = 1.0;
    }
    return rig;
}

struct GridPeak {
    double position = 0.0;
    double radius = 0.0;
};

// The test's own maximum over [low, high] on a uniform grid of 10 000 points.
GridPeak grid_peak(const PivotRig& rig, const PivotModel& model, double low, double high) {
    GridPeak out;
    for (int j = 0; j < 10000; ++j) {
        const double s = low + ((high - low) * j / 9999.0);
        const double radius = pivot_radius(pivot_step(rig, model, {s}), step);
        if (radius > out.radius) {
            out.radius = radius;
            out.position = s;
        }
    }
    return out;
}

}  // namespace

TEST_CASE("carried travel: a turning parent unstable between load nodes is found by the search and refused",
          "[ENG-052]") {
    // Item 2 of the review: the nodes alone (0.5, 1.0) would accept this carriage. The search (16 uniform samples per
    // node interval, then golden-section refinement to 1e-6 L) finds the peak: the engine's worst s within 2e-4 of the
    // test's own grid maximum (the grid's spacing 5e-5 plus the flat top: the radius is quadratic about its peak, so
    // round-off in the eigenvalues moves the arg max by about sqrt(1e-12 / curvature)) and its radius within 1e-9 of
    // the test's recurrence at the engine's s, and not below the grid's maximum by more than 1e-9. The evaluation
    // count stays within search_bound (one node interval here).
    const PivotRig rig = between_nodes_rig(CarriedKind::Prismatic);
    const PivotModel model = pivot_model(rig);
    const GridPeak peak = grid_peak(rig, model, 0.5, 1.0);
    const double at_nodes = std::max(pivot_radius(pivot_step(rig, model, {0.5}), step),
                                     pivot_radius(pivot_step(rig, model, {1.0}), step));
    MultibodyProvider provider(model.model, unrefused());
    State state = pivot_start(provider, rig, model);
    const CarriedLoadOutput c = first_step(provider, state);
    const long bound = search_bound({0.0, 0.5, 1.0}, 0.5, 1.0, 1.0);
    std::printf("carried between nodes: nodes' radius %.9f; grid peak %.9f at s = %.6f; engine %.9f at s = %.6f "
                "after %ld evaluations (bound %ld)\n",
                at_nodes, peak.radius, peak.position, c.travel.radius, c.travel.position,
                static_cast<long>(c.travel.samples), bound);
    CHECK(at_nodes < 1.0);
    CHECK(peak.radius > 1.0);
    CHECK(std::abs(c.travel.position - peak.position) <= 2e-4);
    CHECK(std::abs(c.travel.radius - pivot_radius(pivot_step(rig, model, {c.travel.position}), step)) <= 1e-9);
    CHECK(c.travel.radius >= peak.radius - 1e-9);
    CHECK(c.travel.samples <= bound);

    MultibodyProvider checked(model.model);
    State fresh = pivot_start(checked, rig, model);
    try {
        static_cast<void>(first_step(checked, fresh));
        FAIL("accepted");
    } catch (const InvalidModelError& error) {
        CAPTURE(error.cause());
        const Refusal refusal = parse_refusal(error.cause());
        CHECK(refusal.body == 2);
        CHECK(std::abs(refusal.position - peak.position) <= 2e-4);
        CHECK(refusal.radius > 1.0);
    }
}

TEST_CASE("carried travel: a planar carried joint is searched over the whole span", "[ENG-052]") {
    // Item 3 of the review: a joint other than a prismatic that moves the foot (here planar in the member's x-z plane:
    // its slide along x moves the foot, its turn about y and slide along z do not touch the bending plane) is searched
    // over [0, L]: the worst radius at least the test's grid maximum over [0, 1] less 1e-9, its s within 2e-4 of it.
    const PivotRig rig = between_nodes_rig(CarriedKind::Planar);
    const PivotModel model = pivot_model(rig);
    const GridPeak peak = grid_peak(rig, model, 0.0, 1.0);
    MultibodyProvider provider(model.model, unrefused());
    State state = pivot_start(provider, rig, model);
    const CarriedLoadOutput c = first_step(provider, state);
    std::printf("carried planar: grid peak %.9f at s = %.6f; engine %.9f at s = %.6f after %ld evaluations\n",
                peak.radius, peak.position, c.travel.radius, c.travel.position, static_cast<long>(c.travel.samples));
    CHECK(c.travel.samples > 1);
    CHECK(c.travel.samples <= search_bound({0.0, 0.5, 1.0}, 0.0, 1.0, 1.0));
    CHECK(c.travel.radius >= peak.radius - 1e-9);
    CHECK(std::abs(c.travel.position - peak.position) <= 2e-4);
}

TEST_CASE("carried travel: two carriages are searched one at a time, the other at its load position", "[ENG-052]") {
    // Item 6 of the review: the combination rule. Two prismatic carriages on the pivot, each limited to [0.5, 1.0],
    // starting at 0.6 and 0.9, the first with the between-nodes rig's mass and inertia, so its worst s is interior
    // (away from the nodes 0.5 and 1.0 by more than 1e-3): the independent search is exercised between nodes. The load radius against the test's recurrence with both at their starts, and each
    // joint's worst radius against the recurrence at its own worst s with the other at its start: 1e-9.
    PivotRig rig;
    rig.parent_inertia = 0.001573;
    rig.loads = {PivotLoad{0.1294, 0.035, 0.6, CarriedKind::Prismatic, 0.5, 1.0},
                 PivotLoad{0.02, 0.001, 0.9, CarriedKind::Prismatic, 0.5, 1.0}};
    const PivotModel model = pivot_model(rig);
    MultibodyProvider provider(model.model, unrefused());
    State state = pivot_start(provider, rig, model);
    SemiImplicitEuler integrator(StepConfig{step});
    static_cast<void>(provider.step(integrator, state));
    const auto& carried = provider.outputs().carried;
    REQUIRE(carried.size() == 2);
    const double load = pivot_radius(pivot_step(rig, model, {0.6, 0.9}), step);
    const double first = pivot_radius(pivot_step(rig, model, {carried[0].travel.position, 0.9}), step);
    const double second = pivot_radius(pivot_step(rig, model, {0.6, carried[1].travel.position}), step);
    std::printf("carried two carriages: load %.12f (engine %.12f); first %.12f at %.6f (engine %.12f); second %.12f "
                "at %.6f (engine %.12f)\n",
                load, carried[0].lag_factor, first, carried[0].travel.position, carried[0].travel.radius, second,
                carried[1].travel.position, carried[1].travel.radius);
    CHECK(std::abs(carried[0].lag_factor - load) <= 1e-9);
    CHECK(std::abs(carried[0].travel.radius - first) <= 1e-9);
    CHECK(std::abs(carried[1].travel.radius - second) <= 1e-9);
    CHECK(carried[0].travel.position > 0.501);
    CHECK(carried[0].travel.position < 0.999);
}

TEST_CASE("carried travel: free and translation carried joints are searched over the whole span", "[ENG-052]") {
    // Item 3 of the re-review: a Free and a Translation carried joint move the foot by their own translation, so their
    // range is the whole span [0, L], searched like the planar's: at least the ends, the hinge node and 16 samples in
    // each of the two node intervals, at most search_bound. The Translation joint keeps the body's turn tied to the
    // parent's, so its moment channel is live on the between-nodes rig: the worst s against the test's own grid
    // maximum over [0, 1] (radius not below it by more than 1e-9, s within 2e-4), away from the load position 0.8. The
    // Free joint transmits neither force nor moment (its body is free relative to the parent), so its lag is zero to
    // round-off and the radius is backward Euler's at every s: its worst s is not asserted, only the search's range.
    for (const CarriedKind kind : {CarriedKind::Free, CarriedKind::Translation}) {
        PivotRig rig = between_nodes_rig(kind);
        rig.loads.front().offset = 0.8;
        const PivotModel model = pivot_model(rig);
        MultibodyProvider provider(model.model, unrefused());
        State state = pivot_start(provider, rig, model);
        const CarriedLoadOutput c = first_step(provider, state);
        CAPTURE(static_cast<int>(kind), c.travel.samples, c.travel.radius);
        CHECK(c.travel.samples > 2 + (2 * 16));
        CHECK(c.travel.samples <= search_bound({0.0, 0.5, 1.0}, 0.0, 1.0, 1.0));
        CHECK(c.travel.position >= 0.0);
        CHECK(c.travel.position <= 1.0);
        if (kind == CarriedKind::Translation) {
            const GridPeak peak = grid_peak(rig, model, 0.0, 1.0);
            std::printf("carried translation: grid peak %.9f at s = %.6f; engine %.9f at s = %.6f\n", peak.radius,
                        peak.position, c.travel.radius, c.travel.position);
            CHECK(c.travel.radius >= peak.radius - 1e-9);
            CHECK(std::abs(c.travel.position - peak.position) <= 2e-4);
            CHECK(std::abs(c.travel.position - 0.8) > 1e-3);
        } else {
            CHECK(c.travel.radius < 1.0);
        }
    }
}

TEST_CASE("carried travel: a foot that cannot move along the member keeps the start's decision; a prismatic's limits "
          "set the samples",
          "[ENG-052]") {
    // Oracle 5. A prismatic axis across the member (z) and a revolute carried joint do not move the foot point: the
    // travel record is the start's, one sample. A prismatic along the member limited to [0.2, 0.7] m is searched over
    // that interval: its ends, the four load nodes inside (0.3125, 0.4375, 0.5625, 0.6875) and the search between
    // (at most search_bound evaluations).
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
    CHECK(c.travel.samples > 7);
    CHECK(c.travel.samples <= search_bound(pinned_nodes(), 0.2, 0.7, 1.0));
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
    // over 1000 steps repeat themselves bit for bit (asserted). No hash is pinned: the state bits differ between
    // compilers and platforms. The identity with the commit before rests on: the step's code is untouched (the diff
    // is confined to check_carried_stability, its helpers, two fields copied into the published record, and
    // compute_travel_floor's interval now read through foot_travel, the same expressions in the same order, so the
    // floor reads the same bits); the three hashes printed here were recorded on Linux x86-64 (GCC, debug preset)
    // with the engine sources of a122a41 and of 96dd405: 158f75e68481a32c, 2a2a77e4f7e220e6, 1aa5a2f0e045536e on
    // both; and the suite's baseline archives stay byte-identical on CI. Brief M4-E16 (the couple's share) changes the
    // step where a carried couple is not zero: (a) and (b) carry none (the carriage's com on its origin, no load along
    // the member) and keep their hashes; (c)'s swinging pendulum loads the trolley along the member at its 0.05 m
    // offset, a couple, so its stream changes (4a99b03585e81ab2 on the same platform from E16 on).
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
