#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <Eigen/LU>
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cmath>
#include <complex>
#include <numbers>
#include <vector>

#include "beam_helpers.hpp"
#include "energy_helpers.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/lumped_beam.hpp"
#include "mechsim/engine/multibody_provider.hpp"
#include "multibody_fixtures.hpp"
#include "rope_helpers.hpp"

using mechsim::engine::add_lumped_beam;
using mechsim::engine::BeamEnds;
using mechsim::engine::Body;
using mechsim::engine::ConstraintType;
using mechsim::engine::DynamicsTerms;
using mechsim::engine::GeneralizedAlpha;
using mechsim::engine::GeneralizedAlphaParameters;
using mechsim::engine::Integrator;
using mechsim::engine::IntegratorScheme;
using mechsim::engine::JointType;
using mechsim::engine::LoopConstraint;
using mechsim::engine::LumpedBeam;
using mechsim::engine::MultibodyModel;
using mechsim::engine::MultibodyProvider;
using mechsim::engine::SemiImplicitEuler;
using mechsim::engine::State;
using mechsim::engine::StepConfig;
using mechsim::engine::test::four_bar_closure;
using mechsim::engine::test::four_bar_model;
using mechsim::engine::test::mechanical_energy;
using mechsim::engine::test::standard_gravity;

// Reference oracles of the second-order tier (ENG-055, ADR 0017, brief M4-E12a), h = 1 ms, rho_inf 0.5.
// Tolerances: docs/spec/eng.md, Second-order tier. Each test prints the closed-form target and the measured value.

namespace {

constexpr double h = StepConfig::default_step_s;

StepConfig tier_config(double step = h) {
    StepConfig config;
    config.h = step;
    config.scheme = IntegratorScheme::GeneralizedAlpha;
    return config;
}

MultibodyModel oscillator(double omega) {
    MultibodyModel model;
    model.gravity = Eigen::Vector3d::Zero();
    Body body;
    body.name = "mass";
    body.joint.type = JointType::Prismatic;
    body.joint.axis = Eigen::Vector3d::UnitX();
    body.mass = 1.0;
    body.inertia = 1e-3 * Eigen::Matrix3d::Identity();
    body.joint.stiffness = Eigen::VectorXd::Constant(1, omega * omega);
    model.bodies.push_back(body);
    return model;
}

// The scheme's amplification matrix on u'' = -omega^2 u, unit mass, state (u, v / omega, a / omega^2), built from
// the update equations (ADR 0017, Smooth solve): u_p = u + h v + (h^2 / 2) a, v_p = v + h a,
// r = (1 - af)(a + omega^2 u_p) + af (a + omega^2 u), S = (1 - am) + (1 - af) beta h^2 omega^2, da = -r / S,
// u' = u_p + beta h^2 da, v' = v_p + gamma h da, a' = a + da. In the scaled state x = omega h appears alone.
Eigen::Matrix3d amplification(double x, const GeneralizedAlphaParameters& p) {
    Eigen::Matrix3d out;
    for (int column = 0; column < 3; ++column) {
        const Eigen::Vector3d z = Eigen::Vector3d::Unit(column);
        const double u = z[0];
        const double v = z[1];
        const double a = z[2];
        const double up = u + x * v + 0.5 * x * x * a;
        const double vp = v + x * a;
        const double r = (1.0 - p.alpha_f) * (a + up) + p.alpha_f * (a + u);
        const double s = (1.0 - p.alpha_m) + (1.0 - p.alpha_f) * p.beta * x * x;
        const double da = -r / s;
        out.col(column) = Eigen::Vector3d(up + p.beta * x * x * da, vp + p.gamma * x * da, a + da);
    }
    return out;
}

struct Principal {
    double kept = 0.0;       // amplitude kept per period, |lambda|^(2 pi / theta)
    double ratio = 0.0;      // frequency ratio theta / x
    double radius = 0.0;     // spectral radius, max |eigenvalue|
};

Principal principal(const Eigen::Matrix3d& a, double x) {
    const Eigen::EigenSolver<Eigen::Matrix3d> solver(a);
    Principal out;
    for (Eigen::Index k = 0; k < 3; ++k) {
        const std::complex<double> lambda = solver.eigenvalues()[k];
        out.radius = std::max(out.radius, std::abs(lambda));
        if (lambda.imag() > 0.0) {
            const double theta = std::arg(lambda);
            out.kept = std::pow(std::abs(lambda), 2.0 * std::numbers::pi / theta);
            out.ratio = theta / x;
        }
    }
    return out;
}

// The engine's own matrix: (u, v / omega, a / omega^2) after steps 1, 2, 3 from a displaced start and 1, 2 from a
// moving start (the start rule puts z_0 on a plane, so z_1 and z_2 of one run give the third direction); then
// A_e = Z_2 Z_1^-1 with Z_1 = [z_1, z_1', z_2], Z_2 = [z_2, z_2', z_3].
Eigen::Matrix3d engine_amplification(double x) {
    const double omega = x / h;
    const MultibodyModel model = oscillator(omega);
    std::vector<Eigen::Vector3d> displaced;
    std::vector<Eigen::Vector3d> moving;
    for (int run = 0; run < 2; ++run) {
        MultibodyProvider provider(model);
        GeneralizedAlpha integrator(tier_config());
        State state{Eigen::VectorXd::Constant(1, 1.0 - run), Eigen::VectorXd::Constant(1, omega * run), 0.0};
        for (int n = 0; n < 3; ++n) {
            provider.step(integrator, state);
            const Eigen::Vector3d z(state.q[0], state.v[0] / omega, integrator.acceleration()[0] / (omega * omega));
            if (run == 0) {
                displaced.push_back(z);
            } else {
                moving.push_back(z);
            }
        }
    }
    Eigen::Matrix3d before;
    Eigen::Matrix3d after;
    before << displaced[0], moving[0], displaced[1];
    after << displaced[1], moving[1], displaced[2];
    return after * before.fullPivLu().inverse();
}

// The engine's principal pair, measured where the 3 x 3 extraction is ill-conditioned (small x: the spurious root,
// -3.7e-6 at x = 0.01, slaves a to u within a step, so z_1 and z_2 of one run are nearly parallel): after 20 steps
// the spurious part is below |mu|^20 (1e-27 at x = 1.30, where |mu| = 0.044) of the principal one, and the map on
// (u, v / omega) is the 2 x 2 B = U_21 U_20^-1, U_n = [run 1, run 2] at step n, whose eigenvalues are the pair.
Principal engine_principal(double x) {
    const double omega = x / h;
    const MultibodyModel model = oscillator(omega);
    Eigen::Matrix2d before;
    Eigen::Matrix2d after;
    for (int run = 0; run < 2; ++run) {
        MultibodyProvider provider(model);
        GeneralizedAlpha integrator(tier_config());
        State state{Eigen::VectorXd::Constant(1, 1.0 - run), Eigen::VectorXd::Constant(1, omega * run), 0.0};
        for (int n = 0; n < 21; ++n) {
            provider.step(integrator, state);
            if (n == 19) {
                before.col(run) = Eigen::Vector2d(state.q[0], state.v[0] / omega);
            }
        }
        after.col(run) = Eigen::Vector2d(state.q[0], state.v[0] / omega);
    }
    const Eigen::Matrix2d map = after * before.inverse();
    const Eigen::EigenSolver<Eigen::Matrix2d> solver(map);
    Principal out;
    for (Eigen::Index k = 0; k < 2; ++k) {
        const std::complex<double> lambda = solver.eigenvalues()[k];
        out.radius = std::max(out.radius, std::abs(lambda));
        if (lambda.imag() > 0.0) {
            const double theta = std::arg(lambda);
            out.kept = std::pow(std::abs(lambda), 2.0 * std::numbers::pi / theta);
            out.ratio = theta / x;
        }
    }
    return out;
}

struct Crossings {
    std::vector<double> times;   // upward zero crossings of the signal, linear interpolation, s
    std::vector<double> signal;  // the signal at every step, index n at time n h (n = 0 the start)
};

double parabolic_peak(const std::vector<double>& s, std::size_t k) {
    const double curvature = s[k + 1] - 2.0 * s[k] + s[k - 1];
    const double slope = s[k + 1] - s[k - 1];
    return s[k] - slope * slope / (8.0 * curvature);
}

// The largest sample in [from, to] (times), refined by the parabola through it and its neighbours.
double peak_between(const std::vector<double>& signal, double step, double from, double to) {
    auto first = static_cast<std::size_t>(std::max(1.0, std::floor(from / step)));
    const auto last = static_cast<std::size_t>(std::min(static_cast<double>(signal.size() - 2), std::ceil(to / step)));
    std::size_t best = first;
    for (std::size_t k = first; k <= last; ++k) {
        if (signal[k] > signal[best]) {
            best = k;
        }
    }
    return parabolic_peak(signal, best);
}

template <typename Signal>
Crossings record(MultibodyProvider& provider, Integrator& integrator, State& state, int steps, Signal signal) {
    Crossings out;
    const double step = integrator.config().h;
    out.signal.push_back(signal(state));
    for (int n = 1; n <= steps; ++n) {
        provider.step(integrator, state);
        const double now = signal(state);
        const double previous = out.signal.back();
        if (previous < 0.0 && now >= 0.0) {
            out.times.push_back(step * (n - 1 - previous / (now - previous)));
        }
        out.signal.push_back(now);
    }
    return out;
}

// Amplitude-corrected pendulum period T = 2 pi sqrt(I / (m g d)) (1 + theta^2 / 16 + 11 theta^4 / 3072); the next
// term, 173 theta^6 / 737280, is 1.5e-13 at 0.02 rad and 2.3e-10 at 0.1 rad, below every tolerance here.
double pendulum_period(double inertia_over_mgd, double theta) {
    const double t2 = theta * theta;
    return 2.0 * std::numbers::pi * std::sqrt(inertia_over_mgd) * (1.0 + t2 / 16.0 + 11.0 * t2 * t2 / 3072.0);
}

// Upward crossings at 3T/4, 7T/4, ...: 21 of them span 20 periods.
void check_pendulum(const Crossings& run, double period, double theta0, double step, double adr_period,
                    double adr_amplitude, const char* name) {
    REQUIRE(run.times.size() >= 21);
    const double measured = (run.times[20] - run.times[0]) / 20.0;
    const double peak = peak_between(run.signal, step, 19.75 * measured, 20.25 * measured);
    const double period_error = measured / period - 1.0;
    const double amplitude_error = peak / theta0 - 1.0;
    WARN(name << ": period target " << period << " s, measured " << measured << " s, error " << period_error
              << " (ADR " << adr_period << "); amplitude after 20 periods target " << theta0 << ", measured " << peak
              << ", error " << amplitude_error << " (ADR " << adr_amplitude << ")");
    CHECK(std::abs(period_error) <= 1e-4);
    CHECK(std::abs(amplitude_error) <= 1e-4);
}

// Four-bar of oracles 5 and 11 (the ADR's form, a double pendulum with Coriolis terms closed by a third link):
// crank 0.5 m, coupler 0.5 m, rocker 0.5 m, pivots 0.3 m apart, uniform rods of 1 kg/m, hanging under gravity
// along -y on the mirrored branch q(phi) = -closure(-phi), released from rest at crank angle -pi/2 + 1 rad.
// (The crank-rocker fixture, 0.1/0.4/0.3/0.4 m from 0.5 rad, never rises above E_0 at 1, 0.5 or 0.25 ms; its
// largest abs(E - E_0) falls by 5.7 and 5.1 per halving, the resolved modes' third-order loss mixed in.)
mechsim::engine::test::FourBar swing_bar() { return mechsim::engine::test::FourBar{0.5, 0.5, 0.5, 0.3, 1.0}; }

constexpr double swing_start = 1.0;  // rad from hanging

Eigen::Vector3d hanging_closure(double crank_angle) {
    return -four_bar_closure(swing_bar(), -crank_angle);
}

struct FourBarRun {
    double largest_rise = 0.0;     // J
    double rise_first_10 = 0.0;    // J, over the first 10 periods
    double error_10s = 0.0;        // J, largest abs(E - E_0) over the first 10 s
    double rise_10s = 0.0;         // J, largest rise over the first 10 s
    double largest_drift = 0.0;    // m
};

FourBarRun run_four_bar(double step, double duration, double period) {
    const MultibodyModel model = four_bar_model(swing_bar(), Eigen::Vector3d(0.0, -standard_gravity, 0.0));
    MultibodyProvider provider(model);
    GeneralizedAlpha integrator(tier_config(step));
    State state{hanging_closure(-std::numbers::pi / 2.0 + swing_start), Eigen::VectorXd::Zero(3), 0.0};
    const double e0 = mechanical_energy(provider, state);
    FourBarRun out;
    const auto steps = static_cast<long>(std::llround(duration / step));
    for (long n = 0; n < steps; ++n) {
        const mechsim::engine::StepHealth health = provider.step(integrator, state);
        out.largest_drift = std::max(out.largest_drift, health.max_constraint_drift);
        const double change = mechanical_energy(provider, state) - e0;
        out.largest_rise = std::max(out.largest_rise, change);
        if (state.t <= 10.0 + 0.5 * step) {
            out.error_10s = std::max(out.error_10s, std::abs(change));
            out.rise_10s = out.largest_rise;
        }
        if (state.t <= 10.0 * period) {
            out.rise_first_10 = out.largest_rise;
        }
    }
    return out;
}

struct FourBarScale {
    double omega = 0.0;  // small-oscillation frequency about the hanging equilibrium, rad/s
    double swing = 0.0;  // E(start) - E(equilibrium), J
};

// omega^2 = V''(phi_eq) / (N^T H N), N = dq/dphi on the closure, by central differences (delta 1e-3: relative
// error delta^2 V'''' / (12 V'') ~ 1e-7); the equilibrium from the engine's static start (ENG-054).
FourBarScale four_bar_scale() {
    const MultibodyModel model = four_bar_model(swing_bar(), Eigen::Vector3d(0.0, -standard_gravity, 0.0));
    MultibodyProvider provider(model);
    const State start{hanging_closure(-std::numbers::pi / 2.0 + swing_start), Eigen::VectorXd::Zero(3), 0.0};
    State rest = start;
    static_cast<void>(provider.static_start(rest));
    const double phi = rest.q[0];
    const double delta = 1e-3;
    const auto potential = [&](double angle) {
        return mechanical_energy(provider, State{hanging_closure(angle), Eigen::VectorXd::Zero(3), 0.0});
    };
    const double curvature = (potential(phi + delta) - 2.0 * potential(phi) + potential(phi - delta)) / (delta * delta);
    const Eigen::Vector3d n = (hanging_closure(phi + delta) - hanging_closure(phi - delta)) / (2.0 * delta);
    DynamicsTerms terms;
    provider.evaluate(0.0, hanging_closure(phi), Eigen::VectorXd::Zero(3), terms);
    const double inertia = n.dot(terms.mass.selfadjointView<Eigen::Lower>() * n);
    FourBarScale out;
    out.omega = std::sqrt(curvature / inertia);
    out.swing = mechanical_energy(provider, start) - mechanical_energy(provider, rest);
    return out;
}

// Equal point masses m at the ends of two massless links L (com (0, -L, 0), zero inertia), gravity -y.
MultibodyModel double_pendulum(double length, double mass) {
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, -standard_gravity, 0.0);
    for (int b = 0; b < 2; ++b) {
        Body body;
        body.name = "link";
        body.parent = b - 1;
        body.joint.type = JointType::Revolute;
        body.joint.axis = Eigen::Vector3d::UnitZ();
        if (b == 1) {
            body.joint.position = Eigen::Vector3d(0.0, -length, 0.0);
        }
        body.mass = mass;
        body.com = Eigen::Vector3d(0.0, -length, 0.0);
        body.inertia = Eigen::Matrix3d::Zero();
        model.bodies.push_back(body);
    }
    return model;
}

}  // namespace

TEST_CASE("second_order: the linear oscillator's amplitude and frequency per period are the amplification matrix's",
          "[ENG-055][reference]") {
    // Oracles 1 and 2. The engine's matrix (measured from its own steps) against the matrix built from the update
    // equations: amplitude kept per period and frequency ratio of the principal eigenvalue within 1e-9. Leading
    // order (ADR 0017, Options; rho 0.5): loss pi ((1 - rho) / (1 + rho))^3 x^3 = (pi / 27) x^3 = 0.1164 x^3 and
    // period error (1/12 + 3 (1 - rho)^2 / (8 (1 + rho)^2)) x^2 = x^2 / 8; at x = 0.01 the next terms are O(x^2)
    // relative, 1e-4, so the coefficients hold to 1 percent. x = 1.30 keeps 0.877 per period (ADR, 0.002). At
    // x = 1e4 the spectral radius is rho_inf = 0.5 within 1e-3 (the next term is O(1 / x^2)).
    const GeneralizedAlphaParameters p = GeneralizedAlphaParameters::from_rho_inf(0.5);
    for (const double x : {0.01, 0.051, 0.2, 1.30}) {
        const Principal built = principal(amplification(x, p), x);
        const Principal engine = engine_principal(x);
        WARN("ENG-055 x = " << x << ": kept per period built " << built.kept << ", engine " << engine.kept
                            << "; frequency ratio built " << built.ratio << ", engine " << engine.ratio);
        CAPTURE(x, built.kept, engine.kept, built.ratio, engine.ratio);
        CHECK(std::abs(engine.kept - built.kept) <= 1e-9);
        CHECK(std::abs(engine.ratio - built.ratio) <= 1e-9);
        if (x == 0.01) {
            const double loss = (1.0 - engine.kept) / (x * x * x);
            const double period = (1.0 / engine.ratio - 1.0) / (x * x);
            WARN("ENG-055 x = 0.01: loss coefficient target " << std::numbers::pi / 27.0 << ", measured " << loss
                                                               << "; period coefficient target 0.125, measured "
                                                               << period);
            CHECK(std::abs(loss / (std::numbers::pi / 27.0) - 1.0) <= 0.01);
            CHECK(std::abs(period / 0.125 - 1.0) <= 0.01);
        }
        if (x == 1.30) {
            CHECK(std::abs(engine.kept - 0.877) <= 0.002);
        }
    }
    // x = 1e4: the brief's oracle 2 (0.5 within 1e-3) is not the scheme's: the matrix built from the update
    // equations has spectral radius 0.501683 there (the triple root at infinity splits slowly); the engine is held
    // to the built radius (1e-9) there, and at x = 1e6 to the ADR's stated limit, rho_inf within 1e-4 (built
    // 0.500078; the extraction's conditioning at k = 1e18 leaves 4e-8, so no 1e-9 comparison there).
    for (const double x : {1e4, 1e6}) {
        const Principal built = principal(amplification(x, p), x);
        const Principal engine = principal(engine_amplification(x), x);
        WARN("ENG-055 x = " << x << ": spectral radius target 0.5, built " << built.radius << ", engine "
                            << engine.radius);
        if (x == 1e4) {
            CHECK(std::abs(engine.radius - built.radius) <= 1e-9);
        } else {
            CHECK(std::abs(engine.radius - 0.5) <= 1e-4);
        }
    }
}

TEST_CASE("second_order: rigid pendulum on the tier: period, amplitude and energy over 20 periods", "[ENG-055][reference]") {
    // Oracle 3. Point mass 1 kg at L = 1 m (zero inertia about its centre), theta_0 = 0.02 rad from rest:
    // I / (m g d) = L / g. Period and amplitude after 20 periods within 1e-4 (ADR 1.23e-6, -6.4e-7); the energy
    // rise above E_0 at most (omega h)^2 of the swing energy m g L (1 - cos theta_0), omega = sqrt(g / L).
    const double length = 1.0;
    const double theta0 = 0.02;
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, -standard_gravity, 0.0);
    Body bob;
    bob.name = "bob";
    bob.joint.type = JointType::Revolute;
    bob.joint.axis = Eigen::Vector3d::UnitZ();
    bob.mass = 1.0;
    bob.com = Eigen::Vector3d(0.0, -length, 0.0);
    bob.inertia = Eigen::Matrix3d::Zero();
    model.bodies.push_back(bob);
    MultibodyProvider provider(model);
    GeneralizedAlpha integrator(tier_config());
    State state{Eigen::VectorXd::Constant(1, theta0), Eigen::VectorXd::Zero(1), 0.0};
    const double period = pendulum_period(length / standard_gravity, theta0);
    const double e0 = mechanical_energy(provider, state);
    const double swing = standard_gravity * length * (1.0 - std::cos(theta0));
    double rise = 0.0;
    const Crossings run = record(provider, integrator, state, static_cast<int>(std::ceil(21.0 * period / h)),
                                 [&](const State& s) {
                                     rise = std::max(rise, mechanical_energy(provider, s) - e0);
                                     return s.q[0];
                                 });
    check_pendulum(run, period, theta0, h, 1.23e-6, -6.4e-7, "ENG-055 rigid pendulum");
    const double omega_h = std::sqrt(standard_gravity / length) * h;
    WARN("ENG-055 rigid pendulum: energy rise " << rise / swing << " of the swing energy, bound " << omega_h * omega_h);
    CHECK(rise <= omega_h * omega_h * swing);
}

TEST_CASE("second_order: distance-row pendulum on the tier: period, amplitude, energy and drift over 20 periods",
          "[ENG-055][reference]") {
    // Oracle 4. The engine has no single distance row; the fixture is its equivalent with a point row: a bob
    // (mass 1 kg, centroidal inertia I_c = 1e-3 kg m^2, a 5 cm sphere's 2 m r^2 / 5) on a free planar joint, its
    // point (0, L, 0) held to a fixed anchor at the origin (2 active rows; the row normal to the plane is zero and
    // dropped). I_pivot = I_c + m L^2, so I / (m g d) = (I_c + m L^2) / (m g L). theta_0 = 0.1 rad from rest; the
    // series keeps theta^2 / 16 (6.25e-4) and 11 theta^4 / 3072 (3.6e-7). Tolerances: period and amplitude 1e-4
    // (ADR 1.24e-6, -6.5e-7), energy rise 1e-9 of the swing energy (ADR 4.8e-11), drift below 1e-6 m.
    const double length = 1.0;
    const double theta0 = 0.1;
    const double inertia = 1e-3;
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, -standard_gravity, 0.0);
    Body anchor;
    anchor.name = "anchor";
    anchor.joint.type = JointType::Fixed;
    model.bodies.push_back(anchor);
    Body bob;
    bob.name = "bob";
    bob.joint.type = JointType::Planar;
    bob.joint.axis = Eigen::Vector3d::UnitZ();
    bob.mass = 1.0;
    bob.inertia = inertia * Eigen::Matrix3d::Identity();
    model.bodies.push_back(bob);
    LoopConstraint row;
    row.type = ConstraintType::Point;
    row.body_a = 1;
    row.body_b = 0;
    row.point_a = Eigen::Vector3d(0.0, length, 0.0);
    model.constraints.push_back(row);
    MultibodyProvider provider(model);
    GeneralizedAlpha integrator(tier_config());
    // Planar coordinates for axis z: x along u = z cross e_x = e_y, y along w = z cross u = -e_x.
    const Eigen::Vector3d bob_at(length * std::sin(theta0), -length * std::cos(theta0), 0.0);
    State state{Eigen::Vector3d(bob_at.y(), -bob_at.x(), theta0), Eigen::VectorXd::Zero(3), 0.0};
    REQUIRE(provider.constraint_errors(state.q)[0].translational <= 1e-15);
    const double period = pendulum_period((inertia + length * length) / (standard_gravity * length), theta0);
    const double e0 = mechanical_energy(provider, state);
    const double swing = standard_gravity * length * (1.0 - std::cos(theta0));
    double rise = 0.0;
    double drift = 0.0;
    const Crossings run = record(provider, integrator, state, static_cast<int>(std::ceil(21.0 * period / h)),
                                 [&](const State& s) {
                                     rise = std::max(rise, mechanical_energy(provider, s) - e0);
                                     drift = std::max(drift, provider.constraint_errors(s.q)[0].translational);
                                     return s.q[2];
                                 });
    check_pendulum(run, period, theta0, h, 1.24e-6, -6.5e-7, "ENG-055 distance-row pendulum");
    WARN("ENG-055 distance-row pendulum: energy rise " << rise / swing << " of the swing energy (bound 1e-9, ADR "
                                                       << 4.8e-11 << "); drift " << drift << " m");
    CHECK(rise <= 1e-9 * swing);
    CHECK(drift < provider.config().drift_threshold_m);
}

TEST_CASE("second_order: four-bar on the tier: second-order energy error within the bias bound, no secular growth",
          "[ENG-055][reference]") {
    // Oracle 5. Fixture: swing_bar above. omega from four_bar_scale (the small-oscillation frequency, the fastest
    // bias mode of a one-DOF mechanism). Second order: the largest rise above E_0 over 10 s falls by 4 per halving
    // of h within 20 percent (ratios in [3.2, 4.8]); the rise is at most
    // (omega h)^2 of the swing energy (ADR 0017 energy oracle); at 1 ms the largest rise over 100 periods at most
    // twice that over the first 10; constraint drift below the 1e-6 m threshold.
    const FourBarScale scale = four_bar_scale();
    const double period = 2.0 * std::numbers::pi / scale.omega;
    const FourBarRun coarse = run_four_bar(h, 100.0 * period, period);
    const FourBarRun half = run_four_bar(h / 2.0, 10.0, period);
    const FourBarRun quarter = run_four_bar(h / 4.0, 10.0, period);
    const double bound = scale.omega * h * scale.omega * h * scale.swing;
    WARN("ENG-055 four-bar: omega " << scale.omega << " rad/s (period " << period << " s), swing " << scale.swing
                                    << " J; largest rise over 10 s at 1, 0.5, 0.25 ms: " << coarse.rise_10s << ", "
                                    << half.largest_rise << ", " << quarter.largest_rise
                                    << " J (ADR 1.6e-6, 4.0e-7, 1.0e-7 J on 0.143 J); largest abs(E - E_0) over 10 s: "
                                    << coarse.error_10s << ", " << half.error_10s << ", " << quarter.error_10s
                                    << " J; bound (omega h)^2 E_s " << bound << " J; over 100 periods " << coarse.largest_rise
                                    << " J, first 10 periods " << coarse.rise_first_10 << " J; drift " << coarse.largest_drift << " m");
    CHECK(coarse.rise_10s / half.largest_rise >= 3.2);
    CHECK(coarse.rise_10s / half.largest_rise <= 4.8);
    CHECK(half.largest_rise / quarter.largest_rise >= 3.2);
    CHECK(half.largest_rise / quarter.largest_rise <= 4.8);
    CHECK(coarse.largest_rise <= bound);
    CHECK(coarse.largest_rise <= 2.0 * coarse.rise_first_10);
    CHECK(coarse.largest_drift < 1e-6);
}

TEST_CASE("second_order: tree double pendulum on the tier: rise within the bias bound, no secular growth over 100 periods",
          "[ENG-055][reference]") {
    // Oracle 6. Equal point masses m and links L: linearised about hanging, absolute angles, M = m L^2 [[2, 1],
    // [1, 1]], K = m g L diag(2, 1); det(K - w^2 M) = 0 gives (2 - w^2 L / g)(1 - w^2 L / g) = (w^2 L / g)^2, so
    // w^2 = (2 +- sqrt 2) g / L. The bound uses the faster, omega = sqrt((2 + sqrt 2) g / L); the run covers 100
    // periods of the slower, 2 pi / sqrt((2 - sqrt 2) g / L). Swing energy: E_0 less the hanging rest's energy.
    const double length = 1.0;
    const MultibodyModel model = double_pendulum(length, 1.0);
    const double fast = std::sqrt((2.0 + std::numbers::sqrt2) * standard_gravity / length);
    const double slow_period = 2.0 * std::numbers::pi / std::sqrt((2.0 - std::numbers::sqrt2) * standard_gravity / length);
    // The starts are the ADR's in absolute link angles at the (0.3, 0.9) rad pose (its potential range,
    // m g L (2 (1 - cos 0.3) + 1 - cos 0.9) = 4.587 J at m = L = 1): at rest, and moving at (1, -2) rad/s, whose
    // kinetic energy m L^2 (2 w1^2 + w2^2 + 2 w1 w2 cos 0.6) / 2 = 1.349 J makes the 5.936 J range. The
    // engine's second coordinate is relative: q = (0.3, 0.6), v = (1, -3). Expected rises (reviewer's independent
    // script of the ADR's equations in the review of 9ac9e0d, relative coordinates, 1 ms): 9.168e-7 J
    // from rest, 1.690e-5 J moving, each the same over 100 periods as over 10; asserted within 5 percent.
    struct Start {
        Eigen::Vector2d q;
        Eigen::Vector2d v;
        double expected;
        const char* name;
    };
    for (const Start& start : {Start{Eigen::Vector2d(0.3, 0.6), Eigen::Vector2d::Zero(), 9.168e-7, "rest at (0.3, 0.9) rad"},
                               Start{Eigen::Vector2d(0.3, 0.6), Eigen::Vector2d(1.0, -3.0), 1.690e-5,
                                     "moving (1, -2) rad/s at (0.3, 0.9) rad"}}) {
        MultibodyProvider provider(model);
        GeneralizedAlpha integrator(tier_config());
        State state{start.q, start.v, 0.0};
        const double e0 = mechanical_energy(provider, state);
        const double swing = e0 - mechanical_energy(provider, State{Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero(), 0.0});
        double rise = 0.0;
        double first = 0.0;
        const auto steps = static_cast<long>(std::ceil(100.0 * slow_period / h));
        for (long n = 0; n < steps; ++n) {
            provider.step(integrator, state);
            rise = std::max(rise, mechanical_energy(provider, state) - e0);
            if (state.t <= 10.0 * slow_period) {
                first = rise;
            }
        }
        const double bound = fast * h * fast * h;
        WARN("ENG-055 double pendulum " << start.name << ": rise " << rise << " J = " << rise / swing
                                        << " of the swing energy " << swing << " J (bound " << bound
                                        << "), first 10 periods " << first << " J (expected " << start.expected
                                        << " J; ADR: 9.2e-7 J from rest, 1.7e-5 J moving, 10 s)");
        CHECK(rise <= bound * swing);
        CHECK(rise <= 2.0 * first);
        CHECK(std::abs(rise / start.expected - 1.0) <= 0.05);
    }
}

TEST_CASE("second_order: cantilever first mode on the tier: frequency and amplitude over 20 periods; backward Euler control",
          "[ENG-055][ENG-039][reference]") {
    // Oracle 7. ENG-039's rig (1 m steel bar, 10 mm square, 8 segments, no gravity, no node damping), started in the
    // lumped chain's own first mode (K phi = omega^2 H phi, phi^T H phi = 1) at eta_0 = 1e-4, eta = phi^T H q the
    // modal coordinate. x = omega h = 0.051. Tier: frequency within 1e-3 of the lumped omega (ADR 3.3e-4, the
    // scheme's x^2 / 8) and the peak of eta after 20 periods within 1e-3 of eta_0 (ADR 3.1e-4, 20 x 0.1164 x^3).
    // Control: backward Euler keeps (1 + x^2)^(-pi / atan x) = 0.852 per period (ADR 0017 Context); measured over
    // 5 periods from the peaks, within 1e-3 relative (the envelope's shift of the discrete peak is about
    // ((ln 0.852) / (2 pi))^2 / 2 = 3e-4).
    const mechsim::engine::BeamSpec spec = mechsim::engine::test::steel_bar(1.0, BeamEnds::Cantilever, 8);
    MultibodyModel model;
    model.gravity = Eigen::Vector3d::Zero();
    static_cast<void>(add_lumped_beam(model, spec));
    const MultibodyProvider shape(model);
    const mechsim::engine::test::FirstMode mode = mechsim::engine::test::lumped_first_mode(shape);
    const Eigen::VectorXd q0 = shape.neutral_positions();
    DynamicsTerms terms;
    shape.evaluate(0.0, q0, Eigen::VectorXd::Zero(shape.velocity_size()), terms);
    const Eigen::RowVectorXd projector = mode.shape.transpose() * terms.mass.selfadjointView<Eigen::Lower>();
    const double eta0 = 1e-4;
    const double x = mode.omega * h;
    const double period = 2.0 * std::numbers::pi / mode.omega;
    const auto modal = [&](const State& s) { return projector.dot(s.q - q0); };

    MultibodyProvider provider(model);
    GeneralizedAlpha integrator(tier_config());
    State state{q0 + eta0 * mode.shape, Eigen::VectorXd::Zero(shape.velocity_size()), 0.0};
    const Crossings run = record(provider, integrator, state, static_cast<int>(std::ceil(21.0 * period / h)), modal);
    REQUIRE(run.times.size() >= 21);
    const double measured_period = (run.times[20] - run.times[0]) / 20.0;
    const double frequency_error = period / measured_period - 1.0;
    const double peak = peak_between(run.signal, h, 19.75 * measured_period, 20.25 * measured_period);
    const double amplitude_error = peak / eta0 - 1.0;
    const Principal scheme = principal(amplification(x, GeneralizedAlphaParameters::from_rho_inf(0.5)), x);
    WARN("ENG-055 cantilever x = " << x << ": frequency target " << mode.omega << " rad/s, measured "
                                   << 2.0 * std::numbers::pi / measured_period << ", error " << frequency_error
                                   << " (scheme " << scheme.ratio - 1.0 << ", ADR -3.3e-4); amplitude after 20 "
                                   << "periods error " << amplitude_error << " (scheme "
                                   << std::pow(scheme.kept, 20.0) - 1.0 << ", ADR -3.1e-4)");
    CHECK(std::abs(frequency_error) <= 1e-3);
    CHECK(std::abs(amplitude_error) <= 1e-3);

    MultibodyProvider control(model);
    SemiImplicitEuler euler(StepConfig{});
    State euler_state{q0 + eta0 * mode.shape, Eigen::VectorXd::Zero(shape.velocity_size()), 0.0};
    const double euler_period = 2.0 * std::numbers::pi * h / std::atan(x);
    const Crossings damped =
        record(control, euler, euler_state, static_cast<int>(std::ceil(5.5 * euler_period / h)), modal);
    const double fifth = peak_between(damped.signal, h, 4.75 * euler_period, 5.25 * euler_period);
    const double kept = std::pow(fifth / eta0, 0.2);
    const double closed = std::pow(1.0 + x * x, -std::numbers::pi / std::atan(x));
    WARN("ENG-055 cantilever, backward Euler control: kept per period target " << closed << " (ADR 0.852), measured "
                                                                                << kept);
    CHECK(std::abs(kept / closed - 1.0) <= 1e-3);
}

namespace {

// Delegates to a MultibodyProvider of a smooth model and counts the evaluations the integrator asks for (the tier's
// force-only evaluation is the default hook, one evaluate).
class CountingProvider final : public mechsim::engine::DynamicsProvider {
public:
    explicit CountingProvider(const MultibodyModel& model) : inner_(model) {}
    [[nodiscard]] Eigen::Index position_size() const override { return inner_.position_size(); }
    [[nodiscard]] Eigen::Index velocity_size() const override { return inner_.velocity_size(); }
    void evaluate(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v, DynamicsTerms& terms) const override {
        ++evaluations;
        inner_.evaluate(t, q, v, terms);
    }
    [[nodiscard]] Eigen::VectorXd integrate_positions(const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                                      double step) const override {
        return inner_.integrate_positions(q, v, step);
    }
    mutable long evaluations = 0;

private:
    MultibodyProvider inner_;
};

}  // namespace

TEST_CASE("second_order: cost per step of the tier against the default tier", "[ENG-055][reference]") {
    // Asserted: evaluations per step, deterministic: the default tier one evaluate, the tier two (the full evaluate
    // at the start and the force-only evaluation at the predictor), the start step included (its a_0 reuses the
    // start's evaluation). Wall time per step is printed for the report and P2 only, never asserted (it is the
    // build's and the machine's, not the scheme's).
    {
        MultibodyModel spring;
        spring.gravity = Eigen::Vector3d::Zero();
        Body mass;
        mass.name = "mass";
        mass.joint.type = JointType::Prismatic;
        mass.joint.axis = Eigen::Vector3d::UnitX();
        mass.mass = 1.0;
        mass.joint.stiffness = Eigen::VectorXd::Constant(1, 100.0);
        spring.bodies.push_back(mass);
        const CountingProvider euler_counted(spring);
        const CountingProvider tier_counted(spring);
        SemiImplicitEuler euler(StepConfig{});
        GeneralizedAlpha tier(tier_config());
        State a{Eigen::VectorXd::Constant(1, 0.1), Eigen::VectorXd::Zero(1), 0.0};
        State b = a;
        for (int n = 0; n < 100; ++n) {
            static_cast<void>(euler.step(euler_counted, a));
            static_cast<void>(tier.step(tier_counted, b));
        }
        WARN("ENG-055 cost: evaluations over 100 steps, backward Euler " << euler_counted.evaluations
                                                                         << ", generalized-alpha " << tier_counted.evaluations);
        CHECK(euler_counted.evaluations == 100);
        CHECK(tier_counted.evaluations == 200);
    }
    const auto time_run = [](MultibodyProvider& provider, Integrator& integrator, State state, int steps) {
        const auto begin = std::chrono::steady_clock::now();
        for (int n = 0; n < steps; ++n) {
            provider.step(integrator, state);
        }
        const std::chrono::duration<double> spent = std::chrono::steady_clock::now() - begin;
        return spent.count() / steps;
    };
    const MultibodyModel bar = four_bar_model(swing_bar(), Eigen::Vector3d(0.0, -standard_gravity, 0.0));
    const State bar_start{hanging_closure(-std::numbers::pi / 2.0 + swing_start), Eigen::VectorXd::Zero(3), 0.0};
    MultibodyModel beam;
    beam.gravity = Eigen::Vector3d::Zero();
    static_cast<void>(add_lumped_beam(beam, mechsim::engine::test::steel_bar(1.0, BeamEnds::Cantilever, 8)));
    const MultibodyProvider beam_shape(beam);
    Eigen::VectorXd bent = beam_shape.neutral_positions();
    bent.setConstant(1e-4);
    const State beam_start{bent, Eigen::VectorXd::Zero(beam_shape.velocity_size()), 0.0};
    const auto compare = [&](const char* name, const MultibodyModel& model, const State& start) {
        MultibodyProvider a(model);
        MultibodyProvider b(model);
        SemiImplicitEuler euler(StepConfig{});
        GeneralizedAlpha tier(tier_config());
        const double default_step = time_run(a, euler, start, 2000);
        const double tier_step = time_run(b, tier, start, 2000);
        WARN("ENG-055 cost, " << name << ": backward Euler " << default_step * 1e6 << " us/step, generalized-alpha "
                              << tier_step * 1e6 << " us/step, ratio " << tier_step / default_step);
    };
    compare("four-bar", bar, bar_start);
    compare("cantilever N = 8", beam, beam_start);
}

namespace {

// A free sphere (1 kg, 5 cm, isotropic inertia: omega stays constant) without gravity, spinning at omega about z
// and moving at speed u along body x: body-frame velocities (0, 0, omega, u, 0, 0).
MultibodyModel spinning_body() {
    MultibodyModel model;
    model.gravity = Eigen::Vector3d::Zero();
    Body body;
    body.name = "free";
    body.joint.type = JointType::Free;
    body.mass = 1.0;
    body.inertia = 0.4 * 0.05 * 0.05 * Eigen::Matrix3d::Identity();
    model.bodies.push_back(body);
    return model;
}

constexpr double spin = 10.0;
constexpr double drift_speed = 1.0;

State spinning_start(const MultibodyProvider& provider) {
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(6), 0.0};
    state.v << 0.0, 0.0, spin, drift_speed, 0.0, 0.0;
    return state;
}

State run_steps(const MultibodyModel& model, State state, Integrator& integrator, double duration) {
    MultibodyProvider provider(model);
    const long steps = std::lround(duration / integrator.config().h);
    for (long n = 0; n < steps; ++n) {
        provider.step(integrator, state);
    }
    return state;
}

}  // namespace

TEST_CASE("second_order: a free body's configuration on the tier: exact straight line, second-order rotation",
          "[ENG-055][reference]") {
    // Briefs M4-E12a2 (finding 1) and M4-E12b-fix (item 1). (a) Closed form: no force, so the world velocity R(t) v_b(t)
    // stays R_0 v_b0 and p(T) = p_0 + T (u, 0, 0); omega is constant (isotropic inertia), R(T) = exp(omega T). In the
    // step frame (integrator.hpp) the linear velocity w = R_n^T p' and F_w = B [(f - c) + M z] = 0 (the bias's
    // m omega x v_b is the transport term z cancels), so a = 0, w is constant and p_n + R_n h w is the exact step:
    // the error is rounding only (1000 to 8000 steps of 1e-3 m: below 1e-12 m). Before the step frame the body-twist
    // coordinates gave the scheme's h^2 error u omega^2 h^2 T sqrt((5 omega T / 24)^2 + (7 / 36)^2) = 2.092e-4 m at 1
    // ms (ratios 3.9989, 3.9994, 3.9997), and the default tier's first-order update 5.21e-3 m. (b) Order of the
    // rotation, which the step frame leaves in body rates: a torque-free asymmetric body (I = diag(1, 2, 3) 1e-2 kg m^2,
    // omega_0 (0.7, 1.5, -0.4) rad/s, moving at 1 m/s) over 2 s at h = 1, 0.5, 0.25, 0.125 ms: self-convergence of
    // R(T), the differences between successive halvings falling by 4 within 10 percent (the reviewer's frame.py:
    // 3.999), and its position a straight line to 1e-12 m.
    const MultibodyModel model = spinning_body();
    const MultibodyProvider shape(model);
    const double duration = 1.0;
    const Eigen::Vector3d exact(drift_speed * duration, 0.0, 0.0);
    for (const double step : {1e-3, 5e-4, 2.5e-4, 1.25e-4}) {
        GeneralizedAlpha integrator(tier_config(step));
        const State end = run_steps(model, spinning_start(shape), integrator, duration);
        const double error = (end.q.head<3>() - exact).norm();
        const Eigen::Quaterniond turn(end.q[3], end.q[4], end.q[5], end.q[6]);
        const Eigen::Quaterniond expected(Eigen::AngleAxisd(spin * duration, Eigen::Vector3d::UnitZ()));
        WARN("ENG-055 free body (omega " << spin << " rad/s, u " << drift_speed << " m/s, 1 s) at h " << step
                                         << " s: position error " << error << " m (body-twist form 2.092e-4 m at 1 ms)");
        CHECK(error <= 1e-12);
        CHECK(turn.angularDistance(expected) <= 1e-9);
    }
    MultibodyModel top;
    top.gravity = Eigen::Vector3d::Zero();
    Body body;
    body.name = "top";
    body.joint.type = JointType::Free;
    body.mass = 1.0;
    body.inertia = Eigen::Vector3d(1e-2, 2e-2, 3e-2).asDiagonal();
    top.bodies.push_back(body);
    const MultibodyProvider top_shape(top);
    std::vector<Eigen::Matrix3d> ends;
    std::vector<double> lines;
    for (const double step : {1e-3, 5e-4, 2.5e-4, 1.25e-4}) {
        State start{top_shape.neutral_positions(), Eigen::VectorXd::Zero(6), 0.0};
        start.v << 0.7, 1.5, -0.4, drift_speed, 0.0, 0.0;
        GeneralizedAlpha integrator(tier_config(step));
        const State end = run_steps(top, start, integrator, 2.0);
        ends.emplace_back(Eigen::Quaterniond(end.q[3], end.q[4], end.q[5], end.q[6]).toRotationMatrix());
        lines.push_back((end.q.head<3>() - Eigen::Vector3d(2.0 * drift_speed, 0.0, 0.0)).norm());
    }
    std::vector<double> differences;
    for (std::size_t k = 0; k + 1 < ends.size(); ++k) {
        differences.push_back((ends[k] - ends[k + 1]).norm());
    }
    WARN("ENG-055 free asymmetric body, 2 s: |R_h - R_h/2| " << differences[0] << ", " << differences[1] << ", "
                                                            << differences[2] << "; ratios "
                                                            << differences[0] / differences[1] << ", "
                                                            << differences[1] / differences[2] << "; straight-line error "
                                                            << *std::max_element(lines.begin(), lines.end()) << " m");
    CHECK(std::abs(differences[0] / differences[1] / 4.0 - 1.0) <= 0.1);
    CHECK(std::abs(differences[1] / differences[2] / 4.0 - 1.0) <= 0.1);
    CHECK(*std::max_element(lines.begin(), lines.end()) <= 1e-12);
}

TEST_CASE("second_order: a free spinning body's speed on the tier and on the default tier", "[ENG-055][ENG-003][reference]") {
    // Briefs M4-E12a2 (finding 1, for the record), M4-E12b-fix and M4-E15 (ENG-011). The default tier carries the
    // body-frame velocity to the end frame by the exact rotation, v_{n+1} = exp(-omega^ h) v_n force-free, so the speed
    // is constant to round-off, asserted within 1e-12 (before M4-E15 the explicit bias gave sqrt(1 + x^2) per step,
    // (1 + x^2)^(N / 2) = 1.0513 at 10 rad/s, 1 ms, 1 s). The tier carries the linear velocity in the step frame, where
    // it is constant (a = 0, test above), and v_{n+1} = B_e^T w with B_e orthogonal: |v_N| = |v_0| to rounding (1000
    // steps: asserted 1e-12). Before the step frame the tier's body-twist maps gave 1 - x^2 / 18 + N x^4 / 4 (-3.06e-6).
    const MultibodyModel model = spinning_body();
    const MultibodyProvider shape(model);
    const double duration = 1.0;
    GeneralizedAlpha tier(tier_config());
    const State tier_end = run_steps(model, spinning_start(shape), tier, duration);
    SemiImplicitEuler euler(StepConfig{});
    const State euler_end = run_steps(model, spinning_start(shape), euler, duration);
    const double tier_ratio = tier_end.v.tail<3>().norm() / drift_speed;
    const double euler_ratio = euler_end.v.tail<3>().norm() / drift_speed;
    WARN("ENG-055 free spinning body, 1 s at 1 ms: tier speed ratio less one " << tier_ratio - 1.0
                                                                                 << " (closed form 0), default tier "
                                                                                 << euler_ratio - 1.0 << " (exact: 0)");
    CHECK(std::abs(tier_ratio - 1.0) <= 1e-12);
    CHECK(std::abs(euler_ratio - 1.0) <= 1e-12);
}

TEST_CASE("second_order: distance-row pendulum with the bob on a free joint: period, amplitude, energy over 100 periods",
          "[ENG-055][reference]") {
    // Oracle 4 with the bob on a Free joint (body-frame velocities; payloads on ropes are Free bodies), held by the
    // same point row (three active rows). Same period and amplitude tolerances as the planar bob (1e-4). Energy:
    // the ADR's bias-driven bound, the rise at most (omega h)^2 of the swing energy, omega^2 = m g L / (I_c + m L^2)
    // ((omega h)^2 = 9.80e-6), and no secular growth: the largest rise over 100 periods at most twice that over the
    // first 10. Drift below 1e-6 m.
    const double length = 1.0;
    const double theta0 = 0.1;
    const double inertia = 1e-3;
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, -standard_gravity, 0.0);
    Body anchor;
    anchor.name = "anchor";
    anchor.joint.type = JointType::Fixed;
    model.bodies.push_back(anchor);
    Body bob;
    bob.name = "bob";
    bob.joint.type = JointType::Free;
    bob.mass = 1.0;
    bob.inertia = inertia * Eigen::Matrix3d::Identity();
    model.bodies.push_back(bob);
    LoopConstraint row;
    row.type = ConstraintType::Point;
    row.body_a = 1;
    row.body_b = 0;
    row.point_a = Eigen::Vector3d(0.0, length, 0.0);
    model.constraints.push_back(row);
    MultibodyProvider provider(model);
    GeneralizedAlpha integrator(tier_config());
    const Eigen::Quaterniond turn(Eigen::AngleAxisd(theta0, Eigen::Vector3d::UnitZ()));
    Eigen::VectorXd q0(7);
    q0 << length * std::sin(theta0), -length * std::cos(theta0), 0.0, turn.w(), turn.x(), turn.y(), turn.z();
    State state{q0, Eigen::VectorXd::Zero(6), 0.0};
    REQUIRE(provider.constraint_errors(state.q)[0].translational <= 1e-15);
    const double period = pendulum_period((inertia + length * length) / (standard_gravity * length), theta0);
    const double omega = std::sqrt(standard_gravity * length / (inertia + length * length));
    const double e0 = mechanical_energy(provider, state);
    const double swing = standard_gravity * length * (1.0 - std::cos(theta0));
    double rise = 0.0;
    double first = 0.0;
    double drift = 0.0;
    const Crossings run = record(provider, integrator, state, static_cast<int>(std::ceil(100.0 * period / h)),
                                 [&](const State& s) {
                                     rise = std::max(rise, mechanical_energy(provider, s) - e0);
                                     if (s.t <= 10.0 * period) {
                                         first = rise;
                                     }
                                     drift = std::max(drift, provider.constraint_errors(s.q)[0].translational);
                                     return std::atan2(s.q[0], -s.q[1]);
                                 });
    check_pendulum(run, period, theta0, h, 1.24e-6, -6.5e-7, "ENG-055 distance-row pendulum, free bob");
    const double bound = omega * h * omega * h;
    WARN("ENG-055 distance-row pendulum, free bob: energy rise " << rise / swing << " of the swing energy over 100 "
                                                                 << "periods, " << first / swing << " over the first 10 (bound "
                                                                 << bound << "); drift " << drift << " m");
    CHECK(rise <= bound * swing);
    CHECK(rise <= 2.0 * first);
    CHECK(drift < provider.config().drift_threshold_m);
}

// ===== Ropes on the tier (brief M4-E12b2 Part B) ==========================

namespace {

struct RopeSwing {
    std::vector<double> crossings;  // upward zero crossings of the bob's x, s
    std::vector<double> peaks;      // positive local maxima of the bob's x after the start, m
    int most_smooth_iterations = 0;
    long total_smooth_iterations = 0;
    int steps = 0;
    int cap = 0;
};

RopeSwing rope_swing(mechsim::engine::MultibodyProvider& provider, Integrator& integrator, State& state,
                     Eigen::Index bob, int steps) {
    RopeSwing out;
    out.cap = provider.unilateral_pass_cap();
    const double step = integrator.config().h;
    double previous = mechsim::engine::test::bob_x(provider, state, bob);
    double before_previous = previous;
    for (int n = 0; n < steps; ++n) {
        const double t0 = state.t;
        const mechsim::engine::StepHealth health = provider.step(integrator, state);
        out.most_smooth_iterations = std::max(out.most_smooth_iterations, health.smooth_iterations);
        out.total_smooth_iterations += health.smooth_iterations;
        ++out.steps;
        const double x = mechsim::engine::test::bob_x(provider, state, bob);
        if (previous < 0.0 && x >= 0.0) {
            out.crossings.push_back(t0 + step * previous / (previous - x));
        }
        if (n >= 2 && previous > 0.0 && previous > before_previous && previous >= x) {
            out.peaks.push_back(previous);
        }
        before_previous = previous;
        previous = x;
    }
    return out;
}

double swing_period(const RopeSwing& s) {
    return (s.crossings.back() - s.crossings.front()) / static_cast<double>(s.crossings.size() - 1);
}

RopeSwing tier_rope_swing(const mechsim::engine::test::RopePendulum& p, double step, double periods) {
    mechsim::engine::MultibodyProvider provider(p.model);
    StepConfig config;
    config.h = step;
    config.scheme = IntegratorScheme::GeneralizedAlpha;
    GeneralizedAlpha integrator(config);
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
    const double period = 2.0 * std::numbers::pi / mechsim::engine::test::pendulum_omega(p);
    return rope_swing(provider, integrator, state, p.bob, static_cast<int>(periods * period / step));
}

}  // namespace

TEST_CASE("second_order: ACC-037's rope pendulum on the tier at 1 ms keeps T_N and the amplitude over 20 periods",
          "[ENG-047][ENG-055][reference]") {
    // ADR 0017 reference oracle 5: m_r / M = 0.05, N = 4, 0.02 rad, the default tier's ACC-037 form at 1 ms (the
    // default tier needs 50 us: its swing loses pi omega h per period). Period within 0.1 percent of T_N = 2 pi
    // sqrt(I_N / (g S)) (rope_helpers.hpp; the tolerance is T_N's own straight-mode error, ADR 0016), amplitude after
    // 20 periods within 0.1 percent of L sin(theta0): the tier's swing at x = omega h = 3.1e-3 loses about 0.1164 x^3
    // per period (oracle 1) and runs x^2 / 8 slow, both far inside.
    const mechsim::engine::test::RopePendulum p = mechsim::engine::test::rope_pendulum(4, 1.0, 0.05, 0.02, 0.0);
    const RopeSwing s = tier_rope_swing(p, 1e-3, 20.5);
    REQUIRE(s.crossings.size() >= 20);
    REQUIRE(s.peaks.size() >= 20);
    const double closed_form = 2.0 * std::numbers::pi / mechsim::engine::test::pendulum_omega(p);
    const double initial = p.length * std::sin(0.02);
    std::printf("B2 tier rope pendulum at 1 ms: period %.9f s against T_N %.9f s (%.3e), amplitude after 20 periods "
                "%.9e m of %.9e m (%.3e)\n",
                swing_period(s), closed_form, swing_period(s) / closed_form - 1.0, s.peaks[19], initial,
                s.peaks[19] / initial - 1.0);
    std::printf("B2 tier rope pendulum at 1 ms: smooth iterations at most %d a step, %.2f a step on average over %d "
                "steps (cap %d)\n",
                s.most_smooth_iterations, static_cast<double>(s.total_smooth_iterations) / s.steps, s.steps, s.cap);
    CHECK(std::abs(swing_period(s) / closed_form - 1.0) <= 1e-3);
    CHECK(std::abs(s.peaks[19] / initial - 1.0) <= 1e-3);
}

TEST_CASE("second_order: the taut rope pendulum's period error falls by 4 per halving, leading term x^2 / 8",
          "[ENG-047][ENG-055][reference]") {
    // Generalized-alpha's relative period error per mode at rho_inf 0.5: (1/12 + 3 (1 - rho)^2 / (8 (1 + rho)^2)) x^2 =
    // (1/12 + 1/24) x^2 = x^2 / 8, x = omega h. The taut rope keeps the swing in the smooth class, so the measured
    // period P(h) = P_0 (1 + x^2 / 8 + O(x^4)): its differences fall by 4 per halving (asserted 3.5 to 4.5: the next
    // term is O(x^4), the crossing interpolation O(x^3 h)), and the Richardson estimate P_0 = P(h / 4) - (P(h / 2) -
    // P(h / 4)) / 3 gives the 1 ms error (P(1 ms) - P_0) / P_0 against x^2 / 8 within 10 percent.
    // Measured at ACC-037's rope mass (m_r / M = 0.05, as B2) and at a negligible one (1e-4): the order is asserted on
    // both, the x^2 / 8 coefficient on the near point mass, where the swing is the chain's one slow mode; at 0.05 the
    // coefficient is printed and reported (docs/spec/eng.md, U24: open).
    for (const double ratio : {0.05, 1e-4}) {
        const mechsim::engine::test::RopePendulum p = mechsim::engine::test::rope_pendulum(4, 1.0, ratio, 0.02, 0.0);
        std::vector<double> periods;
        for (const double step : {1e-3, 5e-4, 2.5e-4}) {
            const RopeSwing swing = tier_rope_swing(p, step, 5.5);
            std::printf("B3 m_r / M %g at h %g s: smooth iterations at most %d a step, %.2f a step on average\n", ratio,
                        step, swing.most_smooth_iterations,
                        static_cast<double>(swing.total_smooth_iterations) / swing.steps);
            periods.push_back(swing_period(swing));
        }
        const double first = periods[0] - periods[1];
        const double second = periods[1] - periods[2];
        const double limit = periods[2] - second / 3.0;
        const double x = 2.0 * std::numbers::pi / limit * 1e-3;
        const double leading = (periods[0] - limit) / limit;
        std::printf("B3 m_r / M %g: periods %.12f %.12f %.12f s, differences %.4e %.4e (ratio %.4f), 1 ms error %.4e "
                    "against x^2 / 8 = %.4e (%.4f)\n",
                    ratio, periods[0], periods[1], periods[2], first, second, first / second, leading, x * x / 8.0,
                    leading / (x * x / 8.0));
        CHECK(first / second >= 3.5);
        CHECK(first / second <= 4.5);
        if (ratio < 1e-3) {
            CHECK(std::abs(leading / (x * x / 8.0) - 1.0) <= 0.1);
        }
    }
}
