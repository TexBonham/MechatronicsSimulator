#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <complex>
#include <cstdio>
#include <memory>
#include <numbers>
#include <vector>

#include "mechsim/engine/engine_error.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/multibody_provider.hpp"
#include "mechsim/engine/transmission.hpp"

using namespace mechsim::engine;

// Second-order tier, E10's loss torque (ENG-056, ENG-055, ADR 0017 "E10's loss torque"; brief M4-E12b2 Part C).
// E10's own oracles (test_transmission_locking.cpp, Efficiency at the end rate, and the self-locking screw) run on
// both tiers: the default tier asserts E10's tolerances; where the tier's number differs by more, the tier's closed
// form is derived in the case's comment and asserted at the default tier's tolerance (docs/spec/eng.md, oracles U29
// to U33). Every case asserts at most one re-solve per step (StepHealth::efficiency_resolves).
// Tier parameters at rho_inf 0.5: alpha_m 0, alpha_f 1/3, gamma 5/6, beta 4/9. With alpha_m = 0 a single shaft under
// a torque F held over the step solves J a_{n+1} = F exactly (S = J when no K or D acts on it), and v_{n+1} = v_n + h
// ((1 - gamma) a_n + gamma a_{n+1}): a step whose carried a_n differs from the step's F / J is short by (1 - gamma) h
// (F / J - a_n), and every later step under the same F is exact (the spec's force jump).

namespace {

constexpr double h = 1e-3;
constexpr double omega_s = MultibodyConfig::default_friction_slip_threshold;
constexpr double gravity = 9.81;
constexpr double gamma_tier = 5.0 / 6.0;

std::unique_ptr<Integrator> integrator_for(bool tier, const MultibodyProvider& provider) {
    StepConfig config;
    config.h = h;
    if (tier) {
        config.scheme = IntegratorScheme::GeneralizedAlpha;
    }
    return make_integrator(config, provider);
}

const char* tier_name(bool tier) {
    if (tier) {
        return "tier";
    }
    return "default";
}

bool close(double measured, double target, double tolerance) {
    return std::abs(measured - target) <= tolerance * std::abs(target);
}

Body shaft(double inertia) {
    Body body;
    body.parent = -1;
    body.joint.type = JointType::Revolute;
    body.joint.axis = Eigen::Vector3d::UnitZ();
    body.mass = 1.0;
    body.inertia = Eigen::Vector3d(inertia, inertia, inertia).asDiagonal();
    return body;
}

Body slider(double mass, const Eigen::Vector3d& axis) {
    Body body;
    body.parent = -1;
    body.joint.type = JointType::Prismatic;
    body.joint.axis = axis;
    body.mass = mass;
    return body;
}

Transmission lossy_belt() {
    Transmission t;
    t.ratio = 0.02;
    t.efficiency = 0.9;
    t.back_efficiency = 0.8;
    t.stiffness = 1e5;
    return t;
}

// E10's end-rate fixture: shaft J = 1e-4 on the lossy belt with slip 1 (so the coupling force stays F = k E0 = 10 N:
// on the tier the slip offset follows the shaft within the step, evaluate_forces), slider held by an external force
// equal to the coupling force at each step's start; the shaft's own torque is n F + tau.
constexpr double end_j = 1e-4;
constexpr double end_n = 0.02;
constexpr double end_f = 10.0;

MultibodyModel end_rate_model() {
    Transmission t = lossy_belt();
    t.slip = 1.0;
    MultibodyModel model;
    model.gravity = Eigen::Vector3d::Zero();
    model.bodies.push_back(shaft(end_j));
    model.bodies.push_back(slider(1.0, Eigen::Vector3d::UnitX()));
    model.transmissions.push_back(t);
    return model;
}

State end_rate_start(const MultibodyProvider& provider, double omega0) {
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(2), 0.0};
    state.q[1] = -end_f / 1e5;
    state.v[0] = omega0;
    return state;
}

void end_rate_inputs(MultibodyProvider& provider, const State& state, double tau) {
    const double f = provider.transmission_states(state.q, state.v).at(0).force;
    provider.set_generalized_forces(Eigen::Vector2d(end_n * f + tau, -f));
}

constexpr double loss_forward = (1.0 / 0.9 - 1.0) * end_n * end_f;
constexpr double loss_backward = (1.0 - 0.8) * end_n * end_f;

}  // namespace

// ===== Leaving rest and creep ================================================

TEST_CASE("loss on the tier: a shaft leaving rest loses its stated efficiency loss on both tiers", "[ENG-055][ENG-056]") {
    // U29, E10's oracle 1: tau = 0.1 N m > L_b > L_f. Default tier: omega_k = k h w, w = (tau - L_f) / J, to 1e-9.
    // Tier: step 1 starts from the start rule's a_0 = tau / (J + h c_0) (filtered, with pass 1's rest damper c_0 =
    // L_b / omega_s in A: the re-solve from the same start reuses it), so its re-solve gives omega_1 = h ((1 - gamma)
    // a_0 + gamma w) and a_1 = w; every later step's re-solve has a_n = w and gains h w exactly: omega_k = k h w -
    // (1 - gamma) h (w - a_0), asserted to 1e-9 (the shortfall is 1.67e-3 of omega_100, above the default tier's
    // 1e-9: the scheme's force jump at the start, not the loss). Both: one re-solve every step, the stop row never
    // binds (ratio 1), the slider still (exactly on the default tier; on the tier within 1e-12 m/s, the stretch's
    // round-off over the run: eps k (n theta + |x|) h / m per step, 1e-15 m/s).
    for (const bool tier : {false, true}) {
        MultibodyProvider provider(end_rate_model());
        const std::unique_ptr<Integrator> integrator = integrator_for(tier, provider);
        State state = end_rate_start(provider, 0.0);
        const double tau = 0.1;
        const double w = (tau - loss_forward) / end_j;
        const double a0 = tau / (end_j + (h * loss_backward / omega_s));
        double shortfall = 0.0;
        if (tier) {
            shortfall = (1.0 - gamma_tier) * h * (w - a0);
        }
        for (int k = 1; k <= 100; ++k) {
            end_rate_inputs(provider, state, tau);
            const StepHealth health = provider.step(*integrator, state);
            REQUIRE(health.efficiency_resolves == 1);
            REQUIRE(provider.outputs().rope_passes == 2);
            const TransmissionOutput& out = provider.outputs().transmissions.at(0);
            REQUIRE(out.efficiency_damping_ratio <= 1.0 + 1e-9);
            REQUIRE(out.efficiency_loss_error <= 1e-12 * out.efficiency_loss_energy);
            if (tier) {
                REQUIRE(std::abs(state.v[1]) <= 1e-12);
            } else {
                REQUIRE(state.v[1] == 0.0);
            }
            const double target = (k * h * w) - shortfall;
            if (k == 1 || k == 2 || k == 10 || k == 100) {
                std::printf("leaving rest %s: omega_%d %.15g against %.15g (k h w %.15g)\n", tier_name(tier), k,
                            state.v[0], target, k * h * w);
                REQUIRE(close(state.v[0], target, 1e-9));
            }
        }
    }
}

TEST_CASE("loss on the tier: a shaft loaded below its loss creeps at omega_s tau / L on both tiers", "[ENG-055][ENG-056]") {
    // U30, E10's oracle 2: tau = L_f / 2. Every step stands (the rate stays in (0, omega_s), the published ratio below
    // 1, no loss energy) and the rate settles at omega_s tau / L_f = omega_s / 2 (1e-9). Default tier: backward Euler
    // contracts the error by J / (J + h c) = 4.5e-7 per step (c = L_f / omega_s), within 1e-9 after three steps; run
    // 20. Tier: below omega_s the loss is the linear damper c on both evaluation points and in D, so the error e = omega
    // - omega_s / 2 and a follow the scheme's map for J e' = -c e, x = h c / J = 2222: from the update equations
    // (alpha_m = 0) v_p = e + h a, r = J a + c (e + (1 - alpha_f) h a), S = J + (1 - alpha_f) gamma h c, da = -r / S,
    // e' = v_p + gamma h da, a' = a + da. Its spectral radius rho (built below, near rho_inf 0.5: the tier damps the
    // stiff mode by 0.5 a step, not by 4.5e-7) sets the run: N with rho^N <= 1e-12 (1e3 over the asserted 1e-9 for the
    // first steps' amplitude, about omega_s / 2, and the switch from the rest damper L_b / omega_s on step 1).
    const double af = 1.0 / 3.0;
    const double c = loss_forward / omega_s;
    const double s = end_j + ((1.0 - af) * gamma_tier * h * c);
    Eigen::Matrix2d map;
    map(0, 0) = 1.0 - (gamma_tier * h * c / s);
    map(0, 1) = h - (gamma_tier * h * (end_j + (c * (1.0 - af) * h)) / s);
    map(1, 0) = -c / s;
    map(1, 1) = 1.0 - ((end_j + (c * (1.0 - af) * h)) / s);
    const Eigen::EigenSolver<Eigen::Matrix2d> solver(map);
    const double rho = std::max(std::abs(solver.eigenvalues()[0]), std::abs(solver.eigenvalues()[1]));
    const int tier_steps = static_cast<int>(std::ceil(std::log(1e-12) / std::log(rho)));
    std::printf("creep: the tier's spectral radius %.9f, %d steps\n", rho, tier_steps);
    REQUIRE(rho < 1.0);
    for (const bool tier : {false, true}) {
        MultibodyProvider provider(end_rate_model());
        const std::unique_ptr<Integrator> integrator = integrator_for(tier, provider);
        State state = end_rate_start(provider, 0.0);
        const double tau = 0.5 * loss_forward;
        int steps = 20;
        if (tier) {
            steps = tier_steps;
        }
        double largest = 0.0;
        for (int k = 1; k <= steps; ++k) {
            end_rate_inputs(provider, state, tau);
            const StepHealth health = provider.step(*integrator, state);
            REQUIRE(health.efficiency_resolves == 0);
            REQUIRE(state.v[0] > 0.0);
            REQUIRE(state.v[0] < omega_s);
            REQUIRE(provider.outputs().transmissions.at(0).efficiency_damping_ratio < 1.0);
            REQUIRE(provider.outputs().rope_passes == 1);
            REQUIRE(provider.outputs().transmissions.at(0).efficiency_loss_energy == 0.0);
            largest = std::max(largest, state.v[0]);
        }
        std::printf("creep %s: omega %.15g against %.15g after %d steps, largest %.6g omega_s\n", tier_name(tier),
                    state.v[0], 0.5 * omega_s, steps, largest / omega_s);
        REQUIRE(close(state.v[0], 0.5 * omega_s, 1e-9));
    }
}

// ===== Coast-down ============================================================

TEST_CASE("loss on the tier: a coasting shaft slows by h L / J and stops in the band without reversing", "[ENG-055][ENG-056]") {
    // U31, E10's oracle 4: tau = 0, omega_0 = 10.1 rad/s, w* = h L_f / J. Default tier: each re-solved step drops w*
    // (1e-9) while the start rate is at least w*; the stop row binds at the first start rate below it (omega' = 0
    // exactly); the band is reached after floor(omega_0 / w*) or one more steps; omega never negative, kinetic energy
    // never rising, at rest at the end. Tier: step 1 starts from the start rule's a_0 = -L_f / (J + h L_f / omega_0)
    // (pass 1's damper c = L_f / omega_0 in A), so its drop is -h ((1 - gamma) a_0 - gamma L_f / J), short of w* by
    // (1 - gamma) h (L_f / J + a_0) = 3.6e-3 of it; every later step until the stop drops w* exactly (a_n = -L_f / J
    // and the held torque -L_f: 1e-9). The stop step binds the row (theta and omega exact); the step after it takes the
    // start rule's a (a class change: the row realised L - y / h where a held -L), at rest a_0 = 0, and stands, as
    // every later step does (no re-solve). The same bounds on the band (the drop at step 1 is 8e-4 rad/s less, below
    // omega_0 - w* floor(omega_0 / w*) = 0.1). At rest the tier's shaft is not exactly still: the slider's round-off
    // rate (|v_x| <= 1e-12 m/s, U29) moves the belt force by n k h |v_x| per step, which the rest damper L_f / omega_s
    // holds at |omega| <= n k (N h |v_x|) / (L_f / omega_s) = 5.4e-16 rad/s over these N = 60 steps: asserted 1e-15
    // rad/s (either sign) and a kinetic energy rise of at most J (1e-15)^2 / 2 per step; exact on the default tier.
    // Run twice on the tier: bit-identical.
    const double omega0 = 10.1;
    const double drop = h * loss_forward / end_j;
    const long whole = static_cast<long>(std::floor(omega0 / drop));
    std::vector<double> ends;
    const double still = 1e-15;
    for (const bool tier : {false, true, true}) {
        double slack = 0.0;
        if (tier) {
            slack = still;
        }
        MultibodyProvider provider(end_rate_model());
        const std::unique_ptr<Integrator> integrator = integrator_for(tier, provider);
        State state = end_rate_start(provider, omega0);
        long reached = -1;
        long stopped = -1;
        int class_changes = 0;
        double energy = 0.5 * end_j * omega0 * omega0;
        const double a0 = -loss_forward / (end_j + (h * loss_forward / omega0));
        for (long k = 1; k <= whole + 20; ++k) {
            const double before = state.v[0];
            end_rate_inputs(provider, state, 0.0);
            const StepHealth health = provider.step(*integrator, state);
            REQUIRE(health.efficiency_resolves <= 1);
            class_changes += health.class_changes;
            REQUIRE(state.v[0] >= -slack);
            const double kinetic = 0.5 * end_j * state.v[0] * state.v[0];
            REQUIRE(kinetic <= energy + (0.5 * end_j * slack * slack));
            energy = kinetic;
            if (before >= drop) {
                double expected = drop;
                if (tier && k == 1) {
                    expected = -h * (((1.0 - gamma_tier) * a0) - (gamma_tier * loss_forward / end_j));
                    std::printf("coast tier: step 1 drop %.15g against %.15g (w* %.15g)\n", before - state.v[0],
                                expected, drop);
                }
                REQUIRE(std::abs((before - state.v[0]) - expected) <= 1e-9 * expected);
            }
            if (reached < 0 && state.v[0] < omega_s) {
                reached = k;
            }
            if (stopped < 0 && state.v[0] == 0.0) {
                stopped = k;
            }
            if (stopped > 0 && k > stopped) {
                REQUIRE(std::abs(state.v[0]) <= slack);
                if (tier) {
                    REQUIRE(health.efficiency_resolves == 0);
                    REQUIRE(health.class_changes == static_cast<int>(k == stopped + 1));
                }
            }
        }
        std::printf("coast %s: band reached after %ld steps, omega_0 / w* = %.6g, class changes %d\n", tier_name(tier),
                    reached, omega0 / drop, class_changes);
        REQUIRE(reached >= whole);
        REQUIRE(reached <= whole + 1);
        REQUIRE(std::abs(state.v[0]) <= slack);
        REQUIRE(stopped == reached);
        if (tier) {
            REQUIRE(class_changes == 1);
            ends.push_back(state.q[0]);
        }
    }
    REQUIRE(ends[0] == ends[1]);
}

// ===== The capped stop row ===================================================

TEST_CASE("loss on the tier: a capped stop row publishes zero loss energy and the whole asked loss as its bound",
          "[ENG-055][ENG-056]") {
    // U32, E10's oracle 10: two lossy belts pull one 0.1 kg slider; shaft 1 starts at 0.01 rad/s, shaft 2 at rest under
    // 0.1 N m, both belts stretched 1e-5 m (F = 1 N). Pass 1 holds shaft 2 by its rest damper, belt 1 turns shaft 1
    // backward past omega_s (s = -1); the re-solve frees shaft 2, which pulls the slider so that belt 1 turns shaft 1
    // forward even with the loss cancelled: s A < 0 through the coupling, the row takes its cap h L (on the tier a
    // fixed impulse) and the step's net loss is zero. Asserted on the first step: published ratio exactly 0, energy
    // 0, omega_1' > 0, the bound beta_w n (abs(F_0) + abs(F_1 - F_0)) abs(omega') h to 1e-9, one re-solve. On the tier
    // the fixture's 0.1 N m does not cap: the start rule's a_0 holds shaft 2 by its rest damper (filtered), so the
    // re-solve gives shaft 2 gamma h da of its acceleration jump where backward Euler gives h, the slider's pull on
    // belt 1 is weaker and shaft 1 ends backward (-0.0454 rad/s, the whole loss applied: ratio 1, s omega' > 0, the row
    // inactive); asserted so. At 1 N m on shaft 2 the coupling turns shaft 1 forward on both tiers and the capped case
    // is asserted on both.
    const Transmission belt = lossy_belt();
    Transmission second = belt;
    second.input_body = 1;
    second.output_body = 2;
    Transmission first = belt;
    first.input_body = 0;
    first.output_body = 2;
    MultibodyModel model;
    model.gravity = Eigen::Vector3d::Zero();
    model.bodies.push_back(shaft(1e-4));
    model.bodies.push_back(shaft(1e-4));
    model.bodies.push_back(slider(0.1, Eigen::Vector3d::UnitX()));
    model.transmissions.push_back(first);
    model.transmissions.push_back(second);
    const double n = belt.ratio;
    const double widest = std::max(1.0 / belt.efficiency - 1.0, 1.0 - belt.back_efficiency);
    for (const double drive : {0.1, 1.0}) {
        for (const bool tier : {false, true}) {
            MultibodyProvider provider(model);
            const std::unique_ptr<Integrator> integrator = integrator_for(tier, provider);
            State state{provider.neutral_positions(), Eigen::Vector3d(0.01, 0.0, 0.0), 0.0};
            state.q[0] = 1e-5 / n;
            state.q[1] = 1e-5 / n;
            const double force = provider.transmission_states(state.q, state.v).at(0).force;
            REQUIRE(close(force, 1.0, 1e-9));
            provider.set_generalized_forces(Eigen::Vector3d(0.0, drive, 0.0));
            const StepHealth health = provider.step(*integrator, state);
            const TransmissionOutput& out = provider.outputs().transmissions.at(0);
            std::printf("capped %s at %g N m: omega_1' %.12g ratio %.12g energy %.12g error %.12g, shaft 2 ratio %.12g\n",
                        tier_name(tier), drive, state.v[0], out.efficiency_damping_ratio, out.efficiency_loss_energy,
                        out.efficiency_loss_error, provider.outputs().transmissions.at(1).efficiency_damping_ratio);
            REQUIRE(health.efficiency_resolves == 1);
            if (tier && drive < 1.0) {
                REQUIRE(out.efficiency_damping_ratio == 1.0);
                REQUIRE(state.v[0] < 0.0);
                REQUIRE(out.efficiency_loss_energy > 0.0);
                continue;
            }
            REQUIRE(out.efficiency_damping_ratio == 0.0);
            REQUIRE(out.efficiency_loss_energy == 0.0);
            REQUIRE(state.v[0] > 0.0);
            const double target = widest * n * (std::abs(force) + std::abs(out.force - force)) * std::abs(state.v[0]) * h;
            REQUIRE(close(out.efficiency_loss_error, target, 1e-9));
        }
    }
}

// ===== Self-locking screw with its real efficiency =============================

namespace {

constexpr double screw_mass = 5.0;
constexpr double screw_k = 1e6;
constexpr double screw_eta = 0.4;

// test_transmission_locking.cpp's vertical self-locking lead screw: lead 4 mm, eta_f 0.4, eta_b 0.3, k 1e6 N/m,
// coupling damping critical on the 5 kg carriage, under gravity.
MultibodyModel screw_model(double j) {
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
    model.bodies.push_back(shaft(j));
    model.bodies.push_back(slider(screw_mass, Eigen::Vector3d::UnitZ()));
    Transmission t;
    t.type = TransmissionType::LeadScrew;
    t.ratio = 4e-3;
    t.self_locking = true;
    t.efficiency = screw_eta;
    t.back_efficiency = 0.3;
    t.stiffness = screw_k;
    t.damping = 2.0 * std::sqrt(screw_k * screw_mass);
    model.transmissions.push_back(t);
    return model;
}

}  // namespace

TEST_CASE("loss on the tier: the lossy self-locking screw lifts, stops and holds on both tiers", "[ENG-055][ENG-044][ENG-056]") {
    // U33, E10's ENG-044 cases with the screw's real efficiency. Lift: from the static stretch, T = 2 n m g / eta_f
    // for 0.5 s; quasi-statically (the carriage at 447 rad/s follows) J theta'' = T - (n / eta_f) F, F = m (g + n
    // theta''), so theta = alpha t^2 / 2 with alpha = (T - n m g / eta_f) / (J + n^2 m / eta_f): each tier within 0.5
    // percent (backward Euler's positions high by 1 / N = 0.2 percent at N = 500; Newmark's exact for constant a; the
    // loss frozen at the step's start force lags the carriage's transient by a step). Then the drive is removed: the
    // loss and the load decelerate the shaft, the step that would reverse it binds the lock row (omega = 0 exactly)
    // within 20000 steps, and theta holds exactly where it stopped for 2 s, Locked. At most one re-solve per step.
    const double j = 1e-2;
    const double n = output_per_input(screw_model(j).transmissions[0]);
    std::vector<double> lifted;
    for (const bool tier : {false, true}) {
        MultibodyProvider provider(screw_model(j));
        const std::unique_ptr<Integrator> integrator = integrator_for(tier, provider);
        State state{provider.neutral_positions(), Eigen::VectorXd::Zero(2), 0.0};
        state.q[1] = -screw_mass * gravity / screw_k;
        const double drive = 2.0 * n * screw_mass * gravity / screw_eta;
        int resolves = 0;
        for (int i = 0; i < 500; ++i) {
            provider.set_shaft_torque(0, drive);
            const StepHealth health = provider.step(*integrator, state);
            REQUIRE(health.efficiency_resolves <= 1);
            resolves += health.efficiency_resolves;
        }
        const double alpha = (drive - (n * screw_mass * gravity / screw_eta)) /
                             (j + (n * n * screw_mass / screw_eta));
        const double target = 0.5 * alpha * 0.25;
        std::printf("lossy lift %s: theta %.9f rad against %.9f (%.3e), %d re-solved steps of 500\n", tier_name(tier),
                    state.q[0], target, state.q[0] / target - 1.0, resolves);
        CHECK(std::abs(state.q[0] / target - 1.0) <= 5e-3);
        lifted.push_back(state.q[0]);
        REQUIRE(provider.outputs().transmissions.at(0).power_flow == PowerFlow::Forward);
        int stop = -1;
        for (int i = 0; i < 20000 && stop < 0; ++i) {
            const StepHealth health = provider.step(*integrator, state);
            REQUIRE(health.efficiency_resolves <= 1);
            REQUIRE(state.v[0] >= 0.0);
            if (state.v[0] == 0.0) {
                stop = i;
            }
        }
        REQUIRE(stop >= 0);
        const double held = state.q[0];
        for (int i = 0; i < 2000; ++i) {
            const StepHealth health = provider.step(*integrator, state);
            REQUIRE(health.efficiency_resolves <= 1);
            REQUIRE(state.q[0] == held);
            REQUIRE(state.v[0] == 0.0);
        }
        std::printf("lossy stop %s: stopped after %d steps at theta %.15g, held 2 s\n", tier_name(tier), stop, held);
        REQUIRE(provider.outputs().transmissions.at(0).power_flow == PowerFlow::Locked);
    }
    std::printf("lossy lift: tier minus default %.3e rad (%.3e relative)\n", lifted[1] - lifted[0],
                (lifted[1] - lifted[0]) / lifted[0]);
}
