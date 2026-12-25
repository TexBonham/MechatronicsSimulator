#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/LU>
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <numbers>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "energy_helpers.hpp"
#include "mechsim/engine/engine_error.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/multibody_model.hpp"
#include "mechsim/engine/multibody_provider.hpp"
#include "mechsim/engine/rope.hpp"
#include "mechsim/engine/spatial.hpp"
#include "rope_helpers.hpp"
#include "rope_rigs.hpp"
#include "spec_tolerances.hpp"

using mechsim::engine::DynamicsTerms;
using mechsim::engine::JointType;
using mechsim::engine::MultibodyConfig;
using mechsim::engine::MultibodyModel;
using mechsim::engine::MultibodyProvider;
using mechsim::engine::Rope;
using mechsim::engine::SemiImplicitEuler;
using mechsim::engine::SolverNonConvergenceError;
using mechsim::engine::State;
using mechsim::engine::StepConfig;
using mechsim::engine::UnresolvedStepError;
using mechsim::engine::test::add_bob;
using mechsim::engine::test::gravity;
using mechsim::engine::test::mechanical_energy;

// A rope segment going taut inside a step (ENG-047, brief M3-E8, ruling 87; the rule and its convergence argument in
// rope.hpp, Taut set). Rig: a point load m = 1 kg on a Translation joint hung from the world origin by a vertical
// rope of rest length L = 1 m, EA = 500 kN (series stiffness k = EA / L = 5e5 N/m), mu = 0.01 kg/m (rope mass
// mu L = 0.01 kg, 1 % of m), N = 1 or 8 segments; everything stays on the vertical, so the problem is one-dimensional.
//
// Scheme value (backward Euler on one degree of freedom). With mass M on stiffness k under gravity, x = omega h,
// omega = sqrt(k / M), the step maps the scaled state (omega z, v), z = e - e_s the stretch e past its static value
// e_s = M g / k, by rho R(theta): rho = (1 + x^2)^(-1/2), theta = atan x, so
//   z_j = rho^j (z_0 cos(j theta) + (v_0 / omega) sin(j theta)), tension T_j = k (e_s + z_j).
// Under the rule a segment slack at a step's start that ends it at or past its rest length is taut in that step with
// its spring (stretch from rest length, affine: k (e_0 + h v)) and without its damper, so the step in which the rope
// goes taut is already this map, from the state at that step's start. A load released at rest length (gap d = 0)
// starts the map at (z_0, v_0) = (-e_s, 0): T_j = M g (1 - rho^j cos(j theta)), at most 2 M g. A load dropped from
// d above the rest-length point falls free for N - 1 steps, N the least n >= 1 with g h^2 n (n + 1) / 2 >= d
// (backward Euler from rest: v_n = n g h, fallen g h^2 n (n + 1) / 2), and the map starts at the start of step N:
// e_0 = -d + g h^2 (N - 1) N / 2, v_0 = (N - 1) g h. For one segment the load carries M = m + mu L / 2 (its rope
// share) and the engine is this map exactly, up to round-off (1e-9 relative asserted).
//
// Physical bounds (the energy oracle: kinetic plus gravitational plus elastic energy never increases under the
// scheme, asserted step by step below). A drop d onto a slack rope: (1/2) k e^2 <= M g (d + e) at any later time, so
// T = k e <= M g (1 + sqrt(1 + 2 d k / (M g))); d = 0 gives 2 M g. A load at static stretch given an upward speed u:
// (1/2) k e^2 - M g e <= (1/2) M u^2 - (1/2) k e_s^2, so T <= M g + u sqrt(M k), however long the rope is slack.
// Eight segments (scheme-dependent brackets, not bounds): the interior node masses mu L / 8 on segment stiffness 8 k
// have x = sqrt(16 k / (mu L / 8)) h >= 5.6 at 0.1 ms for a single node between fixed neighbours, and the chain's
// lowest internal mode still has x about 2.2 (rho^2 about 0.17), so backward Euler removes most of the node modes'
// energy every step and the chain acts as the series spring k carrying the load and the node weights. Those modes
// carry at most the rope's own weight mu L g statically; the brackets below take twice that share as their margin
// (M = m + mu L plus 2 mu L g above, the scheme value with M = m less 2 mu L g as a floor). Twice a static share is
// what a one-degree-of-freedom step response gives, not a bound for a chain (modal superposition could exceed it by
// up to sqrt(N) under an undamped scheme); the brackets hold because the scheme damps the node modes, and are
// re-derived if the integrator changes (ADR 0013's second-order tier).
// Speed at going taut: v_{N-1} = (N - 1) g h < sqrt(2 g d) (step N - 1 had not reached the rest length) and
// v_N = N g h >= sqrt(2 g d + (g h / 2)^2) - g h / 2 (step N reached it), so abs(v_{N-1} - sqrt(2 g d)) <= 1.5 g h.

namespace {

constexpr double load_mass = 1.0;
constexpr double rest = 1.0;
constexpr double axial = 5e5;
constexpr double mu = 0.01;
constexpr double stiffness = axial / rest;
// Energies here are at most about 10 J (m g L); each step's evaluation carries about 1e-15 relative (test_energy.cpp).
constexpr double round_off = mechsim::engine::test::spec_tolerance::eng_047_energy;

struct Rig {
    MultibodyModel model;
    Eigen::Index bob = -1;
    std::vector<Eigen::Index> nodes;
};

// The load at depth rest - gap below the origin, the chain's nodes evenly between, at rest.
Rig rig(int segments, double gap, double damping) {
    Rig out;
    out.model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
    const Eigen::Vector3d at(0.0, 0.0, -(rest - gap));
    out.bob = add_bob(out.model, at, load_mass);
    Rope rope;
    rope.to_body = out.bob;
    rope.segments = segments;
    rope.axial_rigidity = axial;
    rope.damping = damping;
    rope.mass_per_length = mu;
    rope.rest_length = rest;
    static_cast<void>(add_rope(out.model, rope, Eigen::Vector3d::Zero(), at));
    out.nodes = out.model.ropes[0].nodes;
    return out;
}

// The chain hanging at its static stretch: segment s (from the top) carries g (m + mu l / 2 + (N - 1 - s) mu l).
void hang_static(const Rig& r, const MultibodyProvider& provider, State& state) {
    const auto n = static_cast<int>(r.nodes.size()) + 1;
    const double l = rest / n;
    double depth = 0.0;
    for (int s = 0; s < n; ++s) {
        const double weight = gravity * (load_mass + (0.5 * mu * l) + ((n - 1 - s) * mu * l));
        depth += l + (weight / (axial / l));
        Eigen::Index body = r.bob;
        if (s < n - 1) {
            body = r.nodes[static_cast<std::size_t>(s)];
        }
        const double built = r.model.bodies[static_cast<std::size_t>(body)].joint.position.z();
        state.q[provider.position_offset(body) + 2] = -depth - built;
    }
}

struct Run {
    double peak = 0.0;              // largest segment tension at a step's end, N
    double taut_speed = -1.0;       // load speed at the start of the first step that ends with tension, m/s
    double worst_rise = -1.0;       // largest step-to-step rise of the mechanical energy, J
    bool went_slack = false;        // a step after the first loaded one ended with a segment slack
    bool ends_taut = false;         // the last step ended with every segment taut
    std::vector<double> history;    // q and v after every step
};

Run run(MultibodyProvider& provider, State& state, double h, int steps) {
    SemiImplicitEuler integrator(StepConfig{h});
    Run out;
    bool loaded = false;
    double energy = mechanical_energy(provider, state);
    const Eigen::Index z = provider.velocity_offset(provider.model().ropes[0].to_body) + 2;
    for (int n = 0; n < steps; ++n) {
        const double speed = -state.v[z];
        static_cast<void>(provider.step(integrator, state));
        const std::vector<double>& tension = provider.outputs().ropes[0].tension;
        const double top = *std::max_element(tension.begin(), tension.end());
        const double low = *std::min_element(tension.begin(), tension.end());
        out.peak = std::max(out.peak, top);
        if (!loaded && top > 0.0) {
            loaded = true;
            out.taut_speed = speed;
        }
        if (loaded && low == 0.0) {
            out.went_slack = true;
        }
        out.ends_taut = low > 0.0;
        const double next = mechanical_energy(provider, state);
        out.worst_rise = std::max(out.worst_rise, next - energy);
        energy = next;
        out.history.insert(out.history.end(), state.q.begin(), state.q.end());
        out.history.insert(out.history.end(), state.v.begin(), state.v.end());
    }
    return out;
}

// The scheme's peak tension for mass on k after a drop of gap from rest (header, Scheme value).
double scheme_peak(double mass, double gap, double h) {
    int first = 1;
    while (gravity * h * h * first * (first + 1) / 2.0 < gap) {
        ++first;
    }
    const double e0 = -gap + (gravity * h * h * (first - 1) * first / 2.0);
    const double v0 = (first - 1) * gravity * h;
    const double omega = std::sqrt(stiffness / mass);
    const double x = omega * h;
    const double rho = 1.0 / std::sqrt(1.0 + (x * x));
    const double theta = std::atan(x);
    const double es = mass * gravity / stiffness;
    const double z0 = e0 - es;
    double peak = 0.0;
    const auto count = static_cast<int>(std::ceil(4.0 * std::numbers::pi / theta));
    for (int j = 1; j <= count; ++j) {
        const double zj = std::pow(rho, j) * ((z0 * std::cos(j * theta)) + ((v0 / omega) * std::sin(j * theta)));
        peak = std::max(peak, stiffness * (es + zj));
    }
    return peak;
}

double drop_bound(double mass, double gap) {
    return mass * gravity * (1.0 + std::sqrt(1.0 + (2.0 * gap * stiffness / (mass * gravity))));
}

int steps_for(double h, double seconds) { return static_cast<int>(std::ceil(seconds / h)); }

}  // namespace

TEST_CASE("a rope released at its rest length carries at most twice the weight it holds", "[ENG-047]") {
    for (const int segments : {1, 8}) {
        for (const double h : {1e-3, 1e-4}) {
            CAPTURE(segments, h);
            const Rig r = rig(segments, 0.0, 0.0);
            MultibodyProvider provider(r.model);
            State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
            const Run out = run(provider, state, h, steps_for(h, 0.05));
            const double share = mu * rest / (2.0 * segments);
            if (segments == 1) {
                const double scheme = scheme_peak(load_mass + share, 0.0, h);
                const double bound = 2.0 * (load_mass + share) * gravity;
                std::printf("ENG-047 release at rest length, N = 1, h = %g: peak %.9g N, scheme %.9g N, bound 2 M g "
                            "%.9g N\n", h, out.peak, scheme, bound);
                CHECK(std::abs(out.peak / scheme - 1.0) <= mechsim::engine::test::spec_tolerance::eng_047_force);
                CHECK(out.peak <= bound);
            } else {
                const double floor = scheme_peak(load_mass, 0.0, h) - (2.0 * mu * rest * gravity);
                const double bound = 2.0 * (load_mass + (mu * rest)) * gravity;
                std::printf("ENG-047 release at rest length, N = 8, h = %g: peak %.9g N in [%.9g, %.9g] N\n", h,
                            out.peak, floor, bound);
                CHECK(out.peak >= floor);
                CHECK(out.peak <= bound);
            }
            CHECK(out.worst_rise <= round_off);
            CHECK(out.ends_taut);
        }
    }
}

TEST_CASE("a load dropped onto a slack rope peaks within the drop bracket", "[ENG-047]") {
    for (const double gap : {0.0123, 0.0471}) {
        for (const double h : {1e-3, 1e-4}) {
            CAPTURE(gap, h);
            const Rig r = rig(1, gap, 0.0);
            MultibodyProvider provider(r.model);
            State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
            const Run out = run(provider, state, h, steps_for(h, 0.15));
            const double mass = load_mass + (0.5 * mu * rest);
            const double scheme = scheme_peak(mass, gap, h);
            const double bound = drop_bound(mass, gap);
            const double speed = std::sqrt(2.0 * gravity * gap);
            std::printf("ENG-047 drop %.4f m, N = 1, h = %g: peak %.9g N, scheme %.9g N, bound %.9g N; speed at taut "
                        "%.6f m/s, sqrt(2 g d) %.6f m/s\n", gap, h, out.peak, scheme, bound, out.taut_speed, speed);
            CHECK(std::abs(out.peak / scheme - 1.0) <= mechsim::engine::test::spec_tolerance::eng_047_force);
            CHECK(out.peak <= bound);
            CHECK(std::abs(out.taut_speed - speed) <= 1.5 * gravity * h);
            CHECK(out.worst_rise <= round_off);
        }
    }
    for (const double h : {1e-3, 1e-4}) {
        CAPTURE(h);
        const double gap = 0.0123;
        const Rig r = rig(8, gap, 0.0);
        MultibodyProvider provider(r.model);
        State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
        const Run out = run(provider, state, h, steps_for(h, 0.15));
        const double bound = drop_bound(load_mass + (mu * rest), gap) + (2.0 * mu * rest * gravity);
        std::printf("ENG-047 drop %.4f m, N = 8, h = %g: peak %.9g N, bound %.9g N\n", gap, h, out.peak, bound);
        CHECK(out.peak <= bound);
        CHECK(out.worst_rise <= round_off);
    }
}

TEST_CASE("a hanging load lifted until its rope unloads reloads it without a blow", "[ENG-047]") {
    // Upward speed u = 0.3 m/s from the static stretch: the load rises u^2 / (2 g) = 4.6 mm, far past the static
    // stretch (2e-5 m), so the rope goes slack, and falls back onto it. Undamped, the bracket (header) bounds the
    // tension. Damped (0.2 sqrt(EA m L), the load's axial mode at 10 % of critical; the damper engaged in the steps
    // that start taut), a segment's published tension adds c d_dot, which the energy bound does not cover (a
    // Kelvin-Voigt segment pulls c v the instant it is struck at v), so that run asserts the energy oracle and the
    // set's return only.
    const double lift = 0.3;
    for (const double damping : {0.0, 0.2 * std::sqrt(axial * load_mass * rest)}) {
        for (const int segments : {1, 8}) {
            for (const double h : {1e-3, 1e-4}) {
                CAPTURE(damping, segments, h);
                const Rig r = rig(segments, 0.0, damping);
                MultibodyProvider provider(r.model);
                State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
                hang_static(r, provider, state);
                state.v[provider.velocity_offset(r.bob) + 2] = lift;
                const Run out = run(provider, state, h, steps_for(h, 0.6));
                double bound = 0.0;
                if (segments == 1) {
                    const double mass = load_mass + (0.5 * mu * rest);
                    bound = (mass * gravity) + (lift * std::sqrt(mass * stiffness));
                } else {
                    const double mass = load_mass + (mu * rest);
                    bound = (mass * gravity) + (lift * std::sqrt(mass * stiffness)) + (2.0 * mu * rest * gravity);
                }
                std::printf("ENG-047 lift %.2f m/s, damping %.4g N s, N = %d, h = %g: peak %.9g N, bound %.9g N, "
                            "slack %d, ends taut %d\n", lift, damping, segments, h, out.peak, bound,
                            static_cast<int>(out.went_slack), static_cast<int>(out.ends_taut));
                CHECK(out.went_slack);
                CHECK(out.ends_taut);
                if (damping == 0.0) {
                    CHECK(out.peak <= bound);
                }
                CHECK(out.worst_rise <= round_off);
            }
        }
    }
}

TEST_CASE("a rope going taut within a step is deterministic", "[ENG-047][ENG-023]") {
    const auto once = [] {
        const Rig r = rig(8, 0.0123, 1.0);
        MultibodyProvider provider(r.model);
        State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
        return run(provider, state, 1e-3, 150).history;
    };
    const std::vector<double> first = once();
    REQUIRE(first == once());
}

// Rope.hpp, Taut set: at its rest length a segment is in the set, with its spring from rest length (force 0, K's
// axial block k) and no damper (its law is not taut at the start), so the first step already holds the load.
TEST_CASE("a rope segment at its rest length is taut within the step, spring only", "[ENG-047]") {
    const Rig r = rig(1, 0.0, 5.0);
    const MultibodyProvider provider(r.model);
    const State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
    DynamicsTerms terms;
    provider.evaluate(0.0, state.q, state.v, terms);
    const Eigen::Index z = provider.velocity_offset(r.bob) + 2;
    REQUIRE(terms.stiffness(z, z) == stiffness);
    REQUIRE(terms.stiffness.norm() == stiffness);
    REQUIRE(terms.damping.norm() == 0.0);
    REQUIRE(terms.force.norm() == 0.0);
}

// Bit-identity of a rope that stays taut (rope.hpp, Taut set): its start set is consistent with every step's end,
// so each step is the one pass the start-of-step rule took. The ACC-037 form at 1 ms and a heavier rope, 2000 steps.
TEST_CASE("a rope that stays taut settles its taut set in one pass every step", "[ENG-047]") {
    for (const double ratio : {1e-3, 0.1}) {
        CAPTURE(ratio);
        const mechsim::engine::test::RopePendulum p = mechsim::engine::test::rope_pendulum(8, 1.0, ratio, 0.3, 0.0);
        MultibodyProvider provider(p.model);
        SemiImplicitEuler integrator(StepConfig{1e-3});
        State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
        int most = 0;
        for (int n = 0; n < 2000; ++n) {
            static_cast<void>(provider.step(integrator, state));
            most = std::max(most, provider.outputs().rope_passes);
        }
        REQUIRE(most == 1);
    }
}

// The set's iteration cap is the run configuration's iteration cap (ENG-025). A drop needs two passes in the step
// the rope goes taut (slack from the start, inconsistent with its end; taut, consistent), every step before it one
// (the load then rebounds past rest length and lands again, two passes each time); with
// the cap at 1 that step ends the run with a solver non-convergence error and leaves the state as it was.
TEST_CASE("a rope taut set that does not settle within the iteration cap ends the run", "[ENG-047][ENG-025]") {
    const Rig r = rig(1, 0.0123, 0.0);
    const double h = 1e-3;
    MultibodyProvider provider(r.model);
    SemiImplicitEuler integrator(StepConfig{h});
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
    std::vector<int> passes;
    for (int n = 0; n < 100; ++n) {
        static_cast<void>(provider.step(integrator, state));
        passes.push_back(provider.outputs().rope_passes);
    }
    const auto contact = std::find(passes.begin(), passes.end(), 2) - passes.begin();
    std::printf("ENG-047 drop: the rope goes taut in step %d (two passes)\n", static_cast<int>(contact) + 1);
    REQUIRE(contact < 100);
    REQUIRE(std::count(passes.begin(), passes.begin() + contact, 1) == contact);
    REQUIRE(*std::max_element(passes.begin(), passes.end()) == 2);

    MultibodyConfig capped;
    capped.iteration_cap = 1;
    MultibodyProvider limited(r.model, capped);
    State run_state{limited.neutral_positions(), Eigen::VectorXd::Zero(limited.velocity_size()), 0.0};
    for (Eigen::Index n = 0; n < contact; ++n) {
        static_cast<void>(limited.step(integrator, run_state));
    }
    const State held = run_state;
    REQUIRE_THROWS_AS(limited.step(integrator, run_state), SolverNonConvergenceError);
    REQUIRE(run_state.q == held.q);
    REQUIRE(run_state.v == held.v);
    REQUIRE(run_state.t == held.t);
}

// ===== A set that comes back (brief M9-E3) =================================
// Ropes whose taut set comes back within a step (rope.hpp, A set that comes back). Every reading is taken from the
// states before and after the step (segment_steps, rope_rigs.hpp), by the balance and not by the engine's rope law.
//
// Pull. A segment in the set pulls F = k e' + c (e' - e0) / h, the damper only where the law was taut at the start; one
// out of it pulls nothing. Which it is must agree with e' (a judged segment) or with the true length (any other).
// Both are round-off apart: 1e-9 of the load's weight, or, where a stretch's last bit weighs more, the pull's own
// round-off (SegmentStep::round_off). The damper reads the opening n . u itself, so c weighs a speed's last bit and not
// a length's over h. A node's joint carries the round-off of its two segments, a body the rope ends on that of its last
// one (at an arm below 1 m, so the moment about a hinge too).
//
// The runs go on past the energy limit (rope.hpp, Energy from nothing), which has its own cases below: what is held
// here is how a step settles, whatever it is worth.
//
// Length. With a the arcs of the segment's ends and x what its rate across adds, the true length less l is
// e' + x, give or take a (triangle inequality): at least -a in the set, at most x + a out of it. The arc of an end on
// bodies turning about one axis is, link by link, abs(R - 1 - h omega^) r <= (h omega)^2 r / 2 (1 - cos d <= d^2 / 2
// and d - sin d <= d^3 / 6, together below d^2 / 2 (1 + d^2 / 36)), the joints' angles being linear in the time. The
// four-bar's loop closes by a projection of least norm, dq = -C^+ g, g the arcs of the three links together, which
// moves the end by abs(X C^+) abs(g), C and X the closure's and the end's Jacobians.
//
// Energy. Without input a step gains at most the sum over the segments of k e'_+ (x + a) + k (x + a)^2 / 2: the pull
// works over e', the spring stores by the true length, everything else loses.

namespace {

using mechsim::engine::test::RopeRig;
using mechsim::engine::test::SegmentStep;

double arc_bound(const RopeRig& rig, const MultibodyProvider& provider, const State& before, const State& after,
                 double h) {
    const auto bodies = provider.body_states(before.q, before.v);
    const auto ends = provider.body_states(after.q, after.v);
    const Rope& rope = rig.model.ropes[0];
    const auto turn = [&](std::size_t body) {
        const double angle = h * ends[body].spatial_velocity.head<3>().norm();
        return 0.5 * angle * angle * (1.0 + (angle * angle / 36.0));
    };
    double out = 0.0;
    for (const auto& [body, point] :
         {std::pair{rope.from_body, rope.from_point}, std::pair{rope.to_body, rope.to_point}}) {
        const auto b = static_cast<std::size_t>(body);
        const Eigen::Vector3d& com = rig.model.bodies[b].com;
        double arm = point.norm();
        if (rig.model.bodies[b].joint.type == JointType::Free) {
            arm = (point - com).norm() + com.norm();
        }
        out += turn(b) * arm;
        if (rig.model.bodies[b].parent >= 0) {
            const auto holder = static_cast<std::size_t>(rig.model.bodies[b].parent);
            out += turn(holder) * (bodies[b].position - bodies[holder].position).norm();
        }
    }
    if (!rig.model.constraints.empty()) {
        const auto link = [&](std::size_t body, const Eigen::Vector3d& point) {
            return Eigen::Vector2d((bodies[body].orientation * point).head<2>());
        };
        const auto side = [](const Eigen::Vector2d& r) { return Eigen::Vector2d(-r.y(), r.x()); };
        const Eigen::Vector2d crank = (bodies[1].position - bodies[0].position).head<2>();
        const Eigen::Vector2d coupler = link(1, rig.model.constraints[0].point_a);
        const Eigen::Vector2d rocker = link(2, rig.model.constraints[0].point_b);
        const Eigen::Vector2d hold = link(1, rope.from_point);
        Eigen::Matrix<double, 2, 3> closure;
        closure << side(crank + coupler), side(coupler), -side(rocker);
        Eigen::Matrix<double, 2, 3> end;
        end << side(crank + hold), side(hold), Eigen::Vector2d::Zero();
        const Eigen::Matrix<double, 3, 2> inverse = closure.transpose() * (closure * closure.transpose()).inverse();
        out += (end * inverse).norm() * (turn(0) * crank.norm() + turn(1) * coupler.norm() + turn(2) * rocker.norm());
    }
    return out;
}

struct Returned {
    int steps = 0;          // steps in which a set came back
    int twice = 0;          // and those in which one came back a second time
    int thrice = 0;         // or a third
    int solves = 0;         // most in a step
    double joint = 0.0;     // worst of an undriven joint's miss, over its bound
    double pull = 0.0;      // worst of a segment's pull against the formula, over its bound
    double short_of = 0.0;  // m, largest amount a pulling segment ends short of l, and its bound
    double short_bound = 0.0;
    double past = 0.0;     // m, largest amount one that pulls nothing ends past l
    double turned = 0.0;   // rad, largest turn of a pulling segment in a step without the transverse term
    double gained = -1.0;  // J, largest rise of the energy in a returned step without input
    int wrong_side = 0;
    int too_short = 0;
    int too_long = 0;
    int arcs_over = 0;
    int energy_over = 0;
    Eigen::Vector3d top = Eigen::Vector3d::Zero();  // m, bodies 0 and 1 at the end
    Eigen::Vector3d load = Eigen::Vector3d::Zero();
};

// steps steps of h, read from step first on.
Returned watch_rig(const RopeRig& rig, double h, int steps, int first = 0) {
    MultibodyConfig config;
    config.rope_energy_limit = std::numeric_limits<double>::infinity();
    MultibodyProvider provider(rig.model, config);
    SemiImplicitEuler integrator(StepConfig{h});
    State state = rig.start;
    const Rope& rope = rig.model.ropes[0];
    const double weight = gravity * rig.model.bodies[static_cast<std::size_t>(rope.to_body)].mass;
    double energy = mechanical_energy(provider, state);
    Returned out;
    for (int n = 0; n < steps; ++n) {
        const State before = state;
        Eigen::VectorXd input = Eigen::VectorXd::Zero(provider.velocity_size());
        if (rig.inputs) {
            rig.inputs(n * h, provider, input);
        }
        provider.set_generalized_forces(input);
        static_cast<void>(provider.step(integrator, state));
        if (n < first) {
            energy = mechanical_energy(provider, state);
            continue;
        }
        const int returns = provider.outputs().rope_returns;
        out.steps += static_cast<int>(returns > 0);
        out.twice += static_cast<int>(returns > 1);
        out.thrice += static_cast<int>(returns > 2);
        out.solves = std::max(out.solves, provider.outputs().rope_passes);
        const std::vector<SegmentStep> segments = mechsim::engine::test::segment_steps(provider, before, state, h);
        const double weighs = mechsim::engine::test::spec_tolerance::eng_047_force * weight;
        const auto off = [&](std::size_t s) { return std::max(weighs, segments[s].round_off(h)); };
        for (std::size_t b = 0; b < provider.outputs().joints.size(); ++b) {
            const Eigen::VectorXd& force = provider.outputs().joints[b].generalized_force;
            if (force.size() == 0 || (b == 0 && rig.driven)) {
                continue;
            }
            const auto body = static_cast<Eigen::Index>(b);
            double tolerance = off(0);
            const auto node = std::find(rope.nodes.begin(), rope.nodes.end(), body);
            if (node != rope.nodes.end()) {
                const auto s = static_cast<std::size_t>(node - rope.nodes.begin());
                tolerance = off(s) + off(s + 1);
            } else if (body == rope.to_body) {
                tolerance = off(segments.size() - 1);
            }
            const Eigen::VectorXd miss = force - input.segment(provider.velocity_offset(body), force.size());
            out.joint = std::max(out.joint, miss.cwiseAbs().maxCoeff() / tolerance);
        }
        const double arcs = arc_bound(rig, provider, before, state, h);
        double allowed = round_off;
        // A free load that leaves rest is off its motion by its frame's turn in that step (ENG-011).
        const bool leaves_rest = n == 0 && rig.start.v.norm() == 0.0;
        for (const SegmentStep& seg : segments) {
            const double width = seg.turning + seg.arc;
            allowed += seg.stiffness * (std::max(seg.stretch, 0.0) * width + 0.5 * width * width);
            const double bound = arcs + mechsim::engine::test::spec_tolerance::eng_047_arc * seg.distance;
            out.short_bound = std::max(out.short_bound, bound);
            out.arcs_over += static_cast<int>(seg.arc > bound);
            if (leaves_rest) {
                continue;
            }
            double damper = 0.0;
            if (seg.start > 0.0 && seg.start + seg.damping * seg.rate > 0.0) {
                damper = seg.damping;
            }
            const double held = seg.stiffness * seg.stretch + damper * seg.opening;
            const double tolerance = std::max(weighs, seg.round_off(h));
            const double miss = std::min(std::abs(seg.pull - held), std::abs(seg.pull));
            out.pull = std::max(out.pull, miss / tolerance);
            const double last_bit = tolerance / seg.stiffness;
            const bool in = std::abs(seg.pull - held) <= std::abs(seg.pull);
            if (in) {
                out.short_of = std::max(out.short_of, -seg.end);
                out.too_short += static_cast<int>(seg.end < -(seg.arc + last_bit));
                out.wrong_side += static_cast<int>(seg.stretch < -last_bit && seg.end < -last_bit);
                if (returns > 1) {
                    out.turned = std::max(out.turned,
                                          std::atan(seg.transverse / (seg.stretch + rope.rest_length / rope.segments)));
                }
            } else {
                out.past = std::max(out.past, seg.end);
                out.too_long += static_cast<int>(seg.end > width + last_bit);
                out.wrong_side += static_cast<int>(seg.stretch > last_bit && seg.end > last_bit);
            }
        }
        const double next = mechanical_energy(provider, state);
        if (!rig.inputs && !rig.driven) {
            out.energy_over += static_cast<int>(next - energy > allowed);
            if (returns > 0) {
                out.gained = std::max(out.gained, next - energy);
            }
        }
        energy = next;
    }
    out.top = provider.outputs().bodies[0].position;
    out.load = provider.outputs().bodies[1].position;
    std::printf(
        "ENG-047 set came back: %s, h %g s: %d steps of %d, %d twice, %d thrice, at most %d solves; a joint off by "
        "%.2f, a pull by "
        "%.2f of the bound; pulling up to %.2e m short (arcs at most %.2e), not pulling up to %.2e m past; "
        "turned %.2e rad without the transverse term; energy gained %.2e J\n",
        rig.name.c_str(), h, out.steps, steps - first, out.twice, out.thrice, out.solves, out.joint, out.pull,
        out.short_of, out.short_bound, out.past, out.turned, out.gained);
    return out;
}

void check_rig(const Returned& out) {
    CHECK(out.steps > 0);
    CHECK(out.joint <= 1.0);
    CHECK(out.pull <= 1.0);
    CHECK(out.wrong_side == 0);
    CHECK(out.too_short == 0);
    CHECK(out.too_long == 0);
    CHECK(out.arcs_over == 0);
    CHECK(out.energy_over == 0);
}

}  // namespace

// The three that the judging alone left going round, at 1.784, 1.77 and 1.568 s: their transverse terms come and go
// with the set. Then one of each family, damped, over its first catches.
TEST_CASE("a rope's taut set that comes back settles on the pull it made", "[ENG-047][ENG-025]") {
    using mechsim::engine::test::driven_rod_rig;
    using mechsim::engine::test::four_bar_rig;
    using mechsim::engine::test::off_center_rig;
    int twice = 0;
    for (const RopeRig& rig : {four_bar_rig(8, 0.0), four_bar_rig(12, 0.0), driven_rod_rig(0.3, 8, 0.0)}) {
        CAPTURE(rig.name);
        const Returned out = watch_rig(rig, 1e-3, 1800, 1550);
        check_rig(out);
        twice += out.twice;
    }
    CHECK(twice > 0);
    for (const RopeRig& rig :
         {four_bar_rig(4, 20.0), off_center_rig(8, 20.0, 0.03, 0.35), driven_rod_rig(0.1, 4, 20.0)}) {
        CAPTURE(rig.name);
        check_rig(watch_rig(rig, 1e-3, 450));
    }
}

// Ten drawn at random: of the first 400 seeds, ones in which a set comes back a second time within a step, and has come
// back at least once by 0.12 s.
TEST_CASE("the taut set of ropes drawn at random settles when it comes back", "[ENG-047][ENG-025]") {
    int twice = 0;
    for (const unsigned seed : {131U, 159U, 95U, 47U, 85U, 287U, 177U, 220U, 211U, 45U}) {
        const RopeRig rig = mechsim::engine::test::random_rig(seed);
        CAPTURE(rig.name);
        const Returned out = watch_rig(rig, 1e-3, 120);
        check_rig(out);
        twice += out.twice;
    }
    CHECK(twice > 0);
}

// A rope at its rest length between two ends in free fall holds nothing, whatever set round-off picks: both ends are on
// backward Euler's fall, g h^2 n (n + 1) / 2 after n steps. What a segment pulls is a stretch inside the dead band, 16
// units of 2^-52 of what it is read from (the ends' distances from the origin and h times their speeds), times
// k + c / h; on the lighter end for the whole time t that is at most pull t (t + h) / (2 m) of distance, beside n sums,
// each off by a unit of 2^-53 of the place it gives and the step it adds by one of its own.
TEST_CASE("a rope at its limit to the last bit falls free with its ends", "[ENG-047][ENG-025]") {
    for (const int segments : {2, 8, 12}) {
        for (const double h : {1e-3, 1e-4}) {
            CAPTURE(segments, h);
            const double laid = 0.3;
            const RopeRig rig = mechsim::engine::test::falling_rig(laid, segments);
            const int steps = 100;
            const Returned out = watch_rig(rig, h, steps);
            check_rig(out);
            const double fallen = 0.5 * gravity * h * h * steps * (steps + 1.0);
            const double time = steps * h;
            const double reads = 2.0 * (fallen + laid + h * gravity * time);
            const double l = laid / segments;
            const double slope = (rig.model.ropes[0].axial_rigidity + rig.model.ropes[0].damping / h) / l;
            const double pull = slope * Rope::stretch_round_off * std::ldexp(1.0, -52) * reads;
            const double lighter = std::min(rig.model.bodies[0].mass, rig.model.bodies[1].mass);
            const double sums = steps * mechsim::engine::test::spec_tolerance::eng_047_fall_units *
                                std::ldexp(1.0, -53) * (fallen + laid);
            const double bound = pull * time * (time + h) / (2.0 * lighter) + sums;
            const double top = (out.top - Eigen::Vector3d(0.0, 0.0, -fallen)).norm();
            const double load = (out.load - Eigen::Vector3d(0.0, 0.0, -laid - fallen)).norm();
            std::printf("  off the free fall by %.2e and %.2e m, at most %.2e\n", top, load, bound);
            CHECK(top <= bound);
            CHECK(load <= bound);
        }
    }
}

// The solves a step may take after the first return are capped apart from the iteration cap, and the error at that cap
// names the time, the rope and the segments and leaves the state as it was. With one such solve the first step that
// needs more ends the run; with the default the same step stands.
TEST_CASE("a returned taut set past its own cap ends the run by name", "[ENG-047][ENG-025]") {
    const RopeRig rig = mechsim::engine::test::random_rig(131);
    MultibodyConfig config;
    config.rope_return_cap = 1;
    MultibodyProvider provider(rig.model, config);
    MultibodyProvider full(rig.model);
    SemiImplicitEuler integrator(StepConfig{1e-3});
    SemiImplicitEuler full_integrator(StepConfig{1e-3});
    State state = rig.start;
    State full_state = rig.start;
    std::string message;
    State held = state;
    int n = 0;
    while (message.empty() && n < 100) {
        static_cast<void>(full.step(full_integrator, full_state));
        held = state;
        try {
            static_cast<void>(provider.step(integrator, state));
        } catch (const SolverNonConvergenceError& error) {
            message = error.what();
        }
        ++n;
    }
    std::printf("ENG-025 rope return cap 1: step %d: %s\n", n, message.c_str());
    REQUIRE_FALSE(message.empty());
    CHECK(message.find("the taut set of rope 0 segments ") != std::string::npos);
    CHECK(message.find("smaller physics step") != std::string::npos);
    CHECK(full.outputs().rope_returns > 0);
    CHECK(state.q == held.q);
    CHECK(state.v == held.v);
    CHECK(state.t == held.t);
    config.rope_return_cap = 0;
    CHECK_THROWS_AS(MultibodyProvider(rig.model, config), mechsim::engine::InvalidConfigError);
}

// The least-index rule (rope.hpp, A set that comes back, 3) on a built problem: e = q - W K e_+ with W symmetric and
// positive definite and K positive, so one set agrees: segments 1 and 2, found by trying all eight. Changing every
// segment that disagrees at once goes round three sets for ever; changing the lowest alone ends on it. No rope is known
// that needs the rule, so the engine's step is not driven here, but the function it decides with.
TEST_CASE("changing one taut segment at a time ends where changing all at once goes round", "[ENG-047][ENG-025]") {
    using mechsim::engine::next_taut_set;
    using mechsim::engine::SegmentVerdict;
    using Set = std::vector<std::uint8_t>;
    Eigen::Matrix3d w;
    w << 31.0, -8.8, 16.0, -8.8, 3.0, -3.5, 16.0, -3.5, 11.0;
    const Eigen::Vector3d k(35.0, 53.0, 1.4);
    const Eigen::Vector3d q(-1.4, 0.61, -0.0093);
    REQUIRE(w(0, 0) > 0.0);
    REQUIRE(w.topLeftCorner<2, 2>().determinant() > 0.0);
    REQUIRE(w.determinant() > 0.0);
    const auto next = [&](const Set& set, bool one_at_a_time) {
        const Eigen::Vector3d pulls = k.cwiseProduct(Eigen::Vector3d(set[0], set[1], set[2]));
        const Eigen::Matrix3d system = Eigen::Matrix3d::Identity() + w * pulls.asDiagonal();
        const Eigen::Vector3d e = system.partialPivLu().solve(q);
        std::vector<SegmentVerdict> verdicts(3);
        for (std::size_t i = 0; i < 3; ++i) {
            verdicts[i].in_set = set[i];
            verdicts[i].by_length = 1;
            verdicts[i].judged = true;
            verdicts[i].stretch = e[static_cast<Eigen::Index>(i)];
        }
        return next_taut_set(verdicts, one_at_a_time);
    };
    std::vector<Set> agree;
    for (const std::uint8_t a : {std::uint8_t{0}, std::uint8_t{1}}) {
        for (const std::uint8_t b : {std::uint8_t{0}, std::uint8_t{1}}) {
            for (const std::uint8_t c : {std::uint8_t{0}, std::uint8_t{1}}) {
                const Set set{a, b, c};
                if (next(set, false) == set) {
                    agree.push_back(set);
                }
            }
        }
    }
    REQUIRE(agree == std::vector<Set>{Set{0, 1, 1}});
    Set at_once{0, 0, 0};
    std::vector<Set> met;
    while (std::find(met.begin(), met.end(), at_once) == met.end()) {
        met.push_back(at_once);
        at_once = next(at_once, false);
    }
    CHECK(next(at_once, false) != at_once);
    Set alone = at_once;
    int solves = 1;
    while (next(alone, true) != alone && solves <= 8) {
        alone = next(alone, true);
        ++solves;
    }
    std::printf("ENG-047 least index: all at once goes round after %d sets; one at a time ends in %d solves\n",
                static_cast<int>(met.size()), solves);
    CHECK(alone == agree[0]);
    CHECK(solves <= 8);
    // One segment not judged changes by its length beside the one judged that may; inside its band a segment stays.
    std::vector<SegmentVerdict> mixed(3);
    mixed[0].by_length = 1;
    mixed[1].judged = true;
    mixed[1].stretch = 1.0;
    mixed[2].judged = true;
    mixed[2].stretch = 1.0;
    CHECK(next_taut_set(mixed, true) == Set{1, 1, 0});
    CHECK(next_taut_set(mixed, false) == Set{1, 1, 1});
    mixed[1].band = 1.0;
    mixed[2].in_set = 1;
    mixed[2].stretch = -1.0;
    CHECK(next_taut_set(mixed, true) == Set{1, 0, 0});
}

// ===== Energy from nothing (brief M9-E3) ===================================
// What a rope's step makes from nothing, as a share of the energy of its own motion and stretch (rope.hpp, Energy from
// nothing).

// What a rope's step makes is what the energy gains where nothing else puts any in: gravity's work is exact at the
// step's velocity, and a body that turns adds nothing of its own when its inertia is the same about every axis (I w is
// then along w, and w^T I w / 2 the same at both ends of the step). So on points, on a trolley and on such bodies the
// shares times the ropes' own energies, both read from the states (own_energy, rope_rigs.hpp), add up to the gain.
//
// Two things stand between them. The engine leaves out the round-off of the stretches on purpose, per segment its dead
// band times k (e0 + e1 + band) and the pull. And both sides are sums read to units of 2^-53 of their terms: the
// energies of every body and segment at both ends of the step, the springs' from lengths, k e times the ends' places;
// and the work of what the solve leaves of the balance, of k times how far the ends move, over how far they move. Under
// 60 terms and 45 unknowns in these rigs, so the balance's units.
struct EnergyStep {
    double gain = 0.0;     // J
    double claimed = 0.0;  // the shares times the ropes' own energies, J
    double bound = 0.0;    // J
    double largest = 0.0;  // share
    bool every = true;     // every rope makes some: one that loses reads 0 and what it loses is not in claimed
};

std::vector<EnergyStep> watch_energy(const RopeRig& rig, double h, int steps) {
    MultibodyConfig config;
    config.rope_energy_limit = std::numeric_limits<double>::infinity();
    MultibodyProvider provider(rig.model, config);
    SemiImplicitEuler integrator(StepConfig{h});
    State state = rig.start;
    const auto terms = [&provider](const State& at) {
        double sum = 0.0;
        const auto bodies = provider.body_states(at.q, at.v);
        const auto speeds = mechsim::engine::test::com_velocities(provider, at);
        for (std::size_t b = 0; b < bodies.size(); ++b) {
            const auto& body = provider.model().bodies[b];
            const Eigen::Vector3d turning = bodies[b].spatial_velocity.head<3>();
            const Eigen::Vector3d place = mechsim::engine::test::body_point(bodies[b], body.com);
            sum += 0.5 * body.mass * speeds[b].squaredNorm() + 0.5 * body.inertia.norm() * turning.squaredNorm() +
                   body.mass * std::abs(provider.model().gravity.dot(place));
        }
        return sum;
    };
    std::vector<EnergyStep> out;
    double energy = mechanical_energy(provider, state);
    for (int n = 0; n < steps; ++n) {
        const State before = state;
        static_cast<void>(provider.step(integrator, state));
        EnergyStep step;
        double read = terms(before) + terms(state);
        for (std::size_t r = 0; r < rig.model.ropes.size(); ++r) {
            const double share = provider.outputs().ropes[r].energy_share;
            step.claimed += share * mechsim::engine::test::own_energy(provider, state, r);
            step.largest = std::max(step.largest, share);
            step.every = step.every && share > 0.0;
            for (const SegmentStep& seg : mechsim::engine::test::segment_steps(provider, before, state, h, r)) {
                const double e0 = std::max(seg.start / seg.stiffness, 0.0);
                const double e1 = std::max(seg.end, 0.0);
                const double l = rig.model.ropes[r].rest_length / rig.model.ropes[r].segments;
                const double pull = seg.stiffness * (std::abs(seg.stretch) + e0 * seg.transverse / l);
                step.bound += seg.band(h) * (seg.stiffness * (e0 + e1 + seg.band(h)) + pull);
                const double moved = h * seg.speeds;
                read += seg.stiffness * ((e0 + e1) * (seg.distance + moved) + moved * moved);
            }
        }
        step.bound += mechsim::engine::test::spec_tolerance::eng_047_round_off_units * std::ldexp(1.0, -53) * read;
        const double next = mechanical_energy(provider, state);
        step.gain = next - energy;
        energy = next;
        out.push_back(step);
    }
    return out;
}

struct EnergyRun {
    int gained = 0;        // steps in which every rope made some
    double largest = 0.0;  // share
    double worst = 0.0;    // of the bound
};

EnergyRun check_energy(const RopeRig& rig, double h, int steps) {
    EnergyRun out;
    for (const EnergyStep& step : watch_energy(rig, h, steps)) {
        out.largest = std::max(out.largest, step.largest);
        double off = step.gain - step.claimed;
        if (step.every) {
            ++out.gained;
            off = std::abs(off);
        }
        out.worst = std::max(out.worst, off / step.bound);
    }
    std::printf(
        "ENG-047 energy share, %s, h %g s: %d of %d steps gain in every rope, up to %.3f; off the states' by at "
        "most %.2f of the round-off\n",
        rig.name.c_str(), h, out.gained, steps, out.largest, out.worst);
    return out;
}

// The nodes' speeds, m/s, with one added along x that changes side from node to node.
void kick_nodes(RopeRig& rig, double speed, std::size_t r = 0) {
    const MultibodyProvider provider(rig.model);
    for (const Eigen::Index node : rig.model.ropes[r].nodes) {
        rig.start.v[provider.velocity_offset(node)] += speed;
        speed = -speed;
    }
}

// A load of the given mass held 3 cm off its center of mass by 0.3 m of undamped rope of eight segments, turning, from
// a trolley, from a heavy body 5 cm off its center that turns, from a body fixed to the world or from the world.
RopeRig turning_rig(int top, double mass) {
    RopeRig rig;
    rig.name = "turning load, top " + std::to_string(top);
    rig.model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
    const Eigen::Vector3d end(0.0, 0.0, -0.3);
    const Eigen::Vector3d arm(0.03, 0.0, 0.0);
    Rope rope = mechsim::engine::test::rig_rope(-1, 0, 8, 0.3, 0.0);
    if (top < 3) {
        rope.from_body = 0;
        rope.to_body = 1;
        rig.model.bodies.push_back(mechsim::engine::test::slide("top", -1, Eigen::Vector3d::UnitX(), 50.0));
    }
    if (top == 1) {
        rope.from_point = Eigen::Vector3d(0.0, 0.05, 0.0);
        rig.model.bodies[0].joint.type = JointType::Free;
        rig.model.bodies[0].joint.position = -rope.from_point;
    }
    if (top == 2) {
        rig.model.bodies[0].joint.type = JointType::Fixed;
    }
    const Eigen::Index load = add_bob(rig.model, end - arm, mass);
    rig.model.bodies.back().joint.type = JointType::Free;
    rope.to_point = arm;
    static_cast<void>(add_rope(rig.model, rope, Eigen::Vector3d::Zero(), end));
    for (std::size_t b = 0; b <= static_cast<std::size_t>(load); ++b) {
        rig.model.bodies[b].inertia = 2e-3 * rig.model.bodies[b].mass * Eigen::Matrix3d::Identity();
    }
    mechsim::engine::test::start_at_rest(rig);
    const MultibodyProvider provider(rig.model);
    const Eigen::Index at = provider.velocity_offset(load);
    rig.start.v.segment<6>(at) << 1.0, 0.5, -0.5, 3.0, 9.0, 6.0;
    if (top == 0) {
        rig.start.v[0] = 1.0;
    }
    if (top == 1) {
        rig.start.v.segment<6>(0) << 0.5, 0.0, 0.2, 2.0, 1.0, 3.0;
    }
    kick_nodes(rig, 5.0);
    return rig;
}

TEST_CASE("a rope's energy share is what the step adds to the ends and nodes it moves", "[ENG-047]") {
    RopeRig pair = mechsim::engine::test::falling_rig(0.3, 8);
    pair.model.ropes[0].damping = 0.0;
    const MultibodyProvider provider(pair.model);
    const auto start = provider.body_states(pair.start.q, pair.start.v);
    for (std::size_t b = 0; b < start.size(); ++b) {
        pair.start.v[provider.velocity_offset(static_cast<Eigen::Index>(b))] = 30.0 * (start[b].position.z() + 0.1);
    }
    kick_nodes(pair, 5.0);
    std::vector<RopeRig> rigs{pair};
    for (const int top : {0, 1, 2, 3}) {
        rigs.push_back(turning_rig(top, 0.2));
    }
    for (const RopeRig& rig : rigs) {
        CAPTURE(rig.name);
        const EnergyRun out = check_energy(rig, 1e-3, 400);
        CHECK(out.gained > 0);
        CHECK(out.largest > MultibodyConfig::default_rope_energy_limit);
        CHECK(out.worst <= 1.0);
    }
}

// A load two ropes hold loses its motion once: each rope takes the part its own pull has in the two. Drawn from a seed:
// a point of 0.1 to 3 kg on two undamped ropes of 4 to 8 segments from two points of the world, the nodes kicked.
RopeRig two_rope_rig(unsigned seed) {
    std::mt19937_64 generator(seed);
    const auto draw = [&generator](double low, double high) {
        return low + (high - low) * std::generate_canonical<double, 53>(generator);
    };
    RopeRig rig;
    rig.name = "a load on two ropes, " + std::to_string(seed);
    rig.model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
    const Eigen::Index load = add_bob(rig.model, Eigen::Vector3d::Zero(), std::pow(10.0, draw(-1.0, 0.5)));
    for (const double side : {-1.0, 1.0}) {
        const double length = draw(0.2, 0.5);
        Rope rope = mechsim::engine::test::rig_rope(-1, load, 4 + static_cast<int>(draw(0.0, 5.0)), length, 0.0);
        const double laid = length * draw(0.97, 1.0);
        const double x = side * draw(0.3, 1.0);
        rope.from_point = laid * Eigen::Vector3d(x, draw(-0.3, 0.3), 1.0).normalized();
        static_cast<void>(add_rope(rig.model, rope, rope.from_point, Eigen::Vector3d::Zero()));
    }
    mechsim::engine::test::start_at_rest(rig);
    rig.start.v.head<3>() << draw(-1.0, 1.0), draw(-1.0, 1.0), draw(-1.0, 1.0);
    kick_nodes(rig, draw(2.0, 6.0), 0);
    kick_nodes(rig, draw(2.0, 6.0), 1);
    return rig;
}

TEST_CASE("the ropes that end on one body share its loss", "[ENG-047]") {
    for (unsigned seed = 0; seed < 12; ++seed) {
        const RopeRig rig = two_rope_rig(seed);
        CAPTURE(rig.name);
        const EnergyRun out = check_energy(rig, 1e-3, 300);
        CHECK(out.gained > 0);
        CHECK(out.worst <= 1.0);
    }
    // Without gravity a second rope laid slack pulls nothing and its nodes rest: the load's loss and the gain are the
    // first one's, which the load draws taut.
    RopeRig slack = two_rope_rig(0);
    slack.model.gravity.setZero();
    slack.model.ropes[0].rest_length = slack.model.ropes[0].from_point.norm();
    slack.model.ropes[1].rest_length *= 1.5;
    slack.start.v.setZero();
    slack.start.v.head<3>() = -2.0 * slack.model.ropes[0].from_point.normalized();
    kick_nodes(slack, 5.0);
    int gained = 0;
    double worst = 0.0;
    for (const EnergyStep& step : watch_energy(slack, 1e-3, 100)) {
        if (step.claimed > 0.0) {
            ++gained;
            worst = std::max(worst, std::abs(step.gain - step.claimed) / step.bound);
        }
    }
    std::printf(
        "ENG-047 energy share, the second rope slack: %d of 100 steps gain, off by at most %.2f of the "
        "round-off\n",
        gained, worst);
    CHECK(gained > 0);
    CHECK(worst <= 1.0);
}

// The mass a body shows at a point r from its center of mass (rope.hpp, E): against the inverse of
// 1 / m - [r] I_c^-1 [r], and against the least of m abs(u + [r] w)^2 / 2 + w^T I_c w / 2 over w, which no drawn w goes
// below; a body without inertia only shows its mass along r. Round-off grows with how far the inertias differ, a factor
// of 10 here.
TEST_CASE("a rope's end counts with the least energy its body can have there", "[ENG-047]") {
    using mechsim::engine::rope_end_mass;
    using mechsim::engine::rope_motion_energy;
    using mechsim::engine::RopeMotionPoint;
    std::mt19937_64 generator(3);
    const auto draw = [&generator](double low, double high) {
        return low + (high - low) * std::generate_canonical<double, 53>(generator);
    };
    const auto vector = [&draw](double size) {
        const double x = draw(-size, size);
        const double y = draw(-size, size);
        return Eigen::Vector3d(x, y, draw(-size, size));
    };
    const double unit = 10.0 * mechsim::engine::test::spec_tolerance::eng_047_round_off_units * std::ldexp(1.0, -53);
    double worst = 0.0;
    std::vector<Eigen::Matrix3d> masses;
    for (int n = 0; n < 200; ++n) {
        const double mass = std::pow(10.0, draw(-2.0, 2.0));
        const double size = draw(0.01, 1.0);
        const Eigen::Vector3d arm = vector(size);
        const Eigen::Vector3d turned = vector(1.0);
        const Eigen::Matrix3d axes =
            Eigen::Quaterniond(1.0, turned.x(), turned.y(), turned.z()).normalized().toRotationMatrix();
        const double low = draw(0.1, 1.0);
        const Eigen::Vector3d about = mass * size * size * Eigen::Vector3d(low, draw(0.1, 1.0), 1.0);
        const Eigen::Matrix3d inertia = axes * about.asDiagonal() * axes.transpose();
        const Eigen::Matrix3d shown = rope_end_mass(mass, arm, inertia);
        const Eigen::Matrix3d cross = mechsim::engine::spatial::skew(arm);
        const Eigen::Matrix3d inverse =
            Eigen::Matrix3d::Identity() / mass - cross * inertia.partialPivLu().inverse() * cross;
        worst = std::max(worst, (shown * inverse - Eigen::Matrix3d::Identity()).norm() / unit);
        const Eigen::Vector3d u = vector(3.0);
        const double least = 0.5 * u.dot(shown * u);
        for (int k = 0; k < 20; ++k) {
            const Eigen::Vector3d w = vector(5.0 / size);
            const double held = 0.5 * mass * (u + arm.cross(w)).squaredNorm() + 0.5 * w.dot(inertia * w);
            CHECK(held >= least * (1.0 - unit));
        }
        CHECK(rope_end_mass(mass, Eigen::Vector3d::Zero(), inertia) == mass * Eigen::Matrix3d::Identity());
        const Eigen::Vector3d along = arm.normalized();
        worst = std::max(worst,
                         (rope_end_mass(mass, arm, Eigen::Matrix3d::Zero()) - mass * along * along.transpose()).norm() /
                             (mass * unit));
        masses.push_back(shown);
    }
    // Two ends alone move about each other with the reduced mass; held by the world they do with their own. A motion in
    // common adds nothing, however large: its square is what round-off is read from.
    for (std::size_t n = 0; n + 1 < masses.size(); n += 2) {
        const Eigen::Matrix3d& a = masses[n];
        const Eigen::Matrix3d& b = masses[n + 1];
        const Eigen::Vector3d u = vector(1.0);
        const Eigen::Vector3d common = vector(1.0);
        const std::vector<RopeMotionPoint> points{{common, a}, {common + u, b}};
        const double reduced = 0.5 * u.dot((a.inverse() + b.inverse()).inverse() * u);
        const double all = 0.5 * common.dot(a * common) + 0.5 * (common + u).dot(b * (common + u));
        worst = std::max(worst, std::abs(rope_motion_energy(points, false) - reduced) / (unit * all));
        worst = std::max(worst, std::abs(rope_motion_energy(points, true) - all) / (unit * all));
    }
    CHECK(rope_motion_energy({{Eigen::Vector3d::Ones(), Eigen::Matrix3d::Zero()}}, false) == 0.0);
    std::printf("ENG-047 mass a body shows at a rope's end: off by at most %.2f of the round-off\n", worst);
    CHECK(worst <= 1.0);
}

// Eight light segments and a light load on the end of a 50 kg rod that turns on a hinge. In its worst step the rope
// makes more than all the energy it had, a few hundredths of what the rod holds: weighed against both bodies it ran on.
// Weighed against its own motion the run ends once its set has come back; at 0.1 ms it runs and gains nothing.
TEST_CASE("a light rope on a heavy body that turns is weighed by its own motion", "[ENG-047]") {
    const double arm = 0.721;
    const double bar = 50.0;
    const double load = 0.277;
    const RopeRig rig = mechsim::engine::test::spinning_rod_rig(arm, 7.86, 8, 0.0, load, 0.12, 4.74e5, bar);
    MultibodyConfig unlimited;
    unlimited.rope_energy_limit = std::numeric_limits<double>::infinity();
    MultibodyProvider provider(rig.model, unlimited);
    SemiImplicitEuler integrator(StepConfig{1e-3});
    State state = rig.start;
    double energy = mechanical_energy(provider, state);
    double own = mechsim::engine::test::own_energy(provider, state);
    double most = 0.0;
    double had = 0.0;
    double both = 0.0;
    for (int n = 0; n < 250; ++n) {
        static_cast<void>(provider.step(integrator, state));
        const double next = mechanical_energy(provider, state);
        if (next - energy > most) {
            most = next - energy;
            had = own;
            const std::vector<mechsim::engine::BodyOutput>& bodies = provider.outputs().bodies;
            both = 0.5 * bar * arm * arm / 3.0 * state.v[0] * state.v[0] +
                   0.5 * load * bodies[1].origin_velocity.squaredNorm();
        }
        energy = next;
        own = mechsim::engine::test::own_energy(provider, state);
    }
    CHECK(most > had);
    CHECK(most < MultibodyConfig::default_rope_energy_limit * both);
    MultibodyProvider limited(rig.model);
    State held = rig.start;
    state = rig.start;
    std::string message;
    while (message.empty() && state.t < 0.25) {
        held = state;
        try {
            static_cast<void>(limited.step(integrator, state));
        } catch (const UnresolvedStepError& error) {
            message = error.what();
        }
    }
    std::printf("ENG-047 50 kg rod: a step makes %.3g J, the rope had %.3g J, with both bodies %.3g J\n  %s\n", most,
                had, both, message.c_str());
    CHECK(message.find("% of the energy of the rope's own motion and stretch from nothing (limit 10 %") !=
          std::string::npos);
    CHECK(state.q == held.q);
    CHECK(state.v == held.v);
    CHECK(state.t == held.t);
    MultibodyProvider fine(rig.model);
    SemiImplicitEuler short_step(StepConfig{1e-4});
    state = rig.start;
    const double began = mechanical_energy(fine, state);
    double rise = 0.0;
    double largest = 0.0;
    for (int n = 0; n < 2500; ++n) {
        static_cast<void>(fine.step(short_step, state));
        rise = std::max(rise, mechanical_energy(fine, state) - began);
        largest = std::max(largest, fine.outputs().ropes[0].energy_share);
    }
    CHECK(rise == 0.0);
    CHECK(largest <= MultibodyConfig::default_rope_energy_limit);
}

// A step's turn is of the segments that pull: on one taut segment d0 long the solved rates u give atan2(h u_t, d0 +
// h u_n), read here from the load's velocity after the step, which on a point is the solved one; a slack rope turns
// nothing, however fast its nodes cross.
TEST_CASE("a rope's turn in a step is of the segments that pull", "[ENG-047]") {
    const double h = 1e-3;
    const Rig taut = rig(1, 0.0, 0.0);
    MultibodyProvider provider(taut.model);
    SemiImplicitEuler integrator(StepConfig{h});
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
    state.v[provider.velocity_offset(taut.bob)] = 2.0;
    static_cast<void>(provider.step(integrator, state));
    const Eigen::Vector3d rate = state.v.segment<3>(provider.velocity_offset(taut.bob));
    CHECK(rate.x() > 0.0);
    CHECK(std::abs(provider.outputs().ropes[0].turn / std::atan2(h * rate.x(), rest - h * rate.z()) - 1.0) <=
          mechsim::engine::test::spec_tolerance::eng_047_force);

    const Rig loose = rig(8, 0.2, 0.0);
    MultibodyProvider slack(loose.model);
    state = State{slack.neutral_positions(), Eigen::VectorXd::Zero(slack.velocity_size()), 0.0};
    double across = 0.3;
    for (const Eigen::Index node : loose.nodes) {
        state.v[slack.velocity_offset(node)] = across;
        across = -across;
    }
    for (int n = 0; n < 20; ++n) {
        static_cast<void>(slack.step(integrator, state));
        CHECK(slack.outputs().ropes[0].max_tension == 0.0);
        CHECK(slack.outputs().ropes[0].turn == 0.0);
    }
}

// Two like the stage review's: a rod spun hard on a free hinge, light nodes on a stiff rope, a set that comes back in
// the first steps. At 1 ms they went from a few joules to thousands; now the run ends by name, the state as it was. At
// 0.1 ms they run and gain nothing.
TEST_CASE("a rope that gains energy from nothing ends the run once its set has come back", "[ENG-047][ENG-025]") {
    using mechsim::engine::test::spinning_rod_rig;
    for (const RopeRig& rig : {spinning_rod_rig(0.349, 17.1, 11, 8.9, 0.079, 0.107, 1.61e6),
                               spinning_rod_rig(0.156, 23.2, 11, 0.0, 1.08, 0.105, 1.34e6)}) {
        CAPTURE(rig.name);
        const auto run = [&rig](const MultibodyConfig& config, double h, int steps, double& rise, bool& kept) {
            MultibodyProvider provider(rig.model, config);
            SemiImplicitEuler integrator(StepConfig{h});
            State state = rig.start;
            const double first = mechanical_energy(provider, state);
            for (int n = 0; n < steps; ++n) {
                const State held = state;
                try {
                    static_cast<void>(provider.step(integrator, state));
                } catch (const UnresolvedStepError& error) {
                    kept = state.q == held.q && state.v == held.v && state.t == held.t;
                    return std::string(error.what());
                }
                rise = std::max(rise, mechanical_energy(provider, state) - first);
            }
            return std::string();
        };
        double rise = 0.0;
        bool kept = false;
        const std::string message = run(MultibodyConfig{}, 1e-3, 250, rise, kept);
        CHECK(kept);
        MultibodyConfig unlimited;
        unlimited.rope_energy_limit = std::numeric_limits<double>::infinity();
        double let_go = 0.0;
        CHECK(run(unlimited, 1e-3, 250, let_go, kept).empty());
        const double arm = rig.model.ropes[0].from_point.norm();
        const double began = 0.5 * rig.model.bodies[0].mass * arm * arm / 3.0 * rig.start.v[0] * rig.start.v[0];
        double fine = 0.0;
        CHECK(run(MultibodyConfig{}, 1e-4, 1000, fine, kept).empty());
        std::printf(
            "ENG-047 %s: %s\n  energy up to %.3g J over the start's before the end, %.3g J without the limit, "
            "%.3g J at 0.1 ms\n",
            rig.name.c_str(), message.c_str(), rise, let_go, fine);
        CHECK(message.find("rope 'sling'") != std::string::npos);
        CHECK(message.find("% of the energy of the rope's own motion and stretch from nothing") != std::string::npos);
        CHECK(message.find("smaller physics step (more substeps) or fewer segments") != std::string::npos);
        // More than all the motion it began with, the rod's m arm^2 / 3 at its rate.
        CHECK(let_go > began);
        CHECK(fine <= 0.0);
    }
}

// The rigs whose set comes back and whose answer stands run within the limit at 1 ms; a rope that gains energy with no
// set come back goes on as it always did, its share there to be reported.
TEST_CASE("the energy limit leaves alone what is within it and what no set came back in", "[ENG-047]") {
    using mechsim::engine::test::driven_rod_rig;
    using mechsim::engine::test::falling_rig;
    using mechsim::engine::test::four_bar_rig;
    using mechsim::engine::test::off_center_rig;
    const auto run = [](const RopeRig& rig, int steps, int& returned) {
        MultibodyProvider provider(rig.model);
        SemiImplicitEuler integrator(StepConfig{1e-3});
        State state = rig.start;
        double largest = 0.0;
        for (int n = 0; n < steps; ++n) {
            Eigen::VectorXd input = Eigen::VectorXd::Zero(provider.velocity_size());
            if (rig.inputs) {
                rig.inputs(n * 1e-3, provider, input);
            }
            provider.set_generalized_forces(input);
            static_cast<void>(provider.step(integrator, state));
            const mechsim::engine::RopeOutput& rope = provider.outputs().ropes[0];
            CHECK(rope.set_returned == (provider.outputs().rope_returns > 0));
            returned += static_cast<int>(rope.set_returned);
            largest = std::max(largest, rope.energy_share);
        }
        std::printf("ENG-047 %s: %d of %d steps came back, largest energy share %.3g\n", rig.name.c_str(), returned,
                    steps, largest);
        return largest;
    };
    for (const RopeRig& rig : {four_bar_rig(4, 20.0), off_center_rig(8, 20.0, 0.03, 0.35), driven_rod_rig(0.1, 4, 20.0),
                               falling_rig(0.3, 12)}) {
        CAPTURE(rig.name);
        int returned = 0;
        CHECK(run(rig, 450, returned) <= MultibodyConfig::default_rope_energy_limit);
        CHECK(returned > 0);
    }
    for (const unsigned seed : {57U, 355U}) {
        const RopeRig rig = mechsim::engine::test::random_rig(seed);
        CAPTURE(rig.name);
        int returned = 0;
        CHECK(run(rig, 1000, returned) > MultibodyConfig::default_rope_energy_limit);
        CHECK(returned == 0);
    }
    MultibodyConfig config;
    for (const double limit : {0.0, -0.1, std::numeric_limits<double>::quiet_NaN()}) {
        config.rope_energy_limit = limit;
        CHECK_THROWS_AS(MultibodyProvider(four_bar_rig(1, 0.0).model, config), mechsim::engine::InvalidConfigError);
    }
}
