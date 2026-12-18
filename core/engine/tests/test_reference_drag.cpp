#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <numbers>
#include <vector>

#include "mechsim/engine/drag.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/multibody_provider.hpp"
#include "mechsim/engine/rope.hpp"
#include "rope_helpers.hpp"

using mechsim::engine::Body;
using mechsim::engine::Drag;
using mechsim::engine::DragShape;
using mechsim::engine::IntegratorScheme;
using mechsim::engine::JointType;
using mechsim::engine::make_integrator;
using mechsim::engine::MultibodyModel;
using mechsim::engine::MultibodyProvider;
using mechsim::engine::Rope;
using mechsim::engine::SemiImplicitEuler;
using mechsim::engine::State;
using mechsim::engine::StepConfig;
using mechsim::engine::test::add_bob;

namespace {

constexpr double rho = 1.2;  // kg/m^3
constexpr double g = 9.81;   // m/s^2

Drag area_drag(double coefficient, double area) {
    Drag drag;
    drag.shape = DragShape::Area;
    drag.coefficient = coefficient;
    drag.area = area;
    return drag;
}

MultibodyModel point_model(double mass, const Drag& drag, const Eigen::Vector3d& gravity) {
    MultibodyModel model;
    model.gravity = gravity;
    model.air_density = rho;
    const Eigen::Index bob = add_bob(model, Eigen::Vector3d::Zero(), mass);
    model.bodies[static_cast<std::size_t>(bob)].drag = drag;
    return model;
}

// Static shape of a rope hung from the world origin, bob of mass m_b at its end, in a horizontal wind W along +x,
// gravity -z; all forces lie in the x-z plane. Segment s (1 = top) of rest length l, direction n_s = (sin t_s, 0,
// -cos t_s) from its upper to its lower end. At rest u = P (0 - w), so (drag.hpp, Rope segments) the segment's drag
// is F_s = c W^2 cos^2 t_s (cos t_s, 0, sin t_s), c = (1/2) rho C_d d l (normal to the segment, half at each end).
// With G_s = T_s n_s the force segment s exerts downward on its lower end's holder, the balance of each lower end is
//   bottom (mass m_b):  G_N = m_b g_vec + F_N / 2;
//   node j (mass m_n):  G_j = G_(j+1) + m_n g_vec + (F_j + F_(j+1)) / 2,   g_vec = (0, 0, -g),
// and n_j is G_j's direction: t_j solves t = atan2(G_x(t), -G_z(t)), a one-dimensional fixed point per segment from
// the bottom up (bisection on [0, pi / 2): G_x >= 0 and -G_z > 0 there). The stretched segment length is l (1 + T /
// EA) by the tension law at rest. Single segment (N = 1, no node): m_b g sin t = (c W^2 / 2) cos^2 t, so with a =
// c W^2 / 2, sin t = (sqrt(m_b^2 g^2 + 4 a^2) - m_b g) / (2 a).
struct HangingRope {
    std::vector<double> angles;          // t_s, top first, rad
    std::vector<Eigen::Vector3d> points;  // lower end of each segment, top first (the last is the bob)
    Eigen::Vector3d bottom = Eigen::Vector3d::Zero();
};

HangingRope hanging_shape(int segments, double bob_mass, double node_mass, double c, double wind, double rest,
                          double axial) {
    const double l = rest / segments;
    const auto drag = [&](double t) -> Eigen::Vector3d {
        return Eigen::Vector3d(std::cos(t), 0.0, std::sin(t)) * (c * wind * wind * std::cos(t) * std::cos(t));
    };
    const Eigen::Vector3d weight(0.0, 0.0, -g);
    const auto solve = [&](const Eigen::Vector3d& fixed) {
        double lo = 0.0;
        double hi = 0.5 * std::numbers::pi;
        for (int i = 0; i < 200; ++i) {
            const double mid = 0.5 * (lo + hi);
            const Eigen::Vector3d sum = fixed + (0.5 * drag(mid));
            if (std::atan2(sum.x(), -sum.z()) > mid) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        return 0.5 * (lo + hi);
    };
    HangingRope out;
    out.angles.assign(static_cast<std::size_t>(segments), 0.0);
    std::vector<double> tension(static_cast<std::size_t>(segments), 0.0);
    Eigen::Vector3d below = bob_mass * weight;
    for (int s = segments - 1; s >= 0; --s) {
        const double t = solve(below);
        out.angles[static_cast<std::size_t>(s)] = t;
        const Eigen::Vector3d held = below + (0.5 * drag(t));
        tension[static_cast<std::size_t>(s)] = held.norm();
        below = held + (node_mass * weight) + (0.5 * drag(t));
    }
    for (int s = 0; s < segments; ++s) {
        const double t = out.angles[static_cast<std::size_t>(s)];
        const double length = l * (1.0 + (tension[static_cast<std::size_t>(s)] / axial));
        out.bottom += length * Eigen::Vector3d(std::sin(t), 0.0, -std::cos(t));
        out.points.push_back(out.bottom);
    }
    return out;
}

}  // namespace

TEST_CASE("drag reference: a falling body reaches sqrt(2 m g / (rho C_d A)) at two step sizes", "[ENG-053][reference]") {
    // Continuous: m v' = -m g + c v^2 (falling, v < 0 up), v(t) = -v_t tanh(g t / v_t), v_t = sqrt(m g / c),
    // c = (1/2) rho C_d A; after 20 time constants tau = v_t / g the gap is 2 exp(-40) v_t. Scheme: m (v_1 - v_0) =
    // -h m g - h c abs(v_0) v_1, whose fixed point v_1 = v_0 = -v* has c v*^2 = m g exactly: the scheme's terminal
    // speed is the closed form's. Near it the error e contracts per step by (m^2 - h^2 c m g) / (m + h c v*)^2 =
    // (1 - h^2 / tau^2) / (1 + h / tau)^2, about 1 - 2 h / tau, the tanh approach's exp(-2 t / tau): after 20 tau about
    // exp(-40) v_t, far below 1e-9 relative, so 1e-9 (the spec's 1 percent is the outer bound) holds at h = 1 ms and
    // 4 ms (h / tau = 3e-3 at most). On the second-order tier (brief M4-E12c, ADR 0017 "Gantry and suite cases on the
    // tier"): the residual takes the law c abs(v) v exactly at both evaluation points, so a step from v = -v_t with
    // a = 0 has a zero residual and stays: the same fixed point; the tier is A-stable on the overdamped approach
    // (x = h / tau at most 3e-3), so the gap decays at the continuous rate, exp(-2 t / tau), the same 1e-9.
    const double mass = 1.0;
    const double coefficient = 1.0;
    const double area = 0.1;
    const double c = 0.5 * rho * coefficient * area;
    const double terminal = std::sqrt(mass * g / c);
    const double tau = terminal / g;
    for (const IntegratorScheme scheme : {IntegratorScheme::BackwardEuler, IntegratorScheme::GeneralizedAlpha}) {
        for (const double h : {1e-3, 4e-3}) {
            MultibodyProvider provider(point_model(mass, area_drag(coefficient, area), Eigen::Vector3d(0.0, 0.0, -g)));
            StepConfig config;
            config.h = h;
            config.scheme = scheme;
            const std::unique_ptr<mechsim::engine::Integrator> integrator = make_integrator(config, provider);
            State state{provider.neutral_positions(), Eigen::VectorXd::Zero(3), 0.0};
            const int steps = static_cast<int>(std::ceil(20.0 * tau / h));
            for (int n = 0; n < steps; ++n) {
                provider.step(*integrator, state);
            }
            const double measured = -state.v[2];
            std::printf("terminal speed (scheme %d) h = %g s: closed form %.12f m/s, measured %.12f m/s\n",
                        static_cast<int>(scheme), h, terminal, measured);
            CHECK(std::abs(measured - terminal) <= 1e-9 * terminal);
            CHECK(state.v[0] == 0.0);
            CHECK(state.v[1] == 0.0);
        }
    }
}

TEST_CASE("drag reference: drag alone is exact, v_k = v_0 / (1 + k c v_0 h / m)", "[ENG-053][reference]") {
    // dv/dt = -(c / m) v^2 has v(t) = v_0 / (1 + c v_0 t / m); the secant step m (v_1 - v_0) = -h c v_0 v_1 gives
    // v_1 = v_0 / (1 + c v_0 h / m), and composing k steps gives v(t_k) exactly (drag.hpp (2)): asserted to 1e-12
    // relative (round-off about k eps) for k up to 1000. Distance: x(t) = (m / c) ln(1 + c v_0 t / m); the scheme's
    // x_k = h sum_(j = 1..k) v_j is the right rectangle rule of the decreasing v(t), so
    //   x(t_k) - h (v_0 - v_k) <= x_k <= x(t_k).
    const double mass = 0.5;
    const double coefficient = 0.9;
    const double area = 0.02;
    const double c = 0.5 * rho * coefficient * area;
    const double v0 = 15.0;
    MultibodyProvider provider(point_model(mass, area_drag(coefficient, area), Eigen::Vector3d::Zero()));
    SemiImplicitEuler integrator(StepConfig{});
    const double h = integrator.config().h;
    State state{provider.neutral_positions(), Eigen::Vector3d(v0, 0.0, 0.0), 0.0};
    double worst = 0.0;
    for (int k = 1; k <= 1000; ++k) {
        provider.step(integrator, state);
        const double expected = v0 / (1.0 + (k * c * v0 * h / mass));
        worst = std::max(worst, std::abs(state.v[0] - expected) / expected);
    }
    const double t = 1000 * h;
    const double distance = (mass / c) * std::log(1.0 + (c * v0 * t / mass));
    const double end = v0 / (1.0 + (c * v0 * t / mass));
    std::printf("drag alone: worst relative speed error %.3e; distance closed form %.12f m, measured %.12f m\n",
                worst, distance, state.q[0]);
    CHECK(worst <= 1e-12);
    CHECK(state.q[0] <= distance);
    CHECK(state.q[0] >= distance - (h * (v0 - end)));
    CHECK(state.v[1] == 0.0);
    CHECK(state.v[2] == 0.0);
}

TEST_CASE("drag reference: a point pendulum's 1 / amplitude grows by (4 / 3) rho C_d A L / m per cycle",
          "[ENG-053][reference]") {
    // Bob m on a rigid massless link L (revolute, com at L, inertia about the com 1e-10 kg m^2: I = m L^2 to 1e-9),
    // small angle. Energy E = (1/2) m L^2 w^2 Theta^2; the drag takes the integral of c abs(v)^3 per period with v =
    // L Theta w cos(w t), and the integral of abs(cos)^3 over a period is (8 / 3) / w, so dE = -(8 / 3) c L^3 w^2
    // Theta^3 per cycle, d Theta = dE / (m L^2 w^2 Theta) = -kappa Theta^2, kappa = (8 / 3) c L / m = (4 / 3) rho C_d A
    // L / m: 1 / Theta_n = 1 / Theta_0 + n kappa (to first order in kappa Theta per cycle; here kappa Theta_0 = 0.032,
    // second order about 0.1 percent). Scheme's own loss: gravity is explicit (in the bias), so the undamped step is
    // symplectic Euler, whose amplitude has no secular loss (ruling 45's (1 + x^2)^(-pi / atan x) is the loss of the
    // modes through K, not this one): r = 1 and the combined form 1 / Theta_n = (1 / Theta_0 + kappa / (1 - r))
    // r^(-n) - kappa / (1 - r) reduces to the line. A control run without drag measures the scheme's loss per cycle,
    // asserted under a tenth of the drag term kappa Theta_0. Amplitude: abs(theta) at each turning point (half
    // cycles, kappa / 2 each by symmetry); finite amplitude and the O(w h) oscillation of the symplectic amplitude
    // (1.6e-3) sit well inside the 1 percent on 1 / Theta_n and the 5 percent on the slope (the spec's). On the
    // second-order tier (brief M4-E12c) gravity is a bias without a Jacobian: its loss per period (pi / 3) x_b^3 with
    // x_b = sqrt(g / L) h = 3.13e-3 is 3.2e-8 (ADR 0017), the control's scheme loss again far below the tenth.
    const double mass = 0.1;
    const double length = 1.0;
    const double coefficient = 1.0;
    const double area = 0.02;
    const double theta0 = 0.1;
    const int cycles = 24;
    const double kappa = (4.0 / 3.0) * rho * coefficient * area * length / mass;
    const auto run = [&](bool drag, IntegratorScheme scheme) {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d(0.0, -g, 0.0);
        model.air_density = rho;
        Body bob;
        bob.name = "bob";
        bob.joint.type = JointType::Revolute;
        bob.joint.axis = Eigen::Vector3d::UnitZ();
        bob.mass = mass;
        bob.com = Eigen::Vector3d(0.0, -length, 0.0);
        bob.inertia = 1e-10 * Eigen::Matrix3d::Identity();
        if (drag) {
            bob.drag = area_drag(coefficient, area);
        }
        model.bodies.push_back(bob);
        MultibodyProvider provider(model);
        StepConfig config;
        config.scheme = scheme;
        const std::unique_ptr<mechsim::engine::Integrator> integrator = make_integrator(config, provider);
        State state{Eigen::VectorXd::Constant(1, theta0), Eigen::VectorXd::Zero(1), 0.0};
        std::vector<double> turning{theta0};
        double previous = 0.0;
        while (static_cast<int>(turning.size()) <= 2 * cycles) {
            provider.step(*integrator, state);
            if (previous != 0.0 && ((previous > 0.0) != (state.v[0] > 0.0))) {
                turning.push_back(std::abs(state.q[0]));
            }
            previous = state.v[0];
        }
        return turning;
    };
    for (const IntegratorScheme scheme : {IntegratorScheme::BackwardEuler, IntegratorScheme::GeneralizedAlpha}) {
        const std::vector<double> control = run(false, scheme);
        const std::vector<double> damped = run(true, scheme);
        const double scheme_loss = 1.0 - std::pow(control.back() / theta0, 1.0 / cycles);
        const double drag_term = kappa * theta0;
        std::printf("pendulum (scheme %d): scheme loss per cycle %.3e, drag term kappa Theta_0 %.3e\n",
                    static_cast<int>(scheme), scheme_loss, drag_term);
        CHECK(std::abs(scheme_loss) <= 0.1 * drag_term);
        double worst = 0.0;
        for (std::size_t n = 0; n < damped.size(); ++n) {
            const double predicted = (1.0 / theta0) + (0.5 * static_cast<double>(n) * kappa);
            worst = std::max(worst, std::abs((1.0 / damped[n]) - predicted) / predicted);
        }
        const double slope = ((1.0 / damped.back()) - (1.0 / theta0)) / cycles;
        std::printf("pendulum (scheme %d): kappa closed form %.6f per cycle, measured slope %.6f; worst gap %.3e\n",
                    static_cast<int>(scheme), kappa, slope, worst);
        CHECK(worst <= 0.01);
        CHECK(std::abs(slope - kappa) <= 0.05 * kappa);
    }
}

TEST_CASE("drag reference: a rope hanging in a horizontal wind takes its static shape", "[ENG-053][reference]") {
    // Shape derived in hanging_shape (cross-flow drag of each segment, half at each end; the world takes the top
    // half). At rest the scheme's step is its static balance (v = 0 is a fixed point exactly where the residual
    // vanishes), so the run settles onto the closed-form statics. The run starts from that shape and steps 40 s: if
    // the engine's equilibrium were elsewhere by delta, the state would move to it, the swing decaying through the
    // drag's own linear damping about the wind (k = c abs(u), time constant m / k about 3 s for the bob here) and the
    // rope damping, leaving under exp(-13) delta of the start: the gap measured is the engine's equilibrium against
    // the closed form. Asserted 1e-7 rad on the bottom segment's angle and 1e-7 m on the bottom point, with the
    // speeds below 1e-6 m/s (settled); N = 1 also against the closed form sin t above. (The static start, ENG-054,
    // is not used: it refuses a stiff rope under any side load, wind or dead force, for N = 2 and 4, its difference
    // noise covering the segments' T / d; the adapter refuses rope drag in a wind under a static start by name.)
    // On the second-order tier (brief M4-E12c) the same: v = 0 with a = 0 at the static balance has a zero residual,
    // and the decay is the drag's and the rope's own damping (no numerical loss needed); the rope stays taut, so no
    // segment changes class.
    const double bob_mass = 0.1;
    const double mu = 0.01;
    const double rest = 1.0;
    const double axial = 1e6;
    const double diameter = 0.01;
    const double coefficient = 1.2;
    const double wind = 10.0;
    for (const IntegratorScheme scheme : {IntegratorScheme::BackwardEuler, IntegratorScheme::GeneralizedAlpha}) {
        for (const int segments : {1, 2, 4}) {
            const double l = rest / segments;
            const double c = 0.5 * rho * coefficient * diameter * l;
            MultibodyModel model;
            model.gravity = Eigen::Vector3d(0.0, 0.0, -g);
            model.air_density = rho;
            model.wind = Eigen::Vector3d(wind, 0.0, 0.0);
            // Hung straight at its static stretch so every segment starts taut (the static start needs the segments'
            // geometric stiffness T / d across them to hold the bob sideways).
            const double hung = rest + (g * rest * (bob_mass + (0.5 * mu * rest)) / axial);
            const Eigen::Index bob = add_bob(model, Eigen::Vector3d(0.0, 0.0, -hung), bob_mass);
            Rope rope;
            rope.to_body = bob;
            rope.segments = segments;
            rope.axial_rigidity = axial;
            rope.damping = 10.0;
            rope.mass_per_length = mu;
            rope.rest_length = rest;
            rope.drag_coefficient = coefficient;
            rope.diameter = diameter;
            static_cast<void>(add_rope(model, rope, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, -hung)));
            const double end_mass = bob_mass + (0.5 * mu * l);
            const HangingRope shape = hanging_shape(segments, end_mass, mu * l, c, wind, rest, axial);
            MultibodyProvider provider(model);
            State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
            const auto place = [&](Eigen::Index body, const Eigen::Vector3d& point) {
                state.q.segment<3>(provider.position_offset(body)) =
                    point - provider.model().bodies[static_cast<std::size_t>(body)].joint.position;
            };
            for (int s = 0; s + 1 < segments; ++s) {
                place(provider.model().ropes[0].nodes[static_cast<std::size_t>(s)],
                      shape.points[static_cast<std::size_t>(s)]);
            }
            place(bob, shape.bottom);
            StepConfig config;
            config.scheme = scheme;
            const std::unique_ptr<mechsim::engine::Integrator> integrator = make_integrator(config, provider);
            int most_smooth_iterations = 0;
            long total_smooth_iterations = 0;
            for (int n = 0; n < 40000; ++n) {
                const mechsim::engine::StepHealth health = provider.step(*integrator, state);
                most_smooth_iterations = std::max(most_smooth_iterations, health.smooth_iterations);
                total_smooth_iterations += health.smooth_iterations;
            }
            std::printf("rope in wind (scheme %d) N = %d: smooth iterations at most %d a step, %.2f a step on average "
                        "(cap %d)\n",
                        static_cast<int>(scheme), segments, most_smooth_iterations,
                        static_cast<double>(total_smooth_iterations) / 40000.0, provider.unilateral_pass_cap());
            CHECK(state.v.cwiseAbs().maxCoeff() <= 1e-6);
            const Eigen::Vector3d bottom = provider.model().bodies[static_cast<std::size_t>(bob)].joint.position +
                                           state.q.segment<3>(provider.position_offset(bob));
            Eigen::Vector3d above = Eigen::Vector3d::Zero();
            if (segments > 1) {
                const Eigen::Index node = provider.model().ropes[0].nodes.back();
                above = provider.model().bodies[static_cast<std::size_t>(node)].joint.position +
                        state.q.segment<3>(provider.position_offset(node));
            }
            const Eigen::Vector3d last = bottom - above;
            const double angle = std::atan2(last.x(), -last.z());
            const double expected = shape.angles.back();
            std::printf("rope in wind (scheme %d) N = %d: bottom angle closed form %.9f rad, measured %.9f rad\n",
                        static_cast<int>(scheme), segments, expected, angle);
            CHECK(std::abs(angle - expected) <= 1e-7);
            CHECK((bottom - shape.bottom).norm() <= 1e-7);
            if (segments == 1) {
                const double a = 0.5 * c * wind * wind;
                const double weight = end_mass * g;
                const double closed = std::asin((std::sqrt((weight * weight) + (4.0 * a * a)) - weight) / (2.0 * a));
                CHECK(std::abs(expected - closed) <= 1e-12);
            }
        }
    }
}
