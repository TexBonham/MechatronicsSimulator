#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

#include "contact_helpers.hpp"
#include "energy_helpers.hpp"
#include "mechsim/engine/collision.hpp"
#include "mechsim/engine/contact.hpp"
#include "mechsim/engine/engine_error.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/multibody_provider.hpp"
#include "mechsim/engine/transmission.hpp"

using namespace mechsim::engine;
using namespace mechsim::engine::test;

// Second-order tier, unilateral elements (ENG-055, ADR 0017, brief M4-E12b): soft contact, joint limits, the screw
// lock row, joint and contact friction in the coupled solve (derivation in generalized_alpha.cpp, rows in
// multibody_provider.cpp). Tolerances in docs/spec/eng.md, Second-order tier, unilateral oracles; h = 1 ms, rho_inf 0.5.

namespace {

constexpr double h = 1e-3;
constexpr double gravity = 9.81;
constexpr double radius = 0.05;

StepConfig tier_config() {
    StepConfig config;
    config.h = h;
    config.scheme = IntegratorScheme::GeneralizedAlpha;
    return config;
}

ContactModel contact_with(std::vector<Geometry> geometries, double stiffness, double damping, double friction) {
    ContactModel m;
    m.geometries = std::move(geometries);
    m.default_parameters.stiffness = stiffness;
    m.default_parameters.damping = damping;
    m.default_parameters.friction = friction;
    return m;
}

Geometry sphere_on(Eigen::Index body) {
    Geometry g = geometry("sphere", body);
    g.radius = radius;
    return g;
}

Geometry box_on(Eigen::Index body, const Eigen::Vector3d& half) {
    Geometry g = geometry("box", body);
    g.size = 2.0 * half;
    return g;
}

Body slide_body(std::string name, Eigen::Index parent, const Eigen::Vector3d& axis, double mass) {
    Body b;
    b.name = std::move(name);
    b.parent = parent;
    b.joint.type = JointType::Prismatic;
    b.joint.axis = axis;
    b.mass = mass;
    b.inertia = 1e-3 * Eigen::Matrix3d::Identity();
    return b;
}

// One body on a vertical prismatic joint (its coordinate the com height), gravity -z.
MultibodyModel vertical(double mass) {
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
    model.bodies.push_back(slide_body("mass", -1, Eigen::Vector3d::UnitZ(), mass));
    return model;
}

// Elastic energy of every penetrating point: sum w K_n d^2 / 2 (contact.hpp), geometries posed from body_states.
double elastic_energy(const MultibodyProvider& provider, const State& state) {
    const ContactModel& contacts = provider.contact_model();
    const std::vector<BodyOutput> bodies = provider.body_states(state.q, state.v);
    std::vector<Pose> poses;
    for (const Geometry& g : contacts.geometries) {
        Eigen::Matrix3d r = g.orientation.toRotationMatrix();
        Eigen::Vector3d p = g.position;
        if (g.body >= 0) {
            const BodyOutput& b = bodies[static_cast<std::size_t>(g.body)];
            const Eigen::Matrix3d rb = b.orientation.toRotationMatrix();
            p = b.position + (rb * g.position);
            r = rb * r;
        }
        poses.push_back(pose_at(p, r));
    }
    double energy = 0.0;
    const auto n = static_cast<Eigen::Index>(contacts.geometries.size());
    for (Eigen::Index i = 0; i < n; ++i) {
        for (Eigen::Index j = i + 1; j < n; ++j) {
            const Geometry& a = contacts.geometries[static_cast<std::size_t>(i)];
            const Geometry& b = contacts.geometries[static_cast<std::size_t>(j)];
            if (a.body == b.body) {
                continue;
            }
            const double k = contact_parameters(contacts, a.material, b.material).stiffness;
            for (const ContactPoint& c : collide(to_shape(a, i), poses[static_cast<std::size_t>(i)], to_shape(b, j),
                                                 poses[static_cast<std::size_t>(j)])) {
                if (c.depth > 0.0) {
                    energy += 0.5 * c.weight * k * c.depth * c.depth;
                }
            }
        }
    }
    return energy;
}

double total_energy(const MultibodyProvider& provider, const State& state) {
    return mechanical_energy(provider, state) + elastic_energy(provider, state);
}

double normal_force(const MultibodyProvider& provider) {
    double sum = 0.0;
    for (const ContactOutput& c : provider.outputs().contacts) {
        sum -= c.force.dot(c.normal);
    }
    return sum;
}

bool same_state(const State& a, const State& b) {
    return a.t == b.t && (a.q.array() == b.q.array()).all() && (a.v.array() == b.v.array()).all();
}

void set_free(State& state, const Eigen::Vector3d& position, const Eigen::Matrix3d& rotation) {
    state.q.head<3>() = position;
    const Eigen::Quaterniond r(rotation);
    state.q.segment<4>(3) << r.w(), r.x(), r.y(), r.z();
}

Eigen::Vector3d com_velocity(const MultibodyProvider& provider, const State& state, Eigen::Index body) {
    const BodyOutput out = provider.body_states(state.q, state.v)[static_cast<std::size_t>(body)];
    return point_velocity(out, provider.model().bodies[static_cast<std::size_t>(body)].com);
}

}  // namespace

// ===== Limits and rest ======================================================

TEST_CASE("unilateral: a mass dropped 1 cm onto its lower limit lands on the bound with no rebound", "[ENG-055][ENG-013]") {
    // Oracle 1 (ADR 0017, Limit landing; ruling 43). The limit row is rigid with target s v >= -max(gap, 0) / h on the
    // backward Euler normal position q_n + h v_{n+1}: the landing step ends at q_n - gap = bound in exact arithmetic
    // (set exactly), the next step's target is 0 so v = 0 exactly and q stays; the row pushes only, so v never turns
    // positive. Rest: q = v = 0 exactly.
    MultibodyModel model = vertical(1.0);
    model.bodies[0].joint.lower = Eigen::VectorXd::Constant(1, 0.0);
    MultibodyProvider provider(model);
    GeneralizedAlpha integrator(tier_config());
    State state{Eigen::VectorXd::Constant(1, 0.01), Eigen::VectorXd::Zero(1), 0.0};
    int landing = -1;
    for (int n = 0; n < 1000; ++n) {
        static_cast<void>(provider.step(integrator, state));
        REQUIRE(state.q[0] >= 0.0);
        if (landing < 0 && provider.outputs().joints[0].limit_force[0] > 0.0) {
            landing = n;
        }
        if (landing >= 0) {
            REQUIRE(state.q[0] == 0.0);
            REQUIRE(state.v[0] <= 0.0);
        }
    }
    std::printf("limit landing at step %d (free fall sqrt(2 H / g) = %.1f steps), final q %g v %g\n", landing,
                std::sqrt(2.0 * 0.01 / gravity) / h, state.q[0], state.v[0]);
    CHECK(landing >= 0);
    CHECK(state.q[0] == 0.0);
    CHECK(state.v[0] == 0.0);
    CHECK(std::abs(provider.outputs().joints[0].limit_force[0] - gravity) <= 1e-9 * gravity);
}

TEST_CASE("unilateral: a sphere at rest on soft contact stays at rest carrying its weight", "[ENG-055][ENG-021]") {
    // Oracle 3, one coordinate (ADR 0017, Rest on soft contact). At the static depth d* = m g / K_n with v = 0 the
    // smooth start is a_0 = -g (contact is not smooth) and the smooth step gives da = 0; the normal row's law with
    // u = v_{n+1}: m (v - v_p) = h (K_n (d* - h v) - C_n v) with v_p = -h g has v = 0 as its solution, since
    // K_n d* = m g. So v = 0 (to the rounding of m g against K_n d*) and lambda = m g every step.
    const double mass = 1.0;
    const double k = 1e5;
    MultibodyProvider provider(vertical(mass));
    provider.set_contact_model(contact_with({sphere_on(0), floor_plane()}, k, 1e3, 0.0));
    GeneralizedAlpha integrator(tier_config());
    const double depth = mass * gravity / k;
    State state{Eigen::VectorXd::Constant(1, radius - depth), Eigen::VectorXd::Zero(1), 0.0};
    double largest = 0.0;
    double load = 0.0;
    for (int n = 0; n < 1000; ++n) {
        static_cast<void>(provider.step(integrator, state));
        largest = std::max(largest, std::abs(state.v[0]));
        load = std::max(load, std::abs(normal_force(provider) / (mass * gravity) - 1.0));
    }
    std::printf("rest, one coordinate: largest speed %.3e m/s (%.3e h g), load error %.3e\n", largest,
                largest / (h * gravity), load);
    CHECK(largest <= 1e-12 * h * gravity);
    CHECK(load <= 1e-12);
}

TEST_CASE("unilateral: a block on a 30 degree incline held by a horizontal spring rests", "[ENG-055][ENG-021]") {
    // Oracle 3, two coordinates. Body A slides along x on a spring k (rest 0), body B along z on A and carries the
    // sphere; the incline's normal n = (sin a, 0, cos a). Balance: N cos a = m_B g, N sin a = k x: x* = m_B g tan a /
    // k, d* = N / K_n, and the sphere's centre at n . p = r - d*. With the static start (smooth start a_0 = M^-1 (f - c)
    // = -M^-1 G^T N, inside P's range) the step reproduces the rest to round-off (ADR: 3.3e-13 h g, asserted
    // 1e-10 h g); with the filtered start a_0 carries h K v_0 = 0 too but A = M + h^2 K differs from M in the spring
    // direction, which the row absorbs within the step (ADR 1.4e-5 h g, asserted 1e-4 h g). Load N within 1e-6.
    const double angle = std::numbers::pi / 6.0;
    const double spring = 100.0;
    const double k = 1e5;
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
    model.bodies.push_back(slide_body("cart", -1, Eigen::Vector3d::UnitX(), 1.0));
    model.bodies[0].joint.stiffness = Eigen::VectorXd::Constant(1, spring);
    model.bodies.push_back(slide_body("block", 0, Eigen::Vector3d::UnitZ(), 1.0));
    const double load = gravity / std::cos(angle);
    const double x = gravity * std::tan(angle) / spring;
    const double depth = load / k;
    const double z = (radius - depth - (x * std::sin(angle))) / std::cos(angle);
    for (const bool marked : {true, false}) {
        MultibodyProvider provider(model);
        provider.set_contact_model(contact_with(
            {sphere_on(1), floor_plane(rotation_about(Eigen::Vector3d::UnitY(), angle))}, k, 1e3, 0.0));
        GeneralizedAlpha integrator(tier_config());
        State state{Eigen::Vector2d(x, z), Eigen::VectorXd::Zero(2), 0.0};
        if (marked) {
            provider.mark_static_start(state);
        }
        double largest = 0.0;
        double error = 0.0;
        for (int n = 0; n < 1000; ++n) {
            static_cast<void>(provider.step(integrator, state));
            largest = std::max(largest, state.v.cwiseAbs().maxCoeff());
            error = std::max(error, std::abs(normal_force(provider) / load - 1.0));
        }
        std::printf("incline rest, static start %d: largest speed %.3e h g, load error %.3e\n",
                    static_cast<int>(marked), largest / (h * gravity), error);
        if (marked) {
            CHECK(largest <= 1e-10 * h * gravity);
        } else {
            CHECK(largest <= 1e-4 * h * gravity);
        }
        CHECK(error <= 1e-6);
    }
}

// ===== Energy on soft contact ===============================================

TEST_CASE("unilateral: a sphere dropped 1 cm onto soft contact never gains energy", "[ENG-055][ENG-020]") {
    // Oracle 2 (ADR 0017, Comparison; ruling 66). Along the normal the position is backward Euler's and the point is
    // active by its end depth (a landing step carries the spring from the virtual start depth d_n < 0): with V(d) =
    // K_n max(d, 0)^2 / 2 convex, the impulse h K_n d_{n+1} does work -K_n d_{n+1} (d_{n+1} - d_n) <= V(d_n) -
    // V(d_{n+1}), the damper only removes energy, and gravity on the backward Euler position loses m g^2 h^2 / 2 per
    // step; free flight is Newmark's, exact for constant g. So E = T + m g (z - r) + V never rises: asserted 1e-9 of
    // E_0 = m g H (ADR 1.1e-15), x_c = sqrt(K_n / m) h in {1, 10, 100}, damping ratio 0 and 0.5, 2 s.
    const double mass = 1.0;
    const double drop = 0.01;
    for (const double x : {1.0, 10.0, 100.0}) {
        for (const double zeta : {0.0, 0.5}) {
            const double k = x * x * mass / (h * h);
            MultibodyProvider provider(vertical(mass));
            provider.set_contact_model(contact_with({sphere_on(0), floor_plane()}, k, 2.0 * zeta * std::sqrt(k * mass), 0.0));
            GeneralizedAlpha integrator(tier_config());
            State state{Eigen::VectorXd::Constant(1, radius + drop), Eigen::VectorXd::Zero(1), 0.0};
            const double start = total_energy(provider, state);
            double rise = 0.0;
            int passes = 0;
            for (int n = 0; n < 2000; ++n) {
                passes = std::max(passes, provider.step(integrator, state).unilateral_passes);
                rise = std::max(rise, total_energy(provider, state) - start);
            }
            const double scale = mass * gravity * drop;
            std::printf("soft drop x_c %g zeta %g: largest rise %.3e of m g H, most passes %d, final z - r %.3e\n", x,
                        zeta, rise / scale, passes, state.q[0] - radius);
            CHECK(rise <= 1e-9 * scale);
        }
    }
}

TEST_CASE("unilateral: a body on a stiff smooth spring riding a body in contact gains no energy", "[ENG-055][ENG-020]") {
    // Oracle 4 (ADR 0017, Why coupled, not split). Body A (1 kg, the sphere) on a vertical slide, body B (1 kg) on a
    // slide on A with a joint spring k_s = x_s^2 m / h^2, unstressed in free fall; dropped 1 cm. The coupled solve has
    // the smooth spring see the end state (K h dv in the smooth balance) and the contact see the smooth increment
    // (gamma h G da in the row): the split's energy source (ADR: 3.0e3 times 2 m g H) is absent. Asserted: no rise
    // beyond 1e-9 of 2 m g H over 1 s (ADR 0). The engine has no seam that splits the solve in a few lines (the
    // coupling terms are in one Schur complement), so the split control is not run here.
    const double mass = 1.0;
    const double drop = 0.01;
    for (const double xs : {0.1, 10.0, 100.0}) {
        for (const double xc : {1.0, 100.0}) {
            MultibodyModel model = vertical(mass);
            model.bodies.push_back(slide_body("rider", 0, Eigen::Vector3d::UnitZ(), mass));
            model.bodies[1].joint.stiffness = Eigen::VectorXd::Constant(1, xs * xs * mass / (h * h));
            MultibodyProvider provider(model);
            const double k = xc * xc * mass / (h * h);
            provider.set_contact_model(contact_with({sphere_on(0), floor_plane()}, k, 0.0, 0.0));
            GeneralizedAlpha integrator(tier_config());
            State state{Eigen::Vector2d(radius + drop, 0.0), Eigen::VectorXd::Zero(2), 0.0};
            const double start = total_energy(provider, state);
            double rise = 0.0;
            for (int n = 0; n < 1000; ++n) {
                static_cast<void>(provider.step(integrator, state));
                rise = std::max(rise, total_energy(provider, state) - start);
            }
            const double scale = 2.0 * mass * gravity * drop;
            std::printf("two-body drop x_s %g x_c %g: largest rise %.3e of 2 m g H\n", xs, xc, rise / scale);
            CHECK(rise <= 1e-9 * scale);
        }
    }
}

// ===== Bit identity where nothing is active ================================

TEST_CASE("unilateral: a step with no active element is the smooth step bit for bit", "[ENG-055][ENG-003]") {
    // Oracle 5. Pass 0 of the active set is E12a's smooth step; a first set that is empty accepts it unchanged, and
    // the smooth evaluation leaves contact out: a ball in free flight above a plane and a joint inside its limits step
    // exactly as the same models without the elements.
    SECTION("ball in free flight above the plane") {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
        model.bodies.push_back(free_body("ball", 1.0, solid_sphere_inertia(1.0, radius)));
        MultibodyProvider with(model);
        with.set_contact_model(contact_with({sphere_on(0), floor_plane()}, 1e5, 1e3, 0.5));
        MultibodyProvider without(model);
        GeneralizedAlpha a(tier_config());
        GeneralizedAlpha b(tier_config());
        State left{with.neutral_positions(), Eigen::VectorXd::Zero(6), 0.0};
        set_free(left, Eigen::Vector3d(0.0, 0.0, 1.0), rotation_about(Eigen::Vector3d(1.0, 2.0, 3.0), 0.4));
        left.v << 3.0, -2.0, 1.0, 0.5, 0.2, 0.0;
        State right = left;
        for (int n = 0; n < 300; ++n) {
            REQUIRE(with.step(a, left).unilateral_passes == 0);
            static_cast<void>(without.step(b, right));
            REQUIRE(same_state(left, right));
        }
        CHECK(with.outputs().contacts.empty());
    }
    SECTION("a joint inside its limits") {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d::Zero();
        model.bodies.push_back(slide_body("mass", -1, Eigen::Vector3d::UnitX(), 1.0));
        model.bodies[0].joint.stiffness = Eigen::VectorXd::Constant(1, 100.0);
        MultibodyProvider without(model);
        model.bodies[0].joint.lower = Eigen::VectorXd::Constant(1, -1.0);
        model.bodies[0].joint.upper = Eigen::VectorXd::Constant(1, 1.0);
        MultibodyProvider with(model);
        GeneralizedAlpha a(tier_config());
        GeneralizedAlpha b(tier_config());
        State left{Eigen::VectorXd::Constant(1, 0.1), Eigen::VectorXd::Zero(1), 0.0};
        State right = left;
        for (int n = 0; n < 1000; ++n) {
            REQUIRE(with.step(a, left).unilateral_passes == 0);
            static_cast<void>(without.step(b, right));
            REQUIRE(same_state(left, right));
        }
    }
}

TEST_CASE("unilateral: the rigid pendulum with a limit outside its swing keeps its second-order numbers",
          "[ENG-055][ENG-013]") {
    // Oracle 6: E12a's oracle 3 (point mass, L 1 m, 0.02 rad) with limits at +-0.5 rad over 20 periods: every state
    // bit-identical to the unlimited run (oracle 5's rule), so the period and amplitude are the same numbers (the
    // 1e-12 of the brief, met exactly).
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, -gravity, 0.0);
    Body bob;
    bob.name = "bob";
    bob.joint.type = JointType::Revolute;
    bob.joint.axis = Eigen::Vector3d::UnitZ();
    bob.mass = 1.0;
    bob.com = Eigen::Vector3d(0.0, -1.0, 0.0);
    bob.inertia = 1e-4 * Eigen::Matrix3d::Identity();
    model.bodies.push_back(bob);
    MultibodyProvider without(model);
    model.bodies[0].joint.lower = Eigen::VectorXd::Constant(1, -0.5);
    model.bodies[0].joint.upper = Eigen::VectorXd::Constant(1, 0.5);
    MultibodyProvider with(model);
    GeneralizedAlpha a(tier_config());
    GeneralizedAlpha b(tier_config());
    State left{Eigen::VectorXd::Constant(1, 0.02), Eigen::VectorXd::Zero(1), 0.0};
    State right = left;
    const int steps = static_cast<int>(20.0 * 2.0 * std::numbers::pi * std::sqrt(1.0 / gravity) / h);
    double peak = 0.0;
    for (int n = 0; n < steps; ++n) {
        static_cast<void>(with.step(a, left));
        static_cast<void>(without.step(b, right));
        REQUIRE(same_state(left, right));
        peak = std::max(peak, std::abs(left.q[0]));
    }
    std::printf("pendulum with limits outside its swing: %d steps bit-identical, largest angle %.12f rad\n", steps, peak);
}

// ===== Friction ==============================================================

namespace {

struct Stop {
    double travel = 0.0;
    bool reversed = false;
    bool energy_rose = false;
    double final_speed = 0.0;
};

// Runs until the speed is below 1e-300 or 5000 steps, from v_0 along coordinate `dof`.
Stop launch(MultibodyProvider& provider, State state, Eigen::Index dof) {
    GeneralizedAlpha integrator(tier_config());
    const double x0 = state.q[dof];
    Stop out;
    double kinetic = state.v[dof] * state.v[dof];
    for (int n = 0; n < 5000; ++n) {
        static_cast<void>(provider.step(integrator, state));
        if (state.v[dof] < 0.0) {
            out.reversed = true;
        }
        const double now = state.v[dof] * state.v[dof];
        if (now > kinetic) {
            out.energy_rose = true;
        }
        kinetic = now;
    }
    out.travel = state.q[dof] - x0;
    out.final_speed = state.v[dof];
    return out;
}

}  // namespace

TEST_CASE("unilateral: joint and contact friction stop a launched block within the frozen-rate bound", "[ENG-055][ENG-014][ENG-020]") {
    // Oracle 7. On the tier the friction row is a damper c = F / max(abs(v_n), v_s) with y = -h c v_{n+1}, two-sided
    // and not a normal (Newmark position, which with no smooth force is q_n + h v_{n+1}): v_{n+1} = v_n^2 / (v_n + a h),
    // a = F / m, the default tier's map (contact.hpp (c)). Travel above v_s: (1 / a)((v_0^2 - u_N^2) / 2 + sum
    // delta^2 / 2) with each decrement delta in (0, a h]: in [(v_0^2 - v_s^2) / (2 a), (v_0^2 + a h v_0) / (2 a)];
    // below v_s the damper a / v_s decays the speed geometrically, adding at most u_N v_s / a <= v_s^2 / a. So the stop
    // is within [x_0 - v_s^2 / (2 a), x_0 + h v_0 / 2 + v_s^2 / a], x_0 = v_0^2 / (2 a); never reversed; kinetic
    // energy never rising. Contact friction: a = mu N / M (N the start normal force m_B g at rest on the plane, M the
    // sliding mass).
    const double vs = MultibodyConfig::default_friction_slip_threshold;
    const double v0 = 1.0;
    SECTION("joint friction") {
        const double f = 2.0;
        MultibodyModel model;
        model.gravity = Eigen::Vector3d::Zero();
        model.bodies.push_back(slide_body("block", -1, Eigen::Vector3d::UnitX(), 1.0));
        model.bodies[0].joint.friction = Eigen::VectorXd::Constant(1, f);
        MultibodyProvider provider(model);
        const Stop stop = launch(provider, State{Eigen::VectorXd::Zero(1), Eigen::VectorXd::Constant(1, v0), 0.0}, 0);
        const double a = f;
        const double x0 = v0 * v0 / (2.0 * a);
        std::printf("joint friction stop: %.9f m against x_0 %.9f m, bound [%.9f, %.9f]\n", stop.travel, x0,
                    x0 - (vs * vs / (2.0 * a)), x0 + (h * v0 / 2.0) + (vs * vs / a));
        CHECK(stop.travel >= x0 - (vs * vs / (2.0 * a)));
        CHECK(stop.travel <= x0 + (h * v0 / 2.0) + (vs * vs / a));
        CHECK_FALSE(stop.reversed);
        CHECK_FALSE(stop.energy_rose);
    }
    SECTION("joint friction creep below the break-away load") {
        // Steady state of m (v - (v + h L / m)) = -h (F / v_s) v: v = v_s L / F (ENG-014), reached geometrically at
        // the rate 1 / (1 + h F / (m v_s)) = 1 / 21 per step.
        const double f = 2.0;
        const double load = 1.0;
        MultibodyModel model;
        model.gravity = Eigen::Vector3d::Zero();
        model.bodies.push_back(slide_body("block", -1, Eigen::Vector3d::UnitX(), 1.0));
        model.bodies[0].joint.friction = Eigen::VectorXd::Constant(1, f);
        // Position (brief M4-E12b-fix, item 2): the friction row is active every step, so the position along it is
        // backward Euler's, q_{n+1} = q_n + h v_{n+1}: the displacement equals the sum of h v exactly in exact
        // arithmetic (200 additions of numbers below 1e-5 m: rounding below 1e-18 m; asserted 1e-12 m).
        MultibodyProvider provider(model);
        GeneralizedAlpha integrator(tier_config());
        State state{Eigen::VectorXd::Zero(1), Eigen::VectorXd::Zero(1), 0.0};
        double travelled = 0.0;
        for (int n = 0; n < 200; ++n) {
            provider.set_generalized_forces(Eigen::VectorXd::Constant(1, load));
            static_cast<void>(provider.step(integrator, state));
            travelled += h * state.v[0];
        }
        const double creep = vs * load / f;
        std::printf("joint friction creep %.12e against v_s L / F %.12e; displacement %.12e m, sum h v %.12e m\n",
                    state.v[0], creep, state.q[0], travelled);
        CHECK(std::abs(state.v[0] / creep - 1.0) <= 1e-9);
        CHECK(std::abs(provider.outputs().joints[0].friction_creep[0] / creep - 1.0) <= 1e-9);
        CHECK(std::abs(state.q[0] - travelled) <= 1e-12);
    }
    SECTION("contact friction") {
        const double mu = 0.5;
        const double k = 1e5;
        MultibodyModel model;
        model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
        model.bodies.push_back(slide_body("cart", -1, Eigen::Vector3d::UnitX(), 1.0));
        model.bodies.push_back(slide_body("block", 0, Eigen::Vector3d::UnitZ(), 1.0));
        MultibodyProvider provider(model);
        provider.set_contact_model(contact_with({sphere_on(1), floor_plane()}, k, 1e3, mu));
        const State start{Eigen::Vector2d(0.0, radius - (gravity / k)), Eigen::Vector2d(v0, 0.0), 0.0};
        const Stop stop = launch(provider, start, 0);
        const double a = mu * gravity / 2.0;
        const double x0 = v0 * v0 / (2.0 * a);
        std::printf("contact friction stop: %.9f m against x_0 %.9f m, bound [%.9f, %.9f]\n", stop.travel, x0,
                    x0 - (vs * vs / (2.0 * a)), x0 + (h * v0 / 2.0) + (vs * vs / a));
        CHECK(stop.travel >= x0 - (vs * vs / (2.0 * a)));
        CHECK(stop.travel <= x0 + (h * v0 / 2.0) + (vs * vs / a));
        CHECK_FALSE(stop.reversed);
        CHECK_FALSE(stop.energy_rose);
    }
}

TEST_CASE("unilateral: a body held by friction moves by the sum of h v and creeps at v_s L / F", "[ENG-055][ENG-014][ENG-020]") {
    // Brief M4-E12b-fix, item 2 (the reviewer's probes). Where an impulse holds the rate, Newmark's position took the
    // smooth acceleration's h^2 terms, a drift of -h a / 2 per step against the held rate (-2.45e-3 m in 1 s for the
    // block, -1.60e-3 m for the box before the fix). With the backward Euler position along every active row the
    // displacement is the sum of h v_{n+1} along the held direction, to rounding (1000 steps of increments below 1e-7
    // m: below 1e-18 m in exact terms; asserted 1e-12 m), and the speed is the frozen-rate creep: joint friction
    // m (v - v - h L / m) = -h (F / v_s) v gives v = v_s L / F (ENG-014), contact friction on a slope (the dampers
    // mu lambda_i / v_s summing to mu m g cos a / v_s against the load m g sin a) v = v_s tan(a) / mu. Both reached
    // geometrically, at 1 / (1 + h F / (m v_s)) = 1 / 101 and 1 / (1 + h mu g cos a / v_s) = 1 / 47.1 per step, so
    // exact to rounding after 1 s: asserted 1e-9 relative. The box starts at its static depth m g cos a / (4 K_n) (four
    // corners, w = 1 each), so the Prismatic box's normal load is m g cos a as the Free box's.
    const double vs = MultibodyConfig::default_friction_slip_threshold;
    SECTION("joint friction 10 N under a 5 N load") {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d::Zero();
        Body b = slide_body("block", -1, Eigen::Vector3d::UnitX(), 1.0);
        b.joint.friction = Eigen::VectorXd::Constant(1, 10.0);
        model.bodies.push_back(b);
        MultibodyProvider provider(model);
        GeneralizedAlpha integrator(tier_config());
        State state{Eigen::VectorXd::Zero(1), Eigen::VectorXd::Zero(1), 0.0};
        double travelled = 0.0;
        for (int n = 0; n < 1000; ++n) {
            provider.apply_body_wrench(0, Eigen::Vector3d::Zero(), Eigen::Vector3d(5.0, 0.0, 0.0));
            static_cast<void>(provider.step(integrator, state));
            travelled += h * state.v[0];
        }
        const double creep = vs * 5.0 / 10.0;
        std::printf("held by joint friction: q %.12e m, sum h v %.12e m, v %.12e against v_s L / F %.12e\n", state.q[0],
                    travelled, state.v[0], creep);
        CHECK(std::abs(state.q[0] - travelled) <= 1e-12);
        CHECK(std::abs(state.v[0] / creep - 1.0) <= 1e-9);
    }
    SECTION("contact friction on a 20 degree slope, Free and Prismatic joint") {
        const double angle = 20.0 * std::numbers::pi / 180.0;
        const double mu = 0.5;
        const Eigen::Matrix3d r = rotation_about(Eigen::Vector3d::UnitY(), angle);
        const Eigen::Vector3d half = Eigen::Vector3d::Constant(0.05);
        const Eigen::Vector3d down = r * Eigen::Vector3d::UnitX();
        const Eigen::Vector3d start = r * Eigen::Vector3d(0.0, 0.0, half.z() - (gravity * std::cos(angle) / 4e5));
        for (const bool free : {true, false}) {
            MultibodyModel model;
            model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
            if (free) {
                model.bodies.push_back(free_body("box", 1.0, solid_box_inertia(1.0, half)));
            } else {
                model.bodies.push_back(slide_body("box", -1, Eigen::Vector3d::UnitX(), 1.0));
                model.bodies[0].joint.position = start;
                model.bodies[0].joint.orientation = Eigen::Quaterniond(r);
            }
            MultibodyProvider provider(model);
            provider.set_contact_model(contact_with({box_on(0, half), floor_plane(r)}, 1e5, 1e3, mu));
            State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
            if (free) {
                set_free(state, start, r);
            }
            GeneralizedAlpha integrator(tier_config());
            const Eigen::Vector3d p0 = provider.body_states(state.q, state.v)[0].position;
            double travelled = 0.0;
            for (int n = 0; n < 1000; ++n) {
                static_cast<void>(provider.step(integrator, state));
                travelled += h * com_velocity(provider, state, 0).dot(down);
            }
            const double moved = (provider.body_states(state.q, state.v)[0].position - p0).dot(down);
            const double speed = com_velocity(provider, state, 0).dot(down);
            const double creep = vs * std::tan(angle) / mu;
            std::string joint = "Prismatic";
            if (free) {
                joint = "Free";
            }
            std::printf("held by contact friction (%s joint): moved %.12e m, sum h v %.12e m, v %.12e against v_s tan a / "
                        "mu %.12e\n",
                        joint.c_str(), moved, travelled, speed, creep);
            CHECK(std::abs(moved - travelled) <= 1e-12);
            CHECK(std::abs(speed / creep - 1.0) <= 1e-9);
        }
    }
}

TEST_CASE("unilateral: a box slides down a slope above atan(mu) at g (sin a - mu cos a)", "[ENG-055][ENG-020]") {
    // Oracle 7, slope. A cube (half 0.05 m, 1 kg) on a plane turned 30 degrees, mu 0.3 (atan 0.3 = 16.7 degrees), at
    // rest at its static depth: Coulomb's slide accelerates at g (sin a - mu cos a) = 2.356 m/s^2. The frozen rate
    // over-applies the force while speeding up by k (u' - u) / u per step (contact.hpp (c), k = mu g cos(a) h): over
    // [0.5, 1] s, u from 1.2 to 2.4 m/s, that is below 0.5 percent of the acceleration. Asserted 1 percent.
    const double angle = std::numbers::pi / 6.0;
    const double mu = 0.3;
    const double k = 1e5;
    const Eigen::Vector3d half = Eigen::Vector3d::Constant(0.05);
    const Eigen::Matrix3d r = rotation_about(Eigen::Vector3d::UnitY(), angle);
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
    model.bodies.push_back(free_body("box", 1.0, solid_box_inertia(1.0, half)));
    MultibodyProvider provider(model);
    provider.set_contact_model(contact_with({box_on(0, half), floor_plane(r)}, k, 1e3, mu));
    GeneralizedAlpha integrator(tier_config());
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(6), 0.0};
    const double depth = gravity * std::cos(angle) / (4.0 * k);
    set_free(state, r * Eigen::Vector3d(0.0, 0.0, half.z() - depth), r);
    const Eigen::Vector3d down = r * Eigen::Vector3d::UnitX();
    double first = 0.0;
    for (int n = 1; n <= 1000; ++n) {
        static_cast<void>(provider.step(integrator, state));
        if (n == 500) {
            first = com_velocity(provider, state, 0).dot(down);
        }
    }
    const double accel = (com_velocity(provider, state, 0).dot(down) - first) / 0.5;
    const double target = gravity * (std::sin(angle) - (mu * std::cos(angle)));
    std::printf("slope slide: %.6f m/s^2 against %.6f (%.3e)\n", accel, target, accel / target - 1.0);
    CHECK(std::abs(accel / target - 1.0) <= 0.01);
}

// ===== The lock row ==========================================================

namespace {

constexpr double screw_mass = 5.0;
constexpr double screw_k = 1e6;

constexpr double screw_eta = 0.4;

// test_transmission_locking.cpp's self-locking screw (lead 4 mm, k 1e6 N/m, critical coupling damping on the 5 kg
// carriage) with its real efficiencies, 0.4 forward and 0.3 back (brief M4-E12b2 Part C lifts the refusal).
MultibodyModel lossy_screw(double inertia) {
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
    Body shaft;
    shaft.name = "shaft";
    shaft.joint.type = JointType::Revolute;
    shaft.joint.axis = Eigen::Vector3d::UnitZ();
    shaft.mass = 0.1;
    shaft.inertia = inertia * Eigen::Matrix3d::Identity();
    model.bodies.push_back(shaft);
    model.bodies.push_back(slide_body("carriage", -1, Eigen::Vector3d::UnitZ(), screw_mass));
    Transmission t;
    t.type = TransmissionType::LeadScrew;
    t.input_body = 0;
    t.output_body = 1;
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

TEST_CASE("unilateral: the self-locking screw holds on the tier and lifts as on the default tier", "[ENG-055][ENG-044]") {
    // Oracle 8 (U8), with the screw's real efficiency since brief M4-E12b2 Part C. Hold: zero drive, the load torque
    // back-drives the shaft and the rigid one-sided lock row (target 0, a normal row) binds: omega = 0 and theta =
    // theta_n exactly every step (the row's exact end values); the row torque tends to n m g as the critically damped
    // carriage settles (1e-9 after 10 s on the default tier; asserted 1e-6 after 2 s on both); at rest the efficiency
    // damper stands (no re-solve). Lift: T = 2 n m g / eta_f for 0.5 s from the static stretch: the lock row is
    // inactive (omega > 0), the loss re-solved as the torque (1 / eta_f - 1) n F, and the shaft follows theta =
    // alpha t^2 / 2, alpha = (T - n m g / eta_f) / (J + n^2 m / eta_f) (the carriage, at 447 rad/s, follows
    // quasi-statically). Backward Euler's positions sum to alpha h^2 N (N + 1) / 2, high by 1 / N = 0.2 percent at
    // N = 500; Newmark's are exact for constant acceleration. Asserted: each tier within 0.5 percent of the closed
    // form, the difference printed.
    const double j = 1e-2;
    const double n = output_per_input(lossy_screw(j).transmissions[0]);
    std::vector<double> lifted;
    for (const bool tier : {false, true}) {
        MultibodyProvider provider(lossy_screw(j));
        std::unique_ptr<Integrator> integrator = make_integrator(StepConfig{}, provider);
        if (tier) {
            integrator = make_integrator(tier_config(), provider);
        }
        State state{provider.neutral_positions(), Eigen::VectorXd::Zero(2), 0.0};
        for (int i = 0; i < 2000; ++i) {
            const StepHealth health = provider.step(*integrator, state);
            REQUIRE(state.q[0] == 0.0);
            REQUIRE(state.v[0] == 0.0);
            REQUIRE(health.efficiency_resolves == 0);
        }
        const double torque = provider.outputs().transmissions.at(0).lock_torque;
        std::printf("lock hold tier %d: row torque %.12e against n m g %.12e\n", static_cast<int>(tier), torque,
                    n * screw_mass * gravity);
        CHECK(std::abs(torque / (n * screw_mass * gravity) - 1.0) <= 1e-6);
        State lift{provider.neutral_positions(), Eigen::VectorXd::Zero(2), 0.0};
        lift.q[1] = -screw_mass * gravity / screw_k;
        std::unique_ptr<Integrator> fresh = make_integrator(StepConfig{}, provider);
        if (tier) {
            fresh = make_integrator(tier_config(), provider);
        }
        const double drive = 2.0 * n * screw_mass * gravity / screw_eta;
        for (int i = 0; i < 500; ++i) {
            provider.set_shaft_torque(0, drive);
            const StepHealth health = provider.step(*fresh, lift);
            REQUIRE(health.efficiency_resolves <= 1);
        }
        const double alpha = (drive - (n * screw_mass * gravity / screw_eta)) / (j + (n * n * screw_mass / screw_eta));
        const double target = 0.5 * alpha * 0.25;
        std::printf("lock lift tier %d: theta %.9f rad against %.9f (%.3e)\n", static_cast<int>(tier), lift.q[0],
                    target, lift.q[0] / target - 1.0);
        CHECK(std::abs(lift.q[0] / target - 1.0) <= 5e-3);
        lifted.push_back(lift.q[0]);
    }
    std::printf("lock lift: tier minus default %.3e rad (%.3e relative)\n", lifted[1] - lifted[0],
                (lifted[1] - lifted[0]) / lifted[0]);
}

// ===== Active set ============================================================

namespace {

// One coordinate of unit mass, no force. Mode Cycle: one rigid one-sided row u >= 1 that is a candidate only while
// the trial displacement is at most 0.5 h (it leaves the candidates once it acts: a two-cycle). Mode Drift: a fresh
// key on every call with target u >= k on the k-th call, always violated (a set that never repeats: the cap). Modes
// ExtraKey, PositionIndex, VelocityIndex: the Cycle row made malformed (a second key for its one Jacobian row; an
// exact q index, or v index, equal to the coordinate count).
class MockProvider final : public DynamicsProvider {
public:
    enum class Mode : std::uint8_t { Cycle, Drift, ExtraKey, PositionIndex, VelocityIndex };
    explicit MockProvider(Mode mode) : mode_(mode) {}
    [[nodiscard]] Eigen::Index position_size() const override { return 1; }
    [[nodiscard]] Eigen::Index velocity_size() const override { return 1; }
    void evaluate(double /*t*/, const Eigen::VectorXd& /*q*/, const Eigen::VectorXd& /*v*/,
                  DynamicsTerms& terms) const override {
        terms.mass = Eigen::MatrixXd::Identity(1, 1);
        terms.bias = Eigen::VectorXd::Zero(1);
        terms.force = Eigen::VectorXd::Zero(1);
        terms.stiffness = Eigen::MatrixXd::Zero(1, 1);
        terms.damping = Eigen::MatrixXd::Zero(1, 1);
    }
    [[nodiscard]] Eigen::VectorXd integrate_positions(const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                                      double step) const override {
        return q + step * v;
    }
    void unilateral_rows(double /*t*/, const State& /*start*/, const Eigen::VectorXd& /*q_end*/,
                         const Eigen::VectorXd& displacement, double step, UnilateralRows& rows) const override {
        rows = UnilateralRows{};
        rows.jacobian.resize(0, 1);
        ++calls_;
        if (mode_ == Mode::Cycle && displacement[0] > 0.5 * step) {
            return;
        }
        std::int64_t key = 7;
        if (mode_ == Mode::Drift) {
            key = calls_;
        }
        rows.jacobian = Eigen::MatrixXd::Ones(1, 1);
        rows.compliance = Eigen::VectorXd::Zero(1);
        rows.target = Eigen::VectorXd::Ones(1);
        if (mode_ == Mode::Drift) {
            rows.target[0] = static_cast<double>(calls_);
        }
        rows.spring_compliance = Eigen::VectorXd::Zero(1);
        rows.spring_target = Eigen::VectorXd::Ones(1);
        rows.one_sided = {1};
        rows.keys = {key};
        rows.records = {-1};
        rows.exact_position = {-1};
        rows.exact_value = Eigen::VectorXd::Zero(1);
        rows.exact_velocity = {-1};
        rows.exact_rate = Eigen::VectorXd::Zero(1);
        rows.names = {"mock row " + std::to_string(key)};
        if (mode_ == Mode::ExtraKey) {
            rows.keys.push_back(8);
        }
        if (mode_ == Mode::PositionIndex) {
            rows.exact_position = {1};
        }
        if (mode_ == Mode::VelocityIndex) {
            rows.exact_velocity = {1};
        }
    }

private:
    Mode mode_;
    mutable std::int64_t calls_ = 0;
};

}  // namespace

TEST_CASE("unilateral: a provider's malformed rows are an InvalidModelError, the state unchanged", "[ENG-055][ENG-025]") {
    // Brief M4-E12b-fix5 (invariant 7): the integrator indexes the rows by their key count and writes the exact
    // coordinates and rates at the given indices, so a key count other than the Jacobian's rows, or an exact index
    // outside [-1, n), is refused before any use, not undefined behaviour.
    for (const MockProvider::Mode mode :
         {MockProvider::Mode::ExtraKey, MockProvider::Mode::PositionIndex, MockProvider::Mode::VelocityIndex}) {
        const MockProvider provider(mode);
        GeneralizedAlpha integrator(tier_config());
        State state{Eigen::VectorXd::Zero(1), Eigen::VectorXd::Zero(1), 0.0};
        CHECK_THROWS_AS(integrator.step(provider, state), InvalidModelError);
        CHECK(state.q[0] == 0.0);
        CHECK(state.v[0] == 0.0);
        CHECK(state.t == 0.0);
    }
}

TEST_CASE("unilateral: the active set settles within the cap, holds a two-cycle's row with its spring, and names the "
          "element at the cap",
          "[ENG-055][ENG-025]") {
    // Oracle 9. (a) A sphere resting at zero depth under zero gravity, then pushed down by m g from the first step:
    // each step settles (the step returns), within at most 3 coupled passes once at rest. (b) Mock Cycle: pass 0 (the
    // smooth step) ends at v = 0, the row is violated (b - u = 1) and joins; the coupled pass ends at v = 1 where the
    // row is no longer a candidate; the next set is the empty one again, a two-cycle: the row is held with its spring
    // alone (its last solved row), the set then agrees: two passes, one two-cycle, v = 1. (c) Mock Drift: every set is
    // new, the cap (50 passes) ends the step with SolverNonConvergenceError naming the row, the state unchanged.
    SECTION("contact at the edge of activity") {
        const double k = 1e5;
        MultibodyModel model;
        model.gravity = Eigen::Vector3d::Zero();
        model.bodies.push_back(slide_body("ball", -1, Eigen::Vector3d::UnitZ(), 1.0));
        MultibodyProvider provider(model);
        provider.set_contact_model(contact_with({sphere_on(0), floor_plane()}, k, 1e3, 0.5));
        GeneralizedAlpha integrator(tier_config());
        State state{Eigen::VectorXd::Constant(1, radius), Eigen::VectorXd::Zero(1), 0.0};
        int most = 0;
        for (int n = 0; n < 1000; ++n) {
            provider.apply_body_wrench(0, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, -gravity));
            const StepHealth health = provider.step(integrator, state);
            REQUIRE(health.unilateral_passes <= provider.unilateral_pass_cap());
            if (n >= 500) {
                most = std::max(most, health.unilateral_passes);
            }
        }
        std::printf("edge of activity: at most %d passes per step at rest, depth %.6e against m g / K_n %.6e\n", most,
                    radius - state.q[0], gravity / k);
        CHECK(most <= 3);
        CHECK(std::abs((radius - state.q[0]) / (gravity / k) - 1.0) <= 1e-6);
    }
    SECTION("a constructed two-cycle keeps the spring alone") {
        const MockProvider provider(MockProvider::Mode::Cycle);
        GeneralizedAlpha integrator(tier_config());
        State state{Eigen::VectorXd::Zero(1), Eigen::VectorXd::Zero(1), 0.0};
        const StepHealth health = integrator.step(provider, state);
        CHECK(health.unilateral_two_cycles == 1);
        CHECK(health.unilateral_passes == 2);
        CHECK(state.v[0] == 1.0);
    }
    SECTION("the cap names the element") {
        const MockProvider provider(MockProvider::Mode::Drift);
        GeneralizedAlpha integrator(tier_config());
        State state{Eigen::VectorXd::Zero(1), Eigen::VectorXd::Zero(1), 0.0};
        try {
            static_cast<void>(integrator.step(provider, state));
            FAIL("no error at the cap");
        } catch (const SolverNonConvergenceError& error) {
            CAPTURE(error.cause());
            CHECK(error.cause().find("within 50 passes") != std::string::npos);
            CHECK(error.cause().find("mock row") != std::string::npos);
        }
        CHECK(state.q[0] == 0.0);
        CHECK(state.v[0] == 0.0);
    }
}

// ===== Face manifold, energy, determinism ===================================

namespace {

struct WallRun {
    std::vector<double> tail;
    std::vector<double> gap;
    double rise = 0.0;
    double scale = 0.0;
    State final;
};

// test_contact_manifold.cpp's guide fixture (brief M4-E14): a carrier on a prismatic guide along y (the box's mass)
// and a cube (side 0.1 m) hung from it by a spherical joint at its top centre, half its face against a fixed wall
// box (face y = 0), pushed in by F0 = K_n delta (delta 0.15 mm) at the overlap's centroid, flush start (at rest, zero
// overlap); K_n 1e5, C_n 1e3, mu 0.5, 2 s. Per step: the tail (the box's angular rate), the largest rise of E (the
// push's potential included) and the rotation gap: the angle between the box's rotation and the rotation composed
// step by step as R_{n+1} = R_n exp(h omega_{n+1}^) from the step's own end body rates, with the engine's quaternion
// arithmetic (rotate() in multibody_provider.cpp: right product with the axis-angle quaternion, then normalized).
WallRun wall_fixture(double mass, bool tier) {
    const double a = 0.05;
    const double k = 1e5;
    const double delta = 1.5e-4;
    const double push = k * delta;
    const Eigen::Vector3d half = Eigen::Vector3d::Constant(a);
    const Eigen::Vector3d centre(a, a, 0.0);
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
    Body carrier = slide_body("carrier", -1, Eigen::Vector3d::UnitY(), mass);
    carrier.inertia = solid_box_inertia(mass, half);
    model.bodies.push_back(carrier);
    Body hung;
    hung.name = "box";
    hung.parent = 0;
    hung.joint.type = JointType::Spherical;
    hung.joint.position = centre + Eigen::Vector3d(0, 0, a);
    hung.mass = mass;
    hung.com = Eigen::Vector3d(0, 0, -a);
    hung.inertia = solid_box_inertia(mass, half);
    model.bodies.push_back(hung);
    MultibodyProvider provider(model);
    Geometry wall = box_on(-1, Eigen::Vector3d(0.05, 0.05, 0.3));
    wall.position = Eigen::Vector3d(0, -0.05, 0);
    Geometry cube = box_on(1, half);
    cube.position = Eigen::Vector3d(0, 0, -a);
    provider.set_contact_model(contact_with({wall, cube}, k, 1e3, 0.5));
    std::unique_ptr<Integrator> integrator = make_integrator(StepConfig{}, provider);
    if (tier) {
        integrator = make_integrator(tier_config(), provider);
    }
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
    const Eigen::Index oq = provider.position_offset(1);
    const Eigen::Index ov = provider.velocity_offset(1);
    Eigen::Quaterniond composed(state.q[oq], state.q[oq + 1], state.q[oq + 2], state.q[oq + 3]);
    const Eigen::Vector3d local = cube.position + Eigen::Vector3d(-0.5 * a, -a, 0.0);
    const Eigen::Vector3d force(0.0, -push, 0.0);
    const auto point = [&](const State& s) {
        const BodyOutput body = provider.body_states(s.q, s.v)[1];
        return Eigen::Vector3d(body.position + (body.orientation.toRotationMatrix() * local));
    };
    const auto energy = [&](const State& s) { return total_energy(provider, s) - force.dot(point(s)); };
    WallRun out;
    out.scale = 0.5 * k * delta * delta;
    double previous = energy(state);
    for (int i = 0; i < 2000; ++i) {
        const BodyOutput body = provider.body_states(state.q, state.v)[1];
        const Eigen::Vector3d com = body.position + (body.orientation.toRotationMatrix() * hung.com);
        provider.apply_body_wrench(1, (point(state) - com).cross(force), force);
        static_cast<void>(provider.step(*integrator, state));
        const Eigen::Vector3d turn = h * state.v.segment<3>(ov);
        if (turn.norm() > 0.0) {
            composed = (composed * Eigen::Quaterniond(Eigen::AngleAxisd(turn.norm(), turn / turn.norm()))).normalized();
        }
        const Eigen::Quaterniond rotation(state.q[oq], state.q[oq + 1], state.q[oq + 2], state.q[oq + 3]);
        out.gap.push_back(Eigen::AngleAxisd(composed.conjugate() * rotation).angle());
        const double now = energy(state);
        out.rise = std::max(out.rise, now - previous);
        previous = now;
        out.tail.push_back(provider.body_states(state.q, state.v)[1].spatial_velocity.head<3>().norm());
    }
    out.final = state;
    return out;
}

// Sample i of a run at step h_run is at t = (i + 1) h_run; the largest sample in (from, to].
double window_peak(const std::vector<double>& series, double h_run, double from, double to) {
    double peak = 0.0;
    for (std::size_t i = 0; i < series.size(); ++i) {
        const double t = static_cast<double>(i + 1) * h_run;
        if (t > from + 0.5 * h_run && t <= to + 0.5 * h_run) {
            peak = std::max(peak, series[i]);
        }
    }
    return peak;
}

// Least-squares slope of log(series) against t over (from, to]: the tail's decay rate is minus this slope.
double log_slope(const std::vector<double>& series, double h_run, double from, double to) {
    double n = 0.0;
    double st = 0.0;
    double sy = 0.0;
    double stt = 0.0;
    double sty = 0.0;
    for (std::size_t i = 0; i < series.size(); ++i) {
        const double t = static_cast<double>(i + 1) * h_run;
        if (t > from + 0.5 * h_run && t <= to + 0.5 * h_run) {
            const double y = std::log(series[i]);
            n += 1.0;
            st += t;
            sy += y;
            stt += t * t;
            sty += t * y;
        }
    }
    return (n * sty - st * sy) / (n * stt - st * st);
}

}  // namespace

TEST_CASE("unilateral: the face-contact manifold on the tier settles at every mass and repeats bit for bit",
          "[ENG-055][ENG-020][ENG-023]") {
    // Oracles 10 and 12 on round 6 ruling 38 (owner, 2026-12-12). Both tiers damp the rocking tail with the same
    // element, the stick-regime friction damper D_f = mu lambda / v_s against the contact's restoring moment, so the
    // tail is the landing transient's leftover rotation decaying at that element's rate: the rate is physical and
    // shared, a ratio of tails is not. Asserted at 4.536, 0.5 and 0.05 kg:
    // - decay rate: tail(t) = |omega(t)| (the box's angular rate, each step); over (1.8, 2] s fit log tail = c - r t by
    //   least squares (r = minus the slope); the tier's r within 5 percent of the default tier's on the same fixture;
    // - envelope: the tail is not oscillatory (no sample rises over [1, 2] s on either tier), so the envelope is the
    //   tail itself, asserted per sample: every step's tail in (1, 2] s below the step's before;
    // - stick regime: the tail over (1.8, 2] s below v_s / a = 1e-4 / 0.05 = 2e-3 rad/s. A rate omega moves the face's
    //   points against the wall at up to omega times their lever about the rocking axis, the fixture's half side a; the
    //   frozen damper is the stick-regime element (rate D_f, the one both tiers share) only while that speed is below
    //   the slip speed v_s, so a tail decaying at the shared rate is below v_s / a;
    // - energy: per step E_{n+1} - E_n at most 1e-9 of K_n delta^2 / 2 (the set per step is passive; the push is a
    //   constant force at a body point, its potential -F . x_p in E);
    // - rotation: the gap to the step-by-step composition of exp(h omega_{n+1}^) (wall_fixture). The default tier moves
    //   its rotation by exactly that product each step, so its gap is rounding: at most 1e-15 rad over the run (this
    //   proves the reference). The tier's Newmark position differs from it by O(h^2 alpha) per step while the
    //   rotation accelerates, and by nothing along the active rows (backward Euler there, brief M4-E12b-fix): its gap
    //   grows by at most 1e-7 rad over [1, 2] s (the drift before brief M4-E12b-fix was 3.8e-3 rad). The growth is the
    //   largest gap over (1, 2] s minus the gap at 1 s: the most the gap rises above its 1 s value within the window,
    //   which is what the bound limits; for a falling gap it is the first step's change (negative), not the change
    //   over the window (gap at 2 s minus gap at 1 s, printed beside it).
    // ENG-023: a second run at 0.5 kg is bit-identical.
    // Measured (merged round 6 head, brief M4-E12b-fix4; the same digits as before the merge): rates 0.5040, 0.4956,
    // 0.5053 1/s against the default tier's 0.5038, 0.4932, 0.5106; no rising sample; tails 1.036e-4, 1.062e-4,
    // 2.214e-4 rad/s; rise 0; default tier gap 0; tier gap 2.4e-9, 1.9e-8, 2.6e-6 rad at 1 s, growth -6.6e-13,
    // -2.6e-12, -6.4e-11 rad over [1, 2] s.
    for (const double mass : {4.536, 0.5, 0.05}) {
        const WallRun first = wall_fixture(mass, true);
        const WallRun control = wall_fixture(mass, false);
        const double rate = -log_slope(first.tail, h, 1.8, 2.0);
        const double control_rate = -log_slope(control.tail, h, 1.8, 2.0);
        const double tail = window_peak(first.tail, h, 1.8, 2.0);
        const double gap_1 = first.gap[999];
        const double gap_growth = window_peak(first.gap, h, 1.0, 2.0) - gap_1;
        const double control_gap = window_peak(control.gap, h, 0.0, 2.0);
        std::printf("manifold on the tier m %.3f kg: decay rate %.4f 1/s (default tier %.4f, ratio %.4f); tail %.3e rad/s "
                    "(default %.3e, v_s / a 2e-3); largest step rise %.3e of K_n delta^2 / 2 (default %.3e)\n",
                    mass, rate, control_rate, rate / control_rate, tail, window_peak(control.tail, h, 1.8, 2.0),
                    first.rise / first.scale, control.rise / control.scale);
        std::printf("  rotation gap: tier %.3e rad at 1 s, %.3e at 2 s (change %.3e), growth over [1, 2] s %.3e; default "
                    "tier largest %.3e rad\n",
                    gap_1, first.gap[1999], first.gap[1999] - gap_1, gap_growth, control_gap);
        bool falling = true;
        for (std::size_t i = 1000; i < 2000; ++i) {
            if (first.tail[i] >= first.tail[i - 1]) {
                falling = false;
            }
        }
        CHECK(falling);
        CHECK(std::abs(rate / control_rate - 1.0) <= 0.05);
        CHECK(tail <= 1e-4 / 0.05);
        CHECK(first.rise <= 1e-9 * first.scale);
        CHECK(control_gap <= 1e-15);
        CHECK(gap_growth <= 1e-7);
        if (mass == 0.5) {
            const WallRun second = wall_fixture(mass, true);
            CHECK(same_state(first.final, second.final));
        }
    }
}

namespace {

struct LightRun {
    double mean_tilt = 0.0;
    double tail_rate = 0.0;
    double rise = 0.0;
    double scale = 0.0;
    double excess = 0.0;
    std::vector<double> swing;
};

// The guide fixture (wall_fixture) at 0.05 kg with friction mu, at step h_run on either tier, for the given duration:
// theta_y = 2 q_y of the spherical joint's quaternion averaged over [1, 2] s, the tail (the largest joint rate norm)
// over (1.8, 2] s, the largest per-step rise of E (wall_fixture's energy, the push's potential included) over the
// first 2 s, and per step the swing rate |omega_y| (body rate about the wall normal y).
LightRun light_box(double mu, double h_run, bool tier, double duration) {
    const double a = 0.05;
    const double mass = 0.05;
    const double k = 1e5;
    const double delta = 1.5e-4;
    const Eigen::Vector3d half = Eigen::Vector3d::Constant(a);
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
    Body carrier = slide_body("carrier", -1, Eigen::Vector3d::UnitY(), mass);
    carrier.inertia = solid_box_inertia(mass, half);
    model.bodies.push_back(carrier);
    Body hung;
    hung.name = "box";
    hung.parent = 0;
    hung.joint.type = JointType::Spherical;
    hung.joint.position = Eigen::Vector3d(a, a, a);
    hung.mass = mass;
    hung.com = Eigen::Vector3d(0, 0, -a);
    hung.inertia = solid_box_inertia(mass, half);
    model.bodies.push_back(hung);
    MultibodyProvider provider(model);
    Geometry wall = box_on(-1, Eigen::Vector3d(0.05, 0.05, 0.3));
    wall.position = Eigen::Vector3d(0, -0.05, 0);
    Geometry cube = box_on(1, half);
    cube.position = Eigen::Vector3d(0, 0, -a);
    provider.set_contact_model(contact_with({wall, cube}, k, 1e3, mu));
    StepConfig config;
    config.h = h_run;
    if (tier) {
        config.scheme = IntegratorScheme::GeneralizedAlpha;
    }
    std::unique_ptr<Integrator> integrator = make_integrator(config, provider);
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
    const Eigen::Vector3d local = cube.position + Eigen::Vector3d(-0.5 * a, -a, 0.0);
    const Eigen::Vector3d force(0.0, -k * delta, 0.0);
    const auto point = [&](const State& s) {
        const BodyOutput body = provider.body_states(s.q, s.v)[1];
        return Eigen::Vector3d(body.position + (body.orientation.toRotationMatrix() * local));
    };
    const auto energy = [&](const State& s) { return total_energy(provider, s) - force.dot(point(s)); };
    LightRun out;
    out.scale = 0.5 * k * delta * delta;
    const int steps = static_cast<int>(std::lround(duration / h_run));
    const int one = static_cast<int>(std::lround(1.0 / h_run));
    const int two = static_cast<int>(std::lround(2.0 / h_run));
    const int tail_from = static_cast<int>(std::lround(1.8 / h_run));
    double previous = energy(state);
    int counted = 0;
    for (int i = 0; i < steps; ++i) {
        const BodyOutput body = provider.body_states(state.q, state.v)[1];
        const Eigen::Vector3d com = body.position + (body.orientation.toRotationMatrix() * hung.com);
        provider.apply_body_wrench(1, (point(state) - com).cross(force), force);
        static_cast<void>(provider.step(*integrator, state));
        const double now = energy(state);
        DynamicsTerms terms;
        provider.evaluate(state.t, state.q, state.v, terms);
        const double kinetic = 0.5 * state.v.dot(terms.mass.selfadjointView<Eigen::Lower>() * state.v);
        const double turn = h_run * state.v.segment<3>(1).norm();
        if (i < two) {
            out.rise = std::max(out.rise, now - previous);
            out.excess = std::max(out.excess, now - previous - (turn * turn * kinetic) - (1e-9 * out.scale));
        }
        previous = now;
        if (i >= one && i < two) {
            out.mean_tilt += 2.0 * state.q[3];
            ++counted;
        }
        if (i >= tail_from && i < two) {
            out.tail_rate = std::max(out.tail_rate, state.v.segment<3>(1).norm());
        }
        out.swing.push_back(std::abs(state.v[2]));
    }
    out.mean_tilt /= counted;
    return out;
}

}  // namespace

TEST_CASE("unilateral: a light box held by contact keeps the default tier's balance: the bias at the coupled end state",
          "[ENG-055][ENG-020]") {
    // Brief M4-E12b-fix2 (reviewer's case H), bounds on round 6 ruling 39 (owner, 2026-12-12, option A, fraction
    // 1e-5). The 0.05 kg box of the guide fixture without friction: the impulse holds the box against the wall, so its
    // end rate is near zero while the predictor's rate h a_n is not; the bias evaluated there (gyroscopic
    // omega x I omega of the non-isotropic box) was a torque on a held body: theta_y sat at a mean of 5.19e-2, 1.30e-2,
    // 3.25e-3 rad at h = 1, 0.5, 0.25 ms (a consistent but wrong balance, second order in h). The pushed box's static
    // balance has theta_y = 0. With the forces re-linearised at the coupled end state (integrator.hpp) the balance is
    // the end state's; one correction leaves the bias error at O(h omega) of the first one, which was O(h^2), so the
    // residual that excites the frictionless swing in the landing transient is O(h^3) (a known item, spec row U18).
    // Asserted:
    // - the mean theta_y over [1, 2] s below 1e-6 rad at h = 1, 0.5, 0.25 ms;
    // - the swing about the wall normal y does not grow. Without friction nothing in the contact resists it (the face
    //   turns in its own plane, the normal forces have no moment about y): the box swings as a physical pendulum about
    //   the spherical joint, I = I_cm,yy + m a^2 = m (2a)^2 / 6 + m a^2 = (5/3) m a^2, restoring m g a, so its period is
    //   P = 2 pi sqrt(5 a / (3 g)) = 0.579 s. The envelope at T is the largest |omega_y| over (T - P, T] (two peaks of
    //   |omega_y| per period). At 1 ms the run goes to 4 s and the envelope at 4 s is at most that at 1 s; at 0.5 and
    //   0.25 ms (2 s runs) the envelope at 2 s is at most that at 1 s;
    // - the swing's energy E_s = I omega_s^2 / 2, with I the box's moment of inertia about the swing axis y through
    //   the joint (the pivot it swings about, above) and omega_s the largest envelope over (1 s - P, end], below 1e-5 of
    //   the contact's elastic scale K_n delta^2 / 2 (delta = 0.15 mm, the static compression under the push F0 =
    //   K_n delta) at all three step sizes;
    // - the tail (largest joint rate over (1.8, 2] s) falls by at least 8 per halving (O(h^3));
    // - energy: per step E_{n+1} - E_n at most the ADR's bias bound (omega h)^2 of the kinetic energy plus 1e-9 of
    //   K_n delta^2 / 2 for rounding (E_0 = 0 at the flush start, so a relative bound has no scale), at 0.5 and 0.25 ms
    //   and for mu 0.5 at 1 ms; the 1 ms rise (the residual's work, reported, not bounded) falls by at least 8 to 0.5 ms.
    // Measured (merged round 6 head, brief M4-E12b-fix4; the same digits as before the merge): theta_y -1.5e-7,
    // 2.5e-7, 9.1e-8 rad; envelope 3.825e-3 -> 3.020e-3 rad/s (1 to 4 s, 1 ms), 2.816e-4 -> 2.602e-4, 2.524e-5 ->
    // 2.447e-5 (1 to 2 s); E_s 1.36e-6, 7.3e-9, 5.9e-11 of K_n delta^2 / 2; tails 3.48e-3, 2.60e-4, 2.45e-5 rad/s;
    // 1 ms rise 1.84e-12 J, 0.5 ms 4.95e-15 J.
    const double a = 0.05;
    const double period = 2.0 * std::numbers::pi * std::sqrt(5.0 * a / (3.0 * gravity));
    const double inertia = (5.0 / 3.0) * 0.05 * a * a;
    const LightRun control = light_box(0.0, 1e-3, false, 2.0);
    std::vector<double> tails;
    std::vector<double> rises;
    for (const double step : {1e-3, 5e-4, 2.5e-4}) {
        double duration = 2.0;
        if (step == 1e-3) {
            duration = 4.0;
        }
        const LightRun run = light_box(0.0, step, true, duration);
        tails.push_back(run.tail_rate);
        std::printf("light box mu 0, h %.2e s: mean theta_y %.3e rad (default tier at 1 ms %.3e); tail %.3e rad/s "
                    "(default %.3e); largest step rise %.3e J, %.3e of K_n delta^2 / 2, above the bias bound %.3e J\n",
                    step, run.mean_tilt, control.mean_tilt, run.tail_rate, control.tail_rate, run.rise,
                    run.rise / run.scale, run.excess);
        const double envelope_1 = window_peak(run.swing, step, 1.0 - period, 1.0);
        const double envelope_end = window_peak(run.swing, step, duration - period, duration);
        const double omega_s = window_peak(run.swing, step, 1.0 - period, duration);
        const double swing_energy = 0.5 * inertia * omega_s * omega_s;
        std::printf("  swing envelope %.3e rad/s at 1 s, %.3e at %.0f s; E_s %.3e J, %.3e of K_n delta^2 / 2 (with the "
                    "tail for omega_s %.3e)\n",
                    envelope_1, envelope_end, duration, swing_energy, swing_energy / run.scale,
                    0.5 * inertia * run.tail_rate * run.tail_rate / run.scale);
        CHECK(envelope_end <= envelope_1);
        CHECK(swing_energy <= 1e-5 * run.scale);
        rises.push_back(run.rise);
        CHECK(std::abs(run.mean_tilt) <= 1e-6);
        if (step < 1e-3) {
            CHECK(run.excess <= 0.0);
        }
    }
    CHECK(tails[0] >= 8.0 * tails[1]);
    CHECK(tails[1] >= 8.0 * tails[2]);
    CHECK(rises[0] >= 8.0 * rises[1]);
    const LightRun held = light_box(0.5, 1e-3, true, 2.0);
    std::printf("light box mu 0.5, 1 ms: mean theta_y %.3e rad; tail %.3e rad/s; largest step rise above the bias bound "
                "%.3e J\n",
                held.mean_tilt, held.tail_rate, held.excess);
    CHECK(held.excess <= 0.0);
}

namespace {

struct PlateRun {
    int contact_steps = 0;
    int several_passes = 0;
    int changed_after_correction = 0;
    int two_cycles = 0;
    double least = 0.0;
};

// A flat box (half 0.1, 0.05, 0.02 m) dropped spinning onto a plane on the tier, K_n 1e5 N/m, C_n 1e3 N s/m, 1 s;
// the tilt is about the axis (1, 0.4, 0), the rates are the body rates at the start.
PlateRun spinning_plate(double mass, double mu, double height, double tilt, const Eigen::Vector3d& rates) {
    const Eigen::Vector3d half(0.1, 0.05, 0.02);
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
    model.bodies.push_back(free_body("plate", mass, solid_box_inertia(mass, half)));
    MultibodyProvider provider(model);
    provider.set_contact_model(contact_with({box_on(0, half), floor_plane()}, 1e5, 1e3, mu));
    GeneralizedAlpha integrator(tier_config());
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(6), 0.0};
    set_free(state, Eigen::Vector3d(0.0, 0.0, height), rotation_about(Eigen::Vector3d(1.0, 0.4, 0.0), tilt));
    state.v << rates, Eigen::Vector3d::Zero();
    PlateRun run;
    for (int n = 0; n < 1000; ++n) {
        const StepHealth health = provider.step(integrator, state);
        if (health.unilateral_passes > 1) {
            ++run.several_passes;
        }
        if (health.unilateral_corrected_passes > 0) {
            ++run.changed_after_correction;
        }
        run.two_cycles += health.unilateral_two_cycles;
        if (!provider.outputs().contacts.empty()) {
            ++run.contact_steps;
        }
        for (const ContactOutput& c : provider.outputs().contacts) {
            run.least = std::min(run.least, -c.force.dot(c.normal));
        }
    }
    return run;
}

}  // namespace

TEST_CASE("unilateral: the set is read again after the bias correction: no negative normal impulse is recorded",
          "[ENG-055][ENG-020]") {
    // Briefs M4-E12b-fix3 and fix5. The bias correction (integrator.hpp) changes the end state of an accepted pass; a
    // one-sided row whose corrected impulse would be negative (a corner the corrected gyroscopic term lifts) must leave
    // the set as in the active-set loop (ENG-047's rule: kept while y >= 0), never stay with a pulling impulse, and a
    // set changed there continues the loop with its own two-cycle history. Bound: a contact record's normal force is
    // y / h of a row in the accepted set, and the loop accepts a one-sided row with y < 0 only when it holds the row
    // on its spring alone through a two-cycle (ruling 89, whatever the sign of y); so on a run without a two-cycle
    // every recorded normal force -F . n >= 0 exactly, and the two-cycle count (0) is asserted with it.
    // Fixtures: a 1 kg plate dropped from 0.08 m, tilted 0.3 rad, spinning at (4, 2, 20) rad/s, mu 0 and 0.5, where the
    // set never changes after the correction; and the review's plate 18 (0.05 kg, 0.134564 m, 0.719775 rad,
    // (-44.1396, 6.1128, 42.9192) rad/s, mu 0), where it does: at least one step whose set changed after the
    // correction is asserted, so the oracle exercises the re-read it names (without it, fix round 2's step, this plate
    // records -1.405e-2 N; with the uncorrected passes' history kept, one two-cycle).
    for (const double mu : {0.0, 0.5}) {
        const PlateRun run = spinning_plate(1.0, mu, 0.08, 0.3, Eigen::Vector3d(4.0, 2.0, 20.0));
        std::printf("spinning plate 1 kg mu %.1f: %d steps in contact, %d with more than one pass, %d with the set "
                    "changed after the correction, %d two-cycles, least normal force %.3e N\n",
                    mu, run.contact_steps, run.several_passes, run.changed_after_correction, run.two_cycles, run.least);
        CHECK(run.contact_steps > 0);
        CHECK(run.two_cycles == 0);
        CHECK(run.least >= 0.0);
    }
    const PlateRun light = spinning_plate(0.05, 0.0, 0.134564, 0.719775, Eigen::Vector3d(-44.1396, 6.1128, 42.9192));
    std::printf("spinning plate 0.05 kg mu 0: %d steps in contact, %d with more than one pass, %d with the set changed "
                "after the correction, %d two-cycles, least normal force %.3e N\n",
                light.contact_steps, light.several_passes, light.changed_after_correction, light.two_cycles, light.least);
    CHECK(light.changed_after_correction >= 1);
    CHECK(light.two_cycles == 0);
    CHECK(light.least >= 0.0);
}

TEST_CASE("unilateral: a box tumbling to rest on a plane with friction never rises above its start energy",
          "[ENG-055][ENG-020]") {
    // Oracle 11 (ruling 66 by class): contact and friction are passive in each step's set; the free box's smooth
    // part carries no force but gravity (Newmark exact) and its rotational bias, which on the tier rises by at most
    // (omega h)^2 of the rotational energy per period (ADR, Energy oracle): at omega 10 rad/s, 1e-4 of 0.084 J against
    // E_0 = 1.17 J above the rest pose. Asserted: E at most E_0 (1 + 1e-9) over 2 s (the brief's number), E_0 measured
    // from the box at rest flat on the plane.
    const Eigen::Vector3d half = Eigen::Vector3d::Constant(0.05);
    const double k = 1e5;
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
    model.bodies.push_back(free_body("box", 1.0, solid_box_inertia(1.0, half)));
    MultibodyProvider provider(model);
    provider.set_contact_model(contact_with({box_on(0, half), floor_plane()}, k, 1e3, 0.5));
    GeneralizedAlpha integrator(tier_config());
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(6), 0.0};
    set_free(state, Eigen::Vector3d(0.0, 0.0, 0.1), rotation_about(Eigen::Vector3d(1.0, 0.3, 0.0), 0.5));
    state.v << 3.0, 5.0, 1.0, 0.5, 0.0, 0.0;
    const double datum = gravity * half.z();
    const double start = total_energy(provider, state) - datum;
    double rise = 0.0;
    for (int n = 0; n < 2000; ++n) {
        static_cast<void>(provider.step(integrator, state));
        rise = std::max(rise, total_energy(provider, state) - datum - start);
    }
    std::printf("tumbling box: E_0 %.6f J, largest rise %.3e of E_0, final energy %.3e J\n", start, rise / start,
                total_energy(provider, state) - datum);
    CHECK(rise <= 1e-9 * start);
}

TEST_CASE("unilateral: a pendulum striking a joint limit loses energy at every impact", "[ENG-055][ENG-013]") {
    // Oracle 11, limits. A 1 m point pendulum released at 0.3 rad strikes a lower limit at -0.1 rad. Impact steps (a
    // non-zero limit force) are backward Euler along the row with zero restitution: E_{n+1} <= E_n (to 1e-12 of the
    // swing energy for rounding). Between impacts the bias-driven bound of E12a: E at most the last impact's end
    // energy plus (omega h)^2 of the swing energy, omega^2 = g / L.
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, -gravity, 0.0);
    Body bob;
    bob.name = "bob";
    bob.joint.type = JointType::Revolute;
    bob.joint.axis = Eigen::Vector3d::UnitZ();
    bob.mass = 1.0;
    bob.com = Eigen::Vector3d(0.0, -1.0, 0.0);
    bob.inertia = 1e-4 * Eigen::Matrix3d::Identity();
    bob.joint.lower = Eigen::VectorXd::Constant(1, -0.1);
    model.bodies.push_back(bob);
    MultibodyProvider provider(model);
    GeneralizedAlpha integrator(tier_config());
    State state{Eigen::VectorXd::Constant(1, 0.3), Eigen::VectorXd::Zero(1), 0.0};
    const double swing = gravity * (1.0 - std::cos(0.3));
    const double bound = gravity * h * h * swing;
    double reference = total_energy(provider, state);
    double previous = reference;
    int impacts = 0;
    double impact_rise = -1.0;
    double free_rise = -1.0;
    for (int n = 0; n < 10000; ++n) {
        static_cast<void>(provider.step(integrator, state));
        const double now = total_energy(provider, state);
        if (provider.outputs().joints[0].limit_force[0] > 0.0) {
            ++impacts;
            impact_rise = std::max(impact_rise, now - previous);
            reference = now;
        } else {
            free_rise = std::max(free_rise, now - reference);
        }
        previous = now;
    }
    std::printf("pendulum on a limit: %d impact steps, largest impact-step change %.3e, largest rise between %.3e (bound "
                "%.3e)\n",
                impacts, impact_rise, free_rise, bound);
    CHECK(impacts > 0);
    CHECK(impact_rise <= 1e-12 * swing);
    CHECK(free_rise <= bound);
}

// ===== Mid-run and the rolling sphere ========================================

TEST_CASE("unilateral: a payload released onto a plane lands with a and lambda carried", "[ENG-055][ENG-035]") {
    // Oracle 13. A ball held 1 cm above a plane by a payload weld to the world, released after 0.1 s: the release is a
    // model change (ENG-035), the step after it continues from the carried a (no restart: GeneralizedAlpha::starts
    // stays 1) and the ball lands by oracle 2's rule: E = T + V_g + V_c never rises above its value at the release.
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
    model.bodies.push_back(free_body("ball", 1.0, solid_sphere_inertia(1.0, radius)));
    MultibodyProvider provider(model);
    provider.set_contact_model(contact_with({sphere_on(0), floor_plane()}, 1e5, 1e3, 0.5));
    GeneralizedAlpha integrator(tier_config());
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(6), 0.0};
    set_free(state, Eigen::Vector3d(0.0, 0.0, radius + 0.01), Eigen::Matrix3d::Identity());
    provider.set_attachment(0, -1, true, state.q);
    for (int n = 0; n < 100; ++n) {
        static_cast<void>(provider.step(integrator, state));
    }
    provider.set_attachment(0, -1, false, state.q);
    const double start = total_energy(provider, state);
    double rise = 0.0;
    int restarts = 0;
    for (int n = 0; n < 1000; ++n) {
        restarts += provider.step(integrator, state).scheme_restarts;
        rise = std::max(rise, total_energy(provider, state) - start);
    }
    const double scale = gravity * 0.01;
    std::printf("payload release: largest rise %.3e of m g H, starts %d, restarts %d, final depth %.3e\n", rise / scale,
                integrator.starts(), restarts, radius - state.q[2]);
    CHECK(integrator.starts() == 1);
    CHECK(restarts == 0);
    CHECK(rise <= 1e-9 * scale);
    CHECK(state.q[2] < radius);
}

TEST_CASE("unilateral: a sphere spinning in place on a frictionless plane keeps its world velocity", "[ENG-055][ENG-020]") {
    // Brief M4-E12b-fix, item 1 (the reviewer's probe A). A sphere (1 kg, r 0.05 m) at rest at its static depth on a
    // frictionless plane, spinning at omega about a horizontal or the vertical axis, 0.3 s. In exact terms no
    // horizontal force acts (gravity and the normal row are vertical; the sphere's normal row has no angular part) and
    // the spin is constant (isotropic inertia), so the com's world velocity stays 0. Body-frame coordinates evaluated
    // the transport term at the predictor and gained -(h^2 / 6) omega x g per step: h omega g t / 6 = 0.0245 m/s at
    // 50 rad/s (engine before the fix 0.02456). In the step frame the linear block has no transport term: asserted the
    // horizontal com speed at most 1e-12 m/s (rounding, against 2.5e-2) and the normal force m g within 1e-6.
    for (const Eigen::Vector3d& spin : {Eigen::Vector3d(50.0, 0.0, 0.0), Eigen::Vector3d(25.0, 0.0, 0.0),
                                        Eigen::Vector3d(0.0, 0.0, 50.0)}) {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
        model.bodies.push_back(free_body("ball", 1.0, solid_sphere_inertia(1.0, radius)));
        MultibodyProvider provider(model);
        provider.set_contact_model(contact_with({sphere_on(0), floor_plane()}, 1e5, 1e3, 0.0));
        GeneralizedAlpha integrator(tier_config());
        State state{provider.neutral_positions(), Eigen::VectorXd::Zero(6), 0.0};
        set_free(state, Eigen::Vector3d(0.0, 0.0, radius - (gravity / 1e5)), Eigen::Matrix3d::Identity());
        state.v.head<3>() = spin;
        for (int n = 0; n < 300; ++n) {
            static_cast<void>(provider.step(integrator, state));
        }
        const Eigen::Vector3d v = com_velocity(provider, state, 0);
        std::printf("spinning sphere (%g, %g, %g) rad/s: horizontal com speed %.3e m/s (h omega g t / 6 = %.5f), "
                    "normal force / m g - 1 %.3e\n",
                    spin.x(), spin.y(), spin.z(), v.head<2>().norm(), h * spin.norm() * gravity * 0.3 / 6.0,
                    normal_force(provider) / gravity - 1.0);
        CHECK(v.head<2>().norm() <= 1e-12);
        CHECK(std::abs(normal_force(provider) / gravity - 1.0) <= 1e-6);
    }
}

TEST_CASE("unilateral: a contact point moving beyond its reach within a step is two rows for that step", "[ENG-055][ENG-020]") {
    // Brief M4-E12b-fix, item 4 (minor). A point keeps its key within a step when its body-frame position stays within
    // a tenth of the moving geometry's half diagonal (sphere r 0.05 m: 0.1 * sqrt(3) r = 8.66 mm). Rolling at speed u
    // the sphere's contact point moves u h on the sphere per step: at 1 m/s 1 mm (one row), at 10 m/s 10 mm (beyond
    // the reach): the trial end's point is a second row with its spring alone, published as a second contact record.
    // Cost of the doubled row: the spring acts twice for those steps, so the steady depth halves, m g / (2 K_n)
    // instead of m g / K_n, while the summed normal force stays m g (statics); asserted: the record count, the summed
    // normal force m g within 1 percent at the end, the depth within 10 percent of each value, and the rolling speed
    // within 1e-3 of u (the rows are passive: no gain).
    for (const double speed : {1.0, 10.0}) {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
        model.bodies.push_back(free_body("ball", 1.0, solid_sphere_inertia(1.0, radius)));
        MultibodyProvider provider(model);
        const double k = 1e5;
        provider.set_contact_model(contact_with({sphere_on(0), floor_plane()}, k, 1e3, 0.5));
        GeneralizedAlpha integrator(tier_config());
        State state{provider.neutral_positions(), Eigen::VectorXd::Zero(6), 0.0};
        set_free(state, Eigen::Vector3d(0.0, 0.0, radius - (gravity / k)), Eigen::Matrix3d::Identity());
        state.v << 0.0, speed / radius, 0.0, speed, 0.0, 0.0;
        for (int n = 0; n < 200; ++n) {
            static_cast<void>(provider.step(integrator, state));
        }
        const std::size_t records = provider.outputs().contacts.size();
        const double depth = radius - provider.body_states(state.q, state.v)[0].position.z();
        const double rolling = com_velocity(provider, state, 0).x();
        double expected = gravity / k;
        std::size_t rows = 1;
        if (speed > 0.1 * std::numbers::sqrt3 * radius / h) {
            expected = gravity / (2.0 * k);
            rows = 2;
        }
        std::printf("sphere rolling at %.1f m/s: %zu contact records, normal force / m g - 1 %.3e, depth %.4e m "
                    "(expected %.4e), speed %.9f m/s\n",
                    speed, records, normal_force(provider) / gravity - 1.0, depth, expected, rolling);
        CHECK(records == rows);
        CHECK(std::abs(normal_force(provider) / gravity - 1.0) <= 0.01);
        CHECK(std::abs(depth / expected - 1.0) <= 0.1);
        CHECK(std::abs(rolling / speed - 1.0) <= 1e-3);
    }
}

TEST_CASE("unilateral: a sphere rolls down a 20 degree slope at 5/7 g sin a on the tier", "[ENG-055][ENG-020]") {
    // Oracle 14 (brief E15's rolling sphere). m 1 kg, r 0.05 m, mu 0.5 (rolling needs mu above (2/7) tan a = 0.104).
    // Rolling without slip: a = (5/7) g sin a = 2.396 m/s^2, the normal force m g cos a. In the step frame
    // (integrator.hpp) the ball's linear velocity does not rotate within the step, so the spin (52 rad/s at 1 s) puts
    // no omega x v transport into the contact rows (before the fix: +12 percent, normal force 6.4 percent); asserted:
    // the normal force within 1 percent over [0.5, 1] s, the acceleration over [0.5, 1] s within 2 percent.
    const double angle = 20.0 * std::numbers::pi / 180.0;
    const double k = 1e5;
    const Eigen::Matrix3d r = rotation_about(Eigen::Vector3d::UnitY(), angle);
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
    model.bodies.push_back(free_body("ball", 1.0, solid_sphere_inertia(1.0, radius)));
    MultibodyProvider provider(model);
    provider.set_contact_model(contact_with({sphere_on(0), floor_plane(r)}, k, 1e3, 0.5));
    GeneralizedAlpha integrator(tier_config());
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(6), 0.0};
    set_free(state, r * Eigen::Vector3d(0.0, 0.0, radius - (gravity * std::cos(angle) / k)), Eigen::Matrix3d::Identity());
    const Eigen::Vector3d down = r * Eigen::Vector3d::UnitX();
    double first = 0.0;
    double worst = 0.0;
    for (int n = 1; n <= 1000; ++n) {
        static_cast<void>(provider.step(integrator, state));
        if (n == 500) {
            first = com_velocity(provider, state, 0).dot(down);
        }
        if (n >= 500) {
            worst = std::max(worst, std::abs(normal_force(provider) / (gravity * std::cos(angle)) - 1.0));
        }
    }
    const double accel = (com_velocity(provider, state, 0).dot(down) - first) / 0.5;
    const double target = 5.0 / 7.0 * gravity * std::sin(angle);
    std::printf("rolling sphere on the tier: %.6f m/s^2 against %.6f (%.3e); normal force error over [0.5, 1] s %.3e\n",
                accel, target, accel / target - 1.0, worst);
    CHECK(std::abs(accel / target - 1.0) <= 0.02);
    CHECK(worst <= 0.01);
}


TEST_CASE("unilateral: cost per step with one, four and sixteen resting contact points", "[ENG-055]") {
    // Cost (brief M4-E12b report; wall time printed, never asserted): boxes resting flat on a plane (4 points each)
    // or one sphere, 200 steps on each tier. At rest the set agrees after one coupled pass (the smooth pass 0, then
    // one coupled solve, then a confirming candidate call): asserted 1 coupled pass per step.
    for (const int boxes : {0, 1, 4}) {
        for (const bool tier : {false, true}) {
            MultibodyModel model;
            model.gravity = Eigen::Vector3d(0.0, 0.0, -gravity);
            const Eigen::Vector3d half = Eigen::Vector3d::Constant(0.05);
            std::vector<Geometry> geometries{floor_plane()};
            const int bodies = std::max(boxes, 1);
            for (int b = 0; b < bodies; ++b) {
                if (boxes == 0) {
                    model.bodies.push_back(free_body("ball", 1.0, solid_sphere_inertia(1.0, radius)));
                    geometries.push_back(sphere_on(b));
                } else {
                    model.bodies.push_back(free_body("box", 1.0, solid_box_inertia(1.0, half)));
                    geometries.push_back(box_on(b, half));
                }
            }
            MultibodyProvider provider(model);
            provider.set_contact_model(contact_with(geometries, 1e5, 1e3, 0.5));
            std::unique_ptr<Integrator> integrator = make_integrator(StepConfig{}, provider);
            if (tier) {
                integrator = make_integrator(tier_config(), provider);
            }
            State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
            for (int b = 0; b < bodies; ++b) {
                const Eigen::Index oq = provider.position_offset(b);
                double height = radius - (gravity / 1e5);
                if (boxes > 0) {
                    height = half.z() - (gravity / 4e5);
                }
                state.q.segment<3>(oq) = Eigen::Vector3d(0.3 * b, 0.0, height);
            }
            int passes = 0;
            const auto begin = std::chrono::steady_clock::now();
            for (int n = 0; n < 200; ++n) {
                passes = std::max(passes, provider.step(*integrator, state).unilateral_passes);
            }
            const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count() / 200.0;
            std::printf("cost: %d points, tier %d: %.3e s per step (debug), most coupled passes %d\n",
                        std::max(4 * boxes, 1), static_cast<int>(tier), wall, passes);
            if (tier) {
                CHECK(passes == 1);
            }
        }
    }
}
