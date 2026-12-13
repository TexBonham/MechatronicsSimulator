#include <Eigen/Core>
#include <Eigen/Geometry>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

#include "beam_helpers.hpp"
#include "carried_helpers.hpp"
#include "contact_helpers.hpp"
#include "energy_helpers.hpp"
#include "mechsim/engine/engine_error.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/lumped_beam.hpp"
#include "mechsim/engine/multibody_provider.hpp"
#include "multibody_fixtures.hpp"
#include "rope_helpers.hpp"

using mechsim::engine::add_lumped_beam;
using mechsim::engine::BeamEnds;
using mechsim::engine::Body;
using mechsim::engine::ConstraintType;
using mechsim::engine::ContactModel;
using mechsim::engine::DynamicsTerms;
using mechsim::engine::GeneralizedAlpha;
using mechsim::engine::GeneralizedAlphaParameters;
using mechsim::engine::Integrator;
using mechsim::engine::IntegratorScheme;
using mechsim::engine::InvalidConfigError;
using mechsim::engine::JointType;
using mechsim::engine::LoopConstraint;
using mechsim::engine::LumpedBeam;
using mechsim::engine::make_integrator;
using mechsim::engine::MultibodyModel;
using mechsim::engine::MultibodyProvider;
using mechsim::engine::SemiImplicitEuler;
using mechsim::engine::State;
using mechsim::engine::StepConfig;
using mechsim::engine::Transmission;
using mechsim::engine::TransmissionType;
using mechsim::engine::validate_scheme;
using mechsim::engine::test::crank_rocker;
using mechsim::engine::test::four_bar_closure;
using mechsim::engine::test::four_bar_model;
using mechsim::engine::test::mechanical_energy;
using mechsim::engine::test::standard_gravity;

// Second-order tier, smooth part (ENG-055, ADR 0017, brief M4-E12a): configuration, refusals, the start, the update
// equations, carried state through model changes, manifold coordinates, determinism and the default tier's bit
// identity. The reference oracles (amplification, pendulums, four-bar, cantilever) are in
// test_reference_second_order.cpp; tolerances in docs/spec/eng.md, Second-order tier.

namespace {

StepConfig tier_config(double h = StepConfig::default_step_s) {
    StepConfig config;
    config.h = h;
    config.scheme = IntegratorScheme::GeneralizedAlpha;
    return config;
}

// One body on a prismatic joint along x with a joint spring (rest 0), no gravity: u'' + (k / m) u = 0, plus an
// optional gravity along -x.
MultibodyModel oscillator(double mass, double stiffness, double g_along) {
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(-g_along, 0.0, 0.0);
    Body body;
    body.name = "mass";
    body.joint.type = JointType::Prismatic;
    body.joint.axis = Eigen::Vector3d::UnitX();
    body.mass = mass;
    body.inertia = 1e-3 * Eigen::Matrix3d::Identity();
    body.joint.stiffness = Eigen::VectorXd::Constant(1, stiffness);
    model.bodies.push_back(body);
    return model;
}

// Body 0 fixed at the origin; body 1 on a vertical prismatic joint held to it by a point row (ENG-033's fixture).
MultibodyModel held_load(double mass) {
    MultibodyModel model;
    Body anchor;
    anchor.name = "anchor";
    anchor.joint.type = JointType::Fixed;
    model.bodies.push_back(anchor);
    Body load;
    load.name = "load";
    load.joint.type = JointType::Prismatic;
    load.joint.axis = Eigen::Vector3d::UnitZ();
    load.mass = mass;
    model.bodies.push_back(load);
    LoopConstraint hold;
    hold.type = ConstraintType::Point;
    hold.body_a = 1;
    hold.body_b = 0;
    model.constraints.push_back(hold);
    return model;
}

// A point mass m at distance L below a joint about z (com at (0, -L, 0)), gravity -y; Revolute or Spherical.
MultibodyModel point_pendulum(JointType type, double length, double mass) {
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, -standard_gravity, 0.0);
    Body bob;
    bob.name = "bob";
    bob.joint.type = type;
    bob.joint.axis = Eigen::Vector3d::UnitZ();
    bob.mass = mass;
    bob.com = Eigen::Vector3d(0.0, -length, 0.0);
    bob.inertia = 1e-4 * Eigen::Matrix3d::Identity();
    model.bodies.push_back(bob);
    return model;
}

void expect_configuration_refusal(const MultibodyProvider& provider, const std::string& element) {
    try {
        static_cast<void>(make_integrator(tier_config(), provider));
        FAIL("no InvalidConfigError at configuration for " << element);
    } catch (const InvalidConfigError& error) {
        CAPTURE(error.cause());
        CHECK(error.cause().find(element) != std::string::npos);
        CHECK(error.cause().find("ADR 0017 Consequences") != std::string::npos);
        CHECK(error.time() == 0.0);
    }
}

std::uint64_t mix(std::uint64_t hash, const Eigen::VectorXd& x) {
    for (const double value : x) {
        std::uint64_t bits = 0;
        std::memcpy(&bits, &value, sizeof(bits));
        for (int b = 0; b < 8; ++b) {
            hash ^= (bits >> (8 * b)) & 0xffU;
            hash *= 1099511628211ULL;
        }
    }
    return hash;
}

// Runs 1000 steps through `direct` and `configured` from the same state and requires bit-identical states; returns
// the FNV-1a hash of the state stream (q then v per step) for the comparison against the parent commit's build.
std::uint64_t identical_runs(MultibodyProvider& a, MultibodyProvider& b, Integrator& direct, Integrator& configured,
                             const State& start) {
    State left = start;
    State right = start;
    std::uint64_t hash = 14695981039346656037ULL;
    for (int n = 0; n < 1000; ++n) {
        a.step(direct, left);
        b.step(configured, right);
        REQUIRE(left.t == right.t);
        REQUIRE((left.q.array() == right.q.array()).all());
        REQUIRE((left.v.array() == right.v.array()).all());
        hash = mix(mix(hash, left.q), left.v);
    }
    return hash;
}

}  // namespace

TEST_CASE("generalized_alpha: generalized-alpha parameters follow Chung and Hulbert in rho_inf", "[ENG-055]") {
    // Closed forms (ADR 0017, Options): alpha_m = (2 rho - 1) / (rho + 1), alpha_f = rho / (rho + 1),
    // gamma = 1/2 - alpha_m + alpha_f, beta = (1 - alpha_m + alpha_f)^2 / 4. Each value is a few exactly rounded
    // operations, so 4 ulp of 1 bounds the error.
    const double ulp = 4.0 * 2.220446049250313e-16;
    const GeneralizedAlphaParameters half = GeneralizedAlphaParameters::from_rho_inf(0.5);
    CHECK(std::abs(half.alpha_m - 0.0) <= ulp);
    CHECK(std::abs(half.alpha_f - 1.0 / 3.0) <= ulp);
    CHECK(std::abs(half.gamma - 5.0 / 6.0) <= ulp);
    CHECK(std::abs(half.beta - 4.0 / 9.0) <= ulp);
    const GeneralizedAlphaParameters one = GeneralizedAlphaParameters::from_rho_inf(1.0);
    CHECK(std::abs(one.alpha_m - 0.5) <= ulp);
    CHECK(std::abs(one.alpha_f - 0.5) <= ulp);
    CHECK(std::abs(one.gamma - 0.5) <= ulp);
    CHECK(std::abs(one.beta - 0.25) <= ulp);
    const GeneralizedAlphaParameters zero = GeneralizedAlphaParameters::from_rho_inf(0.0);
    CHECK(std::abs(zero.alpha_m + 1.0) <= ulp);
    CHECK(std::abs(zero.alpha_f) <= ulp);
    CHECK(std::abs(zero.gamma - 1.5) <= ulp);
    CHECK(std::abs(zero.beta - 1.0) <= ulp);
    const GeneralizedAlphaParameters eight = GeneralizedAlphaParameters::from_rho_inf(0.8);
    CHECK(std::abs(eight.alpha_m - 1.0 / 3.0) <= ulp);
    CHECK(std::abs(eight.alpha_f - 4.0 / 9.0) <= ulp);
    CHECK(std::abs(eight.gamma - 11.0 / 18.0) <= ulp);
    CHECK(std::abs(eight.beta - 25.0 / 81.0) <= ulp);
    const GeneralizedAlpha integrator(tier_config());
    REQUIRE(integrator.config().rho_inf.has_value());
    CHECK(integrator.config().rho_inf.value_or(0.0) == 0.5);
    CHECK(integrator.parameters().beta == half.beta);
}

TEST_CASE("generalized_alpha: the scheme fields are refused by name when inconsistent", "[ENG-055]") {
    StepConfig wrong_rho = tier_config();
    wrong_rho.rho_inf = 0.4;
    for (const StepConfig& config : {wrong_rho}) {
        try {
            validate_scheme(config);
            FAIL("rho_inf 0.4 accepted");
        } catch (const InvalidConfigError& error) {
            CHECK(error.cause().find("rho_inf") != std::string::npos);
            CHECK(error.cause().find("0.4") != std::string::npos);
        }
        CHECK_THROWS_AS(make_integrator(config), InvalidConfigError);
        CHECK_THROWS_AS(GeneralizedAlpha(config), InvalidConfigError);
    }
    StepConfig default_with_rho;
    default_with_rho.rho_inf = 0.5;
    try {
        validate_scheme(default_with_rho);
        FAIL("rho_inf set on backward_euler accepted");
    } catch (const InvalidConfigError& error) {
        CHECK(error.cause().find("rho_inf") != std::string::npos);
        CHECK(error.cause().find("backward_euler") != std::string::npos);
    }
    CHECK_THROWS_AS(make_integrator(default_with_rho), InvalidConfigError);
    CHECK_THROWS_AS(GeneralizedAlpha(StepConfig{}), InvalidConfigError);
    StepConfig explicit_half = tier_config();
    explicit_half.rho_inf = 0.5;
    CHECK_NOTHROW(validate_scheme(explicit_half));
    CHECK_NOTHROW(validate_scheme(StepConfig{}));
    CHECK(dynamic_cast<GeneralizedAlpha*>(make_integrator(tier_config()).get()) != nullptr);
    CHECK(dynamic_cast<SemiImplicitEuler*>(make_integrator(StepConfig{}).get()) != nullptr);
    const StepConfig bad_step = tier_config(0.0);
    CHECK_THROWS_AS(GeneralizedAlpha(bad_step), InvalidConfigError);
}

TEST_CASE("generalized_alpha: the tier carries contact, limits, the lock row and friction; the rest is refused until E12b2",
          "[ENG-055]") {
    // Brief M4-E12b lifts the refusals of contact pairs, joint limits, the screw lock row and joint friction (the
    // coupled solve, test_generalized_alpha_unilateral.cpp); brief E12b2 those of drag and ropes (Parts A, B), of
    // efficiency below one (Part C, test_generalized_alpha_losses.cpp) and of carried joints on a member whose parent
    // is fixed (Part D, test_generalized_alpha_carried.cpp); a carried joint on a moving parent stays refused by name
    // (its lagged load grows the coupled modes on the tier, multibody_provider.cpp above carried_parent_fixed).
    SECTION("contact pair, joint limit and joint friction are carried") {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d(0.0, 0.0, -standard_gravity);
        model.bodies.push_back(mechsim::engine::test::free_body(
            "ball", 1.0, mechsim::engine::test::solid_sphere_inertia(1.0, 0.05)));
        MultibodyProvider ball(model);
        ContactModel contacts;
        mechsim::engine::Geometry sphere = mechsim::engine::test::geometry("sphere", 0);
        sphere.radius = 0.05;
        contacts.geometries = {sphere, mechsim::engine::test::floor_plane()};
        ball.set_contact_model(contacts);
        CHECK(ball.unilateral_elements().empty());
        CHECK_NOTHROW(make_integrator(tier_config(), ball));
        MultibodyModel limited = oscillator(1.0, 100.0, 0.0);
        limited.bodies[0].joint.lower = Eigen::VectorXd::Constant(1, -0.1);
        limited.bodies[0].joint.friction = Eigen::VectorXd::Constant(1, 0.5);
        const MultibodyProvider joint(limited);
        CHECK(joint.unilateral_elements().empty());
        CHECK_NOTHROW(make_integrator(tier_config(), joint));
    }
    SECTION("screw lock row and efficiency below one carried (brief M4-E12b2 Part C)") {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d::Zero();
        Body shaft;
        shaft.name = "shaft";
        shaft.joint.type = JointType::Revolute;
        shaft.mass = 0.1;
        shaft.inertia = 1e-4 * Eigen::Matrix3d::Identity();
        model.bodies.push_back(shaft);
        Body nut;
        nut.name = "nut";
        nut.joint.type = JointType::Prismatic;
        nut.mass = 1.0;
        model.bodies.push_back(nut);
        Transmission screw;
        screw.type = TransmissionType::LeadScrew;
        screw.input_body = 0;
        screw.output_body = 1;
        screw.ratio = 0.002;
        screw.efficiency = 0.3;
        screw.back_efficiency = 0.3;
        screw.self_locking = true;
        model.transmissions.push_back(screw);
        const MultibodyProvider provider(model);
        CHECK(provider.unilateral_elements().empty());
        CHECK_NOTHROW(make_integrator(tier_config(), provider));
    }
    SECTION("transmission efficiency below one carried (brief M4-E12b2 Part C)") {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d::Zero();
        Body shaft;
        shaft.name = "shaft";
        shaft.joint.type = JointType::Revolute;
        shaft.mass = 0.1;
        shaft.inertia = 1e-4 * Eigen::Matrix3d::Identity();
        model.bodies.push_back(shaft);
        Body carriage;
        carriage.name = "carriage";
        carriage.joint.type = JointType::Prismatic;
        carriage.mass = 1.0;
        model.bodies.push_back(carriage);
        Transmission belt;
        belt.input_body = 0;
        belt.output_body = 1;
        belt.ratio = 0.01;
        belt.efficiency = 0.9;
        model.transmissions.push_back(belt);
        const MultibodyProvider provider(model);
        CHECK(provider.unilateral_elements().empty());
        CHECK_NOTHROW(make_integrator(tier_config(), provider));
        model.transmissions[0].efficiency = 1.0;
        model.transmissions[0].back_efficiency = 0.95;
        const MultibodyProvider back(model);
        CHECK(back.unilateral_elements().empty());
    }
    SECTION("rope and its drag are carried (brief M4-E12b2)") {
        mechsim::engine::test::RopePendulum rope = mechsim::engine::test::rope_pendulum(2, 1.0, 0.01, 0.1, 0.0);
        const MultibodyProvider provider(rope.model);
        CHECK(provider.unilateral_elements().empty());
        CHECK_NOTHROW(make_integrator(tier_config(), provider));
        rope.model.air_density = 1.2;
        rope.model.ropes[0].drag_coefficient = 1.2;
        rope.model.ropes[0].diameter = 0.01;
        const MultibodyProvider dragged(rope.model);
        CHECK(dragged.unilateral_elements().empty());
    }
    SECTION("carried joint: carried on a fixed parent, refused on a moving one (brief M4-E12b2 Part D)") {
        for (const mechsim::engine::test::ParentKind kind :
             {mechsim::engine::test::ParentKind::World, mechsim::engine::test::ParentKind::Fixed}) {
            const mechsim::engine::test::CarriedRig rig =
                mechsim::engine::test::carried_rig(BeamEnds::Cantilever, 8, 1.0, 0.5, true, kind);
            const MultibodyProvider provider(rig.model);
            CHECK(provider.unilateral_elements().empty());
            CHECK_NOTHROW(make_integrator(tier_config(), provider));
        }
        const mechsim::engine::test::CarriedRig sliding = mechsim::engine::test::carried_rig(
            BeamEnds::Cantilever, 8, 1.0, 0.5, true, mechsim::engine::test::ParentKind::Sliding);
        const MultibodyProvider provider(sliding.model);
        const std::string name = "carried joint of member 0 (body " + std::to_string(sliding.carriage) + ": ";
        expect_configuration_refusal(provider, name);
        CHECK(provider.unilateral_elements().size() == 1);
        CHECK(provider.unilateral_elements().front().find("parent moves") != std::string::npos);
    }
}

namespace {

// One coordinate of unit mass, no force, naming one element the tier does not carry (the refusal machinery once the
// engine's own elements are all carried, brief M4-E12b2).
class RefusedProvider final : public mechsim::engine::DynamicsProvider {
public:
    [[nodiscard]] Eigen::Index position_size() const override { return 1; }
    [[nodiscard]] Eigen::Index velocity_size() const override { return 1; }
    void evaluate(double /*t*/, const Eigen::VectorXd& /*q*/, const Eigen::VectorXd& /*v*/,
                  mechsim::engine::DynamicsTerms& terms) const override {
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
    [[nodiscard]] std::vector<std::string> unilateral_elements() const override { return {"mock element"}; }
};

}  // namespace

TEST_CASE("generalized_alpha: the configuration path with the model refuses an element there; the default tier takes it",
          "[ENG-055]") {
    // Finding 4b of brief M4-E12a2: an element the model holds at configuration is refused by
    // make_integrator(config, provider) before any step; one that appears mid-run is refused by the step's own
    // check, the state unchanged. The engine's own elements are all carried after brief M4-E12b2, so a provider
    // naming one stands in for them.
    const RefusedProvider refused;
    try {
        static_cast<void>(make_integrator(tier_config(), refused));
        FAIL("no InvalidConfigError at configuration");
    } catch (const InvalidConfigError& error) {
        CHECK(error.cause().find("mock element") != std::string::npos);
        CHECK(error.cause().find("ADR 0017 Consequences") != std::string::npos);
        CHECK(error.time() == 0.0);
    }
    const std::unique_ptr<Integrator> euler = make_integrator(StepConfig{}, refused);
    CHECK(dynamic_cast<SemiImplicitEuler*>(euler.get()) != nullptr);
    GeneralizedAlpha stepped(tier_config());
    State state{Eigen::VectorXd::Constant(1, 0.25), Eigen::VectorXd::Constant(1, 1.0), 0.5};
    const State before = state;
    CHECK_THROWS_AS(stepped.step(refused, state), InvalidConfigError);
    CHECK(state.q == before.q);
    CHECK(state.v == before.v);
    CHECK(state.t == before.t);
    const MultibodyProvider smooth(oscillator(1.0, 100.0, 0.0));
    const std::unique_ptr<Integrator> tier = make_integrator(tier_config(), smooth);
    CHECK(dynamic_cast<GeneralizedAlpha*>(tier.get()) != nullptr);
    StepConfig wrong = tier_config();
    wrong.rho_inf = 0.4;
    CHECK_THROWS_AS(make_integrator(wrong, smooth), InvalidConfigError);
}

TEST_CASE("generalized_alpha: one step follows the update equations from both start rules", "[ENG-055]") {
    // m u'' = -k u - m g on a prismatic joint, D = 0, K = k, f - c = -k u - m g. Start at (u0, 0).
    // Filtered start: a_0 = (f - c - h K v0) / (m + h^2 k); static rule: a_0 = (f - c) / m. Then
    // u_p = u0 + (h^2 / 2) a0, v_p = h a0, r = (1 - af)(m a0 + k u_p + m g) + af (m a0 + k u0 + m g),
    // S = (1 - am) m + (1 - af) beta h^2 k, da = -r / S, u1 = u_p + beta h^2 da, v1 = v_p + gamma h da,
    // a1 = a0 + da. A handful of rounded operations: 1e-12 relative.
    const double m = 2.0;
    const double k = 5000.0;
    const double g = standard_gravity;
    const double u0 = 0.01;
    for (const bool marked : {false, true}) {
        MultibodyProvider provider(oscillator(m, k, g));
        GeneralizedAlpha integrator(tier_config());
        const double h = integrator.config().h;
        const GeneralizedAlphaParameters& p = integrator.parameters();
        State state{Eigen::VectorXd::Constant(1, u0), Eigen::VectorXd::Zero(1), 0.0};
        if (marked) {
            provider.mark_static_start(state);
        }
        double a0 = (-k * u0 - m * g) / (m + h * h * k);
        if (marked) {
            a0 = (-k * u0 - m * g) / m;
        }
        const double up = u0 + 0.5 * h * h * a0;
        const double vp = h * a0;
        const double r = (1.0 - p.alpha_f) * (m * a0 + k * up + m * g) + p.alpha_f * (m * a0 + k * u0 + m * g);
        const double s = (1.0 - p.alpha_m) * m + (1.0 - p.alpha_f) * p.beta * h * h * k;
        const double da = -r / s;
        provider.step(integrator, state);
        CAPTURE(marked);
        CHECK(std::abs(state.q[0] - (up + p.beta * h * h * da)) <= 1e-12 * std::abs(u0));
        CHECK(std::abs(state.v[0] - (vp + p.gamma * h * da)) <= 1e-12 * std::abs(vp + p.gamma * h * da));
        CHECK(std::abs(integrator.acceleration()[0] - (a0 + da)) <= 1e-12 * std::abs(a0 + da));
        CHECK(integrator.starts() == 1);
    }
}

TEST_CASE("generalized_alpha: a repeated step from the same start reuses the carried state; a replaced state starts afresh",
          "[ENG-055]") {
    MultibodyProvider provider(oscillator(1.0, 400.0, 0.0));
    GeneralizedAlpha integrator(tier_config());
    State state{Eigen::VectorXd::Constant(1, 0.1), Eigen::VectorXd::Zero(1), 0.0};
    for (int n = 0; n < 10; ++n) {
        provider.step(integrator, state);
    }
    REQUIRE(integrator.starts() == 1);
    const State start = state;
    State first = start;
    provider.step(integrator, first);
    const Eigen::VectorXd first_a = integrator.acceleration();
    State second = start;
    provider.step(integrator, second);
    CHECK((first.q.array() == second.q.array()).all());
    CHECK((first.v.array() == second.v.array()).all());
    CHECK((first_a.array() == integrator.acceleration().array()).all());
    CHECK(integrator.starts() == 1);
    provider.step(integrator, second);
    CHECK(integrator.starts() == 1);
    State replaced{Eigen::VectorXd::Constant(1, 0.05), Eigen::VectorXd::Zero(1), second.t};
    provider.step(integrator, replaced);
    CHECK(integrator.starts() == 2);
}

TEST_CASE("generalized_alpha: StepHealth tells a repeated step from a restart on a foreign state", "[ENG-055]") {
    // Finding 4a of brief M4-E12a2: the carried a and lambda belong to the state the last step ended on (or
    // started from, for a repeat); any other state restarts the scheme, and the step reports it in
    // StepHealth::scheme_restarts (1, else 0). The first step's start is not a restart. A state equal to the end
    // state but for the last bit of t is foreign.
    const MultibodyProvider provider(oscillator(1.0, 400.0, 0.0));
    GeneralizedAlpha integrator(tier_config());
    State state{Eigen::VectorXd::Constant(1, 0.1), Eigen::VectorXd::Zero(1), 0.0};
    CHECK(integrator.step(provider, state).scheme_restarts == 0);
    for (int n = 0; n < 5; ++n) {
        CHECK(integrator.step(provider, state).scheme_restarts == 0);
    }
    const State start = state;
    State again = start;
    CHECK(integrator.step(provider, again).scheme_restarts == 0);
    again = start;
    CHECK(integrator.step(provider, again).scheme_restarts == 0);
    CHECK(integrator.restarts() == 0);
    State shifted = again;
    shifted.t = std::nextafter(again.t, 1.0);
    CHECK(integrator.step(provider, shifted).scheme_restarts == 1);
    CHECK(integrator.restarts() == 1);
    CHECK(integrator.step(provider, shifted).scheme_restarts == 0);
    State moved = shifted;
    moved.v[0] += 1e-12;
    CHECK(integrator.step(provider, moved).scheme_restarts == 1);
    CHECK(integrator.restarts() == 2);
    CHECK(integrator.starts() == 3);
    SemiImplicitEuler euler(StepConfig{});
    CHECK(euler.step(provider, moved).scheme_restarts == 0);
}

TEST_CASE("generalized_alpha: the start never raises a linear oscillator's energy, every phase, x from 1e-3 to 1e4", "[ENG-055]") {
    // Oracle 8 (ADR 0017, Start: no rise on one linear mode at any x and phase [startbe.py]). Unit mass, k = omega^2,
    // x = omega h; start u0 = cos(phi), v0 = -omega sin(phi), E0 = omega^2 / 2 for every phase. Each step's
    // E = (v^2 + omega^2 u^2) / 2 must stay at most E0 (1 + 1e-12) over 1.25 periods or 400 steps, whichever is
    // longer (the start's transient is over within a period at every x).
    const double h = StepConfig::default_step_s;
    double worst = -1.0;
    for (const double x : {1e-3, 1e-2, 0.1, 1.0, 10.0, 100.0, 1e3, 1e4}) {
        const double omega = x / h;
        const MultibodyModel model = oscillator(1.0, omega * omega, 0.0);
        const auto steps = static_cast<int>(std::max(400.0, std::ceil(1.25 * 2.0 * std::numbers::pi / x)));
        for (int phase = 0; phase < 8; ++phase) {
            const double phi = phase * std::numbers::pi / 4.0;
            MultibodyProvider provider(model);
            GeneralizedAlpha integrator(tier_config());
            State state{Eigen::VectorXd::Constant(1, std::cos(phi)), Eigen::VectorXd::Constant(1, -omega * std::sin(phi)),
                        0.0};
            const double e0 = 0.5 * omega * omega;
            double rise = -1.0;
            for (int n = 0; n < steps; ++n) {
                provider.step(integrator, state);
                const double e = 0.5 * (state.v[0] * state.v[0] + omega * omega * state.q[0] * state.q[0]);
                rise = std::max(rise, (e - e0) / e0);
            }
            CAPTURE(x, phase, rise);
            CHECK(rise <= 1e-12);
            worst = std::max(worst, rise);
        }
    }
    WARN("ENG-055 start: largest relative energy rise over x in [1e-3, 1e4] and 8 phases " << worst
                                                                                          << " (bound 1e-12)");
}

TEST_CASE("generalized_alpha: a spherical joint integrates the increment on the manifold like the revolute joint", "[ENG-055]") {
    // In plane motion about z a spherical joint's rotation composes like an angle: q_p = integrate(q_n, v_n +
    // (h / 2) a_n, h) turns by h (v_n + (h / 2) a_n), q_{n+1} = integrate(q_p, beta h da, h) by beta h^2 da, the
    // revolute joint's sums. The two pendulums agree to round-off growth (1e-10 rad over 2000 steps) and the
    // quaternion stays unit to 1e-12. A conical start (out-of-plane rate) exercises all three rates: the energy
    // rise stays below (omega h)^2 of the swing energy (ADR 0017 bias-driven bound, omega = sqrt(g / L')).
    const double length = 1.0;
    const double theta0 = 0.3;
    MultibodyProvider revolute(point_pendulum(JointType::Revolute, length, 1.0));
    MultibodyProvider spherical(point_pendulum(JointType::Spherical, length, 1.0));
    GeneralizedAlpha flat(tier_config());
    GeneralizedAlpha ball(tier_config());
    State a{Eigen::VectorXd::Constant(1, theta0), Eigen::VectorXd::Zero(1), 0.0};
    const Eigen::Quaterniond turn(Eigen::AngleAxisd(theta0, Eigen::Vector3d::UnitZ()));
    State b{Eigen::Vector4d(turn.w(), turn.x(), turn.y(), turn.z()), Eigen::VectorXd::Zero(3), 0.0};
    double largest = 0.0;
    for (int n = 0; n < 2000; ++n) {
        revolute.step(flat, a);
        spherical.step(ball, b);
        const double angle = 2.0 * std::atan2(b.q[3], b.q[0]);
        largest = std::max(largest, std::abs(angle - a.q[0]));
        REQUIRE(std::abs(b.q.norm() - 1.0) <= 1e-12);
    }
    CAPTURE(largest);
    CHECK(largest <= 1e-10);

    MultibodyProvider cone(point_pendulum(JointType::Spherical, length, 1.0));
    GeneralizedAlpha tier(tier_config());
    State c{Eigen::Vector4d(turn.w(), turn.x(), turn.y(), turn.z()), Eigen::Vector3d(0.0, 1.0, 0.0), 0.0};
    const double e0 = mechanical_energy(cone, c);
    const State rest{Eigen::Vector4d(1.0, 0.0, 0.0, 0.0), Eigen::VectorXd::Zero(3), 0.0};
    const double swing = e0 - mechanical_energy(cone, rest);
    const double pivot_inertia = 1e-4 + length * length;
    const double omega = std::sqrt(standard_gravity * length / pivot_inertia);
    const double h = tier.config().h;
    double rise = 0.0;
    for (int n = 0; n < 4000; ++n) {
        cone.step(tier, c);
        rise = std::max(rise, mechanical_energy(cone, c) - e0);
        REQUIRE(std::abs(c.q.norm() - 1.0) <= 1e-12);
    }
    CAPTURE(rise, swing, omega * h);
    CHECK(rise <= (omega * h) * (omega * h) * swing);
}

TEST_CASE("generalized_alpha: a spherical pendulum in 3D is second order on the tier", "[ENG-055]") {
    // Finding 1c of brief M4-E12a2: a tri-axial bob (I = diag(1, 2, 3) 1e-2 kg m^2, com 1 m below the joint) from a
    // turned pose with all three rates, 2 s at h = 1, 0.5, 0.25, 0.125 ms. Second order: the self-convergence
    // differences abs(q_h - q_h/2) fall by 4 per halving, asserted within 5 percent (the reviewer saw 3.995, 3.998).
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, -standard_gravity, 0.0);
    Body bob;
    bob.name = "bob";
    bob.joint.type = JointType::Spherical;
    bob.mass = 1.0;
    bob.com = Eigen::Vector3d(0.0, -1.0, 0.0);
    bob.inertia = Eigen::Vector3d(1e-2, 2e-2, 3e-2).asDiagonal();
    model.bodies.push_back(bob);
    const Eigen::Quaterniond turn(Eigen::AngleAxisd(0.5, Eigen::Vector3d(0.3, 0.2, 1.0).normalized()));
    std::vector<Eigen::VectorXd> ends;
    for (const double step : {1e-3, 5e-4, 2.5e-4, 1.25e-4}) {
        MultibodyProvider provider(model);
        GeneralizedAlpha integrator(tier_config(step));
        State state{Eigen::Vector4d(turn.w(), turn.x(), turn.y(), turn.z()), Eigen::Vector3d(0.7, 1.5, -0.4), 0.0};
        const long steps = std::lround(2.0 / step);
        for (long n = 0; n < steps; ++n) {
            provider.step(integrator, state);
        }
        ends.push_back(state.q);
    }
    const double r1 = (ends[0] - ends[1]).norm() / (ends[1] - ends[2]).norm();
    const double r2 = (ends[1] - ends[2]).norm() / (ends[2] - ends[3]).norm();
    WARN("ENG-055 spherical pendulum, self-convergence ratios " << r1 << ", " << r2 << " (second order: 4)");
    CHECK(std::abs(r1 / 4.0 - 1.0) <= 0.05);
    CHECK(std::abs(r2 / 4.0 - 1.0) <= 0.05);
}

TEST_CASE("generalized_alpha: a released row's multiplier is dropped and a is carried through the change", "[ENG-055][ENG-033]") {
    // Oracle 12 (constraint removal). Held: a = 0 and the row carries m g (published force m g, 1e-9). The removal
    // does no work. Its step starts from a_n = 0 with the row gone: r = m g (both halves), S = (1 - alpha_m) m,
    // da = -g, so a_{n+1} = -g, v = gamma h (-g), z = -beta h^2 g, and E changes by m g^2 h^2 (gamma^2 / 2 - beta)
    // = -(7 / 72) m g^2 h^2 (dissipated by the jump); after it a constant force is integrated exactly (Newmark is
    // exact for constant acceleration), so E stays put to round-off. Asserted: the change step's energy to 1e-9 of
    // m g^2 h^2 against the formula, then no rise above the post-change energy beyond 1e-9 of m g times the drop.
    const double m = 2.0;
    const double g = standard_gravity;
    MultibodyProvider held(held_load(m));
    GeneralizedAlpha integrator(tier_config());
    const double h = integrator.config().h;
    const GeneralizedAlphaParameters& p = integrator.parameters();
    State state{held.neutral_positions(), Eigen::VectorXd::Zero(held.velocity_size()), 0.0};
    for (int n = 0; n < 100; ++n) {
        held.step(integrator, state);
    }
    CHECK(std::abs(state.q[0]) <= 1e-12);
    CHECK(std::abs(held.outputs().constraints[0].force.z() - m * g) <= 1e-9 * m * g);
    REQUIRE(integrator.multiplier_keys().size() == 1);
    const double before = mechanical_energy(held, state);
    held.disable_constraint(0);
    held.step(integrator, state);
    CHECK(integrator.starts() == 1);
    CHECK(integrator.multiplier_keys().empty());
    CHECK(std::abs(integrator.acceleration()[0] + g) <= 1e-12 * g);
    CHECK(std::abs(state.v[0] + p.gamma * h * g) <= 1e-12 * h * g);
    const double jump = m * g * g * h * h * (0.5 * p.gamma * p.gamma - p.beta);
    const double after = mechanical_energy(held, state);
    CAPTURE(before, after, jump);
    CHECK(std::abs(after - before - jump) <= 1e-9 * m * g * g * h * h);
    double rise = 0.0;
    for (int n = 0; n < 500; ++n) {
        held.step(integrator, state);
        rise = std::max(rise, mechanical_energy(held, state) - after);
    }
    CHECK(integrator.starts() == 1);
    CHECK(rise <= 1e-9 * m * g * std::abs(state.q[0]));
}

TEST_CASE("generalized_alpha: a mid-run stiffness change is accounted by its work with a carried", "[ENG-055][ENG-032]") {
    // Oracle 12 (stiffness change). Cantilever, 4 segments of the 1 m steel bar, no gravity, released from a
    // static tip-load shape of 1e-3 L. E = v^T H v / 2 + q^T K q / 2 (rest 0, K from evaluate, the current
    // stiffness). Setting node 1's stiffness from k to k / 2 at step 300 does work W = (k / 2 - k) q_j^2 / 2 at that
    // state (the potential changes, the state does not). The elastic class's bound (ADR 0017, energy oracle): E - W
    // never rises above E_0 by more than 1e-9 of E_0, and the change does not restart the scheme.
    const mechsim::engine::BeamSpec spec =
        mechsim::engine::test::steel_bar(1.0, BeamEnds::Cantilever, 4);
    MultibodyModel model;
    model.gravity = Eigen::Vector3d::Zero();
    const LumpedBeam beam = add_lumped_beam(model, spec);
    MultibodyProvider provider(model);
    GeneralizedAlpha integrator(tier_config());
    Eigen::VectorXd q = provider.neutral_positions();
    const double load = 3.0 * mechsim::engine::test::flexural_rigidity(spec) * 1e-3;
    for (std::size_t j = 0; j < beam.bodies.size(); ++j) {
        q[provider.position_offset(beam.bodies[j])] = -load * (1.0 - beam.starts[j]) / beam.node_stiffness;
    }
    State state{q, Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
    const auto energy = [&](const State& s) {
        DynamicsTerms terms;
        provider.evaluate(s.t, s.q, s.v, terms);
        return 0.5 * s.v.dot(terms.mass * s.v) + 0.5 * s.q.dot(terms.stiffness * s.q);
    };
    const double e0 = energy(state);
    const auto nodes = mechsim::engine::member_nodes(beam);
    const Eigen::Index dof = provider.velocity_offset(nodes[1]);
    double work = 0.0;
    double rise = 0.0;
    for (int n = 0; n < 1000; ++n) {
        if (n == 300) {
            const double angle = state.q[provider.position_offset(nodes[1])];
            DynamicsTerms terms;
            provider.evaluate(state.t, state.q, state.v, terms);
            const double k = terms.stiffness(dof, dof);
            provider.set_spring_stiffness(0, 1, 0.5 * k);
            work = 0.5 * (0.5 * k - k) * angle * angle;
        }
        provider.step(integrator, state);
        rise = std::max(rise, energy(state) - work - e0);
    }
    CAPTURE(e0, work, rise);
    CHECK(work < 0.0);
    CHECK(rise <= 1e-9 * e0);
    CHECK(integrator.starts() == 1);
}

TEST_CASE("generalized_alpha: the tier is deterministic: two runs of the four-bar are bit-identical", "[ENG-055][ENG-023]") {
    // Oracle 11 on the fixture of oracle 5 (test_reference_second_order.cpp, swing_bar: links 0.5, 0.5, 0.5 m,
    // pivots 0.3 m apart, 1 kg/m, hanging under gravity along -y, released 1 rad from hanging; 10 s at 1 ms).
    const mechsim::engine::test::FourBar bar{0.5, 0.5, 0.5, 0.3, 1.0};
    const MultibodyModel model = four_bar_model(bar, Eigen::Vector3d(0.0, -standard_gravity, 0.0));
    const Eigen::Vector3d closed = -four_bar_closure(bar, std::numbers::pi / 2.0 - 1.0);
    std::vector<State> runs;
    for (int run = 0; run < 2; ++run) {
        MultibodyProvider provider(model);
        GeneralizedAlpha integrator(tier_config());
        State state{closed, Eigen::VectorXd::Zero(3), 0.0};
        for (int n = 0; n < 10000; ++n) {
            provider.step(integrator, state);
        }
        runs.push_back(state);
    }
    CHECK((runs[0].q.array() == runs[1].q.array()).all());
    CHECK((runs[0].v.array() == runs[1].v.array()).all());
}

TEST_CASE("generalized_alpha: backward Euler through the configuration path is bit-identical to the direct construction",
          "[ENG-055][ENG-003]") {
    // Oracle 9 (invariant 6): three existing fixtures, 1000 steps each, through SemiImplicitEuler constructed the
    // old way and through make_integrator with backward_euler named; every state equal bit for bit. The printed hash
    // (FNV-1a over the q and v bytes of every step) is the one compared against the parent commit's build.
    StepConfig named;
    named.scheme = IntegratorScheme::BackwardEuler;
    SECTION("members: cantilever, 8 segments, released from a tip-load shape") {
        const mechsim::engine::BeamSpec spec =
            mechsim::engine::test::steel_bar(1.0, BeamEnds::Cantilever, 8);
        MultibodyModel model;
        model.gravity = Eigen::Vector3d(0.0, -standard_gravity, 0.0);
        const LumpedBeam beam = add_lumped_beam(model, spec);
        MultibodyProvider a(model);
        MultibodyProvider b(model);
        Eigen::VectorXd q = a.neutral_positions();
        for (std::size_t j = 0; j < beam.bodies.size(); ++j) {
            q[a.position_offset(beam.bodies[j])] = 1e-3 * static_cast<double>(j + 1);
        }
        SemiImplicitEuler direct(StepConfig{});
        const std::unique_ptr<Integrator> configured = make_integrator(named);
        const std::uint64_t hash =
            identical_runs(a, b, direct, *configured, State{q, Eigen::VectorXd::Zero(a.velocity_size()), 0.0});
        WARN("ENG-055 bit identity, members: state-stream hash " << hash);
    }
    SECTION("loop closure: crank-rocker four-bar under gravity") {
        const mechsim::engine::test::FourBar bar = crank_rocker();
        const MultibodyModel model = four_bar_model(bar, Eigen::Vector3d(0.0, -standard_gravity, 0.0));
        MultibodyProvider a(model);
        MultibodyProvider b(model);
        SemiImplicitEuler direct(StepConfig{});
        const std::unique_ptr<Integrator> configured = make_integrator(named);
        const std::uint64_t hash = identical_runs(
            a, b, direct, *configured, State{four_bar_closure(bar, 0.3), Eigen::Vector3d(2.0, 0.0, 0.0), 0.0});
        WARN("ENG-055 bit identity, loop closure: state-stream hash " << hash);
    }
    SECTION("contact: a sphere dropped onto the floor") {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d(0.0, 0.0, -standard_gravity);
        model.bodies.push_back(mechsim::engine::test::free_body(
            "ball", 1.0, mechsim::engine::test::solid_sphere_inertia(1.0, 0.05)));
        ContactModel contacts;
        mechsim::engine::Geometry ball = mechsim::engine::test::geometry("sphere", 0);
        ball.radius = 0.05;
        contacts.geometries = {ball, mechsim::engine::test::floor_plane()};
        MultibodyProvider a(model);
        MultibodyProvider b(model);
        a.set_contact_model(contacts);
        b.set_contact_model(contacts);
        Eigen::VectorXd q = a.neutral_positions();
        q[2] = 0.06;
        Eigen::VectorXd v = Eigen::VectorXd::Zero(6);
        v[3] = 0.3;
        SemiImplicitEuler direct(StepConfig{});
        const std::unique_ptr<Integrator> configured = make_integrator(named);
        const std::uint64_t hash = identical_runs(a, b, direct, *configured, State{q, v, 0.0});
        WARN("ENG-055 bit identity, contact: state-stream hash " << hash);
    }
}

TEST_CASE("generalized_alpha: the gravity mode of the bias line is sqrt((g / L) cos theta) on a point pendulum",
          "[ENG-055]") {
    // A point mass m at L on a revolute joint about z under gravity -y: the generalized gravity force at angle theta
    // is g(theta) = -m g L sin(theta), so K_g = -dg/dtheta = m g L cos(theta) and H = m L^2 (the bob's inertia about
    // its com 1e-12 kg m^2 adds 1e-12 relative): omega_b^2 = (g / L) cos(theta). The central difference over +-1e-6
    // errs by (1e-6)^2 / 6 relative and its rounding by about 1e-16 m g L / 1e-6: both far below the 1e-6 asserted.
    // A free body under gravity alone has no gravity mode: the force is constant in the body's position and its
    // angular rows vanish (H^-1 g has no angular part at any pose), so omega_b^2 is 0 to the differences' rounding,
    // asserted below 1e-6 g / (1 m).
    const double g = standard_gravity;
    for (const double length : {0.5, 2.0}) {
        for (const double theta : {0.0, 0.4, 1.2}) {
            MultibodyModel model;
            model.gravity = Eigen::Vector3d(0.0, -g, 0.0);
            Body bob;
            bob.name = "bob";
            bob.joint.type = JointType::Revolute;
            bob.joint.axis = Eigen::Vector3d::UnitZ();
            bob.mass = 1.5;
            bob.com = Eigen::Vector3d(0.0, -length, 0.0);
            bob.inertia = 1e-12 * Eigen::Matrix3d::Identity();
            model.bodies.push_back(bob);
            const MultibodyProvider provider(model);
            const double omega = provider.gravity_mode_frequency(Eigen::VectorXd::Constant(1, theta));
            const double expected = (g / length) * std::cos(theta);
            CHECK(std::abs((omega * omega) / expected - 1.0) <= 1e-6);
        }
    }
    MultibodyModel free_model;
    free_model.gravity = Eigen::Vector3d(0.0, -g, 0.0);
    Body body;
    body.name = "free";
    body.joint.type = JointType::Free;
    body.mass = 2.0;
    body.com = Eigen::Vector3d(0.1, 0.0, 0.05);
    body.inertia = Eigen::Vector3d(1e-2, 2e-2, 3e-2).asDiagonal();
    free_model.bodies.push_back(body);
    const MultibodyProvider free_provider(free_model);
    const Eigen::VectorXd q = free_provider.neutral_positions();
    const double omega = free_provider.gravity_mode_frequency(q);
    CHECK(omega * omega <= 1e-6 * g);
    MultibodyModel still = free_model;
    still.gravity = Eigen::Vector3d::Zero();
    CHECK(MultibodyProvider(still).gravity_mode_frequency(q) == 0.0);
    CHECK_THROWS_AS(free_provider.gravity_mode_frequency(Eigen::VectorXd::Zero(1)), mechsim::engine::InvalidModelError);
}
