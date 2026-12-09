#include <Eigen/Core>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <limits>

#include "mechsim/engine/dynamics_provider.hpp"
#include "mechsim/engine/engine_error.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/lumped_beam.hpp"
#include "mechsim/engine/member_loads.hpp"
#include "mechsim/engine/multibody_model.hpp"
#include "mechsim/engine/multibody_provider.hpp"

using mechsim::engine::BeamEnds;
using mechsim::engine::BeamSpec;
using mechsim::engine::Body;
using mechsim::engine::ConstraintType;
using mechsim::engine::DynamicsTerms;
using mechsim::engine::InvalidModelError;
using mechsim::engine::JointType;
using mechsim::engine::LoopConstraint;
using mechsim::engine::LumpedBeam;
using mechsim::engine::ModelChange;
using mechsim::engine::MultibodyModel;
using mechsim::engine::MultibodyProvider;
using mechsim::engine::SemiImplicitEuler;
using mechsim::engine::State;
using mechsim::engine::StepConfig;

// Mid-run model changes (ENG-031 to ENG-034, PHY-008) and member registration (ENG-030): unit behaviour, exact
// values (the changes write the spring arrays and constraint rows directly; no tolerance beyond rounding).

namespace {

BeamSpec beam_spec(BeamEnds ends) {
    BeamSpec spec;
    spec.youngs_modulus = 2.0e11;
    spec.area_moment = 1e-10;
    spec.density = 7850.0;
    spec.area = 1e-4;
    spec.length = 1.0;
    spec.segments = 4;
    spec.ends = ends;
    return spec;
}

// Body 0 fixed to the world at the origin; body 1 on a vertical prismatic joint held to body 0 by a point constraint.
MultibodyModel held_load() {
    MultibodyModel model;
    Body anchor;
    anchor.name = "anchor";
    anchor.joint.type = JointType::Fixed;
    model.bodies.push_back(anchor);
    Body load;
    load.name = "load";
    load.joint.type = JointType::Prismatic;
    load.joint.axis = Eigen::Vector3d::UnitZ();
    load.mass = 2.0;
    model.bodies.push_back(load);
    LoopConstraint hold;
    hold.type = ConstraintType::Point;
    hold.body_a = 1;
    hold.body_b = 0;
    model.constraints.push_back(hold);
    return model;
}

State rest_state(const MultibodyProvider& provider) {
    return State{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
}

}  // namespace

TEST_CASE("every lumped beam is registered as a member and publishes end-loads each step", "[ENG-030]") {
    MultibodyModel model;
    const LumpedBeam cantilever = add_lumped_beam(model, beam_spec(BeamEnds::Cantilever));
    const LumpedBeam supported = add_lumped_beam(model, beam_spec(BeamEnds::SimplySupported));
    REQUIRE(model.members.size() == 2);
    REQUIRE(model.members[0].bodies == cantilever.bodies);
    REQUIRE(member_nodes(cantilever) == cantilever.bodies);
    const auto nodes = member_nodes(supported);
    REQUIRE(nodes.size() == 4);
    REQUIRE(nodes.front() == supported.bodies[1]);
    MultibodyProvider provider(model);
    SemiImplicitEuler integrator(StepConfig{});
    State state = rest_state(provider);
    REQUIRE(provider.outputs().members.empty());
    provider.step(integrator, state);
    REQUIRE(provider.outputs().members.size() == 2);
    provider.step(integrator, state);
    REQUIRE(provider.outputs().members.size() == 2);
    REQUIRE(provider.outputs().members[0].start_force.allFinite());
}

TEST_CASE("a member referencing a missing body or constraint is rejected", "[ENG-030]") {
    MultibodyModel model;
    static_cast<void>(add_lumped_beam(model, beam_spec(BeamEnds::Cantilever)));
    SECTION("body") {
        model.members[0].bodies.push_back(99);
        REQUIRE_THROWS_AS(MultibodyProvider(model), InvalidModelError);
    }
    SECTION("constraint") {
        model.members[0].roller_constraint = 3;
        REQUIRE_THROWS_AS(MultibodyProvider(model), InvalidModelError);
    }
    SECTION("empty") {
        model.members[0].bodies.clear();
        REQUIRE_THROWS_AS(MultibodyProvider(model), InvalidModelError);
    }
}

TEST_CASE("a spring offset sets the node's rest angle and is listed at the next step", "[ENG-031]") {
    MultibodyModel model;
    model.gravity = Eigen::Vector3d::Zero();
    const LumpedBeam beam = add_lumped_beam(model, beam_spec(BeamEnds::Cantilever));
    MultibodyProvider provider(model);
    SemiImplicitEuler integrator(StepConfig{});
    State state = rest_state(provider);
    provider.step(integrator, state);
    const double offset = 0.01;
    provider.set_spring_offset(0, 2, offset);
    provider.set_spring_offset(0, 2, 2.0 * offset);
    DynamicsTerms terms;
    const Eigen::VectorXd q = Eigen::VectorXd::Zero(provider.position_size());
    provider.evaluate(0.0, q, Eigen::VectorXd::Zero(provider.velocity_size()), terms);
    const Eigen::Index dof = provider.velocity_offset(beam.bodies[2]);
    REQUIRE(terms.force[dof] == beam.node_stiffness * 2.0 * offset);
    REQUIRE(terms.force[provider.velocity_offset(beam.bodies[1])] == 0.0);
    provider.step(integrator, state);
    const auto& events = provider.outputs().events;
    REQUIRE(events.size() == 2);
    REQUIRE(events[1].kind == ModelChange::SpringOffset);
    REQUIRE(events[1].target == 0);
    REQUIRE(events[1].index == 2);
    REQUIRE(events[1].value == 2.0 * offset);
    REQUIRE(events[1].time == StepConfig{}.h);
    provider.step(integrator, state);
    REQUIRE(provider.outputs().events.empty());
}

TEST_CASE("a spring offset on a missing member or node or not finite is rejected", "[ENG-031]") {
    MultibodyModel model;
    static_cast<void>(add_lumped_beam(model, beam_spec(BeamEnds::SimplySupported)));
    MultibodyProvider provider(model);
    REQUIRE_THROWS_AS(provider.set_spring_offset(1, 0, 0.1), InvalidModelError);
    REQUIRE_THROWS_AS(provider.set_spring_offset(-1, 0, 0.1), InvalidModelError);
    REQUIRE_THROWS_AS(provider.set_spring_offset(0, 4, 0.1), InvalidModelError);
    REQUIRE_THROWS_AS(provider.set_spring_offset(0, -1, 0.1), InvalidModelError);
    REQUIRE_THROWS_AS(provider.set_spring_offset(0, 0, std::numeric_limits<double>::quiet_NaN()),
                      InvalidModelError);
    REQUIRE_THROWS_AS(provider.set_spring_offset(0, 0, std::numeric_limits<double>::infinity()), InvalidModelError);
}

TEST_CASE("a spring stiffness change writes K and is listed at the next step", "[ENG-032]") {
    MultibodyModel model;
    const LumpedBeam beam = add_lumped_beam(model, beam_spec(BeamEnds::SimplySupported));
    MultibodyProvider provider(model);
    SemiImplicitEuler integrator(StepConfig{});
    State state = rest_state(provider);
    const auto nodes = member_nodes(beam);
    provider.set_spring_stiffness(0, 0, 0.0);
    provider.set_spring_stiffness(0, 3, 0.5 * beam.node_stiffness);
    DynamicsTerms terms;
    provider.evaluate(0.0, state.q, state.v, terms);
    REQUIRE(terms.stiffness(provider.velocity_offset(nodes[0]), provider.velocity_offset(nodes[0])) == 0.0);
    REQUIRE(terms.stiffness(provider.velocity_offset(nodes[3]), provider.velocity_offset(nodes[3])) ==
            0.5 * beam.node_stiffness);
    REQUIRE(terms.stiffness(provider.velocity_offset(nodes[1]), provider.velocity_offset(nodes[1])) ==
            beam.node_stiffness);
    provider.step(integrator, state);
    REQUIRE(provider.outputs().events.size() == 2);
    REQUIRE(provider.outputs().events[0].kind == ModelChange::SpringStiffness);
    REQUIRE(provider.outputs().events[0].time == 0.0);
    REQUIRE(provider.outputs().events[1].value == 0.5 * beam.node_stiffness);
    REQUIRE_THROWS_AS(provider.set_spring_stiffness(0, 0, -1.0), InvalidModelError);
    REQUIRE_THROWS_AS(provider.set_spring_stiffness(0, 0, std::numeric_limits<double>::quiet_NaN()),
                      InvalidModelError);
    REQUIRE_THROWS_AS(provider.set_spring_stiffness(0, 0, std::numeric_limits<double>::infinity()),
                      InvalidModelError);
    REQUIRE_THROWS_AS(provider.set_spring_stiffness(0, 4, 1.0), InvalidModelError);
    REQUIRE_THROWS_AS(provider.set_spring_stiffness(2, 0, 1.0), InvalidModelError);
}

// Held, the load does not move; after the disable its step is free fall, dv = -g h exactly (the only force).
TEST_CASE("a disabled constraint stops acting from the next step", "[ENG-033]") {
    MultibodyProvider provider(held_load());
    SemiImplicitEuler integrator(StepConfig{});
    State state = rest_state(provider);
    const double h = integrator.config().h;
    provider.step(integrator, state);
    REQUIRE(std::abs(state.v[0]) <= 1e-9);
    REQUIRE(std::abs(provider.outputs().constraints[0].force.z() - 2.0 * 9.81) <= 1e-9);
    REQUIRE(provider.constraint_enabled(0));
    provider.disable_constraint(0);
    REQUIRE_FALSE(provider.constraint_enabled(0));
    const double before = state.v[0];
    provider.step(integrator, state);
    REQUIRE(std::abs((state.v[0] - before) / h + 9.81) <= 1e-12);
    REQUIRE(provider.outputs().constraints[0].force.norm() == 0.0);
    REQUIRE(provider.outputs().constraints[0].translational_error == 0.0);
    REQUIRE(provider.outputs().events.size() == 1);
    REQUIRE(provider.outputs().events[0].kind == ModelChange::ConstraintDisabled);
    REQUIRE(provider.outputs().events[0].target == 0);
    for (int n = 0; n < 100; ++n) {
        provider.step(integrator, state);
    }
    REQUIRE(state.q[0] < -0.05);
    REQUIRE_THROWS_AS(provider.disable_constraint(0), InvalidModelError);
    REQUIRE_THROWS_AS(provider.disable_constraint(1), InvalidModelError);
    REQUIRE_THROWS_AS(provider.disable_constraint(-1), InvalidModelError);
    REQUIRE_THROWS_AS(static_cast<void>(provider.constraint_enabled(1)), InvalidModelError);
}

TEST_CASE("a released load falls free and the release is listed", "[ENG-034]") {
    MultibodyProvider provider(held_load());
    SemiImplicitEuler integrator(StepConfig{});
    State state = rest_state(provider);
    const double h = integrator.config().h;
    provider.step(integrator, state);
    provider.release_load(0);
    const double before = state.v[0];
    provider.step(integrator, state);
    REQUIRE(std::abs((state.v[0] - before) / h + 9.81) <= 1e-12);
    REQUIRE(provider.outputs().events.size() == 1);
    REQUIRE(provider.outputs().events[0].kind == ModelChange::LoadReleased);
    REQUIRE(provider.outputs().events[0].time == h);
    REQUIRE_THROWS_AS(provider.release_load(0), InvalidModelError);
    REQUIRE_THROWS_AS(provider.release_load(5), InvalidModelError);
}

TEST_CASE("a disabled hinge publishes zero force on all five rows", "[ENG-033]") {
    MultibodyModel model = held_load();
    model.constraints[0].type = ConstraintType::Hinge;
    model.bodies[1].joint.type = JointType::Prismatic;
    MultibodyProvider provider(model);
    SemiImplicitEuler integrator(StepConfig{});
    State state = rest_state(provider);
    provider.disable_constraint(0);
    provider.step(integrator, state);
    REQUIRE(provider.outputs().constraints[0].force.size() == 5);
    REQUIRE(provider.outputs().constraints[0].force.norm() == 0.0);
    REQUIRE(provider.outputs().constraints[0].rotational_error == 0.0);
}

TEST_CASE("a mass change between steps refreshes the reused mass matrix and the scheme decay's factor",
          "[ENG-035][ENG-051]") {
    // Brief M4-P2b: the provider keeps the kinematics, rows and H of recent states and the LLT that
    // record_scheme_decay builds while H stays bitwise the same. A set_body_mass between steps must reach both: the
    // step after it equals, bit for bit, the step of a fresh provider given the same mass at the same state, and its
    // scheme decay (pi sqrt(K / H) h for a single driven DOF, ruling 44) differs from the unchanged model's.
    MultibodyModel model;
    model.gravity = Eigen::Vector3d(0.0, -9.81, 0.0);
    Body arm;
    arm.parent = -1;
    arm.joint.type = JointType::Revolute;
    arm.joint.axis = Eigen::Vector3d::UnitZ();
    arm.mass = 1.0;
    arm.com = Eigen::Vector3d(0.5, 0.0, 0.0);
    arm.inertia = 0.01 * Eigen::Matrix3d::Identity();
    model.bodies.push_back(arm);
    SemiImplicitEuler integrator(StepConfig{});
    MultibodyProvider changed(model);
    State state{changed.neutral_positions(), Eigen::VectorXd::Zero(1), 0.0};
    for (int n = 0; n < 20; ++n) {
        changed.set_joint_drive(0, 0, 0.3, 50.0, 0.5);
        static_cast<void>(changed.step(integrator, state));
    }
    const State start = state;
    MultibodyProvider unchanged(model);
    MultibodyProvider fresh(model);
    changed.set_body_mass(0, 3.0);
    fresh.set_body_mass(0, 3.0);
    State after_changed = start;
    State after_unchanged = start;
    State after_fresh = start;
    for (MultibodyProvider* provider : {&changed, &unchanged, &fresh}) {
        provider->set_joint_drive(0, 0, 0.3, 50.0, 0.5);
    }
    SemiImplicitEuler second(StepConfig{});
    SemiImplicitEuler third(StepConfig{});
    static_cast<void>(changed.step(integrator, after_changed));
    static_cast<void>(unchanged.step(second, after_unchanged));
    static_cast<void>(fresh.step(third, after_fresh));
    CHECK(after_changed.q[0] == after_fresh.q[0]);
    CHECK(after_changed.v[0] == after_fresh.v[0]);
    CHECK(after_changed.v[0] != after_unchanged.v[0]);
    const double decay_changed = changed.outputs().joints[0].scheme_decay[0];
    const double decay_fresh = fresh.outputs().joints[0].scheme_decay[0];
    const double decay_unchanged = unchanged.outputs().joints[0].scheme_decay[0];
    CHECK(decay_changed == decay_fresh);
    CHECK(decay_changed != decay_unchanged);
    CHECK(decay_changed < decay_unchanged);
}

namespace {

struct ChangeSteps {
    State changed;
    State fresh;
    State unchanged;
};

// held_load stepped five times, then one step after the change from that state by the provider that stepped (its
// kinematics memo holds the rows at the state, brief M4-P2b), by a fresh provider given the same change, and by an
// unchanged provider.
ChangeSteps step_after_change(bool release) {
    MultibodyProvider changed(held_load());
    SemiImplicitEuler integrator(StepConfig{});
    State state = rest_state(changed);
    for (int n = 0; n < 5; ++n) {
        changed.step(integrator, state);
    }
    MultibodyProvider fresh(held_load());
    MultibodyProvider unchanged(held_load());
    if (release) {
        changed.release_load(0);
        fresh.release_load(0);
    } else {
        changed.disable_constraint(0);
        fresh.disable_constraint(0);
    }
    ChangeSteps out{state, state, state};
    SemiImplicitEuler second(StepConfig{});
    SemiImplicitEuler third(StepConfig{});
    changed.step(integrator, out.changed);
    fresh.step(second, out.fresh);
    unchanged.step(third, out.unchanged);
    return out;
}

}  // namespace

TEST_CASE("a constraint disabled between steps refreshes the reused constraint rows", "[ENG-033]") {
    // Brief M4-P2c: disable_constraint clears the memo, so the step after it equals, bit for bit, a fresh provider's
    // with the constraint disabled at the same state; the load then falls (v = -g h) where the held one stays.
    const ChangeSteps steps = step_after_change(false);
    CHECK(steps.changed.q[0] == steps.fresh.q[0]);
    CHECK(steps.changed.v[0] == steps.fresh.v[0]);
    CHECK(steps.changed.v[0] != steps.unchanged.v[0]);
}

TEST_CASE("a load released between steps refreshes the reused constraint rows", "[ENG-034]") {
    // Brief M4-P2c: release_load of a constraint clears the memo as disable_constraint does.
    const ChangeSteps steps = step_after_change(true);
    CHECK(steps.changed.q[0] == steps.fresh.q[0]);
    CHECK(steps.changed.v[0] == steps.fresh.v[0]);
    CHECK(steps.changed.v[0] != steps.unchanged.v[0]);
}

TEST_CASE("a copied provider steps bit for bit like its original and a change to the copy stays in the copy",
          "[ENG-023][ENG-033]") {
    // Brief M4-P2c: a copy takes its own memo entries. Unchanged, the copy's next step equals the original's bit for
    // bit; a disable on the copy reaches the copy's next step (a fresh provider's) and not the original's.
    MultibodyProvider original(held_load());
    SemiImplicitEuler integrator(StepConfig{});
    State state = rest_state(original);
    for (int n = 0; n < 5; ++n) {
        original.step(integrator, state);
    }
    MultibodyProvider twin = original;
    MultibodyProvider copy = original;
    copy.disable_constraint(0);
    MultibodyProvider fresh(held_load());
    fresh.disable_constraint(0);
    State after_original = state;
    State after_twin = state;
    State after_copy = state;
    State after_fresh = state;
    SemiImplicitEuler second(StepConfig{});
    SemiImplicitEuler third(StepConfig{});
    SemiImplicitEuler fourth(StepConfig{});
    original.step(integrator, after_original);
    twin.step(second, after_twin);
    copy.step(third, after_copy);
    fresh.step(fourth, after_fresh);
    CHECK(after_twin.q[0] == after_original.q[0]);
    CHECK(after_twin.v[0] == after_original.v[0]);
    CHECK(after_copy.q[0] == after_fresh.q[0]);
    CHECK(after_copy.v[0] == after_fresh.v[0]);
    CHECK(after_original.v[0] != after_copy.v[0]);
}
