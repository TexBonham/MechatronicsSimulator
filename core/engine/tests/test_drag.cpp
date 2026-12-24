#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstring>
#include <limits>
#include <numbers>
#include <string>
#include <vector>

#include "energy_helpers.hpp"
#include "mechsim/engine/drag.hpp"
#include "mechsim/engine/engine_error.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/multibody_provider.hpp"
#include "mechsim/engine/rope.hpp"
#include "rope_helpers.hpp"

using mechsim::engine::Body;
using mechsim::engine::Drag;
using mechsim::engine::DragShape;
using mechsim::engine::IntegratorScheme;
using mechsim::engine::InvalidConfigError;
using mechsim::engine::InvalidModelError;
using mechsim::engine::JointType;
using mechsim::engine::MultibodyModel;
using mechsim::engine::MultibodyProvider;
using mechsim::engine::Rope;
using mechsim::engine::SemiImplicitEuler;
using mechsim::engine::State;
using mechsim::engine::StepConfig;
using mechsim::engine::drag_shape;
using mechsim::engine::projected_area;
using mechsim::engine::test::add_bob;
using mechsim::engine::test::mechanical_energy;
using mechsim::engine::test::rope_pendulum;

namespace {

constexpr double rho = 1.2;  // kg/m^3

Drag area_drag(double coefficient, double area) {
    Drag drag;
    drag.shape = DragShape::Area;
    drag.coefficient = coefficient;
    drag.area = area;
    return drag;
}

// A point body on a Translation joint at the origin, no gravity, the given drag.
MultibodyModel point_model(double mass, const Drag& drag) {
    MultibodyModel model;
    model.gravity = Eigen::Vector3d::Zero();
    model.air_density = rho;
    const Eigen::Index bob = add_bob(model, Eigen::Vector3d::Zero(), mass);
    model.bodies[static_cast<std::size_t>(bob)].drag = drag;
    return model;
}

void expect_model_error(const MultibodyModel& model, const std::string& text) {
    try {
        const MultibodyProvider provider(model);
        FAIL("no InvalidModelError for " << text);
    } catch (const InvalidModelError& error) {
        CAPTURE(error.cause());
        CHECK(error.cause().find(text) != std::string::npos);
    }
}

bool same_bits(const Eigen::VectorXd& a, const Eigen::VectorXd& b) {
    const std::size_t bytes = sizeof(double) * static_cast<std::size_t>(a.size());
    return a.size() == b.size() && std::memcmp(a.data(), b.data(), bytes) == 0;
}

// Steps each model 1000 steps from its neutral positions at rest (or from `start` when given) and returns the first
// step at which q or v differ in any bit, or -1 when every step agrees.
int first_difference(const MultibodyModel& a, const MultibodyModel& b, const Eigen::VectorXd& start) {
    MultibodyProvider pa(a);
    MultibodyProvider pb(b);
    SemiImplicitEuler integrator(StepConfig{});
    State sa{pa.neutral_positions(), Eigen::VectorXd::Zero(pa.velocity_size()), 0.0};
    if (start.size() > 0) {
        sa.v = start;
    }
    State sb = sa;
    for (int n = 0; n < 1000; ++n) {
        pa.step(integrator, sa);
        pb.step(integrator, sb);
        if (!same_bits(sa.q, sb.q) || !same_bits(sa.v, sb.v)) {
            return n;
        }
    }
    return -1;
}

// A bob hung from the world by a 4-segment rope placed at exactly its rest length, no gravity: every segment at its
// rest length carries no tension, so nothing moves. With `drag` the bob (a box) and the rope carry drag data.
MultibodyModel resting_chain(double air_density, bool drag) {
    MultibodyModel model;
    model.gravity = Eigen::Vector3d::Zero();
    model.air_density = air_density;
    const Eigen::Index bob = add_bob(model, Eigen::Vector3d(0.0, 0.0, -1.0), 1.0);
    Rope rope;
    rope.to_body = bob;
    rope.segments = 4;
    rope.axial_rigidity = 1e6;
    rope.damping = 10.0;
    rope.mass_per_length = 0.05;
    rope.rest_length = 1.0;
    if (drag) {
        rope.drag_coefficient = 1.2;
        rope.diameter = 0.003;
        Body& body = model.bodies[static_cast<std::size_t>(bob)];
        body.drag.shape = DragShape::Box;
        body.drag.coefficient = 1.05;
        body.drag.face_areas = Eigen::Vector3d(0.01, 0.01, 0.01);
    }
    static_cast<void>(add_rope(model, rope, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, -1.0)));
    return model;
}

}  // namespace

TEST_CASE("drag: projected areas of the shape table", "[ENG-053][BLD-042]") {
    // Box: each face pair projects to its area times abs(cos) of its normal with the flow, so a 1 x 2 x 3 box has
    // A_x = 6, A_y = 3, A_z = 2 and along (1, 1, 1) / sqrt(3) A = (6 + 3 + 2) / sqrt(3) = 6.350853...; along an axis
    // it is that face's area. Cylinder (axis z, d, l): along the axis pi d^2 / 4, across it d l, at 60 degrees from
    // the axis d l sin 60 + (pi d^2 / 4) cos 60. Sphere: pi r^2 whatever the direction.
    Drag box;
    box.shape = DragShape::Box;
    box.coefficient = 1.05;
    box.face_areas = Eigen::Vector3d(6.0, 3.0, 2.0);
    const Eigen::Vector3d diagonal = Eigen::Vector3d::Ones() / std::numbers::sqrt3;
    CHECK(std::abs(projected_area(box, diagonal) - (11.0 / std::sqrt(3.0))) <= 1e-12);
    CHECK(std::abs(projected_area(box, diagonal) - 6.350853) <= 1e-6);
    CHECK(projected_area(box, Eigen::Vector3d::UnitX()) == 6.0);
    CHECK(projected_area(box, -Eigen::Vector3d::UnitY()) == 3.0);
    CHECK(projected_area(box, Eigen::Vector3d::UnitZ()) == 2.0);

    Drag cylinder;
    cylinder.shape = DragShape::Cylinder;
    cylinder.coefficient = 1.2;
    cylinder.diameter = 0.2;
    cylinder.length = 0.5;
    const double end = std::numbers::pi * 0.2 * 0.2 / 4.0;
    CHECK(std::abs(projected_area(cylinder, Eigen::Vector3d::UnitZ()) - end) <= 1e-15);
    CHECK(std::abs(projected_area(cylinder, -Eigen::Vector3d::UnitZ()) - end) <= 1e-15);
    CHECK(std::abs(projected_area(cylinder, Eigen::Vector3d::UnitX()) - 0.1) <= 1e-15);
    const double theta = std::numbers::pi / 3.0;
    const Eigen::Vector3d slant(std::sin(theta), 0.0, std::cos(theta));
    CHECK(std::abs(projected_area(cylinder, slant) - ((0.1 * std::sin(theta)) + (end * std::cos(theta)))) <= 1e-15);

    Drag sphere;
    sphere.shape = DragShape::Sphere;
    sphere.coefficient = 0.47;
    sphere.radius = 0.05;
    CHECK(projected_area(sphere, diagonal) == std::numbers::pi * 0.05 * 0.05);
    CHECK(projected_area(area_drag(1.0, 0.3), diagonal) == 0.3);
    CHECK(projected_area(Drag{}, diagonal) == 0.0);
}

TEST_CASE("drag: shape names outside the table are refused", "[ENG-053]") {
    CHECK(drag_shape("area") == DragShape::Area);
    CHECK(drag_shape("sphere") == DragShape::Sphere);
    CHECK(drag_shape("box") == DragShape::Box);
    CHECK(drag_shape("cylinder") == DragShape::Cylinder);
    CHECK_THROWS_AS(drag_shape("capsule"), InvalidModelError);
    CHECK_THROWS_AS(drag_shape(""), InvalidModelError);
}

TEST_CASE("drag: negative, zero or non-finite values are model errors", "[ENG-053]") {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    for (const double value : {-1.2, nan, inf}) {
        MultibodyModel model = point_model(1.0, area_drag(1.0, 0.1));
        model.air_density = value;
        expect_model_error(model, "air density");
    }
    for (const double value : {0.0, -1.0, nan, inf}) {
        expect_model_error(point_model(1.0, area_drag(value, 0.1)), "drag coefficient");
        expect_model_error(point_model(1.0, area_drag(1.0, value)), "reference area");
        Drag sphere;
        sphere.shape = DragShape::Sphere;
        sphere.coefficient = 0.47;
        sphere.radius = value;
        expect_model_error(point_model(1.0, sphere), "sphere radius");
        Drag box;
        box.shape = DragShape::Box;
        box.coefficient = 1.05;
        box.face_areas = Eigen::Vector3d(1.0, value, 1.0);
        expect_model_error(point_model(1.0, box), "box face areas");
        Drag cylinder;
        cylinder.shape = DragShape::Cylinder;
        cylinder.coefficient = 1.2;
        cylinder.diameter = 0.1;
        cylinder.length = value;
        expect_model_error(point_model(1.0, cylinder), "cylinder diameter and length");
    }
    Drag turned = area_drag(1.0, 0.1);
    turned.orientation = Eigen::Quaterniond(2.0, 0.0, 0.0, 0.0);
    expect_model_error(point_model(1.0, turned), "unit quaternion");
    MultibodyModel windy = point_model(1.0, area_drag(1.0, 0.1));
    windy.wind = Eigen::Vector3d(nan, 0.0, 0.0);
    expect_model_error(windy, "wind");
}

TEST_CASE("drag: drag data without an air density is a model error naming its owner", "[ENG-053]") {
    MultibodyModel model = point_model(1.0, area_drag(1.0, 0.1));
    model.air_density = 0.0;
    expect_model_error(model, "body 0: bob has drag data but the model states no air density");

    auto pendulum = rope_pendulum(2, 1.0, 0.05, 0.0, 0.0);
    pendulum.model.ropes[0].drag_coefficient = 1.2;
    pendulum.model.ropes[0].diameter = 0.01;
    expect_model_error(pendulum.model, "rope 0 has drag data but the model states no air density");
}

TEST_CASE("drag: a rope needs both a coefficient and a diameter, neither negative", "[ENG-053]") {
    MultibodyModel model;
    model.air_density = rho;
    const Eigen::Index bob = add_bob(model, Eigen::Vector3d(0.0, 0.0, -1.0), 1.0);
    Rope rope;
    rope.to_body = bob;
    rope.segments = 2;
    rope.axial_rigidity = 1e5;
    rope.mass_per_length = 0.01;
    rope.rest_length = 1.0;
    rope.drag_coefficient = 1.2;
    CHECK_THROWS_AS(add_rope(model, rope, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, -1.0)), InvalidModelError);
    rope.diameter = -0.01;
    CHECK_THROWS_AS(add_rope(model, rope, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, -1.0)), InvalidModelError);
    rope.diameter = std::numeric_limits<double>::quiet_NaN();
    CHECK_THROWS_AS(add_rope(model, rope, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, -1.0)), InvalidModelError);
    rope.diameter = 0.01;
    rope.drag_coefficient = 0.0;
    CHECK_THROWS_AS(add_rope(model, rope, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, -1.0)), InvalidModelError);
    rope.drag_coefficient = 1.2;
    CHECK_NOTHROW(add_rope(model, rope, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, -1.0)));
}

TEST_CASE("drag: a body at rest in a wind feels c abs(w) w, one moving with it feels none", "[ENG-053]") {
    // Still body, wind w: u_s = -w, k = c abs(w), the end force -k (v_1 - w) gives m v_1 = h k (w - v_1), so
    // v_1 = h k w / (m + h k) along w (exactly the frozen-magnitude form; the force at the start is c abs(w) w). The
    // joint is free along all three axes, so its reaction is m v_1 / h less that end force, as recorded (M9-E2).
    // A body moving at w has u_s = 0: no drag, and with no other force it keeps w bit for bit.
    const double mass = 2.0;
    const double coefficient = 0.8;
    const double area = 0.05;
    const double c = 0.5 * rho * coefficient * area;
    const Eigen::Vector3d wind(3.0, -4.0, 1.0);
    MultibodyModel model = point_model(mass, area_drag(coefficient, area));
    model.wind = wind;
    MultibodyProvider provider(model);
    SemiImplicitEuler integrator(StepConfig{});
    const double h = integrator.config().h;
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(3), 0.0};
    provider.step(integrator, state);
    const double k = c * wind.norm();
    const Eigen::Vector3d expected = h * k * wind / (mass + (h * k));
    CHECK((state.v - expected).norm() <= 1e-15 * expected.norm());
    const Eigen::Vector3d end_force = k * (wind - expected);
    const Eigen::Vector3d reaction = provider.outputs().joints[0].reaction_wrench.tail<3>();
    CAPTURE(reaction.transpose(), end_force.transpose());
    CHECK((reaction + end_force - mass * (state.v / h)).norm() <= 1e-12 * end_force.norm());
    CHECK(reaction.norm() <= 1e-12 * end_force.norm());

    State moving{provider.neutral_positions(), wind, 0.0};
    for (int n = 0; n < 100; ++n) {
        provider.step(integrator, moving);
    }
    CHECK(moving.v == Eigen::VectorXd(wind));
}

TEST_CASE("drag: a spinning, translating free body's drag follows the world velocity of its com", "[ENG-053][ENG-011]") {
    // Free root, com off the body origin, spinning about a tilted axis with no gravity, a sphere's drag (A the same
    // in every direction). Drag acts at the com on its world velocity J v and exerts no torque about the com, so the
    // com's world velocity keeps its direction and its speed follows the drag-alone recursion
    //   v_k = v_0 / (1 + k c v_0 h / m)
    // exactly (drag.hpp (2); the Free update carries the world com velocity unchanged, step order 3), while its
    // body-frame components turn with the spin. Round-off: about 1e-16 relative per step over 500 steps.
    MultibodyModel model;
    model.gravity = Eigen::Vector3d::Zero();
    model.air_density = rho;
    Body body;
    body.name = "spinner";
    body.joint.type = JointType::Free;
    body.mass = 3.0;
    body.com = Eigen::Vector3d(0.1, -0.05, 0.2);
    body.inertia = Eigen::Vector3d(0.02, 0.03, 0.04).asDiagonal();
    body.drag.shape = DragShape::Sphere;
    body.drag.coefficient = 0.47;
    body.drag.radius = 0.1;
    model.bodies.push_back(body);
    MultibodyProvider provider(model);
    SemiImplicitEuler integrator(StepConfig{});
    const double h = integrator.config().h;
    const double c = 0.5 * rho * 0.47 * std::numbers::pi * 0.01;
    const Eigen::Vector3d omega(0.0, 0.0, 20.0);
    const Eigen::Vector3d com_velocity(4.0, 1.0, -2.0);
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(6), 0.0};
    state.v.head<3>() = omega;
    state.v.tail<3>() = com_velocity - omega.cross(body.com);
    const double v0 = com_velocity.norm();
    const Eigen::Vector3d direction = com_velocity / v0;
    double largest = 0.0;
    for (int k = 1; k <= 500; ++k) {
        provider.step(integrator, state);
        const auto bodies = provider.body_states(state.q, state.v);
        const Eigen::Vector3d world = mechsim::engine::test::point_velocity(bodies[0], provider.model().bodies[0].com);
        const double expected = v0 / (1.0 + (k * c * v0 * h / body.mass));
        largest = std::max(largest, (world - (expected * direction)).norm() / expected);
    }
    CAPTURE(largest);
    CHECK(largest <= 1e-12);
    const Eigen::Vector3d body_linear = state.v.tail<3>();
    CHECK((body_linear - (com_velocity - omega.cross(body.com))).norm() > 0.1);
}

TEST_CASE("drag: a rope moving along its own axis feels no drag", "[ENG-053]") {
    // Two bobs joined by a one-segment rope along x, both moving at u along x, no gravity: the segment's relative
    // velocity has no component normal to the segment (n = x exactly, so P u = 0 exactly), so the rope's drag adds
    // nothing and the run is bit-identical to the same rope without drag data (the rope's own round-off tension acts
    // in both). Moved across its axis instead, the rope with drag loses speed against the one without.
    const auto run = [](double coefficient, const Eigen::VectorXd& start, int steps) {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d::Zero();
        model.air_density = rho;
        const Eigen::Index a = add_bob(model, Eigen::Vector3d::Zero(), 1.0);
        const Eigen::Index b = add_bob(model, Eigen::Vector3d(1.0, 0.0, 0.0), 1.0);
        Rope rope;
        rope.from_body = a;
        rope.to_body = b;
        rope.segments = 1;
        rope.axial_rigidity = 1e5;
        rope.mass_per_length = 0.01;
        rope.rest_length = 1.0;
        if (coefficient > 0.0) {
            rope.drag_coefficient = coefficient;
            rope.diameter = 0.01;
        }
        static_cast<void>(add_rope(model, rope, Eigen::Vector3d::Zero(), Eigen::Vector3d(1.0, 0.0, 0.0)));
        MultibodyProvider provider(model);
        SemiImplicitEuler integrator(StepConfig{});
        State state{provider.neutral_positions(), start, 0.0};
        for (int n = 0; n < steps; ++n) {
            provider.step(integrator, state);
        }
        return state;
    };
    Eigen::VectorXd along = Eigen::VectorXd::Zero(6);
    along[0] = 5.0;
    along[3] = 5.0;
    const State dragged = run(1.2, along, 100);
    const State bare = run(0.0, along, 100);
    CHECK(dragged.q == bare.q);
    CHECK(dragged.v == bare.v);
    CHECK(std::abs(dragged.v[0] - 5.0) <= 1e-9);

    Eigen::VectorXd across = Eigen::VectorXd::Zero(6);
    across[1] = 5.0;
    across[4] = 5.0;
    const State crossing = run(1.2, across, 1);
    CHECK(crossing.v[1] < 5.0);
    CHECK(crossing.v[4] < 5.0);
    CHECK(run(0.0, across, 1).v[1] == 5.0);
}

TEST_CASE("drag: with no drag data the step is bit-identical, air density or not", "[ENG-053][INV-006]") {
    // Invariant 6, compared side by side (nothing recorded, so it holds on every compiler of CI's matrix): the rope
    // pendulum of rope_helpers (4 segments, 1 kg bob, rope 5 % of it, released at 0.3 rad, attachment damping) with no
    // drag data steps bit for bit the same over 1000 steps whether the model states an air density or not
    // (add_drag_terms returns before touching the terms when nothing carries drag data).
    auto still = rope_pendulum(4, 1.0, 0.05, 0.3, 0.01);
    auto dense = still;
    dense.model.air_density = rho;
    CHECK(first_difference(still.model, dense.model, Eigen::VectorXd()) == -1);
}

TEST_CASE("drag: drag data at zero relative velocity steps as the model without it", "[ENG-053][INV-006]") {
    // A rope and a box bob with drag data, air density stated, still air, at rest throughout: u_s = 0 gives k = 0, so
    // the drag adds nothing; over 1000 steps the state equals, bit for bit, the same chain without drag data and
    // without an air density (the legal "no drag" form: drag data needs an air density).
    const MultibodyModel plain = resting_chain(0.0, false);
    const MultibodyModel dragged = resting_chain(rho, true);
    CHECK(first_difference(plain, dragged, Eigen::VectorXd()) == -1);
    MultibodyProvider provider(dragged);
    SemiImplicitEuler integrator(StepConfig{});
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
    for (int n = 0; n < 1000; ++n) {
        provider.step(integrator, state);
    }
    CHECK(state.v.cwiseAbs().maxCoeff() == 0.0);
}

TEST_CASE("drag: a spinning free box's drag uses the projected area of its body-frame direction",
          "[ENG-053][BLD-042]") {
    // A sphere cannot see the body-to-world mapping of the projected area; a box can. A Free body turned by R (90 deg
    // about x, then 90 deg about z), com off its origin, spinning about a tilted axis, no gravity, box face areas
    // (0.06, 0.03, 0.02) in an identity drag frame. Its com velocity in the body frame is u_b, so the area is
    // A = sum abs(u_b,i / abs(u_b)) A_i and, drag acting at the com with no torque, one step gives the drag-alone
    // recursion abs(v_1) = abs(v_0) / (1 + c abs(v_0) h / m), c = (1/2) rho C_d A, along the same world direction
    // (drag.hpp (2)). Asserted 1e-14 relative (a few eps of round-off in one step); the face area the world
    // direction alone would give (0.02 for the world x component dominating here) differs by more than 10 percent.
    const double mass = 3.0;
    const Eigen::Vector3d areas(0.06, 0.03, 0.02);
    const Eigen::Vector3d com(0.1, -0.05, 0.2);
    MultibodyModel model;
    model.gravity = Eigen::Vector3d::Zero();
    model.air_density = rho;
    Body body;
    body.name = "box";
    body.joint.type = JointType::Free;
    body.mass = mass;
    body.com = com;
    body.inertia = Eigen::Vector3d(0.02, 0.03, 0.04).asDiagonal();
    body.drag.shape = DragShape::Box;
    body.drag.coefficient = 1.05;
    body.drag.face_areas = areas;
    model.bodies.push_back(body);
    MultibodyProvider provider(model);
    SemiImplicitEuler integrator(StepConfig{});
    const double h = integrator.config().h;
    const Eigen::Quaterniond turn =
        Eigen::Quaterniond(Eigen::AngleAxisd(std::numbers::pi / 2.0, Eigen::Vector3d::UnitZ())) *
        Eigen::Quaterniond(Eigen::AngleAxisd(std::numbers::pi / 2.0, Eigen::Vector3d::UnitX()));
    State state{provider.neutral_positions(), Eigen::VectorXd::Zero(6), 0.0};
    state.q[3] = turn.w();
    state.q[4] = turn.x();
    state.q[5] = turn.y();
    state.q[6] = turn.z();
    const Eigen::Vector3d omega(3.0, -2.0, 20.0);
    const Eigen::Vector3d com_body(4.0, 1.0, -2.0);
    state.v.head<3>() = omega;
    state.v.tail<3>() = com_body - omega.cross(com);
    const Eigen::Vector3d direction = com_body.normalized();
    const double area = direction.cwiseAbs().dot(areas);
    const double c = 0.5 * rho * 1.05 * area;
    const Eigen::Vector3d w0 = mechsim::engine::test::point_velocity(provider.body_states(state.q, state.v)[0], com);
    provider.step(integrator, state);
    const Eigen::Vector3d w1 = mechsim::engine::test::point_velocity(provider.body_states(state.q, state.v)[0], com);
    const double expected = w0.norm() / (1.0 + (c * w0.norm() * h / mass));
    CAPTURE(w0.transpose(), w1.transpose(), expected, area);
    CHECK(std::abs(w1.norm() - expected) <= 1e-14 * expected);
    CHECK(w1.cross(w0).norm() <= 1e-14 * w0.norm() * w1.norm());
    const Eigen::Vector3d world_direction = w0.normalized();
    const double world_area = world_direction.cwiseAbs().dot(areas);
    CHECK(std::abs(world_area - area) > 0.1 * area);
}

TEST_CASE("drag: a still-air static start with drag data solves bit-identically to one without", "[ENG-053][ENG-054]") {
    // At v = 0 in still air the drag is zero, so a static start (which reads forces through evaluate at v = 0) sees
    // the same residual and tangent with or without drag data: a 0.1 kg bob on a 2-segment rope (bob and rope with
    // drag data, air density stated) lands on the same q, bit for bit, as the model without drag data or air density.
    // (In a wind the static start refuses a side-loaded rope, ENG-054's limit; the adapter refuses it by name.)
    const auto solve = [](bool drag) {
        const double bob_mass = 0.1;
        const double mu = 0.01;
        const double axial = 1e6;
        MultibodyModel model;
        model.gravity = Eigen::Vector3d(0.0, 0.0, -9.81);
        const double hung = 1.0 + (9.81 * (bob_mass + (0.5 * mu)) / axial);
        const Eigen::Index bob = add_bob(model, Eigen::Vector3d(0.0, 0.0, -hung), bob_mass);
        Rope rope;
        rope.to_body = bob;
        rope.segments = 2;
        rope.axial_rigidity = axial;
        rope.damping = 10.0;
        rope.mass_per_length = mu;
        rope.rest_length = 1.0;
        if (drag) {
            model.air_density = rho;
            rope.drag_coefficient = 1.2;
            rope.diameter = 0.01;
            model.bodies[static_cast<std::size_t>(bob)].drag = area_drag(1.05, 0.01);
        }
        static_cast<void>(add_rope(model, rope, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, -hung)));
        MultibodyProvider provider(model);
        State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
        static_cast<void>(provider.static_start(state));
        return state.q;
    };
    const Eigen::VectorXd plain = solve(false);
    const Eigen::VectorXd dragged = solve(true);
    CAPTURE(plain.transpose(), dragged.transpose());
    CHECK(same_bits(plain, dragged));
}

TEST_CASE("drag: the static start holds a body against a steady wind", "[ENG-053][ENG-054]") {
    // A point body on a prismatic joint along x with a spring k, a wind w along x, no gravity: at rest the drag is
    // c abs(w) w (u = -w), independent of the pose, so the static start (which reads the forces through evaluate at
    // v = 0) finds k x = c w^2 exactly up to its tolerance, 1e-9 of the force scale: x within 1e-9 c w^2 / k (asserted
    // 1e-8 relative). In still air there is no drag at rest: x = 0.
    const double k = 50.0;
    const double c = 0.5 * rho * 1.0 * 0.1;
    const double w = 8.0;
    const auto solve = [&](double wind) {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d::Zero();
        model.air_density = rho;
        model.wind = Eigen::Vector3d(wind, 0.0, 0.0);
        Body body;
        body.name = "sail";
        body.joint.type = JointType::Prismatic;
        body.joint.axis = Eigen::Vector3d::UnitX();
        body.joint.stiffness = Eigen::VectorXd::Constant(1, k);
        body.mass = 0.5;
        body.drag = area_drag(1.0, 0.1);
        model.bodies.push_back(body);
        MultibodyProvider provider(model);
        State state{Eigen::VectorXd::Zero(1), Eigen::VectorXd::Zero(1), 0.0};
        static_cast<void>(provider.static_start(state));
        return state.q[0];
    };
    const double expected = c * w * w / k;
    CHECK(std::abs(solve(w) - expected) <= 1e-8 * expected);
    CHECK(solve(0.0) == 0.0);
}

TEST_CASE("drag: the second-order tier carries a body's drag (brief M4-E12b2)", "[ENG-053][ENG-055]") {
    // The refusal of brief M4-E12a is lifted for bodies; the tier's drag oracles are in
    // test_generalized_alpha_elements.cpp.
    const MultibodyProvider provider(point_model(1.0, area_drag(1.0, 0.1)));
    StepConfig config;
    config.scheme = IntegratorScheme::GeneralizedAlpha;
    config.rho_inf = 0.5;
    CHECK(provider.unilateral_elements().empty());
    CHECK_NOTHROW(mechsim::engine::make_integrator(config, provider));
}

TEST_CASE("energy: with drag and no drive or input the energy never rises", "[ENG-053]") {
    // Ruling 66's oracle (test_energy.cpp) with drag: the frozen-magnitude drag is a damper k J^T J (k >= 0) acting on
    // the end-of-step velocity in still air (drag.hpp (1)), so the backward Euler balance
    //   E' - E = -(dv^T M dv + dq^T K dq) / 2 - h v'^T D v' <= 0
    // keeps holding. Models: a falling body (gravity explicit: semi-implicit Euler changes E by -(1/2) m g^2 h^2
    // per step without drag), a torsion pendulum (a revolute joint spring, gravity off, the com off the axis so its
    // drag turns with it) and a rope-hung load (rope and bob drag; the swing goes through K, ruling 21). A gravity
    // pendulum on a revolute joint is not among them: its gravity is explicit, a symplectic Euler step whose energy
    // oscillates by O(h) without any drag, so it is no oracle for the drag. Round-off as in test_energy.cpp: 1e-12 J.
    constexpr double round_off = 1e-12;
    SemiImplicitEuler integrator(StepConfig{});
    const auto worst_rise = [&integrator](MultibodyProvider& provider, State state, int steps) {
        double worst = -std::numeric_limits<double>::infinity();
        double energy = mechanical_energy(provider, state);
        for (int n = 0; n < steps; ++n) {
            provider.step(integrator, state);
            const double next = mechanical_energy(provider, state);
            worst = std::max(worst, next - energy);
            energy = next;
        }
        return worst;
    };
    {
        MultibodyModel model = point_model(1.0, area_drag(1.0, 0.1));
        model.gravity = Eigen::Vector3d(0.0, 0.0, -9.81);
        MultibodyProvider provider(model);
        const State state{provider.neutral_positions(), Eigen::VectorXd::Zero(3), 0.0};
        CHECK(worst_rise(provider, state, 5000) <= round_off);
    }
    {
        MultibodyModel model;
        model.gravity = Eigen::Vector3d::Zero();
        model.air_density = rho;
        Body body;
        body.name = "torsion";
        body.joint.type = JointType::Revolute;
        body.joint.axis = Eigen::Vector3d::UnitZ();
        body.joint.stiffness = Eigen::VectorXd::Constant(1, 2.0);
        body.mass = 0.2;
        body.com = Eigen::Vector3d(0.5, 0.0, 0.0);
        body.inertia = 1e-4 * Eigen::Matrix3d::Identity();
        body.drag = area_drag(1.0, 0.05);
        model.bodies.push_back(body);
        MultibodyProvider provider(model);
        const State state{Eigen::VectorXd::Constant(1, 1.0), Eigen::VectorXd::Zero(1), 0.0};
        CHECK(worst_rise(provider, state, 5000) <= round_off);
    }
    {
        auto pendulum = rope_pendulum(4, 1.0, 0.05, 0.3, 0.0);
        pendulum.model.air_density = rho;
        pendulum.model.ropes[0].drag_coefficient = 1.2;
        pendulum.model.ropes[0].diameter = 0.01;
        pendulum.model.bodies[static_cast<std::size_t>(pendulum.bob)].drag = area_drag(1.05, 0.01);
        MultibodyProvider provider(pendulum.model);
        const State state{provider.neutral_positions(), Eigen::VectorXd::Zero(provider.velocity_size()), 0.0};
        CHECK(worst_rise(provider, state, 3000) <= round_off);
    }
}
