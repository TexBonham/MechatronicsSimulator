#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "contact_helpers.hpp"
#include "energy_helpers.hpp"
#include "spec_tolerances.hpp"
#include "mechsim/engine/collision.hpp"
#include "mechsim/engine/contact.hpp"
#include "mechsim/engine/engine_error.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/multibody_provider.hpp"
#include "mechsim/engine/rope.hpp"
#include "mechsim/engine/state.hpp"

using namespace mechsim::engine;
using namespace mechsim::engine::test;

// Face-contact manifold for boxes and hulls (brief M4-E14; ENG-016, ENG-019, ENG-020). Derivations of the rule in
// collision.hpp (Face manifold) and contact.hpp (Stability); each case states its closed form.

namespace {

constexpr double exact = spec_tolerance::eng_019_closed_form;  // ENG-019 manifold geometry (spec row)
constexpr double stiffness = 1e5;
constexpr double damping = 1e3;
constexpr double gravity = 9.81;

ContactParameters parameters(double friction) {
    ContactParameters p;
    p.stiffness = stiffness;
    p.damping = damping;
    p.friction = friction;
    return p;
}

const ContactPoint* find_point(const std::vector<ContactPoint>& points, const Eigen::Vector3d& x) {
    for (const ContactPoint& p : points) {
        if ((p.point - x).norm() <= exact) {
            return &p;
        }
    }
    return nullptr;
}

double weight_sum(const std::vector<ContactPoint>& points) {
    double sum = 0.0;
    for (const ContactPoint& p : points) {
        sum += p.weight;
    }
    return sum;
}

struct Resultant {
    Eigen::Vector3d force = Eigen::Vector3d::Zero();   // on b, N
    Eigen::Vector3d moment = Eigen::Vector3d::Zero();  // on b about `about`, N m
};

Resultant resultant(const std::vector<ContactPoint>& points, const Eigen::Vector3d& about) {
    Resultant r;
    for (const ContactPoint& p : points) {
        const ContactForce f = contact_force(parameters(0.5), ContactModel::default_slip_velocity, p,
                                             Eigen::Vector3d::Zero());
        r.force += f.force_on_b;
        r.moment += (p.point - about).cross(f.force_on_b);
    }
    return r;
}

ContactModel contact_with(std::vector<Geometry> geometries, double friction) {
    ContactModel m;
    m.geometries = std::move(geometries);
    m.default_parameters = parameters(friction);
    return m;
}

Geometry box_geometry(Eigen::Index body, const Eigen::Vector3d& half, const Eigen::Vector3d& position = {0, 0, 0},
                      const Eigen::Matrix3d& rotation = Eigen::Matrix3d::Identity()) {
    Geometry g = geometry("box", body);
    g.size = 2.0 * half;
    g.position = position;
    g.orientation = Eigen::Quaterniond(rotation);
    return g;
}

void set_free_pose(State& state, const Eigen::Vector3d& position, const Eigen::Matrix3d& rotation) {
    state.q.head<3>() = position;
    const Eigen::Quaterniond r(rotation);
    state.q.segment<4>(3) << r.w(), r.x(), r.y(), r.z();
}

}  // namespace

// ===== Oracle 1: manifold geometry =======================================

TEST_CASE("the face manifold matches the closed-form polygons", "[ENG-016][ENG-019]") {
    const Eigen::Vector3d slab(0.1, 0.1, 0.05);
    const Eigen::Vector3d cube = Eigen::Vector3d::Constant(0.05);
    const double d = 0.002;
    SECTION("offset rectangle: four corners of the overlap, equal depths, a quarter each") {
        // a: x, y in [-0.1, 0.1], top z = 0.05. b: cube at (0.08, -0.07), bottom at 0.05 - d: x in [0.03, 0.13],
        // y in [-0.12, -0.02]. Overlap x in [0.03, 0.1], y in [-0.1, -0.02]; a rectangle, so the fan from its center
        // gives each corner A / 4. Points at the witnesses' midpoint z = 0.05 - d / 2, normal +z.
        const Pose pb = pose_at({0.08, -0.07, 0.05 + 0.05 - d});
        const std::vector<ContactPoint> c = collide(box_shape(slab), pose_at({0, 0, 0}), box_shape(cube), pb);
        REQUIRE(c.size() == 4);
        for (const double x : {0.03, 0.1}) {
            for (const double y : {-0.1, -0.02}) {
                const ContactPoint* p = find_point(c, {x, y, 0.05 - 0.5 * d});
                REQUIRE(p != nullptr);
                CHECK(std::abs(p->depth - d) <= exact);
                CHECK(std::abs(p->weight - 0.25) <= exact);
                CHECK((p->normal - Eigen::Vector3d::UnitZ()).norm() <= exact);
            }
        }
    }
    SECTION("equal squares, one turned 45 degrees about the normal: the regular octagon, an eighth each") {
        // Both faces have inradius a = 0.05 about the same center; their intersection is the regular octagon with
        // apothem a, vertices at radius a / cos(22.5 deg), angles 22.5 + 45 k degrees. Regular: each fan triangle
        // is A / 8, so w = 1/8.
        const double a = 0.05;
        const std::vector<ContactPoint> c =
            collide(box_shape(cube), pose_at({0, 0, 0}), box_shape(cube),
                    pose_at({0, 0, 0.1 - d}, rotation_about(Eigen::Vector3d::UnitZ(), std::numbers::pi / 4.0)));
        REQUIRE(c.size() == 8);
        const double radius = a / std::cos(std::numbers::pi / 8.0);
        for (int k = 0; k < 8; ++k) {
            const double angle = (std::numbers::pi / 8.0) + (k * std::numbers::pi / 4.0);
            const ContactPoint* p =
                find_point(c, {radius * std::cos(angle), radius * std::sin(angle), 0.05 - 0.5 * d});
            REQUIRE(p != nullptr);
            CHECK(std::abs(p->depth - d) <= exact);
            CHECK(std::abs(p->weight - 0.125) <= exact);
        }
    }
    SECTION("a generic overlap: the weights sum to 1 and their mean point is the area centroid") {
        // b turned 30 degrees and offset: the clipped polygon is irregular. Shoelace centroid of the points, computed
        // here independently of the fan: sum w_i p_i must equal it (collision.hpp, Weights).
        const std::vector<ContactPoint> c =
            collide(box_shape(slab), pose_at({0, 0, 0}), box_shape(cube),
                    pose_at({0.085, 0.06, 0.1 - d}, rotation_about(Eigen::Vector3d::UnitZ(), std::numbers::pi / 6.0)));
        REQUIRE(c.size() >= 4);
        CHECK(std::abs(weight_sum(c) - 1.0) <= exact);
        double area = 0.0;
        Eigen::Vector2d moment = Eigen::Vector2d::Zero();
        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        for (std::size_t i = 0; i < c.size(); ++i) {
            const Eigen::Vector3d& p = c[i].point;
            const Eigen::Vector3d& q = c[(i + 1) % c.size()].point;
            const double cross = (p.x() * q.y()) - (q.x() * p.y());
            area += 0.5 * cross;
            moment += cross * Eigen::Vector2d(p.x() + q.x(), p.y() + q.y()) / 6.0;
            mean += c[i].weight * c[i].point;
        }
        const Eigen::Vector2d centroid = moment / area;
        CHECK(std::abs(mean.x() - centroid.x()) <= exact);
        CHECK(std::abs(mean.y() - centroid.y()) <= exact);
    }
    SECTION("a small tilt: depths d_0 + r sin(theta), the vertices above the plane at depth 0") {
        // b's bottom face center at (0, 0, 0.05 - d0), b turned theta about y. Its bottom corners are at
        // R(+-a, +-a, 0): x = +-a cos(theta), z = 0.05 - d0 -+ a sin(theta). Depths d0 + a sin(theta) at x > 0 and
        // d0 - a sin(theta) < 0 (so 0) at x < 0 with d0 = 2e-5, a sin(theta) = 5e-5. In the reference plane's
        // coordinates rho = a cos(theta), so d = d0 + rho tan(theta) exactly; along the face d0 + r theta - r
        // theta^3 / 6: the second-order term is zero and the third is at most a theta^3 / 6 = 8.3e-12 m. The
        // projected polygon is a rectangle: a quarter each, the two lifted corners keep theirs.
        const double a = 0.05;
        const double theta = 1e-3;
        const double d0 = 2e-5;
        const Eigen::Matrix3d r = rotation_about(Eigen::Vector3d::UnitY(), theta);
        const Eigen::Vector3d bottom(0.0, 0.0, 0.05 - d0);
        const std::vector<ContactPoint> c =
            collide(box_shape(slab), pose_at({0, 0, 0}), box_shape(cube), pose_at(bottom + r * Eigen::Vector3d(0, 0, a), r));
        REQUIRE(c.size() == 4);
        int lifted = 0;
        for (const double sx : {-1.0, 1.0}) {
            for (const double sy : {-1.0, 1.0}) {
                const Eigen::Vector3d corner = bottom + r * Eigen::Vector3d(sx * a, sy * a, 0.0);
                const double depth = std::max(0.0, d0 + sx * a * std::sin(theta));
                const ContactPoint* p = find_point(c, corner + Eigen::Vector3d(0, 0, 0.5 * depth));
                REQUIRE(p != nullptr);
                CHECK(std::abs(p->depth - depth) <= exact);
                CHECK(std::abs(p->weight - 0.25) <= exact);
                if (sx > 0.0) {
                    CHECK(std::abs(p->depth - (d0 + a * theta)) <= (a * theta * theta * theta / 6.0) + exact);
                } else {
                    CHECK(p->depth == 0.0);
                    CHECK(!contact_force(parameters(0.5), ContactModel::default_slip_velocity, *p,
                                         Eigen::Vector3d(0.0, 0.0, -1.0))
                                .active);
                    ++lifted;
                }
            }
        }
        CHECK(lifted == 2);
    }
    SECTION("a box face on a hull face: the triangular prism's top triangle, a third each") {
        // Prism: triangle (0,0), (0.1,0), (0,0.1) at z = 0 and 0.1 (five faces). A box (half 0.1) above with its
        // bottom at 0.1 - d covers the triangle, so the clipped polygon is the triangle; the centroid fan gives
        // three triangles of A / 3, so w = (A/3 + A/3) / (2 A) = 1/3.
        const Shape prism = hull_shape({{0, 0, 0}, {0.1, 0, 0}, {0, 0.1, 0}, {0, 0, 0.1}, {0.1, 0, 0.1}, {0, 0.1, 0.1}});
        CHECK(polytope_faces(prism).size() == 5);
        const std::vector<ContactPoint> c = collide(prism, pose_at({0, 0, 0}), box_shape(Eigen::Vector3d::Constant(0.1)),
                                                    pose_at({0.03, 0.03, 0.2 - d}));
        REQUIRE(c.size() == 3);
        for (const Eigen::Vector3d& x : {Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(0.1, 0, 0), Eigen::Vector3d(0, 0.1, 0)}) {
            const ContactPoint* p = find_point(c, x + Eigen::Vector3d(0, 0, 0.1 - 0.5 * d));
            REQUIRE(p != nullptr);
            CHECK(std::abs(p->depth - d) <= exact);
            CHECK(std::abs(p->weight - (1.0 / 3.0)) <= exact);
        }
    }
    SECTION("edge on edge and a corner or an edge into a face at 30 degrees keep EPA's one point") {
        // Edge on edge (the ENG-019 reference case): a's nearest face is 45 degrees from n, beyond 22.5.
        std::vector<ContactPoint> c =
            collide(box_shape(Eigen::Vector3d::Constant(0.5)),
                    pose_at({0, 0, 0}, rotation_about(Eigen::Vector3d::UnitY(), std::numbers::pi / 4.0)),
                    box_shape(Eigen::Vector3d::Constant(0.5)),
                    pose_at({0, 0, std::numbers::sqrt2 - 0.05}, rotation_about(Eigen::Vector3d::UnitX(), std::numbers::pi / 4.0)));
        REQUIRE(c.size() == 1);
        CHECK(c[0].weight == 1.0);
        CHECK(std::abs(c[0].depth - 0.05) <= 1e-9);
        // Corner: b turned 30 degrees about x, then 30 about y. Row 3 of R_y R_x is (-sin 30, cos 30 sin 30,
        // cos 30 cos 30) = (-0.5, 0.433, 0.75): the lowest corner is (a, -a, -a) at z_c - 1.683 a, unique; its
        // nearest face normal is 41.4 degrees from -n, beyond 22.5. One point at depth d, weight 1, normal +z.
        const double a = 0.05;
        const Eigen::Matrix3d corner_turn = rotation_about(Eigen::Vector3d::UnitY(), std::numbers::pi / 6.0) *
                                            rotation_about(Eigen::Vector3d::UnitX(), std::numbers::pi / 6.0);
        const Eigen::Vector3d lowest = corner_turn * Eigen::Vector3d(a, -a, -a);
        c = collide(box_shape(slab), pose_at({0, 0, 0}), box_shape(cube),
                    pose_at(Eigen::Vector3d(0.0, 0.0, 0.05 - d) - lowest, corner_turn));
        REQUIRE(c.size() == 1);
        CHECK(c[0].weight == 1.0);
        CHECK(std::abs(c[0].depth - d) <= 1e-9);
        CHECK(angle_between(c[0].normal, Eigen::Vector3d::UnitZ()) <= 1e-6);
        // Edge into a face: b turned 30 degrees about x; its lowest edge runs along x at z_c - a (cos 30 + sin 30),
        // the nearest face 30 degrees from -n. One point, weight 1.
        const Eigen::Matrix3d edge_turn = rotation_about(Eigen::Vector3d::UnitX(), std::numbers::pi / 6.0);
        const double drop = a * (std::cos(std::numbers::pi / 6.0) + std::sin(std::numbers::pi / 6.0));
        c = collide(box_shape(slab), pose_at({0, 0, 0}), box_shape(cube), pose_at({0.0, 0.0, 0.05 - d + drop}, edge_turn));
        REQUIRE(c.size() == 1);
        CHECK(c[0].weight == 1.0);
        CHECK(std::abs(c[0].depth - d) <= 1e-9);
    }
    SECTION("swapping the pair gives the same set of points, depths and weights and the opposite normal") {
        // The set, not the order (collision.hpp, Order): coordinate ties move the cycle's start between the two
        // clippings. Each point of a-b matched to the point of b-a nearest it.
        struct Case {
            Shape a;
            Pose pa;
            Shape b;
            Pose pb;
        };
        const Eigen::Matrix3d tilt = rotation_about(Eigen::Vector3d::UnitY(), 1e-3);
        std::vector<Case> cases{
            {box_shape(slab), pose_at({0, 0, 0}), box_shape(cube), pose_at({0.08, -0.07, 0.1 - d})},
            {box_shape(slab), pose_at({0, 0, 0}), box_shape(cube),
             pose_at({0.085, 0.06, 0.1 - d}, rotation_about(Eigen::Vector3d::UnitZ(), std::numbers::pi / 6.0))},
            {box_shape(slab), pose_at({0, 0, 0}), box_shape(cube),
             pose_at(Eigen::Vector3d(0, 0, 0.05 - 2e-5) + tilt * Eigen::Vector3d(0, 0, 0.05), tilt)},
            {hull_shape({{0, 0, 0}, {0.1, 0, 0}, {0, 0.1, 0}, {0, 0, 0.1}, {0.1, 0, 0.1}, {0, 0.1, 0.1}}), pose_at({0, 0, 0}),
             box_shape(Eigen::Vector3d::Constant(0.1)), pose_at({0.03, 0.03, 0.2 - d})},
        };
        // The review's tie class: axis-aligned boxes of assorted sizes at assorted offsets on the slab (a fixed grid).
        for (int k = 0; k < 24; ++k) {
            const Eigen::Vector3d half(0.03 + (0.011 * (k % 7)), 0.05 + (0.013 * (k % 5)), 0.04 + (0.007 * (k % 3)));
            const Eigen::Vector3d at(-0.12 + (0.0107 * k), 0.1 - (0.0093 * k), 0.05 + half.z() - 1e-3);
            cases.push_back({box_shape(slab), pose_at({0, 0, 0}), box_shape(half), pose_at(at)});
        }
        for (const Case& k : cases) {
            const std::vector<ContactPoint> ab = collide(k.a, k.pa, k.b, k.pb);
            const std::vector<ContactPoint> ba = collide(k.b, k.pb, k.a, k.pa);
            REQUIRE(ab.size() >= 3);
            REQUIRE(ab.size() == ba.size());
            for (const ContactPoint& p : ab) {
                const ContactPoint* q = find_point(ba, p.point);
                REQUIRE(q != nullptr);
                CHECK((p.normal + q->normal).norm() <= exact);
                CHECK(std::abs(p.depth - q->depth) <= exact);
                CHECK(std::abs(p.weight - q->weight) <= exact);
            }
            for (const ContactPoint& q : ba) {
                CHECK(find_point(ab, q.point) != nullptr);
            }
        }
    }
}

// ===== Oracle 2: force equivalence =======================================

TEST_CASE("a flat face contact carries K_n d in total and no moment about the overlap's centroid", "[ENG-020]") {
    // Uniform depth d: F = sum w_i K_n d = K_n d (sum w_i = 1), the one-point form's force; moment about the area
    // centroid c: sum w_i (p_i - c) x F n = 0 since sum w_i p_i = c. Relative 1e-12 (spec row).
    const double d = 0.002;
    const Eigen::Vector3d cube = Eigen::Vector3d::Constant(0.05);
    const std::vector<ContactPoint> rectangle =
        collide(box_shape(Eigen::Vector3d(0.1, 0.1, 0.05)), pose_at({0, 0, 0}), box_shape(cube), pose_at({0.08, -0.07, 0.1 - d}));
    const Resultant r = resultant(rectangle, {0.065, -0.06, 0.05 - 0.5 * d});
    CHECK(std::abs(r.force.z() - (stiffness * d)) <= exact * stiffness * d);
    CHECK(r.force.head<2>().norm() <= exact * stiffness * d);
    CHECK(r.moment.norm() <= exact * stiffness * d * 0.1);
    const std::vector<ContactPoint> octagon =
        collide(box_shape(cube), pose_at({0, 0, 0}), box_shape(cube),
                pose_at({0, 0, 0.1 - d}, rotation_about(Eigen::Vector3d::UnitZ(), std::numbers::pi / 4.0)));
    const Resultant o = resultant(octagon, {0, 0, 0.05 - 0.5 * d});
    CHECK(std::abs(o.force.z() - (stiffness * d)) <= exact * stiffness * d);
    CHECK(o.moment.norm() <= exact * stiffness * d * 0.1);

    // Through the provider: a free cube resting on a fixed slab at uniform depth d publishes the four points, whose
    // forces on the slab (body a, the world) sum to -K_n d along z.
    MultibodyModel model;
    model.bodies.push_back(free_body("cube", 1.0, solid_box_inertia(1.0, cube)));
    MultibodyProvider provider(model);
    provider.set_contact_model(
        contact_with({box_geometry(-1, Eigen::Vector3d(0.1, 0.1, 0.05)), box_geometry(0, cube)}, 0.5));
    State state;
    state.q = provider.neutral_positions();
    set_free_pose(state, {0.08, -0.07, 0.1 - d}, Eigen::Matrix3d::Identity());
    const std::vector<ContactOutput> found = provider.contacts(state.q, Eigen::VectorXd::Zero(6));
    REQUIRE(found.size() == 4);
    Eigen::Vector3d total = Eigen::Vector3d::Zero();
    for (const ContactOutput& c : found) {
        total += c.force;
    }
    CHECK(std::abs(total.z() + (stiffness * d)) <= exact * stiffness * d);
}

// ===== Oracle 3: restoring moment ========================================

namespace {

const Eigen::Vector3d slab_half(0.2, 0.2, 0.05);
const Eigen::Vector3d cube_half = Eigen::Vector3d::Constant(0.05);

// Tilt of the body's z axis from the world z axis, signed by its x component (rotation about y), rad.
double pitch(const BodyOutput& body) {
    const Eigen::Vector3d z = body.orientation * Eigen::Vector3d::UnitZ();
    return std::atan2(z.x(), z.z());
}

double contact_elastic_energy(const MultibodyProvider& provider, const State& state,
                              const std::vector<Geometry>& geometries) {
    const BodyOutput body = provider.body_states(state.q, state.v)[0];
    const Pose cube_pose = pose_at(body.position, body.orientation.toRotationMatrix());
    double energy = 0.0;
    for (const ContactPoint& p : collide(to_shape(geometries[0], 0), pose_at(geometries[0].position),
                                         to_shape(geometries[1], 1), cube_pose)) {
        energy += 0.5 * p.weight * stiffness * p.depth * p.depth;
    }
    return energy;
}

}  // namespace

TEST_CASE("a tilted face contact restores with K_n theta sum w r^2 and settles without gaining energy", "[ENG-020]") {
    // Cube (a = 0.05) on a slab, bottom face center at depth d0 = 1e-4, turned theta = 1e-3 about y: corners at
    // x = +-a cos(theta) with depths d0 +- a sin(theta) (both > 0), a quarter of K_n each. Moment about y through
    // the centroid: -sum x_i F_i = -K_n a^2 sin(theta) cos(theta) (exact form, 1e-9 relative, spec row). The
    // first-order law K_n theta sum w_i r_i^2 = K_n theta a^2 differs from it by theta^2 (2/3) relative (sin cos =
    // theta - 2 theta^3 / 3), 6.7e-7 here; asserted at that bound.
    const double a = 0.05;
    const double theta = 1e-3;
    const double d0 = 1e-4;
    const Eigen::Matrix3d r = rotation_about(Eigen::Vector3d::UnitY(), theta);
    const Eigen::Vector3d bottom(0.0, 0.0, 0.05 - d0);
    const Pose pose = pose_at(bottom + r * Eigen::Vector3d(0, 0, a), r);
    const std::vector<ContactPoint> c = collide(box_shape(slab_half), pose_at({0, 0, 0}), box_shape(cube_half), pose);
    REQUIRE(c.size() == 4);
    const Resultant m = resultant(c, bottom);
    const double exact_moment = -stiffness * a * a * std::sin(theta) * std::cos(theta);
    const double first_order = -stiffness * theta * a * a;
    std::printf("restoring moment: exact %.12e, first order %.12e, measured %.12e N m\n", exact_moment, first_order,
                m.moment.y());
    CHECK(std::abs(m.moment.y() - exact_moment) <= 1e-9 * std::abs(exact_moment));
    CHECK(std::abs(m.moment.y() - first_order) <= ((2.0 / 3.0) * theta * theta + 1e-9) * std::abs(first_order));
    // Control (seam CollisionLimits::face_manifold = false): EPA's one point, weight 1, at the deepest feature (the
    // edge x = a cos(theta), depth d0 + a sin(theta)), carrying the whole K_n there: its moment about the centroid is
    // -K_n (d0 + a sin(theta)) x, set by where the witness lands (x = a) and not by theta: three times the restoring
    // moment here (d0 = 2 a sin(theta)), and nonzero at theta = 0.
    CollisionLimits old_form;
    old_form.face_manifold = false;
    const std::vector<ContactPoint> one = collide(box_shape(slab_half), pose_at({0, 0, 0}), box_shape(cube_half), pose, old_form);
    REQUIRE(one.size() == 1);
    const double one_depth = d0 + (a * std::sin(theta));
    const double one_moment = resultant(one, bottom).moment.y();
    std::printf("one-point control: point (%.6f, %.6f), depth %.6e m, moment %.6e N m\n", one[0].point.x(),
                one[0].point.y(), one[0].depth, one_moment);
    CHECK(one[0].weight == 1.0);
    CHECK(std::abs(one[0].depth - one_depth) <= 1e-9 * one_depth);
    CHECK(std::abs(one[0].point.x() - (a * std::cos(theta))) <= 1e-6);
    CHECK(std::abs(one_moment + (stiffness * one_depth * one[0].point.x())) <= 1e-9 * std::abs(one_moment));
    CHECK(std::abs(one_moment) >= 2.0 * std::abs(exact_moment));

    // Released under gravity (1 kg, mu 0.5) at the static depth m g / K_n with the same tilt: the pitch mode is
    // K_r = K_n a^2 = 250 N m/rad, C_r = C_n a^2 = 2.5 N m s/rad about the face (the friction pins the face, I about
    // the face center = I_c + m a^2 = 4.17e-3 kg m^2): zeta = C_r / (2 sqrt(K_r I)) = 1.22, overdamped, so the
    // tilt decays without changing sign. Backward Euler on a linear passive set never raises
    // kinetic + gravity + contact elastic energy (ruling 66's oracle); asserted to 1e-9 of E_0, the start's excess
    // over the flat rest state E_0 = K_r theta^2 / 2.
    MultibodyModel model;
    model.bodies.push_back(free_body("cube", 1.0, solid_box_inertia(1.0, cube_half)));
    MultibodyProvider provider(model);
    const std::vector<Geometry> geometries{box_geometry(-1, slab_half), box_geometry(0, cube_half)};
    provider.set_contact_model(contact_with(geometries, 0.5));
    const double rest_depth = gravity / stiffness;
    State state;
    state.q = provider.neutral_positions();
    state.v = Eigen::VectorXd::Zero(6);
    const Eigen::Vector3d rest_bottom(0.0, 0.0, 0.05 - rest_depth);
    set_free_pose(state, rest_bottom + r * Eigen::Vector3d(0, 0, a), r);
    const double e_excess = 0.5 * stiffness * a * a * theta * theta;
    SemiImplicitEuler integrator{StepConfig{}};
    double energy = mechanical_energy(provider, state) + contact_elastic_energy(provider, state, geometries);
    double tilt = pitch(provider.body_states(state.q, state.v)[0]);
    double largest_rise = 0.0;
    bool monotone = true;
    for (int i = 0; i < 1000; ++i) {
        static_cast<void>(provider.step(integrator, state));
        const double next = mechanical_energy(provider, state) + contact_elastic_energy(provider, state, geometries);
        largest_rise = std::max(largest_rise, next - energy);
        energy = next;
        const double t = pitch(provider.body_states(state.q, state.v)[0]);
        if (std::abs(t) > std::abs(tilt) || t * theta < 0.0) {
            monotone = false;
        }
        tilt = t;
    }
    std::printf("settling: final tilt %.3e rad, largest energy rise %.3e J (E_0 %.3e J)\n", tilt, largest_rise, e_excess);
    CHECK(monotone);
    CHECK(std::abs(tilt) <= 1e-9);
    CHECK(largest_rise <= 1e-9 * e_excess);
}

// ===== Oracle 4: continuity ==============================================

TEST_CASE("force and moment stay continuous as a corner crosses an edge and as a face slides off", "[ENG-020]") {
    // Moment of the uniform-depth manifold about a fixed point O: M = K_n d n x (c - O), c the area centroid, so
    // |dM/ds| <= K_n d |dc/ds|. For the overlap of a fixed convex face P and a face Q(s) sliding along unit u:
    // d(A c)/ds = integral over Q's front inside P of x (u . nu) dl and dA/ds = integral of (u . nu) dl, so
    // |dc/ds| <= 2 R L / A with R the largest distance of the overlap from c (<= P's diameter), L the front's length
    // (<= Q's perimeter) and A the overlap area. Per slide step: |dM| <= K_n d (2 R L / A_min) ds. The force is
    // K_n d sum w_i, constant to 1e-12 relative.
    const double d = 0.002;
    const double step = 1e-4;
    const Eigen::Vector3d cube = Eigen::Vector3d::Constant(0.05);
    const Eigen::Vector3d origin(0.0, 0.0, 0.0);
    SECTION("a corner of a diamond crosses the square's edge") {
        // Q: the cube turned 45 degrees (corner at s + 0.0707 along x) slides over P (the same cube, x in +-0.05)
        // from s = -0.03 to -0.01; the corner crosses x = 0.05 at s = -0.0207. Both faces contain their inscribed
        // disk (radius 0.05) so the overlap contains a disk of radius 0.05 - |s| / 2 >= 0.035: A_min = pi 0.035^2.
        // R <= 0.1 sqrt 2, L <= 0.4.
        const double bound = stiffness * d * (2.0 * 0.1 * std::numbers::sqrt2 * 0.4 / (std::numbers::pi * 0.035 * 0.035)) * step;
        std::vector<double> moments;
        std::vector<std::size_t> counts;
        for (int k = 0; k <= 200; ++k) {
            const double s = -0.03 + (k * step);
            const std::vector<ContactPoint> c =
                collide(box_shape(cube), pose_at({0, 0, 0}), box_shape(cube),
                        pose_at({s, 0.0, 0.1 - d}, rotation_about(Eigen::Vector3d::UnitZ(), std::numbers::pi / 4.0)));
            const Resultant r = resultant(c, origin);
            CHECK(std::abs(r.force.z() - (stiffness * d)) <= exact * stiffness * d);
            moments.push_back(r.moment.norm());
            counts.push_back(c.size());
        }
        CHECK(counts.front() != counts.back());
        double largest = 0.0;
        for (std::size_t k = 1; k < moments.size(); ++k) {
            largest = std::max(largest, std::abs(moments[k] - moments[k - 1]));
            if (counts[k] != counts[k - 1]) {
                std::printf("vertex count %zu -> %zu at step %zu: |dM| %.3e, neighbours %.3e, %.3e N m\n", counts[k - 1],
                            counts[k], k, std::abs(moments[k] - moments[k - 1]),
                            std::abs(moments[k - 1] - moments[k - 2]), std::abs(moments[k + 1] - moments[k]));
            }
        }
        std::printf("corner crossing: largest |dM| per step %.3e N m, bound %.3e N m\n", largest, bound);
        CHECK(largest <= bound);
    }
    SECTION("a face slides off the edge down to a strip as wide as the depth") {
        // Equal cubes, Q offset by s along x: overlap x in [s - 0.05, 0.05], c_x = s / 2, so |dM| = K_n d ds / 2
        // per step about O (on the axis), exactly; asserted with 1e-9 relative slack for round-off. The strip ends at
        // width 0.0021 > d, before EPA's minimum translation turns to x (width < d).
        const double per_step = stiffness * d * 0.5 * step;
        double previous = 0.0;
        double largest = 0.0;
        for (int k = 0; k <= 479; ++k) {
            const double s = 0.05 + (k * step);
            const std::vector<ContactPoint> c =
                collide(box_shape(cube), pose_at({0, 0, 0}), box_shape(cube), pose_at({s, 0.0, 0.1 - d}));
            REQUIRE(c.size() == 4);
            const Resultant r = resultant(c, origin);
            CHECK(std::abs(r.force.z() - (stiffness * d)) <= exact * stiffness * d);
            if (k > 0) {
                largest = std::max(largest, std::abs(r.moment.y() - previous));
            }
            previous = r.moment.y();
        }
        std::printf("slide off: largest |dM| per step %.6e N m, closed form %.6e N m\n", largest, per_step);
        CHECK(largest <= per_step * (1.0 + 1e-9));
    }
}

// ===== Oracle 5: the diagnosis fixture ===================================

namespace {

struct FixtureResult {
    bool finished = false;
    double largest_force = 0.0;      // total normal contact force, N
    double largest_rate = 0.0;       // box angular rate, rad/s
    int two_step_cycles = 0;         // rope taut-slack-taut or slack-taut-slack in consecutive steps
    int set_changes = 0;             // steps after the first 50 ms whose set of loaded contact points differs
    double tail_rate = 0.0;          // largest box angular rate over the last 0.2 s, rad/s
    std::string error;               // the engine error's text, empty when the run finished
    double force_bound = 0.0;
    double rate_bound = 0.0;
    std::vector<double> final_q;
    std::vector<double> final_v;
    std::vector<double> forces;      // per step total normal force
};

// Wall: a fixed box, x in [-0.05, 0.05], face y = 0. Box: a cube of side 0.1, x in [0, 0.1] (half its face against
// the wall), hung from its top center. Rope (EA 107.26 kN, 0.02 m, one segment) from a world point above the start,
// or a prismatic guide along y (a carrier of the box's mass) with a spherical joint at the box's top center. The
// carrier's push F0 = K_n delta (delta = 0.15 mm) acts along -y at the overlap's centroid (x = 0.025 from the box
// center, on the face), so the static overlap is delta with no couple. Start: at the static overlap, the box
// moving at v_a = 0.01 m/s into the wall (the carrier has just stopped). K_n 1e5, C_n 1e3, mu 0.5, v_s 1e-4, h 1 ms, 2 s.
// FixtureStart: the approach speed, and the review's flush start (brief M4-E14b: at rest with the faces touching, d0 =
// 0, so the push drives the box in from zero overlap).
struct FixtureStart {
    double approach = 0.01;  // m/s
    bool flush = false;
};

FixtureResult diagnosis_fixture(double mass, bool rope, bool manifold, FixtureStart start = {}) {
    const double a = 0.05;
    const double delta = 1.5e-4;
    double approach = start.approach;
    double start_overlap = delta;
    if (start.flush) {
        approach = 0.0;
        start_overlap = 0.0;
    }
    const double push = stiffness * delta;
    const Eigen::Vector3d half = Eigen::Vector3d::Constant(a);
    const Eigen::Vector3d start_center(a, a - start_overlap, 0.0);
    MultibodyModel model;
    Eigen::Index box = 0;
    Eigen::Vector3d geometry_offset = Eigen::Vector3d::Zero();
    if (rope) {
        model.bodies.push_back(free_body("box", mass, solid_box_inertia(mass, half)));
        Rope r;
        r.to_body = 0;
        r.to_point = Eigen::Vector3d(0, 0, a);
        r.segments = 1;
        r.axial_rigidity = 107260.0;
        r.mass_per_length = 0.05;
        r.rest_length = 0.02;
        r.damping = 0.0;
        const double stretch = 0.02 * (mass + (0.5 * 0.05 * 0.02)) * gravity / 107260.0;
        r.from_point = start_center + Eigen::Vector3d(0, 0, a + 0.02 + stretch);
        static_cast<void>(add_rope(model, r, r.from_point, start_center + Eigen::Vector3d(0, 0, a)));
    } else {
        Body carrier;
        carrier.name = "carrier";
        carrier.parent = -1;
        carrier.joint.type = JointType::Prismatic;
        carrier.joint.axis = Eigen::Vector3d::UnitY();
        carrier.mass = mass;
        carrier.inertia = solid_box_inertia(mass, half);
        model.bodies.push_back(carrier);
        Body hung;
        hung.name = "box";
        hung.parent = 0;
        hung.joint.type = JointType::Spherical;
        hung.joint.position = start_center + Eigen::Vector3d(0, 0, a);
        hung.mass = mass;
        hung.com = Eigen::Vector3d(0, 0, -a);
        hung.inertia = solid_box_inertia(mass, half);
        model.bodies.push_back(hung);
        box = 1;
        geometry_offset = Eigen::Vector3d(0, 0, -a);
    }
    MultibodyProvider provider(model);
    ContactModel contacts = contact_with({box_geometry(-1, Eigen::Vector3d(0.05, 0.05, 0.3), {0, -0.05, 0}),
                                          box_geometry(box, half, geometry_offset)},
                                         0.5);
    contacts.face_manifold = manifold;
    provider.set_contact_model(contacts);
    State state;
    state.q = provider.neutral_positions();
    state.v = Eigen::VectorXd::Zero(provider.velocity_size());
    if (rope) {
        set_free_pose(state, start_center, Eigen::Matrix3d::Identity());
        state.v[4] = -approach;
    } else {
        state.v[0] = -approach;
    }
    // Energy bound (contact.hpp, Stability): E = T + V non-increasing (passive elements, backward Euler, the
    // frozen-rate friction dissipative), V = V_rope + V_g + V_c - F0 y_p (y_p the push point's travel into the wall;
    // a constant force at a body point is conservative) with V_rope + V_g least at the start (the rope hanging
    // straight) and V_c - F0 d+ >= -K_n delta^2 / 2, its value at the static overlap. So T <= E_a = m v_a^2 / 2 +
    // K_n (d0 - delta)^2 / 2 (d0 the start overlap: delta, or 0 for the flush start; the carrier's mass only adds to
    // T): v <= sqrt(2 E_a / m), omega <= sqrt(2 E_a / I) (I = m (2a)^2 / 6, the cube's every axis); and with V_c >=
    // K_n d+^2 / 2 (Jensen over the weights), K_n (d+ - delta)^2 / 2 <= E_a gives d+ <= delta + sqrt(2 E_a / K_n).
    // The normal force sum w_i (K_n d_i - C_n d_i') <= K_n d+ + C_n (v + omega sqrt(3) a).
    // The flush start has one step with no contact force: the push moves the box freely, v1 = F0 h / m, omega1 =
    // tau h / I (tau = F0 a / 2, the push's lever about the com), and leaves its deepest face point at d1 <= h (v1 +
    // omega1 sqrt(2) a) with no work done against the spring that now holds it: E(h) <= T1 + K_n d1^2 / 2, so E_a
    // = T1 + K_n d1^2 / 2 + K_n delta^2 / 2 from then on (a point entering later, within a loaded face, enters at the
    // depth one step leaves it; the measured set holds after 50 ms).
    const double inertia = mass * (2.0 * a) * (2.0 * a) / 6.0;
    const double h = 1e-3;
    double available =
        (0.5 * mass * approach * approach) + (0.5 * stiffness * (start_overlap - delta) * (start_overlap - delta));
    if (start.flush) {
        const double v1 = push * h / mass;
        const double omega1 = 0.5 * push * a * h / inertia;
        const double d1 = h * (v1 + (omega1 * std::numbers::sqrt2 * a));
        available = (0.5 * mass * v1 * v1) + (0.5 * inertia * omega1 * omega1) + (0.5 * stiffness * d1 * d1) +
                    (0.5 * stiffness * delta * delta);
    }
    const double reach = delta + std::sqrt(2.0 * available / stiffness);
    FixtureResult out;
    out.rate_bound = std::sqrt(2.0 * available / inertia);
    out.force_bound =
        (stiffness * reach) + (damping * (std::sqrt(2.0 * available / mass) + (out.rate_bound * std::numbers::sqrt3 * a)));
    SemiImplicitEuler integrator{StepConfig{}};
    std::vector<bool> taut;
    std::vector<bool> previous_set;
    try {
        for (int i = 0; i < 2000; ++i) {
            const BodyOutput body = provider.body_states(state.q, state.v)[static_cast<std::size_t>(box)];
            const Eigen::Matrix3d rotation = body.orientation.toRotationMatrix();
            const Eigen::Vector3d com = body.position + (rotation * model.bodies[static_cast<std::size_t>(box)].com);
            const Eigen::Vector3d point = body.position + (rotation * (geometry_offset + Eigen::Vector3d(-0.5 * a, -a, 0.0)));
            const Eigen::Vector3d force(0.0, -push, 0.0);
            provider.apply_body_wrench(box, (point - com).cross(force), force);
            static_cast<void>(provider.step(integrator, state));
            if (!state.q.allFinite() || !state.v.allFinite()) {
                return out;
            }
            double normal = 0.0;
            for (const ContactOutput& c : provider.outputs().contacts) {
                normal -= c.force.dot(c.normal);
            }
            out.forces.push_back(normal);
            out.largest_force = std::max(out.largest_force, normal);
            std::vector<bool> loaded;
            for (const ContactOutput& c : provider.outputs().contacts) {
                loaded.push_back(c.force.dot(c.normal) < 0.0);
            }
            if (i >= 50 && loaded != previous_set) {
                ++out.set_changes;
            }
            previous_set = loaded;
            const BodyOutput after = provider.body_states(state.q, state.v)[static_cast<std::size_t>(box)];
            const double rate = after.spatial_velocity.head<3>().norm();
            out.largest_rate = std::max(out.largest_rate, rate);
            if (i >= 1800) {
                out.tail_rate = std::max(out.tail_rate, rate);
            }
            if (rope) {
                taut.push_back(provider.outputs().ropes[0].load_end_tension > 0.0);
            }
        }
    } catch (const EngineError& e) {
        out.error = e.what();
        std::printf("  fixture m %.3f rope %d manifold %d: %s\n", mass, static_cast<int>(rope),
                    static_cast<int>(manifold), e.what());
        return out;
    }
    for (std::size_t i = 2; i < taut.size(); ++i) {
        if (taut[i] != taut[i - 1] && taut[i - 1] != taut[i - 2]) {
            ++out.two_step_cycles;
        }
    }
    out.finished = true;
    out.final_q.assign(state.q.data(), state.q.data() + state.q.size());
    out.final_v.assign(state.v.data(), state.v.data() + state.v.size());
    return out;
}

}  // namespace

TEST_CASE("the light box held against a wall stays bounded with the manifold", "[ENG-020]") {
    // Brief M4-E14b oracle 2: the committed fixture at 0.01 m/s and at the approach raised tenfold, 0.1 m/s.
    for (const double approach : {0.01, 0.1}) {
        for (const bool rope : {true, false}) {
            for (const double mass : {4.536, 1.0, 0.5, 0.05, 0.005}) {
                FixtureStart start;
                start.approach = approach;
                const FixtureResult r = diagnosis_fixture(mass, rope, true, start);
                std::printf("fixture v_a %.2f rope %d m %.3f kg: force %.4e N (bound %.4e, static %.1f), rate %.4e "
                            "rad/s (bound %.4e), two-step rope cycles %d\n",
                            approach, static_cast<int>(rope), mass, r.largest_force, r.force_bound, stiffness * 1.5e-4,
                            r.largest_rate, r.rate_bound, r.two_step_cycles);
                REQUIRE(r.finished);
                CHECK(r.largest_force <= r.force_bound);
                CHECK(r.largest_rate <= r.rate_bound);
                CHECK(r.two_step_cycles == 0);
            }
        }
    }
}

TEST_CASE("the box pushed in from a flush start settles at every mass", "[ENG-020]") {
    // Brief M4-E14b oracle 1, the review's should-fail case (scratch drv.cpp): the rope fixture starting at rest with
    // the faces touching, pushed in by F0 = K_n delta. On 2a97d34 (Coulomb branch explicit above v_s) it ran to an
    // error at 80 ms after 42 active-set changes at 0.05 kg, to a non-finite state at 17 ms at 0.005 kg, and left
    // tails of 0.03 to 0.14 rad/s at 4.536 to 0.5 kg (manifold) and 0.18 rad/s at 4.536 kg (one point).
    // Bounds: the force and rate within the energy bounds of diagnosis_fixture (E_a = K_n delta^2 / 2 here). The tail
    // (last 0.2 s): the rest state is a stable equilibrium of a passive, dissipative set whose slowest mode is the
    // rope pendulum about its top, damped by the viscous friction below v_s at the wall: the box's rate there is
    // below v_s / a = 2e-3 rad/s once the slip is below v_s, and the rocking modes are overdamped (zeta >= 1.22 at 1
    // kg, rising as 1 / sqrt(m)); asserted at the brief's 1e-5 rad/s (the reviewer's planar recurrence: at most
    // 4e-6). Active-set changes after 50 ms: the four manifold points (one with the seam) each leave and re-enter at
    // most once in an overdamped decay, so at most 8 (2 with the seam). The seam at 4.536 kg (brief: should pass)
    // finishes within the bounds but keeps a rocking cycle (its one point alternating between the two edges; set
    // unchanged, the count is one): asserted as the control, tail above 1e-5 rad/s.
    for (const bool manifold : {true, false}) {
        for (const double mass : {4.536, 1.0, 0.5, 0.05, 0.005}) {
            if (!manifold && mass != 4.536) {
                continue;
            }
            FixtureStart start;
            start.flush = true;
            const FixtureResult r = diagnosis_fixture(mass, true, manifold, start);
            std::printf("flush start manifold %d m %.3f kg: force %.4e N (bound %.4e), rate %.4e rad/s (bound %.4e), "
                        "tail %.3e rad/s, set changes after 50 ms %d, rope cycles %d\n",
                        static_cast<int>(manifold), mass, r.largest_force, r.force_bound, r.largest_rate, r.rate_bound,
                        r.tail_rate, r.set_changes, r.two_step_cycles);
            REQUIRE(r.finished);
            CHECK(r.largest_force <= r.force_bound);
            CHECK(r.largest_rate <= r.rate_bound);
            if (manifold) {
                CHECK(r.tail_rate <= 1e-5);
            } else {
                CHECK(r.tail_rate > 1e-5);
            }
            int allowed = 2;
            if (manifold) {
                allowed = 8;
            }
            CHECK(r.set_changes <= allowed);
            CHECK(r.two_step_cycles == 0);
        }
    }
}

TEST_CASE("the one-point control on the diagnosis fixture breaks the bounds at 1 kg and below", "[ENG-020]") {
    // Seam ContactModel::face_manifold = false: ruling 23's one point. contact.hpp (Stability) predicts the two-step
    // flip for light bodies; asserted as the control (the run ends in an engine error or leaves the energy bounds),
    // and the force's growth per step printed for the report (the geometric mean over the first three steps above
    // four times the static force).
    for (const double mass : {4.536, 1.0, 0.5, 0.05, 0.005}) {
        const FixtureResult r = diagnosis_fixture(mass, true, false);
        double growth = 0.0;
        for (std::size_t i = 0; i + 3 < r.forces.size(); ++i) {
            if (r.forces[i] > 4.0 * stiffness * 1.5e-4 && r.forces[i + 3] > 0.0) {
                growth = std::cbrt(r.forces[i + 3] / r.forces[i]);
                break;
            }
        }
        std::printf("one point m %.3f kg: finished %d, force %.4e N (bound %.4e), rate %.4e rad/s (bound %.4e), "
                    "growth %.2f per step\n",
                    mass, static_cast<int>(r.finished), r.largest_force, r.force_bound, r.largest_rate, r.rate_bound,
                    growth);
        if (mass <= 1.0) {
            CHECK((!r.finished || r.largest_force > r.force_bound || r.largest_rate > r.rate_bound));
        }
    }
}

// ===== Oracle 6: friction on the manifold ================================

namespace {

struct SlopeRun {
    double speed_1 = 0.0;
    double speed_2 = 0.0;
    double largest_yaw = 0.0;   // angular rate about the slope normal, rad/s
    double final_rate = 0.0;    // angular rate at the end, rad/s
};

// Cube (1 kg) on a fixed slab turned `slope` about y, resting at the static depth; downslope speed at t1, t2.
SlopeRun cube_on_slope(double slope, double friction, double t1, double t2) {
    const Eigen::Matrix3d tilt = rotation_about(Eigen::Vector3d::UnitY(), slope);
    const Eigen::Vector3d normal = tilt.col(2);
    const Eigen::Vector3d downslope = tilt * Eigen::Vector3d(1, 0, 0);
    MultibodyModel model;
    model.bodies.push_back(free_body("cube", 1.0, solid_box_inertia(1.0, cube_half)));
    MultibodyProvider provider(model);
    provider.set_contact_model(contact_with({box_geometry(-1, Eigen::Vector3d(2.0, 0.4, 0.05), {0, 0, 0}, tilt),
                                             box_geometry(0, cube_half)},
                                            friction));
    State state;
    state.q = provider.neutral_positions();
    state.v = Eigen::VectorXd::Zero(6);
    const double depth = gravity * std::cos(slope) / stiffness;
    set_free_pose(state, (0.1 - depth) * normal, tilt);
    SemiImplicitEuler integrator{StepConfig{}};
    SlopeRun out;
    const int n1 = static_cast<int>(std::lround(t1 / 1e-3));
    const int n2 = static_cast<int>(std::lround(t2 / 1e-3));
    for (int i = 1; i <= n2; ++i) {
        static_cast<void>(provider.step(integrator, state));
        const BodyOutput body = provider.body_states(state.q, state.v)[0];
        const Eigen::Vector3d omega = body.spatial_velocity.head<3>();
        out.largest_yaw = std::max(out.largest_yaw, std::abs(omega.dot(normal)));
        if (i == n1) {
            out.speed_1 = downslope.dot(body.origin_velocity);
        }
        if (i == n2) {
            out.speed_2 = downslope.dot(body.origin_velocity);
            out.final_rate = omega.norm();
        }
    }
    return out;
}

}  // namespace

TEST_CASE("per-point friction holds below atan(mu), slides above it and adds no torque", "[ENG-020]") {
    // Hold (20 degrees, mu 0.5, tan 20 = 0.364): every point has the same tangential velocity (rigid translation),
    // so the viscous law gives a total mu N u / v_s and the cube creeps at v_s tan(a) / mu = 7.28e-5 m/s at most.
    // Slide (35 degrees, mu 0.5): every point slips, friction mu N along -t, a = g (sin a - mu cos a), 1 % (ENG-021's
    // incline row). Rotation: the per-point friction forces are equal (w_i = 1/4, same slip direction), so their
    // moment about the slope normal through the centroid is sum w_i rho_i x F = 0: yaw rate below 1e-9 rad/s.
    // The friction at the face pitches the cube onto its downslope edge by mu N h_c / (K_n a^2) (a static tilt,
    // overdamped pitch mode, zeta 1.22); held, its rate is below 1e-9 rad/s by the end (slow root 127 1/s).
    const double v_s = ContactModel::default_slip_velocity;
    const double hold = 20.0 * std::numbers::pi / 180.0;
    const SlopeRun held = cube_on_slope(hold, 0.5, 0.5, 1.0);
    const double creep = v_s * std::tan(hold) / 0.5;
    std::printf("slope hold: creep bound %.4e, speed %.4e m/s, yaw %.3e, final rate %.3e rad/s\n", creep, held.speed_2,
                held.largest_yaw, held.final_rate);
    CHECK(std::abs(held.speed_2) <= 1.01 * creep);
    CHECK(held.largest_yaw <= 1e-9);
    CHECK(held.final_rate <= 1e-9);
    const double slide = 35.0 * std::numbers::pi / 180.0;
    // Over [0.5, 1.0] s: the frozen rate's acceleration defect k / u (oracle 8's slide) is below 0.5 % there.
    const SlopeRun slid = cube_on_slope(slide, 0.5, 0.5, 1.0);
    const double expected = gravity * (std::sin(slide) - 0.5 * std::cos(slide));
    const double measured = (slid.speed_2 - slid.speed_1) / 0.5;
    std::printf("slope slide: target %.6f, measured %.6f m/s^2, yaw %.3e, final rate %.3e rad/s\n", expected, measured,
                slid.largest_yaw, slid.final_rate);
    CHECK(std::abs(measured - expected) <= spec_tolerance::eng_021_slide_acceleration * expected);
    CHECK(slid.largest_yaw <= 1e-9);
    // The frozen rate's friction is mu N u / (u + k) (k = mu g cos(a) h), not constant while u grows: the static
    // pitch mu N a / (K_n a^2) follows it, at a rate (mu N a / (K_n a^2)) k a_0 / (u + k)^2, below its value with
    // u = speed at t2 (the overdamped pitch mode lags, which only lowers the rate).
    const double k = 0.5 * gravity * std::cos(slide) * 1e-3;
    const double pitch_rate = (0.5 * gravity * std::cos(slide) * 0.05 / (stiffness * 0.05 * 0.05)) * k * expected /
                              (slid.speed_2 * slid.speed_2);
    std::printf("slope slide: pitch rate bound %.3e rad/s\n", pitch_rate);
    CHECK(slid.final_rate <= pitch_rate);
}

TEST_CASE("a cube spun on a face stops by the lumped points' torsional friction", "[ENG-020]") {
    // Cube (m 1, a 0.05) resting on a slab, spun at 10 rad/s about z, mu 0.1. Its face stays inside the slab's, so
    // the manifold is its four corners at r = a sqrt 2, a quarter of N each, every corner slipping (omega r >> v_s):
    // moment mu N a sqrt 2, I_z = m (2a)^2 / 6, so alpha = 3 sqrt 2 mu g / (2 a) = 41.62 rad/s^2 (5 %, spec row).
    // The continuum integral over a uniformly pressed square is mu N (a / 3)(sqrt 2 + ln(1 + sqrt 2)) = 0.765 a mu N:
    // the lumped corners give 1.85 times the continuum's torsional moment (the cost of lumping to the vertices).
    const double a = 0.05;
    MultibodyModel model;
    model.bodies.push_back(free_body("cube", 1.0, solid_box_inertia(1.0, cube_half)));
    MultibodyProvider provider(model);
    provider.set_contact_model(contact_with({box_geometry(-1, slab_half), box_geometry(0, cube_half)}, 0.1));
    State state;
    state.q = provider.neutral_positions();
    state.v = Eigen::VectorXd::Zero(6);
    set_free_pose(state, {0.0, 0.0, 0.1 - (gravity / stiffness)}, Eigen::Matrix3d::Identity());
    state.v[2] = 10.0;
    SemiImplicitEuler integrator{StepConfig{}};
    double rate_1 = 0.0;
    double rate_2 = 0.0;
    for (int i = 1; i <= 120; ++i) {
        static_cast<void>(provider.step(integrator, state));
        const double rate = provider.body_states(state.q, state.v)[0].spatial_velocity[2];
        if (i == 20) {
            rate_1 = rate;
        }
        if (i == 120) {
            rate_2 = rate;
        }
    }
    const double expected = 3.0 * std::numbers::sqrt2 * 0.1 * gravity / (2.0 * a);
    const double measured = (rate_1 - rate_2) / 0.1;
    std::printf("spin: target %.4f, measured %.4f rad/s^2\n", expected, measured);
    CHECK(std::abs(measured - expected) <= 0.05 * expected);
}

// ===== Oracle 8: frozen-rate friction (brief M4-E14b) ====================

namespace {

struct Body1 {
    Geometry geometry;
    double mass = 1.0;
    Eigen::Matrix3d inertia = Eigen::Matrix3d::Identity();
    double rest_height = 0.0;  // com above the surface at the static depth, along its normal, m
};

Body1 cube_body() {
    Body1 b;
    b.geometry = box_geometry(0, cube_half);
    b.inertia = solid_box_inertia(1.0, cube_half);
    b.rest_height = 0.05 - (gravity / (4.0 * stiffness));
    return b;
}

// Capsule (radius 0.03, cap centres 0.1 apart) lying along the body's x axis: two cap points on a plane.
Body1 capsule_body() {
    Body1 b;
    b.geometry = geometry("capsule", 0);
    b.geometry.radius = 0.03;
    b.geometry.length = 0.1;
    b.geometry.orientation = Eigen::Quaterniond(rotation_about(Eigen::Vector3d::UnitY(), std::numbers::pi / 2.0));
    const double ax = 0.5 * 0.03 * 0.03;
    const double tr = (3.0 * 0.03 * 0.03 + 0.16 * 0.16) / 12.0;
    b.inertia = Eigen::Vector3d(ax, tr, tr).asDiagonal();
    b.rest_height = 0.03 - (gravity / (2.0 * stiffness));
    return b;
}

double elastic_energy(const MultibodyProvider& provider, const State& state, const std::vector<Geometry>& geometries) {
    const BodyOutput body = provider.body_states(state.q, state.v)[0];
    const Eigen::Matrix3d r = body.orientation.toRotationMatrix();
    const Geometry& g = geometries[1];
    const Pose pb = pose_at(body.position + (r * g.position), r * g.orientation.toRotationMatrix());
    const Pose pa = pose_at(geometries[0].position, geometries[0].orientation.toRotationMatrix());
    double energy = 0.0;
    for (const ContactPoint& p : collide(to_shape(geometries[0], 0), pa, to_shape(g, 1), pb)) {
        energy += 0.5 * p.weight * stiffness * p.depth * p.depth;
    }
    return energy;
}

struct Slide {
    double speed_1 = 0.0;  // downslope com speed at t1, m/s
    double speed_2 = 0.0;  // at t2
};

// Body on a fixed `surface` (a plane, or the slab box) turned `slope` about y, resting at its static depth.
Slide slide(const Body1& body, bool on_box, double slope, double friction, double t1, double t2) {
    const Eigen::Matrix3d tilt = rotation_about(Eigen::Vector3d::UnitY(), slope);
    const Eigen::Vector3d normal = tilt.col(2);
    const Eigen::Vector3d downslope = tilt.col(0);
    MultibodyModel model;
    model.bodies.push_back(free_body("body", body.mass, body.inertia));
    MultibodyProvider provider(model);
    Geometry surface = floor_plane(tilt);
    double height = body.rest_height;
    if (on_box) {
        surface = box_geometry(-1, Eigen::Vector3d(2.0, 0.4, 0.05), {0, 0, 0}, tilt);
        height = 0.1 - (gravity * std::cos(slope) / stiffness);
    }
    provider.set_contact_model(contact_with({surface, body.geometry}, friction));
    State state;
    state.q = provider.neutral_positions();
    state.v = Eigen::VectorXd::Zero(6);
    set_free_pose(state, height * normal, tilt);
    SemiImplicitEuler integrator{StepConfig{}};
    Slide out;
    const int n1 = static_cast<int>(std::lround(t1 / 1e-3));
    const int n2 = static_cast<int>(std::lround(t2 / 1e-3));
    for (int i = 1; i <= n2; ++i) {
        static_cast<void>(provider.step(integrator, state));
        const BodyOutput b = provider.body_states(state.q, state.v)[0];
        if (i == n1) {
            out.speed_1 = downslope.dot(b.origin_velocity);
        }
        if (i == n2) {
            out.speed_2 = downslope.dot(b.origin_velocity);
        }
    }
    return out;
}

}  // namespace

TEST_CASE("frozen-rate friction slides at g (sin a - mu cos a) above atan(mu) and creeps below v_s under it",
          "[ENG-020]") {
    // Brief M4-E14b oracle 3. Sliding (35 degrees, mu 0.5, every contact point slipping one way at the com's
    // speed u): the step gives u' = u + h a_0 - k u' / u (k = mu g cos(a) h, the frozen rate on the total N), so the
    // com accelerates at a_0 / (1 + k / u), a_0 = g (sin a - mu cos a): below a_0 by k / u, 2.5 % at 0.16 m/s and
    // 0.5 % at 0.8 m/s (contact.hpp (c): while accelerating the force exceeds mu lambda by the step's speed ratio).
    // Measured over [0.5, 1.0] s (u from 0.8 to 1.6 m/s: k / u <= 4.0e-3 / 0.8 = 0.5 %) against the 1 % spec row.
    // The box and the capsule (along the slope: two cap points, no rolling) on a plane and the box on a box. The
    // sphere is not here: rolling on a free joint its normal force grows as m (g cos a + v omega) (brief M4-E14b
    // report: a free-joint integration defect, the same with the M2 law), which no friction law corrects.
    const double slope = 35.0 * std::numbers::pi / 180.0;
    struct Case {
        const char* name;
        Body1 body;
        bool on_box;
    };
    const std::vector<Case> sliding{{"box on plane", cube_body(), false},
                                    {"capsule on plane", capsule_body(), false},
                                    {"box on box", cube_body(), true}};
    for (const Case& k : sliding) {
        const Slide r = slide(k.body, k.on_box, slope, 0.5, 0.5, 1.0);
        const double expected = gravity * (std::sin(slope) - (0.5 * std::cos(slope)));
        const double measured = (r.speed_2 - r.speed_1) / 0.5;
        std::printf("slide %s: target %.6f, measured %.6f m/s^2\n", k.name, expected, measured);
        CHECK(std::abs(measured - expected) <= spec_tolerance::eng_021_slide_acceleration * expected);
    }
    // Speed lag behind Coulomb's a_0 t (contact.hpp (c)): each step over-applies k (u' - u) / u >= k ln(u' / u), so
    // from the creep scale v_s the lag is at least k ln(u / v_s); above it by k sum (x - ln(1 + x)) <= k sum x^2 / 2
    // (x = du / u, about one k over the first doublings) and the viscous start below v_s (about k): asserted in
    // [1, 1.25] times k ln(u / v_s) at 0.16 s and 1 s (k / (k ln(u / v_s)) about 0.13 and 0.10 there).
    {
        const double k_rate = 0.5 * gravity * std::cos(slope) * 1e-3;
        const double a0 = gravity * (std::sin(slope) - (0.5 * std::cos(slope)));
        const Slide r = slide(cube_body(), false, slope, 0.5, 0.16, 1.0);
        for (const auto& [t, u] : {std::pair{0.16, r.speed_1}, std::pair{1.0, r.speed_2}}) {
            const double lag = (a0 * t) - u;
            const double formula = k_rate * std::log(u / ContactModel::default_slip_velocity);
            std::printf("slide lag at %.2f s: measured %.5f m/s (%.2f %% of a_0 t), k ln(u / v_s) %.5f m/s\n", t, lag,
                        100.0 * lag / (a0 * t), formula);
            CHECK(lag >= formula);
            CHECK(lag <= 1.25 * formula);
        }
    }
    // Held (20 degrees, mu 0.5 > tan 20 = 0.364): below v_s the law is viscous, total mu N / v_s, so the body creeps
    // at v_s tan(a) / mu at most (1 % margin).
    const double held = 20.0 * std::numbers::pi / 180.0;
    const double creep = ContactModel::default_slip_velocity * std::tan(held) / 0.5;
    for (const Case& k : sliding) {
        const Slide r = slide(k.body, k.on_box, held, 0.5, 0.5, 1.0);
        std::printf("hold %s: creep bound %.4e, speed %.4e m/s\n", k.name, creep, r.speed_2);
        CHECK(std::abs(r.speed_2) <= 1.01 * creep);
    }
}

TEST_CASE("a block launched on a level plane stops within the frozen rate's bound and never reverses", "[ENG-020]") {
    // Brief M4-E14b oracle 3 and contact.hpp (c). One slipping block, N = m g: u_{n+1} = u_n - c u_{n+1} / u_n with
    // c = mu g h, so c u_{n+1} = u_n (u_n - u_{n+1}) and the travel h sum u_{n+1} = (h / c) sum u_n (u_n - u_{n+1})
    // = (h / c)(v_0^2 / 2 + sum (u_n - u_{n+1})^2 / 2), each decrement in (0, c]: travel in [x_0, x_0 + h v_0 / 2],
    // x_0 = v_0^2 / (2 mu g), relative error at most mu g h / v_0. Below v_s the rate is mu lambda / v_s: the slip
    // decays geometrically by 1 / (1 + c / v_s) and adds at most v_s^2 / (mu g); the frozen series cut there loses
    // at most (h / c)(v_s^2 + c v_s) / 2. Bounds: [x_0 - v_s^2 / (2 mu g) - h v_s / 2, x_0 + h v_0 / 2 + v_s^2 /
    // (mu g)]. A low box (0.2 x 0.2 x 0.02 m, 1 kg) so the friction's pitch (mu N h_c / (4 K_n a^2) = 1.2e-6 rad)
    // moves the com by 1.2e-8 m. The slip (the bottom face centre's velocity) never changes sign while it slips
    // (above v_s, contact.hpp (a)). Once it is stopped the friction's pitch moment mu N h_c goes and the box pitches
    // back on its corner springs: the face centre moves back a little, held by the regularised branch below v_s, not
    // a slip reversal; asserted at that branch's own scale, a tangential velocity above -v_s.
    // Kinetic + gravity + contact elastic energy never rises across a step by more than 1e-12 of E_0 = m v_0^2 / 2.
    const Eigen::Vector3d half(0.1, 0.1, 0.01);
    const double mu = 0.5;
    const double v0 = 1.0;
    const double h = 1e-3;
    const double v_s = ContactModel::default_slip_velocity;
    MultibodyModel model;
    model.bodies.push_back(free_body("block", 1.0, solid_box_inertia(1.0, half)));
    MultibodyProvider provider(model);
    const std::vector<Geometry> geometries{floor_plane(), box_geometry(0, half)};
    provider.set_contact_model(contact_with(geometries, mu));
    State state;
    state.q = provider.neutral_positions();
    state.v = Eigen::VectorXd::Zero(6);
    set_free_pose(state, {0.0, 0.0, half.z() - (gravity / (4.0 * stiffness))}, Eigen::Matrix3d::Identity());
    state.v[3] = v0;
    SemiImplicitEuler integrator{StepConfig{}};
    double energy = mechanical_energy(provider, state) + elastic_energy(provider, state, geometries);
    const double e0 = 0.5 * v0 * v0;
    double largest_rise = 0.0;
    double least_speed = v0;
    double least_com_speed = v0;
    double previous_speed = v0;
    bool reversed_while_slipping = false;
    for (int i = 0; i < 400; ++i) {
        static_cast<void>(provider.step(integrator, state));
        const double next = mechanical_energy(provider, state) + elastic_energy(provider, state, geometries);
        largest_rise = std::max(largest_rise, next - energy);
        energy = next;
        const BodyOutput b = provider.body_states(state.q, state.v)[0];
        const Eigen::Vector3d face = b.orientation * Eigen::Vector3d(0.0, 0.0, -half.z());
        const double speed = (b.origin_velocity + b.spatial_velocity.head<3>().cross(face)).x();
        if (previous_speed >= v_s && speed < 0.0) {
            reversed_while_slipping = true;
        }
        previous_speed = speed;
        least_speed = std::min(least_speed, speed);
        least_com_speed = std::min(least_com_speed, b.origin_velocity.x());
    }
    const double travel = state.q[0];
    const double x0 = v0 * v0 / (2.0 * mu * gravity);
    const double lower = x0 - (v_s * v_s / (2.0 * mu * gravity)) - (h * v_s / 2.0);
    const double upper = x0 + (h * v0 / 2.0) + (v_s * v_s / (mu * gravity));
    std::printf("stop: closed form %.6f m, measured %.6f m, bounds [%.6f, %.6f], least face speed %.3e m/s, least com "
                "speed %.3e m/s, energy rise %.3e J\n",
                x0, travel, lower, upper, least_speed, least_com_speed, largest_rise);
    CHECK(travel >= lower);
    CHECK(travel <= upper);
    CHECK_FALSE(reversed_while_slipping);
    CHECK(least_speed > -v_s);
    CHECK(largest_rise <= 1e-12 * e0);
}

// The tumbling oracle's measure (brief M4-E15b item 1): the contact points of the cube against the surface, each
// labelled by the cube's octant it lies in (the corner it belongs to: the face manifold's points are the incident
// face's vertices and the plane form's are the corners, at most one per corner), with its elastic energy.
struct TumblePoint {
    int corner = 0;
    double elastic = 0.0;  // (1/2) w K_n d^2, J
};

std::vector<TumblePoint> tumble_points(const MultibodyProvider& provider, const State& state,
                                       const std::vector<Geometry>& geometries) {
    const BodyOutput body = provider.body_states(state.q, state.v)[0];
    const Eigen::Matrix3d r = body.orientation.toRotationMatrix();
    const Geometry& g = geometries[1];
    const Pose pb = pose_at(body.position + (r * g.position), r * g.orientation.toRotationMatrix());
    const Pose pa = pose_at(geometries[0].position, geometries[0].orientation.toRotationMatrix());
    std::vector<TumblePoint> out;
    for (const ContactPoint& p : collide(to_shape(geometries[0], 0), pa, to_shape(g, 1), pb)) {
        if (p.depth <= 0.0) {
            continue;
        }
        const Eigen::Vector3d local = r.transpose() * (p.point - body.position);
        TumblePoint point;
        point.corner = static_cast<int>(local.x() > 0.0) + (2 * static_cast<int>(local.y() > 0.0)) +
                       (4 * static_cast<int>(local.z() > 0.0));
        point.elastic = 0.5 * p.weight * stiffness * p.depth * p.depth;
        out.push_back(point);
    }
    return out;
}

TEST_CASE("a box tumbling to rest on a plane and on a box never gains energy", "[ENG-020][ENG-011]") {
    // Brief M4-E14b oracle 4 (round 5 ruling 66), oracle restated by brief M4-E15b item 1. No drive, no input; the
    // cube (1 kg) starts above the surface, turned and spinning. E = T + V_g + sum (1/2) w_i K_n d_i^2 over the
    // contact points at the state (gravity measured from the surface, z = 0.05 for the cube's com at rest on either).
    // Per point the step is backward Euler in the point's normal coordinate from its state at q_n: with m (u' - u) =
    // h (m g - K d' - C u'), d' = d + h u', the identity (1/2) m (u'^2 - u^2) + (1/2) K (d'^2 - d^2) - m g (d' - d)
    // = -(1/2) m (u' - u)^2 - (1/2) K (d' - d)^2 - C h u'^2 <= 0 holds (gravity's work is its potential change exactly);
    // the frozen-rate friction damper is the same identity with K = 0. A point that enters in a step had no force in
    // it (the step's contact set is q_n's), so the measure gains its (1/2) w K_n d_e^2 at its depth after the step, d_e
    // <= v h, with no work behind it; from its first force step on the identity holds, and the reviewer's closed form
    // for that step gives E_1 / E_before = (1 + kappa theta^2) / (1 + kappa) <= 1 (kappa = K h^2 / m, theta = d_e /
    // (v h) <= 1): the entry term is given back there, so the mechanical energy T + V_g alone never exceeds E_0.
    // Asserted, with 1e-9 of E_0 for round-off and the linearisation of K at q_n (round 5 ruling 66): per step,
    // E_{n+1} - E_n <= the entry terms of the points whose corner had no point in contact at q_n; at every step,
    // T + V_g <= E_0 (1 + 1e-9). Five start heights spaced by a fifth of the lowest corner's fall in the impact step
    // (its speed there from the start height and rate), so the impact's phase within a step is covered, on a plane
    // and on a box.
    for (const bool on_box : {false, true}) {
        for (int phase = 0; phase < 5; ++phase) {
            MultibodyModel model;
            model.bodies.push_back(free_body("cube", 1.0, solid_box_inertia(1.0, cube_half)));
            MultibodyProvider provider(model);
            Geometry surface = floor_plane();
            double base = 0.05;
            if (on_box) {
                surface = box_geometry(-1, Eigen::Vector3d(0.4, 0.4, 0.05));
                base = 0.1;
            }
            const std::vector<Geometry> geometries{surface, box_geometry(0, cube_half)};
            provider.set_contact_model(contact_with(geometries, 0.5));
            SemiImplicitEuler integrator{StepConfig{}};
            const double h = integrator.config().h;
            State state;
            state.q = provider.neutral_positions();
            state.v = Eigen::VectorXd::Zero(6);
            const Eigen::Matrix3d turn = rotation_about(Eigen::Vector3d(1.0, 2.0, 0.5).normalized(), 0.7);
            state.v << 3.0, -2.0, 1.0, 0.2, 0.1, 0.0;
            set_free_pose(state, {0.0, 0.0, base + 0.1}, turn);
            const BodyOutput start = provider.body_states(state.q, state.v)[0];
            double lowest = std::numeric_limits<double>::infinity();
            double sink = 0.0;
            for (int k = 0; k < 8; ++k) {
                const Eigen::Vector3d corner(static_cast<double>((2 * (k & 1)) - 1),
                                             static_cast<double>((2 * ((k >> 1) & 1)) - 1),
                                             static_cast<double>((2 * ((k >> 2) & 1)) - 1));
                const Eigen::Vector3d arm = turn * cube_half.cwiseProduct(corner);
                const double z = start.position.z() + arm.z();
                if (z < lowest) {
                    lowest = z;
                    sink = -(start.origin_velocity + start.spatial_velocity.head<3>().cross(arm)).z();
                }
            }
            const double drop = lowest - (base - 0.05);
            const double impact = std::sqrt((sink * sink) + (2.0 * gravity * drop));
            set_free_pose(state, {0.0, 0.0, base + 0.1 + (0.2 * phase * impact * h)}, turn);
            const double offset = gravity * (base - 0.05);
            const auto elastic = [](const std::vector<TumblePoint>& points) {
                double sum = 0.0;
                for (const TumblePoint& p : points) {
                    sum += p.elastic;
                }
                return sum;
            };
            std::vector<TumblePoint> points = tumble_points(provider, state, geometries);
            const double e0 = mechanical_energy(provider, state) + elastic(points) - offset;
            double energy = e0;
            double worst_step = -std::numeric_limits<double>::infinity();
            double highest_mechanical = -std::numeric_limits<double>::infinity();
            double first_entry = 0.0;
            double largest_entry = 0.0;
            int entries = 0;
            for (int i = 0; i < 2000; ++i) {
                static_cast<void>(provider.step(integrator, state));
                const std::vector<TumblePoint> next = tumble_points(provider, state, geometries);
                double entered = 0.0;
                for (const TumblePoint& p : next) {
                    bool held = false;
                    for (const TumblePoint& before : points) {
                        if (before.corner == p.corner) {
                            held = true;
                        }
                    }
                    if (!held) {
                        entered += p.elastic;
                    }
                }
                if (entered > 0.0) {
                    if (entries == 0) {
                        first_entry = entered;
                    }
                    ++entries;
                    largest_entry = std::max(largest_entry, entered);
                }
                const double mechanical = mechanical_energy(provider, state) - offset;
                const double next_energy = mechanical + elastic(next);
                worst_step = std::max(worst_step, (next_energy - energy) - entered);
                highest_mechanical = std::max(highest_mechanical, mechanical);
                energy = next_energy;
                points = next;
            }
            std::printf("tumble on box %d phase %d: E0 %.6e J, first entry %.3e J (depth %.3f of the impact step's fall), "
                        "%d entry steps, largest entry %.3e J, worst step rise less entries %.3e J, highest T + V_g "
                        "less E0 %.3e J, final %.6e J\n",
                        static_cast<int>(on_box), phase, e0, first_entry,
                        std::sqrt(2.0 * first_entry / stiffness) / (impact * h), entries, largest_entry, worst_step,
                        highest_mechanical - e0, energy);
            CHECK(worst_step <= 1e-9 * e0);
            CHECK(highest_mechanical <= e0 * (1.0 + 1e-9));
        }
    }
}

TEST_CASE("a cylinder cap flat on a box face at the wall fixture's pose resolves or ends in the named EPA error", "[ENG-016]") {
    // Brief M4-E14b oracle 6: the E14 writer's EPA cap, reproduced. The diagnosis fixture with the cube replaced by a
    // cylinder (radius 0.05, length 0.1, axis along y: its cap flat on the wall's face, overhanging its edge at x =
    // 0.05), 4.536 kg, rope, mu 0.5, at the pose after its first step (from the static overlap at 0.01 m/s): the cap
    // turned about 2e-5 rad from parallel to the face, 0.16 mm deep. EPA's support gain stays above its 1e-12 m
    // tolerance for 128 iterations there (with mu 0 or at rest the fixture's first poses do not reach the cap). An
    // engine error is the designed outcome (ENG-016: cap exhaustion throws, never a dropped contact). The pose sits
    // on the edge of EPA's convergence, so which side it falls on depends on the compiler's floating-point code:
    // GCC and Clang on x86-64 reach the cap, MSVC converges (landing 4's Windows run). The test pins the two
    // permitted outcomes: the named error, or a contact set that holds the penetration; never an empty set.
    MultibodyModel model;
    model.bodies.push_back(free_body("cylinder", 4.536, solid_box_inertia(4.536, cube_half)));
    MultibodyProvider provider(model);
    Geometry cylinder = geometry("cylinder", 0);
    cylinder.radius = 0.05;
    cylinder.length = 0.1;
    cylinder.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(std::numbers::pi / 2.0, Eigen::Vector3d::UnitX()));
    provider.set_contact_model(contact_with({box_geometry(-1, Eigen::Vector3d(0.05, 0.05, 0.3), {0, -0.05, 0}), cylinder},
                                            0.5));
    Eigen::VectorXd q(7);
    q << 0.050000282505338119, 0.049841876282605162, -6.6402767967362163e-07, 0.99999999993241628,
        -9.6347975399822568e-06, -6.4993927885276512e-06, -3.0997703018041061e-07;
    const Eigen::VectorXd v = Eigen::VectorXd::Zero(6);
    bool threw = false;
    std::size_t points = 0;
    try {
        points = provider.contacts(q, v).size();
    } catch (const SolverNonConvergenceError& error) {
        threw = true;
        const std::string expected = "EPA did not reach its tolerance within 128 iterations on box-cylinder";
        CHECK_THAT(error.what(), Catch::Matchers::ContainsSubstring(expected));
    }
    if (!threw) {
        CHECK(points >= 1);
    }
}

TEST_CASE("collision hulls are capped at max_hull_vertices vertices", "[ENG-016][ENG-017]") {
    // hull_faces is O(n^4) at build (collision.hpp): the cap keeps one hull's build below about 0.3 s. Points on a
    // sphere (Fibonacci lattice): every one a vertex of the hull.
    const auto sphere_points = [](std::size_t n) {
        std::vector<Eigen::Vector3d> v;
        for (std::size_t i = 0; i < n; ++i) {
            const double z = 1.0 - ((2.0 * (static_cast<double>(i) + 0.5)) / static_cast<double>(n));
            const double r = std::sqrt(1.0 - (z * z));
            const double phi = static_cast<double>(i) * std::numbers::pi * (3.0 - std::sqrt(5.0));
            v.emplace_back(0.1 * r * std::cos(phi), 0.1 * r * std::sin(phi), 0.1 * z);
        }
        return v;
    };
    Geometry at_cap = geometry("convex_hull", 0);
    at_cap.vertices = sphere_points(max_hull_vertices);
    const Shape shape = to_shape(at_cap, 3);
    CHECK(shape.faces.size() >= 4);
    Geometry above = geometry("convex_hull", 0);
    above.vertices = sphere_points(max_hull_vertices + 1);
    CHECK_THROWS_AS(to_shape(above, 3), InvalidModelError);
    CHECK_THROWS_WITH(to_shape(above, 3), Catch::Matchers::ContainsSubstring("contact geometry 3: convex hull has 65 "
                                                                            "vertices, above the cap of 64"));
}

// ===== Oracle 7: determinism =============================================

TEST_CASE("the manifold is a fixed function of the shapes and the fixture repeats bit for bit", "[ENG-020][ENG-023]") {
    // EPA's iteration history differs with its tolerance (1e-12 against 1e-7 m: a different final simplex and a
    // normal off by up to about 1e-7 rad), but the manifold depends only on the selected face pair: the same points.
    const Eigen::Matrix3d tilt = rotation_about(Eigen::Vector3d::UnitY(), 1e-3);
    const Pose pb = pose_at(Eigen::Vector3d(0.01, 0.02, 0.05 - 2e-5) + tilt * Eigen::Vector3d(0, 0, 0.05), tilt);
    CollisionLimits coarse;
    coarse.tolerance = 1e-7;
    const std::vector<ContactPoint> fine_points = collide(box_shape(slab_half), pose_at({0, 0, 0}), box_shape(cube_half), pb);
    const std::vector<ContactPoint> coarse_points =
        collide(box_shape(slab_half), pose_at({0, 0, 0}), box_shape(cube_half), pb, coarse);
    REQUIRE(fine_points.size() == 4);
    REQUIRE(coarse_points.size() == fine_points.size());
    for (std::size_t i = 0; i < fine_points.size(); ++i) {
        CHECK(fine_points[i].point == coarse_points[i].point);
        CHECK(fine_points[i].depth == coarse_points[i].depth);
        CHECK(fine_points[i].weight == coarse_points[i].weight);
        CHECK(fine_points[i].normal == coarse_points[i].normal);
    }
    const FixtureResult first = diagnosis_fixture(0.05, true, true);
    const FixtureResult second = diagnosis_fixture(0.05, true, true);
    REQUIRE(first.finished);
    CHECK(first.final_q == second.final_q);
    CHECK(first.final_v == second.final_v);
    CHECK(first.forces == second.forces);
}
