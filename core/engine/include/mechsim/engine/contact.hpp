#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "mechsim/engine/collision.hpp"

namespace mechsim::engine {

// Soft contact, integrated implicitly, with regularized Coulomb friction (ADR 0002, ENG-020). Per contact point, with
// n from a to b, depth d, relative velocity u = v_b(p) - v_a(p):
//   lambda = K_n d - C_n (n . u), clamped at zero (never adhesive; a clamped contact contributes nothing);
//   u_t = u - n (n . u); friction F_t = -mu lambda u_t / max(|u_t|, v_s) (viscous below the slip velocity v_s);
//   force on b: lambda n + F_t; on a: the opposite, both at p.
// Linearized for the step's (H + h D + h^2 K) with G = J_b(p) - J_a(p) (3 x nv point Jacobians):
//   K += G^T (K_n n n^T) G;
//   D += G^T (C_n n n^T + mu lambda / v_s P) G            when |u_t| < v_s, P = I - n n^T;
//   D += G^T (C_n n n^T + mu lambda / |u_t| (P - t t^T)) G otherwise, t = u_t / |u_t|.
// K_n is per contact point with weight w (ContactPoint::weight): the point carries w K_n and w C_n, so lambda =
// w (K_n d - C_n n . u) and its friction mu lambda from its own lambda and its own u_t. Every closed form (a shape on a
// plane, the round pairs, EPA's one point) has w = 1: a box flat on a plane carries 4 K_n (one per corner, ENG-020's
// plane form, unchanged). A face manifold between two polytopes (collision.hpp) has w_i the area shares, sum 1: a box
// flat on a box carries K_n in total, the one-point form's force at uniform depth. A point with depth 0 (a manifold
// vertex above the reference plane) carries nothing.
//
// Stability (brief M4-E14). One point (ruling 23's form) on a face contact held by a normal force N: when the slip
// u_t at the point exceeds v_s the friction is explicit, mu lambda along -t, and lambda = K_n d + C_n v_n carries the
// normal rate of the point. A face rocking by omega puts the point on the deeper edge, whose normal rate is
// (b / 2) |omega| (b the face's length across the rocking axis), so lambda grows with |omega|. The friction acts at
// lever a (the point's distance from the com along n) on inertia I: omega' = omega (1 - G) per step with
// G = h a mu C_n b / (2 I) (the slip dominated by a omega, u_t = v - a omega, the explicit kick opposing it), a
// two-step sign flip that grows when G > 2, that is for I < h a mu C_n b / 4; for a cube (I = m (2a)^2 / 6, b = 2a)
// G = 3 h mu C_n / (4 a m) = 0.75 / m at h 1 ms, mu 0.5, C_n 1e3, a 0.05, growing (G > 2) below 0.375 kg:
// |1 - G| = 14 at 0.05 kg, 0.5 at 0.5 kg. Measured per step: the gantry 1.7 (0.5 kg) and 10 (0.05 kg); the
// one-point control on test_contact_manifold.cpp's fixture 1.22 (1 kg), 1.78 (0.5 kg), 5.7 (0.05 kg). The planar
// model has the threshold's order and the low-mass growth's; it misses the growth at 0.5 to 1 kg because the point
// also jumps across the face's other axis (corner to corner), which couples the spin about n, left out above.
// With the manifold both edges carry w_i,
// their normal rates are +-(b / 2) omega and cancel in sum lambda_i = K_n sum w_i d_i: the friction bound no longer
// grows with omega (G = 0) and the slip map is u' = u - h mu N (1/m + a^2/I) sign(u): |u'| <= max(|u|, h mu N k), a
// neutral two-cycle at worst (factor 1) that the viscous law below v_s damps; the normal and rocking parts are a
// linear spring-damper set while the polygon holds, backward Euler stable for any mass. Left non-smooth: the polygon
// changing between steps (continuous, collision.hpp (b)), a point's depth crossing zero (force continuous, stiffness
// not), and the friction slope mu lambda_i / v_s below v_s. The cancellation needs every point active: a point whose
// damping clamps lambda_i to zero (separating fast) drops out and the rate term returns for the rest. Measured: a
// 0.05 kg box driven into the wall by a 15 N push from rest at the flush position (300 m/s^2, 0.3 m/s at impact)
// still diverges at 40 ms with the manifold; from the static overlap at 0.01 m/s it stays bounded at every mass.
// Approximation line per contact pair (for the adapter, brief E12c): translation x_n = sqrt(K_n / m) h, m the lighter
// body's mass; rotation x_r = sqrt(K_n sum w_i r_i^2 / I) h for a face contact (r_i from the polygon's centroid about
// the rocking axis, I the lighter body's inertia about it); friction x_f = h mu lambda (1/m + a^2 / I) / v_s, the
// viscous law's step ratio, and G above for a one-point contact.

struct ContactParameters {
    double stiffness = 1e5;  // K_n, N/m, finite > 0
    double damping = 1e3;    // C_n, N s/m, finite >= 0
    double friction = 0.5;   // mu, finite >= 0
};

// Overrides the default for one unordered material pair.
struct MaterialPair {
    std::string material_a;
    std::string material_b;
    ContactParameters parameters;
};

// One contact geometry in the neutral model's terms (sizes are full lengths, as in mechsim/physics/neutral.py).
struct Geometry {
    std::string kind = "sphere";                                     // shape name; see shape_kind()
    Eigen::Index body = -1;                                          // -1 is the world
    Eigen::Vector3d position = Eigen::Vector3d::Zero();               // shape frame in the body frame, m
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();  // shape frame relative to the body, unit
    double radius = 0.0;                                             // sphere, capsule, cylinder, m
    double length = 0.0;                                             // capsule cap-center distance, cylinder, m
    Eigen::Vector3d size = Eigen::Vector3d::Zero();                   // box edge lengths, m
    std::vector<Eigen::Vector3d> vertices;                           // convex hull, shape frame, m
    std::string material;
};

struct ContactModel {
    static constexpr double default_slip_velocity = 1e-4;  // m/s, v_s

    std::vector<Geometry> geometries;
    ContactParameters default_parameters;
    std::vector<MaterialPair> pairs;
    std::vector<std::pair<Eigen::Index, Eigen::Index>> exclusions;  // body pairs never in contact; -1 is the world
    double slip_velocity = default_slip_velocity;                   // finite > 0
    bool face_manifold = true;  // test seam: false gives every polytope pair EPA's one point (ruling 23's form)
};

// Shape of geometry `index`; throws InvalidModelError naming an unknown kind (ENG-017) or a bad size.
[[nodiscard]] Shape to_shape(const Geometry& geometry, Eigen::Index index);
// Validates every geometry, parameter set, exclusion and the slip velocity against a model of `bodies` bodies; planes
// only on the world (the neutral model's rule).
void validate_contact_model(const ContactModel& model, Eigen::Index bodies);
// Parameters for a material pair (either order), else the default.
[[nodiscard]] const ContactParameters& contact_parameters(const ContactModel& model, const std::string& material_a,
                                                          const std::string& material_b);
[[nodiscard]] bool excluded(const ContactModel& model, Eigen::Index body_a, Eigen::Index body_b);

struct ContactForce {
    bool active = false;
    double normal_force = 0.0;                              // lambda, N
    Eigen::Vector3d force_on_b = Eigen::Vector3d::Zero();   // world, N
    Eigen::Matrix3d stiffness = Eigen::Matrix3d::Zero();    // point space, N/m
    Eigen::Matrix3d damping = Eigen::Matrix3d::Zero();      // point space, N s/m
};

[[nodiscard]] ContactForce contact_force(const ContactParameters& parameters, double slip_velocity,
                                         const ContactPoint& contact, const Eigen::Vector3d& relative_velocity);

// Payload attachment (ENG-035): a weld of `body` to `carrier` (-1 the world) at the relative pose captured when it is
// enabled. Implicit 6-DOF spring-damper at the payload's center of mass, critically damped at `frequency`:
// k = m w^2, c = 2 m w, rotational K = w^2 I_c, C = 2 w I_c (I_c about the com, world), w = 2 pi frequency. Static
// sag g / w^2 (2.5e-7 m at 1 kHz); the weld force is exact at rest whatever w.
// Explicit gains (`WeldGains`, a breakable fastening, INT-030): the weld takes k, c and the rotational tensors as
// given instead (the builder's composite of everything the weld holds); the rotational tensors are in the payload's
// body frame and turn with it, K_world = R K R^T, as I_c does; without them the weld is exactly the form above.
// Milestone 3 scope (ruling 23): the penalty weld becomes a six-row fixed loop constraint with disable when the
// clamped far end lands. Attach, release and mass change each list a ModelChangeEvent in the next step's outputs.
struct WeldGains {
    double stiffness = 0.0;                                          // N/m, finite > 0
    double damping = 0.0;                                            // N s/m, finite >= 0
    Eigen::Matrix3d rotational_stiffness = Eigen::Matrix3d::Zero();  // N m/rad, body frame, symmetric positive
    Eigen::Matrix3d rotational_damping = Eigen::Matrix3d::Zero();    // N m s/rad, body frame, symmetric >= 0
};

struct WeldAttachment {
    static constexpr double default_frequency = 1000.0;  // Hz

    Eigen::Index body = 0;
    Eigen::Index carrier = -1;
    bool attached = false;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();         // payload com in the carrier frame, m
    Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();     // payload body frame to carrier frame
    double frequency = default_frequency;                       // Hz, finite > 0
    std::optional<WeldGains> gains;                             // explicit gains; empty: from mass and frequency
};

[[nodiscard]] double angular_frequency(const WeldAttachment& attachment);  // w = 2 pi frequency, rad/s

struct PayloadOutput {
    Eigen::Index body = 0;
    Eigen::Index carrier = -1;  // -1 once released
    bool attached = false;
    Eigen::Vector3d force = Eigen::Vector3d::Zero();  // attachment on the payload, world, N; zero when released
};

}  // namespace mechsim::engine
