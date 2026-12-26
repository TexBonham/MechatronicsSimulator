#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "mechsim/engine/collision.hpp"
#include "mechsim/engine/spatial.hpp"

namespace mechsim::engine {

// Soft contact, integrated implicitly, with frozen-rate Coulomb friction (ADR 0002, ENG-020). Per contact point, with
// n from a to b, depth d, relative velocity u = v_b(p) - v_a(p), all at the step's start:
//   lambda = K_n d - C_n (n . u), clamped at zero (never adhesive): the spring and the damper's rate at the start. A
//   point whose lambda is zero at the start contributes nothing in the step, no friction and no D;
//   u_t = u - n (n . u); friction rate D_f = mu lambda / max(|u_t|, v_s), frozen over the step; F_t = -D_f u_t;
//   force on b: lambda n + F_t; on a: the opposite, both at p.
// Linearized for the step's (H + h D + h^2 K) with G = J_b(p) - J_a(p) (3 x nv point Jacobians):
//   K += G^T (K_n n n^T) G;   D += G^T (C_n n n^T + D_f P) G, P = I - n n^T (the whole tangent plane).
// The step applies F_t - D_f (u_t,end - u_t) = -D_f u_t,end (to first order in the step's change of G): one damper
// for both regimes, the form of ENG-014's joint friction (ruling 38). Brief M4-E14b replaced the M2 law's Coulomb
// branch above v_s (mu lambda along -t explicit, D only across t), whose kick is the flip under Stability.
//   (a) Dissipative: F_t,end . u_t,end = -D_f |u_t,end|^2 <= 0 for any end velocity; on one slipping point (u' = u
//       - k D_f u', k > 0 its inverse effective mass times h) u' = u / (1 + k D_f): never reversed within a step.
//   (b) Steady sliding (u_t,end = u_t, |u_t| >= v_s): |F_t| = D_f |u_t| = mu lambda, Coulomb's force exactly.
//   (c) Deceleration: |F_t| = mu lambda |u_end| / |u_start|, below Coulomb's by the step's speed ratio. A block
//       launched at v_0 on a level plane (N = m g, c = mu g h): u_{n+1} = u_n^2 / (u_n + c), so c u_{n+1} = u_n
//       (u_n - u_{n+1}) and the travel h sum u_{n+1} = (h / c)(v_0^2 / 2 + sum (u_n - u_{n+1})^2 / 2) with each
//       decrement in (0, c]: in [x_0, x_0 (1 + mu g h / v_0)], x_0 = v_0^2 / (2 mu g); the tail below v_s adds at
//       most v_s^2 / (mu g). Relative error at most mu g h / v_0: 0.49 % at v_0 = 1 m/s, mu 0.5, h 1 ms.
//       Acceleration (a body speeding up while it slips, k = mu g cos(a) h on a slope): the step over-applies the
//       force by its speed ratio, k u' / u against Coulomb's k, an extra k (u' - u) / u >= k ln(u' / u) per step, so
//       from the creep scale v_s the speed lags Coulomb's by about k ln(u / v_s) (at least that): a cube at 35
//       degrees, mu 0.5: 0.042 m/s (2.6 %) at 1 s, 13 % at 0.16 s; the acceleration over [0.5, 1] s is 0.36 % low.
//   (d) Below v_s: D_f = mu lambda / v_s, the regularised form unchanged, bit for bit (the same expressions); a
//       contact whose slip stays below v_s keeps the M2 law's bits (resting, held or rolling contacts). Above v_s the
//       start force is the same value with different rounding (-(mu lambda / |u_t|) u_t against -mu lambda t).
// K_n is per contact point with weight w (ContactPoint::weight): the point carries w K_n and w C_n, so lambda =
// w (K_n d - C_n n . u) and its friction mu lambda from its own lambda and its own u_t. Every closed form (a shape on a
// plane, the round pairs, EPA's one point) has w = 1: a box flat on a plane carries 4 K_n (one per corner, ENG-020's
// plane form, unchanged). A face manifold between two polytopes (collision.hpp) has w_i the area shares, sum 1: a box
// flat on a box carries K_n in total, the one-point form's force at uniform depth. A point with depth 0 (a manifold
// vertex above the reference plane) carries nothing. At depth 0 the spring force is continuous (w K_n d -> 0) but
// the damper is not: a point entering at approach rate v jumps by w C_n v, and the stiffness by w K_n.
//
// Stability (briefs M4-E14, M4-E14b). Normal and rocking: a linear spring-damper set per point while the active set
// holds, backward Euler stable for any mass. With the M2 law's explicit Coulomb branch a one-point face contact
// (ruling 23) flipped: lambda = K_n d + C_n v_n carries the point's normal rate, which a face rocking by omega puts
// at (b / 2) |omega| on the deeper edge (b the face's length across the rocking axis); the explicit kick mu lambda
// at lever a on inertia I gives omega' = omega (1 - G), G = h a mu C_n b / (2 I), growing when G > 2. A cube (I = m
// (2a)^2 / 6, b = 2a): G = 3 h mu C_n / (2 m) = 0.75 / m at h 1 ms, mu 0.5, C_n 1e3, growing below 0.375 kg,
// |1 - G| = 14 at 0.05 kg and 0.5 at 0.5 kg. Measured on the one-point control (2a97d34): 1.22 per step at 1 kg,
// 1.78 at 0.5 kg, 5.7 at 0.05 kg; the gantry 1.7 (0.5 kg) and 10 (0.05 kg). The model misses the growth at 0.5 to 1
// kg: the reviewer's planar recurrence with the point alternating between the two edges gives 1.54 per step at 0.5
// kg, so the alternation, not the fixed lever above, carries it there. The manifold alone did not cure it: its
// points' rates cancel in sum lambda_i only while every point is loaded, and the flush start (the box at rest
// touching the wall, pushed in) diverged on 2a97d34 at 0.05 kg after 42 active-set changes (0.005 kg non-finite at
// 17 ms; 0.03 to 0.14 rad/s tails left at 4.536 to 0.5 kg). With the frozen rate the friction is a damper whatever
// lambda carries (a): the rate term scales a dissipative coefficient instead of an explicit kick, and each step's
// set (normal, rocking, tangential, frozen coefficients) is passive. Measured (test_contact_manifold.cpp, flush
// start, 4.536 to 0.005 kg): manifold tails 2.1e-6 to 6.7e-6 rad/s over the last 0.2 s, no active-set change after
// 50 ms, within the energy bounds; the approach fixture at 0.01 and 0.1 m/s within its bounds at every mass. Left:
// the one-point seam finishes but keeps a rocking cycle (4.536 kg flush start, tail 0.09 rad/s; at 1 kg and below
// it leaves the energy bounds with the approach start, growth 0.9 to 1.2 per step): its point alternates between
// the edges, which no friction law removes; and a cylinder cap on a face (EPA's one point) still ends in EPA's
// iteration cap or a non-settling cycle at every mass (brief M4-E14b report).
// Force in the step (brief M9-E2). The step solves (H + h D + h^2 K) dv = h (f - c) - h^2 K v_0, so its generalized
// force is f - D (v_1 - v_0) - h K v_1 with f, D and K formed at its start; v_1 the solved velocity (a Free root's
// before its carry, ENG-011). With u_0 = G v_0 and u_1 = G v_1, G at the start configuration, a point with
// lambda_0 > 0 applied to b
//   F = f - D (u_1 - u_0) - h K u_1 = w [K_n (d - h n . u_1) - C_n (n . u_1)] n - D_f P u_1,
// and -F to a: the spring at the depth the step ends with along n, the damper and the friction at the end rate. A point
// with lambda_0 = 0 applied nothing. ContactOutput::force and the joints' reactions carry this force on the default
// tier (`ContactForce::applied`; the second-order tier records its rows' impulse / h).
// The clamp is read at the start only, so in the one step in which a contact opens the point can pull. One point on a
// body of mass m whose other forces along n are F_o (u = n . u_0, C = w C_n, K = w K_n): u_1 = u + h (N + F_o) / m in
// N = K d - (C + h K) u_1 gives
//   N = [lambda_0 - h K u - (C + h K) h F_o / m] / (1 + h (C + h K) / m),
// so with F_o <= 0 (nothing pulls the body off) the pull is below h K u, u the opening rate the step starts with; a
// contact that is closing or at rest does not pull.
// Left non-smooth: the polygon changing between steps (continuous, collision.hpp (b)), a point's depth crossing zero
// (above), and the frozen rate's change between steps (mu lambda / |u_t| rising as the slip stops, capped at
// mu lambda / v_s).
// Approximation line per contact pair (for the adapter, brief E12c): translation x_n = h sqrt(K_t / m), K_t = K_n sum
// w_i over the loaded points (4 K_n for a box flat on a plane, K_n for a manifold), m the lighter body's mass;
// rotation x_r = h sqrt(K_n sum w_i r_i^2 / I) for a face contact (r_i from the loaded polygon's centroid about the
// rocking axis, I the lighter body's inertia about it); friction x_f = h D_f (1 / m + a^2 / I), D_f = mu lambda /
// max(|u_t|, v_s) (largest at v_s), a backward-Euler damper's ratio: the slip falls by 1 / (1 + x_f) per step at any
// x_f, an accuracy figure, not a stability bound. The one-point G above no longer applies (no explicit kick).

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

    // The force on b the step of h applied, the point's relative velocity being start_rate at its start and solved_rate
    // as the step solved it (Force in the step); zero for a point without a normal force at the start.
    [[nodiscard]] Eigen::Vector3d applied(const Eigen::Vector3d& start_rate, const Eigen::Vector3d& solved_rate,
                                          double h) const;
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

// A held weld's wrench on the payload at its com, world-aligned [torque; force]; the carrier takes the opposite at the
// same point. With e = [angle; com offset] the pose error and r = g v the relative rate (r_0, r_1 at the step's start
// velocity and the solved one, g at the start configuration), it starts at -k e - d r_0, puts g^T k g in K and g^T d g
// in D, and so the step applied (Force in the step, above)
//   W = -k e - d r_0 - d (r_1 - r_0) - h k r_1 = -k (e + h r_1) - d r_1.
// The start wrench is another number while the weld takes a load up: on a free payload welded at relative speed v it
// is -2 m w v, where the step applied m (v_1 - v) / h = -m v (2 w + h w^2) / (1 + w h)^2.
struct WeldForce {
    spatial::Vector6d start = spatial::Vector6d::Zero();      // -k e - d r_0, N m and N
    spatial::Matrix6d stiffness = spatial::Matrix6d::Zero();  // k, world-aligned
    spatial::Matrix6d damping = spatial::Matrix6d::Zero();    // d, world-aligned

    [[nodiscard]] spatial::Vector6d applied(const spatial::Vector6d& start_rate, const spatial::Vector6d& solved_rate,
                                            double h) const;
};

// `rotation` turns the payload's body axes to the world's; mass and inertia (body axes, about its com) are the
// payload's.
[[nodiscard]] WeldForce weld_force(const WeldAttachment& attachment, const Eigen::Matrix3d& rotation, double mass,
                                   const Eigen::Matrix3d& inertia, const spatial::Vector6d& error,
                                   const spatial::Vector6d& rate);

struct PayloadOutput {
    Eigen::Index body = 0;
    Eigen::Index carrier = -1;  // -1 once released
    bool attached = false;
    // Attachment on the payload, world, N, as the step applied it (WeldForce; at the step's start in a held step and on
    // the second-order tier); zero when released.
    Eigen::Vector3d force = Eigen::Vector3d::Zero();
};

}  // namespace mechsim::engine
