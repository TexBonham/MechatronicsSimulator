#pragma once

#include <Eigen/Core>
#include <vector>

namespace mechsim::engine {

// Static start (ENG-054, round 5 ruling 87, brief M4-E11).
//
// The rule. At zero velocity the step's equation of motion H dv/dt = f(q, 0) - c(q, 0) leaves the generalized force
// r(q) = f(q, 0) - c(q, 0): gravity and the other bias terms, joint springs and drives about their rests, lumped
// member node springs, compliant transmissions at their zero-speed gain n (s_w = 0: the efficiency loss is a
// Coulomb-like torque that vanishes at zero speed, so the static state carries none), ropes by their length (a
// segment is taut exactly when its length is at or above rest, ENG-047's end-state rule), contact and payload welds
// as their springs, carried joints' static loads, and the pending inputs (tau, body wrenches, shaft torques). Every
// damper, joint friction and the regularised friction's creep are terms in v or in D: zero at v = 0, left out. The
// static state is the q at which r(q) is balanced by the loop constraints, joint limits and self-locking rows
// (J^T lambda, lambda >= 0 on the unilateral rows), with v = 0.
//
// The iteration (brief M4-E11d). Each iterate is one backward Euler step from rest with the dampers dropped and a
// pseudo step s on the static tangent: (H + s^2 K_h) w = s r(q), the provider's own constraint solve on w (loop rows
// J w = 0, limits s_k w_k >= -gap / s, locks), dq = s w, i.e. (H / s^2 + K_h) dq = r + J^T Lambda / s: Newton on
// K_t dq = r regularised by H / s^2. The tangent K_t = -dr/dq at v = 0 is K (the provider's springs, members,
// transmissions, ropes, contact and welds, exact) plus K_g, the part K lacks (gravity's and the loaded elements'
// geometric stiffness: a pendulum's m g L / 2, a hung payload's m g d), taken by central differences:
// K_g = sym(D) - K, column i of D = (r(q (-) d e_i) - r(q (+) d e_i)) / (2 d), q (+) d e_i the engine's own
// `integrate_positions` of the unit velocity e_i over d (on a quaternion joint the exponential map of a unit body
// rate), fixed order, 2 n residual evaluations per tangent; d = cbrt(2^-52) = 6.06e-6 in m or rad for both kinds
// (the central difference's error d^2 |r'''| / 6 + eps |r| / d is least at d = (3 eps)^(1/3) L for a residual
// varying over L, and L is 1 m or 1 rad here: gravity, springs and the rope's geometry vary over metres and radians;
// the tangent's relative error is then about d^2 / L^2 = 4e-11, which costs Newton nothing). K_h = K + the
// non-negative part of K_g (its eigenvalues below zero set to zero): a direction of negative curvature (above a
// pendulum's horizontal, or the free joint's body-frame term proportional to the net force, which vanishes at the
// static state) is left to H / s^2, a gradient step, and H + s^2 K_h is always positive definite. The tangent is
// refreshed at every accepted iterate (2 n + 1 evaluations) and reused by a rejected one (1 evaluation). The
// regularisation does not move the converged point: dq = 0 exactly when the balanced residual
// b = (H + s^2 K_h) w / s = r + J^T Lambda / s is zero, for every s and every matrix, so the fixed point is
// r + J^T lambda = 0. s adapts, deterministically: an iterate is accepted when it lowers the potential energy by the
// trapezoid rule along the step, dV = -(1/2)(b(q) + b(q'))^T dq < 0 (the line search); then s goes to its cap
// `static_start_max_step` when the accepted step and the new iterate both dropped no negative curvature beyond
// `static_start_curvature_ratio` of K_g's largest eigenvalue (Newton: H / s^2 is then 1e-6 H, a linear term
// J / (s^2 k) per solve; the free joint's body-frame term is about the net force, so for a load hung at d it falls
// below 1e-2 of m g d once the residual is below about 1e-2 d / 1 m of the scale), else doubles; a rejected one keeps q
// and quarters s. s starts at `static_start_initial_step`, so the first iterates of a coordinate in negative curvature
// move it by a fraction of its error and a large angle settles into its own basin. The limit rows carry the bound to
// the iterate (s_k dq_k >= -gap); the rope taut set, contact set and lock rows are read afresh from each iterate's q.
// No time enters: t stays the start time, and two calls on the same model and state give bit-identical results
// (ENG-023).
//
// Stopping. The residual is measured per coordinate kind: |b_i| over the scale of its kind, the largest applied
// generalized force max(|f_i(q0, 0)|, |c_i(q0, 0)|) at the start pose among the translational coordinates (N) for a
// translational one, among the rotational ones (N m) for a rotational one (Planar: x, y translational, theta
// rotational; Free: the angular three rotational). A kind on which nothing acts takes the other kind's scale (read
// per metre of lever: 1 N m per N); nothing acting on either kind means the start pose is static (no solve). The
// solve stops (i) at `static_start_target`, (ii) once the smallest residual is inside `static_start_tolerance` (the
// spec tolerance, ENG-054), when it has not halved over `static_start_stall_window` consecutive solves counted from
// that entry (stagnation: the round-off floor; Newton halves it every solve until the floor, and a linear
// contraction slower than 2^(-1/4) = 0.84 per solve inside the tolerance also ends here, inside the tolerance),
// (iii) at `static_start_iteration_cap` solves, or (iv) when s falls below `static_start_min_step`; the state
// returned is the iterate with the smallest residual seen. Determinism: one platform repeats bit for bit (ENG-023);
// across platforms only (ii) compares residuals at round-off, and either outcome is within the floor's effect,
// inside the tolerance. Measured exits: the ENG-054 row. A residual still above the tolerance at the exit is a
// SolverNonConvergenceError, the state unchanged (invariant 7): "unsupported", naming the coordinate, what acts on it
// and its tangent stiffness, when K_t(i, i) is at most the tolerance times the scale per metre or radian (no
// stiffness holds it: a free body under gravity keeps lowering its energy at a constant residual and reaches the cap,
// an error in a bounded number of solves, not a fall and not a hang), else "did not converge" with the largest
// residual, its coordinate and its scale. At the converged point a coordinate whose limit row is active is set to its
// bound exactly (the iterate lands there within round-off; a criterion reading "at least the bound" must see the
// bound itself).
// Brief M4-E11e. K_g is symmetrised over its two-way couplings only: a one-way pair (one entry within the
// difference noise 64 eps F / d, F the larger scale; the other not) is left out of both rows, so a carried load's
// dependence on the carriage's position manufactures no force on the carriage. K_g's eigenvalues within the noise or
// negative are set to zero (the clamp is on K_g: on K_t the free joint's body-frame term passes and a hung payload
// did not converge). Set aside: a Revolute or Prismatic coordinate with no joint spring, no drive, whose body no
// loop constraint names, with no residual at the start pose and no K coupling outside the set (a belt to an
// undriven shaft keeps both in it) leaves the system for the whole solve and ends == its start
// (`StaticStartResult::frozen`); its residual rising above the tolerance later is an error naming it.
// Timing: a run's first step is held (`MultibodyProvider::hold`) and the solve runs at the second step's start, when
// the first control tick's drives exist.
struct StaticStartResult {
    int iterations = 0;                // solves taken (0: nothing loaded, the start pose is the static state)
    double largest_change = 0.0;       // largest coordinate change, start pose to static state, m or rad
    Eigen::Index coordinate = -1;      // its velocity index (-1 when nothing moved)
    double residual = 0.0;             // |b_i| of the coordinate with the largest relative residual, N or N m
    double relative_residual = 0.0;    // max |b_i| / scale of its kind at the static state
    double force_scale = 0.0;          // translational coordinates' scale, N (see Stopping)
    double torque_scale = 0.0;         // rotational coordinates' scale, N m (see Stopping)
    std::vector<double> residuals;     // max |b_i| / scale after each solve, in order
    std::vector<Eigen::Index> frozen;  // velocity indices set aside as free of force; each ends == its start
    bool stalled = false;              // the exit was stagnation inside the tolerance (ii), not the target (i)
};

inline constexpr int static_start_iteration_cap = 400;
inline constexpr double static_start_tolerance = 1e-9;
inline constexpr double static_start_target = 1e-13;
inline constexpr double static_start_initial_step = 1e-1;  // s
inline constexpr double static_start_max_step = 1e3;       // s
inline constexpr double static_start_min_step = 1e-6;      // s
inline constexpr int static_start_stall_window = 4;
inline constexpr double static_start_curvature_ratio = 1e-2;
inline constexpr double static_start_noise_factor = 64.0;
inline constexpr double static_start_difference_step = 6.0554544523933395e-6;  // cbrt(2^-52), m or rad

}  // namespace mechsim::engine
