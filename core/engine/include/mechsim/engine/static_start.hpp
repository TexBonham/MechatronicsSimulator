#pragma once

#include <Eigen/Core>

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
// The iteration. Each iterate is one backward Euler step from rest with the dampers dropped and a pseudo step s:
// (H + s^2 K) w = s r(q), the provider's own constraint solve on w (loop rows J w = 0, limits s_k w_k >= -gap / s,
// locks), dq = s w. Multiplying out, (H / s^2 + K) dq = r + J^T Lambda / s: Newton on K dq = r regularised by H / s^2,
// which is what gives the iteration grip where K has none (a pendulum's gravity stiffness, a payload's tilt, a body
// whose only support is a geometric term K leaves out). The regularisation does not move the converged point: dq = 0
// exactly when the balanced residual b = (H + s^2 K) w / s = r + J^T Lambda / s is zero, for every s > 0, so the
// fixed point is r + J^T lambda = 0 whatever s was on the way. Per mode with exact stiffness k and mass m the error
// shrinks by m / (m + s^2 k) per iterate (Newton as s grows); a mode K misses with true stiffness k_g shrinks by
// 1 - s^2 k_g / m, which converges for s^2 k_g / m < 2. s therefore adapts, deterministically: an iterate is
// accepted when it lowers the potential energy, by the trapezoid rule along the step dV = -(1/2)(b(q) + b(q'))^T dq
// < 0 (b at both ends with the same s; exact for a linear force, where it reads (1/2) k (e'^2 - e^2), so it accepts
// exactly the contracting steps), and then s doubles (to at most `static_start_max_step`); a rejected one keeps q and
// quarters s. Energy, not the residual's size, is the measure because the residual is not monotone on the way to a
// minimum (a rod falling from 0.3 rad passes the horizontal, where gravity's torque peaks). s starts small
// (`static_start_initial_step`), so the first iterates move each coordinate K misses by a fraction of its error and a
// large angle settles into its own basin (a pendulum ends below its pivot, not turned over). The limit rows carry the
// bound to the iterate (s_k dq_k >= -gap); the rope taut set, contact set and lock rows are read afresh from each
// iterate's q. No time enters: t stays the start time, and two calls on the same model and state give bit-identical
// results (ENG-023).
//
// Stopping. The residual is measured per coordinate kind: |b_i| over the scale of its kind, the largest applied
// generalized force max(|f_i(q0, 0)|, |c_i(q0, 0)|) at the start pose among the translational coordinates (N) for a
// translational one, among the rotational ones (N m) for a rotational one (Planar: x, y translational, theta
// rotational; Free: the angular three rotational). A kind on which nothing acts takes the other kind's scale (read
// per metre of lever: 1 N m per N); nothing acting on either kind means the start pose is static (no solve). Reaching
// `static_start_tolerance` (the spec tolerance, ENG-054) is necessary, not sufficient: the solve goes on while the
// residual keeps falling and stops (i) at `static_start_target`, (ii) when, inside the tolerance, the best residual
// has not halved over `static_start_stall_window` consecutive solves (stagnation: the round-off floor the arithmetic
// gives), (iii) at `static_start_iteration_cap` solves, or (iv) when s falls below `static_start_min_step`. A window
// rather than a single iterate because a coordinate K misses converges linearly (factor 1 - s^2 k_g / m, which the
// adaptive s cycles through; a pendulum's accepted iterates can shrink the residual by less than 2 each well above
// the floor), while Newton on the coordinates K holds reaches the floor in a few solves. Determinism: every test is
// on values of one platform's arithmetic, so a run repeats bit for bit (ENG-023); across platforms only (ii) compares
// residuals at round-off, and its outcome changes the exit state by at most the floor's effect (residual over
// stiffness), within the tolerance either way; (i) ends the solve before (ii) wherever the floor is below 1e-13.
// Measured exits (brief M4-E11c): pendulum rod from 0.3 rad, G3 and G16 at the start pose (the ENG-054 row). A
// residual still above the tolerance at the exit is a SolverNonConvergenceError, the state unchanged (invariant 7):
// "unsupported" naming the coordinate and what acts on it when its residual is at least half its first iterate's (a
// free body under gravity keeps lowering its energy at a constant residual, so it reaches the cap: an error raised in
// a bounded number of solves, not a fall and not a hang), else "did not converge" with the largest residual, its
// coordinate and its scale. At the converged point a coordinate whose limit row is active is set to its bound exactly
// (the iterate lands there within round-off; a criterion reading "at least the bound" must see the bound itself).
// Timing: a run's first step is held (`MultibodyProvider::hold`) and the solve runs at the second step's start, when
// the first control tick's drives exist.
struct StaticStartResult {
    int iterations = 0;              // solves taken (0: nothing loaded, the start pose is the static state)
    double largest_change = 0.0;     // largest coordinate change, start pose to static state, m or rad
    Eigen::Index coordinate = -1;    // its velocity index (-1 when nothing moved)
    double residual = 0.0;           // |b_i| of the coordinate with the largest relative residual, N or N m
    double relative_residual = 0.0;  // max |b_i| / scale of its kind at the static state
    double force_scale = 0.0;        // translational coordinates' scale, N (see Stopping)
    double torque_scale = 0.0;       // rotational coordinates' scale, N m (see Stopping)
    bool stalled = false;            // the exit was stagnation inside the tolerance (ii), not the target (i)
};

inline constexpr int static_start_iteration_cap = 400;
inline constexpr double static_start_tolerance = 1e-9;
inline constexpr double static_start_target = 1e-13;
inline constexpr double static_start_initial_step = 1e-2;  // s
inline constexpr double static_start_max_step = 1e3;       // s
inline constexpr double static_start_min_step = 1e-6;      // s
inline constexpr int static_start_stall_window = 8;

}  // namespace mechsim::engine
