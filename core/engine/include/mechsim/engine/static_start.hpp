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
// The iteration (briefs M4-E11d, M4-E11f). Each iterate is one backward Euler step from rest with the dampers dropped
// and a pseudo step s on the static tangent, (H + s^2 K_t) w = s r(q) on the directions the active rows leave free,
// dq = s w: Newton on K_t dq = r regularised by H / s^2. The tangent K_t = -dr/dq at v = 0 is the provider's exact K
// plus K_g = D - K, the part K lacks (gravity's and the loaded elements' geometric stiffness: a pendulum's m g L / 2,
// a hung payload's m g d), column i of D = (r(q (-) d e_i) - r(q (+) d e_i)) / (2 d), q (+) d e_i the engine's own
// `integrate_positions` of the unit velocity e_i over d (on a quaternion joint the exponential map of a unit body
// rate), fixed order, 2 n residual evaluations per tangent; d = cbrt(2^-52) = 6.06e-6 in m or rad for both kinds
// (the central difference's error d^2 |r'''| / 6 + eps |r| / d is least at d = (3 eps)^(1/3) L for a residual
// varying over L, and L is 1 m or 1 rad here: gravity, springs and the rope's geometry vary over metres and radians;
// the tangent's relative error is then about d^2 / L^2 = 4e-11, which costs Newton nothing). The tangent is
// refreshed at every accepted iterate (2 n + 1 evaluations) and reused by a rejected one (1 evaluation).
//
// Neutrality in the constrained tangent (brief M4-E11f), per iterate:
// (a) Noise. nu = max |D_ij - D_ji| over the pairs whose true tangent is symmetric (every coordinate but a Free or
//     Spherical joint's body-frame rotation, whose term in the net force is not symmetric away from equilibrium, and a
//     carrying member's segments and roller, which depend one way on the carriage), floored at eps F / d (one unit of
//     round-off of the larger scale F over d). Measured, not assumed: an exact potential gives D_ij = D_ji, so their
//     difference is the difference's own error. T is K_t with every entry |T_ij| <= nu set to zero (an entry the
//     difference cannot tell from zero; the tangent only steers the iteration, the fixed point is r's)). Measured on
//     G16 at the rated load: nu = 2.6e-5 N/m, the round-off of the rope segments' 2.86e6 N/m entries (9e-12 of them).
//     One nu thresholds entries of three kinds (N/m, N m/rad, N/rad = N m/m), each read at 1 m or 1 rad of lever (the
//     difference step's own reading, d in m or rad). Not per kind: Z mixes coordinates of both kinds wherever a loop
//     row couples them, so K_r's singular values carry no single unit and a per-kind nu would need K_r scaled by a
//     length per kind (a design choice, not a few lines). The limit: a real stiffness at or below nu (of any kind) is
//     taken as zero. The softest real stiffness on the gantry is the hook's gravity term, about 0.05 N m/rad, three
//     orders above nu; a soft direction frozen as neutral is unloaded by definition (its residual within 1e-9 of its
//     scale F), so it is left at most 1e-9 F / k from its static position (k its true stiffness), never refused.
// (b) Rows. J stacks the enabled loop rows and the unilateral rows the provider's constraint solve takes as active at
//     the iterate (a limit or lock row with a positive impulse on the system H + s^2 (K + sym(K_g)^+), or a bilateral
//     lock), each with its target (a limit's s w_k = -max(gap, 0) / s, else 0).
// (c) Blocks. The strongly connected sets of the dependency graph (row i depends on column j where T_ij or H_ij is
//     non-zero; the coordinates of one row of J depend on each other), Tarjan's algorithm over the indices in order,
//     solved in its completion order, every block after the blocks it depends on: a block's right-hand side takes the
//     steps already found, (H + s^2 T)_{B,A} w_A, and no block sees the steps of the blocks that depend on it
//     (block-triangular: exact for a one-way coupling, where the member's block depends on the carriage's and not the
//     reverse). A block whose free residual (below) is within `static_start_target` on every coordinate, with no
//     target and no step driving it, takes no step at all (exactly: it is already static to the solve's own target,
//     and round-off elsewhere does not reach it); its residual is reported as it is.
// (d) Reduce. Per block, Z spans null(J_b): a coordinate in no row is its own column of the identity, and the
//     coordinates in the rows take the trailing m - rank columns of Q in the column-pivoted Householder QR of their
//     part of J_b^T (rank tolerance eps max(m, rows) |R_11|, Eigen's ColPivHouseholderQR); the particular step
//     w_p = J_b^+ c is the minimum-norm solution of the targets (complete orthogonal decomposition). K_r = Z^T T Z,
//     r_r = Z^T r, the free residual Z r_r (the part no constraint force absorbs).
// (e) Neutral. A reduced direction u is neutral when no motion changes the force along it, u^T K_r = 0: the left
//     singular vectors of K_r with sigma <= nu, from the SVD of K_r itself (Eigen's JacobiSVD, two-sided Jacobi with
//     its default column-pivoted QR preconditioner, ComputeFullU, sigma descending; deterministic: fixed sweep order,
//     no threads), which resolves sigma to about eps |K_r|. The eigen-decomposition of K_r K_r^T of brief M4-E11f
//     resolved it only to sqrt(eps) |K_r| (1.8e-3 N/m on a G16 belt block, brief M4-E11g, above nu): a direction whose true
//     stiffness lies between nu and that could be called neutral. For a symmetric K_r these
//     are its eigenvectors with |lambda| <= nu (the review's rule); a one-way coupling makes K_r unsymmetric (a
//     member's row sees the carriage, the carriage's row is zero), and there the symmetric part's eigenvalue along the
//     carriage is -c^2 / (4 k), not zero, while the left null vector is the carriage itself: the test is the singular
//     value. A coordinate whose row of T is zero, in no row of J, with its residual within the tolerance, is such a
//     direction on its own axis and is taken out before the blocks are formed (it ends == its start). The neutral
//     subspace N (k directions) is unloaded when Z N N^T r_r is within the tolerance on every coordinate (its kind's
//     scale): it takes a zero step. Otherwise the loaded direction l = N N^T r_r / |N^T r_r| (one direction: the
//     residual's projection, independent of N's basis) keeps the regularised step (H / s^2 alone holds it: a free body
//     under gravity falls until a limit row catches it, or the solve reaches the cap and is the "unsupported" error
//     naming the coordinate with the largest share of l), and the k - 1 directions of N orthogonal to l take a zero
//     step. A direction neutral at one iterate and loaded at a later one (a residual that arises through another
//     coordinate's motion) is solved there, not refused.
// (f) Step. W = Z P, P the non-neutral left singular vectors and l when loaded. The descent matrix is
//     W^T H W + s^2 (W^T T W - C), C the negative part of sym(W^T K_g W) below -nu (eigenvalues and vectors), so a
//     direction of negative curvature (above a pendulum's horizontal, the free joint's body-frame term, a member in
//     compression) is left to H / s^2; the system is unsymmetric where T is (a one-way coupling enters as it is: the
//     carriage's row has no member entry, so no force is manufactured on it), and its symmetric part
//     W^T H W + s^2 (W^T sym(T) W - C) is positive definite, so it is regular. w = w_p + W y. Removing C and the
//     neutral directions does not move the fixed point: dq = 0 exactly when W^T r = 0 with the targets met, and the
//     unloaded neutral component is within the tolerance by its definition, so the fixed point is r + J^T lambda = 0
//     to the tolerance. dq = s w satisfies J dq = s c to first order; `project_positions` (Gauss-Newton, minimum norm)
//     restores the loop closures at second order before the next evaluation.
// (g) Balance. b = (H w + s^2 (T w - W C y)) / s, plus the unloaded neutral residual (so the residual measured below is
//     the whole force left), with b^T dq = s w^T S w > 0 along the step; an idle block reports its free residual.
// Determinism: the blocks, Z and the decompositions are fixed functions of the matrices in a fixed order (one platform
// repeats bit for bit, ENG-023). A sign or ordering ambiguity in an eigenvector or a null basis does not change the
// step: w = w_p + W (W^T S W)^{-1} W^T (s r - S w_p) is unchanged by W -> W R for any invertible R, the projectors
// N N^T and l l^T are unchanged by a sign flip or a rotation inside a degenerate eigenspace, and C = sum lambda v v^T
// is unchanged by v -> -v; only round-off differs. Across platforms (brief M4-E11g): nu is itself round-off, so the
// entries zeroed in T, the blocks and the neutral count can differ, and a static start agrees within the solve's
// tolerance (the recorded state within 1e-9 of scale), not bit for bit. A coordinate ends == its start exactly only
// when no step reaches it at all: set aside before the blocks (its row of D zero to nu, nothing in J, its residual
// within the tolerance) or in a block that takes no step (free residual within 1e-13 of the scale, undriven). Both
// decisions are platform-independent where the quantities compared are exactly zero (a residual and a row of D that
// no arithmetic connects to the other coordinates, as on G16's undriven axes); the idle test also has margin where
// they are round-off (about eps F against the 1e-13 F target), the set-aside test does not (a round-off entry of D
// against nu, itself the largest measured round-off), and a coordinate set aside on one platform may join a block on
// another. A neutral direction inside a block that does step takes a zero step only up to the basis' round-off (a few
// eps |dq| along it, whichever basis represents it), so == is not promised there on any platform.
//
// s adapts, deterministically: an iterate is accepted when it lowers
// the potential energy by the trapezoid rule along the step, dV = -(1/2)(b(q) + b(q'))^T dq < 0 (the line search); then
// s goes to its cap `static_start_max_step` when the accepted step and the new iterate both dropped no negative
// curvature beyond `static_start_curvature_ratio` of sym(W^T K_g W)'s largest eigenvalue (Newton: H / s^2 is then 1e-6
// H), else doubles; a rejected one keeps q and quarters s. s starts at `static_start_initial_step`, so the first
// iterates of a coordinate in negative curvature move it by a fraction of its error and a large angle settles into its
// own basin. The rope taut set, contact set and lock rows are read afresh from each iterate's q. No time enters: t
// stays the start time.
//
// Ropes (brief M9-P1). A segment that hangs less than d past its rest length is slack at one end of the difference and
// taut at the other: column i of D is then no tangent, D_ij - D_ji is of the order of the segment's stiffness (1e4 to
// 4e5 N/m on eight segments of 4.5e6 N/m that stretch by 3.2e-6 m under the load), nu with it, (a) sets the machine's
// real stiffnesses below that to zero and the solve wanders. A solve that ends without a static state is therefore made
// once more with the taut set of each iterate held through its own differences (the set that a step's solve holds,
// rope.hpp): D is then the tangent of the segments taut at that iterate, and the set is read afresh at the next. Only
// then, so a start that the first solve finds is the same to the bit; a second failure is the error reported.
//
// Stopping. The residual is measured per coordinate kind: |b_i| over the scale of its kind, the
// largest applied generalized force max(|f_i(q0, 0)|, |c_i(q0, 0)|) at the start pose among the translational
// coordinates (N) for a translational one, among the rotational ones (N m) for a rotational one (Planar: x, y
// translational, theta rotational; Free: the angular three rotational). A kind on which nothing acts takes the other
// kind's scale (read per metre of lever: 1 N m per N) when its gravity scale below is 0; under gravity it takes its own
// floor (b); nothing acting on either kind means the start pose is static (no solve). Gravity scales (brief M5-E17b): per body b, W_b = |g| sum_k m_k and M_b = |g| sum_k m_k |c_k - p_b| over
// the bodies k of b's subtree (c_k the mass centre, p_b b's origin, through which a revolute axis passes and about
// which a spherical, free or planar joint turns); the kind's gravity scale is the largest W_b over the bodies with a
// translational coordinate (W, N) and the largest M_b over those with a rotational one (M, N m). Each bounds every
// gravity load of its kind: coordinate i's generalized gravity force is sum_k m_k g . J_i(c_k) over its subtree,
// J_i(c_k) the velocity of c_k per unit velocity i, of norm at most 1 per unit translation and |c_k - p_b| per unit
// rotation about an axis through p_b. The evaluated force is that sum formed through a chain of transforms, each
// rounding at a few eps of the magnitudes summed: its round-off is c eps W or c eps M, c a few to a few hundred.
// (a) Nothing acts on a kind when its largest applied force is at most `static_start_round_off` eps (2.2e-12) of its
//     gravity scale: an exact equilibrium (gravity balanced in exact arithmetic, the arm hanging plumb without a
//     payload) evaluates to round-off, and measured against that round-off no solve converges (the relative residual
//     stays of order 1); now it is static at once when both kinds are, with no solve, the state unchanged. A real
//     load below 2.2e-12 of the gravity scale is left: its static offset is at most that over its stiffness.
// (b) Each kind's scale is floored at `static_start_gravity_floor` (1e-4) of its gravity scale, so a residual at the
//     evaluation's round-off, c eps W <= 450 eps W, is inside the tolerance (c eps / 1e-4 <= 1e-9) and a small real
//     load converges (exit (ii)) instead of meeting round-off it cannot reduce. A loaded start whose applied forces
//     exceed 1e-4 of the gravity scale in each kind keeps its scale, so its solve runs bit for bit as before (the
//     gantry's: the largest applied force or torque of each kind is many orders above it).
// Limits of (a) and (b), stated, not closed (round 8 stage review of brief M5-E17b, F1 and F2): (a) is per kind, so a
// real load up to 2.2e-12 of the kind's largest gravity scale is taken for none and left unsolved, its offset at most
// that over its stiffness (2e-9 N m on a 1 g rod hung from a 100 kg one); a per-coordinate test would remove it (a
// later brief). The two constants leave a band: an evaluation round-off c eps between 450 eps and 1e4 eps of the
// gravity scale is zeroed by (a) but lies outside the tolerance against (b)'s floor (c eps / 1e-4 > 1e-9), so in a
// start where the other kind is loaded (no early return) such a kind could still fail the solve; none is measured (the
// plumb rod's round-off is 0.55 eps M). A floor of 2.3e-3, or a limit of 450 eps, would close it.
// Without gravity W = M = 0: the exact-zero test and no floor, as before. The solve stops (i) at `static_start_target`,
// (ii) once the smallest residual is inside `static_start_tolerance` (the spec tolerance, ENG-054), when it has not
// halved over `static_start_stall_window` consecutive solves counted from that entry (stagnation: the round-off floor;
// Newton halves it every solve until the floor, and a linear contraction slower than 2^(-1/4) = 0.84 per solve inside
// the tolerance also ends here, inside the tolerance), (iii) at `static_start_iteration_cap` solves, or (iv) when s
// falls below `static_start_min_step`; the state returned is the iterate with the smallest residual seen. Determinism:
// one platform repeats bit for bit (ENG-023); across platforms only (ii) compares residuals at round-off, and either
// outcome is within the floor's effect, inside the tolerance. Measured exits: the ENG-054 row. A residual still above
// the tolerance at the exit is a SolverNonConvergenceError, the state unchanged (invariant 7): "unsupported", naming
// the coordinate, what acts on it and its tangent stiffness, when the worst coordinate lies on a loaded neutral
// direction l (the coordinate named is the one with the largest share of it, the stiffness printed l^T D l) that is one as
// measured too, l^T D l at most the residual per metre or radian (brief M9-P1: a stiffer one would balance what is left
// within 1 m or 1 rad, so a nu that is no noise called it neutral), or its T(i, i) is at most the
// tolerance times the scale per metre or radian (no stiffness holds it: a free body under gravity keeps lowering its
// energy at a constant residual and reaches the cap, an error in a bounded number of solves, not a fall and not a
// hang), else "did not converge" with the largest residual, its coordinate and its scale. At the converged point a
// coordinate whose limit row is active is set to its bound exactly (the iterate lands there within round-off; a
// criterion reading "at least the bound" must see the bound itself). Timing: a run's first step is held
// (`MultibodyProvider::hold`) and the solve runs at the second step's start, when the first control tick's drives
// exist.
struct StaticStartResult {
    int iterations = 0;                 // solves taken (0: nothing loaded, the start pose is the static state)
    double largest_change = 0.0;        // largest coordinate change, start pose to static state, m or rad
    Eigen::Index coordinate = -1;       // its velocity index (-1 when nothing moved)
    double residual = 0.0;              // |b_i| of the coordinate with the largest relative residual, N or N m
    double relative_residual = 0.0;     // max |b_i| / scale of its kind at the static state
    double force_scale = 0.0;           // translational coordinates' scale, N (see Stopping)
    double torque_scale = 0.0;          // rotational coordinates' scale, N m (see Stopping)
    double weight_scale = 0.0;          // the translational kind's gravity scale W, N (see Stopping)
    double moment_scale = 0.0;          // the rotational kind's gravity scale M, N m (see Stopping)
    std::vector<double> residuals;      // max |b_i| / scale after each solve, in order
    std::vector<Eigen::Index> neutral;  // coordinates that are an unloaded neutral direction alone at the static state
    int neutral_directions = 0;         // unloaded neutral directions at the static state (zero step along each)
    double noise = 0.0;                 // the measured difference noise at the start pose (see Neutrality)
    int evaluations = 0;                // residual evaluations, tangents included
    bool stalled = false;               // the exit was stagnation inside the tolerance (ii), not the target (i)
};

inline constexpr int static_start_iteration_cap = 400;
inline constexpr double static_start_tolerance = 1e-9;
inline constexpr double static_start_target = 1e-13;
inline constexpr double static_start_initial_step = 1e-1;  // s
inline constexpr double static_start_max_step = 1e3;       // s
inline constexpr double static_start_min_step = 1e-6;      // s
inline constexpr int static_start_stall_window = 4;
inline constexpr double static_start_round_off = 1e4;       // eps multiples of the gravity scale: nothing acts
inline constexpr double static_start_gravity_floor = 1e-4;  // the residual scale's floor, of the gravity scale
inline constexpr double static_start_curvature_ratio = 1e-2;
inline constexpr double static_start_difference_step = 6.0554544523933395e-6;  // cbrt(2^-52), m or rad

}  // namespace mechsim::engine
