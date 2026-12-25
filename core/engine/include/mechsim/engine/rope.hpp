#pragma once

#include <Eigen/Core>
#include <limits>
#include <vector>

namespace mechsim::engine {

struct MultibodyModel;

// Rope as a lumped chain (ENG-047, PHY-004, ADR 0016 option A).
//
// State. N segments of rest length l = rest_length / N; N - 1 interior nodes, each a point mass mass_per_length * l
// on its own Translation joint to the world (3 DOF, no rotation: a point mass has no use for one, and the nodes
// stay ordinary bodies, so H, constraints, outputs and the integrator need nothing rope-specific). The two end
// half-masses mass_per_length * l / 2 are added to from_body and to_body at their attach points (the world takes
// none), so the rope mass is conserved.
//
// Segment force. d the segment length, n the unit vector from its upper end a (towards from_body) to its lower end b:
//   T = (EA / l)(d - l) + (damping / l) d_dot when d > l and that sum is positive; else T = 0 (slack),
// T n on a and -T n on b. This law is what RopeOutput publishes at the end state; within a step a segment pulls by the
// taut set below. Implicit treatment (ADR 0013): a segment taut by the law at the step's start adds
// J^T (k n n^T + (T / d)(I - n n^T)) J to K and J^T (c n n^T) J to D, J = J_b - J_a the relative point Jacobian; the
// geometric term (T / d) carries the transverse chain modes.
//
// Taut set (brief M3-E8, ruling 87). A segment's state within a step is consistent with the step's end state: it is
// taut exactly when its end-of-step length is at or above its rest length (equality taut, so a rope at its rest length
// holds its load from the first step). A segment in the step's set pulls
//   - with the law's T, spring and damper, terms as above, when the law is taut at the step's start (d > l, T > 0);
//   - else (it goes taut within the step, or is past rest length while its damper reads slack) with its spring alone,
//     k (d - l) from rest length, affine (negative while it starts short of rest length, so its end force is k times
//     its end stretch: a segment that ends the step just past rest length carries a small force, not the accumulated
//     fall), adding k n n^T, plus (k (d - l) / d)(I - n n^T) when d > l, to K and nothing to D: the damper acts only
//     in steps that start taut. A segment struck at speed v publishes the law's c v at the step's end; the next step
//     applies it.
// MultibodyProvider::step solves with the set read from the start-of-step lengths, reads the set from the end-of-step
// lengths, and re-solves from the same start with that set until two agree (every inconsistent segment flips at once,
// rope and segment order: deterministic) or a set comes back (A set that comes back, below). The cap is
// MultibodyConfig::iteration_cap solves (ENG-025, 50); a set still changing at the cap, none having come back, throws
// SolverNonConvergenceError and leaves the state as it was. A rope that stays taut agrees at the first solve, which is
// the start-of-step rule's step bit for bit. The top attachment's torque reads the top segment's start-of-step
// direction and the swing rate, not the set, so slack or taut it acts as before; a rest length
// set mid-run applies from the next step and the set is judged against it, so a winch needs no special case.
// Convergence. One segment, along its line, mass m, start stretch e0 = d - l, speed v0, free acceleration g: the slack
// solve ends at e_S = e0 + h (v0 + h g); taut with the spring alone (e0 < 0), at e_T = m e_S / (m + h^2 k), the sign of
// e_S; taut with the damper (e0 > 0), at e_T = (m e_S + h c e0) / (m + h c + h^2 k), at or above 0 whenever e_S is, and
// below 0 only if e_S is. Either way the second solve agrees: at most two. (A damper on a segment starting slack would
// give e_T < 0 <= e_S when m e_S < -h c e0, a two-cycle; that is why it waits for a step that starts taut.) A chain
// whose segments meet at less than 90 degrees: the end stretches are e = e_free - h^2 W K e_+, W = J M^-1 J^T
// tridiagonal with positive diagonal and off-diagonal -n_i . n_(i+1) / m_node <= 0, so the set solves a linear
// complementarity problem with the M-matrix I + h^2 W K (with dampers, k + c / h for the start-taut ones); flipping
// every inconsistent segment at once (the primal-dual active set method) is monotone from the second solve and ends
// within n + 2 solves for n segments in the model (Hintermueller, Ito and Kunisch, SIAM J. Optim. 13, 2003): 10 for
// an 8 segment rope, under the cap. Bends past 90 degrees, other degrees of freedom, the exact end lengths and the
// transverse terms, which come and go with the set, are outside that proof; there a set can come back.
//
// Force in the step (brief M8-E1). The step solves (H + h D + h^2 K) dv = h (f - c) - h^2 K v_0, so a segment in the
// set, u_0 and u_1 the relative velocity of its ends (b less a, at the start configuration) at the start and as solved,
// applied to a
//   F = T n + c n n^T (u_1 - u_0) + h S u_1,
// T its start pull above, S and c its blocks in K and D, and -F to b: the start pull alone is the force one step late,
// and for a segment that starts short of its rest length a push that never acted. The top attachment applied its torque
// at the solved swing rate. A step's recorded joint reactions carry these (`rope_step_force`, one place for f, K, D and
// F). A segment can push for one step. Along n, with e0 = d - l, k = EA / l and e' = e0 + h n . u_1 the end stretch
// read along the start direction,
//   F . n = k e' + c (e' - e0) / h
// (c = 0 for a segment that does not start taut). The set is read from the true end length, at least l, and that is
// longer than l + e' by the rate u_t across n: (l + e')^2 + (h u_t)^2 >= l^2, so, while h u_t < l and l + e' > 0,
//   e' >= -s, s = l - sqrt(l^2 - (h u_t)^2), about (h u_t)^2 / (2 l),
// and the push is at most c e0 / h + (k + c / h) s: the damper's share, for a segment that starts taut and ends the
// step closing on its rest length, and the turning's, which a segment without a damper has too. Along its own line,
// u_t = 0, the push is at most c e0 / h, and none without a damper. (An end at the arm r of a body turning at omega
// leaves the straight path by up to (h omega)^2 r / 2, which adds to s.)
//
// A set that comes back (proposed, brief M9-E3). The set a pass leads to is a function of the set it solved with: every
// pass starts from the same state, and the constraint solve from zero impulses. A set met before in a step therefore
// never settles by the rule above. From the first return to the end of the step:
// 1. The segments that differ between the sets of the cycle are judged by the stretch their pull is made of,
//      e' = e0 + h n . u_1,
//    in the set above a dead band, out of it below minus that, and as they are inside it. The band is 16 units of 2^-52
//    of what e' is read from: the distances of the ends from the origin and h times their speeds. The other segments
//    stay judged by their length; one that differs in a later cycle joins the judged. Two things bring a set back. The
//    end at the arm r of a body turning at omega leaves its straight path by an arc of up to (h omega)^2 r / 2, so a
//    segment that its spring holds just past l may truly end short of it: in the set it reads slack, out of it taut,
//    and no set agrees by length. And where every segment sits at its limit, as in a rope laid at its rest length whose
//    ends fall freely, round-off decides.
// 2. From the second return the judged segments leave out the transverse term, S = k n n^T, in K and in F alike. With
//    it the matrix of the step changes with the set by more than the pulls. Without it, A the matrix without the judged
//    segments, v_f its solution without them, j_i the row of n_i . (u of segment i) in v, k and c as above, c = 0 for a
//    segment that starts slack:
//      e' = q - h^2 W F,  W = J A^-1 J^T,  F_i = (k + c / h) e'_i - (c / h) e0_i in the set, 0 out of it,
//    with one q and one W for every set. A is symmetric and positive definite, so W is positive semidefinite, a loop
//    included (A^-1 is then what is left of it along the motions the loop allows). With no damper, I + h^2 W K
//    has positive principal minors: a P-matrix, for which the linear complementarity problem has one solution, so
//    exactly one set is consistent. (A transmission with slip makes A unsymmetric; its symmetric part then has to be
//    positive definite.) With a damper at least one is. The step then sits at a stationary point of
//      (v - v_f)^T A (v - v_f) / 2 + sum of psi_i(e'_i),  psi = 0 below 0, (k + c / h) e'^2 / 2 - (c / h) e0 e' above,
//    which grows without bound and so has a lowest point. That point lies at no e'_i = 0, where the slope of psi falls
//    by (c / h) e0: one of the two directions leads down from there. Hence every segment agrees with its side of 0.
//    Two sets can be consistent when one of them ends a segment that started taut at 0 <= e' < c e0 / (c + h k), where
//    its damper pushes; judged by F >= 0 instead, the set would again be one. The one the passes meet is taken.
// 3. From the third return only the lowest judged segment that disagrees changes, in rope and segment order: Murty's
//    least-index rule (Opsearch 11, 1974), which for a P-matrix meets no set twice, so it ends within 2^n solves, n the
//    judged segments. For a damped rope that end is not proven; no counterexample was found. MultibodyConfig::
//    iteration_cap (50) would cut the proven search from 6 segments on, so a step has rope_return_cap solves of its own
//    after the first return, 4096 = 2^12: every set of 12 segments. Past it the run ends in SolverNonConvergenceError
//    with the time, the rope and the judged segments; the remedy is a smaller step, in which the arcs shrink with h^2.
// What it costs. Let a be the arcs of a segment's two ends together and x = sqrt((l + e')^2 + (h u_t)^2) - (l + e')
// what its rate u_t across n adds to its length.
//   - In the set a judged segment ends at a true length of at least l + e' - a, so short of l by at most a (and the
//     band). An end reached over turning bodies k, each a distance r_k from the last joint or point on the way, has
//     a <= sum of (h omega_k)^2 r_k / 2 when they turn about one direction; beside a loop its projection adds the
//     correction of the loop's own arcs.
//   - Out of the set it pulls nothing, though its true length may be up to l + x + a; the law's tension there acts in
//     the next step.
//   - Without the transverse term the pull keeps the direction n while the segment turns by d = atan(h u_t / (l + e')):
//     it is off the direction it ends in by 2 F sin(d / 2). The term left out is T h u_t / abs(d0).
//   - Energy. The pull works over e' and the spring stores by the true length, so a step can gain at most
//       k e'_+ (x + a) + k (x + a)^2 / 2
//     per segment, a damper and the scheme's own losses aside. In a step solved in full the transverse term takes
//     T (h u_t)^2 / abs(d0), more than the part of it in x; the part in a is any step's on a turning body.
// MultibodyOutputs::rope_returns counts the returns of a step.
//
// Attachment (round 5 ruling 14): the top segment hangs from from_body through a damped spherical joint. With
// omega_rel = P (n x (v_b - v_a) / d - omega_from), P = I - n n^T, the joint torque on the segment is
// tau = -(attachment_damping + attachment_friction / |omega_rel|) omega_rel (Coulomb friction as a damping frozen at
// the start-of-step rate, zero at zero rate: static friction is the next tier); it acts as (tau x n) / d on b,
// -(tau x n) / d at a and -tau on from_body, and adds its coefficient times A^T A to D, A the map v -> omega_rel.
// A small-swing pendulum on it decays with the logarithmic decrement of I theta'' + c theta' + g S theta = 0.
//
// Snap (ENG-034; proposed, brief M9-E3). In the first step whose applied force along a segment, F . n above, exceeds
// breaking_tension, the last segment (to to_body) is removed from the next step on; the chain stays hung from
// from_body, and the event's value is that F . n, the one the step's reactions carry. The law's tension at the step's
// end (RopeOutput) is not it: a node of a few grams whose segment goes taut at speed v ends the step with the damper's
// c v, and the next step, which stops the node, applies about its momentum over h. The second-order tier applies its
// force between a step's ends and records the start's (ENG-055), so there the start's T is judged: no segment changes
// class on that tier, so the law, damper included, acted on both sides of every state it judges, and a segment just
// gone taut, whose damper has not acted yet, does not occur. A held step (static start) records and judges the start's
// force too, at rest. Only from MultibodyConfig::rope_snap_evaluation_start (INT-031, ruling 75; counted in steps: the
// first judged step is n = ceil((start - t_0) / h - 1e-9) after load): in a step starting before it the exceedance is
// published as RopeOutput::held_tension and the load stays attached.
//
// Snatch resolution (rulings 15 and 22, ADR 0016 Consequences): the rope's fundamental with the load,
// omega_s = sqrt(EA / (rest_length M)), M the to_body mass; above omega_s h = 0.2 the first snatch peak is about
// 15 % low (implicit Euler), published as a flag the adapter records as an approximation line.
// Swing (ruling 21): the swing mode runs through K, so backward Euler removes (1 + x^2)^(-pi / atan x) of its
// amplitude per period (about pi x) and runs x^2 / 3 slow, x = omega h; published as scheme_decay = pi omega h with
// omega = sqrt(|g| / d), d the summed segment lengths.
struct Rope {
    static constexpr int default_segments = 8;                // ADR 0016
    static constexpr double snatch_resolution_limit = 0.2;    // omega_s h, round 5 ruling 15
    static constexpr double stretch_round_off = 16.0;         // units of 2^-52 (A set that comes back, 1)

    Eigen::Index from_body = -1;                                // -1 is the world
    Eigen::Vector3d from_point = Eigen::Vector3d::Zero();       // from_body frame (world for -1), m
    Eigen::Index to_body = -1;                                  // -1 is the world
    Eigen::Vector3d to_point = Eigen::Vector3d::Zero();         // to_body frame (world for -1), m
    int segments = default_segments;                            // N >= 1
    double axial_rigidity = 0.0;                                // EA, N, finite and > 0
    double damping = 0.0;                                       // axial force per strain rate, N s, finite, >= 0
    double mass_per_length = 0.0;                               // kg/m, finite and > 0
    double rest_length = 0.0;                                   // m, finite and > 0; changeable per step
    double breaking_tension = std::numeric_limits<double>::infinity();  // N, > 0; infinity never snaps
    double attachment_damping = 0.0;                            // N m s/rad, finite, >= 0
    double attachment_friction = 0.0;                           // N m, finite, >= 0
    double drag_coefficient = 0.0;                              // C_d in cross flow (ENG-053); 0 with diameter 0: none
    double diameter = 0.0;                                      // m, for drag; both > 0 or both 0
    std::vector<Eigen::Index> nodes;                            // interior node bodies, from end first (add_rope)
};

// Published per rope every step (PHY-004), at the end-of-step state: tension is the law's T there, the pull the next
// step starts from, not the force the step applied (above, Force in the step; the joints' reactions carry that one).
struct RopeOutput {
    std::vector<double> tension;  // per segment, from end first, N; the released last segment reads 0
    double max_tension = 0.0;        // N
    double load_end_tension = 0.0;   // the segment at to_body, N; 0 after a snap
    bool attached = true;            // false once the to_body attachment is released
    double rest_length = 0.0;        // current, m
    double snatch_omega_h = 0.0;     // omega_s h; 0 when to_body is the world
    bool snatch_underestimated = false;  // snatch_omega_h > Rope::snatch_resolution_limit: first snatch peak
                                         // about 15 % low
    double scheme_decay = 0.0;           // pi omega h of the swing mode (ruling 21); 0 without gravity
    // The largest applied force above breaking_tension (Snap) in a step before MultibodyConfig::
    // rope_snap_evaluation_start, since load, N: a snap held back (not released); 0 when none.
    double held_tension = 0.0;
};

// Appends the chain's nodes evenly between from_world and to_world (the attach points' world positions in the model's
// neutral configuration), moves the end half-masses onto the end bodies and registers the rope in model.ropes;
// returns its index. Throws InvalidModelError.
Eigen::Index add_rope(MultibodyModel& model, Rope rope, const Eigen::Vector3d& from_world,
                      const Eigen::Vector3d& to_world);

// One segment's state from its end points (a upper, b lower), rest length l, stiffness k = EA / l, damping c.
struct RopeSegment {
    Eigen::Vector3d direction = Eigen::Vector3d::Zero();  // a to b, unit; zero when the ends coincide
    double length = 0.0;   // d, m
    double rate = 0.0;     // d_dot, m/s
    double tension = 0.0;  // T >= 0, N
    bool taut = false;     // T > 0
};

[[nodiscard]] RopeSegment rope_segment(const Eigen::Vector3d& a, const Eigen::Vector3d& a_velocity,
                                       const Eigen::Vector3d& b, const Eigen::Vector3d& b_velocity, double rest,
                                       double stiffness, double damping);

// The force of a segment of the step's taut set on its upper end (its lower end takes the opposite): the pull at the
// step's start and its derivatives by the relative displacement and velocity of the ends (Taut set, Force in the step).
struct RopeStepForce {
    Eigen::Vector3d start = Eigen::Vector3d::Zero();      // T n, N
    Eigen::Matrix3d stiffness = Eigen::Matrix3d::Zero();  // S, N/m
    Eigen::Matrix3d axial = Eigen::Matrix3d::Zero();      // n n^T
    double damping = 0.0;                                 // c along n, N s/m; 0 for a segment that starts slack

    // F, the ends' relative velocity being start_rate at the step's start and solved_rate as the step of h solved it.
    [[nodiscard]] Eigen::Vector3d applied(const Eigen::Vector3d& start_rate, const Eigen::Vector3d& solved_rate,
                                          double h) const;
};

// rest l, stiffness k = EA / l and damping c = damping / l as rope_segment takes them. Without transverse, S is k n n^T
// alone (A set that comes back, 2).
[[nodiscard]] RopeStepForce rope_step_force(const RopeSegment& segment, double rest, double stiffness, double damping,
                                            bool transverse = true);

// Throws InvalidModelError when a rope parameter is out of range (also used for the per-step rest length).
void validate_rope_parameters(const Rope& rope, Eigen::Index index);

}  // namespace mechsim::engine
