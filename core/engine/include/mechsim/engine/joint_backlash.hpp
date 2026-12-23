#pragma once

namespace mechsim::engine {

// Joint backlash (ENG-015, round 10 brief M7-B1). A joint DOF's backlash b is the total free play, in the DOF's own
// coordinate q, between the part that drives or holds the joint (a hub, a clamp, a nut; coordinate p) and the body:
// abs(p - q) <= b / 2. The part has no mass, so whatever acts on it is the flank's force on the body, F at
// p - q = s b / 2 with s F >= 0, and 0 between the flanks.
//
// 1. A transmission whose output is the joint. Its spring-damper k, c with dead band b_t carries one force F = k d_t +
//    c d_t' to the part, and the part gives F to the body, so the two free plays lie in series on one path: n theta -
//    p - s = d_t + s_F b_t / 2 and p - q = s_F b / 2 give n theta - q - s = d_t + s_F (b_t + b) / 2. The coupling runs
//    with the one dead band b_t + b (transmission.hpp), summed once at construction.
// 2. A drive (ENG-051: rest r, stiffness K, damping D) acts on the part, whose balance is K (r - p) - D p' = F. On a
//    flank p = q + s b / 2 and p' = q', so with the lead e = r - q, s = sign(e) and the depth d = s e - b / 2
//       F = s max(0, K d - D s q')   at and beyond the flank, d >= 0 (closed, as the transmissions'),
//       F = 0                        inside the gap.
//    The max is the flank: it pushes and cannot pull. Where K d < D s q' the body runs away from a part the damper
//    holds back, and nothing passes (fix round, review finding F1; the first law let the damper pull there). The law
//    has no state of its own: once off the flank the part is taken as settled at r. A part with a coordinate of its own
//    follows with the time constant D / K, p' = K (r - p) / D, and until it has arrived the far flank meets it short of
//    r and brakes the body there. The law is therefore exact up to the separation, at the depth d_s = D abs(q') / K;
//    after it the law's body crosses unbraked and runs ahead by up to about d_s, for a time of the order D / K. That is
//    small while d_s is small against b (D / K against the flight (b + d_s) / abs(q')); ENG-015 states the size.
// 3. A torque or force input on the joint (set_generalized_forces, a load, a motor given as a torque) acts on the body
//    and stays outside the max. On a joint without a drive that is the part's balance too: K = D = 0, and the input
//    presses the part to its flank at once. An input u of the drive's own would enter the max: K (r - p) - D p' + u = F
//    gives s max(0, K d - D s q' + s u), the law with the rest r + u / K. No input carries such a feed-forward; a
//    driver that has one states it through its rest.
// 4. The joint's own spring, damping, friction and limits, gravity, contact and body wrenches act between the parent
//    and the body, not through the part: unchanged.
// Two holders on one joint (two transmissions, or a drive on a transmission's output) meet at the part, whose
// coordinate is then an unknown (inside the gap they balance each other there): refused by name.
//
// Default tier. The contact, d >= 0, is read at the step's start and K and D enter the implicit solve while it is
// closed. The max is read in the step (MultibodyProvider::step): the step is solved with the flank closed, a flank
// whose force at the step's end pulls is opened, and one that would press again is closed, until the set agrees; lowest
// DOF first, which ends for the symmetric positive definite problem of several flanks (Murty). Read at the start
// instead, the step in which the force passes zero would still pull. On the flank F is continuous in (q, q') through
// its zero, so both sides of the cut carry the same acceleration there and no step chatters between them; and with one
// flank the solve has one solution, y = max(0, (g - u) / (c + 1 / m)) of c y + u = g, u the rate without the flank.
// Energy, one DOF of mass m, x^2 = K h^2 / m, no other force: a closed step is backward Euler's on a linear
// spring-damper, which never raises m v^2 / 2 + K d^2 / 2, and scales it by exactly 1 / (1 + x^2) for D = 0. An opened
// step keeps v, and d falls (s q' > 0). The step that crosses a flank ends at the depth d = t h v, 0 < t <= 1, its
// speed v unchanged, so its spring holds K d^2 / 2 = t^2 x^2 (m v^2 / 2) no work has paid for; the next step is closed
// and for D = 0 leaves (1 + t^2 x^2) / (1 + x^2) <= 1 of the energy before the flank, whatever x: meeting a flank adds
// none. Under a constant load F along the approach the same step leaves at most F d x^2 / (1 + x^2) more, below the
// load's work over the overshoot d <= h v (first order in h). In the gap the body is in free flight: under a constant
// acceleration a the scheme loses m a^2 h^2 / 2 per step and nothing without one.
// Second-order tier: each flank is a unilateral row (multibody_provider.cpp, push_drive_rows), y >= 0 being the max,
// with K and D when the step starts at d >= 0 and K alone when it reaches the flank within the step, first order and
// L-stable, its set read from the step's end; the flight across the gap is the smooth step. A transmission with a dead
// band, its own or its output joint's, is refused there (unilateral_elements): the tier carries its spring-damper as a
// smooth force whose contact is read at the step's evaluation points, and a one-sided spring in the trapezoid stage
// gains energy (ADR 0017's contact finding).
struct DriveFlank {
    double side = 0.0;   // s, the direction the flank pushes the body: +1 or -1; 0 in the gap
    double depth = 0.0;  // d >= 0, m or rad; 0 in the gap
};

// lead: r - q, m or rad; backlash > 0.
[[nodiscard]] DriveFlank drive_flank(double lead, double backlash);

// s K d - D q', the flank's spring-damper before the max (0 in the gap); rate: q', m/s or rad/s.
[[nodiscard]] double flank_force(const DriveFlank& flank, double rate, double stiffness, double damping);

// The law: s max(0, K d - D s q'), N or N m on the joint DOF.
[[nodiscard]] double drive_force(double lead, double rate, double stiffness, double damping, double backlash);

}  // namespace mechsim::engine
