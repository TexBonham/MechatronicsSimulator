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
// 2. A drive (ENG-051: rest r, stiffness K, damping D) acts on the part: F = K (r - p) - D p'. On a flank p = q + s b /
//    2 and p' = q', so with the lead e = r - q
//       F = K (e - s b / 2) - D q',   s = sign(e),   at and beyond abs(e) = b / 2 (closed, as the transmissions'),
//       F = 0 inside: the part is taken as settled at r, which it reaches with the time constant D / K.
//    A drive with D > 0 keeps its damper until abs(e) falls below b / 2, as the transmissions' coupling does: where K
//    (e - s b / 2) < s D q' the part would lag behind the body instead, and the rule holds a dissipative force of the
//    other sign (default tier; the second-order tier's rows carry s F >= 0 only).
// 3. A torque or force input on the joint (set_generalized_forces, a motor given as a torque) pushes a part without
//    mass: it is across the gap at once, so the input acts on the body as without a backlash.
// 4. The joint's own spring, damping, friction and limits, gravity, contact and body wrenches act between the parent
//    and the body, not through the part: unchanged.
// Two holders on one joint (two transmissions, or a drive on a transmission's output) meet at the part, whose
// coordinate is then an unknown (inside the gap they balance each other there): refused by name.
//
// Default tier. The contact is read at the step's start and the drive's K and D enter the implicit solve while it is
// closed. Energy, one DOF of mass m, x^2 = K h^2 / m, no other force, D = 0: the step that crosses a flank ends at the
// depth d = t h v, 0 < t <= 1, its speed v unchanged, so its spring holds K d^2 / 2 = t^2 x^2 (m v^2 / 2) no work has
// paid for; the next step is backward Euler's on a linear spring, which scales m v^2 / 2 + K d^2 / 2 by exactly 1 / (1
// + x^2), leaving (1 + t^2 x^2) / (1 + x^2) <= 1 of the energy before the flank, whatever x: meeting a flank adds none.
// Under a constant load F along the approach the same step leaves at most F d x^2 / (1 + x^2) more, below the load's
// work over the overshoot d <= h v (first order in h). In the gap the body is in free flight: under a constant
// acceleration a the scheme loses m a^2 h^2 / 2 per step and nothing without one.
// Second-order tier: each flank is a unilateral row (multibody_provider.cpp, push_drive_rows), first order and
// L-stable, its set read from the step's end; the flight across the gap is the smooth step. In series with a
// transmission the backlash is refused there (unilateral_elements): the tier carries a transmission's spring-damper,
// dead band included, as a smooth force whose contact is read at the step's evaluation points, and a one-sided spring
// in the trapezoid stage gains energy (ADR 0017's contact finding).
struct DriveForce {
    double force = 0.0;       // on the joint DOF, N or N m
    bool in_contact = false;  // on a flank: K and D act
};

// lead: r - q, m or rad; rate: q', m/s or rad/s; backlash > 0.
[[nodiscard]] DriveForce drive_force(double lead, double rate, double stiffness, double damping, double backlash);

}  // namespace mechsim::engine
