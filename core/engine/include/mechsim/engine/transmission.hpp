#pragma once

#include <Eigen/Core>
#include <cstdint>

namespace mechsim::engine {

// Transmissions (ENG-043 to ENG-046, ENG-048): a compliant coupling from a motor shaft (the input body's Revolute
// joint, angle theta) to a driven joint (the output body's joint, coordinate x: Prismatic for a belt or a lead
// screw, Revolute for a gear pair).
//
// Kinematics. n is the output travel per input radian: belt n = ratio (pulley radius, m), lead screw n = ratio /
// (2 pi) (ratio is the lead, m per revolution), gear pair n = 1 / ratio (ratio is input speed over output speed);
// `reverses` flips its sign (external mesh, opposite hand). Slip sigma in [0, 1] is a fraction of the shaft motion
// that does not reach the output: the slip offset s grows by sigma n dtheta each step, so the stretch
//   E = n theta - x - s,  dE/dt = n_eff omega - xdot,  n_eff = (1 - sigma) n.
// Backlash b is a total dead band at the output: d(E) = E - b/2 at and above b/2, E + b/2 at and below -b/2 (in
// contact, closed), else 0 (free, strictly inside). A coupling with b = 0 is always in contact, zero stretch too.
//
// Forces. In contact F = k d(E) + c dE/dt acts on the output joint; out of contact F = 0. The lossless reaction on
// the shaft is L = -n F (tension times radius: slip dissipates sigma of the input power, it does not cut the torque).
//
// Efficiency (ruling 47), regularised through a threshold shaft speed omega_s (MultibodyConfig::
// friction_slip_threshold, the joints' friction threshold, frozen at the step's start rate as ruling 38 does for
// friction; this is pass 1 of the step, re-solved as a torque outside the band by (iv)). P = L omega is the power the
// coupling delivers to the shaft, s_w = min(|omega| / omega_s, 1):
//   P < 0, Forward (shaft drives load):  g = n (1 + s_w (1 / eta_f - 1))
//   P > 0, Backward (load drives shaft): g = n (1 + s_w (eta_b - 1))
//   P = 0, Static (omega = 0, or F = 0):  g = n
// reaction -g F. At and above omega_s the gain is n / eta_f or n eta_b exactly, the hard switch of brief M3-E4, so
// every moving case is unchanged (iii). Below omega_s, with alpha = 1 / eta_f - 1 (forward) or eta_b - 1 (backward)
// and |omega| = sign(P) sign(L) omega on the side the step starts on, the loss term -n alpha s_w F equals
// -c omega with c = |alpha L| / omega_s >= 0: a viscous shaft torque. It is applied as the joints' friction is,
// implicitly with c frozen (f gets -g F at the start state, D gets c on the shaft) while the coupling keeps the
// lossless gain n in K and D (a = [n, -1]); above omega_s the same form with c = |alpha L| / |omega| (brief M3-E6). At
// omega = 0 the gain is
// n from both sides (continuous); the side the shaft will move to is not known at the step start, so c takes the
// larger loss, max(1 / eta_f - 1, 1 - eta_b) |L| / omega_s, as the joints' friction takes its full c at zero rate.
// With c = 0 there a screw lifted by a torque between n F and n F / eta_f would leave rest at a lossless step,
// overshoot omega_s, reverse into the lock row and start again: a ratchet instead of the creep.
//   (i) Static equilibrium. omega = 0 makes g = n and c = 0 whatever F is, so a shaft held by a drive spring K
//       against an output force F rests only at K theta = n F: the sag theta = n F / K is unique (the hard switch
//       made every K theta in [n eta_b F, n F / eta_f] a fixed point).
//  (ii) Creep. Within the old band the drive's excess torque K e (e = theta - theta_static) is below |alpha L|, so
//       the shaft speed stays below omega_s and, with inertia negligible against the drive, K e + (c + D_d) omega = 0
//       with c = |alpha| n F / omega_s: e decays with time constant tau_f = (n F (1 / eta_f - 1) / omega_s + D_d) / K
//       on the forward side (drive lifting the load toward the static sag) and tau_b = (n F (1 - eta_b) / omega_s +
//       D_d) / K on the backward side (load back-driving the shaft); backward Euler contracts e by 1 / (1 + h / tau)
//       per step. tau_f and tau_b are the approximation the adapter prints (ruling 47).
// (iii) Above omega_s the explicit torque -g F is the hard switch's bit for bit, so every steady motion keeps its
//       lag; the loss acts through c on the end-of-step rate (r = 1 in steady motion, so (iv) leaves it as it is)
//       and K keeps a = [n, -1]. The old a = [g, -1] applied
//       the efficiency to the end-of-step force, which put energy in whenever the power flow reversed within a step
//       (a shaft swinging on a belt against a held carriage, brief M3-E6); -c omega_end with c >= 0 never does.
// PowerFlow keeps its values; Static now means the shaft starts the step at exactly zero speed (or F = 0).
//  (iv) End-rate form (E9, ENG-056, brief M4-E10; rulings 94, 100). Frozen at the start rate, c removes over a step
//       the impulse c omega_end h where the loss removes L h, L = beta abs(n F) (beta = 1 / eta_f - 1 driving, 1 -
//       eta_b back-driven, `efficiency_loss`): r = abs(omega_end) / max(abs(omega_start), omega_s), about tau / L for
//       a shaft leaving rest under a net torque tau (19.97 on G7's lift belt). Refreshing c at the end rate and solving
//       again does not converge: from rest omega_1 = h tau / (J + h L / omega_s), about (tau / L) omega_s, and c_2 = L
//       / omega_1 gives about (tau / L)^2 omega_s, each pass squaring the ratio while the true rate is h (tau - L) / J:
//       the loss is a Coulomb-like torque of magnitude L, not a viscous one. The step is therefore a fixed sequence:
//       1. Pass 1 is the frozen form above (with its rope taut-set passes, rope.hpp). A transmission with efficiency
//          damping at the start (in contact, c > 0) stands if its pass-1 end rate is below omega_s in magnitude (the
//          creep of (ii)) or its r is within `efficiency_ratio_band` (1e-9) of 1 (steady motion, (iii)).
//       2. If any does not stand, the step is solved once more from its start (its own taut-set passes from pass 1's
//          settled set), each such transmission with s = sign of its pass-1 end rate: the shaft gets the explicit
//          torque -n F - s L (F, L at the start state, as the gain's -g F always was), no c, K and D unchanged (a =
//          [n, -1]), and a stop row J = s e_shaft, s omega >= 0, impulse 0 <= lambda <= L h, after the lock rows in
//          transmission order (multibody_provider.cpp, Constraints). No further solve: at most one re-solve per step;
//          a step in which every transmission stands is pass 1 bit for bit.
//       Single shaft, inertia J, start rate omega, the other torques T over the step, A = J omega + h T: the re-solve
//       gives J omega' = A - h s L + s lambda. If s A >= h L, lambda = 0 and omega' = (A - h s L) / J: the loss is L
//       exactly (from rest under a constant tau > L: omega_k = k h (tau - L) / J; a coast with T = 0 falls by h L / J
//       per step). If 0 <= s A < h L the loss alone would reverse the shaft: the row binds, omega' = 0 exactly with
//       lambda = h L - s A in [0, h L] (Coulomb stick: the realised loss torque L - lambda / h is at most L), so a
//       coast stops in the band at the latest one step after J omega_0 / (h L) steps and never changes sign. If s A <
//       0 (only through the coupling to other DOFs: on a single DOF pass 1 has sign(A)), lambda = h L and the net loss
//       is zero for that step. Energy: the loss impulse (h L - lambda) s does work -(L - lambda / h) s omega' h at the
//       end rate, <= 0 because s omega' >= 0 or the net loss is zero; the re-solve never adds energy (ruling 66).
//       The brief's candidate (a transmission the loss would reverse keeps its pass-1 viscous result) needs a second
//       re-solve when transmissions disagree, and its coast ends in a tail omega' = omega^2 / (omega + h L / J) of
//       several steps; the capped row does both in the one re-solve.
//       Published per step as TransmissionOutput::efficiency_damping_ratio, the impulse the loss removed over L h: 1 -
//       lambda / (h L) in [0, 1] for a re-solved transmission, r for one that stands (r of the final solve: for a
//       transmission standing while another one re-solves the coupling can move its end rate, so no bound is claimed
//       there), 0 without efficiency damping at the start.
//       Loss energy and its bound. A re-solved step applies the loss impulse h L - lambda (lambda the stop row's) at
//       the end rate: energy E_k = (h L - lambda) abs(omega') = (1 - lambda / (h L)) L h abs(omega'), published as
//       TransmissionOutput::efficiency_loss_energy. L = beta n abs(F_0) is frozen at the start force F_0 while the
//       coupling force moves to F_1 over the step; the scheme's force is affine in the state within the step (K
//       linear), so on the step's straight path the force lies between F_0 and F_1 and the loss torque the stated
//       efficiency asks for, beta n abs(F), differs from L by at most beta n abs(F_1 - F_0). At the end rate, over h,
//       the loss energy is therefore wrong by at most B_k = beta n abs(F_1 - F_0) abs(omega') h = L abs(F_1 - F_0) /
//       abs(F_0) abs(omega') h (no floor: L = 0 when F_0 = 0, so such a step is never re-solved), published as
//       efficiency_loss_error. Two cases widen it, with beta_w = max(1 / eta_f - 1, 1 - eta_b):
//       - the force changes sign within the step (F_0 F_1 < 0): where F has the other sign the power flow, and so
//         beta, is the other side's. There abs(F) + abs(F_0) = abs(F - F_0) <= abs(F_1 - F_0), and both the asked
//         loss beta(F) n abs(F) and L are >= 0, so they differ by at most beta_w n max(abs(F), abs(F_0)) <= beta_w n
//         abs(F_1 - F_0); where F keeps F_0's sign the bound above holds and is smaller: B_k = beta_w n abs(F_1 -
//         F_0) abs(omega') h.
//       - the stop row is capped (lambda = h L, published ratio 0): the net loss, and E_k, is zero while the shaft
//         still turns, so the whole asked loss is the error: beta(F) n abs(F) <= beta_w n (abs(F_0) + abs(F_1 -
//         F_0)), B_k = beta_w n (abs(F_0) + abs(F_1 - F_0)) abs(omega') h.
//       The native adapter sums both per transmission from the evaluation start and states the
//       sums when B > 0.05 E (PHY-031): a relative force change is large exactly where the force, and so the loss, is
//       near zero, so the energy sum weighs it as it matters.
//       Cost: a re-solved step is two solves (each with its rope taut-set passes); on G3 51.7 percent of the steps
//       re-solve (12 922 of 25 000), since any loaded shaft above omega_s whose rate changes by more than 1e-9 does.
//
// Self-locking lead screw (rulings 48, 55, ENG-044). The drive T is the shaft's whole own torque at the step start:
// its generalized-force input (set_generalized_forces), every set_shaft_torque on the shaft, body wrenches reduced
// to the shaft DOF (apply_body_wrench), its joint drive's spring-damper torque (set_joint_drive) and the model joint
// spring and damping; gravity on the shaft is not part of it (only a self-locking screw computes T). In
// contact with L != 0 the load would back-drive the shaft along sign(L). Unless T L > 0 (the drive itself turns
// the shaft the back-driving way: lowering), the provider adds a one-sided velocity row J = s e_shaft, s = -sign(L),
// impulse lambda >= 0, s omega >= 0 at the step's end, in the velocity-level pass after the joint-limit rows, in
// transmission order (the joint-limit pattern of ruling 43 with target 0; a binding row sets omega to 0 exactly).
// Case analysis:
//   - No positive work: lambda > 0 only where s omega_end = 0, so the row's power lambda s omega_end / h is zero; it
//     only removes back-driving speed.
//   - It cannot fight the drive: it is present only when T s >= 0 (drive zero or lifting) and pushes only along s.
//     When T pushes along sign(L) (T L > 0) the row is absent and, with P >= 0, the applied gain is 0: lowering
//     under a drive is unresisted (no nut-friction model in this tier; a zero load torque while lowering is a
//     documented limit, ENG-044).
//   - Held at rest with T s >= 0: the static gain n applies, so the load torque n F pushes back-driving and the row
//     carries it (row torque n F - T s): omega stays exactly 0 and theta does not drift, at any shaft inertia.
//     The old hold set the gain to 0 and relied on omega staying bitwise 0, true only while the LU of
//     S = H + h D + h^2 K kept the shaft row as pivot, J > n (h^2 k + h c).
//   - Lifting (P < 0) uses the forward gain; a lift that stops reverses into the row and is held.
//   - F = 0 in contact with T = 0 and the shaft at rest (omega = 0 exactly; a load just coming onto a held screw):
//     the back-driving side is not known at the step start, but the implicit coupling would still turn the shaft by
//     the end-of-step force, so the row is two-sided there (ruling 55: omega = 0, impulse of either sign; zero work,
//     no drive to fight). An unloaded shaft that is moving, or has any own torque, gets no row: it coasts, or turns
//     the way its own torque pushes.
// Locked (published load torque 0) whenever P >= 0 and T L >= 0: the screw, not the shaft, carries the load.
//
// Implicit treatment (ADR 0013). With the coupling gain g_k = n (slip aside: a = [n, -1]), -df/d(theta, x) =
// k a b^T and -df/d(omega, xdot) = c a b^T with a = [g_k, -1], b = [n_eff, -1], added to K and D in contact. The
// only non-zero eigenvalue of H^-1 K is k (g_k n_eff / J + 1 / m) > 0 for a shaft inertia J and an output mass m, so
// backward Euler is stable at any finite stiffness and step. The coupling is the rigid limit only as k grows: the
// output lags n theta by F / k, so pick k with F / k below the position accuracy. Infinite stiffness is rejected; a
// rigid coupling is a constraint (next tier). Static friction of the coupling proper is the next tier.
enum class TransmissionType : std::uint8_t { BeltPulley, LeadScrew, GearPair };

enum class PowerFlow : std::uint8_t { Static, Forward, Backward, Locked };

struct Transmission {
    TransmissionType type = TransmissionType::BeltPulley;
    Eigen::Index input_body = 0;    // motor shaft, Revolute joint
    Eigen::Index output_body = 1;   // Prismatic (belt, lead screw) or Revolute (gear pair)
    double ratio = 1.0;             // finite, > 0: radius m, lead m/rev, or speed ratio
    bool reverses = false;          // output moves opposite to n theta's positive sense
    double efficiency = 1.0;        // forward, in (0, 1]
    double back_efficiency = 1.0;   // backward, in (0, 1]
    bool self_locking = false;      // LeadScrew only
    double stiffness = 1e6;         // finite, > 0; N/m or N m/rad at the output
    double damping = 0.0;           // finite, >= 0; N s/m or N m s/rad at the output
    double backlash = 0.0;          // finite, >= 0; total dead band, m or rad at the output
    double slip = 0.0;              // in [0, 1]; initial value, settable mid-run (ENG-046)
};

struct TransmissionOutput {
    double force = 0.0;              // F on the output joint: belt tension, screw thrust (N), gear torque (N m)
    double shaft_load_torque = 0.0;  // couple(): torque applied to the shaft, -g F; published by
                                     // transmission_states()/outputs() negated, g F: the torque the shaft must
                                     // supply along its + axis (PHY-033, ENG-048), N m
    double stretch = 0.0;            // E, m or rad at the output
    double backlash_position = 0.0;  // E clamped to [-b/2, b/2]
    bool in_contact = false;
    double slip = 0.0;
    bool slip_active = false;        // slip > 0
    double slip_offset = 0.0;        // s, m or rad at the output
    PowerFlow power_flow = PowerFlow::Static;
    double lock_torque = 0.0;        // self-locking row torque on the shaft, s lambda / h, N m; step() outputs only
    // Ruling 21 approximation value: pi omega h, the amplitude fraction backward Euler removes per period of the
    // coupling mode (omega^2 = k b^T H^-1 a at the end state; 0 out of contact); set in step() outputs only.
    double scheme_decay = 0.0;
    // E9 (iv) above: the impulse the efficiency loss removed over the step against L h: 1 - lambda / (L h) when the
    // step re-solved it as a torque, abs(omega_end) / max(abs(omega_start), omega_s) when the frozen damping stood; 0
    // when the step started with no efficiency damping; step() only.
    double efficiency_damping_ratio = 0.0;
    // E9 (iv): in a step that re-solved this transmission, the loss energy applied, (h L - lambda) abs(omega_end) J,
    // and the most it can be wrong because L used the start force, beta n abs(F_end - F_start) abs(omega_end) h J;
    // 0 otherwise; step() only.
    double efficiency_loss_energy = 0.0;
    double efficiency_loss_error = 0.0;
};

// Coupling at one state, with the linearization the provider adds to f, K and D.
struct TransmissionCoupling {
    TransmissionOutput output;
    double n = 0.0;       // output travel per input radian
    double n_eff = 0.0;   // (1 - slip) n
    double gain = 0.0;              // g: reaction -g F at the step start (0 when lowering a locked screw)
    double stiffness_gain = 0.0;    // g_k, the shaft entry of a in K and D: n (0 while lowering a locked screw)
    double shaft_damping = 0.0;     // c = |alpha| n |F| / max(|omega|, omega_s) on the shaft, N m s/rad
    double shaft_torque = 0.0;      // -g F, applied to the shaft (output.shaft_load_torque reads 0 when Locked)
    bool lock = false;              // self-locking screw: one-sided velocity row on the shaft
    double lock_sign = 0.0;         // s: the row keeps s omega >= 0
    bool lock_bilateral = false;    // F = 0 and T = 0 in contact: omega = 0 (impulse of either sign)
};

[[nodiscard]] double output_per_input(const Transmission& transmission);

// Throws InvalidModelError naming transmission `index` for a parameter outside its range.
void validate_transmission_parameters(const Transmission& transmission, Eigen::Index index);

// The efficiency loss torque L = beta abs(lossless) of a shaft turning along direction (+1 or -1) against the
// coupling's lossless shaft torque `lossless` = -n F: beta = 1 / eta_f - 1 when the shaft drives the load (lossless *
// direction < 0), 1 - eta_b when the load drives the shaft (> 0), 0 when F = 0 (ENG-056, (iv) above).
[[nodiscard]] double efficiency_loss(const Transmission& transmission, double lossless, double direction);

// The band of (iv): a pass-1 rate ratio abs(omega_end) / max(abs(omega_start), omega_s) within this of 1 stands.
inline constexpr double efficiency_ratio_band = 1e-9;

// theta, omega: shaft; x, xdot: output joint; drive: the shaft's own torque T at the step start (N m), see above;
// slip_threshold: omega_s, finite and > 0 (rad/s).
[[nodiscard]] TransmissionCoupling couple(const Transmission& transmission, double slip, double slip_offset,
                                          double theta, double omega, double x, double xdot, double drive,
                                          double slip_threshold);

}  // namespace mechsim::engine
