#pragma once

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "mechsim/engine/contact.hpp"
#include "mechsim/engine/dynamics_provider.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/multibody_model.hpp"
#include "mechsim/engine/spatial.hpp"
#include "mechsim/engine/state.hpp"
#include "mechsim/engine/static_start.hpp"
#include "mechsim/engine/step_health.hpp"
#include "mechsim/engine/transmission.hpp"

namespace mechsim::engine {

struct BodyOutput {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();                // body origin, world, m
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();  // body to world, unit
    spatial::Vector6d spatial_velocity = spatial::Vector6d::Zero();    // Pluecker, world coordinates and origin
    Eigen::Vector3d origin_velocity = Eigen::Vector3d::Zero();         // body origin, world, m/s
};

struct JointOutput {
    Eigen::VectorXd generalized_force;                                 // S^T f per joint DOF, N or N m
    spatial::Vector6d reaction_wrench = spatial::Vector6d::Zero();     // parent on child: [moment about child
                                                                       // origin; force], world-aligned, N m; N
    // Per joint DOF (ENG-013, ENG-014, ENG-051):
    Eigen::VectorXd limit_force;      // travel-limit rows' impulse / h along +coordinate, N or N m
    Eigen::VectorXd limit_overshoot;  // pass of a bound at the step's end (round-off only), m or rad
    Eigen::VectorXd friction_creep;   // end speed while the start rate was below the slip threshold (regularised
                                      // friction holding a load L < F creeps at v_s L / F), else 0; m/s or rad/s
    Eigen::VectorXd scheme_decay;     // ruling 21, 44: pi omega h per DOF of a joint with a drive (0 on its
                                      // undriven DOFs); empty for a joint without one
};

struct ConstraintOutput {
    Eigen::VectorXd impulse;  // on body_a (body_b gets the opposite): [point (N s); hinge rows (N m s)]
    Eigen::VectorXd force;    // impulse / h, N and N m
    Eigen::Vector3d torque = Eigen::Vector3d::Zero();  // hinge rows' torque on body_a, world, N m (Point: zero)
    double translational_error = 0.0;  // after projection, m
    double rotational_error = 0.0;     // after projection, rad
};

// One contact point (ENG-020, ENG-027), its place, normal and depth at the step's start; body -1 is the world.
struct ContactOutput {
    Eigen::Index body_a = -1;
    Eigen::Index body_b = -1;
    Eigen::Vector3d point = Eigen::Vector3d::Zero();  // world, m
    // On body_a, world, N, as the step applied it (contact.hpp, Force in the step): zero for a point without a normal
    // force at the start, a pull at most in the step in which the contact opens. In a held step the force at the start;
    // on the second-order tier the impulse of the point's rows / h, what that step applied; from contacts(q, v) the law
    // at (q, v).
    Eigen::Vector3d force = Eigen::Vector3d::Zero();
    Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();  // unit, world, from a to b
    double depth = 0.0;                                // penetration, m
};

// Mid-run model changes (ENG-031 to ENG-034, PHY-008) and rope snaps, as the adapter reads them.
enum class ModelChange : std::uint8_t {
    SpringOffset,        // target member, index node, value offset (rad)
    SpringStiffness,     // target member, index node, value stiffness (N m/rad)
    ConstraintDisabled,  // target constraint
    LoadReleased,        // source Constraint: target constraint; Rope: target rope (its to_body end);
                         // Payload: target payload body, index the carrier it left
    RopeSnapped,         // target rope, index segment, value the force the step applied along it (N), limit
                         // breaking tension (N) (rope.hpp, Snap)
    PayloadAttached,     // target payload body, index carrier (-1 the world) (ENG-035)
    PayloadMass          // target payload body, value mass (kg) (ENG-035)
};

// What held a released load (ENG-034, ENG-035): one release_load path for all three.
enum class LoadSource : std::uint8_t { Constraint, Rope, Payload };

struct ModelChangeEvent {
    ModelChange kind = ModelChange::SpringOffset;
    Eigen::Index target = -1;
    Eigen::Index index = -1;
    double value = 0.0;
    double limit = 0.0;
    double time = 0.0;  // s: a requested change takes effect at this time (the next step's start); a snap at the
                        // end of the step whose applied force exceeded the limit
    LoadSource source = LoadSource::Constraint;  // LoadReleased only
};

struct MultibodyOutputs {
    std::vector<BodyOutput> bodies;
    std::vector<JointOutput> joints;  // one per body, the joint to its parent
    std::vector<ConstraintOutput> constraints;
    std::vector<ContactOutput> contacts;
    std::vector<TransmissionOutput> transmissions;  // at the end state, slip offset advanced by the step
    // Per model.members, like joints: at the step's start configuration, every force the one the step applied (ENG-030;
    // rope.hpp, contact.hpp and drag.hpp, Force in the step).
    std::vector<MemberOutput> members;
    std::vector<RopeOutput> ropes;      // per model.ropes, at the end state (PHY-004); joints carry the step's force
    std::vector<PayloadOutput> payloads;   // one per attachment, the weld's force as the step applied it (ENG-035)
    std::vector<CarriedLoadOutput> carried;  // per carried joint, member order, the pair applied this step (ENG-052)
    std::vector<ModelChangeEvent> events;  // changes applied in this step and snaps detected at its end
    double time = 0.0;  // end of the step, s
    // Solves the step took until every rope segment's taut state matched its end-of-step length (rope.hpp, Taut set):
    // 1 when the start set held (always without ropes, a transmission's efficiency re-solve and a joint drive's
    // opened or closed flank, joint_backlash.hpp, aside).
    int rope_passes = 0;
    // How often a set of taut segments came back in the step (rope.hpp, A set that comes back): 0 in a step solved in
    // full; from 1 some segments are judged by their pull, from 2 they pull without their transverse term.
    int rope_returns = 0;
};

struct ConstraintError {
    Eigen::VectorXd residual;    // [x_a - x_b (m); hinge u_k . b_axis (rad, small-angle)]
    double translational = 0.0;  // |x_a - x_b|, m
    double rotational = 0.0;     // angle between the hinge axes, rad; 0 for Point
};

// Reduced-coordinate rigid multibody (ADR 0013): H by CRBA, c by RNEA, joint springs in K and D (ENG-051), loops by
// velocity-level block Gauss-Seidel plus Gauss-Newton position projection. Step it through step() so inputs clear and outputs refresh.
class MultibodyProvider final : public DynamicsProvider {
public:
    explicit MultibodyProvider(MultibodyModel model, MultibodyConfig config = {});

    [[nodiscard]] Eigen::Index position_size() const override;
    [[nodiscard]] Eigen::Index velocity_size() const override;
    void evaluate(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v, DynamicsTerms& terms) const override;
    [[nodiscard]] Eigen::VectorXd integrate_positions(const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                                      double h) const override;
    int solve_constraints(double t, double h, const Eigen::VectorXd& q, const Eigen::MatrixXd& system,
                          Eigen::VectorXd& v) const override;
    int solve_constraints_factored(double t, double h, const Eigen::VectorXd& q, const Eigen::MatrixXd& system,
                                   const Eigen::PartialPivLU<Eigen::MatrixXd>& factor,
                                   Eigen::VectorXd& v) const override;
    double project_positions(double t, Eigen::VectorXd& q, Eigen::VectorXd& v) const override;
    // Second-order tier (ENG-055, ADR 0017): evaluate at (q, v) with the step's records restored afterwards; the
    // enabled loop constraints' non-zero rows (key 16 c + row); contact pairs, joint limits, the screw lock row,
    // ropes, transmissions with efficiency below one, carried joints and joint friction as the elements the tier
    // refuses until E12b; multipliers as constraint impulses
    // -lambda h on body_a.
    void evaluate_forces(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                         DynamicsTerms& terms) const override;
    void evaluate_tangent(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                         DynamicsTerms& terms) const override;
    void bilateral_rows(double t, const Eigen::VectorXd& q, BilateralRows& rows) const override;
    [[nodiscard]] std::vector<std::string> unilateral_elements() const override;
    void record_multipliers(const BilateralRows& rows, const Eigen::VectorXd& lambda, double h) const override;
    // Brief M4-E12b: the smooth class (evaluate without contact and joint friction; the predictor's evaluate_forces
    // the same); the unilateral rows: each joint limit (rigid, s e_k, target -max(gap, 0) / h, gap at the start), each
    // lock row of the start evaluate (rigid, target 0, two-sided when bilateral), each joint friction DOF (a damper
    // F / max(abs(v_start), v_s), two-sided), each contact point penetrating at the start (normal: w K_n, and w C_n
    // when its start force mu-free lambda_start > 0; two tangent dampers mu lambda_start / max(abs(u_t), v_s) when
    // lambda_start > 0) and each further point the trial end penetrates (normal, spring alone, its start depth
    // d_end + g displacement on the end's normal row g); outputs: limit and lock impulses, contacts at the end state.
    void evaluate_smooth(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                         DynamicsTerms& terms) const override;
    void unilateral_rows(double t, const State& start, const Eigen::VectorXd& q_end,
                         const Eigen::VectorXd& displacement, double h, UnilateralRows& rows) const override;
    [[nodiscard]] int unilateral_pass_cap() const override;
    void record_unilateral(const UnilateralRows& rows, const Eigen::VectorXd& impulse, const Eigen::VectorXd& v_end,
                           double h) const override;
    // Free joints (brief M4-E12b-fix): B = blkdiag(I, E) on each Free joint's six velocities, E = R(q_n)^T R(q) from
    // the relative quaternion (exactly I at q = q_n), z = (0, omega_b x E^T w_lin); positions p = p_n + R_n Delta_lin,
    // R = R_n exp(Delta_ang^). Empty for a model without a Free joint.
    void step_frame(const Eigen::VectorXd& q_n, const Eigen::VectorXd& q, const Eigen::VectorXd& w,
                    Eigen::MatrixXd& frame, Eigen::VectorXd& rate) const override;
    void step_frame_positions(const Eigen::VectorXd& q_n, const Eigen::VectorXd& increment,
                              Eigen::VectorXd& q) const override;
    [[nodiscard]] bool static_start_applied(const State& state) const override;
    // Brief M4-E12b2: a rope segment's class (smooth or row) differs from the previous step's last solve.
    [[nodiscard]] bool smooth_class_changed(const State& start) const override;
    [[nodiscard]] std::string smooth_iteration() const override;
    // Records that state is the result of static_start (ENG-054), for the tier's start rule; the record holds
    // while the state passed to the tier's first step equals it exactly (velocity zero).
    void mark_static_start(const State& state);

    [[nodiscard]] const MultibodyModel& model() const noexcept;
    [[nodiscard]] const MultibodyConfig& config() const noexcept;
    [[nodiscard]] Eigen::Index position_offset(Eigen::Index body) const;
    [[nodiscard]] Eigen::Index velocity_offset(Eigen::Index body) const;
    [[nodiscard]] Eigen::VectorXd neutral_positions() const;  // zero coordinates, identity quaternions
    [[nodiscard]] std::vector<ConstraintError> constraint_errors(const Eigen::VectorXd& q) const;
    [[nodiscard]] std::vector<BodyOutput> body_states(const Eigen::VectorXd& q, const Eigen::VectorXd& v) const;

    // Inputs (ENG-028), applied to the next step only.
    void set_generalized_forces(const Eigen::VectorXd& tau);  // size nv, N or N m
    void apply_body_wrench(Eigen::Index body, const Eigen::Vector3d& torque, const Eigen::Vector3d& force);
    void clear_inputs();
    // Joint drive (ENG-051, ruling 42): adds -stiffness (q - rest) - damping v to DOF dof of joint (the body's
    // joint to its parent) on top of its model spring and damper, from the next step on, persistent; setting it
    // again replaces the previous drive only. rest is the end-of-step rest (a start-of-step rest lags by h v). An
    // input, not a model change: no event. Revolute, Prismatic, Planar; stiffness, damping finite >= 0, rest finite.
    // On a DOF with a backlash the drive acts through its dead band (ENG-015, joint_backlash.hpp); refused there when
    // the joint is also a transmission's output (two holders on one massless part).
    void set_joint_drive(Eigen::Index joint, Eigen::Index dof, double rest, double stiffness, double damping);
    void clear_joint_drive(Eigen::Index joint, Eigen::Index dof);  // removes the drive; the model spring stays
    [[nodiscard]] double joint_backlash(Eigen::Index joint, Eigen::Index dof) const;  // m or rad; 0 without one
    // Force of the DOF's drive on the body over the last step (its impulse / h), N or N m; kept for a DOF with a
    // backlash only, else 0. The law at the end state is another number on the step that meets a flank, where the
    // default tier passes nothing yet, and on the one that leaves it (joint_backlash.hpp).
    [[nodiscard]] double joint_drive_force(Eigen::Index joint, Eigen::Index dof) const;
    // Motor shaft torque on a transmission's input shaft for the next step, N m (ENG-048); adds to the shaft DOF.
    void set_shaft_torque(Eigen::Index transmission, double torque);
    // Persistent until changed; takes effect at the next step (ENG-046). Range [0, 1].
    void set_slip(Eigen::Index transmission, double slip);
    [[nodiscard]] double slip(Eigen::Index transmission) const;
    // Transmission state at (q, v) with the current slip, slip offsets and pending inputs.
    [[nodiscard]] std::vector<TransmissionOutput> transmission_states(const Eigen::VectorXd& q,
                                                                      const Eigen::VectorXd& v) const;

    // Contact (ENG-016 to ENG-021): validated against this model; replaces any earlier contact model.
    void set_contact_model(ContactModel contacts);
    [[nodiscard]] const ContactModel& contact_model() const noexcept;
    // Contacts and their forces at (q, v) with the current contact model.
    [[nodiscard]] std::vector<ContactOutput> contacts(const Eigen::VectorXd& q, const Eigen::VectorXd& v) const;
    // Payload change (ENG-035), effective from the next step. Mass rescales the body's inertia by mass / old mass.
    void set_body_mass(Eigen::Index body, double mass);
    // Welds body to carrier (-1 the world) at their relative pose in q, or releases it (attached false) through
    // release_load: LoadReleased with source Payload; releasing a body with no held weld, or naming a carrier other
    // than the weld's, throws. set_body_mass sets the body's own mass; a rope end's half-segment share stays on.
    void set_attachment(Eigen::Index body, Eigen::Index carrier, bool attached, const Eigen::VectorXd& q,
                        double frequency = WeldAttachment::default_frequency);
    // Gives body's held weld explicit gains (finite; k > 0, c >= 0, symmetric tensors, rotational stiffness positive
    // definite, damping positive semidefinite), replacing its mass-and-frequency gains (contact.hpp) until the weld
    // is next made; no held weld or bad gains throw InvalidModelError. No event: the weld is the same element.
    void set_weld_gains(Eigen::Index body, const WeldGains& gains);
    [[nodiscard]] const std::vector<WeldAttachment>& attachments() const noexcept;
    // Mid-run model changes (ENG-031 to ENG-034, PHY-008), persistent from the next step on; each is listed in the
    // next step's outputs().events. Node j of a member is member_nodes(beam)[j], root to tip.
    void set_spring_offset(Eigen::Index member, Eigen::Index node, double offset);       // rad: rest = built + offset
    void set_spring_stiffness(Eigen::Index member, Eigen::Index node, double stiffness);  // N m/rad, finite, >= 0
    void disable_constraint(Eigen::Index constraint);  // fastener break; zero rows from then on
    void release_load(Eigen::Index constraint);        // a load held by a loop constraint (ENG-034)
    void release_rope(Eigen::Index rope);              // the rope's to_body attachment (ENG-034), via release_load
    [[nodiscard]] bool constraint_enabled(Eigen::Index constraint) const;
    [[nodiscard]] bool rope_attached(Eigen::Index rope) const;
    // Rope rest length for the next step on (winch), m, finite and > 0 (ENG-047); not an event.
    void set_rope_rest_length(Eigen::Index rope, double length);
    [[nodiscard]] std::vector<RopeOutput> rope_states(const Eigen::VectorXd& q, const Eigen::VectorXd& v) const;
    // Generalized force at q of the carried joints' rerouted pairs with the loads the next step applies (ENG-052);
    // before the first step, the first step's static loads at (q, 0).
    [[nodiscard]] Eigen::VectorXd carried_generalized_forces(const Eigen::VectorXd& q) const;
    // Whether a run's first step from `before`, of length h and with the joint drives as they stand, passes the check
    // of the carried loads (ENG-052) that ends it with CarriedLagError otherwise: that same check on a copy, so this
    // provider is as it was. Shorter steps are refused sooner, but not strictly: ask each length that is to be taken.
    [[nodiscard]] bool carried_start_taken(const State& before, double h) const;
    // The carried masses' block of the generalized mass matrix at q, the sum of m_c G^T G (ENG-052, member_loads.hpp
    // Carried mass): (1/2) v^T B v is the kinetic energy of the carried masses' deflection motion. Zero without
    // carried joints.
    [[nodiscard]] Eigen::MatrixXd carried_mass_matrix(const Eigen::VectorXd& q) const;
    // The tier's bias line (ADR 0017 "Bias without a Jacobian", brief M4-E12c): omega_b, rad/s, the square root of the
    // largest eigenvalue modulus of H(q)^-1 K_g over the tree coordinates, K_g = -dg/dq of the generalized gravity
    // force g by central differences along each velocity coordinate (integrate_positions over +-1e-6); 0 without
    // gravity. Gravity modes closed through a loop are not seen (ADR 0017).
    [[nodiscard]] double gravity_mode_frequency(const Eigen::VectorXd& q) const;
    // The contact activation line's m_eff (PHY-039 (6), round 7 ruling 30, brief M5-E17), kg: 1 / lambda_max(J W J^T)
    // at q, J the 3 x nv Jacobian of the world velocity of `point` (body frame) on `body`, W = H^-1 - H^-1 G^T (G H^-1
    // G^T)^+ G H^-1 the inverse mass of the tree with its bilateral rows G held rigid: the enabled loop constraints and
    // each transmission as its ratio n v_in - v_out = 0 (so a belt reflects J / n^2). Infinite when the point cannot
    // move (lambda_max at or below 1e-10 of lambda_max(J H^-1 J^T), its bound: the projection's round-off); a
    // non-finite J W J^T is InvalidModelError (invariant 7). The lowest m_eff over directions, the one the approach
    // energy share K_n h^2 / m_eff is largest for.
    [[nodiscard]] double effective_mass(const Eigen::VectorXd& q, Eigen::Index body, const Eigen::Vector3d& point) const;

    StepHealth step(Integrator& integrator, State& state);
    // Static start (ENG-054, static_start.hpp): moves state to the static equilibrium of its pose with the model, the
    // pending inputs and the joint drives as they stand, v = 0, t unchanged. Throws SolverNonConvergenceError naming
    // the coordinate with the largest residual when it does not converge, leaving state as it was.
    StaticStartResult static_start(State& state);
    // Held step (ENG-054, a static start's first step): the state stays at its pose with v = 0 and t advances by h; the
    // outputs are the pose's at rest (reactions by inverse dynamics with zero accelerations, no constraint, limit or
    // lock impulses), the inputs are cleared and the step counts as a step (evaluation starts, carried loads).
    StepHealth hold(State& state, double h);
    // "body b (name) dof d (velocity index i)" for a velocity index, as the static start's error names it.
    [[nodiscard]] std::string coordinate_label(Eigen::Index dof) const;
    [[nodiscard]] const MultibodyOutputs& outputs() const noexcept;

    struct Kinematics;
    struct ConstraintRows;

private:
    [[nodiscard]] Kinematics kinematics(const Eigen::VectorXd& q, const Eigen::VectorXd& v) const;
    // Kinematics memo (brief M4-P2b): the kinematics at a state, and the constraint rows and the mass matrix at its
    // q, are computed once and reused, keyed by bitwise equality of q and v (the tier's same_state idiom); the 16
    // most recently used states are kept. Kinematics' world, up and subspace depend on q alone, so a caller that
    // reads only those (rows) takes an entry with the same q and any v. Kinematics depends on q, v and the
    // construction only; the rows also on constraint_enabled_ and the mass matrix on inertia_ and the body masses:
    // their writers (disable_constraint, release_load of a constraint, set_body_mass) clear the memo.
    struct KinematicsEntry {
        Eigen::VectorXd q;
        Eigen::VectorXd v;
        std::shared_ptr<const Kinematics> kin;
        std::shared_ptr<const std::vector<ConstraintRows>> rows;
        std::shared_ptr<const Eigen::MatrixXd> mass;
    };
    [[nodiscard]] std::shared_ptr<KinematicsEntry> kinematics_entry(const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                                                    bool positions_only) const;
    [[nodiscard]] const std::vector<ConstraintRows>& entry_rows(KinematicsEntry& entry) const;
    [[nodiscard]] const Eigen::MatrixXd& entry_mass(KinematicsEntry& entry) const;
    // A copied provider gets its own entries (brief M4-P2c), so the two never fill the same entry's rows or mass;
    // the payloads already filled are immutable and stay shared. An entry holds what the original would compute at
    // its key with the model as it stands, which the copy has the same, so copying changes no bits.
    struct KinematicsMemo {
        KinematicsMemo() = default;
        KinematicsMemo(const KinematicsMemo& other);
        KinematicsMemo& operator=(const KinematicsMemo& other);
        KinematicsMemo(KinematicsMemo&& other) noexcept = default;
        KinematicsMemo& operator=(KinematicsMemo&& other) noexcept = default;
        ~KinematicsMemo() = default;
        std::vector<std::shared_ptr<KinematicsEntry>> entries;
    };
    mutable KinematicsMemo kinematics_memo_;
    int solve_constraint_rows(double t, double h, const Eigen::VectorXd& q, const Eigen::MatrixXd& system,
                              const Eigen::PartialPivLU<Eigen::MatrixXd>* factor, Eigen::VectorXd& v) const;
    [[nodiscard]] Eigen::MatrixXd mass_matrix(const Kinematics& kin) const;
    Eigen::VectorXd inverse_dynamics(const Kinematics& kin, const Eigen::VectorXd& qdd,
                                     const spatial::Vector6d& base_acceleration,
                                     const std::vector<spatial::Vector6d>& external, bool velocity_terms,
                                     std::vector<spatial::Vector6d>& body_forces) const;
    // The step just solved, as its implicit terms read it: the start configuration, the solved velocity (a Free root's
    // before its carry, record_free_transport), and h.
    struct SolvedStep {
        const Eigen::VectorXd& q;
        const Eigen::VectorXd& v;
        double h;
    };
    // Ropes at the force `solved` applied (rope.hpp, Force in the step), or, null, at kin's own state.
    [[nodiscard]] std::vector<spatial::Vector6d> applied_body_wrenches(const Kinematics& kin,
                                                                       const SolvedStep* solved = nullptr) const;
    [[nodiscard]] Eigen::VectorXd joint_spring_forces(const Eigen::VectorXd& q, const Eigen::VectorXd& v) const;
    [[nodiscard]] spatial::Matrix6Xd world_jacobian(const Kinematics& kin, Eigen::Index body) const;
    [[nodiscard]] ConstraintRows constraint_rows(const Kinematics& kin, Eigen::Index constraint) const;
    [[nodiscard]] std::vector<ConstraintRows> all_rows(const Kinematics& kin) const;
    // Which force of a rope, a contact, a payload weld and the air the outputs carry: the one a backward Euler step
    // applied, or the one at the step's start (a held step, whose velocity is zero throughout, and the second-order
    // tier, whose step is another equation; its contacts are its rows' impulse / h either way).
    enum class ForceReading : std::uint8_t { AsApplied, AtStart };
    void record_outputs(const State& before, const State& after, double h, ForceReading reading);
    // Contacts, air drag and payload welds of the step (null: at its start) into external and the outputs.
    void record_step_forces(const Kinematics& kin, const SolvedStep* solved, std::vector<spatial::Vector6d>& external);
    [[nodiscard]] TransmissionCoupling coupling(Eigen::Index transmission, const Eigen::VectorXd& q,
                                                const Eigen::VectorXd& v) const;
    void add_transmission_terms(const Eigen::VectorXd& q, const Eigen::VectorXd& v, DynamicsTerms& terms) const;
    [[nodiscard]] Eigen::MatrixXd point_jacobian(const Kinematics& kin, Eigen::Index body,
                                                 const Eigen::Vector3d& point) const;
    // Terms of the last evaluate as record_step_forces reads them: the law, the map from v to the rate it reads and
    // that rate at the step's start.
    struct ContactRecord {
        ContactOutput output;      // force at the start, or the second-order tier's
        ContactForce law;          // inactive: nothing in the step beyond output.force
        Eigen::MatrixXd jacobian;  // G = J_b(p) - J_a(p), 3 x nv
        Eigen::Vector3d rate = Eigen::Vector3d::Zero();
    };
    struct WeldRecord {
        PayloadOutput output;      // force at the start
        WeldForce law;             // zero once released
        Eigen::Vector3d point = Eigen::Vector3d::Zero();  // payload com, world
        spatial::Matrix6Xd jacobian;                      // g, [angular; com point]
        spatial::Vector6d rate = spatial::Vector6d::Zero();
    };
    struct DragRecord {
        DragForce law;
        Eigen::MatrixXd jacobian;  // of the reference point, 3 x nv
        Eigen::Vector3d rate = Eigen::Vector3d::Zero();
        // The bodies and world points the force acts at, each taking `share` of it: a body's com, or a rope segment's
        // ends (a half each; the world's half is in no body).
        double share = 1.0;
        std::vector<std::pair<Eigen::Index, Eigen::Vector3d>> points;
    };
    std::vector<ContactRecord> add_contact_terms(const Kinematics& kin, const Eigen::VectorXd& v,
                                                 DynamicsTerms& terms) const;
    void add_attachment_terms(const Kinematics& kin, const Eigen::VectorXd& v, DynamicsTerms& terms) const;
    // The default tier's Free update (ENG-011, briefs M4-E15, M4-E15b; derivation in multibody_provider.cpp, section
    // Dynamics).
    struct FreeTransport {
        Eigen::Index offset = 0;                              // the body's first velocity coordinate
        Eigen::Index body = 0;
        Eigen::Vector3d com = Eigen::Vector3d::Zero();         // body frame, m
        spatial::Vector6d force = spatial::Vector6d::Zero();  // the bias's transport part, body frame at the origin;
                                                              // zero unless moving
        bool moving = false;                                  // a velocity coordinate non-zero at the step start
    };
    void record_free_transport(const Eigen::VectorXd& v, DynamicsTerms& terms) const;
    void transport_free_velocities(double h, Eigen::VectorXd& v) const;
    struct RopePoint;
    struct StaticTrial;
    struct StaticSetup;
    [[nodiscard]] StaticTrial static_trial(double t, const Eigen::VectorXd& q, double step, const Eigen::MatrixXd& raw,
                                           const StaticSetup& setup);
    [[nodiscard]] Eigen::VectorXd static_residual(double t, const Eigen::VectorXd& q) const;
    [[nodiscard]] Eigen::MatrixXd static_tangent(double t, const Eigen::VectorXd& q, bool hold_ropes);
    StaticStartResult solve_static_start(State& state, bool hold_ropes);
    // What the start's errors call a coordinate: `coordinate_label`, a rope's node by the rope's name.
    [[nodiscard]] std::string start_label(Eigen::Index dof) const;
    // Each rope that ends on the coordinate's body and is slack at q, for the start's error; empty for none.
    [[nodiscard]] std::string slack_ropes_at(const Eigen::VectorXd& q, Eigen::Index dof) const;
    [[nodiscard]] std::vector<spatial::Vector6d> static_carried_loads_at(const Eigen::VectorXd& q) const;
    [[nodiscard]] RopePoint rope_point(const Kinematics& kin, Eigen::Index body, const Eigen::Vector3d& local,
                                       bool jacobian) const;
    [[nodiscard]] std::vector<RopePoint> rope_points(const Kinematics& kin, Eigen::Index rope, bool jacobian) const;
    [[nodiscard]] std::vector<RopeSegment> rope_segments(const std::vector<RopePoint>& points,
                                                         Eigen::Index rope) const;
    // F of every segment of a rope on its upper end (rope.hpp, Force in the step), zero outside the set: with `ends`,
    // the rope's points at the start configuration and the solved rates, as the step of h applied it; without, the
    // start's.
    [[nodiscard]] std::vector<Eigen::Vector3d> rope_forces(Eigen::Index rope, const std::vector<RopePoint>& points,
                                                           const std::vector<RopeSegment>& segments,
                                                           const std::vector<RopePoint>& ends, double h) const;
    // F . n per rope and segment, what a snap is judged by (rope.hpp, Snap); empty for a rope that never breaks.
    [[nodiscard]] std::vector<std::vector<double>> rope_pulls(const Kinematics& kin, const SolvedStep* solved) const;
    void add_rope_wrenches(const Kinematics& kin, const SolvedStep* solved,
                           std::vector<spatial::Vector6d>& wrenches) const;
    void add_rope_terms(const Kinematics& kin, DynamicsTerms& terms) const;
    void validate_drag_model() const;
    [[nodiscard]] std::vector<std::string> drag_owners() const;
    void add_drag_terms(const Kinematics& kin, const Eigen::VectorXd& v, DynamicsTerms& terms) const;
    // Per rope, per segment (from end first), a flag.
    using RopeFlags = std::vector<std::vector<std::uint8_t>>;
    // 1 when the segment's length at (q, v) is at or above its rest length.
    [[nodiscard]] RopeFlags rope_length_set(const Eigen::VectorXd& q, const Eigen::VectorXd& v) const;
    // The set to solve the step with after rope_set_ ended at `after`; rope_set_ itself when the two agree (rope.hpp,
    // Taut set; once a set has come back, A set that comes back).
    [[nodiscard]] RopeFlags rope_next_set(const State& before, const State& after, double h) const;
    [[nodiscard]] static double stretch_band(const RopePoint& a, const RopePoint& b, double h);
    // rope.hpp, Energy from nothing: of the step that began at time, the share made of energy (E, J) and the most a
    // segment that pulled turned, rad.
    struct RopeWork {
        double share = 0.0;
        double energy = 0.0;
        double turn = 0.0;
        double time = 0.0;
    };
    // A body a rope ends on and the force the rope pulled it with in the step, N.
    struct RopeEnd {
        Eigen::Index rope = -1;
        Eigen::Index body = -1;
        double pull = 0.0;
    };
    void weigh_ropes(const State& before, const State& after, double h);
    [[nodiscard]] double solve_loss(const Kinematics& start, const Kinematics& solved, Eigen::Index body) const;
    [[nodiscard]] std::string unresolved_rope(Eigen::Index rope, const RopeWork& work, double h) const;
    // A set came back: the segments that differ between the sets from first to last (those of the cycle) are judged by
    // their pull from here. Whether that changed the step's terms.
    bool rope_set_returned(std::vector<RopeFlags>::const_iterator first, std::vector<RopeFlags>::const_iterator last);
    [[nodiscard]] std::string judged_segments() const;
    // What a segment of the set pulls with in the step.
    [[nodiscard]] RopeStepForce rope_segment_pull(Eigen::Index rope, Eigen::Index segment, const RopeSegment& seg) const;
    // The velocity the step solved: v of its end, a Free root's before its carry.
    [[nodiscard]] Eigen::VectorXd solved_velocity(const State& after) const;
    // Whether segment s of rope r is taut in the step: the step's set while step() settles it, else seg's length.
    [[nodiscard]] bool rope_segment_in_set(Eigen::Index rope, Eigen::Index segment, const RopeSegment& seg) const;
    void setup_members_and_ropes();
    [[nodiscard]] std::vector<CarriedPair> carried_pairs(const Kinematics& kin,
                                                         const std::vector<spatial::Vector6d>& loads) const;
    void add_carried_wrenches(const Kinematics& kin, const std::vector<spatial::Vector6d>& loads,
                              std::vector<spatial::Vector6d>& wrenches) const;
    [[nodiscard]] std::vector<spatial::Vector6d> static_carried_loads(const Kinematics& kin) const;
    [[nodiscard]] Eigen::RowVectorXd carried_rate_row(const Kinematics& kin, const CarriedPair& pair) const;
    [[nodiscard]] double carried_mass(Eigen::Index joint) const;
    [[nodiscard]] Eigen::MatrixXd carried_mass_block(const Kinematics& kin) const;
    void add_carried_inertia_wrenches(const Kinematics& kin, const Eigen::VectorXd& qdd,
                                      const Eigen::VectorXd& before_v, double h,
                                      std::vector<spatial::Vector6d>& wrenches) const;
    [[nodiscard]] CarriedPair carried_pair_at_position(const Kinematics& kin, Eigen::Index joint, double s) const;
    [[nodiscard]] bool carried_moved(Eigen::Index joint, const CarriedPair& pair) const;
    void add_carried_momentum_force(const Kinematics& kin, const Eigen::VectorXd& v, DynamicsTerms& terms) const;
    void prepare_carried(const State& before, double h);
    void check_carried_stability(const State& before, double h);
    [[nodiscard]] std::string carried_subject(Eigen::Index member, Eigen::Index body) const;
    void compute_member_compliance(const Kinematics& kin, const Eigen::MatrixXd& modes,
                                   const Eigen::VectorXd& omega_squared, const Eigen::MatrixXd& modal_damping,
                                   double h);
    void record_carried_validity(const Kinematics& kin, const std::vector<CarriedPair>& pairs, const State& before,
                                 const State& after, double h);
    [[nodiscard]] Eigen::MatrixXd angular_jacobian(const Kinematics& kin, Eigen::Index body) const;
    void record_members_and_ropes(const State& before, const State& after, double h);
    // The evaluation starts as step counts (ENG-047, ENG-052): steps taken since load, and the first step index at or
    // after each start, fixed at the first step: n = max(0, ceil((start - t_0) / h - 1e-9)), t_0 and h that step's.
    [[nodiscard]] static std::int64_t start_step(double start, double t0, double h);
    std::int64_t step_index_ = 0;
    std::int64_t carried_start_step_ = 0;
    std::int64_t rope_start_step_ = 0;
    void check_constraint_change(Eigen::Index constraint) const;
    ModelChangeEvent release_load(LoadSource source, Eigen::Index target, double time);
    Eigen::Index release_payload(Eigen::Index body);
    void record_scheme_decay(const State& after, double h);
    // record_scheme_decay's LLT of H at the end state, kept while the next end state's H is bitwise the same matrix:
    // a configuration or mass change (set_body_mass, a carried mass) changes H and so refactors it (brief M4-P2b).
    // Empty until the first factorisation: a default-constructed LLT leaves its info unset, which copying the
    // provider would read (brief M4-P2c).
    Eigen::MatrixXd scheme_mass_;
    std::optional<Eigen::LLT<Eigen::MatrixXd>> scheme_llt_;
    void add_joint_friction(const Eigen::VectorXd& v, DynamicsTerms& terms) const;
    void add_joint_drives(const Eigen::VectorXd& q, const Eigen::VectorXd& v, DynamicsTerms& terms) const;
    void prepare_backlash();
    [[nodiscard]] double backlash_force(Eigen::Index dof, double q, double v) const;
    [[nodiscard]] Eigen::VectorXd acting_stiffness(const Eigen::VectorXd& q, const Eigen::VectorXd& v) const;
    void start_drive_cut(const State& before);
    bool change_drive_cut(const State& before, const State& after, double h);
    void push_drive_rows(const State& start, double h, UnilateralRows& rows) const;
    [[nodiscard]] Eigen::Index drive_index(Eigen::Index joint, Eigen::Index dof) const;
    [[nodiscard]] double drive_omega_squared(Eigen::Index body, Eigen::Index dof, const State& after,
                                             const Eigen::MatrixXd& inertia,
                                             const Eigen::LLT<Eigen::MatrixXd>& mass) const;

    struct LimitRow {
        Eigen::Index body = 0;
        Eigen::Index dof = 0;  // velocity index; the coordinate is the joint's single position
        Eigen::Index position = 0;
        double bound = 0.0;
        double sign = 1.0;  // +1 lower (q >= bound), -1 upper (q <= bound)
    };

    struct LockRow {
        Eigen::Index transmission = 0;
        Eigen::Index dof = 0;  // the shaft's velocity index
        double sign = 1.0;     // s: s omega >= 0 (ruling 48)
        bool bilateral = false;  // omega = 0, impulse of either sign
    };

    // E9 end-rate form (ENG-056, transmission.hpp (iv)): a transmission whose pass-1 end rate left the band takes its
    // efficiency loss as a torque of magnitude `loss` against `sign` in step()'s one re-solve, with a stop row
    // sign omega >= 0 whose impulse is capped at loss h.
    struct LossTorque {
        bool active = false;
        double sign = 1.0;
        double loss = 0.0;  // L = beta n abs(F), N m
    };

    struct LossRow {
        Eigen::Index transmission = 0;
        Eigen::Index dof = 0;
        double sign = 1.0;
        double loss = 0.0;
    };

    MultibodyModel model_;
    MultibodyConfig config_;
    std::optional<State> static_start_state_;  // the state static_start produced, when marked (ENG-055 start rule)
    std::vector<Eigen::Index> q_offset_;
    std::vector<Eigen::Index> v_offset_;
    std::vector<spatial::Transform> placement_;
    std::vector<spatial::Matrix6d> inertia_;
    Eigen::VectorXd stiffness_;  // joint springs per velocity DOF (ENG-051)
    Eigen::VectorXd damping_;
    Eigen::VectorXd rest_;
    std::vector<std::uint8_t> sprung_;  // per body: model springs on an aligned joint
    Eigen::VectorXd drive_stiffness_;   // per velocity DOF, added to the model spring (ENG-051, ruling 42)
    Eigen::VectorXd drive_damping_;
    Eigen::VectorXd drive_rest_;        // end-of-step rest
    std::vector<std::uint8_t> driven_;  // per velocity DOF
    Eigen::VectorXd backlash_;          // joint backlash per velocity DOF (ENG-015), m or rad
    std::vector<Eigen::Index> backlash_dofs_;  // velocity DOFs with a backlash above 0
    std::vector<Eigen::Index> dof_position_;   // position index per velocity DOF of a joint stating one, else -1
    std::vector<Transmission> couplings_;      // model transmissions, dead band in series with the output joint's
    // Per velocity DOF: flanks opened in the step in progress, read by add_joint_drives while drive_cut_active_.
    std::vector<std::uint8_t> drive_cut_;
    bool drive_cut_active_ = false;
    mutable Eigen::VectorXd drive_applied_;  // per velocity DOF, joint_drive_force (record_unilateral on the tier)
    Eigen::VectorXd friction_;          // Coulomb magnitude per velocity DOF (ENG-014)
    std::vector<LimitRow> limits_;      // in joint order, lower before upper (ENG-013)
    Eigen::Index nq_ = 0;
    Eigen::Index nv_ = 0;
    Eigen::VectorXd tau_;
    std::vector<spatial::Vector6d> wrench_;  // world-aligned [torque; force] at the center of mass
    std::vector<double> shaft_torque_;       // per transmission, cleared each step
    std::vector<double> slip_;               // per transmission, persistent
    // s per transmission, advanced by step(); the tier's evaluate_forces shifts it within a step (restored)
    mutable std::vector<double> slip_offset_;
    MultibodyOutputs outputs_;
    std::vector<std::uint8_t> constraint_enabled_;  // per constraint, persistent (ENG-033)
    std::vector<double> rope_rest_;                 // per rope, current rest length, m
    std::vector<std::uint8_t> rope_attached_;       // per rope, to_body attachment held
    std::vector<double> rope_held_tension_;         // per rope, RopeOutput::held_tension
    std::vector<std::vector<double>> rope_pulls_;   // rope_pulls of the step recorded last
    // The taut set of the step in progress (rope.hpp, Taut set), read by the rope terms only while rope_set_active_.
    // Mutable for the second-order tier only: its evaluations swap in their smooth set and restore it (brief
    // M4-E12b2, Part B); the default tier's code never writes it from a const member.
    mutable RopeFlags rope_set_;
    bool rope_set_active_ = false;
    RopeFlags rope_judged_;  // while a step's set has come back: the segments judged by their pull; else empty
    int rope_returns_ = 0;   // how often a set has come back in this step
    std::vector<RopeWork> rope_work_;   // per rope, of the step in progress; empty on the second-order tier
    std::vector<RopeWork> rope_worst_;  // per rope, the step of the largest share since load
    bool rope_run_returned_ = false;    // a set has come back in some step since load
    std::vector<ModelChangeEvent> pending_events_;  // listed in the next step's outputs
    struct CarriedJoint {
        Eigen::Index member = 0;
        Eigen::Index body = 0;
        std::vector<Eigen::Index> subtree;  // the body and its tree descendants: the carried mass m_c
    };
    std::vector<CarriedJoint> carried_;               // member order, then each member's carried order
    std::vector<spatial::Vector6d> carried_load_;     // per carried_, world-aligned [M about r_c; F] on the member
    bool carried_ready_ = false;                      // carried_load_ holds a reaction (else computed at step start)
    std::vector<CarriedLoadOutput> carried_stability_;  // per carried_, the lag's stability fields at load
    // per carried_, the base's floor: max over the joint's travel of C(s) W at load (member_loads.hpp, Definition (c))
    std::vector<double> carried_travel_floor_;
    void compute_travel_floor(const Kinematics& kin, const State& before, const std::vector<CarriedPair>& pairs);
    // Per member, at load (member_loads.hpp, Work and validity): node compliances and gravity deflection, empty for
    // a member that carries nothing; and the running work and validity state.
    struct MemberCompliance {
        Eigen::MatrixXd force;    // C_f, m/N
        Eigen::MatrixXd moment;   // C_m, m/(N m)
        Eigen::VectorXd gravity;  // d_g, m
        double window_periods = 0.0;    // N (member_loads.hpp, Validity)
        Eigen::Index bucket_steps = 1;  // b
    };
    std::vector<MemberCompliance> member_compliance_;
    // The base's sliding window per member: a fixed ring of 4 ceil(N) bucket maxima and the bucket being filled.
    struct MemberWindow {
        std::vector<double> buckets;
        std::size_t next = 0;      // the oldest bucket, overwritten when the current one is full
        Eigen::Index filled = 0;   // steps in the current bucket
        double current = 0.0;      // the current bucket's largest abs(u_qs), m
        double stored = 0.0;       // the largest over the ring, m
    };
    std::vector<MemberWindow> member_window_;
    // The momentum form (member_loads.hpp, Carried mass): s of each carried joint at the previous step's start, and
    // whether one exists; the force is added only while step() runs the integrator.
    std::vector<double> carried_previous_position_;
    std::vector<double> carried_start_position_;  // s at this step's start, from prepare_carried
    bool carried_has_previous_ = false;
    mutable bool carried_momentum_active_ = false;  // the tier's tier_evaluate clears it around evaluate (restored)
    double carried_step_ = 0.0;  // h of the step in progress, s
    std::vector<MemberOutput> member_validity_;  // the running fields of MemberOutput, per member
    // Written by the const step hooks for step(); single-threaded by ENG-023.
    mutable std::vector<Eigen::VectorXd> impulse_;
    mutable std::vector<ConstraintError> error_;
    mutable std::vector<double> limit_impulse_;    // per limits_ row, >= 0
    mutable Eigen::VectorXd limit_overshoot_;      // per velocity DOF
    mutable std::vector<LockRow> lock_rows_;       // from the last evaluate, transmission order (ruling 48)
    mutable std::vector<double> lock_impulse_;     // per lock_rows_ row, >= 0
    std::vector<LossTorque> loss_torque_;          // per transmission; active only in step()'s re-solve (ENG-056)
    mutable std::vector<LossRow> loss_rows_;       // from the last evaluate, transmission order
    mutable std::vector<double> loss_impulse_;     // per loss_rows_ row, in [0, loss h]
    ContactModel contact_model_;
    std::vector<Shape> contact_shapes_;
    std::vector<WeldAttachment> attachments_;
    mutable std::vector<ContactRecord> contact_cache_;  // from the last evaluate, or record_unilateral
    mutable std::vector<DragRecord> drag_cache_;        // from the last evaluate (ENG-053)
    mutable std::vector<WeldRecord> weld_cache_;        // from the last evaluate, attachments_ order
    // Second-order tier (brief M4-E12b): evaluate leaves contact and joint friction out while set (the tier's smooth
    // class); the contact records of the step's unilateral rows (UnilateralRows::records indexes them), cleared by
    // evaluate_smooth at each step's start.
    struct TierPoint {
        Eigen::Index pair = 0;   // geometry i * count + j
        Eigen::Index index = 0;  // the point's place in the pair's manifold
        Eigen::Index body_a = -1;
        Eigen::Index body_b = -1;
        ContactPoint point;
        ContactParameters parameters;
        Eigen::MatrixXd jacobian;  // G = J_b(p) - J_a(p), 3 x nv
        Eigen::Vector3d local = Eigen::Vector3d::Zero();  // the point in body a's frame (b's when a is the world)
        double reach = 0.0;  // a tenth of the moving geometry's half diagonal: points nearer are the same point
                             // (a tuned reach, docs/spec/eng.md; a point jumping farther is two rows for that step)
    };
    // A point's identity within a step: the pair and its place on the moving body, matched within reach.
    struct TierKey {
        Eigen::Index pair = 0;
        Eigen::Vector3d local = Eigen::Vector3d::Zero();
        std::int64_t key = 0;
    };
    [[nodiscard]] std::vector<TierPoint> tier_points(double t, const Eigen::VectorXd& q) const;
    // The tier's drag tangent (brief M4-E12b2 Part A): adds k J^T u_hat u_hat^T J per body and rope segment to D.
    void add_drag_tangent(const Eigen::VectorXd& q, const Eigen::VectorXd& v, DynamicsTerms& terms) const;
    // The tier's rope classes (brief M4-E12b2 Part B, M4-E12b2-fix): a segment taut at the step's start is smooth, a
    // slack one carries nothing; a segment whose state in the taut set step() read from the end (rope_set_) differs
    // from its start state is InvalidConfigError naming the rope, the segment and the time.
    void tier_rope_classes(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v) const;
    void tier_evaluate(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v, DynamicsTerms& terms) const;
    void tier_forces(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v, DynamicsTerms& terms,
                     bool tangent) const;
    // The tier's carried-joint terms (brief M4-E12b2 Part D): the lever-rule share's derivative in q through s in K,
    // and the continuous momentum form -B' v with its tangent in D (jacobians false: the force only).
    void add_carried_tier_terms(const Eigen::VectorXd& q, const Eigen::VectorXd& v, DynamicsTerms& terms,
                                bool jacobians) const;
    [[nodiscard]] Eigen::VectorXd tier_pair_force(const Kinematics& kin, const CarriedPair& pair, double force,
                                                  double moment) const;
    [[nodiscard]] bool carried_parent_fixed(const CarriedJoint& joint) const;
    // The world, or a body that only Fixed joints hold to it.
    [[nodiscard]] bool fixed_to_world(Eigen::Index body) const;
    mutable std::vector<std::vector<std::uint8_t>> tier_rope_smooth_;
    [[nodiscard]] std::int64_t tier_key(const TierPoint& point, const std::vector<std::int64_t>& taken) const;
    mutable bool tier_smooth_ = false;
    mutable std::vector<ContactOutput> tier_contacts_;
    mutable std::vector<TierKey> tier_keys_;
    // The start pose's points, collided once per step (evaluate_smooth clears them; keyed by the exact start q).
    mutable std::vector<TierPoint> tier_start_points_;
    mutable Eigen::VectorXd tier_start_q_;
    // The start of the tier's step in progress (evaluate_smooth): evaluate_forces moves a slipping transmission's
    // offset with the shaft from its q (brief M4-E12b2 Part C).
    mutable double tier_step_t_ = 0.0;
    mutable Eigen::VectorXd tier_step_q_;
    mutable Eigen::VectorXd tier_step_v_;
    // E10's stop row on the tier (Part C): it acted (impulse > 0) in the last recorded solve; latched per step start
    // as a class change for the next step (smooth_class_changed).
    mutable bool tier_loss_acted_ = false;
    mutable bool tier_loss_changed_ = false;
    mutable std::vector<FreeTransport> free_transport_;         // from the last evaluate, per Free root leaf
    mutable Eigen::VectorXd free_carry_;   // v change by the last carry (empty: none since the last evaluate)
    mutable bool free_split_ = false;      // solve_constraints ran on the last evaluate (the default tier's step)
};

}  // namespace mechsim::engine
