#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "mechsim/kernel/physics_adapter.hpp"
#include "mechsim/kernel/physics_types.hpp"
#include "mechsim/kernel/time.hpp"

namespace mechsim::physics::native {

// A model change the engine applied in a step (ENG-031 to ENG-035, ENG-047), in neutral terms: kind is one of
// spring_offset, spring_stiffness, constraint_disabled, load_released, rope_snapped, payload_attached, payload_mass;
// source (load_released) is constraint, rope or payload. Indices are neutral (bodies, constraints, members, ropes).
struct ModelChangeRecord {
    std::string kind;
    std::string source;
    long long target = -1;
    long long index = -1;
    double value = 0.0;
    double limit = 0.0;
    double time = 0.0;  // s
};

// The largest scheme decay pi omega h the engine published for one driven joint over the run (rulings 44, 45): the
// driven mode is known only at run time, since the drive stiffness is the controller's. joint is the neutral index.
struct DrivenSchemeDecay {
    std::size_t joint = 0;
    double decay = 0.0;
};

// The run's DrivenSchemeDecay values, shared: a caller that takes it before handing the adapter to a party reads the
// numbers after the run whatever has become of the adapter (no handle to the adapter itself).
struct DrivenSchemeDecayRecord {
    std::vector<DrivenSchemeDecay> values;
};

// E9 (ENG-056, brief M4-E10 fix round 2; engine transmission.hpp (iv)): per transmission, summed over the engine steps
// ending at or after MultibodyConfig::carried_evaluation_start (the case's evaluation start), error = the
// TransmissionOutput::efficiency_loss_error bound B (J) and energy = the efficiency_loss_energy E applied (J); a
// transmission enters the record at its first re-solved step. The record carries no limit: the run line, stated when
// B exceeds 0.05 E, is decided in Python (`EFFICIENCY_LOSS_ERROR_LIMIT`, mechsim/physics/native/translate.py, the one
// source; PHY-031 states the same value).

struct EfficiencyDamping {
    std::size_t transmission = 0;
    double error = 0.0;
    double energy = 0.0;
};

// The run's EfficiencyDamping values in transmission order, shared like the decay record.
struct EfficiencyDampingRecord {
    std::vector<EfficiencyDamping> values;
};

// Per member, document order (ENG-052, PHY-035): the run's largest carried-joint deflection and the lag's stability
// at load (the carried joint closest to its boundary: r, omega h; the largest per-step factor), shared like the decay
// record so it outlives the adapter. A member that carries nothing, or whose parent is fixed across it, holds zeros.
// The validity fields (brief M3-E7c, ruling 69; member_loads.hpp, Work and validity) are the engine's last
// MemberOutput values: the pair's work since load, the largest rerouted force and quasi-static deflection, the
// largest dynamic ratio with its foot position, floor, window peak and sample, and whether and from when the
// one-way result is not valid. The kernel's types do not carry
// them: this record is the only route out.
struct CarriedMemberRecord {
    double deflection = 0.0;   // m
    double lag_ratio = 0.0;
    double lag_omega_h = 0.0;
    double lag_factor = 0.0;
    double work = 0.0;               // J
    double peak_force = 0.0;         // N
    double peak_quasi_static = 0.0;  // m
    double peak_ratio = 0.0;
    bool unresolved = false;
    double unresolved_time = 0.0;  // s, engine time of the first flagged step
    // At the step of peak_ratio (member-wide, ruling 77): the foot position, the window peak and the largest nodal
    // deflection relative to the own-weight shape; the floor over the travel is constant.
    double peak_position = 0.0;             // m
    double static_floor = 0.0;              // m
    double peak_window_peak = 0.0;          // m
    double peak_relative_deflection = 0.0;  // m
};
struct CarriedRecord {
    std::vector<CarriedMemberRecord> members;
    // Whether the engine's check of the carried loads takes `count` engine steps per adapter step (at least 1) at this
    // run's start, asked of the engine with the first step's state and drives; empty before the first step and where no
    // member carries (every count is then taken).
    std::function<bool(int)> takes;
};

// Static start (ENG-054, PHY-038): requested by the document's `static_start` true. The first adapter step is held
// (the start pose at rest, time advancing); the solve runs at the start of the second, with the drives published at
// tick 0, then that step integrates. coordinate is the engine's label of the coordinate that moved most; largest_change
// its change, m or rad; residual the largest balanced generalized force left, N or N m; undriven the transmission
// shafts (neutral body names) that had no enabled drive in the solve, solved free. Shared like the other records.
struct StaticStartRecord {
    bool requested = false;
    bool applied = false;
    int iterations = 0;
    double largest_change = 0.0;
    std::string coordinate;
    double residual = 0.0;
    std::vector<std::string> undriven;
};

// The run's integrator tier (TST-051, PHY-038, PHY-039; ADR 0017): integrator "backward_euler" (rho_inf 0) or
// "generalized_alpha"; steps the engine steps since load; class_changes and restarts the sums of the engine's
// StepHealth counts (always 0 on backward Euler); gravity_omega the engine's gravity mode at the start pose (rad/s,
// computed on the tier only); largest_rate the largest angular rate of a neutral body's joint over the run (rad/s, on
// the tier only); h the engine step (s); bias_bound the x_b above which the gravity mode is refused at load (half the
// bias-lag stability bound at rho_inf 0.5); balanced_start true when the tier's first step started from a marked static
// start (the engine's static_start_applied). Shared like the other records, reset by load.
// The default tier's contact activation line (PHY-039 (6), round 7 ruling 30, brief M5-E17): per neutral body that
// carries a contact shape, its own mass and the engine's m_eff (MultibodyProvider::effective_mass at the start pose, the
// lowest over its shapes' reference points; infinite when none can move), with the engine step h and the contact
// model's largest K_n; the line itself is written by mechsim/physics/native/translate.py. Shared, reset by load.
struct ContactMass {
    std::int64_t body = 0;
    double mass = 0.0;
    double effective_mass = 0.0;
};

struct ContactActivationRecord {
    double h = 0.0;
    double stiffness = 0.0;
    std::vector<ContactMass> bodies;
};

struct TierRecord {
    std::string integrator = "backward_euler";
    double rho_inf = 0.0;
    std::int64_t steps = 0;
    std::int64_t class_changes = 0;
    std::int64_t restarts = 0;
    double gravity_omega = 0.0;
    double largest_rate = 0.0;
    double h = 0.0;
    double bias_bound = 0.0;
    bool balanced_start = false;
};

// What the run's report says of its ropes (PHY-041, PHY-036), per rope in document order, over the engine steps since
// load: the steps its taut set came back in and the start time of the first (rope.hpp, A set that comes back); the
// largest share of the energy of its own motion and stretch one step made from nothing, the start time of that step and
// the most a segment that pulled turned in it (rad), and the steps above limit, the engine's rope_energy_limit
// (rope.hpp, Energy from nothing); the engine's held tension, the largest force it did not let snap the rope before the
// evaluation start (N, 0 without one). steps are the engine's steps, h the engine step (s). Shared like the other
// records, reset by load.
struct RopeReport {
    std::int64_t returned_steps = 0;
    double first_return = 0.0;
    double share = 0.0;
    double share_time = 0.0;
    double turn = 0.0;
    std::int64_t steps_over = 0;
    double held_tension = 0.0;
};

struct RopeRecord {
    std::int64_t steps = 0;
    double h = 0.0;
    double limit = 0.0;
    std::vector<RopeReport> ropes;
};

// Own-engine adapter (PHY-020, ADR 0013, ADR 0014): MultibodyProvider stepped by SemiImplicitEuler. load() parses
// the engine model document mechsim/physics/native/translate.py writes into PreparedModel::neutral_model_json;
// engine_artifact must be empty. Every engine error ends the run as AdapterError (PHY-009, invariant 7).
class NativeAdapter final : public kernel::PhysicsAdapter {
public:
    NativeAdapter();
    ~NativeAdapter() override;
    NativeAdapter(const NativeAdapter&) = delete;
    NativeAdapter& operator=(const NativeAdapter&) = delete;
    NativeAdapter(NativeAdapter&&) = delete;
    NativeAdapter& operator=(NativeAdapter&&) = delete;

    [[nodiscard]] std::span<const std::string> supported_elements() const override;
    void load(const kernel::PreparedModel& prepared, const kernel::Rate& physics_rate) override;
    void reset() override;
    void step() override;

    [[nodiscard]] const kernel::PhysicsOutputs& outputs() const override;
    [[nodiscard]] kernel::PhysicsHealth health() const override;

    void set_inputs(const kernel::PhysicsInputs& inputs) override;

    void set_spring_offset(std::size_t spring, double offset) override;
    void set_spring_stiffness(std::size_t spring, double stiffness) override;
    void disable_constraint(std::size_t constraint) override;
    void release_load(std::size_t load) override;
    void set_payload_mass(std::size_t payload, double mass) override;
    void set_payload_attachment(std::size_t payload, std::size_t body) override;
    void set_transmission_slip(std::size_t transmission, double fraction) override;

    // "backward_euler" (SemiImplicitEuler with implicit springs and dampers, ADR 0013 A) or "generalized_alpha" (the
    // second-order tier, ADR 0017, from the document's `integrator`) and the step, s (PHY-031, PHY-038).
    [[nodiscard]] std::string integrator() const;
    [[nodiscard]] double timestep() const;
    // Model changes of the last step(), each delivered once (outputs().events of the engine, collected per step).
    [[nodiscard]] const std::vector<ModelChangeRecord>& events() const;
    // Per rope after the last step: tension of every segment from the from end, N (PHY-004).
    [[nodiscard]] std::vector<std::vector<double>> rope_segment_tensions() const;
    // Per rope after the last step: the load-end segment's tension, N (PHY-004).
    [[nodiscard]] std::vector<double> rope_load_end_tensions() const;
    // Per joint that carried an enabled drive since load, in joint order: the largest scheme decay of any engine step.
    [[nodiscard]] std::vector<DrivenSchemeDecay> driven_scheme_decay() const;
    // The same values as a shared record that outlives the adapter; reset by each load.
    [[nodiscard]] std::shared_ptr<const DrivenSchemeDecayRecord> scheme_decay_record() const;
    // Per re-solved transmission since the evaluation start: the summed loss-energy bound and loss energy, as a shared
    // record that outlives the adapter; reset by each load (E9).
    [[nodiscard]] std::shared_ptr<const EfficiencyDampingRecord> efficiency_damping_record() const;
    // Per member, in document order: the largest deflection of a carried joint's foot point over every engine step
    // since load, m (ENG-052: the position error the carried joint ignores; 0 for a member that carries none).
    [[nodiscard]] std::vector<double> carried_deflection() const;
    // The same deflections with the lag's stability, as a shared record: take it before PhysicsParty takes the
    // adapter, read it after the run.
    [[nodiscard]] std::shared_ptr<const CarriedRecord> carried_record() const;
    // The static start of this load (ENG-054): requested, then applied by the first step(); reset by each load.
    [[nodiscard]] std::shared_ptr<const StaticStartRecord> static_start_record() const;
    // The integrator tier of this load and its run counts (PHY-038, PHY-039); reset by each load.
    [[nodiscard]] std::shared_ptr<const TierRecord> tier_record() const;
    // What the report says of this load's ropes (PHY-041, PHY-036); reset by each load.
    [[nodiscard]] std::shared_ptr<const RopeRecord> rope_record() const;
    // The contact activation line's numbers at this load's start pose (PHY-039 (6)); reset by each load.
    [[nodiscard]] std::shared_ptr<const ContactActivationRecord> contact_activation_record() const;

private:
    struct Engine;

    [[nodiscard]] Engine& engine(const char* operation) const;
    static void apply_inputs(Engine& e, const kernel::PhysicsInputs& inputs);
    static void clear_drives(Engine& e);
    static void set_substep_rests(Engine& e, int sub);
    static void keep_scheme_decay(Engine& e);
    static void keep_efficiency_damping(Engine& e);
    static void keep_tier(Engine& e);
    static void keep_ropes(Engine& e, double start);
    static void apply_static_start(Engine& e);
    static void keep_carried_start(Engine& e, bool held);

    std::vector<std::string> supported_;
    std::unique_ptr<Engine> engine_;
    std::shared_ptr<DrivenSchemeDecayRecord> decay_record_ = std::make_shared<DrivenSchemeDecayRecord>();
    std::shared_ptr<EfficiencyDampingRecord> efficiency_record_ = std::make_shared<EfficiencyDampingRecord>();
    std::shared_ptr<CarriedRecord> carried_record_ = std::make_shared<CarriedRecord>();
    std::shared_ptr<StaticStartRecord> static_start_record_ = std::make_shared<StaticStartRecord>();
    std::shared_ptr<TierRecord> tier_record_ = std::make_shared<TierRecord>();
    std::shared_ptr<RopeRecord> rope_record_ = std::make_shared<RopeRecord>();
    std::shared_ptr<ContactActivationRecord> contact_record_ = std::make_shared<ContactActivationRecord>();
    kernel::PhysicsOutputs empty_;
};

}  // namespace mechsim::physics::native
