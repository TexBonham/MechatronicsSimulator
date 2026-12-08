#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "mechsim/kernel/physics_types.hpp"
#include "mechsim/signals/component_base.hpp"

namespace mechsim::signals {

// Catalog type step_dir_driver.
struct StepDirDriverParams {
    std::int64_t microsteps = 1;
    bool enable_active_high = true;
};

// Inputs `step` (pulses this tick), `dir`, `enable` (levels, from pin outputs), `vmot` (V, motor rail).
// Outputs `full_steps` = pulses / microsteps, `direction` and `enabled` latched levels, `supply` = vmot passed to
// the coils (SIG-012, SIG-013).
class StepDirDriver final : public BuiltinComponent {
public:
    // Throws SignalConfigError unless 1 <= microsteps <= 256.
    StepDirDriver(std::string instance, StepDirDriverParams params);

    void sample(const PhysicalState& state) override;
    void latch_outputs() override;

private:
    StepDirDriverParams params_;
};

struct TorqueSpeedPoint {
    double speed = 0.0;   // rad/s
    double torque = 0.0;  // N m
};

// Piecewise-linear pull-out curve. Speeds strictly increasing from 0, torques finite and non-negative. Above the last
// speed no torque is available: the curve does not say the motor can follow there.
class TorqueSpeedTable {
public:
    // Throws SignalConfigError on an empty, unordered or non-finite table or one not starting at speed 0.
    explicit TorqueSpeedTable(std::vector<TorqueSpeedPoint> points);
    [[nodiscard]] double available(double speed) const;  // at |speed|

private:
    std::vector<TorqueSpeedPoint> points_;
};

// Catalog type stepper_behavioral, tier 1 (behavioral), a position-commanded actuator whose electromagnetic hold is a
// joint drive physics applies implicitly (SIG-033, PHY-034). joint is the shaft joint's neutral index: the stepper
// reads its coordinate (joint_positions) and the drive torque physics applied on it (joint_drive_torques), and drives
// it. transmission selects the shaft's transmission in the published state (checked to exist). rotor_inertia is the
// catalog instance's parameter, the one source the builder also copies into the shaft body; with shaft_axial_inertia
// given, the two must agree to rotor_inertia_tolerance relative, else construction throws SignalConfigError naming
// both (SIG-037).
struct BehavioralStepperParams {
    double step_angle = 0.0;     // rad per full step
    double rotor_inertia = 0.0;  // kg m^2
    double holding_torque = 0.0;  // N m
    double damping = 1e-4;        // N m s/rad, placeholder (sig.md open parameters)
    std::vector<TorqueSpeedPoint> torque_speed;
    std::size_t joint = 0;
    std::size_t transmission = 0;
    std::optional<double> shaft_axial_inertia;  // kg m^2
    std::string shaft_body;
};

inline constexpr double rotor_inertia_tolerance = 1e-9;
inline constexpr double detent_stiffness_floor = 0.05;  // K_t floor as a fraction of K_hold

// The sinusoidal detent tau(delta) = holding sin(pi delta / (2 step_angle)) on delta = theta_cmd - theta, linearized
// at delta for the implicit drive (SIG-033): stiffness K_t = K_hold cos(pi delta / (2 step_angle)), floored at
// detent_stiffness_floor K_hold, K_hold = pi holding / (2 step_angle); offset = tau / K_t, so the drive's rest theta +
// offset makes the linear spring's torque at theta equal tau. delta = 0 gives K_hold and offset 0. holding 0 gives
// stiffness 0 and offset 0.
struct DetentTangent {
    double torque = 0.0;     // N m
    double stiffness = 0.0;  // N m/rad
    double offset = 0.0;     // rad
};
[[nodiscard]] DetentTangent detent_tangent(double holding_torque, double step_angle, double delta);
inline constexpr double pull_out_steps = 2.0;  // |theta_cmd - theta| beyond which synchronism is lost
// Relative margin on the one-step slip bound: a shaft moving exactly one step per tick is not out of synchronism
// through the rounding of its backward difference.
inline constexpr double slip_rounding = 1e-9;

// Inputs `full_steps`, `direction`, `enabled`, `supply` (from the driver). Outputs `torque` (N m, the drive torque
// physics applied on the shaft in the step just taken, read back), `stalled` (level), `missed_steps` (full steps this
// tick) (SIG-032, SIG-033).
// Per tick: theta_cmd += n step_angle (n = +-full_steps), omega = (theta - theta_last) / dt, predicted shaft angle
// theta_p = theta + omega dt and lead delta_p = theta_cmd - theta_p. Pull-out when |delta_p| > pull_out_steps step
// angles or |drive torque| > table(|omega|): theta_cmd re-synchronizes to the step nearest theta_p on its grid, the
// lost steps are missed, and stalled is set (a whole step lost, commanded steps or not). Then the drive {joint, rest theta_p +
// offset, stiffness K_t, damping} is published, the tangent of the sinusoidal detent at delta_p (detent_tangent):
// exact in steady tracking, where delta_p is the end-of-tick lead, and at rest. While the slip s = omega dt - n'
// step_angle (the shaft's travel over the last tick less the n' steps applied in it, 0 when disabled) exceeds one
// step angle (by more than slip_rounding relative) the motor is out
// of synchronism: theta_cmd re-synchronizes to the step nearest theta_p every tick (lost steps missed, stalled when
// a whole step was lost, commanded steps or not) and the drive brakes, rest theta_p - sign(s) step_angle, stiffness
// table(|omega|) / step_angle (scaled by a stall fault), so its torque at theta_p is the curve's torque against the
// slip and, with nothing commanded, it never adds energy; tracking resumes once |s| <= one step angle. Disabled or no supply: the drive is disabled, theta_cmd
// follows theta, commanded steps are missed and stalled is set. Faults (SIG-034): stall scales holding (so the detent)
// and the table by fraction; slip misses fraction of the commanded steps.
class BehavioralStepper final : public BuiltinComponent {
public:
    // Throws SignalConfigError on a non-positive step angle, a negative inertia, holding torque or damping, or a bad
    // table.
    BehavioralStepper(std::string instance, BehavioralStepperParams params);

    void sample(const PhysicalState& state) override;
    void latch_outputs() override;
    [[nodiscard]] std::span<const kernel::JointDrive> joint_drives() const override;

private:
    BehavioralStepperParams params_;
    TorqueSpeedTable table_;
    double drive_torque_ = 0.0;
    double theta_ = 0.0;
    double theta_last_ = 0.0;
    double theta_cmd_ = 0.0;
    double last_steps_ = 0.0;
    bool primed_ = false;
    std::vector<kernel::JointDrive> drive_;
};

}  // namespace mechsim::signals
