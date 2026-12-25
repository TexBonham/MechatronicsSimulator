#include "mechsim/physics/native/native_adapter.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "json.hpp"
#include "mechsim/engine/contact.hpp"
#include "mechsim/engine/drag.hpp"
#include "mechsim/engine/dynamics_provider.hpp"
#include "mechsim/engine/engine_error.hpp"
#include "mechsim/engine/integrator.hpp"
#include "mechsim/engine/lumped_beam.hpp"
#include "mechsim/engine/member_loads.hpp"
#include "mechsim/engine/multibody_model.hpp"
#include "mechsim/engine/multibody_provider.hpp"
#include "mechsim/engine/rope.hpp"
#include "mechsim/engine/state.hpp"
#include "mechsim/engine/static_start.hpp"
#include "mechsim/engine/step_config.hpp"
#include "mechsim/engine/transmission.hpp"

namespace mechsim::physics::native {

namespace eng = mechsim::engine;
using kernel::AdapterError;

// ===== Supported elements ===============================================
// Mirrored by mechsim/physics/native/translate.py SUPPORTED_ELEMENTS (tests/unit/test_native_translation.py checks).
namespace {

constexpr std::array<std::string_view, 22> supported_kinds{
    "body",
    "joint.revolute",
    "joint.prismatic",
    "joint.fixed",
    "joint.planar",
    "joint.spherical",
    "joint.free",
    "shape.sphere",
    "shape.capsule",
    "shape.box",
    "shape.cylinder",
    "shape.convex_hull",
    "shape.plane",
    "constraint.point",
    "constraint.hinge",
    "contacts",
    "lumped_member",
    "transmission.belt_pulley",
    "transmission.lead_screw",
    "transmission.gear_pair",
    "rope",
    "drag",
};
// ===== End supported elements ===========================================

constexpr std::string_view model_format = "mechsim-native-1";

// ===== Helpers ===========================================================

template <typename T>
const T& item(const std::vector<T>& items, Eigen::Index i) {
    return items[static_cast<std::size_t>(i)];
}

template <typename T>
T& item(std::vector<T>& items, Eigen::Index i) {
    return items[static_cast<std::size_t>(i)];
}

Eigen::Index index_of(std::size_t n) { return static_cast<Eigen::Index>(n); }

Eigen::Vector3d vec3(const json::Value& value, std::string_view what) {
    const std::vector<json::Value>& a = value.array(what);
    if (a.size() != 3) {
        throw json::ParseError(std::string(what) + ": expected 3 numbers");
    }
    return {a[0].number(what), a[1].number(what), a[2].number(what)};
}

Eigen::Quaterniond quat(const json::Value& value, std::string_view what) {
    const std::vector<json::Value>& a = value.array(what);
    if (a.size() != 4) {
        throw json::ParseError(std::string(what) + ": expected 4 numbers, w first");
    }
    return {a[0].number(what), a[1].number(what), a[2].number(what), a[3].number(what)};
}

Eigen::VectorXd vecx(const json::Value& value, std::string_view what) {
    const std::vector<json::Value>& a = value.array(what);
    Eigen::VectorXd out(index_of(a.size()));
    for (std::size_t i = 0; i < a.size(); ++i) {
        out[index_of(i)] = a[i].number(what);
    }
    return out;
}

eng::JointType joint_type(const std::string& name) {
    if (name == "revolute") {
        return eng::JointType::Revolute;
    }
    if (name == "prismatic") {
        return eng::JointType::Prismatic;
    }
    if (name == "fixed") {
        return eng::JointType::Fixed;
    }
    if (name == "planar") {
        return eng::JointType::Planar;
    }
    if (name == "spherical") {
        return eng::JointType::Spherical;
    }
    if (name == "free") {
        return eng::JointType::Free;
    }
    throw json::ParseError("joint type '" + name + "': not a neutral joint type");
}

eng::TransmissionType transmission_type(const std::string& name) {
    if (name == "belt_pulley") {
        return eng::TransmissionType::BeltPulley;
    }
    if (name == "lead_screw") {
        return eng::TransmissionType::LeadScrew;
    }
    if (name == "gear_pair") {
        return eng::TransmissionType::GearPair;
    }
    throw json::ParseError("transmission type '" + name + "': unknown");
}

eng::BeamEnds beam_ends(const std::string& name) {
    if (name == "cantilever") {
        return eng::BeamEnds::Cantilever;
    }
    if (name == "simply_supported") {
        return eng::BeamEnds::SimplySupported;
    }
    if (name == "clamped") {
        return eng::BeamEnds::Clamped;
    }
    throw json::ParseError("member ends '" + name + "': unknown");
}

Eigen::Matrix3d matrix3(const json::Value& value, const std::string& what) {
    const Eigen::VectorXd numbers = vecx(value, what);
    if (numbers.size() != 9) {
        throw json::ParseError(what + " takes 9 numbers, row major");
    }
    Eigen::Matrix3d m;
    for (Eigen::Index r = 0; r < 3; ++r) {
        for (Eigen::Index c = 0; c < 3; ++c) {
            m(r, c) = numbers[(r * 3) + c];
        }
    }
    return m;
}

// A breakable fastening's weld (INT-030): explicit gains written by the build, rotational tensors in the held body's
// frame; frequency is the one the gains were computed with (the weld's own frequency is then unused by the engine).
struct WeldEntry {
    double frequency = eng::WeldAttachment::default_frequency;
    std::optional<eng::WeldGains> gains;
};

WeldEntry weld_entry(const json::Value& payload) {
    WeldEntry entry;
    if (!payload.has("weld")) {
        return entry;
    }
    const json::Value& w = payload.at("weld");
    entry.frequency = w.at("frequency").number("payload weld frequency");
    eng::WeldGains gains;
    gains.stiffness = w.at("stiffness").number("payload weld stiffness");
    gains.damping = w.at("damping").number("payload weld damping");
    gains.rotational_stiffness = matrix3(w.at("rotational_stiffness"), "payload weld rotational_stiffness");
    gains.rotational_damping = matrix3(w.at("rotational_damping"), "payload weld rotational_damping");
    entry.gains = gains;
    return entry;
}

eng::ContactParameters contact_parameters(const json::Value& value) {
    eng::ContactParameters p;
    p.stiffness = value.at("stiffness").number("contact stiffness");
    p.damping = value.at("damping").number("contact damping");
    p.friction = value.at("friction").number("contact friction");
    return p;
}

kernel::PowerFlow power_flow(eng::PowerFlow flow) {
    switch (flow) {
        case eng::PowerFlow::Static:
            return kernel::PowerFlow::Static;
        case eng::PowerFlow::Forward:
            return kernel::PowerFlow::Forward;
        case eng::PowerFlow::Backward:
            return kernel::PowerFlow::Backward;
        case eng::PowerFlow::Locked:
            return kernel::PowerFlow::Locked;
    }
    return kernel::PowerFlow::Static;
}

std::string change_kind(eng::ModelChange kind) {
    switch (kind) {
        case eng::ModelChange::SpringOffset:
            return "spring_offset";
        case eng::ModelChange::SpringStiffness:
            return "spring_stiffness";
        case eng::ModelChange::ConstraintDisabled:
            return "constraint_disabled";
        case eng::ModelChange::LoadReleased:
            return "load_released";
        case eng::ModelChange::RopeSnapped:
            return "rope_snapped";
        case eng::ModelChange::PayloadAttached:
            return "payload_attached";
        case eng::ModelChange::PayloadMass:
            return "payload_mass";
    }
    return "unknown";
}

std::string load_source(eng::LoadSource source) {
    switch (source) {
        case eng::LoadSource::Constraint:
            return "constraint";
        case eng::LoadSource::Rope:
            return "rope";
        case eng::LoadSource::Payload:
            return "payload";
    }
    return "unknown";
}

kernel::Vec3 to_vec3(const Eigen::Vector3d& v) { return {v.x(), v.y(), v.z()}; }

// A body index read from the model document (invariant 7): in [0, count), or -1 (the world) where allowed; anything
// else is a ParseError naming the field.
Eigen::Index body_index(const json::Value& value, const std::string& what, std::size_t count, bool world) {
    const int index = value.integer(what);
    if (index == -1 && world) {
        return -1;
    }
    if (index < 0 || static_cast<std::size_t>(index) >= count) {
        std::string range = "[0, " + std::to_string(count) + ")";
        if (world) {
            range = "-1 (world) or " + range;
        }
        throw json::ParseError(what + ": index " + std::to_string(index) + " outside " + range);
    }
    return index;
}

kernel::BodyState body_state(const eng::BodyOutput& pose) {
    kernel::BodyState s;
    s.position = to_vec3(pose.position);
    s.orientation = {pose.orientation.w(), pose.orientation.x(), pose.orientation.y(), pose.orientation.z()};
    s.angular_velocity = to_vec3(pose.spatial_velocity.head<3>());
    s.linear_velocity = to_vec3(pose.origin_velocity);
    return s;
}

// ===== Joint extras ======================================================
// Joint spring changes (ENG-031, ENG-032 on joint springs), implicit through K so the integrator solves them at the
// step's end state (backward Euler, ADR 0013 A): the engine applies -K0 (q - rest0); the change to K1 and
// rest0 + offset adds -(K1 - K0)(q - rest0) + K1 offset with stiffness K1 - K0 (the total stays K1 >= 0). Joint
// limits, joint friction and joint drives are the engine's (ENG-013, ENG-014, ENG-051; ruling 37).
struct DofExtras {
    Eigen::Index q_index = -1;
    double base_stiffness = 0.0;
    double base_rest = 0.0;
    double stiffness = 0.0;
    double offset = 0.0;
};

struct Extras {
    std::vector<DofExtras> dofs;  // per engine velocity DOF
};

class ExtendedProvider final : public eng::DynamicsProvider {
public:
    ExtendedProvider(const eng::DynamicsProvider& inner, const Extras& extras) : inner_(inner), extras_(extras) {}

    [[nodiscard]] Eigen::Index position_size() const override { return inner_.position_size(); }
    [[nodiscard]] Eigen::Index velocity_size() const override { return inner_.velocity_size(); }

    void evaluate(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                  eng::DynamicsTerms& terms) const override {
        inner_.evaluate(t, q, v, terms);
        add_extras(q, terms, true);
    }

    // The second-order tier's evaluations (PHY-038): the extras are smooth springs, so both carry their force, and
    // the start-of-step one their stiffness; every other tier hook is the engine's.
    void evaluate_forces(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                         eng::DynamicsTerms& terms) const override {
        inner_.evaluate_forces(t, q, v, terms);
        add_extras(q, terms, false);
    }

    void evaluate_smooth(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                         eng::DynamicsTerms& terms) const override {
        inner_.evaluate_smooth(t, q, v, terms);
        add_extras(q, terms, true);
    }

    void evaluate_tangent(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                          eng::DynamicsTerms& terms) const override {
        inner_.evaluate_tangent(t, q, v, terms);
        add_extras(q, terms, true);
    }

    void bilateral_rows(double t, const Eigen::VectorXd& q, eng::BilateralRows& rows) const override {
        inner_.bilateral_rows(t, q, rows);
    }

    [[nodiscard]] std::vector<std::string> unilateral_elements() const override {
        return inner_.unilateral_elements();
    }

    void unilateral_rows(double t, const eng::State& start, const Eigen::VectorXd& q_end,
                         const Eigen::VectorXd& displacement, double h, eng::UnilateralRows& rows) const override {
        inner_.unilateral_rows(t, start, q_end, displacement, h, rows);
    }

    void step_frame(const Eigen::VectorXd& q_n, const Eigen::VectorXd& q, const Eigen::VectorXd& w,
                    Eigen::MatrixXd& frame, Eigen::VectorXd& rate) const override {
        inner_.step_frame(q_n, q, w, frame, rate);
    }

    void step_frame_positions(const Eigen::VectorXd& q_n, const Eigen::VectorXd& increment,
                              Eigen::VectorXd& q) const override {
        inner_.step_frame_positions(q_n, increment, q);
    }

    [[nodiscard]] int unilateral_pass_cap() const override {
        return inner_.unilateral_pass_cap();
    }

    void record_multipliers(const eng::BilateralRows& rows, const Eigen::VectorXd& lambda, double h) const override {
        inner_.record_multipliers(rows, lambda, h);
    }

    void record_unilateral(const eng::UnilateralRows& rows, const Eigen::VectorXd& impulse,
                           const Eigen::VectorXd& v_end, double h) const override {
        inner_.record_unilateral(rows, impulse, v_end, h);
    }

    [[nodiscard]] bool smooth_class_changed(const eng::State& start) const override {
        return inner_.smooth_class_changed(start);
    }
    [[nodiscard]] std::string smooth_iteration() const override { return inner_.smooth_iteration(); }

    [[nodiscard]] bool static_start_applied(const eng::State& state) const override {
        return inner_.static_start_applied(state);
    }

    [[nodiscard]] Eigen::VectorXd integrate_positions(const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                                      double h) const override {
        return inner_.integrate_positions(q, v, h);
    }

    int solve_constraints(double t, double h, const Eigen::VectorXd& q, const Eigen::MatrixXd& system,
                          Eigen::VectorXd& v) const override {
        return inner_.solve_constraints(t, h, q, system, v);
    }

    // system reaches here unmodified (evaluate adds the extras before the integrator forms it), so the integrator's
    // LU is the factorisation the inner solve would compute itself (brief M4-P2c).
    int solve_constraints_factored(double t, double h, const Eigen::VectorXd& q, const Eigen::MatrixXd& system,
                                   const Eigen::PartialPivLU<Eigen::MatrixXd>& factor,
                                   Eigen::VectorXd& v) const override {
        return inner_.solve_constraints_factored(t, h, q, system, factor, v);
    }

    double project(Eigen::VectorXd& q, Eigen::VectorXd& v) const override { return inner_.project(q, v); }

    double project_positions(double t, Eigen::VectorXd& q, Eigen::VectorXd& v) const override {
        return inner_.project_positions(t, q, v);
    }

private:
    void add_extras(const Eigen::VectorXd& q, eng::DynamicsTerms& terms, bool stiffness) const {
        for (std::size_t i = 0; i < extras_.dofs.size(); ++i) {
            const DofExtras& d = extras_.dofs[i];
            const auto k = index_of(i);
            if (d.q_index < 0) {
                continue;
            }
            if (d.stiffness != d.base_stiffness || d.offset != 0.0) {
                terms.force[k] +=
                    -(d.stiffness - d.base_stiffness) * (q[d.q_index] - d.base_rest) + d.stiffness * d.offset;
                if (stiffness) {
                    terms.stiffness(k, k) += d.stiffness - d.base_stiffness;
                }
            }
        }
    }

    const eng::DynamicsProvider& inner_;
    const Extras& extras_;
};

// MultibodyProvider::step hands itself to the integrator; this integrator wraps it with the adapter's extras and
// steps with the engine's integrator from make_integrator (SemiImplicitEuler, bit-identical to constructing it, or the
// second-order tier, which refuses the elements it does not carry at configuration), so the engine's step order and
// outputs are untouched.
class ExtendedIntegrator final : public eng::Integrator {
public:
    ExtendedIntegrator(const eng::StepConfig& config, const eng::DynamicsProvider& provider, const Extras& extras)
        : extras_(extras) {
        const ExtendedProvider extended(provider, extras_);
        inner_ = eng::make_integrator(config, extended);
    }

    [[nodiscard]] const eng::StepConfig& config() const noexcept override {
        return inner_->config();
    }

    eng::StepHealth step(const eng::DynamicsProvider& provider, eng::State& state) override {
        const ExtendedProvider extended(provider, extras_);
        return inner_->step(extended, state);
    }

private:
    std::unique_ptr<eng::Integrator> inner_;
    const Extras& extras_;
};

// Half the bias-lag stability bound at rho_inf 0.5 (ADR 0017 "Bias without a Jacobian"): the spectral radius of the
// tier's amplification matrix without the bias Jacobian first exceeds 1 at x_b = 1.3093073414159542
// (mechsim.physics.native.translate.tier_bias_bound, PHY-039).
constexpr double tier_bias_refusal = 0.6546536707079771;

struct Placement {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
};

}  // namespace

// ===== Engine ============================================================

struct NativeAdapter::Engine {
    eng::MultibodyModel model;
    std::unique_ptr<eng::MultibodyProvider> provider;
    Extras extras;
    std::unique_ptr<ExtendedIntegrator> integrator;
    eng::State state;
    kernel::Rate rate{1};
    double h = 1e-3;
    std::int64_t steps = 0;
    eng::StepHealth last_health;

    std::size_t neutral_bodies = 0;
    std::size_t neutral_constraints = 0;
    std::vector<eng::JointType> joint_types;     // per neutral body
    std::vector<Eigen::Index> shaft_of;          // per neutral body: its transmission when it is a shaft, else -1
    std::vector<std::pair<Eigen::Index, Eigen::Index>> springs;  // (v DOF, -1) or (member, node), spring order
    std::vector<Eigen::Index> payload_bodies;
    std::vector<std::pair<Eigen::Index, std::vector<std::size_t>>> rope_payloads;  // (named payload, its ropes)
    std::vector<Eigen::Index> fixed_payloads;  // fixed children of their carrier (ruling 24): mass changes only
    std::vector<Eigen::Index> neutral_dof_to_engine;  // neutral velocity DOF -> engine velocity DOF
    std::vector<kernel::JointDrive> drives;           // this step's drives, input order
    std::vector<Eigen::Index> driven;                 // joints carrying an engine drive (set_joint_drive)
    kernel::PhysicsOutputs outputs;
    std::vector<ModelChangeRecord> events;
    int substeps = 1;                                        // engine steps per adapter step
    std::vector<double> carried_deflection;                  // per member, largest over the run (ENG-052)
    kernel::PhysicsInputs inputs;                            // re-applied before each engine step of a tick
    std::vector<kernel::ModelChangeEvent> pending_changes;  // mid-run spring changes, listed in the next tick
    std::vector<Eigen::Index> node_bodies;  // member chain bodies, published after the neutral bodies, in order
    std::vector<kernel::JointDrive> previous_drives;  // last tick's enabled drives: joint, end rest, K, D
    std::shared_ptr<DrivenSchemeDecayRecord> scheme_decay;       // joint order, largest over the run
    std::shared_ptr<EfficiencyDampingRecord> efficiency_damping;  // transmission order, sums (E9)
    std::shared_ptr<CarriedRecord> carried;                       // per member, deflection and lag (ENG-052)
    std::shared_ptr<StaticStartRecord> static_start;              // ENG-054: requested, applied by the first step
    std::shared_ptr<TierRecord> tier;                             // PHY-038, PHY-039: the integrator tier
    std::shared_ptr<RopeRecord> rope_reports;
    bool on_tier = false;
};

namespace {

// ENG-053: present only on a body with drag data, so a document without drag reads as before.
eng::Drag parse_drag(const json::Value& d, const std::string& body) {
    eng::Drag drag;
    drag.shape = eng::drag_shape(d.at("shape").string("drag shape"));
    drag.coefficient = d.at("coefficient").number("drag coefficient");
    drag.orientation = quat(d.at("orientation"), "drag orientation");
    switch (drag.shape) {
        case eng::DragShape::Area:
            drag.area = d.at("area").number("drag area");
            break;
        case eng::DragShape::Sphere:
            drag.radius = d.at("radius").number("drag radius");
            break;
        case eng::DragShape::Box:
            drag.face_areas = vec3(d.at("face_areas"), "drag face_areas");
            break;
        case eng::DragShape::Cylinder:
            drag.diameter = d.at("diameter").number("drag diameter");
            drag.length = d.at("length").number("drag length");
            break;
        case eng::DragShape::None:
            throw json::ParseError("body '" + body + "': drag without a shape");
    }
    return drag;
}

// ENG-054 limit: the static start refuses a stiff rope under a side load (its geometric stiffness T / d reads within
// the difference noise), so drag in a wind on a rope or a body it hangs is refused by name here rather than as "no
// stiffness holds it".
void refuse_static_start_rope_drag(const eng::MultibodyModel& model, const eng::Rope& rope, std::size_t index,
                                   bool static_start) {
    if (!static_start || model.wind.isZero(0.0)) {
        return;
    }
    std::string what;
    if (rope.drag_coefficient > 0.0) {
        what = "air drag";
    }
    for (const Eigen::Index end : {rope.from_body, rope.to_body}) {
        if (end >= 0 && model.bodies[static_cast<std::size_t>(end)].drag.shape != eng::DragShape::None) {
            if (!what.empty()) {
                what += " and ";
            }
            what += "a hung body with air drag ('" + model.bodies[static_cast<std::size_t>(end)].name + "')";
        }
    }
    if (what.empty()) {
        return;
    }
    const auto label = [&model](Eigen::Index body) {
        if (body < 0) {
            return std::string("world");
        }
        return "body '" + model.bodies[static_cast<std::size_t>(body)].name + "'";
    };
    std::ostringstream wind;
    wind << std::setprecision(17) << "(" << model.wind.x() << ", " << model.wind.y() << ", " << model.wind.z()
         << ") m/s";
    throw AdapterError(0, "load: rope " + std::to_string(index) + " (from " + label(rope.from_body) + " to " +
                              label(rope.to_body) + ") has " + what + " in the wind " + wind.str() +
                              " and the run requests a static start: the static start does not hold a rope under a "
                              "side load (ENG-054); drop the static start, the wind or the rope's drag (ENG-053)");
}

void parse_bodies(const json::Value& doc, eng::MultibodyModel& model) {
    for (const json::Value& b : doc.at("bodies").array("bodies")) {
        eng::Body body;
        body.name = b.at("name").string("body name");
        body.parent = body_index(b.at("parent"), "body parent", model.bodies.size(), true);
        body.mass = b.at("mass").number("body mass");
        body.com = vec3(b.at("com"), "body com");
        const Eigen::VectorXd inertia = vecx(b.at("inertia"), "body inertia");
        if (inertia.size() != 9) {
            throw json::ParseError("body '" + body.name + "': inertia takes 9 numbers, row major");
        }
        for (Eigen::Index r = 0; r < 3; ++r) {
            for (Eigen::Index c = 0; c < 3; ++c) {
                body.inertia(r, c) = inertia[(r * 3) + c];
            }
        }
        const json::Value& j = b.at("joint");
        body.joint.type = joint_type(j.at("type").string("joint type"));
        body.joint.position = vec3(j.at("position"), "joint position");
        body.joint.orientation = quat(j.at("orientation"), "joint orientation");
        body.joint.axis = vec3(j.at("axis"), "joint axis");
        body.joint.stiffness = vecx(j.at("stiffness"), "joint stiffness");
        body.joint.damping = vecx(j.at("damping"), "joint damping");
        body.joint.rest = vecx(j.at("rest"), "joint rest");
        const std::vector<json::Value>& friction = j.at("friction").array("joint friction");
        const std::vector<json::Value>& lower = j.at("lower").array("joint lower");
        const std::vector<json::Value>& upper = j.at("upper").array("joint upper");
        if (lower.size() != friction.size() || upper.size() != friction.size()) {
            throw json::ParseError("body '" + body.name + "': friction, lower and upper differ in length");
        }
        // Engine form (ENG-013, ENG-014): friction per DOF, empty when all zero so a frictionless run is bitwise the
        // engine's; a bound per side, empty when open (the document's null); the engine refuses what it cannot carry.
        Eigen::VectorXd rubbing(index_of(friction.size()));
        bool rubs = false;
        for (std::size_t k = 0; k < friction.size(); ++k) {
            rubbing[index_of(k)] = friction[k].number("joint friction");
            rubs = rubs || rubbing[index_of(k)] != 0.0;
        }
        if (rubs) {
            body.joint.friction = rubbing;
        }
        for (std::size_t k = 0; k < friction.size(); ++k) {
            if ((!lower[k].is_null() || !upper[k].is_null()) && friction.size() != 1) {
                throw json::ParseError("body '" + body.name + "': limits act on a single-DOF joint only (ENG-013)");
            }
            if (!lower[k].is_null()) {
                body.joint.lower = Eigen::VectorXd::Constant(1, lower[k].number("joint lower"));
            }
            if (!upper[k].is_null()) {
                body.joint.upper = Eigen::VectorXd::Constant(1, upper[k].number("joint upper"));
            }
        }
        if (j.has("backlash")) {
            body.joint.backlash = vecx(j.at("backlash"), "joint backlash");
        }
        if (b.has("drag")) {
            body.drag = parse_drag(b.at("drag"), body.name);
        }
        model.bodies.push_back(std::move(body));
    }
}

}  // namespace

// ===== Adapter ===========================================================

NativeAdapter::NativeAdapter() {
    for (const std::string_view kind : supported_kinds) {
        supported_.emplace_back(kind);
    }
}

NativeAdapter::~NativeAdapter() = default;

std::span<const std::string> NativeAdapter::supported_elements() const { return supported_; }

NativeAdapter::Engine& NativeAdapter::engine(const char* operation) const {
    if (!engine_) {
        throw AdapterError(0, std::string(operation) + " before load");
    }
    return *engine_;
}

std::string NativeAdapter::integrator() const {
    return engine("integrator").tier->integrator;
}

double NativeAdapter::timestep() const { return engine("timestep").h; }

const std::vector<ModelChangeRecord>& NativeAdapter::events() const { return engine("events").events; }

void NativeAdapter::load(const kernel::PreparedModel& prepared, const kernel::Rate& physics_rate) {
    if (engine_) {
        throw AdapterError(0, "load: already loaded; reset() first");
    }
    if (!prepared.engine_artifact.empty()) {
        throw AdapterError(0, "load: the native adapter takes no engine artifact (the engine model is the JSON)");
    }
    auto e = std::make_unique<Engine>();
    decay_record_->values.clear();
    e->scheme_decay = decay_record_;
    efficiency_record_->values.clear();
    e->efficiency_damping = efficiency_record_;
    *carried_record_ = CarriedRecord{};
    e->carried = carried_record_;
    *static_start_record_ = StaticStartRecord{};
    *contact_record_ = ContactActivationRecord{};
    e->static_start = static_start_record_;
    *rope_record_ = RopeRecord{};
    e->rope_reports = rope_record_;
    *tier_record_ = TierRecord{};
    e->tier = tier_record_;
    e->rate = physics_rate;
    try {
        const json::Value doc = json::Value::parse(prepared.neutral_model_json);
        if (doc.at("format").string("format") != model_format) {
            throw json::ParseError("format: expected '" + std::string(model_format) + "'");
        }
        if (doc.has("substeps")) {
            e->substeps = doc.at("substeps").integer("substeps");
            if (e->substeps < 1) {
                throw json::ParseError("substeps: at least 1 engine step per adapter step");
            }
        }
        if (doc.has("static_start")) {
            e->static_start->requested = doc.at("static_start").boolean("static_start");
        }
        e->h = static_cast<double>(physics_rate.denominator()) /
               (static_cast<double>(physics_rate.numerator()) * static_cast<double>(e->substeps));
        for (const json::Value& kind : doc.at("elements").array("elements")) {
            const std::string& name = kind.string("element kind");
            if (std::ranges::find(supported_kinds, std::string_view(name)) == supported_kinds.end()) {
                throw AdapterError(0, "load: element kind '" + name + "' is not mapped by the native adapter (PHY-019)");
            }
        }
        const json::Value& run = doc.at("config");
        eng::MultibodyConfig config;
        config.iteration_cap = run.at("iteration_cap").integer("iteration_cap");
        config.velocity_tolerance = run.at("velocity_tolerance").number("velocity_tolerance");
        config.projection_iterations = run.at("projection_iterations").integer("projection_iterations");
        config.drift_threshold_m = run.at("drift_threshold_m").number("drift_threshold_m");
        config.drift_threshold_rad = run.at("drift_threshold_rad").number("drift_threshold_rad");
        config.unit_tolerance = run.at("unit_tolerance").number("unit_tolerance");
        if (doc.has("carried_evaluation_start")) {
            config.carried_evaluation_start = doc.at("carried_evaluation_start").number("carried_evaluation_start");
            if (!(config.carried_evaluation_start >= 0.0) || !std::isfinite(config.carried_evaluation_start)) {
                throw json::ParseError("carried_evaluation_start: a finite time in seconds, at least 0");
            }
        }
        if (doc.has("rope_snap_evaluation_start")) {
            config.rope_snap_evaluation_start =
                doc.at("rope_snap_evaluation_start").number("rope_snap_evaluation_start");
            if (!(config.rope_snap_evaluation_start >= 0.0) || !std::isfinite(config.rope_snap_evaluation_start)) {
                throw json::ParseError("rope_snap_evaluation_start: a finite time in seconds, at least 0");
            }
        }
        eng::StepConfig step_config;
        step_config.h = e->h;
        step_config.symmetry_tolerance = run.at("symmetry_tolerance").number("symmetry_tolerance");
        if (doc.has("integrator")) {
            const std::string& scheme = doc.at("integrator").string("integrator");
            if (scheme == "generalized_alpha") {
                step_config.scheme = eng::IntegratorScheme::GeneralizedAlpha;
                e->on_tier = true;
            } else if (scheme != "backward_euler") {
                throw json::ParseError("integrator: '" + scheme + "' is not backward_euler or generalized_alpha");
            }
        }
        if (doc.has("rho_inf")) {
            step_config.rho_inf = doc.at("rho_inf").number("rho_inf");
        }
        eng::validate_scheme(step_config);
        e->tier->h = e->h;
        if (e->on_tier) {
            e->tier->integrator = "generalized_alpha";
            e->tier->rho_inf = step_config.rho_inf.value_or(eng::StepConfig::default_rho_inf);
            e->tier->bias_bound = tier_bias_refusal;
        }

        eng::MultibodyModel& model = e->model;
        model.gravity = vec3(doc.at("gravity"), "gravity");
        if (doc.has("air_density")) {
            model.air_density = doc.at("air_density").number("air_density");
            model.wind = vec3(doc.at("wind"), "wind");
        }
        parse_bodies(doc, model);
        const std::size_t doc_bodies = model.bodies.size();
        const int neutral = doc.at("neutral_bodies").integer("neutral_bodies");
        if (neutral < 0 || static_cast<std::size_t>(neutral) > model.bodies.size()) {
            throw json::ParseError("neutral_bodies: " + std::to_string(neutral) + " outside [0, " +
                                   std::to_string(model.bodies.size()) + "]");
        }
        e->neutral_bodies = static_cast<std::size_t>(neutral);
        for (std::size_t i = 0; i < e->neutral_bodies; ++i) {
            e->joint_types.push_back(model.bodies[i].joint.type);
        }
        e->shaft_of.assign(e->neutral_bodies, -1);
        for (const json::Value& c : doc.at("constraints").array("constraints")) {
            eng::LoopConstraint lc;
            const std::string& type = c.at("type").string("constraint type");
            if (type == "point") {
                lc.type = eng::ConstraintType::Point;
            } else if (type == "hinge") {
                lc.type = eng::ConstraintType::Hinge;
                lc.axis_a = vec3(c.at("axis_a"), "constraint axis_a");
                lc.axis_b = vec3(c.at("axis_b"), "constraint axis_b");
            } else {
                throw json::ParseError("constraint type '" + type + "': unknown");
            }
            lc.body_a = body_index(c.at("body_a"), "constraint body_a", doc_bodies, true);
            lc.body_b = body_index(c.at("body_b"), "constraint body_b", doc_bodies, true);
            lc.point_a = vec3(c.at("point_a"), "constraint point_a");
            lc.point_b = vec3(c.at("point_b"), "constraint point_b");
            model.constraints.push_back(lc);
        }
        e->neutral_constraints = model.constraints.size();
        std::vector<std::pair<Eigen::Index, Eigen::Index>> member_springs;
        Eigen::Index member_index = 0;
        for (const json::Value& m : doc.at("members").array("members")) {
            eng::BeamSpec spec;
            spec.youngs_modulus = m.at("youngs_modulus").number("member youngs_modulus");
            spec.area_moment = m.at("area_moment").number("member area_moment");
            spec.density = m.at("density").number("member density");
            spec.area = m.at("area").number("member area");
            spec.length = m.at("length").number("member length");
            spec.segments = m.at("segments").integer("member segments");
            spec.node_damping = m.at("node_damping").number("member node_damping");
            spec.ends = beam_ends(m.at("ends").string("member ends"));
            spec.roller_mass_fraction = m.at("roller_mass_fraction").number("member roller_mass_fraction");
            const eng::LumpedBeam beam =
                eng::add_lumped_beam(model, spec, body_index(m.at("parent"), "member parent", doc_bodies, true),
                                     vec3(m.at("position"), "member position"),
                                     quat(m.at("orientation"), "member orientation"));
            if (m.has("carried")) {
                for (const json::Value& c : m.at("carried").array("member carried")) {
                    model.members.back().carried.push_back(
                        body_index(c, "member carried body", e->neutral_bodies, false));
                }
            }
            if (m.has("name")) {
                model.members.back().name = m.at("name").string("member name");
            }
            if (m.has("carried_joints")) {
                for (const json::Value& joint : m.at("carried_joints").array("member carried_joints")) {
                    model.members.back().carried_joints.push_back(joint.string("member carried joint"));
                }
            }
            const std::vector<Eigen::Index> nodes = eng::member_nodes(beam);
            for (std::size_t node = 0; node < nodes.size(); ++node) {
                member_springs.emplace_back(member_index, index_of(node));
            }
            ++member_index;
        }
        for (const json::Value& t : doc.at("transmissions").array("transmissions")) {
            eng::Transmission tr;
            tr.type = transmission_type(t.at("type").string("transmission type"));
            tr.input_body = body_index(t.at("input_body"), "transmission input_body", e->neutral_bodies, false);
            tr.output_body = body_index(t.at("output_body"), "transmission output_body", e->neutral_bodies, false);
            tr.ratio = t.at("ratio").number("transmission ratio");
            tr.reverses = t.at("reverses").boolean("transmission reverses");
            tr.efficiency = t.at("efficiency").number("transmission efficiency");
            tr.back_efficiency = t.at("back_efficiency").number("transmission back_efficiency");
            tr.self_locking = t.at("self_locking").boolean("transmission self_locking");
            tr.stiffness = t.at("stiffness").number("transmission stiffness");
            tr.damping = t.at("damping").number("transmission damping");
            tr.backlash = t.at("backlash").number("transmission backlash");
            tr.slip = t.at("slip").number("transmission slip");
            if (tr.input_body >= 0 && static_cast<std::size_t>(tr.input_body) < e->neutral_bodies) {
                if (item(e->shaft_of, tr.input_body) >= 0) {
                    throw AdapterError(0, "load: body " + std::to_string(tr.input_body) +
                                              " is the shaft of two transmissions (two actuators on one shaft)");
                }
                item(e->shaft_of, tr.input_body) = index_of(model.transmissions.size());
            }
            model.transmissions.push_back(tr);
        }

        std::vector<std::pair<Eigen::Index, double>> starts;
        for (const json::Value& s : doc.at("starts").array("starts")) {
            starts.emplace_back(body_index(s.at("body"), "start body", e->neutral_bodies, false), s.at("value").number("start value"));
        }
        const auto start_q = [&starts](const eng::MultibodyProvider& p) {
            Eigen::VectorXd q = p.neutral_positions();
            for (const auto& [b, value] : starts) {
                const eng::JointType type = item(p.model().bodies, b).joint.type;
                if (type != eng::JointType::Revolute && type != eng::JointType::Prismatic) {
                    throw AdapterError(0, "load: body " + std::to_string(b) + ": only a revolute or prismatic joint "
                                                                             "takes a start coordinate");
                }
                q[p.position_offset(b)] = value;
            }
            return q;
        };

        const std::vector<json::Value>& ropes = doc.at("ropes").array("ropes");
        if (!ropes.empty()) {
            const eng::MultibodyProvider before(model, config);
            const Eigen::VectorXd q = start_q(before);
            const std::vector<eng::BodyOutput> poses =
                before.body_states(q, Eigen::VectorXd::Zero(before.velocity_size()));
            const auto world = [&poses](Eigen::Index b, const Eigen::Vector3d& local) -> Eigen::Vector3d {
                if (b < 0) {
                    return local;
                }
                const eng::BodyOutput& pose = item(poses, b);
                return pose.position + (pose.orientation * local);
            };
            for (const json::Value& r : ropes) {
                eng::Rope rope;
                if (r.has("name")) {
                    rope.name = r.at("name").string("rope name");
                }
                rope.from_body = body_index(r.at("from_body"), "rope from_body", doc_bodies, true);
                rope.from_point = vec3(r.at("from_point"), "rope from_point");
                rope.to_body = body_index(r.at("to_body"), "rope to_body", doc_bodies, true);
                rope.to_point = vec3(r.at("to_point"), "rope to_point");
                rope.segments = r.at("segments").integer("rope segments");
                rope.axial_rigidity = r.at("axial_rigidity").number("rope axial_rigidity");
                rope.damping = r.at("damping").number("rope damping");
                rope.mass_per_length = r.at("mass_per_length").number("rope mass_per_length");
                rope.rest_length = r.at("rest_length").number("rope rest_length");
                if (!r.at("breaking_tension").is_null()) {
                    rope.breaking_tension = r.at("breaking_tension").number("rope breaking_tension");
                }
                rope.attachment_damping = r.at("attachment_damping").number("rope attachment_damping");
                rope.attachment_friction = r.at("attachment_friction").number("rope attachment_friction");
                if (r.has("drag_coefficient")) {
                    rope.drag_coefficient = r.at("drag_coefficient").number("rope drag_coefficient");
                    rope.diameter = r.at("diameter").number("rope diameter");
                }
                refuse_static_start_rope_drag(model, rope, model.ropes.size(), e->static_start->requested);
                const Eigen::Vector3d from_world = world(rope.from_body, rope.from_point);
                const Eigen::Vector3d to_world = world(rope.to_body, rope.to_point);
                eng::add_rope(model, rope, from_world, to_world);
            }
        }

        rope_record_->limit = config.rope_energy_limit;
        rope_record_->ropes.assign(model.ropes.size(), RopeReport{});
        e->provider = std::make_unique<eng::MultibodyProvider>(model, config);
        eng::MultibodyProvider& provider = *e->provider;
        std::vector<eng::Geometry> shapes;

        if (!doc.at("contact").is_null()) {
            const json::Value& c = doc.at("contact");
            eng::ContactModel contacts;
            contacts.default_parameters = contact_parameters(c.at("default"));
            contacts.slip_velocity = c.at("slip_velocity").number("contact slip_velocity");
            for (const json::Value& p : c.at("pairs").array("contact pairs")) {
                eng::MaterialPair pair;
                pair.material_a = p.at("material_a").string("pair material_a");
                pair.material_b = p.at("material_b").string("pair material_b");
                pair.parameters = contact_parameters(p);
                contacts.pairs.push_back(pair);
            }
            for (const json::Value& x : c.at("exclusions").array("contact exclusions")) {
                const std::vector<json::Value>& two = x.array("exclusion");
                if (two.size() != 2) {
                    throw json::ParseError("exclusion: expected two body indices");
                }
                contacts.exclusions.emplace_back(body_index(two[0], "contact exclusion", doc_bodies, true),
                                                 body_index(two[1], "contact exclusion", doc_bodies, true));
            }
            for (const json::Value& g : c.at("geometries").array("geometries")) {
                eng::Geometry geometry;
                geometry.kind = g.at("kind").string("geometry kind");
                geometry.body = body_index(g.at("body"), "geometry body", doc_bodies, true);
                geometry.position = vec3(g.at("position"), "geometry position");
                geometry.orientation = quat(g.at("orientation"), "geometry orientation");
                geometry.radius = g.at("radius").number("geometry radius");
                geometry.length = g.at("length").number("geometry length");
                geometry.size = vec3(g.at("size"), "geometry size");
                for (const json::Value& v : g.at("vertices").array("geometry vertices")) {
                    geometry.vertices.push_back(vec3(v, "geometry vertex"));
                }
                geometry.material = g.at("material").string("geometry material");
                contacts.geometries.push_back(std::move(geometry));
            }
            contact_record_->stiffness = contacts.default_parameters.stiffness;
            for (const eng::MaterialPair& pair : contacts.pairs) {
                contact_record_->stiffness = std::max(contact_record_->stiffness, pair.parameters.stiffness);
            }
            shapes = contacts.geometries;
            provider.set_contact_model(std::move(contacts));
        }

        Eigen::VectorXd q = start_q(provider);
        for (std::size_t b = 0; b < doc_bodies; ++b) {
            const eng::Joint& joint = model.bodies[b].joint;
            if (joint.lower.size() == 0 && joint.upper.size() == 0) {
                continue;
            }
            double tolerance = config.drift_threshold_m;
            if (joint.type == eng::JointType::Revolute) {
                tolerance = config.drift_threshold_rad;
            }
            const double coordinate = q[provider.position_offset(index_of(b))];
            const bool below = joint.lower.size() == 1 && coordinate < joint.lower[0] - tolerance;
            const bool above = joint.upper.size() == 1 && coordinate > joint.upper[0] + tolerance;
            if (below || above) {
                throw AdapterError(0, "load: body '" + model.bodies[b].name + "': start coordinate " +
                                          std::to_string(coordinate) + " outside its joint limits (ruling 43)");
            }
        }
        const std::vector<json::Value>& payloads = doc.at("payloads").array("payloads");
        if (!starts.empty() && !payloads.empty()) {
            const Eigen::VectorXd zero = Eigen::VectorXd::Zero(provider.velocity_size());
            const std::vector<eng::BodyOutput> old_poses = provider.body_states(provider.neutral_positions(), zero);
            const std::vector<eng::BodyOutput> new_poses = provider.body_states(q, zero);
            for (const json::Value& p : payloads) {
                const Eigen::Index body = body_index(p.at("body"), "payload body", e->neutral_bodies, false);
                const Eigen::Index carrier = body_index(p.at("carrier"), "payload carrier", e->neutral_bodies, false);
                const eng::Body& payload_body = item(provider.model().bodies, body);
                if (payload_body.joint.type != eng::JointType::Free || payload_body.parent != -1) {
                    throw AdapterError(0, "load: payload '" + payload_body.name + "' is not a free body under world");
                }
                const Eigen::Quaterniond turn =
                    item(new_poses, carrier).orientation * item(old_poses, carrier).orientation.conjugate();
                const Eigen::Vector3d position =
                    item(new_poses, carrier).position +
                    (turn * (item(old_poses, body).position - item(old_poses, carrier).position));
                const Eigen::Quaterniond orientation = turn * item(old_poses, body).orientation;
                const Eigen::Quaterniond placement = payload_body.joint.orientation;
                const Eigen::Vector3d local = placement.conjugate() * (position - payload_body.joint.position);
                const Eigen::Quaterniond turned = (placement.conjugate() * orientation).normalized();
                const Eigen::Index offset = provider.position_offset(body);
                q.segment<3>(offset) = local;
                q[offset + 3] = turned.w();
                q[offset + 4] = turned.x();
                q[offset + 5] = turned.y();
                q[offset + 6] = turned.z();
            }
        }
        for (const json::Value& p : payloads) {
            const Eigen::Index body = body_index(p.at("body"), "payload body", e->neutral_bodies, false);
            const Eigen::Index carrier = body_index(p.at("carrier"), "payload carrier", e->neutral_bodies, false);
            const WeldEntry weld = weld_entry(p);
            provider.set_attachment(body, carrier, true, q, weld.frequency);
            if (weld.gains.has_value()) {
                provider.set_weld_gains(body, *weld.gains);
            }
            e->payload_bodies.push_back(body);
        }
        if (!doc.has("rope_payloads")) {
            throw AdapterError(0, "load: the document has no 'rope_payloads' key; a rope-hung payload is named by the "
                                  "document, never inferred (DES-050)");
        }
        for (const json::Value& p : doc.at("rope_payloads").array("rope_payloads")) {
            const Eigen::Index body = body_index(p, "rope payload body", e->neutral_bodies, false);
            const eng::Body& hung = item(provider.model().bodies, body);
            if (hung.joint.type != eng::JointType::Free || hung.parent != -1) {
                throw AdapterError(0, "load: rope payload '" + hung.name + "' is not a free body under world");
            }
            if (std::ranges::find(e->payload_bodies, body) != e->payload_bodies.end()) {
                throw AdapterError(0, "load: rope payload '" + hung.name + "' is also a welded payload");
            }
            for (const auto& listed : e->rope_payloads) {
                if (listed.first == body) {
                    throw AdapterError(0, "load: rope payload '" + hung.name + "' listed twice");
                }
            }
            std::vector<std::size_t> hung_ropes;
            for (std::size_t r = 0; r < model.ropes.size(); ++r) {
                if (model.ropes[r].to_body == body) {
                    hung_ropes.push_back(r);
                }
            }
            if (hung_ropes.empty()) {
                throw AdapterError(0, "load: rope payload '" + hung.name + "' is the load end of no rope");
            }
            e->rope_payloads.emplace_back(body, std::move(hung_ropes));
        }
        if (doc.has("fixed_payloads")) {
            for (const json::Value& p : doc.at("fixed_payloads").array("fixed_payloads")) {
                const Eigen::Index body = body_index(p, "fixed payload body", e->neutral_bodies, false);
                const eng::Body& held = item(provider.model().bodies, body);
                if (held.joint.type != eng::JointType::Fixed || held.parent == -1) {
                    throw AdapterError(0, "load: fixed payload '" + held.name +
                                              "' is not on a fixed joint to a carrier body (ruling 24)");
                }
                if (std::ranges::find(e->fixed_payloads, body) != e->fixed_payloads.end()) {
                    throw AdapterError(0, "load: fixed payload '" + held.name + "' listed twice");
                }
                e->fixed_payloads.push_back(body);
            }
        }

        for (const eng::LumpedBeam& beam : model.members) {
            e->node_bodies.insert(e->node_bodies.end(), beam.bodies.begin(), beam.bodies.end());
        }
        e->carried_deflection.assign(model.members.size(), 0.0);
        e->carried->members.assign(model.members.size(), CarriedMemberRecord{});
        e->extras.dofs.assign(static_cast<std::size_t>(provider.velocity_size()), DofExtras{});
        for (std::size_t b = 0; b < doc_bodies; ++b) {
            const eng::Body& body = model.bodies[b];
            const Eigen::Index v0 = provider.velocity_offset(index_of(b));
            const Eigen::Index q0 = provider.position_offset(index_of(b));
            const bool coordinate = body.joint.type == eng::JointType::Revolute ||
                                    body.joint.type == eng::JointType::Prismatic ||
                                    body.joint.type == eng::JointType::Planar;
            if (!coordinate) {
                continue;
            }
            const auto count = static_cast<std::size_t>(body.joint.type == eng::JointType::Planar) * 2 + 1;
            for (std::size_t k = 0; k < count; ++k) {
                DofExtras d;
                d.q_index = q0 + index_of(k);
                if (k < static_cast<std::size_t>(body.joint.stiffness.size())) {
                    d.base_stiffness = body.joint.stiffness[index_of(k)];
                }
                if (k < static_cast<std::size_t>(body.joint.rest.size())) {
                    d.base_rest = body.joint.rest[index_of(k)];
                }
                d.stiffness = d.base_stiffness;
                item(e->extras.dofs, v0 + index_of(k)) = d;
                if (b < e->neutral_bodies) {
                    e->springs.emplace_back(v0 + index_of(k), -1);
                }
            }
        }
        for (const auto& spring : member_springs) {
            e->springs.push_back(spring);
        }
        for (std::size_t b = 0; b < e->neutral_bodies; ++b) {
            const eng::Body& body = model.bodies[b];
            const Eigen::Index v0 = provider.velocity_offset(index_of(b));
            Eigen::Index next = provider.velocity_size();
            if (b + 1 < model.bodies.size()) {
                next = provider.velocity_offset(index_of(b) + 1);
            }
            const Eigen::Index dofs = next - v0;
            if (body.joint.type == eng::JointType::Free) {
                for (Eigen::Index k = 0; k < 3; ++k) {
                    e->neutral_dof_to_engine.push_back(v0 + 3 + k);
                }
                for (Eigen::Index k = 0; k < 3; ++k) {
                    e->neutral_dof_to_engine.push_back(v0 + k);
                }
                continue;
            }
            for (Eigen::Index k = 0; k < dofs; ++k) {
                e->neutral_dof_to_engine.push_back(v0 + k);
            }
        }
        e->state.q = q;
        e->state.v = Eigen::VectorXd::Zero(provider.velocity_size());
        e->state.t = 0.0;
        contact_record_->h = e->h;
        rope_record_->h = e->h;
        for (std::size_t b = 0; b < e->neutral_bodies; ++b) {
            bool shaped = false;
            double lowest = std::numeric_limits<double>::infinity();
            for (const eng::Geometry& shape : shapes) {
                if (shape.body != index_of(b)) {
                    continue;
                }
                shaped = true;
                lowest = std::min(lowest, provider.effective_mass(q, index_of(b), shape.position));
            }
            if (shaped) {
                contact_record_->bodies.push_back(
                    ContactMass{static_cast<std::int64_t>(b), model.bodies[b].mass, lowest});
            }
        }
        if (e->on_tier) {
            e->tier->gravity_omega = provider.gravity_mode_frequency(q);
            const double x_b = e->tier->gravity_omega * e->h;
            if (x_b > tier_bias_refusal) {
                throw eng::InvalidConfigError(0.0,
                                              "gravity mode omega_b " + std::to_string(e->tier->gravity_omega) +
                                                  " rad/s at the start pose: x_b " + std::to_string(x_b) +
                                                  " above half the second-order tier's bias-lag stability bound (" +
                                                  std::to_string(tier_bias_refusal) + ", ADR 0017)");
            }
        }
        e->integrator = std::make_unique<ExtendedIntegrator>(step_config, provider, e->extras);
    } catch (const AdapterError&) {
        throw;
    } catch (const eng::EngineError& error) {
        throw AdapterError(0, "load: engine: " + error.cause());
    } catch (const json::ParseError& error) {
        throw AdapterError(0, std::string("load: ") + error.what());
    } catch (const std::exception& error) {
        throw AdapterError(0, std::string("load: ") + error.what());
    }
    engine_ = std::move(e);
    Engine& en = *engine_;
    const std::vector<eng::BodyOutput> poses = en.provider->body_states(en.state.q, en.state.v);
    for (std::size_t b = 0; b < en.neutral_bodies; ++b) {
        const eng::BodyOutput& pose = poses[b];
        en.outputs.bodies.push_back(body_state(pose));
        double coordinate = 0.0;
        const eng::JointType type = item(en.joint_types, index_of(b));
        if (type == eng::JointType::Revolute || type == eng::JointType::Prismatic) {
            coordinate = en.state.q[en.provider->position_offset(index_of(b))];
        }
        en.outputs.joint_positions.push_back(coordinate);
    }
    for (const Eigen::Index b : en.node_bodies) {
        en.outputs.bodies.push_back(body_state(poses[static_cast<std::size_t>(b)]));
    }
    for (const Eigen::Index body : en.payload_bodies) {
        kernel::PayloadState p;
        p.body = static_cast<std::size_t>(body);
        for (const eng::WeldAttachment& a : en.provider->attachments()) {
            if (a.body == body) {
                p.attached = a.attached;
                p.carrier = static_cast<std::size_t>(a.carrier);
            }
        }
        en.outputs.payloads.push_back(p);
    }
}

void NativeAdapter::reset() { engine_.reset(); }

const kernel::PhysicsOutputs& NativeAdapter::outputs() const {
    if (!engine_) {
        return empty_;
    }
    return engine_->outputs;
}

kernel::PhysicsHealth NativeAdapter::health() const {
    kernel::PhysicsHealth health;
    if (!engine_) {
        return health;
    }
    health.max_constraint_drift = engine_->last_health.max_constraint_drift;
    health.converged = engine_->last_health.converged;
    health.iterations = engine_->last_health.iterations;
    health.steps = engine_->steps;
    health.physics_rate = engine_->rate;
    return health;
}

// ===== Inputs ============================================================

void NativeAdapter::set_inputs(const kernel::PhysicsInputs& inputs) {
    Engine& e = engine("set_inputs");
    try {
        apply_inputs(e, inputs);
    } catch (const eng::EngineError& error) {
        throw AdapterError(e.steps, "set_inputs: engine: " + error.cause());
    }
    e.inputs = inputs;
}

void NativeAdapter::apply_inputs(Engine& e, const kernel::PhysicsInputs& inputs) {
    eng::MultibodyProvider& provider = *e.provider;
    if (!inputs.generalized_forces.empty()) {
        if (inputs.generalized_forces.size() != e.neutral_dof_to_engine.size()) {
            throw AdapterError(e.steps, "set_inputs: " + std::to_string(inputs.generalized_forces.size()) +
                                            " generalized forces for " +
                                            std::to_string(e.neutral_dof_to_engine.size()) + " velocity DOFs");
        }
        Eigen::VectorXd tau = Eigen::VectorXd::Zero(provider.velocity_size());
        for (std::size_t i = 0; i < inputs.generalized_forces.size(); ++i) {
            tau[e.neutral_dof_to_engine[i]] = inputs.generalized_forces[i];
        }
        for (std::size_t b = 0; b < e.neutral_bodies; ++b) {
            const Eigen::Index t = e.shaft_of[b];
            if (t < 0) {
                continue;
            }
            const Eigen::Index v = provider.velocity_offset(index_of(b));
            provider.set_shaft_torque(t, tau[v]);
            tau[v] = 0.0;
        }
        provider.set_generalized_forces(tau);
    }
    for (const kernel::BodyWrench& w : inputs.body_wrenches) {
        const std::size_t published = e.neutral_bodies + e.node_bodies.size();
        if (w.body >= published) {
            throw AdapterError(e.steps, "set_inputs: body wrench on body " + std::to_string(w.body) +
                                            ", outside the model's " + std::to_string(e.neutral_bodies) +
                                            " bodies and " + std::to_string(e.node_bodies.size()) + " member nodes");
        }
        Eigen::Index target = index_of(w.body);
        if (w.body >= e.neutral_bodies) {
            target = e.node_bodies[w.body - e.neutral_bodies];
        }
        provider.apply_body_wrench(target,
                                   Eigen::Vector3d(w.wrench.moment[0], w.wrench.moment[1], w.wrench.moment[2]),
                                   Eigen::Vector3d(w.wrench.force[0], w.wrench.force[1], w.wrench.force[2]));
    }
    std::vector<Eigen::Index> driven;
    for (const kernel::JointDrive& drive : inputs.joint_drives) {
        if (drive.joint >= e.neutral_bodies) {
            throw AdapterError(e.steps, "set_inputs: drive on joint " + std::to_string(drive.joint) +
                                            ", outside the model's " + std::to_string(e.neutral_bodies) + " joints");
        }
        const eng::JointType type = item(e.joint_types, index_of(drive.joint));
        if (type != eng::JointType::Revolute && type != eng::JointType::Prismatic) {
            throw AdapterError(e.steps, "set_inputs: drive on joint " + std::to_string(drive.joint) +
                                            ": only revolute and prismatic joints take a drive (PHY-034)");
        }
        if (!std::isfinite(drive.rest) || !std::isfinite(drive.stiffness) || !std::isfinite(drive.damping) ||
            drive.stiffness < 0.0 || drive.damping < 0.0) {
            throw AdapterError(e.steps, "set_inputs: drive on joint " + std::to_string(drive.joint) +
                                            ": rest finite, stiffness and damping finite and >= 0");
        }
        if (!drive.enabled) {
            continue;
        }
        if (std::ranges::find(driven, index_of(drive.joint)) != driven.end()) {
            throw AdapterError(e.steps, "set_inputs: two drives on joint " + std::to_string(drive.joint));
        }
        driven.push_back(index_of(drive.joint));
    }
    // The engine's drive persists (ENG-051) and adds to the model spring (ruling 42); a kernel drive lasts one tick,
    // so every drive of the previous inputs is cleared and this tick's set. The rest is the end-of-step rest (PHY-034).
    clear_drives(e);
    for (const kernel::JointDrive& drive : inputs.joint_drives) {
        if (drive.enabled) {
            provider.set_joint_drive(index_of(drive.joint), 0, drive.rest, drive.stiffness, drive.damping);
        }
    }
    e.driven = std::move(driven);
    e.drives = inputs.joint_drives;
}

void NativeAdapter::clear_drives(Engine& e) {
    for (const Eigen::Index joint : e.driven) {
        e.provider->clear_joint_drive(joint, 0);
    }
    e.driven.clear();
}

// Ruling 49: with several engine steps per tick, substep s of S applies the spring law blended from the previous
// tick's drive (K0, D0, rest r0) to this tick's (K1, D1, r1) at f = (s + 1) / S: K = K0 + f (K1 - K0),
// D = D0 + f (D1 - D0), K rest = K0 r0 + f (K1 r1 - K0 r0), so the torque at any state is the same blend of the two
// ticks' torques and the drive's potential moves from V0 to V1 (brief M3-E6). With K0 == K1 this is the rest
// interpolated from r0 to r1, so a ramp's steady lag D u / K stays exact. A rest interpolated under K1 alone would
// apply K1 to r0, a rest that belongs to the softer law (a slipping brake's rest lies T_b / K_s off the shaft) and
// store K1 (r1 - r0)^2 / 2 from nowhere. The last substep takes this tick's drive exactly; a joint not driven in
// the previous tick takes this tick's throughout.
void NativeAdapter::set_substep_rests(Engine& e, int sub) {
    if (e.substeps == 1 || sub == e.substeps - 1) {
        return;
    }
    const double fraction = static_cast<double>(sub + 1) / static_cast<double>(e.substeps);
    for (const kernel::JointDrive& drive : e.drives) {
        if (!drive.enabled) {
            continue;
        }
        for (const kernel::JointDrive& previous : e.previous_drives) {
            if (previous.joint != drive.joint) {
                continue;
            }
            const double damping = previous.damping + ((drive.damping - previous.damping) * fraction);
            if (previous.stiffness == drive.stiffness) {
                e.provider->set_joint_drive(index_of(drive.joint), 0,
                                            previous.rest + ((drive.rest - previous.rest) * fraction), drive.stiffness,
                                            damping);
                continue;
            }
            const double stiffness = previous.stiffness + ((drive.stiffness - previous.stiffness) * fraction);
            const double moment = (previous.stiffness * previous.rest) +
                                  (((drive.stiffness * drive.rest) - (previous.stiffness * previous.rest)) * fraction);
            double rest = drive.rest;
            if (stiffness > 0.0) {
                rest = moment / stiffness;
            }
            e.provider->set_joint_drive(index_of(drive.joint), 0, rest, stiffness, damping);
        }
    }
}

void NativeAdapter::keep_scheme_decay(Engine& e) {
    const eng::MultibodyOutputs& out = e.provider->outputs();
    for (const Eigen::Index joint : e.driven) {
        const Eigen::VectorXd& decay = out.joints[static_cast<std::size_t>(joint)].scheme_decay;
        if (decay.size() == 0) {
            continue;
        }
        const auto neutral = static_cast<std::size_t>(joint);
        std::vector<DrivenSchemeDecay>& kept = e.scheme_decay->values;
        auto at = std::ranges::find_if(kept,
                                       [neutral](const DrivenSchemeDecay& d) { return d.joint >= neutral; });
        if (at == kept.end() || at->joint != neutral) {
            at = kept.insert(at, DrivenSchemeDecay{neutral, 0.0});
        }
        at->decay = std::max(at->decay, decay.maxCoeff());
    }
}

// PHY-041, PHY-036: what the engine step that began at start (s) says of each rope.
void NativeAdapter::keep_ropes(Engine& e, double start) {
    RopeRecord& record = *e.rope_reports;
    ++record.steps;
    const std::vector<eng::RopeOutput>& ropes = e.provider->outputs().ropes;
    for (std::size_t r = 0; r < ropes.size(); ++r) {
        const eng::RopeOutput& out = ropes[r];
        RopeReport& kept = record.ropes[r];
        if (out.set_returned) {
            if (kept.returned_steps == 0) {
                kept.first_return = start;
            }
            ++kept.returned_steps;
        }
        if (out.energy_share > record.limit) {
            ++kept.steps_over;
        }
        if (out.energy_share > kept.share) {
            kept.share = out.energy_share;
            kept.share_time = start;
            kept.turn = out.turn;
        }
        kept.held_tension = out.held_tension;
    }
}

// PHY-039: the tier's counts and the bias line's velocity part, the largest angular rate of a neutral body's joint
// (a revolute or planar rotation rate, a spherical or free joint's angular speed; engine order angular first).
void NativeAdapter::keep_tier(Engine& e) {
    e.tier->class_changes += e.last_health.class_changes;
    e.tier->restarts += e.last_health.scheme_restarts;
    const eng::MultibodyProvider& provider = *e.provider;
    for (std::size_t b = 0; b < e.neutral_bodies; ++b) {
        const Eigen::Index offset = provider.velocity_offset(index_of(b));
        double rate = 0.0;
        switch (item(e.joint_types, index_of(b))) {
            case eng::JointType::Revolute:
                rate = std::abs(e.state.v[offset]);
                break;
            case eng::JointType::Planar:
                rate = std::abs(e.state.v[offset + 2]);
                break;
            case eng::JointType::Spherical:
            case eng::JointType::Free:
                rate = e.state.v.segment(offset, 3).norm();
                break;
            case eng::JointType::Prismatic:
            case eng::JointType::Fixed:
            case eng::JointType::Translation:
                break;
        }
        e.tier->largest_rate = std::max(e.tier->largest_rate, rate);
    }
}

void NativeAdapter::keep_efficiency_damping(Engine& e) {
    if (e.state.t < e.provider->config().carried_evaluation_start) {
        return;
    }
    const std::vector<eng::TransmissionOutput>& out = e.provider->outputs().transmissions;
    for (std::size_t t = 0; t < out.size(); ++t) {
        if (out[t].efficiency_loss_energy == 0.0 && out[t].efficiency_loss_error == 0.0) {
            continue;
        }
        std::vector<EfficiencyDamping>& kept = e.efficiency_damping->values;
        auto at = std::ranges::find_if(kept, [t](const EfficiencyDamping& d) { return d.transmission >= t; });
        if (at == kept.end() || at->transmission != t) {
            at = kept.insert(at, EfficiencyDamping{t, 0.0, 0.0});
        }
        at->error += out[t].efficiency_loss_error;
        at->energy += out[t].efficiency_loss_energy;
    }
}

// ===== Step and outputs ==================================================

// The engine overwrites its events every engine step: each step's are appended here, so a tick of several engine
// steps lists every event once (ruling 40). Spring changes are listed by the mid-run entry with their spring index,
// so the engine's per-node spring events are kept on events() only.
namespace {

void collect_events(const std::vector<eng::ModelChangeEvent>& events, std::vector<ModelChangeRecord>& records,
                    std::vector<kernel::ModelChangeEvent>& changes) {
    for (const eng::ModelChangeEvent& event : events) {
        ModelChangeRecord r;
        r.kind = change_kind(event.kind);
        if (event.kind == eng::ModelChange::LoadReleased) {
            r.source = load_source(event.source);
        }
        r.target = event.target;
        r.index = event.index;
        r.value = event.value;
        r.limit = event.limit;
        r.time = event.time;
        records.push_back(r);
        kernel::ModelChangeEvent change;
        change.index = static_cast<std::int64_t>(event.target);
        switch (event.kind) {
            case eng::ModelChange::SpringOffset:
            case eng::ModelChange::SpringStiffness:
                continue;
            case eng::ModelChange::ConstraintDisabled:
                change.kind = kernel::ModelChangeKind::ConstraintDisabled;
                change.source = kernel::ModelChangeSource::Constraint;
                break;
            case eng::ModelChange::LoadReleased:
                change.kind = kernel::ModelChangeKind::LoadReleased;
                change.source = kernel::ModelChangeSource::Constraint;
                if (event.source == eng::LoadSource::Rope) {
                    change.source = kernel::ModelChangeSource::Rope;
                }
                if (event.source == eng::LoadSource::Payload) {
                    change.source = kernel::ModelChangeSource::Payload;
                    change.value = static_cast<double>(event.index);
                }
                break;
            case eng::ModelChange::RopeSnapped:
                change.kind = kernel::ModelChangeKind::RopeSnapped;
                change.source = kernel::ModelChangeSource::Rope;
                change.value = event.value;
                break;
            case eng::ModelChange::PayloadAttached:
                change.kind = kernel::ModelChangeKind::PayloadAttached;
                change.source = kernel::ModelChangeSource::Payload;
                change.value = static_cast<double>(event.index);
                break;
            case eng::ModelChange::PayloadMass:
                change.kind = kernel::ModelChangeKind::PayloadMass;
                change.source = kernel::ModelChangeSource::Payload;
                change.value = event.value;
                break;
        }
        changes.push_back(change);
    }
}

}  // namespace

// ENG-054, PHY-038: the solve at the second step's start, with this tick's drives (set_substep_rests applied them).
// Every transmission shaft without an enabled drive in the solve is listed: it was solved free.
void NativeAdapter::apply_static_start(Engine& e) {
    eng::MultibodyProvider& provider = *e.provider;
    for (std::size_t b = 0; b < e.neutral_bodies; ++b) {
        if (e.shaft_of[b] < 0) {
            continue;
        }
        bool driven = false;
        for (const kernel::JointDrive& drive : e.drives) {
            if (drive.enabled && drive.joint == b) {
                driven = true;
            }
        }
        if (!driven) {
            e.static_start->undriven.push_back(provider.model().bodies[b].name);
        }
    }
    eng::StaticStartResult start;
    try {
        start = provider.static_start(e.state);
    } catch (const eng::EngineError& error) {
        throw AdapterError(e.steps, "engine: " + error.cause() +
                                        ". Leave `static_start` out of the case and set `evaluate_from`, under its "
                                        "`integrity`, to a time when the machine has come to rest");
    }
    provider.mark_static_start(e.state);
    e.static_start->applied = true;
    e.static_start->iterations = start.iterations;
    e.static_start->largest_change = start.largest_change;
    e.static_start->residual = start.residual;
    if (start.coordinate >= 0) {
        e.static_start->coordinate = provider.coordinate_label(start.coordinate);
    }
}

// ENG-052: the start the check of the carried loads sees, kept so that other step lengths can be asked of it. The first
// step's drives are this tick's at every count of engine steps (set_substep_rests: no tick before it).
void NativeAdapter::keep_carried_start(Engine& e, bool held) {
    const std::vector<eng::LumpedBeam>& members = e.provider->model().members;
    if (std::ranges::all_of(members, [](const eng::LumpedBeam& beam) { return beam.carried.empty(); })) {
        return;
    }
    const auto provider = std::make_shared<const eng::MultibodyProvider>(*e.provider);
    eng::State start = e.state;
    if (held) {
        start.v.setZero();
    }
    e.carried->takes = [provider, start, step = e.h * static_cast<double>(e.substeps)](int count) {
        try {
            return provider->carried_start_taken(start, step / static_cast<double>(count));
        } catch (const eng::EngineError&) {
            // Not the check's own refusal: the start itself is wrong, which ends the run whatever the count.
            return true;
        }
    };
}

namespace {

// Every count up to this is asked, for the check is not monotone; beyond it one ask can cost a tenth of a second for
// each of thousands (a carriage's foot is searched along its member), so halving finds one whose next is refused.
constexpr int counts_asked = 100;

// What the refusal says to do: the most below the first count that the check refuses, `refused` the run's own.
std::string carried_advice(const std::function<bool(int)>& takes, int refused) {
    int most = 0;
    while (most < counts_asked && most + 1 < refused && takes(most + 1)) {
        ++most;
    }
    if (most == counts_asked) {
        int above = refused;
        while (above - most > 1) {
            const int middle = most + ((above - most) / 2);
            if (takes(middle)) {
                most = middle;
            } else {
                above = middle;
            }
        }
    }
    if (most == 0) {
        return "Not even `substeps: 1` runs: leave `flexible` out of this body";
    }
    return "The most that runs is `physics: {substeps: " + std::to_string(most) + "}`";
}

}  // namespace

void NativeAdapter::step() {
    Engine& e = engine("step");
    eng::MultibodyProvider& provider = *e.provider;
    e.events.clear();
    std::vector<kernel::ModelChangeEvent> changes = std::move(e.pending_changes);
    e.pending_changes.clear();
    double drift = 0.0;
    int iterations = 0;
    bool converged = true;
    const bool held = e.static_start->requested && e.steps == 0;
    // Per drive: joint_drive_force summed over the substeps (PHY-040).
    std::vector<double> through_backlash(e.drives.size(), 0.0);
    for (int sub = 0; sub < e.substeps; ++sub) {
        const double start = e.state.t;
        try {
            if (sub > 0) {
                apply_inputs(e, e.inputs);
            }
            if (sub == 0 && e.steps == 0) {
                keep_carried_start(e, held);
            }
            if (held) {
                e.last_health = provider.hold(e.state, e.h);
            } else {
                set_substep_rests(e, sub);
                if (e.static_start->requested && !e.static_start->applied) {
                    apply_static_start(e);
                }
                if (e.on_tier && e.tier->steps == 0) {
                    e.tier->balanced_start = provider.static_start_applied(e.state);
                }
                e.last_health = provider.step(*e.integrator, e.state);
                ++e.tier->steps;
                if (e.on_tier) {
                    keep_tier(e);
                }
            }
        } catch (const AdapterError&) {
            throw;
        } catch (const eng::CarriedLagError& error) {
            std::string advice = "Take fewer `substeps`";
            if (e.steps == 0 && e.carried->takes) {
                advice = carried_advice(e.carried->takes, e.substeps);
            }
            throw AdapterError(e.steps, "engine: " + error.subject() + ". " + advice + " (" + error.numbers() + ")");
        } catch (const eng::EngineError& error) {
            throw AdapterError(e.steps, "engine: " + error.cause());
        } catch (const std::exception& error) {
            throw AdapterError(e.steps, std::string("engine: ") + error.what());
        }
        for (std::size_t i = 0; i < through_backlash.size(); ++i) {
            if (e.drives[i].enabled) {
                through_backlash[i] += provider.joint_drive_force(index_of(e.drives[i].joint), 0);
            }
        }
        drift = std::max(drift, e.last_health.max_constraint_drift);
        iterations = std::max(iterations, e.last_health.iterations);
        converged = converged && e.last_health.converged;
        collect_events(provider.outputs().events, e.events, changes);
        keep_scheme_decay(e);
        keep_efficiency_damping(e);
        keep_ropes(e, start);
        for (std::size_t m = 0; m < e.carried_deflection.size(); ++m) {
            e.carried_deflection[m] =
                std::max(e.carried_deflection[m], provider.outputs().members[m].carried_deflection);
        }
        for (const eng::CarriedLoadOutput& c : provider.outputs().carried) {
            CarriedMemberRecord& record = e.carried->members.at(static_cast<std::size_t>(c.member));
            const double boundary = eng::lag_stability_boundary(c.lag_omega_h);
            if (c.lag_ratio / boundary > record.lag_ratio / eng::lag_stability_boundary(record.lag_omega_h)) {
                record.lag_ratio = c.lag_ratio;
                record.lag_omega_h = c.lag_omega_h;
            }
            record.lag_factor = std::max(record.lag_factor, c.lag_factor);
        }
        for (std::size_t m = 0; m < e.carried_deflection.size(); ++m) {
            CarriedMemberRecord& record = e.carried->members.at(m);
            const eng::MemberOutput& member = provider.outputs().members[m];
            record.deflection = e.carried_deflection[m];
            record.work = member.carried_work;
            record.peak_force = member.peak_carried_force;
            record.peak_quasi_static = member.peak_quasi_static;
            record.peak_ratio = member.peak_ratio;
            record.unresolved = member.unresolved;
            record.unresolved_time = member.unresolved_time;
            record.peak_position = member.peak_position;
            record.static_floor = member.static_floor;
            record.peak_window_peak = member.peak_window_peak;
            record.peak_relative_deflection = member.peak_relative_deflection;
        }
    }
    e.last_health.max_constraint_drift = drift;
    e.last_health.iterations = iterations;
    e.last_health.converged = converged;
    ++e.steps;
    const eng::MultibodyOutputs& out = provider.outputs();
    kernel::PhysicsOutputs& o = e.outputs;
    o.steps = e.steps;
    o.model_changes = std::move(changes);
    o.bodies.clear();
    o.joints.clear();
    o.joint_positions.clear();
    for (std::size_t b = 0; b < e.neutral_bodies; ++b) {
        const eng::BodyOutput& pose = out.bodies[b];
        o.bodies.push_back(body_state(pose));
        const eng::JointOutput& joint = out.joints[b];
        kernel::JointForce f;
        const eng::JointType type = item(e.joint_types, index_of(b));
        if (type == eng::JointType::Free) {
            for (Eigen::Index k = 0; k < 3; ++k) {
                f.generalized_force.push_back(joint.generalized_force[3 + k]);
            }
            for (Eigen::Index k = 0; k < 3; ++k) {
                f.generalized_force.push_back(joint.generalized_force[k]);
            }
        } else {
            for (const double value : joint.generalized_force) {
                f.generalized_force.push_back(value);
            }
        }
        const Eigen::Index shaft = e.shaft_of[b];
        if (shaft >= 0) {
            f.generalized_force.assign(1, item(out.transmissions, shaft).shaft_load_torque);
        }
        f.reaction.moment = to_vec3(joint.reaction_wrench.head<3>());
        f.reaction.force = to_vec3(joint.reaction_wrench.tail<3>());
        o.joints.push_back(std::move(f));
        double coordinate = 0.0;
        if (type == eng::JointType::Revolute || type == eng::JointType::Prismatic) {
            coordinate = e.state.q[provider.position_offset(index_of(b))];
        }
        o.joint_positions.push_back(coordinate);
    }
    // Member node poses after the neutral bodies (BLD-017, X1): each lumped member in neutral order, its chain bodies
    // root to tip; named <member>.node<k> by mechsim.physics.native.member_node_names.
    for (const Eigen::Index b : e.node_bodies) {
        const eng::BodyOutput& pose = out.bodies[static_cast<std::size_t>(b)];
        o.bodies.push_back(body_state(pose));
    }
    o.constraints.clear();
    for (std::size_t c = 0; c < e.neutral_constraints; ++c) {
        const eng::ConstraintOutput& constraint = out.constraints[c];
        kernel::ConstraintForce f;
        for (const double value : constraint.force) {
            f.force.push_back(value);
        }
        f.translational_error = constraint.translational_error;
        f.rotational_error = constraint.rotational_error;
        o.constraints.push_back(std::move(f));
    }
    o.contacts.clear();
    const auto neutral_body = [&e](Eigen::Index b) {
        if (b < 0 || static_cast<std::size_t>(b) >= e.neutral_bodies) {
            return kernel::kWorldBody;
        }
        return static_cast<std::size_t>(b);
    };
    for (const eng::ContactOutput& contact : out.contacts) {
        kernel::ContactForce f;
        f.body_a = neutral_body(contact.body_a);
        f.body_b = neutral_body(contact.body_b);
        f.point = to_vec3(contact.point);
        f.force = to_vec3(contact.force);
        o.contacts.push_back(f);
    }
    o.members.clear();
    for (const eng::MemberOutput& m : out.members) {
        kernel::MemberEndLoads loads;
        loads.start.moment = to_vec3(m.start_moment);
        loads.start.force = to_vec3(m.start_force);
        loads.end.moment = to_vec3(m.end_moment);
        loads.end.force = to_vec3(m.end_force);
        o.members.push_back(loads);
    }
    o.ropes.clear();
    for (const eng::RopeOutput& r : out.ropes) {
        kernel::RopeTension t;
        t.tension = r.load_end_tension;
        t.max_tension = r.max_tension;
        t.slack = r.load_end_tension <= 0.0;
        o.ropes.push_back(t);
    }
    o.transmissions.clear();
    for (std::size_t t = 0; t < out.transmissions.size(); ++t) {
        const eng::TransmissionOutput& tr = out.transmissions[t];
        const double n = eng::output_per_input(provider.model().transmissions[t]);
        kernel::TransmissionState s;
        s.slip = tr.slip_offset / n;
        s.slipping = tr.slip_active;
        s.shaft_load_torque = tr.shaft_load_torque;
        s.force = tr.force;
        s.stretch = tr.stretch;
        s.power_flow = power_flow(tr.power_flow);
        o.transmissions.push_back(s);
    }
    o.joint_drive_torques.clear();
    for (std::size_t i = 0; i < e.drives.size(); ++i) {
        const kernel::JointDrive& drive = e.drives[i];
        kernel::JointDriveTorque torque;
        torque.joint = drive.joint;
        if (drive.enabled) {
            const Eigen::Index q = provider.position_offset(index_of(drive.joint));
            const Eigen::Index v = provider.velocity_offset(index_of(drive.joint));
            if (provider.joint_backlash(index_of(drive.joint), 0) > 0.0) {
                torque.torque = through_backlash[i] / static_cast<double>(e.substeps);
            } else {
                torque.torque = drive.stiffness * (drive.rest - e.state.q[q]) - drive.damping * e.state.v[v];
            }
        }
        o.joint_drive_torques.push_back(torque);
    }
    e.previous_drives.clear();
    for (const kernel::JointDrive& drive : e.drives) {
        if (drive.enabled) {
            e.previous_drives.push_back(drive);
        }
    }
    e.drives.clear();
    e.inputs = kernel::PhysicsInputs{};
    clear_drives(e);
    o.payloads.clear();
    for (const Eigen::Index body : e.payload_bodies) {
        kernel::PayloadState p;
        p.body = static_cast<std::size_t>(body);
        for (const eng::PayloadOutput& payload : out.payloads) {
            if (payload.body == body) {
                p.attached = payload.attached;
                p.carrier = neutral_body(payload.carrier);
                p.force = to_vec3(payload.force);
            }
        }
        o.payloads.push_back(p);
    }
}

std::vector<std::vector<double>> NativeAdapter::rope_segment_tensions() const {
    const Engine& e = engine("rope_segment_tensions");
    std::vector<std::vector<double>> out;
    for (const eng::RopeOutput& r : e.provider->outputs().ropes) {
        out.push_back(r.tension);
    }
    return out;
}

std::vector<double> NativeAdapter::rope_load_end_tensions() const {
    const Engine& e = engine("rope_load_end_tensions");
    std::vector<double> out;
    for (const eng::RopeOutput& r : e.provider->outputs().ropes) {
        out.push_back(r.load_end_tension);
    }
    return out;
}

std::vector<DrivenSchemeDecay> NativeAdapter::driven_scheme_decay() const {
    return engine("driven_scheme_decay").scheme_decay->values;
}

std::shared_ptr<const DrivenSchemeDecayRecord> NativeAdapter::scheme_decay_record() const { return decay_record_; }

std::shared_ptr<const StaticStartRecord> NativeAdapter::static_start_record() const { return static_start_record_; }

std::shared_ptr<const ContactActivationRecord> NativeAdapter::contact_activation_record() const {
    return contact_record_;
}

std::shared_ptr<const RopeRecord> NativeAdapter::rope_record() const { return rope_record_; }

std::shared_ptr<const TierRecord> NativeAdapter::tier_record() const {
    return tier_record_;
}

std::shared_ptr<const EfficiencyDampingRecord> NativeAdapter::efficiency_damping_record() const {
    return efficiency_record_;
}

std::vector<double> NativeAdapter::carried_deflection() const {
    return engine("carried_deflection").carried_deflection;
}

std::shared_ptr<const CarriedRecord> NativeAdapter::carried_record() const { return carried_record_; }

// ===== Mid-run changes ===================================================

void NativeAdapter::set_spring_offset(std::size_t spring, double offset) {
    Engine& e = engine("set_spring_offset");
    if (spring >= e.springs.size() || !std::isfinite(offset)) {
        throw AdapterError(e.steps, "set_spring_offset: spring " + std::to_string(spring) + " of " +
                                        std::to_string(e.springs.size()) + ", offset finite");
    }
    const auto [first, node] = e.springs[spring];
    if (node < 0) {
        item(e.extras.dofs, first).offset = offset;
    } else {
        try {
            e.provider->set_spring_offset(first, node, offset);
        } catch (const eng::EngineError& error) {
            throw AdapterError(e.steps, "set_spring_offset: engine: " + error.cause());
        }
    }
    e.pending_changes.push_back(kernel::ModelChangeEvent{kernel::ModelChangeKind::SpringOffset,
                                                         kernel::ModelChangeSource::Spring,
                                                         static_cast<std::int64_t>(spring), offset});
}

void NativeAdapter::set_spring_stiffness(std::size_t spring, double stiffness) {
    Engine& e = engine("set_spring_stiffness");
    if (spring >= e.springs.size() || !std::isfinite(stiffness) || stiffness < 0.0) {
        throw AdapterError(e.steps, "set_spring_stiffness: spring " + std::to_string(spring) + " of " +
                                        std::to_string(e.springs.size()) + ", stiffness finite and >= 0");
    }
    const auto [first, node] = e.springs[spring];
    if (node < 0) {
        item(e.extras.dofs, first).stiffness = stiffness;
    } else {
        try {
            e.provider->set_spring_stiffness(first, node, stiffness);
        } catch (const eng::EngineError& error) {
            throw AdapterError(e.steps, "set_spring_stiffness: engine: " + error.cause());
        }
    }
    e.pending_changes.push_back(kernel::ModelChangeEvent{kernel::ModelChangeKind::SpringStiffness,
                                                         kernel::ModelChangeSource::Spring,
                                                         static_cast<std::int64_t>(spring), stiffness});
}

void NativeAdapter::disable_constraint(std::size_t constraint) {
    Engine& e = engine("disable_constraint");
    if (constraint >= e.neutral_constraints) {
        throw AdapterError(e.steps, "disable_constraint: constraint " + std::to_string(constraint) + " of " +
                                        std::to_string(e.neutral_constraints));
    }
    try {
        e.provider->disable_constraint(index_of(constraint));
    } catch (const eng::EngineError& error) {
        throw AdapterError(e.steps, "disable_constraint: engine: " + error.cause());
    }
}

namespace {

// A rope payload is named by the document (DES-050): its mass changes as a welded payload's does, its release is
// every rope ending on it, and an attach to a carrier has no rope form.
const std::vector<std::size_t>* hanging_ropes(
    const std::vector<std::pair<Eigen::Index, std::vector<std::size_t>>>& rope_payloads, std::size_t payload) {
    for (const auto& [body, ropes] : rope_payloads) {
        if (static_cast<std::size_t>(body) == payload) {
            return &ropes;
        }
    }
    return nullptr;
}

std::string body_label(const eng::MultibodyProvider& provider, std::size_t neutral_bodies, std::size_t body) {
    if (body < neutral_bodies) {
        return "body " + std::to_string(body) + " '" + provider.model().bodies[body].name + "'";
    }
    return "body " + std::to_string(body);
}

}  // namespace

// Load index space: a payload body's neutral index releases that payload's weld; neutral body count + r releases rope
// r's load end.
void NativeAdapter::release_load(std::size_t load) {
    Engine& e = engine("release_load");
    try {
        if (load >= e.neutral_bodies) {
            const std::size_t rope = load - e.neutral_bodies;
            if (rope >= e.provider->model().ropes.size()) {
                throw AdapterError(e.steps, "release_load: load " + std::to_string(load) +
                                                " is neither a payload body nor a rope");
            }
            e.provider->release_rope(index_of(rope));
            return;
        }
        if (std::ranges::find(e.payload_bodies, index_of(load)) == e.payload_bodies.end() &&
            hanging_ropes(e.rope_payloads, load) == nullptr) {
            throw AdapterError(e.steps, "release_load: " + body_label(*e.provider, e.neutral_bodies, load) +
                                            " is not a payload the document names");
        }
        set_payload_attachment(load, kernel::kWorldBody);
    } catch (const eng::EngineError& error) {
        throw AdapterError(e.steps, "release_load: engine: " + error.cause());
    }
}

void NativeAdapter::set_payload_mass(std::size_t payload, double mass) {
    Engine& e = engine("set_payload_mass");
    if (std::ranges::find(e.payload_bodies, index_of(payload)) == e.payload_bodies.end() &&
        std::ranges::find(e.fixed_payloads, index_of(payload)) == e.fixed_payloads.end() &&
        hanging_ropes(e.rope_payloads, payload) == nullptr) {
        throw AdapterError(e.steps, "set_payload_mass: " + body_label(*e.provider, e.neutral_bodies, payload) +
                                        " is not a payload the document names");
    }
    try {
        e.provider->set_body_mass(index_of(payload), mass);
    } catch (const eng::EngineError& error) {
        throw AdapterError(e.steps, "set_payload_mass: engine: " + error.cause());
    }
}

void NativeAdapter::set_payload_attachment(std::size_t payload, std::size_t body) {
    Engine& e = engine("set_payload_attachment");
    const std::vector<std::size_t>* ropes = hanging_ropes(e.rope_payloads, payload);
    if (ropes != nullptr) {
        if (body != kernel::kWorldBody) {
            throw AdapterError(e.steps, "set_payload_attachment: payload " + std::to_string(payload) +
                                            " hangs on a rope; attaching it to a carrier has no rope form");
        }
        try {
            for (const std::size_t rope : *ropes) {
                e.provider->release_rope(index_of(rope));
            }
        } catch (const eng::EngineError& error) {
            throw AdapterError(e.steps, "set_payload_attachment: engine: " + error.cause());
        }
        return;
    }
    if (std::ranges::find(e.payload_bodies, index_of(payload)) == e.payload_bodies.end()) {
        throw AdapterError(e.steps, "set_payload_attachment: " + body_label(*e.provider, e.neutral_bodies, payload) +
                                        " is not a payload the document names");
    }
    Eigen::Index carrier = -1;
    bool attached = false;
    for (const eng::WeldAttachment& a : e.provider->attachments()) {
        if (a.body == index_of(payload)) {
            carrier = a.carrier;
        }
    }
    if (body != kernel::kWorldBody) {
        if (body >= e.neutral_bodies || body == payload) {
            throw AdapterError(e.steps, "set_payload_attachment: carrier " + std::to_string(body) + " for payload " +
                                            std::to_string(payload));
        }
        carrier = index_of(body);
        attached = true;
    }
    try {
        e.provider->set_attachment(index_of(payload), carrier, attached, e.state.q);
    } catch (const eng::EngineError& error) {
        throw AdapterError(e.steps, "set_payload_attachment: engine: " + error.cause());
    }
}

void NativeAdapter::set_transmission_slip(std::size_t transmission, double fraction) {
    Engine& e = engine("set_transmission_slip");
    if (transmission >= e.provider->model().transmissions.size() || !std::isfinite(fraction) || fraction < 0.0 ||
        fraction > 1.0) {
        throw AdapterError(e.steps, "set_transmission_slip: transmission " + std::to_string(transmission) +
                                        ", fraction in [0, 1]");
    }
    try {
        e.provider->set_slip(index_of(transmission), fraction);
    } catch (const eng::EngineError& error) {
        throw AdapterError(e.steps, "set_transmission_slip: engine: " + error.cause());
    }
}

}  // namespace mechsim::physics::native
