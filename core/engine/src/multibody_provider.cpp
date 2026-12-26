#include "mechsim/engine/multibody_provider.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/LU>
#include <Eigen/QR>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "bitwise_equal.hpp"
#include "mechsim/engine/engine_error.hpp"
#include "mechsim/engine/joint_backlash.hpp"

namespace mechsim::engine {

using spatial::Matrix6d;
using spatial::Matrix6Xd;
using spatial::Transform;
using spatial::Vector6d;

struct MultibodyProvider::Kinematics {
    std::vector<Transform> up;       // body_X_parent
    std::vector<Transform> world;    // body_X_world
    std::vector<Matrix6Xd> subspace;  // S, body coordinates
    std::vector<Vector6d> velocity;  // body coordinates
    std::vector<Vector6d> bias;      // c_J + v x (S qdot), body coordinates
};

struct MultibodyProvider::ConstraintRows {
    Eigen::MatrixXd jacobian;  // rows x nv, residual rate per generalized velocity
    ConstraintError error;
    Eigen::Vector3d point_a = Eigen::Vector3d::Zero();  // world, m
    Eigen::Vector3d point_b = Eigen::Vector3d::Zero();  // world, m
    std::vector<Eigen::Vector3d> torque_axes;           // world; hinge row k acts as torque along axis k on body_a
};

// ===== Helpers ===========================================================

namespace {

// PHY-039 (6): lambda_max(J W J^T) at or below this share of lambda_max(J H^-1 J^T) reads as a point that cannot move.
constexpr double effective_mass_floor = 1e-10;

template <typename T>
const T& at(const std::vector<T>& items, Eigen::Index i) {
    return items[static_cast<std::size_t>(i)];
}

template <typename T>
T& at(std::vector<T>& items, Eigen::Index i) {
    return items[static_cast<std::size_t>(i)];
}

Eigen::Index count(std::size_t n) { return static_cast<Eigen::Index>(n); }

Eigen::Index joint_positions(JointType type) {
    switch (type) {
        case JointType::Revolute:
        case JointType::Prismatic:
            return 1;
        case JointType::Fixed:
            return 0;
        case JointType::Planar:
        case JointType::Translation:
            return 3;
        case JointType::Spherical:
            return 4;
        case JointType::Free:
            return 7;
    }
    return 0;
}

Eigen::Index joint_velocities(JointType type) {
    switch (type) {
        case JointType::Revolute:
        case JointType::Prismatic:
            return 1;
        case JointType::Fixed:
            return 0;
        case JointType::Planar:
        case JointType::Spherical:
        case JointType::Translation:
            return 3;
        case JointType::Free:
            return 6;
    }
    return 0;
}

struct PlaneBasis {
    Eigen::Vector3d u;
    Eigen::Vector3d w;
};

// Deterministic orthonormal u, w with u x w = n for a unit n.
PlaneBasis plane_basis(const Eigen::Vector3d& n) {
    Eigen::Index smallest = 0;
    n.cwiseAbs().minCoeff(&smallest);
    PlaneBasis basis;
    basis.u = n.cross(Eigen::Vector3d::Unit(smallest)).normalized();
    basis.w = n.cross(basis.u);
    return basis;
}

Eigen::Quaterniond quaternion_at(const Eigen::VectorXd& q, Eigen::Index offset) {
    return {q[offset], q[offset + 1], q[offset + 2], q[offset + 3]};
}

void store_quaternion(Eigen::VectorXd& q, Eigen::Index offset, const Eigen::Quaterniond& r) {
    q[offset] = r.w();
    q[offset + 1] = r.x();
    q[offset + 2] = r.y();
    q[offset + 3] = r.z();
}

// Right-multiplies by the rotation of the body-frame rotation vector, then renormalizes (ENG-010, ENG-011).
Eigen::Quaterniond rotate(const Eigen::Quaterniond& r, const Eigen::Vector3d& rotation_vector) {
    const double angle = rotation_vector.norm();
    Eigen::Quaterniond delta = Eigen::Quaterniond::Identity();
    if (angle > 0.0) {
        delta = Eigen::Quaterniond(Eigen::AngleAxisd(angle, rotation_vector / angle));
    }
    return (r * delta).normalized();
}

// exp(phi^) for a rotation vector phi, the rotation rotate() applies; exactly the identity for phi = 0.
Eigen::Matrix3d exponential(const Eigen::Vector3d& phi) {
    const double angle = phi.norm();
    if (angle > 0.0) {
        return Eigen::AngleAxisd(angle, phi / angle).toRotationMatrix();
    }
    return Eigen::Matrix3d::Identity();
}

bool is_unit(const Eigen::Vector3d& a, double tolerance) {
    return a.allFinite() && std::abs(a.squaredNorm() - 1.0) <= tolerance;
}

bool is_unit(const Eigen::Quaterniond& r, double tolerance) {
    return r.coeffs().allFinite() && std::abs(r.squaredNorm() - 1.0) <= tolerance;
}

std::string body_label(Eigen::Index i) { return "body " + std::to_string(i) + ": "; }

// Why a joint with a backlash takes one holder only (joint_backlash.hpp).
constexpr const char* two_holders =
    "both would hold the one massless part behind the backlash, which this tier does not solve (ENG-015)";

void validate_config(const MultibodyConfig& config) {
    if (!(config.rope_energy_limit > 0.0)) {
        throw InvalidConfigError(0.0, "rope energy limit must be positive");
    }
    if (config.rope_return_cap < 1) {
        throw InvalidConfigError(0.0, "rope return cap must be at least 1");
    }
    if (config.iteration_cap < 1) {
        throw InvalidConfigError(0.0, "constraint iteration cap must be at least 1");
    }
    if (config.projection_iterations < 0) {
        throw InvalidConfigError(0.0, "projection iterations must be non-negative");
    }
    const std::vector<std::pair<double, std::string>> positive = {
        {config.velocity_tolerance, "constraint velocity tolerance"},
        {config.drift_threshold_m, "translational drift threshold"},
        {config.drift_threshold_rad, "rotational drift threshold"},
        {config.unit_tolerance, "unit tolerance"},
        {config.friction_slip_threshold, "friction slip threshold"},
    };
    for (const auto& [value, name] : positive) {
        if (!std::isfinite(value) || value <= 0.0) {
            throw InvalidConfigError(0.0, name + " must be finite and positive");
        }
    }
}

void validate_joint_vector(const Eigen::VectorXd& values, Eigen::Index dofs, bool non_negative,
                           const std::string& what) {
    if (values.size() == 0) {
        return;
    }
    if (values.size() != dofs) {
        throw InvalidModelError(0.0, what + " must be empty or have one entry per joint velocity");
    }
    if (!values.allFinite()) {
        throw InvalidModelError(0.0, what + " is not finite");
    }
    if (non_negative && values.minCoeff() < 0.0) {
        throw InvalidModelError(0.0, what + " must not be negative");
    }
}

void validate_limits(const Joint& joint, const std::string& label) {
    const bool has_limit = joint.lower.size() > 0 || joint.upper.size() > 0;
    if (!has_limit) {
        return;
    }
    if (joint.type != JointType::Revolute && joint.type != JointType::Prismatic) {
        throw InvalidModelError(0.0, label + "joint travel limits need a Revolute or Prismatic joint");
    }
    if (joint.lower.size() > 1 || joint.upper.size() > 1) {
        throw InvalidModelError(0.0, label + "joint limit must be empty or have one entry per joint velocity");
    }
    double lower = -std::numeric_limits<double>::infinity();
    double upper = std::numeric_limits<double>::infinity();
    if (joint.lower.size() == 1) {
        lower = joint.lower[0];
        if (std::isnan(lower) || lower == std::numeric_limits<double>::infinity()) {
            throw InvalidModelError(0.0, label + "joint lower limit must be a number below +infinity");
        }
    }
    if (joint.upper.size() == 1) {
        upper = joint.upper[0];
        if (std::isnan(upper) || upper == -std::numeric_limits<double>::infinity()) {
            throw InvalidModelError(0.0, label + "joint upper limit must be a number above -infinity");
        }
    }
    if (lower > upper) {
        throw InvalidModelError(0.0, label + "joint lower limit is above the upper limit");
    }
}

void validate_body(const Body& body, Eigen::Index i, double tolerance) {
    const std::string label = body_label(i);
    if (body.parent < -1 || body.parent >= i) {
        throw InvalidModelError(0.0, label + "parent must be the world (-1) or an earlier body");
    }
    if (!std::isfinite(body.mass) || body.mass <= 0.0) {
        throw InvalidModelError(0.0, label + "mass must be finite and positive");
    }
    if (!body.com.allFinite()) {
        throw InvalidModelError(0.0, label + "center of mass is not finite");
    }
    if (!body.inertia.allFinite()) {
        throw InvalidModelError(0.0, label + "inertia is not finite");
    }
    if (body.inertia != body.inertia.transpose()) {
        throw InvalidModelError(0.0, label + "inertia is not symmetric");
    }
    if (!body.joint.position.allFinite()) {
        throw InvalidModelError(0.0, label + "joint position is not finite");
    }
    if (!is_unit(body.joint.orientation, tolerance)) {
        throw InvalidModelError(0.0, label + "joint orientation is not a unit quaternion");
    }
    const JointType type = body.joint.type;
    const bool uses_axis = type == JointType::Revolute || type == JointType::Prismatic || type == JointType::Planar;
    if (uses_axis && !is_unit(body.joint.axis, tolerance)) {
        throw InvalidModelError(0.0, label + "joint axis is not a unit vector");
    }
    const Eigen::Index dofs = joint_velocities(type);
    validate_joint_vector(body.joint.stiffness, dofs, true, label + "joint stiffness");
    validate_joint_vector(body.joint.damping, dofs, true, label + "joint damping");
    validate_joint_vector(body.joint.rest, dofs, false, label + "joint rest position");
    if (!uses_axis && (body.joint.stiffness.size() > 0 || body.joint.rest.size() > 0)) {
        throw InvalidModelError(0.0, label + "joint stiffness and rest position need a Revolute, Prismatic or "
                                             "Planar joint");
    }
    validate_joint_vector(body.joint.friction, dofs, true, label + "joint friction");
    if (!uses_axis && body.joint.friction.size() > 0) {
        throw InvalidModelError(0.0, label + "joint friction needs a Revolute, Prismatic or Planar joint");
    }
    validate_joint_vector(body.joint.backlash, dofs, true, label + "joint backlash");
    if (!uses_axis && body.joint.backlash.size() > 0) {
        throw InvalidModelError(0.0, label +
                                         "joint backlash needs a Revolute, Prismatic or Planar joint: nothing "
                                         "drives or holds any other (ENG-015)");
    }
    validate_limits(body.joint, label);
}

void validate_constraint(const LoopConstraint& c, Eigen::Index i, Eigen::Index bodies, double tolerance) {
    const std::string label = "constraint " + std::to_string(i) + ": ";
    if (c.body_a < 0 || c.body_a >= bodies || c.body_b < 0 || c.body_b >= bodies) {
        throw InvalidModelError(0.0, label + "references a missing body");
    }
    if (c.body_a == c.body_b) {
        throw InvalidModelError(0.0, label + "joins a body to itself");
    }
    if (!c.point_a.allFinite() || !c.point_b.allFinite()) {
        throw InvalidModelError(0.0, label + "point is not finite");
    }
    if (c.type == ConstraintType::Hinge && (!is_unit(c.axis_a, tolerance) || !is_unit(c.axis_b, tolerance))) {
        throw InvalidModelError(0.0, label + "hinge axis is not a unit vector");
    }
}

void validate_transmission(const Transmission& t, Eigen::Index i, const std::vector<Body>& bodies) {
    validate_transmission_parameters(t, i);
    const std::string label = "transmission " + std::to_string(i) + ": ";
    const Eigen::Index n = count(bodies.size());
    if (t.input_body < 0 || t.input_body >= n || t.output_body < 0 || t.output_body >= n) {
        throw InvalidModelError(0.0, label + "references a missing body");
    }
    if (t.input_body == t.output_body) {
        throw InvalidModelError(0.0, label + "couples a body to itself");
    }
    if (at(bodies, t.input_body).joint.type != JointType::Revolute) {
        throw InvalidModelError(0.0, label + "input shaft needs a Revolute joint");
    }
    JointType output = JointType::Prismatic;
    if (t.type == TransmissionType::GearPair) {
        output = JointType::Revolute;
    }
    if (at(bodies, t.output_body).joint.type != output) {
        throw InvalidModelError(0.0, label + "output joint type does not match the transmission type");
    }
}

// Wrench given world-aligned at a world point, expressed as a force vector in body coordinates.
Vector6d to_body(const Transform& body_from_world, const Eigen::Vector3d& point, const Eigen::Vector3d& torque,
                 const Eigen::Vector3d& force) {
    Vector6d out;
    const Eigen::Vector3d arm = point - body_from_world.translation;
    out.head<3>() = body_from_world.rotation * (torque + arm.cross(force));
    out.tail<3>() = body_from_world.rotation * force;
    return out;
}

Eigen::Vector3d world_point(const Transform& body_from_world, const Eigen::Vector3d& local) {
    return body_from_world.translation + body_from_world.rotation.transpose() * local;
}

}  // namespace

// ===== Construction ======================================================

MultibodyProvider::MultibodyProvider(MultibodyModel model, MultibodyConfig config)
    : model_(std::move(model)), config_(config) {
    validate_config(config_);
    if (!model_.gravity.allFinite()) {
        throw InvalidModelError(0.0, "gravity is not finite");
    }
    validate_drag_model();
    const Eigen::Index n = count(model_.bodies.size());
    for (Eigen::Index i = 0; i < n; ++i) {
        const Body& body = at(model_.bodies, i);
        validate_body(body, i, config_.unit_tolerance);
        q_offset_.push_back(nq_);
        v_offset_.push_back(nv_);
        nq_ += joint_positions(body.joint.type);
        nv_ += joint_velocities(body.joint.type);
        Transform placement;
        placement.rotation = body.joint.orientation.toRotationMatrix().transpose();
        placement.translation = body.joint.position;
        placement_.push_back(placement);
        inertia_.push_back(spatial::inertia(body.mass, body.com, body.inertia));
    }
    stiffness_ = Eigen::VectorXd::Zero(nv_);
    damping_ = Eigen::VectorXd::Zero(nv_);
    rest_ = Eigen::VectorXd::Zero(nv_);
    friction_ = Eigen::VectorXd::Zero(nv_);
    limit_overshoot_ = Eigen::VectorXd::Zero(nv_);
    drive_stiffness_ = Eigen::VectorXd::Zero(nv_);
    drive_damping_ = Eigen::VectorXd::Zero(nv_);
    drive_rest_ = Eigen::VectorXd::Zero(nv_);
    driven_.assign(static_cast<std::size_t>(nv_), 0);
    backlash_ = Eigen::VectorXd::Zero(nv_);
    drive_applied_ = Eigen::VectorXd::Zero(nv_);
    dof_position_.assign(static_cast<std::size_t>(nv_), -1);
    for (Eigen::Index i = 0; i < n; ++i) {
        const Joint& joint = at(model_.bodies, i).joint;
        const Eigen::Index ov = at(v_offset_, i);
        std::uint8_t sprung = 0;
        if (joint.stiffness.size() > 0) {
            stiffness_.segment(ov, joint.stiffness.size()) = joint.stiffness;
            sprung = 1;
        }
        sprung_.push_back(sprung);
        if (joint.friction.size() > 0) {
            friction_.segment(ov, joint.friction.size()) = joint.friction;
        }
        if (joint.backlash.size() > 0) {
            backlash_.segment(ov, joint.backlash.size()) = joint.backlash;
        }
        for (Eigen::Index k = 0; k < joint.backlash.size(); ++k) {
            dof_position_[static_cast<std::size_t>(ov + k)] = at(q_offset_, i) + k;
            if (joint.backlash[k] > 0.0) {
                backlash_dofs_.push_back(ov + k);
            }
        }
        if (joint.lower.size() == 1 && std::isfinite(joint.lower[0])) {
            limits_.push_back(LimitRow{i, ov, at(q_offset_, i), joint.lower[0], 1.0});
        }
        if (joint.upper.size() == 1 && std::isfinite(joint.upper[0])) {
            limits_.push_back(LimitRow{i, ov, at(q_offset_, i), joint.upper[0], -1.0});
        }
        if (joint.damping.size() > 0) {
            damping_.segment(ov, joint.damping.size()) = joint.damping;
        }
        if (joint.rest.size() > 0) {
            rest_.segment(ov, joint.rest.size()) = joint.rest;
        }
    }
    for (Eigen::Index i = 0; i < count(model_.constraints.size()); ++i) {
        validate_constraint(at(model_.constraints, i), i, n, config_.unit_tolerance);
    }
    for (Eigen::Index i = 0; i < count(model_.transmissions.size()); ++i) {
        const Transmission& t = at(model_.transmissions, i);
        validate_transmission(t, i, model_.bodies);
        slip_.push_back(t.slip);
        slip_offset_.push_back(0.0);
    }
    prepare_backlash();
    setup_members_and_ropes();
    clear_inputs();
}

Eigen::Index MultibodyProvider::position_size() const { return nq_; }

Eigen::Index MultibodyProvider::velocity_size() const { return nv_; }

const MultibodyModel& MultibodyProvider::model() const noexcept { return model_; }

const MultibodyConfig& MultibodyProvider::config() const noexcept { return config_; }

Eigen::Index MultibodyProvider::position_offset(Eigen::Index body) const { return at(q_offset_, body); }

Eigen::Index MultibodyProvider::velocity_offset(Eigen::Index body) const { return at(v_offset_, body); }

Eigen::VectorXd MultibodyProvider::neutral_positions() const {
    Eigen::VectorXd q = Eigen::VectorXd::Zero(nq_);
    for (Eigen::Index i = 0; i < count(model_.bodies.size()); ++i) {
        const JointType type = at(model_.bodies, i).joint.type;
        if (type == JointType::Spherical) {
            q[at(q_offset_, i)] = 1.0;
        }
        if (type == JointType::Free) {
            q[at(q_offset_, i) + 3] = 1.0;
        }
    }
    return q;
}

// ===== Kinematics ========================================================

MultibodyProvider::Kinematics MultibodyProvider::kinematics(const Eigen::VectorXd& q, const Eigen::VectorXd& v) const {
    Kinematics kin;
    for (Eigen::Index i = 0; i < count(model_.bodies.size()); ++i) {
        const Body& body = at(model_.bodies, i);
        const Joint& joint = body.joint;
        const Eigen::Index oq = at(q_offset_, i);
        const Eigen::Index ov = at(v_offset_, i);
        const Eigen::Index dofs = joint_velocities(joint.type);
        Transform xj;
        Matrix6Xd s = Matrix6Xd::Zero(6, dofs);
        Vector6d cj = Vector6d::Zero();
        switch (joint.type) {
            case JointType::Revolute: {
                xj.rotation = Eigen::AngleAxisd(q[oq], joint.axis).toRotationMatrix().transpose();
                s.col(0).head<3>() = joint.axis;
                break;
            }
            case JointType::Prismatic: {
                xj.translation = q[oq] * joint.axis;
                s.col(0).tail<3>() = joint.axis;
                break;
            }
            case JointType::Fixed: {
                break;
            }
            case JointType::Planar: {
                const PlaneBasis basis = plane_basis(joint.axis);
                xj.rotation = Eigen::AngleAxisd(q[oq + 2], joint.axis).toRotationMatrix().transpose();
                xj.translation = q[oq] * basis.u + q[oq + 1] * basis.w;
                s.col(0).tail<3>() = xj.rotation * basis.u;
                s.col(1).tail<3>() = xj.rotation * basis.w;
                s.col(2).head<3>() = joint.axis;
                const Eigen::Vector3d slide = xj.rotation * (v[ov] * basis.u + v[ov + 1] * basis.w);
                cj.tail<3>() = -(v[ov + 2] * joint.axis).cross(slide);
                break;
            }
            case JointType::Spherical: {
                xj.rotation = quaternion_at(q, oq).toRotationMatrix().transpose();
                s.topRows<3>().setIdentity();
                break;
            }
            case JointType::Free: {
                xj.rotation = quaternion_at(q, oq + 3).toRotationMatrix().transpose();
                xj.translation = q.segment<3>(oq);
                s.setIdentity();
                break;
            }
            case JointType::Translation: {
                xj.translation = q.segment<3>(oq);
                s.bottomRows<3>().setIdentity();
                break;
            }
        }
        const Transform up = xj.then_from(at(placement_, i));
        const Vector6d vj = s * v.segment(ov, dofs);
        Vector6d velocity = vj;
        Transform world = up;
        if (body.parent >= 0) {
            velocity += up.motion(at(kin.velocity, body.parent));
            world = up.then_from(at(kin.world, body.parent));
        }
        kin.up.push_back(up);
        kin.world.push_back(world);
        kin.subspace.push_back(s);
        kin.velocity.push_back(velocity);
        kin.bias.emplace_back(cj + spatial::cross_motion(velocity, vj));
    }
    return kin;
}

namespace {

constexpr std::size_t kinematics_memo_capacity = 16;

}  // namespace

MultibodyProvider::KinematicsMemo::KinematicsMemo(const KinematicsMemo& other) {
    entries.reserve(other.entries.size());
    for (const std::shared_ptr<KinematicsEntry>& entry : other.entries) {
        entries.push_back(std::make_shared<KinematicsEntry>(*entry));
    }
}

MultibodyProvider::KinematicsMemo& MultibodyProvider::KinematicsMemo::operator=(const KinematicsMemo& other) {
    if (this != &other) {
        KinematicsMemo copy(other);
        entries = std::move(copy.entries);
    }
    return *this;
}

std::shared_ptr<MultibodyProvider::KinematicsEntry> MultibodyProvider::kinematics_entry(const Eigen::VectorXd& q,
                                                                                        const Eigen::VectorXd& v,
                                                                                        bool positions_only) const {
    for (auto it = kinematics_memo_.entries.begin(); it != kinematics_memo_.entries.end(); ++it) {
        const KinematicsEntry& entry = **it;
        if (detail::bitwise_equal(entry.q, q) && (positions_only || detail::bitwise_equal(entry.v, v))) {
            std::shared_ptr<KinematicsEntry> found = *it;
            kinematics_memo_.entries.erase(it);
            kinematics_memo_.entries.push_back(found);
            return found;
        }
    }
    auto entry = std::make_shared<KinematicsEntry>();
    entry->q = q;
    entry->v = v;
    entry->kin = std::make_shared<const Kinematics>(kinematics(q, v));
    if (kinematics_memo_.entries.size() >= kinematics_memo_capacity) {
        kinematics_memo_.entries.erase(kinematics_memo_.entries.begin());
    }
    kinematics_memo_.entries.push_back(entry);
    return entry;
}

const std::vector<MultibodyProvider::ConstraintRows>& MultibodyProvider::entry_rows(KinematicsEntry& entry) const {
    if (!entry.rows) {
        entry.rows = std::make_shared<const std::vector<ConstraintRows>>(all_rows(*entry.kin));
    }
    return *entry.rows;
}

const Eigen::MatrixXd& MultibodyProvider::entry_mass(KinematicsEntry& entry) const {
    if (!entry.mass) {
        entry.mass = std::make_shared<const Eigen::MatrixXd>(mass_matrix(*entry.kin));
    }
    return *entry.mass;
}

// ===== Dynamics ==========================================================

// Composite rigid body algorithm; the lower triangle is computed and mirrored so H is exactly symmetric.
Eigen::MatrixXd MultibodyProvider::mass_matrix(const Kinematics& kin) const {
    const Eigen::Index n = count(model_.bodies.size());
    std::vector<Matrix6d> composite = inertia_;
    for (Eigen::Index i = n - 1; i >= 0; --i) {
        const Eigen::Index parent = at(model_.bodies, i).parent;
        if (parent >= 0) {
            const Matrix6d x = at(kin.up, i).motion_matrix();
            at(composite, parent) += x.transpose() * at(composite, i) * x;
        }
    }
    Eigen::MatrixXd lower = Eigen::MatrixXd::Zero(nv_, nv_);
    for (Eigen::Index i = 0; i < n; ++i) {
        const Matrix6Xd& si = at(kin.subspace, i);
        const Eigen::Index dofs = si.cols();
        if (dofs == 0) {
            continue;
        }
        Matrix6Xd f = at(composite, i) * si;
        lower.block(at(v_offset_, i), at(v_offset_, i), dofs, dofs) = si.transpose() * f;
        Eigen::Index j = i;
        while (at(model_.bodies, j).parent >= 0) {
            f = at(kin.up, j).motion_matrix().transpose() * f;
            j = at(model_.bodies, j).parent;
            const Matrix6Xd& sj = at(kin.subspace, j);
            if (sj.cols() > 0) {
                lower.block(at(v_offset_, i), at(v_offset_, j), dofs, sj.cols()) = f.transpose() * sj;
            }
        }
    }
    Eigen::MatrixXd full = lower.selfadjointView<Eigen::Lower>();
    if (config_.carried_added_mass && !carried_.empty()) {
        full += carried_mass_block(kin);
    }
    return full;
}

// Recursive Newton-Euler: generalized forces for qdd with the given external body forces (body coordinates).
Eigen::VectorXd MultibodyProvider::inverse_dynamics(const Kinematics& kin, const Eigen::VectorXd& qdd,
                                                    const Vector6d& base_acceleration,
                                                    const std::vector<Vector6d>& external, bool velocity_terms,
                                                    std::vector<Vector6d>& body_forces) const {
    const Eigen::Index n = count(model_.bodies.size());
    std::vector<Vector6d> acceleration(static_cast<std::size_t>(n), Vector6d::Zero());
    body_forces.assign(static_cast<std::size_t>(n), Vector6d::Zero());
    for (Eigen::Index i = 0; i < n; ++i) {
        const Eigen::Index parent = at(model_.bodies, i).parent;
        const Matrix6Xd& s = at(kin.subspace, i);
        Vector6d a = s * qdd.segment(at(v_offset_, i), s.cols());
        if (parent >= 0) {
            a += at(kin.up, i).motion(at(acceleration, parent));
        } else {
            a += at(kin.up, i).motion(base_acceleration);
        }
        if (velocity_terms) {
            a += at(kin.bias, i);
        }
        const Matrix6d& inertia = at(inertia_, i);
        Vector6d f = inertia * a - at(external, i);
        if (velocity_terms) {
            f += spatial::cross_force(at(kin.velocity, i), inertia * at(kin.velocity, i));
        }
        at(acceleration, i) = a;
        at(body_forces, i) = f;
    }
    Eigen::VectorXd tau = Eigen::VectorXd::Zero(nv_);
    for (Eigen::Index i = n - 1; i >= 0; --i) {
        const Matrix6Xd& s = at(kin.subspace, i);
        tau.segment(at(v_offset_, i), s.cols()) = s.transpose() * at(body_forces, i);
        const Eigen::Index parent = at(model_.bodies, i).parent;
        if (parent >= 0) {
            at(body_forces, parent) += at(kin.up, i).inverse_force(at(body_forces, i));
        }
    }
    return tau;
}

std::vector<Vector6d> MultibodyProvider::applied_body_wrenches(const Kinematics& kin, const SolvedStep* solved) const {
    std::vector<Vector6d> out;
    for (Eigen::Index i = 0; i < count(model_.bodies.size()); ++i) {
        const Transform& x = at(kin.world, i);
        const Vector6d& w = at(wrench_, i);
        out.push_back(to_body(x, world_point(x, at(model_.bodies, i).com), w.head<3>(), w.tail<3>()));
    }
    add_rope_wrenches(kin, solved, out);
    add_carried_wrenches(kin, carried_load_, out);
    return out;
}

void MultibodyProvider::evaluate(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                 DynamicsTerms& terms) const {
    const std::shared_ptr<KinematicsEntry> entry = kinematics_entry(q, v, false);
    const Kinematics& kin = *entry->kin;
    terms.mass = entry_mass(*entry);
    Vector6d base = Vector6d::Zero();
    base.tail<3>() = -model_.gravity;
    const std::vector<Vector6d> none(model_.bodies.size(), Vector6d::Zero());
    const Eigen::VectorXd zero = Eigen::VectorXd::Zero(nv_);
    std::vector<Vector6d> forces;
    terms.bias = inverse_dynamics(kin, zero, base, none, true, forces);
    const Eigen::VectorXd external = inverse_dynamics(kin, zero, Vector6d::Zero(), applied_body_wrenches(kin), false,
                                                      forces);
    terms.force = tau_ - external + joint_spring_forces(q, v);
    if (carried_momentum_active_) {
        add_carried_momentum_force(kin, v, terms);
    }
    terms.stiffness = stiffness_.asDiagonal();
    terms.damping = damping_.asDiagonal();
    add_joint_drives(q, v, terms);
    if (!tier_smooth_) {
        add_joint_friction(v, terms);
    }
    add_transmission_terms(q, v, terms);
    add_rope_terms(kin, terms);
    add_drag_terms(kin, v, terms);
    if (!tier_smooth_) {
        try {
            contact_cache_ = add_contact_terms(kin, v, terms);
        } catch (const SolverNonConvergenceError& error) {
            throw SolverNonConvergenceError(t, "contact detection: " + error.cause());
        }
    }
    add_attachment_terms(kin, v, terms);
    record_free_transport(v, terms);
}

// Default tier's Free update (ENG-011, briefs M4-E15, M4-E15b). A Free root's velocity is its body twist (omega, v_o)
// at the body origin in body coordinates; c is its com in the body frame, v_c = v_o + omega x c, I_c its inertia about
// c. Its bias at the origin is I a_g + V x* I V, and V x* I V = [omega x I_c omega + m c x (omega x v_c); m omega x
// v_c] exactly (v_o x m v_c and omega x (m c x v_c) combine by the Jacobi identity): Euler's gyroscopic torque about
// the com, which is physics and stays explicit, plus the force f_t = m omega x v_c acting at the com, which is the
// frame transport (the rate at which a body frame turning at omega sees a constant world com velocity change). The
// split holds for any c; with c = 0 the transport is [0; m omega x v_o]. The step replaces only the transport:
//   1. evaluate forms the whole bias (the second-order tier uses it as it is) and returns its transport part c_t =
//      [c x f_t; f_t] in DynamicsTerms::transport;
//   2. the default integrator solves (H + h D + h^2 K) dv = h (f - (c - c_t)) - h^2 K v_n for w = v_n + dv and
//      solve_constraints solves the rows on w: the velocity solve and the rows stay in the start frame, the frame in
//      which K's and D's Jacobians (formed at q_n) express the body's motion;
//   3. then the com velocity is carried to the end frame: v_c' = exp(-omega^ h) (w_o + omega x c), v_o' = v_c' -
//      omega x c, omega = omega_w unchanged;
//   4. integrate_positions: R_{n+1} = R_n exp(omega^ h), p_c' = p_c + h R_{n+1} v_c', p_o' = p_c' - R_{n+1} c.
// So R_{n+1} v_c' = R_n v_c(w): the com's world velocity gains h times its world acceleration at the step start and
// the com moves by h times its end velocity, a particle's semi-implicit Euler step whatever the spin. Force-free, the
// solve of H = [I_c + m c^ c^T, m c^; m c^T, m I] against [-h omega x I_c omega; 0] gives dv_o = c x domega, so
// v_c(w) = v_c,n and a constant world com velocity stays constant to round-off. Carrying v_n before the solve instead
// would apply the start frame's impulse in the end frame, h omega x (h F / m) per step (sideways h omega x g under
// gravity). Scope: a Free root without children; any other Free joint keeps the explicit velocity transport and takes
// step 4, consistent with it to first order (R_{n+1} (I - h omega^) = R_n + O(h^2)). A body whose velocity
// coordinates are all exactly 0 at the step start (static_start's pseudo-steps evaluate there; their rate is not a
// velocity) is not carried: its w is O(h), so the omitted rotation is O(h^3) once. The recorded reactions use the
// pre-carry w and leave c_t out of the Newton-Euler balance (record_outputs), the same split as the step.
void MultibodyProvider::record_free_transport(const Eigen::VectorXd& v, DynamicsTerms& terms) const {
    free_transport_.clear();
    free_carry_.resize(0);
    free_split_ = false;
    terms.transport.resize(0);
    const Eigen::Index n = count(model_.bodies.size());
    std::vector<char> has_child(model_.bodies.size(), 0);
    for (Eigen::Index i = 0; i < n; ++i) {
        const Eigen::Index parent = at(model_.bodies, i).parent;
        if (parent >= 0) {
            at(has_child, parent) = 1;
        }
    }
    for (Eigen::Index i = 0; i < n; ++i) {
        const Body& body = at(model_.bodies, i);
        if (body.joint.type != JointType::Free || body.parent >= 0 || at(has_child, i) != 0) {
            continue;
        }
        FreeTransport record;
        record.offset = at(v_offset_, i);
        record.body = i;
        record.com = body.com;
        const Eigen::Vector3d omega = v.segment<3>(record.offset);
        const Eigen::Vector3d com_velocity = v.segment<3>(record.offset + 3) + omega.cross(body.com);
        const Eigen::Vector3d force = body.mass * omega.cross(com_velocity);
        record.moving = (v.segment<6>(record.offset).array() != 0.0).any();
        if (record.moving) {
            record.force << body.com.cross(force), force;
        }
        if ((record.force.array() != 0.0).any()) {
            if (terms.transport.size() == 0) {
                terms.transport = Eigen::VectorXd::Zero(nv_);
            }
            terms.transport.segment<6>(record.offset) = record.force;
        }
        free_transport_.push_back(record);
    }
}

void MultibodyProvider::transport_free_velocities(double h, Eigen::VectorXd& v) const {
    free_split_ = true;
    for (const FreeTransport& record : free_transport_) {
        const Eigen::Vector3d omega = v.segment<3>(record.offset);
        if (!record.moving || (omega.array() == 0.0).all()) {
            continue;
        }
        const Eigen::Vector3d spin = omega.cross(record.com);
        const Eigen::Vector3d com_velocity = v.segment<3>(record.offset + 3) + spin;
        const Eigen::Vector3d carried = (exponential(h * omega).transpose() * com_velocity) - spin;
        if (free_carry_.size() == 0) {
            free_carry_ = Eigen::VectorXd::Zero(nv_);
        }
        free_carry_.segment<3>(record.offset + 3) = carried - v.segment<3>(record.offset + 3);
        v.segment<3>(record.offset + 3) = carried;
    }
}

// Linear velocity of the world point rigidly attached to body, per generalized velocity; zero for the world (-1).
Eigen::MatrixXd MultibodyProvider::point_jacobian(const Kinematics& kin, Eigen::Index body,
                                                  const Eigen::Vector3d& point) const {
    if (body < 0) {
        return Eigen::MatrixXd::Zero(3, nv_);
    }
    const Matrix6Xd j = world_jacobian(kin, body);
    return j.bottomRows<3>() - spatial::skew(point) * j.topRows<3>();
}

// Soft contact per detected point (ENG-020); the derivation is in contact.hpp.
std::vector<MultibodyProvider::ContactRecord> MultibodyProvider::add_contact_terms(const Kinematics& kin,
                                                                                  const Eigen::VectorXd& v,
                                                                                  DynamicsTerms& terms) const {
    std::vector<ContactRecord> out;
    const std::vector<Geometry>& geometries = contact_model_.geometries;
    if (geometries.empty()) {
        return out;
    }
    std::vector<Pose> poses;
    std::vector<Aabb> boxes;
    for (std::size_t g = 0; g < geometries.size(); ++g) {
        const Geometry& geometry = geometries[g];
        Pose pose;
        pose.rotation = geometry.orientation.toRotationMatrix();
        pose.position = geometry.position;
        if (geometry.body >= 0) {
            const Transform& x = at(kin.world, geometry.body);
            pose.rotation = x.rotation.transpose() * pose.rotation;
            pose.position = world_point(x, geometry.position);
        }
        poses.push_back(pose);
        boxes.push_back(bounds(contact_shapes_[g], pose));
    }
    for (const auto& [i, j] : broad_phase(boxes)) {
        const Geometry& ga = geometries[i];
        const Geometry& gb = geometries[j];
        if (ga.body == gb.body || excluded(contact_model_, ga.body, gb.body)) {
            continue;
        }
        const ContactParameters& parameters = contact_parameters(contact_model_, ga.material, gb.material);
        CollisionLimits limits;
        limits.face_manifold = contact_model_.face_manifold;
        for (const ContactPoint& c : collide(contact_shapes_[i], poses[i], contact_shapes_[j], poses[j], limits)) {
            if (!(c.depth > 0.0)) {
                continue;
            }
            ContactRecord record;
            record.jacobian = point_jacobian(kin, gb.body, c.point) - point_jacobian(kin, ga.body, c.point);
            const Eigen::MatrixXd& g = record.jacobian;
            record.rate = g * v;
            record.law = contact_force(parameters, contact_model_.slip_velocity, c, record.rate);
            const ContactForce& f = record.law;
            record.output.body_a = ga.body;
            record.output.body_b = gb.body;
            record.output.point = c.point;
            record.output.normal = c.normal;
            record.output.depth = c.depth;
            record.output.force = -f.force_on_b;
            if (f.active) {
                terms.force += g.transpose() * f.force_on_b;
                terms.stiffness += g.transpose() * f.stiffness * g;
                terms.damping += g.transpose() * f.damping * g;
            }
            out.push_back(std::move(record));
        }
    }
    return out;
}

// Payload weld (ENG-035): implicit 6-DOF spring-damper at the payload's com; the derivation is in contact.hpp.
void MultibodyProvider::add_attachment_terms(const Kinematics& kin, const Eigen::VectorXd& v,
                                             DynamicsTerms& terms) const {
    weld_cache_.clear();
    for (const WeldAttachment& a : attachments_) {
        const Body& payload = at(model_.bodies, a.body);
        const Transform& xp = at(kin.world, a.body);
        const Eigen::Matrix3d rp = xp.rotation.transpose();
        const Eigen::Vector3d com = world_point(xp, payload.com);
        WeldRecord record;
        record.output.body = a.body;
        record.point = com;
        if (!a.attached) {
            weld_cache_.push_back(std::move(record));
            continue;
        }
        Eigen::Matrix3d rc = Eigen::Matrix3d::Identity();
        Eigen::Vector3d pc = Eigen::Vector3d::Zero();
        if (a.carrier >= 0) {
            const Transform& xc = at(kin.world, a.carrier);
            rc = xc.rotation.transpose();
            pc = xc.translation;
        }
        const Eigen::Vector3d offset = com - (pc + rc * a.position);
        const Eigen::AngleAxisd turn(rp * (rc * a.rotation).transpose());
        const Eigen::Vector3d angle = turn.angle() * turn.axis();
        Matrix6Xd g(6, nv_);
        g.topRows<3>() = world_jacobian(kin, a.body).topRows<3>();
        if (a.carrier >= 0) {
            g.topRows<3>() -= world_jacobian(kin, a.carrier).topRows<3>();
        }
        g.bottomRows<3>() = point_jacobian(kin, a.body, com) - point_jacobian(kin, a.carrier, com);
        record.rate = g * v;
        Vector6d error;
        error << angle, offset;
        record.law = weld_force(a, rp, payload.mass, payload.inertia, error, record.rate);
        terms.force += g.transpose() * record.law.start;
        terms.stiffness += g.transpose() * record.law.stiffness * g;
        terms.damping += g.transpose() * record.law.damping * g;
        record.output.carrier = a.carrier;
        record.output.attached = true;
        record.output.force = record.law.start.tail<3>();
        record.jacobian = std::move(g);
        weld_cache_.push_back(std::move(record));
    }
}

// ===== Transmissions =====================================================

// Transmissions (ENG-043 to ENG-048): f gets the shaft torque input, F on the output and -g F on the shaft; in
// contact K += k a b^T and D += c a b^T, a = [g_k, -1], b = [n_eff, -1] over (shaft, output), and the shaft gets the
// efficiency loss as implicit damping at every speed (ruling 47, brief M3-E6), or, in step()'s re-solve for a
// transmission outside the band, as the torque -s L with its capped stop row (ENG-056); self-locking rows recorded for
// solve_constraints in transmission order (ruling 48); derivation in transmission.hpp.
TransmissionCoupling MultibodyProvider::coupling(Eigen::Index transmission, const Eigen::VectorXd& q,
                                                 const Eigen::VectorXd& v) const {
    const Transmission& t = at(couplings_, transmission);
    const Eigen::Index in_q = at(q_offset_, t.input_body);
    const Eigen::Index in_v = at(v_offset_, t.input_body);
    const Eigen::Index out_q = at(q_offset_, t.output_body);
    const Eigen::Index out_v = at(v_offset_, t.output_body);
    double drive = tau_[in_v];
    for (Eigen::Index j = 0; j < count(model_.transmissions.size()); ++j) {
        if (at(model_.transmissions, j).input_body == t.input_body) {
            drive += at(shaft_torque_, j);
        }
    }
    if (t.self_locking) {
        if (at(driven_, in_v) != 0) {
            if (backlash_[in_v] > 0.0) {
                drive += backlash_force(in_v, q[in_q], v[in_v]);
            } else {
                drive += -drive_stiffness_[in_v] * (q[in_q] - drive_rest_[in_v]) - drive_damping_[in_v] * v[in_v];
            }
        }
        drive += joint_spring_forces(q, v)[in_v];
        const std::shared_ptr<KinematicsEntry> entry = kinematics_entry(q, v, false);
        const Kinematics& kin = *entry->kin;
        std::vector<Vector6d> forces;
        drive -= inverse_dynamics(kin, Eigen::VectorXd::Zero(nv_), Vector6d::Zero(), applied_body_wrenches(kin), false,
                                  forces)[in_v];
    }
    return couple(t, at(slip_, transmission), at(slip_offset_, transmission), q[in_q], v[in_v], q[out_q], v[out_v],
                  drive, config_.friction_slip_threshold);
}

void MultibodyProvider::add_transmission_terms(const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                               DynamicsTerms& terms) const {
    lock_rows_.clear();
    loss_rows_.clear();
    for (Eigen::Index i = 0; i < count(model_.transmissions.size()); ++i) {
        const Transmission& t = at(model_.transmissions, i);
        const Eigen::Index in = at(v_offset_, t.input_body);
        const Eigen::Index out = at(v_offset_, t.output_body);
        const TransmissionCoupling c = coupling(i, q, v);
        bool torque_form = false;
        if (i < count(loss_torque_.size())) {
            torque_form = at(loss_torque_, i).active;
        }
        if (torque_form) {
            const LossTorque& loss = at(loss_torque_, i);
            terms.force[in] += at(shaft_torque_, i) - c.stiffness_gain * c.output.force - loss.sign * loss.loss;
            loss_rows_.push_back(LossRow{i, in, loss.sign, loss.loss});
        } else {
            terms.force[in] += at(shaft_torque_, i) + c.shaft_torque;
        }
        terms.force[out] += c.output.force;
        if (c.lock) {
            lock_rows_.push_back(LockRow{i, in, c.lock_sign, c.lock_bilateral});
        }
        if (!c.output.in_contact) {
            continue;
        }
        if (!torque_form) {
            terms.damping(in, in) += c.shaft_damping;
        }
        const Eigen::Vector2d a(c.stiffness_gain, -1.0);
        const Eigen::Vector2d b(c.n_eff, -1.0);
        const Eigen::Matrix2d ab = a * b.transpose();
        const std::array<Eigen::Index, 2> dof = {in, out};
        for (std::size_t r = 0; r < 2; ++r) {
            for (std::size_t col = 0; col < 2; ++col) {
                const double entry = ab(static_cast<Eigen::Index>(r), static_cast<Eigen::Index>(col));
                terms.stiffness(dof.at(r), dof.at(col)) += t.stiffness * entry;
                terms.damping(dof.at(r), dof.at(col)) += t.damping * entry;
            }
        }
    }
}

// Joint springs and dampers (ENG-051): -K (q - rest) - D v; stiffness is zero wherever q and v are not aligned.
Eigen::VectorXd MultibodyProvider::joint_spring_forces(const Eigen::VectorXd& q, const Eigen::VectorXd& v) const {
    Eigen::VectorXd out = -damping_.cwiseProduct(v);
    for (Eigen::Index i = 0; i < count(model_.bodies.size()); ++i) {
        if (at(sprung_, i) == 0) {
            continue;
        }
        const Eigen::Index dofs = joint_velocities(at(model_.bodies, i).joint.type);
        const Eigen::Index oq = at(q_offset_, i);
        const Eigen::Index ov = at(v_offset_, i);
        out.segment(ov, dofs) -=
            stiffness_.segment(ov, dofs).cwiseProduct(q.segment(oq, dofs) - rest_.segment(ov, dofs));
    }
    return out;
}

// Joint drives (ENG-051, ruling 42), added to the DOF's model spring: f += -K_d (q - rest_d) - D_d v, K += K_d,
// D += D_d. K acts at the step's end state, so rest_d is the end-of-step rest. A DOF with a backlash takes the drive
// through its dead band (ENG-015, joint_backlash.hpp); on the second-order tier its flanks are unilateral rows
// (push_drive_rows) and stay out of the smooth forces.
void MultibodyProvider::add_joint_drives(const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                         DynamicsTerms& terms) const {
    for (Eigen::Index i = 0; i < count(model_.bodies.size()); ++i) {
        const Eigen::Index ov = at(v_offset_, i);
        const Eigen::Index oq = at(q_offset_, i);
        const JointType type = at(model_.bodies, i).joint.type;
        if (type != JointType::Revolute && type != JointType::Prismatic && type != JointType::Planar) {
            continue;
        }
        for (Eigen::Index k = 0; k < joint_velocities(type); ++k) {
            const Eigen::Index d = ov + k;
            if (at(driven_, d) == 0) {
                continue;
            }
            if (backlash_[d] > 0.0) {
                if (!tier_smooth_) {
                    const DriveFlank flank = drive_flank(drive_rest_[d] - q[oq + k], backlash_[d]);
                    const double force = flank_force(flank, v[d], drive_stiffness_[d], drive_damping_[d]);
                    bool open = flank.side == 0.0 || flank.side * force < 0.0;
                    if (drive_cut_active_) {
                        open = flank.side == 0.0 || at(drive_cut_, d) != 0;
                    }
                    if (!open) {
                        terms.force[d] += force;
                        terms.stiffness(d, d) += drive_stiffness_[d];
                        terms.damping(d, d) += drive_damping_[d];
                    }
                }
                continue;
            }
            terms.force[d] += -drive_stiffness_[d] * (q[oq + k] - drive_rest_[d]) - drive_damping_[d] * v[d];
            terms.stiffness(d, d) += drive_stiffness_[d];
            terms.damping(d, d) += drive_damping_[d];
        }
    }
}

// Joint friction (ENG-014, ruling 38), the rope attachment's law: c = F / max(|v|, v_s) frozen at the step's start
// rate, f -= c v and D += c, so the full Coulomb force acts at and above v_s and a load L < F creeps at v_s L / F.
void MultibodyProvider::add_joint_friction(const Eigen::VectorXd& v, DynamicsTerms& terms) const {
    for (Eigen::Index k = 0; k < nv_; ++k) {
        const double magnitude = friction_[k];
        if (magnitude <= 0.0) {
            continue;
        }
        const double c = magnitude / std::max(std::abs(v[k]), config_.friction_slip_threshold);
        terms.force[k] -= c * v[k];
        terms.damping(k, k) += c;
    }
}

Eigen::VectorXd MultibodyProvider::integrate_positions(const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                                       double h) const {
    Eigen::VectorXd out = q;
    for (Eigen::Index i = 0; i < count(model_.bodies.size()); ++i) {
        const Eigen::Index oq = at(q_offset_, i);
        const Eigen::Index ov = at(v_offset_, i);
        switch (at(model_.bodies, i).joint.type) {
            case JointType::Revolute:
            case JointType::Prismatic: {
                out[oq] += h * v[ov];
                break;
            }
            case JointType::Fixed: {
                break;
            }
            case JointType::Planar:
            case JointType::Translation: {
                out.segment<3>(oq) += h * v.segment<3>(ov);
                break;
            }
            case JointType::Spherical: {
                store_quaternion(out, oq, rotate(quaternion_at(q, oq), h * v.segment<3>(ov)));
                break;
            }
            case JointType::Free: {
                // ENG-011: the com moves by h R_{n+1} v_c (derivation above record_free_transport); for a zero
                // rotation that is h R_n v_o, the same arithmetic as before.
                const Eigen::Quaterniond r = quaternion_at(q, oq + 3);
                const Eigen::Vector3d turn = h * v.segment<3>(ov);
                const Eigen::Quaterniond end = rotate(r, turn);
                if ((turn.array() == 0.0).all()) {
                    out.segment<3>(oq) += h * (r.toRotationMatrix() * v.segment<3>(ov + 3));
                } else {
                    const Eigen::Vector3d& c = at(model_.bodies, i).com;
                    const Eigen::Matrix3d start_rotation = r.toRotationMatrix();
                    const Eigen::Matrix3d end_rotation = end.toRotationMatrix();
                    const Eigen::Vector3d com_velocity = v.segment<3>(ov + 3) + v.segment<3>(ov).cross(c);
                    out.segment<3>(oq) +=
                        (start_rotation * c) - (end_rotation * c) + (h * (end_rotation * com_velocity));
                }
                store_quaternion(out, oq + 3, end);
                break;
            }
        }
    }
    return out;
}

// ===== Constraints =======================================================

Matrix6Xd MultibodyProvider::world_jacobian(const Kinematics& kin, Eigen::Index body) const {
    Matrix6Xd jacobian = Matrix6Xd::Zero(6, nv_);
    Eigen::Index j = body;
    while (j >= 0) {
        const Matrix6Xd& s = at(kin.subspace, j);
        for (Eigen::Index k = 0; k < s.cols(); ++k) {
            jacobian.col(at(v_offset_, j) + k) = at(kin.world, j).inverse_motion(s.col(k));
        }
        j = at(model_.bodies, j).parent;
    }
    return jacobian;
}

MultibodyProvider::ConstraintRows MultibodyProvider::constraint_rows(const Kinematics& kin,
                                                                     Eigen::Index constraint) const {
    const LoopConstraint& c = at(model_.constraints, constraint);
    const Transform& xa = at(kin.world, c.body_a);
    const Transform& xb = at(kin.world, c.body_b);
    ConstraintRows rows;
    rows.point_a = world_point(xa, c.point_a);
    rows.point_b = world_point(xb, c.point_b);
    const Matrix6Xd ja = world_jacobian(kin, c.body_a);
    const Matrix6Xd jb = world_jacobian(kin, c.body_b);
    const Eigen::MatrixXd point_rate = (ja.bottomRows<3>() - spatial::skew(rows.point_a) * ja.topRows<3>()) -
                                       (jb.bottomRows<3>() - spatial::skew(rows.point_b) * jb.topRows<3>());
    const Eigen::Vector3d gap = rows.point_a - rows.point_b;
    rows.error.translational = gap.norm();
    if (c.type == ConstraintType::Point) {
        rows.jacobian = point_rate;
        rows.error.residual = gap;
        return rows;
    }
    const Eigen::Vector3d axis_a = xa.rotation.transpose() * c.axis_a;
    const Eigen::Vector3d axis_b = xb.rotation.transpose() * c.axis_b;
    const PlaneBasis basis = plane_basis(c.axis_a);
    const Eigen::Vector3d u1 = xa.rotation.transpose() * basis.u;
    const Eigen::Vector3d u2 = xa.rotation.transpose() * basis.w;
    rows.torque_axes = {u1.cross(axis_b), u2.cross(axis_b)};
    const Eigen::MatrixXd relative_rate = ja.topRows<3>() - jb.topRows<3>();
    rows.jacobian.resize(5, nv_);
    rows.jacobian.topRows<3>() = point_rate;
    rows.jacobian.row(3) = rows.torque_axes[0].transpose() * relative_rate;
    rows.jacobian.row(4) = rows.torque_axes[1].transpose() * relative_rate;
    rows.error.residual.resize(5);
    rows.error.residual << gap, u1.dot(axis_b), u2.dot(axis_b);
    rows.error.rotational = std::atan2(axis_a.cross(axis_b).norm(), axis_a.dot(axis_b));
    return rows;
}

std::vector<MultibodyProvider::ConstraintRows> MultibodyProvider::all_rows(const Kinematics& kin) const {
    std::vector<ConstraintRows> rows;
    for (Eigen::Index c = 0; c < count(model_.constraints.size()); ++c) {
        ConstraintRows r = constraint_rows(kin, c);
        if (at(constraint_enabled_, c) == 0) {
            r.jacobian.setZero();
            r.error.residual.setZero();
            r.error.translational = 0.0;
            r.error.rotational = 0.0;
        }
        rows.push_back(r);
    }
    return rows;
}

std::vector<ConstraintError> MultibodyProvider::constraint_errors(const Eigen::VectorXd& q) const {
    const std::shared_ptr<KinematicsEntry> entry = kinematics_entry(q, Eigen::VectorXd::Zero(nv_), true);
    std::vector<ConstraintError> errors;
    for (const ConstraintRows& rows : entry_rows(*entry)) {
        errors.push_back(rows.error);
    }
    return errors;
}

// Block Gauss-Seidel over constraint impulses: each sweep solves every constraint's block of
// J A^-1 J^T lambda = -J v exactly (pseudo-inverse, so rows with no reachable motion stay at zero), then every
// travel-limit row (ENG-013, ruling 43) as an anticipatory projected scalar row: J = s e_k, lambda >= 0,
// s v >= -max(gap, 0) / h with gap = s (q - bound) at the step start, so a step that would pass the bound lands on
// it and a coordinate on or (within the drift threshold) past the bound gets s v >= 0 (push only, zero
// restitution), then every self-locking screw row (ruling 48) in transmission order: J = s e_shaft, lambda >= 0,
// s omega >= 0, then, in step()'s efficiency re-solve, every stop row (ENG-056) in transmission order: J = s e_shaft,
// s omega >= 0, 0 <= lambda <= L h. A binding scalar row below its cap sets its velocity to its target exactly.
// A start coordinate past its bound by more than the drift threshold is an invalid state, never moved silently.
int MultibodyProvider::solve_constraints(double t, double h, const Eigen::VectorXd& q,
                                         const Eigen::MatrixXd& system, Eigen::VectorXd& v) const {
    const int iterations = solve_constraint_rows(t, h, q, system, nullptr, v);
    transport_free_velocities(h, v);
    return iterations;
}

int MultibodyProvider::solve_constraints_factored(double t, double h, const Eigen::VectorXd& q,
                                                  const Eigen::MatrixXd& system,
                                                  const Eigen::PartialPivLU<Eigen::MatrixXd>& factor,
                                                  Eigen::VectorXd& v) const {
    const int iterations = solve_constraint_rows(t, h, q, system, &factor, v);
    transport_free_velocities(h, v);
    return iterations;
}

// factor: the integrator's LU of system when it hands one over (not owned); else the solve factors system itself.
int MultibodyProvider::solve_constraint_rows(double t, double h, const Eigen::VectorXd& q,
                                             const Eigen::MatrixXd& system,
                                             const Eigen::PartialPivLU<Eigen::MatrixXd>* factor,
                                             Eigen::VectorXd& v) const {
    const Eigen::Index constraints = count(model_.constraints.size());
    impulse_.clear();
    limit_impulse_.assign(limits_.size(), 0.0);
    lock_impulse_.assign(lock_rows_.size(), 0.0);
    loss_impulse_.assign(loss_rows_.size(), 0.0);
    struct ScalarRow {
        Eigen::Index dof = 0;
        double sign = 1.0;
        double target = 0.0;
        bool bilateral = false;
        double cap = std::numeric_limits<double>::infinity();
    };
    std::vector<ScalarRow> scalar;
    for (const LimitRow& row : limits_) {
        const double gap = row.sign * (q[row.position] - row.bound);
        double threshold = config_.drift_threshold_rad;
        if (at(model_.bodies, row.body).joint.type == JointType::Prismatic) {
            threshold = config_.drift_threshold_m;
        }
        if (gap < -threshold) {
            throw InvalidModelError(t, body_label(row.body) + "joint coordinate is outside its travel limits");
        }
        scalar.push_back(ScalarRow{row.dof, row.sign, -std::max(gap, 0.0) / h, false});
    }
    for (const LockRow& row : lock_rows_) {
        scalar.push_back(ScalarRow{row.dof, row.sign, 0.0, row.bilateral});
    }
    for (const LossRow& row : loss_rows_) {
        scalar.push_back(ScalarRow{row.dof, row.sign, 0.0, false, row.loss * h});
    }
    if (constraints == 0 && scalar.empty()) {
        return 0;
    }
    std::optional<Eigen::PartialPivLU<Eigen::MatrixXd>> own;
    if (factor == nullptr) {
        own.emplace(system);
        factor = &*own;
    }
    const Eigen::PartialPivLU<Eigen::MatrixXd>& lu = *factor;
    std::shared_ptr<const std::vector<ConstraintRows>> held = std::make_shared<const std::vector<ConstraintRows>>();
    if (constraints > 0) {
        const std::shared_ptr<KinematicsEntry> entry = kinematics_entry(q, v, true);
        static_cast<void>(entry_rows(*entry));
        held = entry->rows;
    }
    const std::vector<ConstraintRows>& rows = *held;
    std::vector<Eigen::MatrixXd> response;
    std::vector<Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd>> block;
    for (const ConstraintRows& r : rows) {
        const Eigen::MatrixXd m = lu.solve(r.jacobian.transpose());
        response.push_back(m);
        block.emplace_back(r.jacobian * m);
        impulse_.emplace_back(Eigen::VectorXd::Zero(r.jacobian.rows()));
    }
    std::vector<Eigen::VectorXd> scalar_response;
    std::vector<double> scalar_compliance;
    for (const ScalarRow& row : scalar) {
        const Eigen::VectorXd m = row.sign * lu.solve(Eigen::VectorXd::Unit(nv_, row.dof));
        scalar_compliance.push_back(row.sign * m[row.dof]);
        scalar_response.push_back(m);
    }
    const Eigen::Index limit_rows = count(limits_.size());
    const Eigen::Index lock_end = limit_rows + count(lock_rows_.size());
    const Eigen::Index scalar_rows = count(scalar.size());
    std::vector<double> lambda_of(scalar.size(), 0.0);
    for (int iteration = 1; iteration <= config_.iteration_cap; ++iteration) {
        for (Eigen::Index c = 0; c < constraints; ++c) {
            const Eigen::VectorXd delta = -at(block, c).solve(at(rows, c).jacobian * v);
            at(impulse_, c) += delta;
            v += at(response, c) * delta;
        }
        for (Eigen::Index r = 0; r < scalar_rows; ++r) {
            const ScalarRow& row = at(scalar, r);
            double& lambda = at(lambda_of, r);
            const double rate = row.sign * v[row.dof] - row.target;
            double updated = lambda - rate / at(scalar_compliance, r);
            if (!row.bilateral) {
                updated = std::clamp(updated, 0.0, row.cap);
            }
            if (updated != lambda) {
                v += at(scalar_response, r) * (updated - lambda);
                lambda = updated;
            }
            if ((lambda > 0.0 && lambda < row.cap) || row.bilateral) {
                v[row.dof] = row.sign * row.target;
            }
        }
        double residual = 0.0;
        for (const ConstraintRows& r : rows) {
            residual = std::max(residual, (r.jacobian * v).cwiseAbs().maxCoeff());
        }
        for (Eigen::Index r = 0; r < scalar_rows; ++r) {
            const ScalarRow& row = at(scalar, r);
            const double rate = row.sign * v[row.dof] - row.target;
            if (at(lambda_of, r) >= row.cap) {
                residual = std::max(residual, rate);
            } else if (at(lambda_of, r) > 0.0 || row.bilateral) {
                residual = std::max(residual, std::abs(rate));
            } else {
                residual = std::max(residual, -rate);
            }
        }
        if (residual <= config_.velocity_tolerance) {
            for (Eigen::Index r = 0; r < scalar_rows; ++r) {
                const bool capped = at(lambda_of, r) >= at(scalar, r).cap;
                if ((at(lambda_of, r) > 0.0 && !capped) || at(scalar, r).bilateral) {
                    v[at(scalar, r).dof] = at(scalar, r).sign * at(scalar, r).target;
                }
                if (r < limit_rows) {
                    at(limit_impulse_, r) = at(lambda_of, r);
                } else if (r < lock_end) {
                    at(lock_impulse_, r - limit_rows) = at(lambda_of, r);
                } else {
                    at(loss_impulse_, r - lock_end) = at(lambda_of, r);
                }
            }
            return iteration;
        }
    }
    throw SolverNonConvergenceError(
        t, "constraint solver did not converge within " + std::to_string(config_.iteration_cap) + " iterations");
}

// Gauss-Newton on the stacked position residual (minimum-norm step), then the ENG-024 drift check.
// Travel limits are not projected (ENG-013, ruling 43): the anticipatory row lands the coordinate on its bound, and
// limit_overshoot_ records any round-off pass.
double MultibodyProvider::project_positions(double t, Eigen::VectorXd& q, Eigen::VectorXd& /*v*/) const {
    const Eigen::Index constraints = count(model_.constraints.size());
    error_.clear();
    limit_overshoot_.setZero();
    for (const LimitRow& row : limits_) {
        const double pass = row.sign * (row.bound - q[row.position]);
        if (pass > 0.0) {
            limit_overshoot_[row.dof] = std::max(limit_overshoot_[row.dof], pass);
        }
    }
    if (constraints == 0) {
        return 0.0;
    }
    const Eigen::VectorXd zero = Eigen::VectorXd::Zero(nv_);
    for (int iteration = 0; iteration < config_.projection_iterations; ++iteration) {
        const std::shared_ptr<KinematicsEntry> entry = kinematics_entry(q, zero, true);
        const std::vector<ConstraintRows>& rows = entry_rows(*entry);
        Eigen::Index total = 0;
        for (const ConstraintRows& r : rows) {
            total += r.jacobian.rows();
        }
        Eigen::MatrixXd jacobian(total, nv_);
        Eigen::VectorXd residual(total);
        Eigen::Index row = 0;
        for (const ConstraintRows& r : rows) {
            jacobian.middleRows(row, r.jacobian.rows()) = r.jacobian;
            residual.segment(row, r.jacobian.rows()) = r.error.residual;
            row += r.jacobian.rows();
        }
        const Eigen::VectorXd correction = -Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd>(jacobian).solve(
            residual);
        q = integrate_positions(q, correction, 1.0);
    }
    error_ = constraint_errors(q);
    double drift = 0.0;
    for (Eigen::Index c = 0; c < constraints; ++c) {
        const ConstraintError& e = at(error_, c);
        drift = std::max({drift, e.translational, e.rotational});
        if (e.translational > config_.drift_threshold_m || e.rotational > config_.drift_threshold_rad) {
            throw DriftError(t, "constraint " + std::to_string(c) + " drift exceeds the threshold", c);
        }
    }
    return drift;
}

// ===== Members, ropes and model changes ==================================

// A rope attach point or node: world position and velocity, the holding body's angular velocity (world), and on
// request the 3 x nv point and angular Jacobians (world_jacobian rows, as constraint_rows uses them).
struct MultibodyProvider::RopePoint {
    Eigen::Index body = -1;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();
    Eigen::MatrixXd jacobian;
    Eigen::MatrixXd angular_jacobian;
};

namespace {

// Ruling 14: the top attachment's spherical-joint torque coefficient and the relative swing rate omega_rel.
struct RopeAttachment {
    Eigen::Vector3d rate = Eigen::Vector3d::Zero();  // omega_rel, world, rad/s
    double coefficient = 0.0;                        // N m s/rad
    bool active = false;
};

// The relative swing rate of a segment of direction n and length d > 0,
//   omega_rel = P (n x (v_b - v_a) / d - omega_from), P = I - n n^T,
// from its ends' relative velocity and the holding body's angular velocity, and its Jacobian A from theirs. A leaves P
// out before n x, which P does not change.
struct SwingMap {
    Eigen::Vector3d n;
    double d;
    Eigen::Matrix3d across;

    SwingMap(const Eigen::Vector3d& direction, double length)
        : n(direction), d(length), across(Eigen::Matrix3d::Identity() - direction * direction.transpose()) {}

    [[nodiscard]] Eigen::Vector3d rate(const Eigen::Vector3d& relative_velocity,
                                       const Eigen::Vector3d& from_angular_velocity) const {
        return across * (n.cross(relative_velocity) / d - from_angular_velocity);
    }
    [[nodiscard]] Eigen::MatrixXd jacobian(const Eigen::MatrixXd& relative, const Eigen::MatrixXd& from_angular) const {
        return spatial::skew(n) * relative / d - across * from_angular;
    }
};

RopeAttachment attachment(const Rope& rope, const Eigen::Vector3d& n, double d,
                          const Eigen::Vector3d& relative_velocity, const Eigen::Vector3d& from_angular_velocity,
                          double slip_threshold) {
    RopeAttachment out;
    if (d <= 0.0 || (rope.attachment_damping == 0.0 && rope.attachment_friction == 0.0)) {
        return out;
    }
    out.rate = SwingMap(n, d).rate(relative_velocity, from_angular_velocity);
    out.coefficient = rope.attachment_damping;
    out.coefficient += rope.attachment_friction / std::max(out.rate.norm(), slip_threshold);
    out.active = out.coefficient > 0.0;
    return out;
}

ModelChangeEvent change_event(ModelChange kind, Eigen::Index target, Eigen::Index index, double value, double time) {
    ModelChangeEvent event;
    event.kind = kind;
    event.target = target;
    event.index = index;
    event.value = value;
    event.time = time;
    return event;
}

}  // namespace

MultibodyProvider::RopePoint MultibodyProvider::rope_point(const Kinematics& kin, Eigen::Index body,
                                                           const Eigen::Vector3d& local, bool jacobian) const {
    RopePoint point;
    point.body = body;
    point.position = local;
    if (jacobian) {
        point.jacobian = Eigen::MatrixXd::Zero(3, nv_);
        point.angular_jacobian = Eigen::MatrixXd::Zero(3, nv_);
    }
    if (body < 0) {
        return point;
    }
    const Transform& x = at(kin.world, body);
    const Vector6d& velocity = at(kin.velocity, body);
    const Eigen::Matrix3d to_world = x.rotation.transpose();
    point.position = world_point(x, local);
    point.angular_velocity = to_world * velocity.head<3>();
    point.velocity = to_world * (velocity.tail<3>() + velocity.head<3>().cross(local));
    if (jacobian) {
        const Matrix6Xd j = world_jacobian(kin, body);
        point.jacobian = j.bottomRows<3>() - spatial::skew(point.position) * j.topRows<3>();
        point.angular_jacobian = j.topRows<3>();
    }
    return point;
}

std::vector<MultibodyProvider::RopePoint> MultibodyProvider::rope_points(const Kinematics& kin, Eigen::Index rope,
                                                                         bool jacobian) const {
    const Rope& r = at(model_.ropes, rope);
    std::vector<RopePoint> points;
    points.push_back(rope_point(kin, r.from_body, r.from_point, jacobian));
    for (const Eigen::Index node : r.nodes) {
        points.push_back(rope_point(kin, node, Eigen::Vector3d::Zero(), jacobian));
    }
    points.push_back(rope_point(kin, r.to_body, r.to_point, jacobian));
    return points;
}

std::vector<RopeSegment> MultibodyProvider::rope_segments(const std::vector<RopePoint>& points,
                                                          Eigen::Index rope) const {
    const Rope& r = at(model_.ropes, rope);
    const double l = at(rope_rest_, rope) / r.segments;
    std::vector<RopeSegment> segments;
    for (int s = 0; s < r.segments; ++s) {
        const RopePoint& a = at(points, s);
        const RopePoint& b = at(points, s + 1);
        if (s == r.segments - 1 && at(rope_attached_, rope) == 0) {
            segments.emplace_back();
            continue;
        }
        segments.push_back(rope_segment(a.position, a.velocity, b.position, b.velocity, l, r.axial_rigidity / l,
                                        r.damping / l));
    }
    return segments;
}

std::vector<Eigen::Vector3d> MultibodyProvider::rope_forces(Eigen::Index rope, const std::vector<RopePoint>& points,
                                                            const std::vector<RopeSegment>& segments,
                                                            const std::vector<RopePoint>& ends, double h) const {
    std::vector<Eigen::Vector3d> forces(segments.size(), Eigen::Vector3d::Zero());
    for (Eigen::Index s = 0; s < count(segments.size()); ++s) {
        const RopeSegment& seg = at(segments, s);
        if (!rope_segment_in_set(rope, s, seg)) {
            continue;
        }
        const RopeStepForce pull = rope_segment_pull(rope, s, seg);
        at(forces, s) = pull.start;
        if (!ends.empty()) {
            at(forces, s) = pull.applied(at(points, s + 1).velocity - at(points, s).velocity,
                                         at(ends, s + 1).velocity - at(ends, s).velocity, h);
        }
    }
    return forces;
}

std::vector<std::vector<double>> MultibodyProvider::rope_pulls(const Kinematics& kin, const SolvedStep* solved) const {
    std::vector<std::vector<double>> out(model_.ropes.size());
    std::shared_ptr<KinematicsEntry> solved_entry;
    for (Eigen::Index r = 0; r < count(model_.ropes.size()); ++r) {
        if (std::isinf(at(model_.ropes, r).breaking_tension)) {
            continue;
        }
        const std::vector<RopePoint> points = rope_points(kin, r, false);
        std::vector<RopePoint> ends;
        double h = 0.0;
        if (solved != nullptr) {
            if (solved_entry == nullptr) {
                solved_entry = kinematics_entry(solved->q, solved->v, false);
            }
            ends = rope_points(*solved_entry->kin, r, false);
            h = solved->h;
        }
        const std::vector<RopeSegment> segments = rope_segments(points, r);
        const std::vector<Eigen::Vector3d> forces = rope_forces(r, points, segments, ends, h);
        for (Eigen::Index s = 0; s < count(segments.size()); ++s) {
            at(out, r).push_back(at(forces, s).dot(at(segments, s).direction));
        }
    }
    return out;
}

void MultibodyProvider::add_rope_wrenches(const Kinematics& kin, const SolvedStep* solved,
                                          std::vector<Vector6d>& wrenches) const {
    const auto apply = [&](const RopePoint& p, const Eigen::Vector3d& torque, const Eigen::Vector3d& force) {
        if (p.body >= 0) {
            at(wrenches, p.body) += to_body(at(kin.world, p.body), p.position, torque, force);
        }
    };
    std::shared_ptr<KinematicsEntry> solved_entry;
    double h = 0.0;
    if (solved != nullptr && !model_.ropes.empty()) {
        solved_entry = kinematics_entry(solved->q, solved->v, false);
        h = solved->h;
    }
    for (Eigen::Index r = 0; r < count(model_.ropes.size()); ++r) {
        const Rope& rope = at(model_.ropes, r);
        const std::vector<RopePoint> points = rope_points(kin, r, false);
        std::vector<RopePoint> ends;
        if (solved_entry != nullptr) {
            ends = rope_points(*solved_entry->kin, r, false);
        }
        const std::vector<RopeSegment> segments = rope_segments(points, r);
        const std::vector<Eigen::Vector3d> forces = rope_forces(r, points, segments, ends, h);
        for (Eigen::Index s = 0; s < count(segments.size()); ++s) {
            if (!rope_segment_in_set(r, s, at(segments, s))) {
                continue;
            }
            apply(at(points, s), Eigen::Vector3d::Zero(), at(forces, s));
            apply(at(points, s + 1), Eigen::Vector3d::Zero(), -at(forces, s));
        }
        if (rope.segments == 1 && at(rope_attached_, r) == 0) {
            continue;
        }
        const RopePoint& a = at(points, 0);
        const RopePoint& b = at(points, 1);
        const RopeSegment& top = at(segments, 0);
        const RopeAttachment joint = attachment(rope, top.direction, top.length, b.velocity - a.velocity,
                                                a.angular_velocity, config_.friction_slip_threshold);
        if (!joint.active) {
            continue;
        }
        Eigen::Vector3d rate = joint.rate;
        if (solved != nullptr) {
            rate = SwingMap(top.direction, top.length)
                       .rate(at(ends, 1).velocity - at(ends, 0).velocity, at(ends, 0).angular_velocity);
        }
        const Eigen::Vector3d torque = -joint.coefficient * rate;
        const Eigen::Vector3d end_force = torque.cross(top.direction) / top.length;
        apply(b, Eigen::Vector3d::Zero(), end_force);
        apply(a, -torque, -end_force);
    }
}

void MultibodyProvider::add_rope_terms(const Kinematics& kin, DynamicsTerms& terms) const {
    for (Eigen::Index r = 0; r < count(model_.ropes.size()); ++r) {
        const Rope& rope = at(model_.ropes, r);
        const std::vector<RopePoint> points = rope_points(kin, r, true);
        const std::vector<RopeSegment> segments = rope_segments(points, r);
        for (Eigen::Index s = 0; s < count(segments.size()); ++s) {
            const RopeSegment& seg = at(segments, s);
            if (!rope_segment_in_set(r, s, seg)) {
                continue;
            }
            const RopeStepForce pull = rope_segment_pull(r, s, seg);
            const Eigen::MatrixXd relative = at(points, s + 1).jacobian - at(points, s).jacobian;
            terms.stiffness += relative.transpose() * pull.stiffness * relative;
            if (pull.damping > 0.0) {
                terms.damping += pull.damping * relative.transpose() * pull.axial * relative;
            }
        }
        if (rope.segments == 1 && at(rope_attached_, r) == 0) {
            continue;
        }
        const RopePoint& a = at(points, 0);
        const RopePoint& b = at(points, 1);
        const RopeSegment& top = at(segments, 0);
        const RopeAttachment joint = attachment(rope, top.direction, top.length, b.velocity - a.velocity,
                                                a.angular_velocity, config_.friction_slip_threshold);
        if (!joint.active) {
            continue;
        }
        const Eigen::MatrixXd rate =
            SwingMap(top.direction, top.length).jacobian(b.jacobian - a.jacobian, a.angular_jacobian);
        terms.damping += joint.coefficient * rate.transpose() * rate;
    }
}

RopeStepForce MultibodyProvider::rope_segment_pull(Eigen::Index rope, Eigen::Index segment,
                                                   const RopeSegment& seg) const {
    const Rope& r = at(model_.ropes, rope);
    const double l = at(rope_rest_, rope) / r.segments;
    bool transverse = true;
    if (rope_set_active_ && rope_returns_ > 1) {
        transverse = at(at(rope_judged_, rope), segment) == 0;
    }
    return rope_step_force(seg, l, r.axial_rigidity / l, r.damping / l, transverse);
}

MultibodyProvider::RopeFlags MultibodyProvider::rope_length_set(const Eigen::VectorXd& q,
                                                                const Eigen::VectorXd& v) const {
    RopeFlags out;
    if (model_.ropes.empty()) {
        return out;
    }
    const std::shared_ptr<KinematicsEntry> entry = kinematics_entry(q, v, false);
    const Kinematics& kin = *entry->kin;
    for (Eigen::Index r = 0; r < count(model_.ropes.size()); ++r) {
        const double l = at(rope_rest_, r) / at(model_.ropes, r).segments;
        std::vector<std::uint8_t> taut;
        for (const RopeSegment& seg : rope_segments(rope_points(kin, r, false), r)) {
            std::uint8_t flag = 0;
            if (seg.length >= l) {
                flag = 1;
            }
            taut.push_back(flag);
        }
        out.push_back(taut);
    }
    return out;
}

MultibodyProvider::RopeFlags MultibodyProvider::rope_next_set(const State& before, const State& after,
                                                              double h) const {
    RopeFlags out = rope_length_set(after.q, after.v);
    if (rope_returns_ == 0) {
        return out;
    }
    const std::shared_ptr<KinematicsEntry> start = kinematics_entry(before.q, before.v, false);
    const std::shared_ptr<KinematicsEntry> solved = kinematics_entry(before.q, solved_velocity(after), false);
    std::vector<SegmentVerdict> verdicts;
    for (Eigen::Index r = 0; r < count(model_.ropes.size()); ++r) {
        const std::vector<RopePoint> ends = rope_points(*solved->kin, r, false);
        const std::vector<RopeSegment> segments = rope_segments(rope_points(*start->kin, r, false), r);
        const double l = at(rope_rest_, r) / at(model_.ropes, r).segments;
        for (Eigen::Index s = 0; s < count(segments.size()); ++s) {
            const RopePoint& a = at(ends, s);
            const RopePoint& b = at(ends, s + 1);
            const RopeSegment& seg = at(segments, s);
            SegmentVerdict verdict;
            verdict.in_set = at(at(rope_set_, r), s);
            verdict.by_length = at(at(out, r), s);
            verdict.judged = at(at(rope_judged_, r), s) != 0;
            verdict.stretch = (seg.length - l) + h * seg.direction.dot(b.velocity - a.velocity);
            verdict.band = stretch_band(a, b, h);
            verdicts.push_back(verdict);
        }
    }
    const std::vector<std::uint8_t> next = next_taut_set(verdicts, rope_returns_ > 2);
    std::size_t k = 0;
    for (std::vector<std::uint8_t>& rope : out) {
        for (std::uint8_t& flag : rope) {
            flag = next[k];
            ++k;
        }
    }
    return out;
}

// The round-off of a stretch read between two points at the start configuration with the rates the step solved.
double MultibodyProvider::stretch_band(const RopePoint& a, const RopePoint& b, double h) {
    const double read_from = a.position.norm() + b.position.norm() + h * (a.velocity.norm() + b.velocity.norm());
    return Rope::stretch_round_off * std::numeric_limits<double>::epsilon() * read_from;
}

// rope.hpp, Energy from nothing. Fills rope_work_ for the step just solved, before anything is recorded; throws when a
// run whose taut set has come back, in this step or before, has a step over the limit, in this step or before.
void MultibodyProvider::weigh_ropes(const State& before, const State& after, double h) {
    rope_work_.assign(model_.ropes.size(), RopeWork{});
    if (model_.ropes.empty()) {
        return;
    }
    const std::shared_ptr<KinematicsEntry> start = kinematics_entry(before.q, before.v, false);
    const std::shared_ptr<KinematicsEntry> solved = kinematics_entry(before.q, solved_velocity(after), false);
    const std::shared_ptr<KinematicsEntry> end = kinematics_entry(after.q, after.v, false);
    std::vector<double> made(model_.ropes.size(), 0.0);
    std::vector<RopeEnd> held_by;
    for (Eigen::Index r = 0; r < count(model_.ropes.size()); ++r) {
        const Rope& rope = at(model_.ropes, r);
        const std::vector<RopePoint> points = rope_points(*start->kin, r, false);
        const std::vector<RopePoint> rates = rope_points(*solved->kin, r, false);
        const std::vector<RopeSegment> segments = rope_segments(points, r);
        const std::vector<RopePoint> places = rope_points(*end->kin, r, false);
        const std::vector<RopeSegment> ends = rope_segments(places, r);
        const std::vector<Eigen::Vector3d> forces = rope_forces(r, points, segments, rates, h);
        const double l = at(rope_rest_, r) / rope.segments;
        const double k = rope.axial_rigidity / l;
        const bool attached = at(rope_attached_, r) != 0;
        RopeWork& work = at(rope_work_, r);
        work.time = before.t;
        for (Eigen::Index s = 0; s < count(segments.size()); ++s) {
            if (s == rope.segments - 1 && !attached) {
                continue;
            }
            const RopeSegment& seg = at(segments, s);
            const double e0 = std::max(seg.length - l, 0.0);
            const double e1 = std::max(at(ends, s).length - l, 0.0);
            const Eigen::Vector3d move = h * (at(rates, s + 1).velocity - at(rates, s).velocity);
            const double band = stretch_band(at(rates, s), at(rates, s + 1), h);
            const double store = 0.5 * k * e1 * e1;
            const double pull = at(forces, s).norm();
            at(made, r) += store - 0.5 * k * e0 * e0 - at(forces, s).dot(move) - band * (k * (e0 + e1 + band) + pull);
            work.energy += store;
            if (pull > 0.0) {
                const double along = seg.length + seg.direction.dot(move);
                const double across = (move - seg.direction * seg.direction.dot(move)).norm();
                work.turn = std::max(work.turn, std::atan2(across, along));
            }
        }
        std::vector<RopeMotionPoint> motion;
        for (std::size_t i = 0; i < rope.nodes.size(); ++i) {
            const Eigen::Index node = rope.nodes[i];
            at(made, r) -= solve_loss(*start->kin, *solved->kin, node);
            motion.push_back({places[i + 1].velocity, at(model_.bodies, node).mass * Eigen::Matrix3d::Identity()});
        }
        bool held = false;
        const auto weigh_end = [&](Eigen::Index body, const Eigen::Vector3d& point, const RopePoint& place,
                                   double pull) {
            if (fixed_to_world(body)) {
                held = true;
                return;
            }
            const Body& b = at(model_.bodies, body);
            const Eigen::Matrix3d to_world = at(end->kin->world, body).rotation.transpose();
            motion.push_back(
                {place.velocity, to_world * rope_end_mass(b.mass, point - b.com, b.inertia) * to_world.transpose()});
            held_by.push_back({r, body, pull});
        };
        weigh_end(rope.from_body, rope.from_point, places.front(), forces.front().norm());
        if (attached) {
            weigh_end(rope.to_body, rope.to_point, places.back(), forces.back().norm());
        }
        work.energy += rope_motion_energy(motion, held);
    }
    for (const RopeEnd& one : held_by) {
        double pulls = 0.0;
        double ropes = 0.0;
        for (const RopeEnd& other : held_by) {
            if (other.body == one.body) {
                pulls += other.pull;
                ropes += 1.0;
            }
        }
        double part = 1.0 / ropes;
        if (pulls > 0.0) {
            part = one.pull / pulls;
        }
        at(made, one.rope) -= part * solve_loss(*start->kin, *solved->kin, one.body);
    }
    for (Eigen::Index r = 0; r < count(rope_work_.size()); ++r) {
        RopeWork& work = at(rope_work_, r);
        if (at(made, r) > 0.0 && work.energy > 0.0) {
            work.share = at(made, r) / work.energy;
        }
    }
    const bool returned = rope_run_returned_ || rope_returns_ > 0;
    for (Eigen::Index r = 0; r < count(rope_work_.size()); ++r) {
        RopeWork worst = at(rope_worst_, r);
        if (at(rope_work_, r).share > worst.share) {
            worst = at(rope_work_, r);
        }
        if (returned && worst.share > config_.rope_energy_limit) {
            throw UnresolvedStepError(before.t, unresolved_rope(r, worst, h));
        }
    }
    rope_run_returned_ = returned;
    for (Eigen::Index r = 0; r < count(rope_work_.size()); ++r) {
        if (at(rope_work_, r).share > at(rope_worst_, r).share) {
            at(rope_worst_, r) = at(rope_work_, r);
        }
    }
}

// Backward Euler's loss of a body in the solve: that of the change of its velocity at the start configuration, J.
double MultibodyProvider::solve_loss(const Kinematics& start, const Kinematics& solved, Eigen::Index body) const {
    const Vector6d change = at(solved.velocity, body) - at(start.velocity, body);
    return 0.5 * change.dot(at(inertia_, body) * change);
}

std::string MultibodyProvider::unresolved_rope(Eigen::Index rope, const RopeWork& work, double h) const {
    std::string name = "rope " + std::to_string(rope);
    if (!at(model_.ropes, rope).name.empty()) {
        name = "rope '" + at(model_.ropes, rope).name + "'";
    }
    std::ostringstream out;
    out.precision(3);
    out << name << " moves too fast for a step of " << h << " s: the step from " << work.time << " s made "
        << 100.0 * work.share << " % of the energy of the rope's own motion and stretch from nothing (limit "
        << 100.0 * config_.rope_energy_limit << " %, ENG-047), a segment turning by " << work.turn
        << " rad in it; use a smaller physics step (more substeps) or fewer segments";
    return out.str();
}

bool MultibodyProvider::rope_set_returned(std::vector<RopeFlags>::const_iterator first,
                                          std::vector<RopeFlags>::const_iterator last) {
    ++rope_returns_;
    if (rope_judged_.empty()) {
        for (const std::vector<std::uint8_t>& rope : *first) {
            rope_judged_.emplace_back(rope.size(), std::uint8_t{0});
        }
    }
    bool joined = false;
    for (auto set = first; set != last; ++set) {
        for (Eigen::Index r = 0; r < count(set->size()); ++r) {
            for (Eigen::Index s = 0; s < count(at(*set, r).size()); ++s) {
                std::uint8_t& judged = at(at(rope_judged_, r), s);
                if (at(at(*set, r), s) != at(at(*first, r), s) && judged == 0) {
                    judged = 1;
                    joined = true;
                }
            }
        }
    }
    return rope_returns_ == 2 || (rope_returns_ > 2 && joined);
}

std::string MultibodyProvider::judged_segments() const {
    std::string out;
    for (Eigen::Index r = 0; r < count(rope_judged_.size()); ++r) {
        std::string segments;
        for (Eigen::Index s = 0; s < count(at(rope_judged_, r).size()); ++s) {
            if (at(at(rope_judged_, r), s) != 0) {
                segments += " " + std::to_string(s);
            }
        }
        if (!segments.empty()) {
            if (!out.empty()) {
                out += ",";
            }
            out += " rope " + std::to_string(r) + " segments" + segments;
        }
    }
    return out;
}

bool MultibodyProvider::rope_segment_in_set(Eigen::Index rope, Eigen::Index segment, const RopeSegment& seg) const {
    if (rope_set_active_) {
        return at(at(rope_set_, rope), segment) != 0;
    }
    return seg.length >= at(rope_rest_, rope) / at(model_.ropes, rope).segments;
}

void MultibodyProvider::setup_members_and_ropes() {
    const Eigen::Index bodies = count(model_.bodies.size());
    const Eigen::Index constraints = count(model_.constraints.size());
    constraint_enabled_.assign(model_.constraints.size(), 1);
    for (Eigen::Index m = 0; m < count(model_.members.size()); ++m) {
        const LumpedBeam& beam = at(model_.members, m);
        const std::string label = "member " + std::to_string(m) + ": ";
        if (beam.bodies.empty()) {
            throw InvalidModelError(0.0, label + "has no bodies");
        }
        for (const Eigen::Index b : beam.bodies) {
            if (b < 0 || b >= bodies) {
                throw InvalidModelError(0.0, label + "references a missing body");
            }
        }
        if (beam.parent < -1 || beam.parent >= bodies || beam.roller_constraint < -1 ||
            beam.roller_constraint >= constraints) {
            throw InvalidModelError(0.0, label + "references a missing parent or constraint");
        }
    }
    std::vector<std::uint8_t> member_body(static_cast<std::size_t>(bodies), 0);
    for (const LumpedBeam& beam : model_.members) {
        for (const Eigen::Index b : beam.bodies) {
            at(member_body, b) = 1;
        }
        if (beam.roller >= 0 && beam.roller < bodies) {
            at(member_body, beam.roller) = 1;
        }
    }
    std::vector<std::uint8_t> carried_by(static_cast<std::size_t>(bodies), 0);
    for (Eigen::Index m = 0; m < count(model_.members.size()); ++m) {
        const LumpedBeam& beam = at(model_.members, m);
        for (const Eigen::Index c : beam.carried) {
            const std::string label = "member " + std::to_string(m) + ": carried body " + std::to_string(c) + " ";
            if (c < 0 || c >= bodies) {
                throw InvalidModelError(0.0, label + "is missing");
            }
            if (at(member_body, c) != 0) {
                throw InvalidModelError(0.0, label + "is a member's own body");
            }
            if (at(model_.bodies, c).parent != beam.parent) {
                throw InvalidModelError(0.0, label + "is not a child of the member's parent");
            }
            if (at(carried_by, c) != 0) {
                throw InvalidModelError(0.0, label + "is carried by more than one member");
            }
            at(carried_by, c) = 1;
            CarriedJoint joint;
            joint.member = m;
            joint.body = c;
            for (Eigen::Index b = 0; b < bodies; ++b) {
                Eigen::Index up = b;
                while (up >= 0 && up != c) {
                    up = at(model_.bodies, up).parent;
                }
                if (up == c) {
                    joint.subtree.push_back(b);
                }
            }
            carried_.push_back(joint);
            carried_load_.emplace_back(Vector6d::Zero());
        }
    }
    for (Eigen::Index r = 0; r < count(model_.ropes.size()); ++r) {
        const Rope& rope = at(model_.ropes, r);
        validate_rope_parameters(rope, r);
        const std::string label = "rope " + std::to_string(r) + ": ";
        if (rope.from_body < -1 || rope.from_body >= bodies || rope.to_body < -1 || rope.to_body >= bodies) {
            throw InvalidModelError(0.0, label + "references a missing body");
        }
        if (count(rope.nodes.size()) != rope.segments - 1) {
            throw InvalidModelError(0.0, label + "needs segments - 1 nodes (build it with add_rope)");
        }
        for (const Eigen::Index node : rope.nodes) {
            if (node < 0 || node >= bodies || at(model_.bodies, node).joint.type != JointType::Translation) {
                throw InvalidModelError(0.0, label + "node is not a Translation body");
            }
        }
        rope_rest_.push_back(rope.rest_length);
        rope_attached_.push_back(1);
        rope_held_tension_.push_back(0.0);
        rope_worst_.emplace_back();
    }
}

// Load-path coupling (ENG-052); the derivation is in member_loads.hpp.
std::vector<CarriedPair> MultibodyProvider::carried_pairs(const Kinematics& kin,
                                                          const std::vector<Vector6d>& loads) const {
    std::vector<CarriedPair> out;
    if (carried_.empty()) {
        return out;
    }
    std::vector<Eigen::Matrix3d> rotation;
    std::vector<Eigen::Vector3d> origin;
    for (const Transform& x : kin.world) {
        rotation.emplace_back(x.rotation.transpose());
        origin.push_back(x.translation);
    }
    for (Eigen::Index i = 0; i < count(carried_.size()); ++i) {
        const CarriedJoint& c = at(carried_, i);
        CarriedPair pair = carried_pair(at(model_.members, c.member), c.body, rotation, origin, at(loads, i));
        pair.output.member = c.member;
        out.push_back(pair);
    }
    return out;
}

void MultibodyProvider::add_carried_wrenches(const Kinematics& kin, const std::vector<Vector6d>& loads,
                                             std::vector<Vector6d>& wrenches) const {
    const auto apply = [&](Eigen::Index body, const Eigen::Vector3d& point, const Eigen::Vector3d& torque,
                           const Eigen::Vector3d& force) {
        if (body >= 0) {
            at(wrenches, body) += to_body(at(kin.world, body), point, torque, force);
        }
    };
    for (const CarriedPair& pair : carried_pairs(kin, loads)) {
        const Eigen::Index parent = at(model_.members, pair.output.member).parent;
        const double w_lower = pair.output.weight;
        const double w_upper = 1.0 - w_lower;
        const double v_lower = pair.couple_weight;
        const double v_upper = 1.0 - v_lower;
        const Eigen::Vector3d force = pair.output.force * pair.axis_y;
        const Eigen::Vector3d torque = pair.output.moment * pair.axis_z;
        const Eigen::Vector3d none = Eigen::Vector3d::Zero();
        apply(pair.body_lower, pair.point_lower, none, w_lower * force);
        apply(pair.body_upper, pair.point_upper, none, w_upper * force);
        apply(parent, pair.point_lower, none, -w_lower * force);
        apply(parent, pair.point_upper, none, -w_upper * force);
        apply(pair.couple_body_lower, pair.foot, v_lower * torque, none);
        apply(pair.couple_body_upper, pair.foot, v_upper * torque, none);
        apply(parent, pair.foot, -v_lower * torque, none);
        apply(parent, pair.foot, -v_upper * torque, none);
    }
}

// The first step's load: the reaction at the start state with zero accelerations (a body at rest: its static
// weight), from the subtree's Newton-Euler with the applied wrenches (the pairs themselves left out: they act on no
// carried subtree from outside it).
std::vector<Vector6d> MultibodyProvider::static_carried_loads(const Kinematics& kin) const {
    Vector6d base = Vector6d::Zero();
    base.tail<3>() = -model_.gravity;
    std::vector<Vector6d> external;
    for (Eigen::Index i = 0; i < count(model_.bodies.size()); ++i) {
        const Transform& x = at(kin.world, i);
        const Vector6d& w = at(wrench_, i);
        external.push_back(to_body(x, world_point(x, at(model_.bodies, i).com), w.head<3>(), w.tail<3>()));
    }
    add_rope_wrenches(kin, nullptr, external);
    std::vector<Vector6d> forces;
    static_cast<void>(inverse_dynamics(kin, Eigen::VectorXd::Zero(nv_), base, external, true, forces));
    std::vector<Vector6d> loads;
    for (const CarriedJoint& c : carried_) {
        const Eigen::Matrix3d r = at(kin.world, c.body).rotation.transpose();
        Vector6d load;
        load.head<3>() = -(r * at(forces, c.body).head<3>());
        load.tail<3>() = -(r * at(forces, c.body).tail<3>());
        loads.push_back(load);
    }
    return loads;
}

// The carried mass (member_loads.hpp, Carried mass): G v = u'(p), the lever-weighted deflection rate of the
// member at the foot point along the member frame y, relative to the parent at the same points.
Eigen::RowVectorXd MultibodyProvider::carried_rate_row(const Kinematics& kin, const CarriedPair& pair) const {
    const Eigen::Index parent = at(model_.members, pair.output.member).parent;
    const Eigen::RowVector3d y = pair.axis_y.transpose();
    const double w = pair.output.weight;
    const Eigen::MatrixXd lower =
        point_jacobian(kin, pair.body_lower, pair.point_lower) - point_jacobian(kin, parent, pair.point_lower);
    const Eigen::MatrixXd upper =
        point_jacobian(kin, pair.body_upper, pair.point_upper) - point_jacobian(kin, parent, pair.point_upper);
    return (w * y * lower) + ((1.0 - w) * y * upper);
}

double MultibodyProvider::carried_mass(Eigen::Index joint) const {
    double mass = 0.0;
    for (const Eigen::Index b : at(carried_, joint).subtree) {
        mass += at(model_.bodies, b).mass;
    }
    return mass;
}

// Sum over carried joints of m_c G^T G at the start-of-step configuration; each term is exactly symmetric.
Eigen::MatrixXd MultibodyProvider::carried_mass_block(const Kinematics& kin) const {
    Eigen::MatrixXd block = Eigen::MatrixXd::Zero(nv_, nv_);
    if (!config_.carried_added_mass) {
        return block;
    }
    const std::vector<CarriedPair> pairs =
        carried_pairs(kin, std::vector<Vector6d>(carried_.size(), Vector6d::Zero()));
    for (Eigen::Index i = 0; i < count(pairs.size()); ++i) {
        const Eigen::RowVectorXd g = carried_rate_row(kin, at(pairs, i));
        block.noalias() += carried_mass(i) * (g.transpose() * g);
    }
    return block;
}

// The block's inertial force in the recorded reactions: -m_c (G qdd) along y at the foot point, on the nodes by the
// lever rule and the opposite on the parent, so the members' end loads include it (no moment: the force is along y
// and the joint origin's offset from the foot point is normal to the member axis).
// With the momentum form, a carriage that moved in the step adds -m_c G_n v_n / h at today's lever position and
// +m_c G' v_n / h at the previous one: the total is the momentum rate -(m_c G_n v_{n+1} - m_c G' v_n) / h.
void MultibodyProvider::add_carried_inertia_wrenches(const Kinematics& kin, const Eigen::VectorXd& qdd,
                                                     const Eigen::VectorXd& before_v, double h,
                                                     std::vector<Vector6d>& wrenches) const {
    if (!config_.carried_added_mass || carried_.empty()) {
        return;
    }
    const std::vector<CarriedPair> pairs =
        carried_pairs(kin, std::vector<Vector6d>(carried_.size(), Vector6d::Zero()));
    std::vector<Vector6d> loads;
    for (Eigen::Index i = 0; i < count(pairs.size()); ++i) {
        const CarriedPair& pair = at(pairs, i);
        const double acceleration = (carried_rate_row(kin, pair) * qdd).value();
        Vector6d load = Vector6d::Zero();
        load.tail<3>() = -carried_mass(i) * acceleration * pair.axis_y;
        loads.push_back(load);
    }
    add_carried_wrenches(kin, loads, wrenches);
    if (!carried_momentum_active_) {
        return;
    }
    const auto apply = [&](const CarriedPair& pair, double force) {
        const Eigen::Index parent = at(model_.members, pair.output.member).parent;
        const Eigen::Vector3d f = force * pair.axis_y;
        const double w = pair.output.weight;
        const auto put = [&](Eigen::Index body, const Eigen::Vector3d& point, const Eigen::Vector3d& value) {
            if (body >= 0) {
                at(wrenches, body) += to_body(at(kin.world, body), point, Eigen::Vector3d::Zero(), value);
            }
        };
        put(pair.body_lower, pair.point_lower, w * f);
        put(pair.body_upper, pair.point_upper, (1.0 - w) * f);
        put(parent, pair.point_lower, -w * f);
        put(parent, pair.point_upper, -(1.0 - w) * f);
    };
    for (Eigen::Index i = 0; i < count(pairs.size()); ++i) {
        const CarriedPair& pair = at(pairs, i);
        if (!carried_moved(i, pair)) {
            continue;
        }
        const CarriedPair previous = carried_pair_at_position(kin, i, at(carried_previous_position_, i));
        const double mass = carried_mass(i);
        apply(pair, -mass * (carried_rate_row(kin, pair) * before_v).value() / h);
        apply(previous, mass * (carried_rate_row(kin, previous) * before_v).value() / h);
    }
}

CarriedPair MultibodyProvider::carried_pair_at_position(const Kinematics& kin, Eigen::Index joint, double s) const {
    std::vector<Eigen::Matrix3d> rotation;
    std::vector<Eigen::Vector3d> origin;
    for (const Transform& x : kin.world) {
        rotation.emplace_back(x.rotation.transpose());
        origin.push_back(x.translation);
    }
    const CarriedJoint& c = at(carried_, joint);
    CarriedPair pair = carried_pair_at(at(model_.members, c.member), s, rotation, origin);
    pair.output.member = c.member;
    pair.output.body = c.body;
    return pair;
}

bool MultibodyProvider::carried_moved(Eigen::Index joint, const CarriedPair& pair) const {
    return carried_has_previous_ && pair.output.position != at(carried_previous_position_, joint);
}

// The momentum form (member_loads.hpp, Carried mass): -(B_n - B'_{n-1}) v_n / h for each carriage that moved, with
// B'_{n-1} = m_c G'^T G' at the previous step's position and today's Jacobians; nothing for a standing one.
void MultibodyProvider::add_carried_momentum_force(const Kinematics& kin, const Eigen::VectorXd& v,
                                                   DynamicsTerms& terms) const {
    const std::vector<CarriedPair> pairs =
        carried_pairs(kin, std::vector<Vector6d>(carried_.size(), Vector6d::Zero()));
    for (Eigen::Index i = 0; i < count(pairs.size()); ++i) {
        const CarriedPair& pair = at(pairs, i);
        if (!carried_moved(i, pair)) {
            continue;
        }
        const CarriedPair previous = carried_pair_at_position(kin, i, at(carried_previous_position_, i));
        const Eigen::RowVectorXd now = carried_rate_row(kin, pair);
        const Eigen::RowVectorXd before = carried_rate_row(kin, previous);
        const double scale = carried_mass(i) / carried_step_;
        terms.force -= scale * ((now.transpose() * now.dot(v)) - (before.transpose() * before.dot(v)));
    }
}

Eigen::MatrixXd MultibodyProvider::carried_mass_matrix(const Eigen::VectorXd& q) const {
    if (q.size() != nq_) {
        throw InvalidModelError(0.0, "the carried mass matrix needs q of the model's size");
    }
    if (carried_.empty()) {
        return Eigen::MatrixXd::Zero(nv_, nv_);
    }
    return carried_mass_block(kinematics(q, Eigen::VectorXd::Zero(nv_)));
}

double MultibodyProvider::gravity_mode_frequency(const Eigen::VectorXd& q) const {
    if (q.size() != nq_) {
        throw InvalidModelError(0.0, "the gravity mode needs q of the model's size");
    }
    if (nv_ == 0 || model_.gravity.isZero(0.0)) {
        return 0.0;
    }
    Vector6d base = Vector6d::Zero();
    base.tail<3>() = -model_.gravity;
    const std::vector<Vector6d> none(model_.bodies.size(), Vector6d::Zero());
    const Eigen::VectorXd zero = Eigen::VectorXd::Zero(nv_);
    const auto gravity = [&](const Eigen::VectorXd& at_q) {
        std::vector<Vector6d> forces;
        Eigen::VectorXd generalized = -inverse_dynamics(kinematics(at_q, zero), zero, base, none, false, forces);
        return generalized;
    };
    constexpr double step = 1e-6;
    Eigen::MatrixXd stiffness(nv_, nv_);
    for (Eigen::Index k = 0; k < nv_; ++k) {
        const Eigen::VectorXd direction = Eigen::VectorXd::Unit(nv_, k);
        const Eigen::VectorXd plus = gravity(integrate_positions(q, direction, step));
        const Eigen::VectorXd minus = gravity(integrate_positions(q, direction, -step));
        stiffness.col(k) = -(plus - minus) / (2.0 * step);
    }
    const Eigen::MatrixXd modes = mass_matrix(kinematics(q, zero)).llt().solve(stiffness);
    const Eigen::EigenSolver<Eigen::MatrixXd> solver(modes, false);
    return std::sqrt(solver.eigenvalues().cwiseAbs().maxCoeff());
}

// The contact activation line's m_eff (PHY-039 (6), round 7 ruling 30, brief M5-E17). An impulse p along a unit
// direction e at the point moves the held system by dv = W J^T e p, so the point's velocity changes by e^T J W J^T e
// p: m_eff(e) = 1 / (e^T J W J^T e), the mass the point presents along e. Its lowest value over e is 1 / lambda_max
// (J W J^T). With rows G held rigid (loop constraints, transmissions at their ratio) W is the inverse mass restricted
// to G dv = 0: W = H^-1 - H^-1 G^T (G H^-1 G^T)^+ G H^-1 (the pseudo-inverse for redundant rows). The projection removes
// a positive semidefinite part, so 0 <= lambda_max(J W J^T) <= lambda_max(J H^-1 J^T); at or below
// `effective_mass_floor` of that bound lambda_max is the subtraction's round-off (measured up to 3.6e-13 of it on a
// carriage held still by two belts of different ratios, exact value 0) and the point cannot move: m_eff infinite.
double MultibodyProvider::effective_mass(const Eigen::VectorXd& q, Eigen::Index body,
                                         const Eigen::Vector3d& point) const {
    if (q.size() != nq_) {
        throw InvalidModelError(0.0, "the effective mass needs q of the model's size");
    }
    if (body < 0 || body >= count(model_.bodies.size())) {
        throw InvalidModelError(0.0, "the effective mass names body " + std::to_string(body) + " outside the model");
    }
    if (nv_ == 0) {
        return std::numeric_limits<double>::infinity();
    }
    const Eigen::VectorXd zero = Eigen::VectorXd::Zero(nv_);
    const Kinematics kin = kinematics(q, zero);
    const Eigen::MatrixXd mass = mass_matrix(kin).selfadjointView<Eigen::Lower>();
    const Eigen::LLT<Eigen::MatrixXd> llt(mass);
    if (llt.info() != Eigen::Success) {
        throw InvalidModelError(0.0, "the effective mass needs a positive definite mass matrix");
    }
    const Eigen::MatrixXd jacobian = point_jacobian(kin, body, world_point(at(kin.world, body), point));
    BilateralRows loops;
    bilateral_rows(0.0, q, loops);
    const Eigen::Index transmissions = count(model_.transmissions.size());
    Eigen::MatrixXd held = Eigen::MatrixXd::Zero(loops.jacobian.rows() + transmissions, nv_);
    held.topRows(loops.jacobian.rows()) = loops.jacobian;
    for (Eigen::Index i = 0; i < transmissions; ++i) {
        const Transmission& t = at(model_.transmissions, i);
        held(loops.jacobian.rows() + i, at(v_offset_, t.input_body)) = output_per_input(t);
        held(loops.jacobian.rows() + i, at(v_offset_, t.output_body)) -= 1.0;
    }
    const Eigen::MatrixXd free_mobility = llt.solve(jacobian.transpose());
    Eigen::MatrixXd mobility = free_mobility;
    if (held.rows() > 0) {
        const Eigen::MatrixXd spread = llt.solve(held.transpose());
        const Eigen::MatrixXd schur = held * spread;
        const Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> cod(schur);
        mobility -= spread * cod.solve(held * mobility);
    }
    const Eigen::Matrix3d free_inverse = jacobian * free_mobility;
    const Eigen::Matrix3d inverse = jacobian * mobility;
    if (!free_inverse.allFinite() || !inverse.allFinite()) {
        throw InvalidModelError(0.0, "the effective mass of body " + std::to_string(body) +
                                         " is not finite: J W J^T has a non-finite entry at the given pose");
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> free_solver(0.5 * (free_inverse + free_inverse.transpose()),
                                                                     Eigen::EigenvaluesOnly);
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(0.5 * (inverse + inverse.transpose()),
                                                                Eigen::EigenvaluesOnly);
    if (free_solver.info() != Eigen::Success || solver.info() != Eigen::Success) {
        throw InvalidModelError(0.0, "the effective mass of body " + std::to_string(body) +
                                         ": the eigenvalues of J W J^T did not converge");
    }
    const double largest = solver.eigenvalues().maxCoeff();
    const double bound = free_solver.eigenvalues().maxCoeff();
    if (largest <= effective_mass_floor * bound) {
        return std::numeric_limits<double>::infinity();
    }
    return 1.0 / largest;
}

// Every step checks that each carried body's foot point lies on its member's span.
void MultibodyProvider::prepare_carried(const State& before, double h) {
    if (carried_.empty()) {
        return;
    }
    const std::shared_ptr<KinematicsEntry> entry = kinematics_entry(before.q, before.v, false);
    const Kinematics& kin = *entry->kin;
    if (!carried_ready_) {
        member_validity_.assign(model_.members.size(), MemberOutput{});
        check_carried_stability(before, h);
        carried_load_ = static_carried_loads(kin);
        carried_ready_ = true;
        carried_has_previous_ = false;
    }
    carried_start_position_.clear();
    for (const CarriedPair& pair : carried_pairs(kin, carried_load_)) {
        carried_start_position_.push_back(pair.output.position);
        if (pair.excursion > config_.drift_threshold_m) {
            throw InvalidModelError(before.t, "member " + std::to_string(pair.output.member) + ": carried body " +
                                                  std::to_string(pair.output.body) + " left the span by " +
                                                  std::to_string(pair.excursion) + " m");
        }
    }
}

namespace {

// The foot points a carried joint reaches (member_loads.hpp, Travel): [low, high] along the member and ds/dq, the
// rate of a prismatic coordinate along it (0: the foot does not move with a coordinate the check can place).
struct FootTravel {
    double low = 0.0;
    double high = 0.0;
    double rate = 0.0;
    bool moves = true;  // false: the foot cannot move along the member (one position, the load)
};

constexpr int travel_grid = 16;                     // uniform samples per node interval (Travel)
constexpr double travel_search_tolerance = 1e-6;    // golden-section bracket, relative to the member's length

FootTravel foot_travel(const LumpedBeam& beam, const Joint& joint, const Eigen::Matrix3d& parent_rotation,
                       const CarriedPair& pair, const Eigen::VectorXd& q, Eigen::Index offset) {
    FootTravel out;
    out.high = beam.length;
    const bool fixed_foot =
        joint.type == JointType::Revolute || joint.type == JointType::Fixed || joint.type == JointType::Spherical;
    if (joint.type == JointType::Prismatic) {
        const Eigen::Vector3d axis = parent_rotation * (joint.orientation * joint.axis);
        out.rate = axis.dot(pair.axis_y.cross(pair.axis_z));
    }
    if (fixed_foot || (joint.type == JointType::Prismatic && std::abs(out.rate) <= 1e-12)) {
        out.low = pair.output.position;
        out.high = pair.output.position;
        out.rate = 0.0;
        out.moves = false;
    } else if (joint.type == JointType::Prismatic && joint.lower.size() == 1 && joint.upper.size() == 1 &&
               std::isfinite(joint.lower[0]) && std::isfinite(joint.upper[0])) {
        const double a = pair.output.position + (out.rate * (joint.lower[0] - q[offset]));
        const double b = pair.output.position + (out.rate * (joint.upper[0] - q[offset]));
        out.low = std::clamp(std::min(a, b), 0.0, beam.length);
        out.high = std::clamp(std::max(a, b), 0.0, beam.length);
    }
    return out;
}

}  // namespace

// The lag's stability (member_loads.hpp, Stability, Moment channel, Travel): modes of K and M on the loop
// constraints' null space, the pair's lagged generalized force in them through both rerouted components, the force
// m_c (J_P - J_n)^T J_c and the moment (R_P - R_n)^T L, every joint and every elastic mode together; at the load
// configuration and at each sampled foot point of every coupled prismatic joint along the member.
void MultibodyProvider::check_carried_stability(const State& before, double h) {
    struct Linear {
        Eigen::MatrixXd elastic_modes;
        Eigen::VectorXd omega_squared;
        Eigen::MatrixXd damping;
        std::vector<CarriedLoadOutput> joints;
        std::vector<std::uint8_t> coupled;
        Eigen::Index critical = -1;
        double damped = 0.0;
        double undamped = 0.0;
    };
    const Eigen::VectorXd rest = Eigen::VectorXd::Zero(nv_);
    const auto linearise = [&](const Eigen::VectorXd& q) {
        Linear out;
        const Kinematics kin = kinematics(q, rest);
        DynamicsTerms terms;
        evaluate(before.t, q, rest, terms);
        Eigen::MatrixXd basis = Eigen::MatrixXd::Identity(nv_, nv_);
        const std::vector<ConstraintRows> rows = all_rows(kin);
        Eigen::Index row_count = 0;
        for (const ConstraintRows& r : rows) {
            row_count += r.jacobian.rows();
        }
        if (row_count > 0) {
            Eigen::MatrixXd g(row_count, nv_);
            Eigen::Index next = 0;
            for (const ConstraintRows& r : rows) {
                g.middleRows(next, r.jacobian.rows()) = r.jacobian;
                next += r.jacobian.rows();
            }
            const Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(g.transpose());
            const Eigen::MatrixXd q_full = qr.householderQ();
            basis = q_full.rightCols(nv_ - qr.rank());
        }
        const Eigen::MatrixXd stiffness = 0.5 * (terms.stiffness + terms.stiffness.transpose());
        const Eigen::GeneralizedSelfAdjointEigenSolver<Eigen::MatrixXd> solver(
            basis.transpose() * stiffness * basis, basis.transpose() * terms.mass * basis);
        const Eigen::MatrixXd modes = basis * solver.eigenvectors();
        const Eigen::VectorXd& omega_squared = solver.eigenvalues();

        std::vector<Eigen::Index> elastic;
        const double largest = std::max(omega_squared.maxCoeff(), 0.0);
        for (Eigen::Index k = 0; k < omega_squared.size(); ++k) {
            // Rigid modes (omega^2 round-off) carry no lever and no stiffness: they decouple from the elastic ones.
            if (omega_squared[k] > 1e-12 * largest) {
                elastic.push_back(k);
            }
        }
        const auto elastic_count = count(elastic.size());
        Eigen::MatrixXd lag = Eigen::MatrixXd::Zero(elastic_count, elastic_count);
        out.omega_squared.resize(elastic_count);
        out.elastic_modes.resize(nv_, elastic_count);
        for (Eigen::Index p = 0; p < elastic_count; ++p) {
            out.omega_squared[p] = omega_squared[at(elastic, p)];
            out.elastic_modes.col(p) = modes.col(at(elastic, p));
        }
        out.damping = out.elastic_modes.transpose() * terms.damping * out.elastic_modes;

        const std::vector<CarriedPair> pairs =
            carried_pairs(kin, std::vector<Vector6d>(carried_.size(), Vector6d::Zero()));
        out.joints.assign(carried_.size(), CarriedLoadOutput{});
        out.coupled.assign(carried_.size(), 0);
        double closest = -std::numeric_limits<double>::infinity();
        for (Eigen::Index i = 0; i < count(carried_.size()); ++i) {
            const CarriedJoint& c = at(carried_, i);
            const CarriedPair& pair = at(pairs, i);
            const Eigen::Index parent = at(model_.members, c.member).parent;
            const Eigen::RowVector3d y = pair.axis_y.transpose();
            const Eigen::RowVector3d z = pair.axis_z.transpose();
            const double w = pair.output.weight;
            const Eigen::RowVectorXd j_parent = (w * y * point_jacobian(kin, parent, pair.point_lower)) +
                                                ((1.0 - w) * y * point_jacobian(kin, parent, pair.point_upper));
            const Eigen::RowVectorXd j_nodes = (w * y * point_jacobian(kin, pair.body_lower, pair.point_lower)) +
                                               ((1.0 - w) * y * point_jacobian(kin, pair.body_upper, pair.point_upper));
            const Eigen::RowVectorXd r_parent = z * angular_jacobian(kin, parent);
            const double v = pair.couple_weight;
            const Eigen::RowVectorXd r_nodes = (v * z * angular_jacobian(kin, pair.couple_body_lower)) +
                                               ((1.0 - v) * z * angular_jacobian(kin, pair.couple_body_upper));
            double carried_mass = 0.0;
            double spin = 0.0;
            Eigen::RowVectorXd j_carried = Eigen::RowVectorXd::Zero(nv_);
            Eigen::RowVectorXd j_angular = Eigen::RowVectorXd::Zero(nv_);
            for (Eigen::Index b = 0; b < count(model_.bodies.size()); ++b) {
                Eigen::Index up = b;
                while (up >= 0 && up != c.body) {
                    up = at(model_.bodies, up).parent;
                }
                if (up != c.body) {
                    continue;
                }
                const Body& body = at(model_.bodies, b);
                const Eigen::Vector3d com = world_point(at(kin.world, b), body.com);
                const Eigen::MatrixXd linear = point_jacobian(kin, b, com);
                j_carried += body.mass * y * linear;
                carried_mass += body.mass;
                const Eigen::Matrix3d rotation = at(kin.world, b).rotation.transpose();
                const Eigen::Matrix3d inertia = rotation * body.inertia * rotation.transpose();
                const Eigen::Vector3d arm = com - pair.foot;
                j_angular += z * ((inertia * angular_jacobian(kin, b)) + (body.mass * spatial::skew(arm) * linear));
                spin += pair.axis_z.dot(inertia * pair.axis_z) + (body.mass * arm.cross(pair.axis_z).squaredNorm());
            }
            CarriedLoadOutput& joint = at(out.joints, i);
            joint.inverse_inertia = (j_parent * modes).squaredNorm();
            joint.rotational_inverse_inertia = (r_parent * modes).squaredNorm();
            if (carried_mass <= 0.0 ||
                (joint.inverse_inertia * carried_mass <= 1e-12 && joint.rotational_inverse_inertia * spin <= 1e-12)) {
                continue;
            }
            at(out.coupled, i) = 1;
            j_carried /= carried_mass;
            const Eigen::RowVectorXd carried_modal = j_carried * out.elastic_modes;
            const Eigen::RowVectorXd lever_modal = (j_parent - j_nodes) * out.elastic_modes;
            const Eigen::RowVectorXd angular_modal = j_angular * out.elastic_modes;
            const Eigen::RowVectorXd turn_modal = (r_parent - r_nodes) * out.elastic_modes;
            lag += carried_mass * lever_modal.transpose() * carried_modal;
            lag += turn_modal.transpose() * angular_modal;
            double joint_closest = -std::numeric_limits<double>::infinity();
            for (Eigen::Index p = 0; p < elastic_count; ++p) {
                const double r =
                    (carried_mass * carried_modal[p] * lever_modal[p]) + (turn_modal[p] * angular_modal[p]);
                const double x = std::sqrt(out.omega_squared[p]) * h;
                const double closeness =
                    std::max(r / lag_stability_boundary(x), r / lag_stability_lower_boundary(x));
                if (closeness > joint_closest) {
                    joint_closest = closeness;
                    joint.lag_ratio = r;
                    joint.lag_omega_h = x;
                }
            }
            if (joint_closest > closest) {
                closest = joint_closest;
                out.critical = i;
            }
        }
        if (out.critical >= 0) {
            out.damped = lag_spectral_radius(lag, out.omega_squared, out.damping, h);
            out.undamped = lag_spectral_radius(lag, out.omega_squared,
                                               Eigen::MatrixXd::Zero(elastic_count, elastic_count), h);
        }
        return out;
    };

    const Linear load = linearise(before.q);
    const Kinematics kin = kinematics(before.q, rest);
    compute_member_compliance(kin, load.elastic_modes, load.omega_squared, load.damping, h);
    const std::vector<CarriedPair> pairs =
        carried_pairs(kin, std::vector<Vector6d>(carried_.size(), Vector6d::Zero()));
    compute_travel_floor(kin, before, pairs);
    carried_stability_ = load.joints;
    for (Eigen::Index i = 0; i < count(carried_.size()); ++i) {
        CarriedLoadOutput& out = at(carried_stability_, i);
        out.travel.position = at(pairs, i).output.position;
        out.travel.samples = 1;
        if (at(load.coupled, i) != 0) {
            out.lag_factor = load.damped;
            out.travel.lag_ratio = out.lag_ratio;
            out.travel.lag_omega_h = out.lag_omega_h;
            out.travel.lag_factor = load.damped;
            out.travel.radius = load.undamped;
        }
    }
    if (load.critical < 0) {
        return;
    }
    // Travel: each coupled joint's foot moved along the member (Travel), the others held at their load positions.
    for (Eigen::Index i = 0; i < count(carried_.size()); ++i) {
        if (at(load.coupled, i) == 0) {
            continue;
        }
        const CarriedJoint& c = at(carried_, i);
        const LumpedBeam& beam = at(model_.members, c.member);
        const CarriedPair& pair = at(pairs, i);
        Eigen::Matrix3d parent_rotation = Eigen::Matrix3d::Identity();
        if (beam.parent >= 0) {
            parent_rotation = at(kin.world, beam.parent).rotation.transpose();
        }
        const Joint& joint = at(model_.bodies, c.body).joint;
        const FootTravel travel = foot_travel(beam, joint, parent_rotation, pair, before.q, position_offset(c.body));
        if (!travel.moves || !(travel.high > travel.low)) {
            continue;
        }
        // The joint's own velocity that moves the child origin along the member without turning it: 1 / rate on a
        // prismatic coordinate, a least-squares solve for any other joint (none: the foot does not move with it).
        Eigen::VectorXd direction = Eigen::VectorXd::Zero(nv_);
        const Eigen::Index first = velocity_offset(c.body);
        const Eigen::Index size = joint_velocities(joint.type);
        if (joint.type == JointType::Prismatic) {
            direction[first] = 1.0 / travel.rate;
        } else {
            const Eigen::Vector3d origin = at(kin.world, c.body).translation;
            // Only the turn and the rate of s are prescribed: a joint that moves the foot at all does so by a
            // translation of the origin with some component along the member, the transverse part left free (it
            // is the minimum-norm solution's choice); none means no motion of the joint changes s without turning.
            Eigen::MatrixXd motion(4, size);
            motion.topRows(3) = angular_jacobian(kin, c.body).middleCols(first, size);
            motion.row(3) = pair.axis_y.cross(pair.axis_z).transpose() *
                            point_jacobian(kin, c.body, origin).middleCols(first, size);
            Eigen::VectorXd along = Eigen::VectorXd::Zero(4);
            along[3] = 1.0;
            const Eigen::VectorXd rate = motion.completeOrthogonalDecomposition().solve(along);
            if ((motion * rate - along).norm() > 1e-9) {
                continue;
            }
            direction.segment(first, size) = rate;
        }
        CarriedTravel& worst = at(carried_stability_, i).travel;
        const double position = pair.output.position;
        const auto probe = [&](double s) {
            const Linear sample = linearise(integrate_positions(before.q, direction, s - position));
            ++worst.samples;
            double radius = 0.0;
            if (sample.critical >= 0) {
                radius = sample.undamped;
            }
            if (radius > worst.radius) {
                worst.position = s;
                worst.lag_ratio = at(sample.joints, i).lag_ratio;
                worst.lag_omega_h = at(sample.joints, i).lag_omega_h;
                worst.lag_factor = sample.damped;
                worst.radius = radius;
            }
            return radius;
        };
        // A search, not a bound (Travel): every load node and both ends, travel_grid uniform samples per node
        // interval, then a golden-section refinement about each interval's largest sample.
        std::vector<double> bounds{travel.low};
        for (const LoadNode& node : load_nodes(beam)) {
            if (node.x > travel.low && node.x < travel.high) {
                bounds.push_back(node.x);
            }
        }
        bounds.push_back(travel.high);
        const double tolerance = travel_search_tolerance * beam.length;
        const double golden = 0.5 * (std::sqrt(5.0) - 1.0);
        double previous_end = probe(bounds.front());
        for (std::size_t k = 0; k + 1 < bounds.size(); ++k) {
            const double a = bounds[k];
            const double b = bounds[k + 1];
            const double width = (b - a) / static_cast<double>(travel_grid);
            std::vector<double> values{previous_end};
            for (int g = 1; g <= travel_grid; ++g) {
                values.push_back(probe(a + (width * static_cast<double>(g))));
            }
            previous_end = values.back();
            const auto best = static_cast<int>(std::max_element(values.begin(), values.end()) - values.begin());
            double lo = a + (width * static_cast<double>(std::max(best - 1, 0)));
            double hi = a + (width * static_cast<double>(std::min(best + 1, travel_grid)));
            double left = hi - (golden * (hi - lo));
            double right = lo + (golden * (hi - lo));
            double left_value = probe(left);
            double right_value = probe(right);
            while (hi - lo > tolerance) {
                if (left_value >= right_value) {
                    hi = right;
                    right = left;
                    right_value = left_value;
                    left = hi - (golden * (hi - lo));
                    left_value = probe(left);
                } else {
                    lo = left;
                    left = right;
                    left_value = right_value;
                    right = lo + (golden * (hi - lo));
                    right_value = probe(right);
                }
            }
        }
    }
    if (!config_.refuse_unstable_carried) {
        return;
    }
    Eigen::Index refused = -1;
    CarriedTravel named;
    if (load.undamped > 1.0) {
        refused = load.critical;
        const CarriedLoadOutput& out = at(carried_stability_, refused);
        named.position = at(pairs, refused).output.position;
        named.lag_ratio = out.lag_ratio;
        named.lag_omega_h = out.lag_omega_h;
        named.radius = load.undamped;
    } else {
        for (Eigen::Index i = 0; i < count(carried_.size()); ++i) {
            const CarriedTravel& travel = at(carried_stability_, i).travel;
            if (travel.radius > 1.0 && travel.radius > named.radius) {
                refused = i;
                named = travel;
            }
        }
    }
    if (refused < 0) {
        return;
    }
    const CarriedJoint& c = at(carried_, refused);
    std::string branch = ", single-mode boundary above: (1 + x^2) / 2 = " +
                         std::to_string(lag_stability_boundary(named.lag_omega_h));
    if (named.lag_ratio < 0.0) {
        branch = ", single-mode boundary below: -(1 + x^2 / 4) = " +
                 std::to_string(lag_stability_lower_boundary(named.lag_omega_h));
    }
    std::ostringstream length;
    length << std::setprecision(3) << 1e3 * h;
    throw CarriedLagError(
        before.t,
        carried_subject(c.member, c.body) + ": the time step of " + length.str() +
            " ms is too short for how this body carries its load",
        "member " + std::to_string(c.member) + ": carried joint of body " + std::to_string(c.body) +
            " at s = " + std::to_string(named.position) +
            " m: the one-step-lagged load path grows on a parent free across the member or in rotation "
            "about its bending axis, r = " +
            std::to_string(named.lag_ratio) + branch + " at omega h = " + std::to_string(named.lag_omega_h) +
            ", undamped spectral radius " + std::to_string(named.radius) + " per step; ENG-052, rulings 67, 68");
}

// The flexible body and the joint it carries, by their names in the design where the model has them.
std::string MultibodyProvider::carried_subject(Eigen::Index member, Eigen::Index body) const {
    const LumpedBeam& beam = at(model_.members, member);
    std::string subject = "member " + std::to_string(member);
    if (!beam.name.empty()) {
        subject = "flexible body '" + beam.name + "'";
    }
    std::string joint = "the joint of body " + std::to_string(body);
    if (!at(model_.bodies, body).name.empty()) {
        joint = "the joint of body '" + at(model_.bodies, body).name + "'";
    }
    for (std::size_t i = 0; i < beam.carried_joints.size() && i < beam.carried.size(); ++i) {
        if (beam.carried[i] == body) {
            joint = "joint '" + beam.carried_joints[i] + "'";
        }
    }
    return subject + ", which carries " + joint;
}

bool MultibodyProvider::carried_start_taken(const State& before, double h) const {
    if (carried_.empty()) {
        return true;
    }
    MultibodyProvider trial = *this;
    trial.loss_torque_.assign(model_.transmissions.size(), LossTorque{});
    if (!backlash_dofs_.empty()) {
        trial.start_drive_cut(before);
        trial.drive_cut_active_ = true;
    }
    try {
        trial.check_carried_stability(before, h);
    } catch (const CarriedLagError&) {
        return false;
    }
    return true;
}

std::vector<Vector6d> MultibodyProvider::static_carried_loads_at(const Eigen::VectorXd& q) const {
    return static_carried_loads(kinematics(q, Eigen::VectorXd::Zero(nv_)));
}

std::string MultibodyProvider::coordinate_label(Eigen::Index dof) const {
    for (Eigen::Index b = 0; b < count(model_.bodies.size()); ++b) {
        const Eigen::Index first = at(v_offset_, b);
        const Eigen::Index size = joint_velocities(at(model_.bodies, b).joint.type);
        if (dof >= first && dof < first + size) {
            return "body " + std::to_string(b) + " (" + at(model_.bodies, b).name + ") dof " +
                   std::to_string(dof - first) + " (velocity index " + std::to_string(dof) + ")";
        }
    }
    return "velocity index " + std::to_string(dof);
}

Eigen::VectorXd MultibodyProvider::carried_generalized_forces(const Eigen::VectorXd& q) const {
    if (q.size() != nq_) {
        throw InvalidModelError(0.0, "carried forces need q of the model's size");
    }
    const Kinematics kin = kinematics(q, Eigen::VectorXd::Zero(nv_));
    std::vector<Vector6d> loads = carried_load_;
    if (!carried_ready_) {
        loads = static_carried_loads(kin);
    }
    std::vector<Vector6d> wrenches(model_.bodies.size(), Vector6d::Zero());
    add_carried_wrenches(kin, loads, wrenches);
    std::vector<Vector6d> forces;
    return -inverse_dynamics(kin, Eigen::VectorXd::Zero(nv_), Vector6d::Zero(), wrenches, false, forces);
}

Eigen::MatrixXd MultibodyProvider::angular_jacobian(const Kinematics& kin, Eigen::Index body) const {
    return world_jacobian(kin, body).topRows<3>();
}

// Node compliances and the gravity deflection of every carrying member at load (member_loads.hpp, Work and
// validity); modes M-normalised, elastic only.
void MultibodyProvider::compute_member_compliance(const Kinematics& kin, const Eigen::MatrixXd& modes,
                                                  const Eigen::VectorXd& omega_squared,
                                                  const Eigen::MatrixXd& modal_damping, double h) {
    member_compliance_.assign(model_.members.size(), MemberCompliance{});
    member_window_.assign(model_.members.size(), MemberWindow{});
    Vector6d base = Vector6d::Zero();
    base.tail<3>() = -model_.gravity;
    const std::vector<Vector6d> none(model_.bodies.size(), Vector6d::Zero());
    std::vector<Vector6d> forces;
    const Eigen::VectorXd gravity = -inverse_dynamics(kin, Eigen::VectorXd::Zero(nv_), base, none, false, forces);
    const Eigen::VectorXd inverse = omega_squared.cwiseInverse();
    const Eigen::VectorXd modal_gravity = inverse.asDiagonal() * (modes.transpose() * gravity);
    const std::vector<CarriedPair> pairs =
        carried_pairs(kin, std::vector<Vector6d>(carried_.size(), Vector6d::Zero()));
    for (const CarriedPair& pair : pairs) {
        MemberCompliance& out = at(member_compliance_, pair.output.member);
        if (out.gravity.size() > 0) {
            continue;
        }
        const LumpedBeam& beam = at(model_.members, pair.output.member);
        const std::vector<LoadNode> nodes = load_nodes(beam);
        const auto node_count = count(nodes.size());
        Eigen::MatrixXd g(node_count, nv_);
        Eigen::MatrixXd r(node_count, nv_);
        const Eigen::MatrixXd parent_angular = angular_jacobian(kin, beam.parent);
        for (Eigen::Index a = 0; a < node_count; ++a) {
            const LoadNode& node = at(nodes, a);
            Eigen::Vector3d point = node.point;
            if (node.body >= 0) {
                point = world_point(at(kin.world, node.body), node.point);
            }
            g.row(a) = pair.axis_y.transpose() *
                       (point_jacobian(kin, node.body, point) - point_jacobian(kin, beam.parent, point));
            r.row(a) = pair.axis_z.transpose() * (angular_jacobian(kin, node.body) - parent_angular);
        }
        const Eigen::MatrixXd g_modal = g * modes;
        const Eigen::MatrixXd r_modal = r * modes;
        out.force = g_modal * inverse.asDiagonal() * g_modal.transpose();
        out.moment = g_modal * inverse.asDiagonal() * r_modal.transpose();
        out.gravity = g_modal * modal_gravity;
        // The member's first loaded mode: the largest share of its node compliance (member_loads.hpp, Validity).
        Eigen::Index first = 0;
        double share = -1.0;
        for (Eigen::Index p = 0; p < g_modal.cols(); ++p) {
            const double this_share = g_modal.col(p).squaredNorm() * inverse[p];
            if (this_share > share) {
                share = this_share;
                first = p;
            }
        }
        double periods = carried_window_periods_max;
        Eigen::Index bucket = 1;
        if (g_modal.cols() > 0) {
            const double omega = std::sqrt(omega_squared[first]);
            const double zeta = modal_damping(first, first) / (2.0 * omega);
            periods = carried_window_periods(zeta);
            bucket = carried_window_bucket(omega * h);
        }
        out.window_periods = periods;
        out.bucket_steps = bucket;
        at(member_window_, pair.output.member).buckets.assign(4 * static_cast<std::size_t>(std::ceil(periods)), 0.0);
    }
}

// The floor of each carried joint at load (member_loads.hpp, Definition (c)): C(s) W at the worst s over the joint's
// travel. C(s) = e^T C_f e is convex in the lever weight on a segment (C_f is positive semi-definite), so its maximum
// over [s_lo, s_hi] is at s_lo, s_hi or a load node between them. A prismatic joint's limits map to s along the
// member at its axis's rate ds/dq at load, and one across the member (rate 0) has no travel; a joint whose child
// origin is fixed in the parent (revolute, fixed, spherical) has none either: s_lo = s_hi = its own s. Open limits,
// the planar, free and translation joints and the span's ends give [0, L].
void MultibodyProvider::compute_travel_floor(const Kinematics& kin, const State& before,
                                             const std::vector<CarriedPair>& pairs) {
    carried_travel_floor_.assign(carried_.size(), 0.0);
    for (Eigen::Index i = 0; i < count(carried_.size()); ++i) {
        const CarriedJoint& c = at(carried_, i);
        const CarriedPair& pair = at(pairs, i);
        const LumpedBeam& beam = at(model_.members, c.member);
        const MemberCompliance& compliance = at(member_compliance_, c.member);
        if (compliance.force.rows() == 0) {
            continue;
        }
        Eigen::Matrix3d parent_rotation = Eigen::Matrix3d::Identity();
        if (beam.parent >= 0) {
            parent_rotation = at(kin.world, beam.parent).rotation.transpose();
        }
        const FootTravel travel =
            foot_travel(beam, at(model_.bodies, c.body).joint, parent_rotation, pair, before.q,
                        position_offset(c.body));
        const double s_lo = travel.low;
        const double s_hi = travel.high;
        const auto collocated = [&compliance](const CarriedPair& at_s) {
            const Eigen::Index k = at_s.output.node;
            const double w = at_s.output.weight;
            return (w * w * compliance.force(k, k)) + (2.0 * w * (1.0 - w) * compliance.force(k, k + 1)) +
                   ((1.0 - w) * (1.0 - w) * compliance.force(k + 1, k + 1));
        };
        const CarriedPair low = carried_pair_at_position(kin, i, s_lo);
        const CarriedPair high = carried_pair_at_position(kin, i, s_hi);
        double largest = std::max(collocated(low), collocated(high));
        for (Eigen::Index j = low.output.node + 1; j <= high.output.node; ++j) {
            largest = std::max(largest, compliance.force(j, j));
        }
        const double weight = carried_mass(i) * model_.gravity.dot(pair.axis_y);
        at(carried_travel_floor_, i) = std::abs(largest * weight);
    }
}

// The pair's work in this step and the member's validity (member_loads.hpp, Work and validity); after the step,
// pairs at the start state with the loads the step applied. The sample and the base are member-wide (Definition,
// ruling 77): over the member's load nodes, the deflection and the carried loads' quasi-static deflection relative to
// the own-weight shape.
void MultibodyProvider::record_carried_validity(const Kinematics& kin, const std::vector<CarriedPair>& pairs,
                                                const State& before, const State& after, double h) {
    std::vector<std::uint8_t> carrying(model_.members.size(), 0);
    std::vector<double> foot_relative(model_.members.size(), -1.0);
    std::vector<double> foot_position(model_.members.size(), 0.0);
    for (const CarriedPair& pair : pairs) {
        MemberOutput& running = at(member_validity_, pair.output.member);
        running.carried_force = 0.0;
        running.quasi_static_deflection = 0.0;
        running.relative_deflection = 0.0;
        running.static_floor = 0.0;
        at(carrying, pair.output.member) = 1;
    }
    std::vector<double> carried_base(model_.members.size(), 0.0);
    const auto weighted = [](const Eigen::MatrixXd& matrix, const CarriedPair& i, const CarriedPair& j) {
        const Eigen::Index ki = i.output.node;
        const Eigen::Index kj = j.output.node;
        const double wi = i.output.weight;
        const double wj = j.output.weight;
        return (wi * wj * matrix(ki, kj)) + (wi * (1.0 - wj) * matrix(ki, kj + 1)) +
               ((1.0 - wi) * wj * matrix(ki + 1, kj)) + ((1.0 - wi) * (1.0 - wj) * matrix(ki + 1, kj + 1));
    };
    const auto weighted_moment = [](const Eigen::MatrixXd& matrix, const CarriedPair& i, const CarriedPair& j) {
        const Eigen::Index ki = i.output.node;
        const Eigen::Index cj = j.couple_node;
        const double wi = i.output.weight;
        const double vj = j.couple_weight;
        return (wi * vj * matrix(ki, cj)) + (wi * (1.0 - vj) * matrix(ki, cj + 1)) +
               ((1.0 - wi) * vj * matrix(ki + 1, cj)) + ((1.0 - wi) * (1.0 - vj) * matrix(ki + 1, cj + 1));
    };
    const auto at_node = [](const Eigen::MatrixXd& matrix, Eigen::Index a, const CarriedPair& j) {
        const Eigen::Index kj = j.output.node;
        const double wj = j.output.weight;
        return (wj * matrix(a, kj)) + ((1.0 - wj) * matrix(a, kj + 1));
    };
    const auto at_node_moment = [](const Eigen::MatrixXd& matrix, Eigen::Index a, const CarriedPair& j) {
        const Eigen::Index cj = j.couple_node;
        const double vj = j.couple_weight;
        return (vj * matrix(a, cj)) + ((1.0 - vj) * matrix(a, cj + 1));
    };
    for (Eigen::Index i = 0; i < count(pairs.size()); ++i) {
        const CarriedPair& pair = at(pairs, i);
        const Eigen::Index m = pair.output.member;
        const LumpedBeam& beam = at(model_.members, m);
        MemberOutput& running = at(member_validity_, m);
        const double w = pair.output.weight;
        const Eigen::RowVector3d y = pair.axis_y.transpose();
        const Eigen::RowVector3d z = pair.axis_z.transpose();
        const Eigen::RowVectorXd lever_force =
            (w * y * (point_jacobian(kin, pair.body_lower, pair.point_lower) -
                      point_jacobian(kin, beam.parent, pair.point_lower))) +
            ((1.0 - w) * y *
             (point_jacobian(kin, pair.body_upper, pair.point_upper) -
              point_jacobian(kin, beam.parent, pair.point_upper)));
        const double v = pair.couple_weight;
        const Eigen::RowVectorXd lever_moment =
            z * ((v * angular_jacobian(kin, pair.couple_body_lower)) +
                 ((1.0 - v) * angular_jacobian(kin, pair.couple_body_upper)) - angular_jacobian(kin, beam.parent));
        running.carried_work +=
            h * ((pair.output.force * lever_force.dot(after.v)) + (pair.output.moment * lever_moment.dot(after.v)));
        running.carried_force = std::max(running.carried_force, std::abs(pair.output.force));

        const MemberCompliance& compliance = at(member_compliance_, m);
        const Eigen::Index k = pair.output.node;
        const double own_weight = (w * compliance.gravity[k]) + ((1.0 - w) * compliance.gravity[k + 1]);
        double carried = 0.0;
        for (const CarriedPair& other : pairs) {
            if (other.output.member != m) {
                continue;
            }
            carried += (weighted(compliance.force, pair, other) * other.output.force) +
                       (weighted_moment(compliance.moment, pair, other) * other.output.moment);
        }
        running.quasi_static_deflection = std::max(running.quasi_static_deflection, std::abs(own_weight + carried));
        running.static_floor = std::max(running.static_floor, at(carried_travel_floor_, i));
        const double foot = std::abs(pair.output.deflection - own_weight);
        if (foot > at(foot_relative, m)) {
            at(foot_relative, m) = foot;
            at(foot_position, m) = pair.output.position;
        }
    }
    std::vector<Eigen::Matrix3d> rotation;
    std::vector<Eigen::Vector3d> origin;
    for (const Transform& x : kin.world) {
        rotation.emplace_back(x.rotation.transpose());
        origin.push_back(x.translation);
    }
    for (Eigen::Index m = 0; m < count(model_.members.size()); ++m) {
        if (at(carrying, m) == 0) {
            continue;
        }
        const MemberCompliance& compliance = at(member_compliance_, m);
        MemberOutput& running = at(member_validity_, m);
        const std::vector<double> deflection = node_deflections(at(model_.members, m), rotation, origin);
        for (Eigen::Index a = 0; a < compliance.gravity.size(); ++a) {
            double carried = 0.0;
            for (const CarriedPair& other : pairs) {
                if (other.output.member != m) {
                    continue;
                }
                carried += (at_node(compliance.force, a, other) * other.output.force) +
                           (at_node_moment(compliance.moment, a, other) * other.output.moment);
            }
            running.relative_deflection =
                std::max(running.relative_deflection, std::abs(at(deflection, a) - compliance.gravity[a]));
            at(carried_base, m) = std::max(at(carried_base, m), std::abs(carried));
        }
    }
    const bool evaluating = step_index_ >= carried_start_step_;
    for (Eigen::Index m = 0; m < count(model_.members.size()); ++m) {
        if (at(carrying, m) == 0) {
            continue;
        }
        MemberOutput& running = at(member_validity_, m);
        MemberOutput& published = at(outputs_.members, m);
        running.peak_carried_force = std::max(running.peak_carried_force, running.carried_force);
        running.peak_quasi_static = std::max(running.peak_quasi_static, running.quasi_static_deflection);
        const MemberCompliance& compliance = at(member_compliance_, m);
        running.window_periods = compliance.window_periods;
        MemberWindow& window = at(member_window_, m);
        running.window_steps = count(window.buckets.size()) * compliance.bucket_steps;
        running.dynamic_ratio = 0.0;
        if (evaluating) {
            window.current = std::max(window.current, at(carried_base, m));
            running.window_peak = std::max(window.stored, window.current);
            running.window_quasi_static = std::max(running.window_peak, running.static_floor);
            window.filled += 1;
            if (window.filled >= compliance.bucket_steps && !window.buckets.empty()) {
                window.buckets[window.next] = window.current;
                window.next = (window.next + 1) % window.buckets.size();
                window.current = 0.0;
                window.filled = 0;
                window.stored = *std::max_element(window.buckets.begin(), window.buckets.end());
            }
            if (running.window_quasi_static > 0.0) {
                running.dynamic_ratio = running.relative_deflection / running.window_quasi_static;
            }
            if (running.dynamic_ratio > running.peak_ratio) {
                running.peak_ratio = running.dynamic_ratio;
                running.peak_position = at(foot_position, m);
                running.peak_window_peak = running.window_peak;
                running.peak_relative_deflection = running.relative_deflection;
            }
            if (!running.unresolved && running.dynamic_ratio > carried_ratio_limit) {
                running.unresolved = true;
                running.unresolved_time = before.t;
            }
        }
        published.carried_work = running.carried_work;
        published.carried_force = running.carried_force;
        published.peak_carried_force = running.peak_carried_force;
        published.quasi_static_deflection = running.quasi_static_deflection;
        published.relative_deflection = running.relative_deflection;
        published.static_floor = running.static_floor;
        published.window_peak = running.window_peak;
        published.peak_quasi_static = running.peak_quasi_static;
        published.window_quasi_static = running.window_quasi_static;
        published.window_periods = running.window_periods;
        published.window_steps = running.window_steps;
        published.dynamic_ratio = running.dynamic_ratio;
        published.peak_ratio = running.peak_ratio;
        published.peak_position = running.peak_position;
        published.peak_window_peak = running.peak_window_peak;
        published.peak_relative_deflection = running.peak_relative_deflection;
        published.unresolved = running.unresolved;
        published.unresolved_time = running.unresolved_time;
    }
}

// The first step whose begin time t_0 + n h is at or after the start, counted in steps so that the summed time's
// round-off cannot move it: n = ceil((start - t_0) / h - 1e-9), the 1e-9 of a step absorbing the division's
// round-off on a start that is a whole number of steps; a start between steps rounds up. At most 0 gives 0.
std::int64_t MultibodyProvider::start_step(double start, double t0, double h) {
    const double steps = std::ceil(((start - t0) / h) - 1e-9);
    if (!(steps > 0.0)) {
        return 0;
    }
    return static_cast<std::int64_t>(std::min(steps, 9.0e18));
}

void MultibodyProvider::record_members_and_ropes(const State& before, const State& after, double h) {
    if (step_index_ == 0) {
        carried_start_step_ = start_step(config_.carried_evaluation_start, before.t, h);
        rope_start_step_ = start_step(config_.rope_snap_evaluation_start, before.t, h);
    }
    outputs_.events = pending_events_;
    pending_events_.clear();
    outputs_.members.clear();
    outputs_.carried.clear();
    if (!model_.members.empty()) {
        const std::vector<BodyOutput> poses = body_states(before.q, before.v);
        for (const LumpedBeam& beam : model_.members) {
            outputs_.members.push_back(member_end_loads(beam, poses, outputs_.joints, outputs_.constraints));
        }
        if (!carried_.empty()) {
            const std::shared_ptr<KinematicsEntry> entry = kinematics_entry(before.q, before.v, false);
            const Kinematics& kin = *entry->kin;
            const std::vector<CarriedPair> pairs = carried_pairs(kin, carried_load_);
            for (const CarriedPair& pair : pairs) {
                outputs_.carried.push_back(pair.output);
                const CarriedLoadOutput& stable = at(carried_stability_, count(outputs_.carried.size()) - 1);
                CarriedLoadOutput& published = outputs_.carried.back();
                published.inverse_inertia = stable.inverse_inertia;
                published.lag_ratio = stable.lag_ratio;
                published.lag_omega_h = stable.lag_omega_h;
                published.lag_factor = stable.lag_factor;
                published.rotational_inverse_inertia = stable.rotational_inverse_inertia;
                published.travel = stable.travel;
                double& largest = at(outputs_.members, pair.output.member).carried_deflection;
                largest = std::max(largest, std::abs(pair.output.deflection));
            }
            record_carried_validity(kin, pairs, before, after, h);
        }
    }
    outputs_.rope_returns = 0;
    if (rope_set_active_) {
        outputs_.rope_returns = rope_returns_;
    }
    outputs_.ropes = rope_states(after.q, after.v);
    for (Eigen::Index r = 0; r < count(model_.ropes.size()); ++r) {
        const Rope& rope = at(model_.ropes, r);
        RopeOutput& out = at(outputs_.ropes, r);
        if (rope_set_active_ && !rope_work_.empty()) {
            out.energy_share = at(rope_work_, r).share;
            out.turn = at(rope_work_, r).turn;
            out.set_returned = rope_returns_ > 0 && std::ranges::any_of(at(rope_judged_, r), [](std::uint8_t judged) {
                return judged != 0;
            });
        }
        if (rope.to_body >= 0) {
            const double mass = at(model_.bodies, rope.to_body).mass;
            out.snatch_omega_h = std::sqrt(rope.axial_rigidity / (at(rope_rest_, r) * mass)) * h;
            out.snatch_underestimated = out.snatch_omega_h > Rope::snatch_resolution_limit;
        }
        Eigen::Index worst = 0;
        double pull = 0.0;
        for (Eigen::Index s = 0; s < count(at(rope_pulls_, r).size()); ++s) {
            if (at(at(rope_pulls_, r), s) > pull) {
                worst = s;
                pull = at(at(rope_pulls_, r), s);
            }
        }
        if (at(rope_attached_, r) == 0 || !(pull > rope.breaking_tension)) {
            out.held_tension = at(rope_held_tension_, r);
            continue;
        }
        if (step_index_ < rope_start_step_) {
            at(rope_held_tension_, r) = std::max(at(rope_held_tension_, r), pull);
            out.held_tension = at(rope_held_tension_, r);
            continue;
        }
        out.held_tension = at(rope_held_tension_, r);
        out.attached = false;
        ModelChangeEvent event;
        event.kind = ModelChange::RopeSnapped;
        event.target = r;
        event.index = worst;
        event.value = pull;
        event.limit = rope.breaking_tension;
        event.time = after.t;
        outputs_.events.push_back(event);
        outputs_.events.push_back(release_load(LoadSource::Rope, r, after.t));
    }
    record_scheme_decay(after, h);
}

// Driven DOF's mode (ruling 44): K = K_model + K_drive. Alone, omega^2 = K (H^-1)_kk. Coupled by a compliant
// transmission in contact (the first in model order naming its body), the lower root of the pair (shaft, output):
// det(K2 - w M2) = 0, M2 the pair's block of H, K2 = k a b^T (a = [g, -1], b = [n_eff, -1]) plus each DOF's model
// and drive stiffness on the diagonal: qa w^2 - qb w + qc = 0, w = (qb - sqrt(qb^2 - 4 qa qc)) / (2 qa).
double MultibodyProvider::drive_omega_squared(Eigen::Index body, Eigen::Index dof, const State& after,
                                              const Eigen::MatrixXd& inertia,
                                              const Eigen::LLT<Eigen::MatrixXd>& mass) const {
    const Eigen::VectorXd total = acting_stiffness(after.q, after.v);
    for (Eigen::Index i = 0; i < count(model_.transmissions.size()); ++i) {
        const Transmission& t = at(model_.transmissions, i);
        if (t.input_body != body && t.output_body != body) {
            continue;
        }
        const TransmissionCoupling c = coupling(i, after.q, after.v);
        if (!c.output.in_contact) {
            continue;
        }
        const std::array<Eigen::Index, 2> pair = {at(v_offset_, t.input_body), at(v_offset_, t.output_body)};
        const Eigen::Vector2d a(c.stiffness_gain, -1.0);
        const Eigen::Vector2d b(c.n_eff, -1.0);
        Eigen::Matrix2d k2 = t.stiffness * a * b.transpose();
        Eigen::Matrix2d m2;
        for (std::size_t r = 0; r < 2; ++r) {
            const auto row = static_cast<Eigen::Index>(r);
            k2(row, row) += total[pair.at(r)];
            for (std::size_t col = 0; col < 2; ++col) {
                m2(row, static_cast<Eigen::Index>(col)) = inertia(pair.at(r), pair.at(col));
            }
        }
        const double qa = m2.determinant();
        const double qb = k2(0, 0) * m2(1, 1) + k2(1, 1) * m2(0, 0) - k2(0, 1) * m2(1, 0) - k2(1, 0) * m2(0, 1);
        const double qc = k2.determinant();
        const double root = std::sqrt(std::max(0.0, qb * qb - 4.0 * qa * qc));
        return (qb - root) / (2.0 * qa);
    }
    return total[dof] * mass.solve(Eigen::VectorXd::Unit(nv_, dof))[dof];
}

// Ruling 21: pi omega h per rope swing mode, per transmission coupling mode and per driven joint DOF, at the end
// state.
void MultibodyProvider::record_scheme_decay(const State& after, double h) {
    const double g = model_.gravity.norm();
    const std::shared_ptr<KinematicsEntry> entry = kinematics_entry(after.q, after.v, false);
    const Kinematics& kin = *entry->kin;
    for (Eigen::Index r = 0; r < count(outputs_.ropes.size()); ++r) {
        RopeOutput& out = at(outputs_.ropes, r);
        double length = 0.0;
        for (const RopeSegment& seg : rope_segments(rope_points(kin, r, false), r)) {
            length += seg.length;
        }
        if (g > 0.0 && length > 0.0) {
            out.scheme_decay = std::numbers::pi * std::sqrt(g / length) * h;
        }
    }
    const bool driven = std::find(driven_.begin(), driven_.end(), std::uint8_t{1}) != driven_.end();
    if (model_.transmissions.empty() && !driven) {
        return;
    }
    const Eigen::MatrixXd& inertia = entry_mass(*entry);
    if (!scheme_llt_.has_value() || !detail::bitwise_equal(inertia, scheme_mass_)) {
        scheme_mass_.resize(0, 0);
        scheme_llt_.emplace(inertia);
        scheme_mass_ = inertia;
    }
    const Eigen::LLT<Eigen::MatrixXd>& mass = *scheme_llt_;
    for (Eigen::Index i = 0; i < count(model_.bodies.size()) && driven; ++i) {
        JointOutput& joint = at(outputs_.joints, i);
        const Eigen::Index ov = at(v_offset_, i);
        const Eigen::Index dofs = joint.generalized_force.size();
        for (Eigen::Index k = 0; k < dofs; ++k) {
            if (at(driven_, ov + k) == 0) {
                continue;
            }
            if (joint.scheme_decay.size() == 0) {
                joint.scheme_decay = Eigen::VectorXd::Zero(dofs);
            }
            const double omega_squared = drive_omega_squared(i, ov + k, after, inertia, mass);
            if (omega_squared > 0.0) {
                joint.scheme_decay[k] = std::numbers::pi * std::sqrt(omega_squared) * h;
            }
        }
    }
    for (Eigen::Index i = 0; i < count(model_.transmissions.size()); ++i) {
        const Transmission& t = at(model_.transmissions, i);
        const TransmissionCoupling c = coupling(i, after.q, after.v);
        if (!c.output.in_contact) {
            continue;
        }
        Eigen::VectorXd a = Eigen::VectorXd::Zero(nv_);
        Eigen::VectorXd b = Eigen::VectorXd::Zero(nv_);
        a[at(v_offset_, t.input_body)] = c.stiffness_gain;
        a[at(v_offset_, t.output_body)] = -1.0;
        b[at(v_offset_, t.input_body)] = c.n_eff;
        b[at(v_offset_, t.output_body)] = -1.0;
        const double omega_squared = t.stiffness * b.dot(mass.solve(a));
        if (omega_squared > 0.0) {
            at(outputs_.transmissions, i).scheme_decay = std::numbers::pi * std::sqrt(omega_squared) * h;
        }
    }
}

std::vector<RopeOutput> MultibodyProvider::rope_states(const Eigen::VectorXd& q, const Eigen::VectorXd& v) const {
    if (q.size() != nq_ || v.size() != nv_) {
        throw InvalidModelError(0.0, "rope state needs q and v of the model's sizes");
    }
    const std::shared_ptr<KinematicsEntry> entry = kinematics_entry(q, v, false);
    const Kinematics& kin = *entry->kin;
    std::vector<RopeOutput> out;
    for (Eigen::Index r = 0; r < count(model_.ropes.size()); ++r) {
        RopeOutput rope;
        for (const RopeSegment& seg : rope_segments(rope_points(kin, r, false), r)) {
            rope.tension.push_back(seg.tension);
            rope.max_tension = std::max(rope.max_tension, seg.tension);
        }
        rope.load_end_tension = rope.tension.back();
        rope.attached = at(rope_attached_, r) != 0;
        rope.rest_length = at(rope_rest_, r);
        out.push_back(rope);
    }
    return out;
}

void MultibodyProvider::set_spring_offset(Eigen::Index member, Eigen::Index node, double offset) {
    if (member < 0 || member >= count(model_.members.size())) {
        throw InvalidModelError(0.0, "spring offset on a missing member");
    }
    const std::vector<Eigen::Index> nodes = member_nodes(at(model_.members, member));
    if (node < 0 || node >= count(nodes.size())) {
        throw InvalidModelError(0.0, "spring offset on a missing node");
    }
    if (!std::isfinite(offset)) {
        throw InvalidModelError(0.0, "spring offset is not finite");
    }
    const Eigen::Index body = at(nodes, node);
    const Joint& joint = at(model_.bodies, body).joint;
    double built = 0.0;
    if (joint.rest.size() > 0) {
        built = joint.rest[0];
    }
    rest_[at(v_offset_, body)] = built + offset;
    pending_events_.push_back(change_event(ModelChange::SpringOffset, member, node, offset, outputs_.time));
}

void MultibodyProvider::set_spring_stiffness(Eigen::Index member, Eigen::Index node, double stiffness) {
    if (member < 0 || member >= count(model_.members.size())) {
        throw InvalidModelError(0.0, "spring stiffness on a missing member");
    }
    const std::vector<Eigen::Index> nodes = member_nodes(at(model_.members, member));
    if (node < 0 || node >= count(nodes.size())) {
        throw InvalidModelError(0.0, "spring stiffness on a missing node");
    }
    if (!std::isfinite(stiffness) || stiffness < 0.0) {
        throw InvalidModelError(0.0, "spring stiffness must be finite and not negative");
    }
    stiffness_[at(v_offset_, at(nodes, node))] = stiffness;
    at(sprung_, at(nodes, node)) = 1;
    pending_events_.push_back(change_event(ModelChange::SpringStiffness, member, node, stiffness, outputs_.time));
}

void MultibodyProvider::check_constraint_change(Eigen::Index constraint) const {
    if (constraint < 0 || constraint >= count(model_.constraints.size())) {
        throw InvalidModelError(0.0, "change on a missing constraint");
    }
    if (at(constraint_enabled_, constraint) == 0) {
        throw InvalidModelError(0.0, "constraint " + std::to_string(constraint) + " is already disabled");
    }
}

void MultibodyProvider::disable_constraint(Eigen::Index constraint) {
    check_constraint_change(constraint);
    at(constraint_enabled_, constraint) = 0;
    kinematics_memo_.entries.clear();
    pending_events_.push_back(change_event(ModelChange::ConstraintDisabled, constraint, -1, 0.0, outputs_.time));
}

void MultibodyProvider::release_load(Eigen::Index constraint) {
    pending_events_.push_back(release_load(LoadSource::Constraint, constraint, outputs_.time));
}

void MultibodyProvider::release_rope(Eigen::Index rope) {
    pending_events_.push_back(release_load(LoadSource::Rope, rope, outputs_.time));
}

// The one load-release path (ENG-034, ENG-035): a constraint holding the load is disabled, a rope's to_body end
// removed, or a payload's weld released (index: the carrier it left).
ModelChangeEvent MultibodyProvider::release_load(LoadSource source, Eigen::Index target, double time) {
    Eigen::Index index = -1;
    if (source == LoadSource::Constraint) {
        check_constraint_change(target);
        at(constraint_enabled_, target) = 0;
        kinematics_memo_.entries.clear();
    } else if (source == LoadSource::Payload) {
        index = release_payload(target);
    } else {
        if (target < 0 || target >= count(model_.ropes.size())) {
            throw InvalidModelError(0.0, "release of a missing rope");
        }
        if (at(rope_attached_, target) == 0) {
            throw InvalidModelError(0.0, "rope " + std::to_string(target) + " is already released");
        }
        at(rope_attached_, target) = 0;
    }
    ModelChangeEvent event;
    event.kind = ModelChange::LoadReleased;
    event.target = target;
    event.index = index;
    event.source = source;
    event.time = time;
    return event;
}

bool MultibodyProvider::constraint_enabled(Eigen::Index constraint) const {
    if (constraint < 0 || constraint >= count(model_.constraints.size())) {
        throw InvalidModelError(0.0, "query of a missing constraint");
    }
    return at(constraint_enabled_, constraint) != 0;
}

bool MultibodyProvider::rope_attached(Eigen::Index rope) const {
    if (rope < 0 || rope >= count(model_.ropes.size())) {
        throw InvalidModelError(0.0, "query of a missing rope");
    }
    return at(rope_attached_, rope) != 0;
}

void MultibodyProvider::set_rope_rest_length(Eigen::Index rope, double length) {
    if (rope < 0 || rope >= count(model_.ropes.size())) {
        throw InvalidModelError(0.0, "rest length on a missing rope");
    }
    Rope changed = at(model_.ropes, rope);
    changed.rest_length = length;
    validate_rope_parameters(changed, rope);
    at(rope_rest_, rope) = length;
}

// ===== Air drag ==========================================================

// ENG-053; the law, the frozen-magnitude form and the rope lumping are derived in drag.hpp.
void MultibodyProvider::validate_drag_model() const {
    const double rho = model_.air_density;
    if (!std::isfinite(rho) || rho < 0.0) {
        throw InvalidModelError(0.0, "air density must be finite and not negative (ENG-053)");
    }
    if (!model_.wind.allFinite()) {
        throw InvalidModelError(0.0, "wind is not finite");
    }
    for (Eigen::Index i = 0; i < count(model_.bodies.size()); ++i) {
        const Body& body = at(model_.bodies, i);
        validate_drag(body.drag, body_label(i) + body.name);
    }
    const std::vector<std::string> owners = drag_owners();
    if (!owners.empty() && !(rho > 0.0)) {
        throw InvalidModelError(0.0, owners.front() + " has drag data but the model states no air density (ENG-053)");
    }
}

std::vector<std::string> MultibodyProvider::drag_owners() const {
    std::vector<std::string> out;
    for (Eigen::Index i = 0; i < count(model_.bodies.size()); ++i) {
        if (at(model_.bodies, i).drag.shape != DragShape::None) {
            out.push_back(body_label(i) + at(model_.bodies, i).name);
        }
    }
    for (Eigen::Index r = 0; r < count(model_.ropes.size()); ++r) {
        if (at(model_.ropes, r).drag_coefficient > 0.0) {
            out.push_back("rope " + std::to_string(r));
        }
    }
    return out;
}

void MultibodyProvider::add_drag_terms(const Kinematics& kin, const Eigen::VectorXd& v, DynamicsTerms& terms) const {
    drag_cache_.clear();
    const double rho = model_.air_density;
    if (!(rho > 0.0)) {
        return;
    }
    const Eigen::Vector3d& wind = model_.wind;
    for (Eigen::Index i = 0; i < count(model_.bodies.size()); ++i) {
        const Body& body = at(model_.bodies, i);
        if (body.drag.shape == DragShape::None) {
            continue;
        }
        const Transform& x = at(kin.world, i);
        const Eigen::Vector3d point = world_point(x, body.com);
        DragRecord record;
        record.jacobian = point_jacobian(kin, i, point);
        record.rate = record.jacobian * v;
        record.law.wind = wind;
        const Eigen::Vector3d relative = record.law.relative(record.rate);
        const double speed = relative.norm();
        if (!(speed > 0.0)) {
            continue;
        }
        const Eigen::Vector3d direction = body.drag.orientation.conjugate() * (x.rotation * (relative / speed));
        record.law.coefficient = 0.5 * rho * body.drag.coefficient * projected_area(body.drag, direction) * speed;
        terms.force += record.law.generalized(record.jacobian, record.rate);
        terms.damping += record.law.damping(record.jacobian);
        record.points.emplace_back(i, point);
        drag_cache_.push_back(std::move(record));
    }
    const Eigen::Matrix3d identity = Eigen::Matrix3d::Identity();
    for (Eigen::Index r = 0; r < count(model_.ropes.size()); ++r) {
        const Rope& rope = at(model_.ropes, r);
        if (!(rope.drag_coefficient > 0.0)) {
            continue;
        }
        const std::vector<RopePoint> points = rope_points(kin, r, true);
        const double l = at(rope_rest_, r) / rope.segments;
        for (Eigen::Index s = 0; s < rope.segments; ++s) {
            if (s == rope.segments - 1 && at(rope_attached_, r) == 0) {
                continue;
            }
            const RopePoint& a = at(points, s);
            const RopePoint& b = at(points, s + 1);
            Eigen::Vector3d n = b.position - a.position;
            if (n.norm() > 0.0) {
                n.normalize();
            }
            DragRecord record;
            record.law.across = identity - (n * n.transpose());
            record.law.wind = wind;
            record.rate = 0.5 * (a.velocity + b.velocity);
            const double speed = record.law.relative(record.rate).norm();
            if (!(speed > 0.0)) {
                continue;
            }
            record.law.coefficient = 0.5 * rho * rope.drag_coefficient * rope.diameter * l * speed;
            record.jacobian = 0.5 * (a.jacobian + b.jacobian);
            terms.force += record.law.generalized(record.jacobian, record.rate);
            terms.damping += record.law.damping(record.jacobian);
            record.share = 0.5;
            for (const RopePoint* end : {&a, &b}) {
                if (end->body >= 0) {
                    record.points.emplace_back(end->body, end->position);
                }
            }
            drag_cache_.push_back(std::move(record));
        }
    }
}

// ===== Inputs and outputs ================================================

void MultibodyProvider::set_generalized_forces(const Eigen::VectorXd& tau) {
    if (tau.size() != nv_) {
        throw InvalidModelError(0.0, "generalized forces must have one entry per velocity coordinate");
    }
    if (!tau.allFinite()) {
        throw InvalidModelError(0.0, "generalized forces are not finite");
    }
    tau_ = tau;
}

void MultibodyProvider::apply_body_wrench(Eigen::Index body, const Eigen::Vector3d& torque,
                                          const Eigen::Vector3d& force) {
    if (body < 0 || body >= count(model_.bodies.size())) {
        throw InvalidModelError(0.0, "wrench applied to a missing body");
    }
    if (!torque.allFinite() || !force.allFinite()) {
        throw InvalidModelError(0.0, "applied wrench is not finite");
    }
    at(wrench_, body).head<3>() += torque;
    at(wrench_, body).tail<3>() += force;
}

void MultibodyProvider::clear_inputs() {
    tau_ = Eigen::VectorXd::Zero(nv_);
    wrench_.assign(model_.bodies.size(), Vector6d::Zero());
    shaft_torque_.assign(model_.transmissions.size(), 0.0);
}

Eigen::Index MultibodyProvider::drive_index(Eigen::Index joint, Eigen::Index dof) const {
    if (joint < 0 || joint >= count(model_.bodies.size())) {
        throw InvalidModelError(0.0, "joint drive on a missing joint " + std::to_string(joint));
    }
    const JointType type = at(model_.bodies, joint).joint.type;
    if (type != JointType::Revolute && type != JointType::Prismatic && type != JointType::Planar) {
        throw InvalidModelError(0.0, "joint drive on joint " + std::to_string(joint) +
                                         ": needs a Revolute, Prismatic or Planar joint");
    }
    if (dof < 0 || dof >= joint_velocities(type)) {
        throw InvalidModelError(0.0, "joint drive on joint " + std::to_string(joint) + ": no DOF " +
                                         std::to_string(dof));
    }
    return at(v_offset_, joint) + dof;
}

void MultibodyProvider::set_joint_drive(Eigen::Index joint, Eigen::Index dof, double rest, double stiffness,
                                        double damping) {
    const Eigen::Index k = drive_index(joint, dof);
    if (backlash_[k] > 0.0) {
        for (Eigen::Index i = 0; i < count(couplings_.size()); ++i) {
            if (at(couplings_, i).output_body == joint) {
                throw InvalidModelError(0.0, "joint drive on " + body_label(joint) + at(model_.bodies, joint).name +
                                                 ": the joint has a backlash and is the output of transmission " +
                                                 std::to_string(i) + ": " + two_holders);
            }
        }
    }
    if (!std::isfinite(rest)) {
        throw InvalidModelError(0.0, "joint drive on joint " + std::to_string(joint) + ": rest is not finite");
    }
    if (!std::isfinite(stiffness) || stiffness < 0.0 || !std::isfinite(damping) || damping < 0.0) {
        throw InvalidModelError(0.0, "joint drive on joint " + std::to_string(joint) +
                                         ": stiffness and damping must be finite and not negative");
    }
    drive_rest_[k] = rest;
    drive_stiffness_[k] = stiffness;
    drive_damping_[k] = damping;
    at(driven_, k) = 1;
}

void MultibodyProvider::clear_joint_drive(Eigen::Index joint, Eigen::Index dof) {
    const Eigen::Index k = drive_index(joint, dof);
    drive_rest_[k] = 0.0;
    drive_stiffness_[k] = 0.0;
    drive_damping_[k] = 0.0;
    at(driven_, k) = 0;
}

// ===== Joint backlash ====================================================

double MultibodyProvider::joint_backlash(Eigen::Index joint, Eigen::Index dof) const {
    return backlash_[drive_index(joint, dof)];
}

// The transmissions' dead bands with their output joint's backlash in series (joint_backlash.hpp, rule 1).
void MultibodyProvider::prepare_backlash() {
    couplings_ = model_.transmissions;
    if (backlash_dofs_.empty()) {
        return;
    }
    std::vector<Eigen::Index> holder(model_.bodies.size(), -1);
    for (Eigen::Index i = 0; i < count(couplings_.size()); ++i) {
        Transmission& t = at(couplings_, i);
        const double backlash = backlash_[at(v_offset_, t.output_body)];
        if (!(backlash > 0.0)) {
            continue;
        }
        const Eigen::Index first = at(holder, t.output_body);
        if (first >= 0) {
            throw InvalidModelError(0.0, body_label(t.output_body) +
                                             "joint backlash: the joint is the output of "
                                             "transmissions " +
                                             std::to_string(first) + " and " + std::to_string(i) + ": " + two_holders);
        }
        at(holder, t.output_body) = i;
        t.backlash += backlash;
        for (Eigen::Index j = 0; j < count(couplings_.size()); ++j) {
            if (at(couplings_, j).input_body == t.output_body) {
                throw InvalidModelError(0.0, body_label(t.output_body) + at(model_.bodies, t.output_body).name +
                                                 ": joint backlash: the joint is the output of transmission " +
                                                 std::to_string(i) + " and the shaft of transmission " +
                                                 std::to_string(j) + ", whose drive would hold it too: " + two_holders +
                                                 "; state the free play as transmission " + std::to_string(i) +
                                                 "'s backlash");
            }
        }
    }
}

double MultibodyProvider::joint_drive_force(Eigen::Index joint, Eigen::Index dof) const {
    return drive_applied_[drive_index(joint, dof)];
}

double MultibodyProvider::backlash_force(Eigen::Index dof, double q, double v) const {
    return drive_force(drive_rest_[dof] - q, v, drive_stiffness_[dof], drive_damping_[dof], backlash_[dof]);
}

// Model plus drive stiffness per DOF as it acts at (q, v): a drive inside its joint's dead band, or on a flank the
// body runs away from, holds nothing.
Eigen::VectorXd MultibodyProvider::acting_stiffness(const Eigen::VectorXd& q, const Eigen::VectorXd& v) const {
    Eigen::VectorXd total = stiffness_ + drive_stiffness_;
    for (const Eigen::Index d : backlash_dofs_) {
        if (at(driven_, d) == 0) {
            continue;
        }
        const DriveFlank flank = drive_flank(drive_rest_[d] - q[at(dof_position_, d)], backlash_[d]);
        const double force = flank_force(flank, v[d], drive_stiffness_[d], drive_damping_[d]);
        if (flank.side == 0.0 || flank.side * force < 0.0) {
            total[d] = stiffness_[d];
        }
    }
    return total;
}

// The flanks closed at the step's start, opened where they would already pull there: the first guess of the set the
// step settles on (joint_backlash.hpp, Default tier).
void MultibodyProvider::start_drive_cut(const State& before) {
    drive_applied_.setZero();
    drive_cut_.assign(static_cast<std::size_t>(nv_), 0);
    for (const Eigen::Index d : backlash_dofs_) {
        if (at(driven_, d) == 0) {
            continue;
        }
        const DriveFlank flank = drive_flank(drive_rest_[d] - before.q[at(dof_position_, d)], backlash_[d]);
        if (flank.side * flank_force(flank, before.v[d], drive_stiffness_[d], drive_damping_[d]) < 0.0) {
            at(drive_cut_, d) = 1;
        }
    }
}

// The set against the step's end: the first DOF whose flank pulls, or is open and would press, changes and the step is
// solved again (true). An agreeing set leaves the force each flank passed over the step, the spring at q + h v_end as
// the implicit solve has it. A force within 1e-10 of the terms it is the difference of is zero to the solve's round-off
// and changes no set: closed and opened again on it, the step would never settle.
bool MultibodyProvider::change_drive_cut(const State& before, const State& after, double h) {
    for (const Eigen::Index d : backlash_dofs_) {
        if (at(driven_, d) == 0) {
            continue;
        }
        const double lead = drive_rest_[d] - before.q[at(dof_position_, d)];
        DriveFlank flank = drive_flank(lead, backlash_[d]);
        if (flank.side == 0.0) {
            continue;
        }
        flank.depth -= h * flank.side * after.v[d];
        const double force = flank_force(flank, after.v[d], drive_stiffness_[d], drive_damping_[d]);
        const double zero = 1e-10 * ((drive_stiffness_[d] * std::abs(lead)) +
                                     (((h * drive_stiffness_[d]) + drive_damping_[d]) * std::abs(after.v[d])));
        std::uint8_t& cut = at(drive_cut_, d);
        drive_applied_[d] = 0.0;
        if (cut == 0 && flank.side * force < -zero) {
            cut = 1;
            return true;
        }
        if (cut != 0 && flank.side * force > zero) {
            cut = 0;
            return true;
        }
        if (cut == 0) {
            drive_applied_[d] = force;
        }
    }
    return false;
}

void MultibodyProvider::set_shaft_torque(Eigen::Index transmission, double torque) {
    if (transmission < 0 || transmission >= count(model_.transmissions.size())) {
        throw InvalidModelError(0.0, "shaft torque applied to a missing transmission");
    }
    if (!std::isfinite(torque)) {
        throw InvalidModelError(0.0, "shaft torque is not finite");
    }
    at(shaft_torque_, transmission) = torque;
}

void MultibodyProvider::set_slip(Eigen::Index transmission, double slip) {
    if (transmission < 0 || transmission >= count(model_.transmissions.size())) {
        throw InvalidModelError(0.0, "slip set on a missing transmission");
    }
    Transmission changed = at(model_.transmissions, transmission);
    changed.slip = slip;
    validate_transmission_parameters(changed, transmission);
    at(slip_, transmission) = slip;
}

double MultibodyProvider::slip(Eigen::Index transmission) const {
    if (transmission < 0 || transmission >= count(model_.transmissions.size())) {
        throw InvalidModelError(0.0, "slip read from a missing transmission");
    }
    return at(slip_, transmission);
}

std::vector<TransmissionOutput> MultibodyProvider::transmission_states(const Eigen::VectorXd& q,
                                                                       const Eigen::VectorXd& v) const {
    if (q.size() != nq_ || v.size() != nv_) {
        throw InvalidModelError(0.0, "transmission state needs q and v of the model's sizes");
    }
    std::vector<TransmissionOutput> out;
    for (Eigen::Index i = 0; i < count(model_.transmissions.size()); ++i) {
        TransmissionOutput published = coupling(i, q, v).output;
        published.shaft_load_torque = -published.shaft_load_torque;
        out.push_back(published);
    }
    return out;
}

std::vector<BodyOutput> MultibodyProvider::body_states(const Eigen::VectorXd& q, const Eigen::VectorXd& v) const {
    const std::shared_ptr<KinematicsEntry> entry = kinematics_entry(q, v, false);
    const Kinematics& kin = *entry->kin;
    std::vector<BodyOutput> out;
    for (Eigen::Index i = 0; i < count(model_.bodies.size()); ++i) {
        const Transform& x = at(kin.world, i);
        BodyOutput body;
        body.position = x.translation;
        body.orientation = Eigen::Quaterniond(Eigen::Matrix3d(x.rotation.transpose())).normalized();
        body.spatial_velocity = x.inverse_motion(at(kin.velocity, i));
        body.origin_velocity = x.rotation.transpose() * at(kin.velocity, i).tail<3>();
        out.push_back(body);
    }
    return out;
}

StepHealth MultibodyProvider::step(Integrator& integrator, State& state) {
    const State before = state;
    StepHealth health;
    int passes = 0;
    const Eigen::Index transmissions = count(model_.transmissions.size());
    const double h = integrator.config().h;
    loss_torque_.assign(model_.transmissions.size(), LossTorque{});
    std::vector<std::uint8_t> efficiency_damped(model_.transmissions.size(), 0);
    std::vector<double> start_lossless(model_.transmissions.size(), 0.0);
    int restarts = 0;
    const bool backward_euler = integrator.config().scheme == IntegratorScheme::BackwardEuler;
    const bool cuts = !backlash_dofs_.empty() && backward_euler;
    // The rope's taut set settles within each solve of the step (rope.hpp); the efficiency re-solve (ENG-056,
    // transmission.hpp (iv)) is one more such solve, from the same start, with the set the first one settled on.
    const auto settle = [&]() {
        int count_passes = 0;
        int returned_solves = 0;
        bool settled = false;
        std::vector<RopeFlags> solved_with;
        while (!settled) {
            state = before;
            health = integrator.step(*this, state);
            restarts += health.scheme_restarts;
            health.scheme_restarts = restarts;
            ++count_passes;
            RopeFlags next = rope_next_set(before, state, h);
            settled = next == rope_set_;
            if (rope_returns_ > 0) {
                ++returned_solves;
            }
            if (!settled) {
                solved_with.push_back(rope_set_);
                const auto back = std::find(solved_with.cbegin(), solved_with.cend(), next);
                if (back != solved_with.cend()) {
                    const bool changed = rope_set_returned(back, solved_with.cend());
                    next = rope_next_set(before, state, h);
                    settled = next == rope_set_ && !changed;
                    solved_with.clear();
                    if (!changed) {
                        solved_with.push_back(rope_set_);
                    }
                }
            }
            if (!settled && rope_returns_ == 0 && count_passes >= config_.iteration_cap) {
                throw SolverNonConvergenceError(before.t, "rope segments' taut set did not settle within " +
                                                              std::to_string(config_.iteration_cap) + " passes");
            }
            if (!settled && returned_solves >= config_.rope_return_cap) {
                throw SolverNonConvergenceError(
                    before.t, "the taut set of" + judged_segments() + " came back and did not settle in " +
                                  std::to_string(config_.rope_return_cap) +
                                  " more solves (rope return cap); run it at a smaller physics step (more substeps)");
            }
            rope_set_ = std::move(next);
        }
        return count_passes;
    };
    // The drives' flanks settle around it (joint_backlash.hpp, Default tier): no solve more than settle()'s without
    // one that changes.
    const auto solve = [&]() {
        int count_passes = settle();
        int changes = 0;
        while (cuts && change_drive_cut(before, state, h)) {
            ++changes;
            if (changes >= config_.iteration_cap) {
                throw SolverNonConvergenceError(before.t, "joint drives' flanks did not settle within " +
                                                              std::to_string(config_.iteration_cap) + " passes");
            }
            count_passes += settle();
        }
        return count_passes;
    };
    try {
        if (!backlash_dofs_.empty()) {
            start_drive_cut(before);
            drive_cut_active_ = cuts;
        }
        prepare_carried(before, h);
        carried_momentum_active_ = config_.carried_momentum && config_.carried_added_mass && carried_has_previous_;
        carried_step_ = h;
        for (Eigen::Index i = 0; i < transmissions; ++i) {
            const TransmissionCoupling start = coupling(i, before.q, before.v);
            if (start.output.in_contact && start.shaft_damping > 0.0) {
                at(efficiency_damped, i) = 1;
            }
            at(start_lossless, i) = -start.n * start.output.force;
        }
        rope_set_ = rope_length_set(before.q, before.v);
        rope_judged_.clear();
        rope_returns_ = 0;
        rope_set_active_ = true;
        passes = solve();
        bool resolve = false;
        for (Eigen::Index i = 0; i < transmissions; ++i) {
            if (at(efficiency_damped, i) == 0) {
                continue;
            }
            const Transmission& t = at(model_.transmissions, i);
            const Eigen::Index in_v = at(v_offset_, t.input_body);
            const double end_rate = state.v[in_v];
            const double ratio =
                std::abs(end_rate) / std::max(std::abs(before.v[in_v]), config_.friction_slip_threshold);
            if (std::abs(end_rate) < config_.friction_slip_threshold ||
                std::abs(ratio - 1.0) <= efficiency_ratio_band) {
                continue;
            }
            double sign = 1.0;
            if (end_rate < 0.0) {
                sign = -1.0;
            }
            const double loss = efficiency_loss(t, at(start_lossless, i), sign);
            if (loss > 0.0) {
                at(loss_torque_, i) = LossTorque{true, sign, loss};
                resolve = true;
            }
        }
        if (resolve) {
            passes += solve();
            health.efficiency_resolves = 1;
        }
        rope_work_.clear();
        if (backward_euler) {
            weigh_ropes(before, state, h);
        }
    } catch (...) {
        state = before;
        carried_momentum_active_ = false;
        rope_set_active_ = false;
        drive_cut_active_ = false;
        loss_torque_.assign(model_.transmissions.size(), LossTorque{});
        clear_inputs();
        throw;
    }
    drive_cut_active_ = false;
    std::vector<double> realised(model_.transmissions.size(), 1.0);
    for (Eigen::Index r = 0; r < count(loss_impulse_.size()); ++r) {
        const LossRow& row = at(loss_rows_, r);
        at(realised, row.transmission) = 1.0 - at(loss_impulse_, r) / (row.loss * h);
    }
    for (Eigen::Index i = 0; i < transmissions; ++i) {
        const Transmission& t = at(model_.transmissions, i);
        const Eigen::Index in_q = at(q_offset_, t.input_body);
        at(slip_offset_, i) += at(slip_, i) * output_per_input(t) * (state.q[in_q] - before.q[in_q]);
    }
    ForceReading reading = ForceReading::AtStart;
    if (backward_euler) {
        reading = ForceReading::AsApplied;
    }
    record_outputs(before, state, h, reading);
    outputs_.transmissions = transmission_states(state.q, state.v);
    for (Eigen::Index i = 0; i < transmissions; ++i) {
        if (at(loss_torque_, i).active) {
            TransmissionOutput& out = at(outputs_.transmissions, i);
            out.efficiency_damping_ratio = at(realised, i);
            const LossTorque& loss = at(loss_torque_, i);
            const double start_force = at(start_lossless, i) / -output_per_input(at(model_.transmissions, i));
            const double rate = std::abs(state.v[at(v_offset_, at(model_.transmissions, i).input_body)]);
            out.efficiency_loss_energy = at(realised, i) * loss.loss * h * rate;
            const Transmission& t = at(model_.transmissions, i);
            const double change = std::abs(out.force - start_force);
            const double widest = std::max(1.0 / t.efficiency - 1.0, 1.0 - t.back_efficiency);
            const double n = std::abs(output_per_input(t));
            if (at(realised, i) <= 0.0) {
                out.efficiency_loss_error = widest * n * (std::abs(start_force) + change) * rate * h;
            } else if (out.force * start_force < 0.0) {
                out.efficiency_loss_error = widest * n * change * rate * h;
            } else {
                out.efficiency_loss_error = loss.loss * change / std::abs(start_force) * rate * h;
            }
            continue;
        }
        if (at(efficiency_damped, i) == 0) {
            continue;
        }
        const Eigen::Index in_v = at(v_offset_, at(model_.transmissions, i).input_body);
        const double start_rate = std::max(std::abs(before.v[in_v]), config_.friction_slip_threshold);
        at(outputs_.transmissions, i).efficiency_damping_ratio = std::abs(state.v[in_v]) / start_rate;
    }
    loss_torque_.assign(model_.transmissions.size(), LossTorque{});
    for (Eigen::Index r = 0; r < count(lock_impulse_.size()); ++r) {
        const LockRow& row = at(lock_rows_, r);
        at(outputs_.transmissions, row.transmission).lock_torque = row.sign * at(lock_impulse_, r) / h;
    }
    record_members_and_ropes(before, state, h);
    rope_set_active_ = false;
    outputs_.rope_passes = passes;
    ++step_index_;
    carried_momentum_active_ = false;
    for (Eigen::Index i = 0; i < count(carried_.size()); ++i) {
        at(carried_load_, i) = -at(outputs_.joints, at(carried_, i).body).reaction_wrench;
    }
    if (!carried_.empty()) {
        carried_previous_position_ = carried_start_position_;
        carried_has_previous_ = true;
    }
    clear_inputs();
    return health;
}

void MultibodyProvider::record_step_forces(const Kinematics& kin, const SolvedStep* solved,
                                           std::vector<Vector6d>& external) {
    outputs_.contacts.clear();
    for (const ContactRecord& c : contact_cache_) {
        ContactOutput out = c.output;
        if (solved != nullptr && c.law.active) {
            out.force = -c.law.applied(c.rate, c.jacobian * solved->v, solved->h);
        }
        if (out.body_a >= 0) {
            at(external, out.body_a) +=
                to_body(at(kin.world, out.body_a), out.point, Eigen::Vector3d::Zero(), out.force);
        }
        if (out.body_b >= 0) {
            at(external, out.body_b) +=
                to_body(at(kin.world, out.body_b), out.point, Eigen::Vector3d::Zero(), -out.force);
        }
        outputs_.contacts.push_back(out);
    }
    for (const DragRecord& d : drag_cache_) {
        Eigen::Vector3d rate = d.rate;
        if (solved != nullptr) {
            rate = d.jacobian * solved->v;
        }
        const Eigen::Vector3d force = d.share * d.law.at(rate);
        for (const auto& [body, point] : d.points) {
            at(external, body) += to_body(at(kin.world, body), point, Eigen::Vector3d::Zero(), force);
        }
    }
    outputs_.payloads.clear();
    for (const WeldRecord& p : weld_cache_) {
        PayloadOutput out = p.output;
        Vector6d w = p.law.start;
        if (solved != nullptr && out.attached) {
            w = p.law.applied(p.rate, p.jacobian * solved->v, solved->h);
            out.force = w.tail<3>();
        }
        at(external, out.body) += to_body(at(kin.world, out.body), p.point, w.head<3>(), w.tail<3>());
        if (out.carrier >= 0) {
            at(external, out.carrier) += to_body(at(kin.world, out.carrier), p.point, -w.head<3>(), -w.tail<3>());
        }
        outputs_.payloads.push_back(out);
    }
}

Eigen::VectorXd MultibodyProvider::solved_velocity(const State& after) const {
    if (free_split_ && free_carry_.size() == nv_) {
        return after.v - free_carry_;
    }
    return after.v;
}

void MultibodyProvider::record_outputs(const State& before, const State& after, double h, ForceReading reading) {
    const std::shared_ptr<KinematicsEntry> entry = kinematics_entry(before.q, before.v, false);
    const Kinematics& kin = *entry->kin;
    const Eigen::VectorXd solved = solved_velocity(after);
    const SolvedStep step{before.q, solved, h};
    const SolvedStep* applied = nullptr;
    if (reading == ForceReading::AsApplied) {
        applied = &step;
    }
    std::vector<Vector6d> external = applied_body_wrenches(kin, applied);
    rope_pulls_ = rope_pulls(kin, applied);
    outputs_.constraints.clear();
    const std::vector<ConstraintRows>& rows = entry_rows(*entry);
    for (Eigen::Index c = 0; c < count(rows.size()); ++c) {
        const LoopConstraint& lc = at(model_.constraints, c);
        const ConstraintRows& r = at(rows, c);
        ConstraintOutput out;
        out.impulse = Eigen::VectorXd::Zero(r.jacobian.rows());
        if (c < count(impulse_.size())) {
            out.impulse = at(impulse_, c);
        }
        out.force = out.impulse / h;
        if (c < count(error_.size())) {
            out.translational_error = at(error_, c).translational;
            out.rotational_error = at(error_, c).rotational;
        }
        const Eigen::Vector3d force = out.force.head<3>();
        Eigen::Vector3d torque = Eigen::Vector3d::Zero();
        for (std::size_t k = 0; k < r.torque_axes.size(); ++k) {
            torque += out.force[static_cast<Eigen::Index>(3 + k)] * r.torque_axes[k];
        }
        out.torque = torque;
        at(external, lc.body_a) += to_body(at(kin.world, lc.body_a), r.point_a, torque, force);
        at(external, lc.body_b) += to_body(at(kin.world, lc.body_b), r.point_b, -torque, -force);
        outputs_.constraints.push_back(out);
    }
    record_step_forces(kin, applied, external);
    Vector6d base = Vector6d::Zero();
    base.tail<3>() = -model_.gravity;
    const Eigen::VectorXd qdd = (solved - before.v) / h;
    add_carried_inertia_wrenches(kin, qdd, before.v, h, external);
    std::vector<Vector6d> forces;
    static_cast<void>(inverse_dynamics(kin, qdd, base, external, true, forces));
    if (free_split_) {
        for (const FreeTransport& record : free_transport_) {
            at(forces, record.body) -= record.force;
        }
    }
    outputs_.joints.clear();
    for (Eigen::Index i = 0; i < count(model_.bodies.size()); ++i) {
        const Transform& x = at(kin.world, i);
        JointOutput joint;
        joint.generalized_force = at(kin.subspace, i).transpose() * at(forces, i);
        joint.reaction_wrench.head<3>() = x.rotation.transpose() * at(forces, i).head<3>();
        joint.reaction_wrench.tail<3>() = x.rotation.transpose() * at(forces, i).tail<3>();
        const Eigen::Index ov = at(v_offset_, i);
        const Eigen::Index dofs = joint.generalized_force.size();
        joint.limit_force = Eigen::VectorXd::Zero(dofs);
        joint.limit_overshoot = limit_overshoot_.segment(ov, dofs);
        joint.friction_creep = Eigen::VectorXd::Zero(dofs);
        for (Eigen::Index k = 0; k < dofs; ++k) {
            if (friction_[ov + k] > 0.0 && std::abs(before.v[ov + k]) < config_.friction_slip_threshold) {
                joint.friction_creep[k] = std::abs(after.v[ov + k]);
            }
        }
        outputs_.joints.push_back(joint);
    }
    for (Eigen::Index r = 0; r < count(limit_impulse_.size()); ++r) {
        const LimitRow& row = at(limits_, r);
        at(outputs_.joints, row.body).limit_force[0] += row.sign * at(limit_impulse_, r) / h;
    }
    outputs_.bodies = body_states(after.q, after.v);
    outputs_.time = after.t;
}

const MultibodyOutputs& MultibodyProvider::outputs() const noexcept { return outputs_; }

void MultibodyProvider::set_contact_model(ContactModel contacts) {
    validate_contact_model(contacts, count(model_.bodies.size()));
    std::vector<Shape> shapes;
    for (Eigen::Index i = 0; i < count(contacts.geometries.size()); ++i) {
        shapes.push_back(to_shape(at(contacts.geometries, i), i));
    }
    contact_model_ = std::move(contacts);
    contact_shapes_ = std::move(shapes);
}

const ContactModel& MultibodyProvider::contact_model() const noexcept { return contact_model_; }

std::vector<ContactOutput> MultibodyProvider::contacts(const Eigen::VectorXd& q, const Eigen::VectorXd& v) const {
    if (q.size() != nq_ || v.size() != nv_) {
        throw InvalidModelError(0.0, "contacts need q and v of the model's sizes");
    }
    DynamicsTerms scratch;
    scratch.force = Eigen::VectorXd::Zero(nv_);
    scratch.stiffness = Eigen::MatrixXd::Zero(nv_, nv_);
    scratch.damping = Eigen::MatrixXd::Zero(nv_, nv_);
    std::vector<ContactOutput> out;
    for (const ContactRecord& record : add_contact_terms(kinematics(q, v), v, scratch)) {
        out.push_back(record.output);
    }
    return out;
}

void MultibodyProvider::set_body_mass(Eigen::Index body, double mass) {
    if (body < 0 || body >= count(model_.bodies.size())) {
        throw InvalidModelError(0.0, "mass set on a missing body");
    }
    if (!std::isfinite(mass) || !(mass > 0.0)) {
        throw InvalidModelError(0.0, body_label(body) + "mass must be finite and > 0");
    }
    // A rope end keeps its lumped half-segment share (ADR 0016): the payload's own mass changes, the share stays.
    double rope_share = 0.0;
    for (const Rope& rope : model_.ropes) {
        const double share = 0.5 * rope.mass_per_length * rope.rest_length / rope.segments;
        if (rope.to_body == body) {
            rope_share += share;
        }
        if (rope.from_body == body) {
            rope_share += share;
        }
    }
    Body& b = at(model_.bodies, body);
    const double total = mass + rope_share;
    b.inertia *= total / b.mass;
    b.mass = total;
    at(inertia_, body) = spatial::inertia(b.mass, b.com, b.inertia);
    kinematics_memo_.entries.clear();
    pending_events_.push_back({ModelChange::PayloadMass, body, -1, mass, 0.0, outputs_.time});
}

namespace {

bool symmetric_tensor(const Eigen::Matrix3d& m) {
    return m.allFinite() && (m - m.transpose()).cwiseAbs().maxCoeff() <= 1e-12 * std::max(1.0, m.cwiseAbs().maxCoeff());
}

void check_gains(const WeldGains& gains) {
    if (!std::isfinite(gains.stiffness) || !(gains.stiffness > 0.0) || !std::isfinite(gains.damping) ||
        !(gains.damping >= 0.0)) {
        throw InvalidModelError(0.0, "weld gains need finite stiffness > 0 and damping >= 0");
    }
    if (!symmetric_tensor(gains.rotational_stiffness) || !symmetric_tensor(gains.rotational_damping)) {
        throw InvalidModelError(0.0, "weld gains need finite symmetric rotational tensors");
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> k(gains.rotational_stiffness, Eigen::EigenvaluesOnly);
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> c(gains.rotational_damping, Eigen::EigenvaluesOnly);
    if (!(k.eigenvalues().minCoeff() > 0.0) || !(c.eigenvalues().minCoeff() >= 0.0)) {
        throw InvalidModelError(0.0,
                                "weld gains need a positive definite rotational stiffness and a positive "
                                "semidefinite rotational damping");
    }
}

}  // namespace

void MultibodyProvider::set_attachment(Eigen::Index body, Eigen::Index carrier, bool attached,
                                       const Eigen::VectorXd& q, double frequency) {
    const Eigen::Index n = count(model_.bodies.size());
    if (body < 0 || body >= n || carrier < -1 || carrier >= n || carrier == body) {
        throw InvalidModelError(0.0, "attachment needs a payload body and a different carrier body or the world");
    }
    if (q.size() != nq_ || !q.allFinite()) {
        throw InvalidModelError(0.0, "attachment needs finite q of the model's size");
    }
    if (!std::isfinite(frequency) || !(frequency > 0.0)) {
        throw InvalidModelError(0.0, "attachment frequency must be finite and > 0");
    }
    if (!attached) {
        for (const WeldAttachment& existing : attachments_) {
            if (existing.body == body && existing.attached && existing.carrier != carrier) {
                throw InvalidModelError(0.0, body_label(body) + "is welded to carrier " +
                                                 std::to_string(existing.carrier) + ", not " + std::to_string(carrier));
            }
        }
        pending_events_.push_back(release_load(LoadSource::Payload, body, outputs_.time));
        return;
    }
    WeldAttachment a;
    a.body = body;
    a.carrier = carrier;
    a.attached = true;
    a.frequency = frequency;
    const Kinematics kin = kinematics(q, Eigen::VectorXd::Zero(nv_));
    const Transform& xp = at(kin.world, body);
    Eigen::Matrix3d rc = Eigen::Matrix3d::Identity();
    Eigen::Vector3d pc = Eigen::Vector3d::Zero();
    if (carrier >= 0) {
        rc = at(kin.world, carrier).rotation.transpose();
        pc = at(kin.world, carrier).translation;
    }
    a.position = rc.transpose() * (world_point(xp, at(model_.bodies, body).com) - pc);
    a.rotation = rc.transpose() * xp.rotation.transpose();
    pending_events_.push_back({ModelChange::PayloadAttached, body, carrier, 0.0, 0.0, outputs_.time});
    for (WeldAttachment& existing : attachments_) {
        if (existing.body == body) {
            existing = a;
            return;
        }
    }
    attachments_.push_back(a);
}

void MultibodyProvider::set_weld_gains(Eigen::Index body, const WeldGains& gains) {
    check_gains(gains);
    for (WeldAttachment& existing : attachments_) {
        if (existing.body == body && existing.attached) {
            existing.gains = gains;
            return;
        }
    }
    throw InvalidModelError(0.0, body_label(body) + "has no held weld to give gains");
}

const std::vector<WeldAttachment>& MultibodyProvider::attachments() const noexcept { return attachments_; }

Eigen::Index MultibodyProvider::release_payload(Eigen::Index body) {
    for (WeldAttachment& existing : attachments_) {
        if (existing.body == body && existing.attached) {
            existing.attached = false;
            return existing.carrier;
        }
    }
    throw InvalidModelError(0.0, body_label(body) + "has no weld to release");
}


// ===== Second-order tier hooks ===========================================

// The tier's predictor evaluation (ADR 0017, Smooth solve): the caches the step's outputs read (contacts, payloads,
// welds, lock and stop rows) stay as the start-of-step evaluate left them. A slipping transmission's offset is the
// default tier's end-of-step update read at q, s_n + sigma n (theta - theta_n) (brief M4-E12b2 Part C): K's b =
// [n_eff, -1] linearises the force about that offset; frozen at s_n the stretch at q_p would take the shaft's whole n
// (on E10's slip-1 fixture a force change of k n h omega, 2 N per rad/s against its 10 N).
void MultibodyProvider::evaluate_forces(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                        DynamicsTerms& terms) const {
    tier_forces(t, q, v, terms, false);
}

// Brief M5-E17: the tangent of the smooth forces at (q, v) as evaluate_smooth forms it at the start (drag's law
// tangent, the carried joints' K and D), the start's rope classes kept (tier_rope_smooth_), every start record left as
// it was.
void MultibodyProvider::evaluate_tangent(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                         DynamicsTerms& terms) const {
    tier_forces(t, q, v, terms, true);
}

void MultibodyProvider::tier_forces(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v, DynamicsTerms& terms,
                                    bool tangent) const {
    const std::vector<double> offsets = slip_offset_;
    if (tier_step_q_.size() == q.size()) {
        for (Eigen::Index i = 0; i < count(model_.transmissions.size()); ++i) {
            const Transmission& transmission = at(model_.transmissions, i);
            const Eigen::Index in_q = at(q_offset_, transmission.input_body);
            at(slip_offset_, i) +=
                at(slip_, i) * output_per_input(transmission) * (q[in_q] - tier_step_q_[in_q]);
        }
    }
    std::vector<ContactRecord> contacts = std::move(contact_cache_);
    std::vector<WeldRecord> welds = std::move(weld_cache_);
    std::vector<LockRow> locks = lock_rows_;
    std::vector<LossRow> losses = loss_rows_;
    std::vector<DragRecord> drags = std::move(drag_cache_);
    tier_smooth_ = true;
    try {
        tier_evaluate(t, q, v, terms);
    } catch (...) {
        tier_smooth_ = false;
        slip_offset_ = offsets;
        drag_cache_ = std::move(drags);
        contact_cache_ = std::move(contacts);
        weld_cache_ = std::move(welds);
        lock_rows_ = std::move(locks);
        loss_rows_ = std::move(losses);
        throw;
    }
    tier_smooth_ = false;
    slip_offset_ = offsets;
    drag_cache_ = std::move(drags);
    contact_cache_ = std::move(contacts);
    weld_cache_ = std::move(welds);
    lock_rows_ = std::move(locks);
    loss_rows_ = std::move(losses);
    if (tangent) {
        add_drag_tangent(q, v, terms);
        add_carried_tier_terms(q, v, terms, true);
        return;
    }
    add_carried_tier_terms(q, v, terms, false);
    terms.stiffness.resize(0, 0);
    terms.damping.resize(0, 0);
}

// Rows that are identically zero (a point row normal to a planar mechanism, a disabled constraint) carry no
// multiplier and would only make the Schur complement singular, so they are left out.
void MultibodyProvider::bilateral_rows(double /*t*/, const Eigen::VectorXd& q, BilateralRows& rows) const {
    rows.keys.clear();
    const Eigen::Index constraints = count(model_.constraints.size());
    if (constraints == 0) {
        rows.jacobian.resize(0, nv_);
        rows.residual.resize(0);
        return;
    }
    const Kinematics kin = kinematics(q, Eigen::VectorXd::Zero(nv_));
    std::vector<ConstraintRows> all;
    Eigen::Index total = 0;
    for (Eigen::Index c = 0; c < constraints; ++c) {
        if (at(constraint_enabled_, c) == 0) {
            all.emplace_back();
            continue;
        }
        all.push_back(constraint_rows(kin, c));
        total += all.back().jacobian.rows();
    }
    rows.jacobian.resize(total, nv_);
    rows.residual.resize(total);
    Eigen::Index next = 0;
    for (Eigen::Index c = 0; c < constraints; ++c) {
        const ConstraintRows& r = at(all, c);
        for (Eigen::Index k = 0; k < r.jacobian.rows(); ++k) {
            if ((r.jacobian.row(k).array() == 0.0).all()) {
                continue;
            }
            rows.jacobian.row(next) = r.jacobian.row(k);
            rows.residual[next] = r.error.residual[k];
            rows.keys.push_back((16 * c) + k);
            ++next;
        }
    }
    rows.jacobian.conservativeResize(next, nv_);
    rows.residual.conservativeResize(next);
}

std::vector<std::string> MultibodyProvider::unilateral_elements() const {
    std::vector<std::string> out;
    for (const CarriedJoint& joint : carried_) {
        if (carried_parent_fixed(joint)) {
            continue;
        }
        out.push_back("carried joint of member " + std::to_string(joint.member) + " (" + body_label(joint.body) +
                      at(model_.bodies, joint.body).name +
                      "; its member's parent moves: the lagged load is not damped on the tier, round 5 ruling 67)");
    }
    for (Eigen::Index i = 0; i < count(couplings_.size()); ++i) {
        const Transmission& own = at(model_.transmissions, i);
        const Eigen::Index body = own.output_body;
        if (own.backlash > 0.0) {
            out.push_back("backlash of transmission " + std::to_string(i) + " (shaft " + body_label(own.input_body) +
                          at(model_.bodies, own.input_body).name + ", output " + body_label(body) +
                          at(model_.bodies, body).name +
                          "; its dead band is a smooth force on the tier and gains energy there, ENG-055)");
        }
        if (backlash_[at(v_offset_, body)] > 0.0) {
            out.push_back("joint backlash of " + body_label(body) + at(model_.bodies, body).name +
                          " (in series with transmission " + std::to_string(i) +
                          ", whose dead band is a smooth force on the tier and gains energy there, ENG-015)");
        }
    }
    return out;
}

// Brief M4-E12b2 Part D, the lag on the tier. The load applied in step n is the reaction recorded by step n - 1
// (member_loads.hpp, Timing); where the parent can move in the bending plane the lag feeds back through the modes, u''
// - r u''_{n-1} + omega^2 u = 0 (Stability), which to leading order in h is (1 - r) u'' + r h u''' + omega^2 u = 0,
// with u''' = -omega^2 u' / (1 - r) on the mode: a negative damping growing the mode by r x^2 / (2 (1 - r)^2) per
// step, x = omega h. Backward Euler's own loss, x^2 / (2 (1 - r)) per step at the mode's frequency, offsets it while
// r < 1/2, which the carried mass guarantees (the
// default tier's check); the tier has no first-order loss at low frequency (rho -> 1 as x -> 0), so any r > 0 grows
// there. A carried joint whose member's parent can move (any joint but Fixed up to the world) is therefore refused on
// the tier by name; on a parent fixed in space J_P = 0, r = 0, the pair is feed-forward (gravity, applied loads) and
// the check of prepare_carried has nothing to decide, as on the default tier.
bool MultibodyProvider::carried_parent_fixed(const CarriedJoint& joint) const {
    return fixed_to_world(at(model_.members, joint.member).parent);
}

bool MultibodyProvider::fixed_to_world(Eigen::Index body) const {
    while (body >= 0) {
        if (at(model_.bodies, body).joint.type != JointType::Fixed) {
            return false;
        }
        body = at(model_.bodies, body).parent;
    }
    return true;
}

void MultibodyProvider::record_multipliers(const BilateralRows& rows, const Eigen::VectorXd& lambda,
                                           double h) const {
    impulse_.clear();
    for (const LoopConstraint& c : model_.constraints) {
        Eigen::Index size = 3;
        if (c.type == ConstraintType::Hinge) {
            size = 5;
        }
        impulse_.emplace_back(Eigen::VectorXd::Zero(size));
    }
    for (std::size_t i = 0; i < rows.keys.size(); ++i) {
        const std::int64_t key = rows.keys[i];
        at(impulse_, key / 16)[key % 16] = -lambda[static_cast<Eigen::Index>(i)] * h;
    }
    limit_impulse_.assign(limits_.size(), 0.0);
    lock_impulse_.assign(lock_rows_.size(), 0.0);
    loss_impulse_.assign(loss_rows_.size(), 0.0);
}

namespace {

constexpr std::int64_t tier_limit_key = std::int64_t{1} << 40;
constexpr std::int64_t tier_lock_key = std::int64_t{2} << 40;
constexpr std::int64_t tier_friction_key = std::int64_t{3} << 40;
constexpr std::int64_t tier_contact_key = std::int64_t{4} << 40;
constexpr std::int64_t tier_drive_key = std::int64_t{5} << 40;
constexpr std::int64_t tier_loss_key = std::int64_t{6} << 40;

// Rows are written into storage sized for the step's largest count (reserve_rows) and trimmed once (trim_rows): no
// per-row reallocation.
void reserve_rows(UnilateralRows& rows, Eigen::Index capacity, Eigen::Index nv) {
    rows.jacobian.resize(capacity, nv);
    rows.compliance.resize(capacity);
    rows.target.resize(capacity);
    rows.spring_compliance.resize(capacity);
    rows.spring_target.resize(capacity);
    rows.exact_value.resize(capacity);
    rows.exact_rate.resize(capacity);
    rows.upper.resize(capacity);
    const auto n = static_cast<std::size_t>(capacity);
    rows.one_sided.reserve(n);
    rows.keys.reserve(n);
    rows.records.reserve(n);
    rows.exact_position.reserve(n);
    rows.exact_velocity.reserve(n);
    rows.names.reserve(n);
}

void trim_rows(UnilateralRows& rows) {
    const Eigen::Index m = rows.size();
    rows.jacobian.conservativeResize(m, rows.jacobian.cols());
    rows.compliance.conservativeResize(m);
    rows.target.conservativeResize(m);
    rows.spring_compliance.conservativeResize(m);
    rows.spring_target.conservativeResize(m);
    rows.exact_value.conservativeResize(m);
    rows.exact_rate.conservativeResize(m);
    rows.upper.conservativeResize(m);
}

void push_row(UnilateralRows& rows, const Eigen::RowVectorXd& row, double compliance, double target,
              double spring_compliance, double spring_target, bool one_sided, std::int64_t key, std::int64_t record,
              const std::string& name) {
    const Eigen::Index m = rows.size();
    rows.jacobian.row(m) = row;
    rows.compliance[m] = compliance;
    rows.target[m] = target;
    rows.spring_compliance[m] = spring_compliance;
    rows.spring_target[m] = spring_target;
    rows.one_sided.push_back(static_cast<std::uint8_t>(one_sided));
    rows.keys.push_back(key);
    rows.records.push_back(record);
    rows.exact_position.push_back(-1);
    rows.exact_value[m] = 0.0;
    rows.exact_velocity.push_back(-1);
    rows.exact_rate[m] = 0.0;
    rows.upper[m] = std::numeric_limits<double>::infinity();
    rows.names.push_back(name);
}

void set_exact(UnilateralRows& rows, Eigen::Index position, double value, Eigen::Index velocity, double rate) {
    const Eigen::Index m = rows.size() - 1;
    rows.exact_position.back() = position;
    rows.exact_value[m] = value;
    rows.exact_velocity.back() = velocity;
    rows.exact_rate[m] = rate;
}

// Two unit tangents completing n to a right-handed frame (n, t1, t2).
std::pair<Eigen::Vector3d, Eigen::Vector3d> tangents(const Eigen::Vector3d& n) {
    Eigen::Index axis = 0;
    n.cwiseAbs().minCoeff(&axis);
    const Eigen::Vector3d t1 = n.cross(Eigen::Vector3d::Unit(axis)).normalized();
    return {t1, n.cross(t1)};
}

}  // namespace

// A drive's two flanks on the second-order tier (ENG-015, ENG-055), as a contact normal's row without the geometry:
// on side s (row J = s e_d, u = s v) the start depth is d = s (rest - q_n) - b / 2, negative in the gap, and the end
// depth d - h u, so the force s F = K (d - h u) - D u >= 0 gives y = h s F, c = 1 / (h (h K + D)), target K d / (h K +
// D); y >= 0 is the max of the law (joint_backlash.hpp, 2). The damper whenever the step starts on the flank, K d < D u
// included: there the row cuts the pull, where a row with the spring alone pushed the body the damper holds back. A
// step that reaches the flank from the gap carries the spring alone. A row held through a cycle of the active set keeps
// the same law: held with its spring alone it would push K d against a body the damper has let go.
void MultibodyProvider::push_drive_rows(const State& start, double h, UnilateralRows& rows) const {
    for (const Eigen::Index d : backlash_dofs_) {
        if (at(driven_, d) == 0) {
            continue;
        }
        const double stiffness = drive_stiffness_[d];
        for (Eigen::Index flank = 0; flank < 2; ++flank) {
            double side = 1.0;
            std::string name = "upper";
            if (flank == 0) {
                side = -1.0;
                name = "lower";
            }
            const double depth = (side * (drive_rest_[d] - start.q[at(dof_position_, d)])) - (0.5 * backlash_[d]);
            double damping = 0.0;
            if (depth >= 0.0) {
                damping = drive_damping_[d];
            }
            const double gain = (h * stiffness) + damping;
            if (!(gain > 0.0)) {
                continue;
            }
            const double compliance = 1.0 / (h * gain);
            const double target = stiffness * depth / gain;
            push_row(rows, side * Eigen::RowVectorXd::Unit(nv_, d), compliance, target, compliance, target, true,
                     tier_drive_key + (2 * d) + flank, -1,
                     "joint drive (" + name + " flank of the backlash) of velocity index " + std::to_string(d));
        }
    }
}

void MultibodyProvider::evaluate_smooth(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                        DynamicsTerms& terms) const {
    tier_contacts_.clear();
    tier_keys_.clear();
    tier_start_points_.clear();
    tier_start_q_.resize(0);
    const bool same_start = t == tier_step_t_ && tier_step_q_.size() == q.size() && tier_step_v_.size() == v.size() &&
                            (tier_step_q_.array() == q.array()).all() && (tier_step_v_.array() == v.array()).all();
    if (!same_start) {
        tier_loss_changed_ = tier_loss_acted_;
    }
    tier_step_t_ = t;
    tier_step_q_ = q;
    tier_step_v_ = v;
    contact_cache_.clear();
    tier_rope_classes(t, q, v);
    tier_smooth_ = true;
    try {
        tier_evaluate(t, q, v, terms);
    } catch (...) {
        tier_smooth_ = false;
        throw;
    }
    tier_smooth_ = false;
    add_drag_tangent(q, v, terms);
    add_carried_tier_terms(q, v, terms, true);
}

// Ropes on the tier (brief M4-E12b2 Part B, ADR 0017 "Rope taut set on the tier"; brief M4-E12b2-fix). A segment
// taut at the step's start is smooth: its law's force at each evaluation point, its stiffness k n n^T + (T / d)(I -
// n n^T) and damper in K and D, so the swing through the geometric stiffness keeps second order. A slack segment
// carries nothing. A segment whose taut state in the set step() read from the end (rope_set_) differs from its state
// at the start changes class within the step, and the tier does not carry that: the run ends with an error naming
// the rope, the segment and the step's start time (invariant 7; ADR 0017's own rule, "until it passes, rope-transition
// cases stay on the default tier"). Why (brief M4-E12b2-fix, B1): an oblique slack-to-taut transition on a light node
// rings the unresolved axial mode (x = omega h of order 100 per node) at the tier's high-frequency radius rho_inf per
// step, sign alternating, so segments change class step after step; a row frozen at the start direction misses the
// lengthening of a node that turns, |Delta_perp|^2 / (2 d), and the smooth class's single linearisation misses k
// |Delta_perp|^2 / (2 d) of force; the energy each injects outgrows the damping and the run blows up silently. Backward
// Euler's 1 / (1 + x^2) removes the same misses on the default tier.
void MultibodyProvider::tier_rope_classes(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v) const {
    if (model_.ropes.empty()) {
        tier_rope_smooth_.clear();
        return;
    }
    tier_rope_smooth_ = rope_length_set(q, v);
    if (!rope_set_active_ || rope_set_.size() != tier_rope_smooth_.size()) {
        return;
    }
    for (Eigen::Index r = 0; r < count(tier_rope_smooth_.size()); ++r) {
        const std::vector<std::uint8_t>& start = at(tier_rope_smooth_, r);
        const std::vector<std::uint8_t>& end = at(rope_set_, r);
        for (Eigen::Index s = 0; s < count(start.size()) && s < count(end.size()); ++s) {
            if (s == at(model_.ropes, r).segments - 1 && at(rope_attached_, r) == 0) {
                continue;
            }
            if (at(start, s) == at(end, s)) {
                continue;
            }
            std::string change = "from taut to slack";
            if (at(start, s) == 0) {
                change = "from slack to taut";
            }
            throw InvalidConfigError(t, "rope " + std::to_string(r) + " segment " + std::to_string(s) + " goes " +
                                            change +
                                            " in the step from this time: the second-order tier does not carry a rope "
                                            "segment changing class (ADR 0017: rope-transition cases run on the "
                                            "default tier)");
        }
    }
}

// E10's stop row (brief M4-E12b2 Part C): a step whose accepted solve's stop row acted realised the loss torque as L - y
// / h (y = L h at the cap: none), while the residual, and so the carried a, held the whole -s L; the next step's pass 1
// has the loss back as the frozen damper, a force jump the carried a does not hold (generalized_alpha.cpp, the start
// rule's a on such a step). On the coast's stop the carried a is -L / J at a shaft held at rest, and without the start
// rule's a the next steps alternate between a = -L_f / J and +L_b / J, each a re-solve whose stop row binds (a shaft
// held at rest that re-solves every step; the default tier's stands). A rope segment never changes class on the tier
// (tier_rope_classes).
bool MultibodyProvider::smooth_class_changed(const State& /*start*/) const { return tier_loss_changed_; }

// Brief M5-E17 (ENG-055 U37): the ropes with a segment smooth at this step's start (tier_rope_classes, set by
// evaluate_smooth): their law's stretch at the trial end is what the single linearisation at the start misses when a
// node turns within the step, so the tier iterates the smooth step for them.
std::string MultibodyProvider::smooth_iteration() const {
    std::string names;
    for (Eigen::Index r = 0; r < count(tier_rope_smooth_.size()); ++r) {
        const std::vector<std::uint8_t>& taut = at(tier_rope_smooth_, r);
        bool smooth = false;
        for (Eigen::Index s = 0; s < count(taut.size()); ++s) {
            if (s == at(model_.ropes, r).segments - 1 && at(rope_attached_, r) == 0) {
                continue;
            }
            if (at(taut, s) != 0) {
                smooth = true;
            }
        }
        if (!smooth) {
            continue;
        }
        if (!names.empty()) {
            names += ", ";
        }
        names += "rope " + std::to_string(r);
    }
    return names;
}

// evaluate with the tier's smooth rope set in place of step()'s taut set, restored afterwards; without the default
// tier's discrete momentum form (the tier's own is add_carried_tier_terms).
void MultibodyProvider::tier_evaluate(double t, const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                      DynamicsTerms& terms) const {
    const bool momentum = carried_momentum_active_;
    carried_momentum_active_ = false;
    if (model_.ropes.empty() || !rope_set_active_ || tier_rope_smooth_.size() != rope_set_.size()) {
        try {
            evaluate(t, q, v, terms);
        } catch (...) {
            carried_momentum_active_ = momentum;
            throw;
        }
        carried_momentum_active_ = momentum;
        return;
    }
    std::vector<std::vector<std::uint8_t>> saved = tier_rope_smooth_;
    std::swap(saved, rope_set_);
    try {
        evaluate(t, q, v, terms);
    } catch (...) {
        rope_set_ = std::move(saved);
        carried_momentum_active_ = momentum;
        throw;
    }
    rope_set_ = std::move(saved);
    carried_momentum_active_ = momentum;
}

// The pair's generalized force at a given lever position (the joint's rerouted force F y and couple M z), as
// add_carried_wrenches applies it: Q = J^T of the wrenches on the load nodes, the stations' bodies and the parent.
Eigen::VectorXd MultibodyProvider::tier_pair_force(const Kinematics& kin, const CarriedPair& pair, double force,
                                                   double moment) const {
    std::vector<Vector6d> wrenches(model_.bodies.size(), Vector6d::Zero());
    const auto apply = [&](Eigen::Index body, const Eigen::Vector3d& point, const Eigen::Vector3d& torque,
                           const Eigen::Vector3d& value) {
        if (body >= 0) {
            at(wrenches, body) += to_body(at(kin.world, body), point, torque, value);
        }
    };
    const Eigen::Index parent = at(model_.members, pair.output.member).parent;
    const Eigen::Vector3d f = force * pair.axis_y;
    const Eigen::Vector3d m = moment * pair.axis_z;
    const Eigen::Vector3d none = Eigen::Vector3d::Zero();
    const double w = pair.output.weight;
    const double c = pair.couple_weight;
    apply(pair.body_lower, pair.point_lower, none, w * f);
    apply(pair.body_upper, pair.point_upper, none, (1.0 - w) * f);
    apply(parent, pair.point_lower, none, -w * f);
    apply(parent, pair.point_upper, none, -(1.0 - w) * f);
    apply(pair.couple_body_lower, pair.foot, c * m, none);
    apply(pair.couple_body_upper, pair.foot, (1.0 - c) * m, none);
    apply(parent, pair.foot, -c * m, none);
    apply(parent, pair.foot, -(1.0 - c) * m, none);
    std::vector<Vector6d> forces;
    return -inverse_dynamics(kin, Eigen::VectorXd::Zero(nv_), Vector6d::Zero(), wrenches, false, forces);
}

// Carried joints on the tier (ENG-052, brief M4-E12b2 Part D; member_loads.hpp for the share and the carried mass).
// Load: evaluate applies the lagged reaction (F along y, M about z, constant over the step) by E16's lever rule at
// the configuration it is evaluated at, so the residual holds it at s and the nodes of each evaluation point. K: the
// share's derivative in q through s. Within a node interval w and v_c are linear in s, so dQ/ds is the central
// difference of Q at s -+ delta (exact inside an interval, the mean slope at a node or station), and s = (r_c -
// r_root) . x moves with the carriage only (the parent is fixed on the tier: J_P = 0), ds/dq = x^T J_C(r_c): K +=
// -dQ/ds (ds/dq), rank one per joint. M_p = M + (r_c - p) x F does not change with s (r_c and p move together along
// x). Left out, each an O(h^2) force error at most (the end position differs from the predictor's by beta h^2 da):
// the dead load's geometric stiffness through the node Jacobians (as the engine leaves out gravity's) and the
// lumped kinks of w at nodes. Momentum form: the carried mass B = m_c G^T G (G the lever-weighted deflection-rate
// row at s) is in M at every evaluation point; a carriage travelling along the member changes B, and the momentum
// form of ruling 73 adds the force -B' v, B' = (dB/ds) s', dB/ds = m_c (G_s^T G + G^T G_s), G_s = dG/ds (G linear in s
// inside an interval: the same central difference), s' = (ds/dq) v. The default tier's discrete form -(B_n -
// B'_{n-1}) v_n / h is its backward difference (first order); taken at the predictor it would span two steps, so
// tier_evaluate leaves it out and the continuous form is added here at each evaluation point, its tangent in D:
// m_c [(G_s^T G + G^T G_s) s' + (G_s^T G v + G^T G_s v)(ds/dq)]. It needs no previous position, so it acts from the
// first step of a travel (the default tier's from the second).
void MultibodyProvider::add_carried_tier_terms(const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                               DynamicsTerms& terms, bool jacobians) const {
    if (carried_.empty()) {
        return;
    }
    const std::shared_ptr<KinematicsEntry> entry = kinematics_entry(q, v, false);
    const Kinematics& kin = *entry->kin;
    const std::vector<CarriedPair> pairs = carried_pairs(kin, carried_load_);
    const bool momentum = config_.carried_momentum && config_.carried_added_mass;
    for (Eigen::Index i = 0; i < count(pairs.size()); ++i) {
        const CarriedPair& pair = at(pairs, i);
        const CarriedJoint& joint = at(carried_, i);
        const double length = at(model_.members, joint.member).length;
        const double delta = 1e-6 * length;
        const double s = pair.output.position;
        const double above = std::min(s + delta, length);
        const double below = std::max(s - delta, 0.0);
        const CarriedPair upper = carried_pair_at_position(kin, i, above);
        const CarriedPair lower = carried_pair_at_position(kin, i, below);
        const Eigen::Vector3d axis = pair.axis_y.cross(pair.axis_z);
        const Eigen::Vector3d origin = at(kin.world, joint.body).translation;
        const Eigen::RowVectorXd rate = axis.transpose() * point_jacobian(kin, joint.body, origin);
        if (jacobians) {
            const Eigen::VectorXd slope =
                (tier_pair_force(kin, upper, pair.output.force, pair.output.moment) -
                 tier_pair_force(kin, lower, pair.output.force, pair.output.moment)) /
                (above - below);
            terms.stiffness.noalias() -= slope * rate;
        }
        if (!momentum) {
            continue;
        }
        const Eigen::RowVectorXd g = carried_rate_row(kin, pair);
        const Eigen::RowVectorXd g_s = (carried_rate_row(kin, upper) - carried_rate_row(kin, lower)) / (above - below);
        const double mass = carried_mass(i);
        const double travel = rate.dot(v);
        const Eigen::VectorXd change = mass * ((g_s.transpose() * g.dot(v)) + (g.transpose() * g_s.dot(v)));
        terms.force -= travel * change;
        if (jacobians) {
            terms.damping.noalias() += (mass * travel) * ((g_s.transpose() * g) + (g.transpose() * g_s));
            terms.damping.noalias() += change * rate;
        }
    }
}

// Air drag on the tier (ENG-053, brief M4-E12b2 Part A). The law F = -c A(u_hat) abs(u) u, c = rho C_d / 2, is a
// smooth velocity-dependent force. Residual: evaluate's drag -k J^T u with k = c A(u_hat) abs(u) taken at the point it
// is evaluated at is the law itself there (the frozen magnitude is frozen at that point), so the residual holds the
// quadratic drag at (q_n, v_n) and at the predictor (q_p, v_p), the evaluation points of the smooth solve. D: the
// solve linearises the end force about the predictor, F(v_{n+1}) = F(v_p) + dF/dv (v_{n+1} - v_p), v_{n+1} - v_p =
// gamma h da; the default tier's k J^T J is the secant of the frozen magnitude, the law's tangent with A held is
// -dF/dv = k J^T (I + u_hat u_hat^T) J (zero at u = 0, continuous), so k J^T u_hat u_hat^T J is added here (a rope
// segment's cross flow r = P (J_m v - w): k J_m^T (P + r_hat r_hat^T) J_m, P r_hat = r_hat). Left out, each an O(h^2)
// force error at most, so the step stays second order (a force error e in a_{n+1} moves v by gamma h e per step):
// D taken at (q_n, v_n), not at the predictor (it changes by O(h) over the step, times gamma h da = O(h^2): O(h^3));
// the projected area's own derivative in u_hat for Box and Cylinder (u (grad A)^T P / abs(u) times O(h^2); Sphere
// and Area exact); the derivative in q of J and of a rope's P (the end position differs from the predictor's by
// beta h^2 da = O(h^3)). Payload (round 6 ruling 41): the default tier makes a payload's drag implicit through the
// frozen magnitude acting on v_{n+1}; on the tier every smooth force reaches the end state through S, whose D holds
// the tangent above, so the payload's drag needs nothing of its own: it is a body's drag like any other.
void MultibodyProvider::add_drag_tangent(const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                                         DynamicsTerms& terms) const {
    const double rho = model_.air_density;
    if (!(rho > 0.0)) {
        return;
    }
    const std::shared_ptr<KinematicsEntry> entry = kinematics_entry(q, v, false);
    const Kinematics& kin = *entry->kin;
    const Eigen::Vector3d& wind = model_.wind;
    for (Eigen::Index i = 0; i < count(model_.bodies.size()); ++i) {
        const Body& body = at(model_.bodies, i);
        if (body.drag.shape == DragShape::None) {
            continue;
        }
        const Transform& x = at(kin.world, i);
        const Eigen::MatrixXd j = point_jacobian(kin, i, world_point(x, body.com));
        const Eigen::Vector3d relative = (j * v) - wind;
        const double speed = relative.norm();
        if (!(speed > 0.0)) {
            continue;
        }
        const Eigen::Vector3d unit = relative / speed;
        const Eigen::Vector3d direction = body.drag.orientation.conjugate() * (x.rotation * unit);
        const double k = 0.5 * rho * body.drag.coefficient * projected_area(body.drag, direction) * speed;
        const Eigen::RowVectorXd along = unit.transpose() * j;
        terms.damping += k * (along.transpose() * along);
    }
    for (Eigen::Index r = 0; r < count(model_.ropes.size()); ++r) {
        const Rope& rope = at(model_.ropes, r);
        if (!(rope.drag_coefficient > 0.0)) {
            continue;
        }
        const std::vector<RopePoint> points = rope_points(kin, r, true);
        const double l = at(rope_rest_, r) / rope.segments;
        for (Eigen::Index s = 0; s < rope.segments; ++s) {
            if (s == rope.segments - 1 && at(rope_attached_, r) == 0) {
                continue;
            }
            const RopePoint& a = at(points, s);
            const RopePoint& b = at(points, s + 1);
            Eigen::Vector3d n = b.position - a.position;
            if (n.norm() > 0.0) {
                n.normalize();
            }
            const Eigen::Vector3d relative =
                (Eigen::Matrix3d::Identity() - (n * n.transpose())) * ((0.5 * (a.velocity + b.velocity)) - wind);
            const double speed = relative.norm();
            if (!(speed > 0.0)) {
                continue;
            }
            const double k = 0.5 * rho * rope.drag_coefficient * rope.diameter * l * speed;
            const Eigen::RowVectorXd along = (relative / speed).transpose() * (0.5 * (a.jacobian + b.jacobian));
            terms.damping += k * (along.transpose() * along);
        }
    }
}

std::vector<MultibodyProvider::TierPoint> MultibodyProvider::tier_points(double t, const Eigen::VectorXd& q) const {
    std::vector<TierPoint> out;
    const std::vector<Geometry>& geometries = contact_model_.geometries;
    if (geometries.empty()) {
        return out;
    }
    const Kinematics kin = kinematics(q, Eigen::VectorXd::Zero(nv_));
    std::vector<Pose> poses;
    std::vector<Aabb> boxes;
    for (std::size_t g = 0; g < geometries.size(); ++g) {
        const Geometry& geometry = geometries[g];
        Pose pose;
        pose.rotation = geometry.orientation.toRotationMatrix();
        pose.position = geometry.position;
        if (geometry.body >= 0) {
            const Transform& x = at(kin.world, geometry.body);
            pose.rotation = x.rotation.transpose() * pose.rotation;
            pose.position = world_point(x, geometry.position);
        }
        poses.push_back(pose);
        boxes.push_back(bounds(contact_shapes_[g], pose));
    }
    const auto total = static_cast<Eigen::Index>(geometries.size());
    for (const auto& [i, j] : broad_phase(boxes)) {
        const Geometry& ga = geometries[i];
        const Geometry& gb = geometries[j];
        if (ga.body == gb.body || excluded(contact_model_, ga.body, gb.body)) {
            continue;
        }
        CollisionLimits limits;
        limits.face_manifold = contact_model_.face_manifold;
        std::vector<ContactPoint> points;
        try {
            points = collide(contact_shapes_[i], poses[i], contact_shapes_[j], poses[j], limits);
        } catch (const SolverNonConvergenceError& error) {
            throw SolverNonConvergenceError(t, "contact detection: " + error.cause());
        }
        for (std::size_t k = 0; k < points.size(); ++k) {
            const ContactPoint& c = points[k];
            if (!(c.depth > 0.0)) {
                continue;
            }
            TierPoint p;
            p.pair = (static_cast<Eigen::Index>(i) * total) + static_cast<Eigen::Index>(j);
            p.index = static_cast<Eigen::Index>(k);
            p.body_a = ga.body;
            p.body_b = gb.body;
            p.point = c;
            p.parameters = contact_parameters(contact_model_, ga.material, gb.material);
            p.jacobian = point_jacobian(kin, gb.body, c.point) - point_jacobian(kin, ga.body, c.point);
            Eigen::Index moving = ga.body;
            std::size_t shape = i;
            if (moving < 0) {
                moving = gb.body;
                shape = j;
            }
            const Transform& x = at(kin.world, moving);
            p.local = x.rotation * (c.point - x.translation);
            const Aabb box = bounds(contact_shapes_[shape], Pose{});
            p.reach = 0.05 * (box.max - box.min).norm();
            out.push_back(p);
        }
    }
    return out;
}

std::int64_t MultibodyProvider::tier_key(const TierPoint& point, const std::vector<std::int64_t>& taken) const {
    double nearest = point.reach;
    std::int64_t found = -1;
    std::int64_t count_pair = 0;
    for (const TierKey& k : tier_keys_) {
        if (k.pair != point.pair) {
            continue;
        }
        ++count_pair;
        const double distance = (k.local - point.local).norm();
        if (distance < nearest && std::find(taken.begin(), taken.end(), k.key) == taken.end()) {
            nearest = distance;
            found = k.key;
        }
    }
    if (found >= 0) {
        return found;
    }
    const std::int64_t key = tier_contact_key + (4 * ((std::int64_t{1} << 20) * point.pair + count_pair));
    tier_keys_.push_back(TierKey{point.pair, point.local, key});
    return key;
}

// The rows of ADR 0017's coupled solve (brief M4-E12b; derivation in generalized_alpha.cpp). A contact normal row's
// end depth is d - h u (u = n . G v_{n+1}, the backward Euler normal position), its force lambda = w K_n (d - h u) -
// w C_n u, so y = h lambda gives c = 1 / (h (h w K_n + w C_n)) and b = w K_n d / (h w K_n + w C_n); without the
// damper (a point that does not start active, or a row held through a two-cycle) c = 1 / (h^2 w K_n), b = d / h.
void MultibodyProvider::unilateral_rows(double t, const State& start, const Eigen::VectorXd& q_end,
                                        const Eigen::VectorXd& displacement, double h, UnilateralRows& rows) const {
    rows = UnilateralRows{};
    const Eigen::VectorXd& q = start.q;
    const Eigen::VectorXd& v = start.v;
    if (tier_start_q_.size() != q.size() || !(tier_start_q_.array() == q.array()).all()) {
        tier_start_points_ = tier_points(t, q);
        tier_start_q_ = q;
    }
    std::vector<TierPoint> end_points;
    Eigen::MatrixXd frame;
    const bool trial = q_end.size() == nq_ && displacement.size() == nv_;
    if (trial) {
        end_points = tier_points(t, q_end);
        Eigen::VectorXd rate;
        step_frame(q, q_end, displacement, frame, rate);
        if (frame.size() > 0) {
            for (TierPoint& p : end_points) {
                p.jacobian = p.jacobian * frame.transpose();
            }
        }
    }
    Eigen::Index friction_rows = 0;
    for (Eigen::Index k = 0; k < nv_; ++k) {
        if (friction_[k] > 0.0) {
            ++friction_rows;
        }
    }
    const auto points = static_cast<Eigen::Index>(tier_start_points_.size() + end_points.size());
    reserve_rows(rows,
                 count(limits_.size()) + count(lock_rows_.size()) + count(loss_rows_.size()) + friction_rows +
                     (2 * count(backlash_dofs_.size())) + (3 * points),
                 nv_);
    for (Eigen::Index r = 0; r < count(limits_.size()); ++r) {
        const LimitRow& row = at(limits_, r);
        const double gap = row.sign * (q[row.position] - row.bound);
        double threshold = config_.drift_threshold_rad;
        if (at(model_.bodies, row.body).joint.type == JointType::Prismatic) {
            threshold = config_.drift_threshold_m;
        }
        if (gap < -threshold) {
            throw InvalidModelError(t, body_label(row.body) + "joint coordinate is outside its travel limits");
        }
        std::string side = "upper";
        if (row.sign > 0.0) {
            side = "lower";
        }
        const double target = -std::max(gap, 0.0) / h;
        push_row(rows, row.sign * Eigen::RowVectorXd::Unit(nv_, row.dof), 0.0, target, 0.0, target, true,
                 tier_limit_key + r, -1,
                 "joint limit (" + side + ") of " + body_label(row.body) + at(model_.bodies, row.body).name);
        double end = q[row.position];
        if (gap > 0.0) {
            end = row.bound;
        }
        set_exact(rows, row.position, end, row.dof, row.sign * target);
    }
    for (Eigen::Index r = 0; r < count(lock_rows_.size()); ++r) {
        const LockRow& row = at(lock_rows_, r);
        const Eigen::Index position = at(q_offset_, at(model_.transmissions, row.transmission).input_body);
        push_row(rows, row.sign * Eigen::RowVectorXd::Unit(nv_, row.dof), 0.0, 0.0, 0.0, 0.0, !row.bilateral,
                 tier_lock_key + r, -1, "self-locking lock row of transmission " + std::to_string(row.transmission));
        set_exact(rows, position, q[position], row.dof, 0.0);
    }
    // E10's stop row on the re-solve (ENG-056, transmission.hpp (iv), brief M4-E12b2 Part C): s omega_end >= 0 with
    // 0 <= y <= L h, rigid; holding its rate it stops the shaft where it starts (theta_n, omega 0 exactly, backward
    // Euler along the row), at its cap it cancels the step's loss torque.
    for (Eigen::Index r = 0; r < count(loss_rows_.size()); ++r) {
        const LossRow& row = at(loss_rows_, r);
        const Eigen::Index position = at(q_offset_, at(model_.transmissions, row.transmission).input_body);
        push_row(rows, row.sign * Eigen::RowVectorXd::Unit(nv_, row.dof), 0.0, 0.0, 0.0, 0.0, true,
                 tier_loss_key + r, -1, "efficiency loss stop row of transmission " + std::to_string(row.transmission));
        set_exact(rows, position, q[position], row.dof, 0.0);
        rows.upper[rows.size() - 1] = row.loss * h;
    }
    for (Eigen::Index k = 0; k < nv_; ++k) {
        if (!(friction_[k] > 0.0)) {
            continue;
        }
        const double c = friction_[k] / std::max(std::abs(v[k]), config_.friction_slip_threshold);
        push_row(rows, Eigen::RowVectorXd::Unit(nv_, k), 1.0 / (h * c), 0.0, 1.0 / (h * c), 0.0, false,
                 tier_friction_key + k, -1, "joint friction of velocity index " + std::to_string(k));
    }
    push_drive_rows(start, h, rows);
    std::vector<std::int64_t> started;
    std::vector<std::int64_t> taken;
    bool end_phase = false;
    const auto add_point = [&](const TierPoint& p, const Eigen::VectorXd& rate, bool at_start) {
        const ContactPoint& c = p.point;
        const Eigen::Vector3d u = p.jacobian * rate;
        const double un = c.normal.dot(u);
        const double stiffness = c.weight * p.parameters.stiffness;
        if (!(stiffness > 0.0)) {
            return;
        }
        if (!at_start && !end_phase) {
            taken.clear();
            end_phase = true;
        }
        const std::int64_t key = tier_key(p, taken);
        taken.push_back(key);
        if (!at_start && std::find(started.begin(), started.end(), key) != started.end()) {
            return;
        }
        double depth = c.depth + c.normal.dot(p.jacobian * rate);
        double lambda = 0.0;
        if (at_start) {
            depth = c.depth;
            lambda = std::max(stiffness * c.depth - (c.weight * p.parameters.damping * un), 0.0);
            started.push_back(key);
        }
        double damping = 0.0;
        if (lambda > 0.0) {
            damping = c.weight * p.parameters.damping;
        }
        ContactOutput record;
        record.body_a = p.body_a;
        record.body_b = p.body_b;
        record.point = c.point;
        record.normal = c.normal;
        record.depth = depth;
        tier_contacts_.push_back(record);
        const auto index = static_cast<std::int64_t>(tier_contacts_.size()) - 1;
        const std::string name = "contact point " + std::to_string(p.index) + " of geometry pair " +
                                 std::to_string(p.pair / count(contact_model_.geometries.size())) + " and " +
                                 std::to_string(p.pair % count(contact_model_.geometries.size()));
        const double rate_gain = (h * stiffness) + damping;
        push_row(rows, c.normal.transpose() * p.jacobian, 1.0 / (h * rate_gain), stiffness * depth / rate_gain,
                 1.0 / (h * h * stiffness), depth / h, true, key, index, name);
        const double mu = p.parameters.friction;
        if (!(lambda > 0.0) || !(mu > 0.0)) {
            return;
        }
        const Eigen::Vector3d slip = u - (c.normal * un);
        const double d_f = mu * lambda / std::max(slip.norm(), contact_model_.slip_velocity);
        const auto [t1, t2] = tangents(c.normal);
        push_row(rows, t1.transpose() * p.jacobian, 1.0 / (h * d_f), 0.0, 1.0 / (h * d_f), 0.0, false, key + 1,
                 index, name + " (friction)");
        push_row(rows, t2.transpose() * p.jacobian, 1.0 / (h * d_f), 0.0, 1.0 / (h * d_f), 0.0, false, key + 2,
                 index, name + " (friction)");
    };
    for (const TierPoint& p : tier_start_points_) {
        add_point(p, v, true);
    }
    for (const TierPoint& p : end_points) {
        add_point(p, displacement, false);
    }
    trim_rows(rows);
}

int MultibodyProvider::unilateral_pass_cap() const { return config_.iteration_cap; }

void MultibodyProvider::record_unilateral(const UnilateralRows& rows, const Eigen::VectorXd& impulse,
                                          const Eigen::VectorXd& v_end, double h) const {
    contact_cache_.clear();
    drive_applied_.setZero();
    tier_loss_acted_ = false;
    std::vector<Eigen::Vector3d> force(tier_contacts_.size(), Eigen::Vector3d::Zero());
    std::vector<std::uint8_t> used(tier_contacts_.size(), 0);
    std::vector<double> depth(tier_contacts_.size(), 0.0);
    for (Eigen::Index i = 0; i < rows.size(); ++i) {
        const std::int64_t key = at(rows.keys, i);
        const double y = impulse[i];
        if (key >= tier_loss_key) {
            at(loss_impulse_, key - tier_loss_key) = y;
            if (y > 0.0) {
                tier_loss_acted_ = true;
            }
            continue;
        }
        if (key >= tier_drive_key) {
            const std::int64_t flank = key - tier_drive_key;
            double side = 1.0;
            if (flank % 2 == 0) {
                side = -1.0;
            }
            drive_applied_[static_cast<Eigen::Index>(flank / 2)] += side * y / h;
            continue;
        }
        if (key >= tier_contact_key) {
            const auto record = static_cast<std::size_t>(at(rows.records, i));
            const Eigen::RowVectorXd row = rows.jacobian.row(i);
            const Eigen::Vector3d direction = tier_contacts_.at(record).normal;
            used.at(record) = 1;
            if ((key - tier_contact_key) % 4 == 0) {
                depth.at(record) = h * (rows.spring_target[i] - (row.dot(v_end)));
                force.at(record) += (y / h) * direction;
            } else {
                const auto [t1, t2] = tangents(direction);
                if ((key - tier_contact_key) % 4 == 1) {
                    force.at(record) += (y / h) * t1;
                } else {
                    force.at(record) += (y / h) * t2;
                }
            }
        } else if (key >= tier_friction_key) {
            continue;
        } else if (key >= tier_lock_key) {
            at(lock_impulse_, key - tier_lock_key) = y;
        } else {
            at(limit_impulse_, key - tier_limit_key) = y;
        }
    }
    for (std::size_t r = 0; r < tier_contacts_.size(); ++r) {
        if (used[r] == 0) {
            continue;
        }
        ContactRecord record;
        record.output = tier_contacts_[r];
        record.output.depth = depth[r];
        record.output.force = -force[r];
        contact_cache_.push_back(std::move(record));
    }
}

void MultibodyProvider::step_frame(const Eigen::VectorXd& q_n, const Eigen::VectorXd& q, const Eigen::VectorXd& w,
                                   Eigen::MatrixXd& frame, Eigen::VectorXd& rate) const {
    frame.resize(0, 0);
    rate.resize(0);
    for (Eigen::Index i = 0; i < count(model_.bodies.size()); ++i) {
        if (at(model_.bodies, i).joint.type != JointType::Free) {
            continue;
        }
        if (frame.size() == 0) {
            frame = Eigen::MatrixXd::Identity(nv_, nv_);
            rate = Eigen::VectorXd::Zero(nv_);
        }
        const Eigen::Index oq = at(q_offset_, i);
        const Eigen::Index ov = at(v_offset_, i);
        const Eigen::Matrix3d e =
            (quaternion_at(q_n, oq + 3).conjugate() * quaternion_at(q, oq + 3)).toRotationMatrix();
        frame.block<3, 3>(ov + 3, ov + 3) = e;
        rate.segment<3>(ov + 3) = w.segment<3>(ov).cross(e.transpose() * w.segment<3>(ov + 3));
    }
}

void MultibodyProvider::step_frame_positions(const Eigen::VectorXd& q_n, const Eigen::VectorXd& increment,
                                             Eigen::VectorXd& q) const {
    for (Eigen::Index i = 0; i < count(model_.bodies.size()); ++i) {
        if (at(model_.bodies, i).joint.type != JointType::Free) {
            continue;
        }
        const Eigen::Index oq = at(q_offset_, i);
        const Eigen::Index ov = at(v_offset_, i);
        const Eigen::Quaterniond r = quaternion_at(q_n, oq + 3);
        q.segment<3>(oq) = q_n.segment<3>(oq) + (r.toRotationMatrix() * increment.segment<3>(ov + 3));
        store_quaternion(q, oq + 3, rotate(r, increment.segment<3>(ov)));
    }
}

bool MultibodyProvider::static_start_applied(const State& state) const {
    if (!static_start_state_.has_value()) {
        return false;
    }
    const State& marked = *static_start_state_;
    return state.t == marked.t && state.q.size() == marked.q.size() && state.v.size() == marked.v.size() &&
           (state.q.array() == marked.q.array()).all() && (state.v.array() == 0.0).all();
}

void MultibodyProvider::mark_static_start(const State& state) { static_start_state_ = state; }

}  // namespace mechsim::engine
