#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cstddef>
#include <memory>
#include <span>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "bindings.hpp"
#include "factories.hpp"
#include "mechsim/engine/member_loads.hpp"
#include "mechsim/integrity/validity.hpp"
#include "mechsim/kernel/physics_adapter.hpp"
#include "mechsim/kernel/physics_types.hpp"
#include "mechsim/kernel/time.hpp"
#include "mechsim/physics/native/native_adapter.hpp"

namespace py = pybind11;

namespace mechsim::bindings {

namespace {

// The native adapter's live carried-load flag as the integrity party's neutral validity source (rulings 75, 79): the
// physics side fills it, so the integrity package and its binding include no adapter header (invariant 5).
class CarriedValidity final : public integrity::ValiditySource {
public:
    explicit CarriedValidity(std::shared_ptr<const physics::native::CarriedRecord> record)
        : record_(std::move(record)) {}

    [[nodiscard]] bool not_valid(std::size_t member) const override {
        if (member >= record_->members.size()) {
            throw integrity::ValidityError("validity of member " + std::to_string(member) + ": the engine's record holds " +
                                           std::to_string(record_->members.size()) + " members");
        }
        return record_->members[member].unresolved;
    }

private:
    std::shared_ptr<const physics::native::CarriedRecord> record_;
};

using kernel::PhysicsAdapter;

// A Python adapter for development and tests; the stepping adapters are C++ (ADR 0014) and register by name.
class PyPhysicsAdapter : public PhysicsAdapter, public py::trampoline_self_life_support {
public:
    [[nodiscard]] std::span<const std::string> supported_elements() const override {
        supported_ = call_override<std::vector<std::string>>(this, "supported_elements");
        return supported_;
    }

    void load(const kernel::PreparedModel& model, const kernel::Rate& physics_rate) override {
        call_override<void>(this, "load", kernel::PreparedModel(model), kernel::Rate(physics_rate));
    }

    void reset() override { call_override<void>(this, "reset"); }
    void step() override { call_override<void>(this, "step"); }

    [[nodiscard]] const kernel::PhysicsOutputs& outputs() const override {
        outputs_ = call_override<kernel::PhysicsOutputs>(this, "outputs");
        return outputs_;
    }

    [[nodiscard]] kernel::PhysicsHealth health() const override {
        return call_override<kernel::PhysicsHealth>(this, "health");
    }

    void set_inputs(const kernel::PhysicsInputs& inputs) override {
        call_override<void>(this, "set_inputs", kernel::PhysicsInputs(inputs));
    }

    void set_spring_offset(std::size_t spring, double offset) override {
        call_override<void>(this, "set_spring_offset", spring, offset);
    }
    void set_spring_stiffness(std::size_t spring, double stiffness) override {
        call_override<void>(this, "set_spring_stiffness", spring, stiffness);
    }
    void disable_constraint(std::size_t constraint) override {
        call_override<void>(this, "disable_constraint", constraint);
    }
    void release_load(std::size_t load) override { call_override<void>(this, "release_load", load); }
    void set_payload_mass(std::size_t payload, double mass) override {
        call_override<void>(this, "set_payload_mass", payload, mass);
    }
    void set_payload_attachment(std::size_t payload, std::size_t body) override {
        call_override<void>(this, "set_payload_attachment", payload, body);
    }
    void set_transmission_slip(std::size_t transmission, double fraction) override {
        PYBIND11_OVERRIDE(void, PhysicsAdapter, set_transmission_slip, transmission, fraction);
    }

private:
    mutable std::vector<std::string> supported_;
    mutable kernel::PhysicsOutputs outputs_;
};

void bind_types(py::module_& m) {
    m.attr("kWorldBody") = kernel::kWorldBody;
    m.attr("CARRIED_RATIO_LIMIT") = engine::carried_ratio_limit;
    py::class_<kernel::Wrench>(m, "Wrench")
        .def(py::init<>())
        .def_readwrite("moment", &kernel::Wrench::moment)
        .def_readwrite("force", &kernel::Wrench::force);
    py::class_<kernel::BodyState>(m, "BodyState")
        .def(py::init<>())
        .def_readwrite("position", &kernel::BodyState::position)
        .def_readwrite("orientation", &kernel::BodyState::orientation)
        .def_readwrite("angular_velocity", &kernel::BodyState::angular_velocity)
        .def_readwrite("linear_velocity", &kernel::BodyState::linear_velocity);
    py::class_<kernel::JointForce>(m, "JointForce")
        .def(py::init<>())
        .def_readwrite("generalized_force", &kernel::JointForce::generalized_force)
        .def_readwrite("reaction", &kernel::JointForce::reaction);
    py::class_<kernel::ConstraintForce>(m, "ConstraintForce")
        .def(py::init<>())
        .def_readwrite("force", &kernel::ConstraintForce::force)
        .def_readwrite("translational_error", &kernel::ConstraintForce::translational_error)
        .def_readwrite("rotational_error", &kernel::ConstraintForce::rotational_error);
    py::class_<kernel::ContactForce>(m, "ContactForce")
        .def(py::init<>())
        .def_readwrite("body_a", &kernel::ContactForce::body_a)
        .def_readwrite("body_b", &kernel::ContactForce::body_b)
        .def_readwrite("point", &kernel::ContactForce::point)
        .def_readwrite("force", &kernel::ContactForce::force);
    py::class_<kernel::MemberEndLoads>(m, "MemberEndLoads")
        .def(py::init<>())
        .def_readwrite("start", &kernel::MemberEndLoads::start)
        .def_readwrite("end", &kernel::MemberEndLoads::end);
    py::class_<kernel::RopeTension>(m, "RopeTension")
        .def(py::init<>())
        .def_readwrite("tension", &kernel::RopeTension::tension)
        .def_readwrite("max_tension", &kernel::RopeTension::max_tension)
        .def_readwrite("slack", &kernel::RopeTension::slack);
    py::enum_<kernel::ModelChangeKind>(m, "ModelChangeKind")
        .value("SpringOffset", kernel::ModelChangeKind::SpringOffset)
        .value("SpringStiffness", kernel::ModelChangeKind::SpringStiffness)
        .value("ConstraintDisabled", kernel::ModelChangeKind::ConstraintDisabled)
        .value("LoadReleased", kernel::ModelChangeKind::LoadReleased)
        .value("RopeSnapped", kernel::ModelChangeKind::RopeSnapped)
        .value("PayloadAttached", kernel::ModelChangeKind::PayloadAttached)
        .value("PayloadMass", kernel::ModelChangeKind::PayloadMass);
    py::enum_<kernel::ModelChangeSource>(m, "ModelChangeSource")
        .value("Spring", kernel::ModelChangeSource::Spring)
        .value("Constraint", kernel::ModelChangeSource::Constraint)
        .value("Rope", kernel::ModelChangeSource::Rope)
        .value("Payload", kernel::ModelChangeSource::Payload);
    py::class_<kernel::ModelChangeEvent>(m, "ModelChangeEvent", "A tick's model change or rope snap (ruling 40).")
        .def(py::init<>())
        .def_readwrite("kind", &kernel::ModelChangeEvent::kind)
        .def_readwrite("source", &kernel::ModelChangeEvent::source)
        .def_readwrite("index", &kernel::ModelChangeEvent::index)
        .def_readwrite("value", &kernel::ModelChangeEvent::value);
    py::enum_<kernel::PowerFlow>(m, "PowerFlow")
        .value("Static", kernel::PowerFlow::Static)
        .value("Forward", kernel::PowerFlow::Forward)
        .value("Backward", kernel::PowerFlow::Backward)
        .value("Locked", kernel::PowerFlow::Locked);
    py::class_<kernel::TransmissionState>(m, "TransmissionState")
        .def(py::init<>())
        .def_readwrite("slip", &kernel::TransmissionState::slip)
        .def_readwrite("slipping", &kernel::TransmissionState::slipping)
        .def_readwrite("shaft_load_torque", &kernel::TransmissionState::shaft_load_torque)
        .def_readwrite("force", &kernel::TransmissionState::force)
        .def_readwrite("stretch", &kernel::TransmissionState::stretch)
        .def_readwrite("power_flow", &kernel::TransmissionState::power_flow);
    py::class_<kernel::PayloadState>(m, "PayloadState", "A payload and its attachment after the step (PHY-006).")
        .def(py::init<>())
        .def_readwrite("body", &kernel::PayloadState::body)
        .def_readwrite("carrier", &kernel::PayloadState::carrier)
        .def_readwrite("attached", &kernel::PayloadState::attached)
        .def_readwrite("force", &kernel::PayloadState::force);
    py::class_<kernel::PhysicsHealth>(m, "PhysicsHealth")
        .def(py::init<>())
        .def_readwrite("max_constraint_drift", &kernel::PhysicsHealth::max_constraint_drift)
        .def_readwrite("converged", &kernel::PhysicsHealth::converged)
        .def_readwrite("iterations", &kernel::PhysicsHealth::iterations)
        .def_readwrite("steps", &kernel::PhysicsHealth::steps)
        .def_readwrite("physics_rate", &kernel::PhysicsHealth::physics_rate);
    py::class_<kernel::JointDriveTorque>(m, "JointDriveTorque")
        .def(py::init<>())
        .def_readwrite("joint", &kernel::JointDriveTorque::joint)
        .def_readwrite("torque", &kernel::JointDriveTorque::torque);
    py::class_<kernel::JointDrive>(m, "JointDrive", "Implicit spring-damper toward a moving rest (KER-027, PHY-034).")
        .def(py::init([](std::size_t joint, double rest, double stiffness, double damping, bool enabled) {
                 return kernel::JointDrive{joint, rest, stiffness, damping, enabled};
             }),
             py::arg("joint") = 0, py::arg("rest") = 0.0, py::arg("stiffness") = 0.0, py::arg("damping") = 0.0,
             py::arg("enabled") = false)
        .def_readwrite("joint", &kernel::JointDrive::joint)
        .def_readwrite("rest", &kernel::JointDrive::rest)
        .def_readwrite("stiffness", &kernel::JointDrive::stiffness)
        .def_readwrite("damping", &kernel::JointDrive::damping)
        .def_readwrite("enabled", &kernel::JointDrive::enabled);
    py::class_<kernel::PhysicsOutputs>(m, "PhysicsOutputs", "Published every tick (PHY-003, PHY-007); SI, world frame.")
        .def(py::init<>())
        .def_readwrite("steps", &kernel::PhysicsOutputs::steps)
        .def_readwrite("bodies", &kernel::PhysicsOutputs::bodies)
        .def_readwrite("joints", &kernel::PhysicsOutputs::joints)
        .def_readwrite("constraints", &kernel::PhysicsOutputs::constraints)
        .def_readwrite("contacts", &kernel::PhysicsOutputs::contacts)
        .def_readwrite("members", &kernel::PhysicsOutputs::members)
        .def_readwrite("ropes", &kernel::PhysicsOutputs::ropes)
        .def_readwrite("transmissions", &kernel::PhysicsOutputs::transmissions)
        .def_readwrite("joint_positions", &kernel::PhysicsOutputs::joint_positions)
        .def_readwrite("joint_drive_torques", &kernel::PhysicsOutputs::joint_drive_torques)
        .def_readwrite("payloads", &kernel::PhysicsOutputs::payloads)
        .def_readwrite("model_changes", &kernel::PhysicsOutputs::model_changes);
    py::class_<kernel::BodyWrench>(m, "BodyWrench")
        .def(py::init<>())
        .def_readwrite("body", &kernel::BodyWrench::body)
        .def_readwrite("wrench", &kernel::BodyWrench::wrench);
    py::class_<kernel::PhysicsInputs>(m, "PhysicsInputs", "Applied for the next step only (ENG-028, KER-010).")
        .def(py::init<>())
        .def_readwrite("generalized_forces", &kernel::PhysicsInputs::generalized_forces)
        .def_readwrite("body_wrenches", &kernel::PhysicsInputs::body_wrenches)
        .def_readwrite("joint_drives", &kernel::PhysicsInputs::joint_drives);
    py::class_<kernel::PreparedModel>(m, "PreparedModel")
        .def(py::init([](std::string json, std::string artifact, std::string version) {
                 return kernel::PreparedModel{std::move(json), std::move(artifact), std::move(version)};
             }),
             py::arg("neutral_model_json") = "", py::arg("engine_artifact") = "", py::arg("design_version") = "")
        .def_readwrite("neutral_model_json", &kernel::PreparedModel::neutral_model_json)
        .def_readwrite("engine_artifact", &kernel::PreparedModel::engine_artifact)
        .def_readwrite("design_version", &kernel::PreparedModel::design_version);
}

void bind_adapter(py::module_& m) {
    py::class_<PhysicsAdapter, PyPhysicsAdapter, py::smart_holder>(
        m, "PhysicsAdapter", "One stepping interface for every engine (PHY-001, ADR 0014).")
        .def(py::init<>())
        .def("supported_elements",
             [](const PhysicsAdapter& adapter) {
                 const auto view = adapter.supported_elements();
                 return std::vector<std::string>(view.begin(), view.end());
             })
        .def("load", &PhysicsAdapter::load, py::arg("model"), py::arg("physics_rate"))
        .def("reset", &PhysicsAdapter::reset)
        .def("step", &PhysicsAdapter::step)
        .def("outputs", &PhysicsAdapter::outputs, py::return_value_policy::copy)
        .def("health", &PhysicsAdapter::health)
        .def("set_inputs", &PhysicsAdapter::set_inputs, py::arg("inputs"))
        .def("set_spring_offset", &PhysicsAdapter::set_spring_offset, py::arg("spring"), py::arg("offset"))
        .def("set_spring_stiffness", &PhysicsAdapter::set_spring_stiffness, py::arg("spring"), py::arg("stiffness"))
        .def("disable_constraint", &PhysicsAdapter::disable_constraint, py::arg("constraint"))
        .def("release_load", &PhysicsAdapter::release_load, py::arg("load"))
        .def("set_payload_mass", &PhysicsAdapter::set_payload_mass, py::arg("payload"), py::arg("mass"))
        .def("set_payload_attachment", &PhysicsAdapter::set_payload_attachment, py::arg("payload"),
             py::arg("body"))
        .def("set_transmission_slip", &PhysicsAdapter::set_transmission_slip, py::arg("transmission"),
             py::arg("fraction"));

    py::class_<physics::native::DrivenSchemeDecayRecord, py::smart_holder>(
        m, "DrivenSchemeDecayRecord", "The native run's largest scheme decay per driven joint, shared; outlives the adapter.")
        .def(
            "values",
            [](const physics::native::DrivenSchemeDecayRecord& record) {
                std::vector<std::pair<std::size_t, double>> out;
                out.reserve(record.values.size());
                for (const physics::native::DrivenSchemeDecay& d : record.values) {
                    out.emplace_back(d.joint, d.decay);
                }
                return out;
            },
            "A copy: [(joint, decay)] in joint order.");

    py::class_<physics::native::EfficiencyDampingRecord, py::smart_holder>(
        m, "EfficiencyDampingRecord",
        "Per transmission, the native run's largest efficiency damping ratio above the factor 2 and its time (E9).")
        .def(
            "values",
            [](const physics::native::EfficiencyDampingRecord& record) {
                std::vector<std::tuple<std::size_t, double, double>> out;
                out.reserve(record.values.size());
                for (const physics::native::EfficiencyDamping& d : record.values) {
                    out.emplace_back(d.transmission, d.error, d.energy);
                }
                return out;
            },
            "A copy: [(transmission, loss error bound J, loss energy J)] in transmission order.");

    py::class_<physics::native::StaticStartRecord, py::smart_holder>(
        m, "StaticStartRecord", "The native run's static start (ENG-054, PHY-038): requested, applied, and its solve.")
        .def(
            "values",
            [](const physics::native::StaticStartRecord& record) {
                return std::make_tuple(record.requested, record.applied, record.iterations, record.largest_change,
                                       record.coordinate, record.residual, record.undriven);
            },
            "A copy: (requested, applied, solves, largest coordinate change m or rad, that coordinate's engine label, "
            "largest residual generalized force N or N m, transmission shafts solved free without a drive).");

    py::class_<physics::native::ContactActivationRecord, py::smart_holder>(
        m, "ContactActivationRecord", "The default tier's contact activation line's numbers (PHY-039 (6)).")
        .def(
            "values",
            [](const physics::native::ContactActivationRecord& record) {
                std::vector<std::tuple<std::int64_t, double, double>> bodies;
                bodies.reserve(record.bodies.size());
                for (const physics::native::ContactMass& body : record.bodies) {
                    bodies.emplace_back(body.body, body.mass, body.effective_mass);
                }
                return std::make_tuple(record.h, record.stiffness, bodies);
            },
            "A copy: (engine step s, largest contact K_n N/m, [(neutral body index, own mass kg, engine m_eff kg at the "
            "start pose, inf when the shape's points cannot move)]) per body with a contact shape.");

    py::class_<physics::native::TierRecord, py::smart_holder>(
        m, "TierRecord", "The native run's integrator tier and its counts (PHY-038, PHY-039).")
        .def(
            "values",
            [](const physics::native::TierRecord& record) {
                return std::make_tuple(record.integrator, record.rho_inf, record.steps, record.class_changes,
                                       record.restarts, record.gravity_omega, record.largest_rate, record.h,
                                       record.bias_bound, record.balanced_start);
            },
            "A copy: (integrator, rho_inf (0 on backward Euler), engine steps, summed class changes, summed restarts, "
            "gravity mode omega_b at the start pose rad/s, largest neutral joint angular rate rad/s, engine step s, "
            "refusal bound on x_b, balanced start).");

    py::class_<physics::native::RopeRecord, py::smart_holder>(
        m, "RopeRecord", "What the native run's report says of its ropes, shared (PHY-041, PHY-036).")
        .def(
            "values",
            [](const physics::native::RopeRecord& record) {
                std::vector<std::tuple<std::int64_t, double, double, double, double, std::int64_t, double>> ropes;
                ropes.reserve(record.ropes.size());
                for (const physics::native::RopeReport& r : record.ropes) {
                    ropes.emplace_back(r.returned_steps, r.first_return, r.share, r.share_time, r.turn, r.steps_over,
                                       r.held_tension);
                }
                return std::make_tuple(record.steps, record.h, record.limit, ropes);
            },
            "A copy: (engine steps, engine step s, limit of the share, per rope (steps its taut set came back in, start "
            "of the first s, largest share of the energy of its own motion and stretch one step made from nothing, "
            "start of that step s, most a segment that pulled turned in it rad, steps above the limit, held tension "
            "N)).");

    py::class_<physics::native::CarriedRecord, py::smart_holder>(
        m, "CarriedRecord",
        "The native run's carried-joint deflection, lag stability, work and validity per member, shared (ENG-052).")
        .def(
            "values",
            [](const physics::native::CarriedRecord& record) {
                std::vector<std::tuple<double, double, double, double, double, double, double, double, bool, double,
                                       double, double, double, double>>
                    out;
                out.reserve(record.members.size());
                for (const physics::native::CarriedMemberRecord& r : record.members) {
                    out.emplace_back(r.deflection, r.lag_ratio, r.lag_omega_h, r.lag_factor, r.work, r.peak_force,
                                     r.peak_quasi_static, r.peak_ratio, r.unresolved, r.unresolved_time,
                                     r.peak_position, r.static_floor, r.peak_window_peak, r.peak_relative_deflection);
                }
                return out;
            },
            "A copy: [(largest deflection m, lag ratio r, omega h, largest per-step factor, the pair's work J, "
            "largest rerouted force N, largest quasi-static deflection m, largest dynamic ratio, unresolved, "
            "unresolved from s, at the peak ratio: foot position m, floor m, window peak m, largest nodal deflection "
            "relative to the own-weight shape m)] per member (ENG-052, briefs M3-E7c, M3-E7g).")
        .def(
            "takes_substeps",
            [](const physics::native::CarriedRecord& record, int count) {
                if (count < 1) {
                    throw py::value_error("substeps " + std::to_string(count) + ": at least 1");
                }
                return !record.takes || record.takes(count);
            },
            py::arg("count"),
            "Whether the engine's check of the carried loads (ENG-052) takes this many engine steps per physics step "
            "at the start of the run; true for every count where no member carries.")
        .def(
            "validity_source",
            [](const std::shared_ptr<physics::native::CarriedRecord>& record) {
                return std::shared_ptr<integrity::ValiditySource>(std::make_shared<CarriedValidity>(record));
            },
            "This record's live flag as the integrity party's neutral validity source (rulings 75, 79): a member index "
            "outside the record is an error.");

    py::class_<physics::native::NativeAdapter, PhysicsAdapter, py::smart_holder>(
        m, "NativeAdapter", "The own engine behind the PhysicsAdapter interface (PHY-020); load the native translation.")
        .def(py::init<>())
        .def("integrator", &physics::native::NativeAdapter::integrator)
        .def("timestep", &physics::native::NativeAdapter::timestep)
        .def(
            "driven_scheme_decay",
            [](const physics::native::NativeAdapter& adapter) {
                std::vector<std::pair<std::size_t, double>> out;
                for (const physics::native::DrivenSchemeDecay& d : adapter.driven_scheme_decay()) {
                    out.emplace_back(d.joint, d.decay);
                }
                return out;
            },
            "Per driven joint (neutral index, joint order): the largest scheme decay pi omega h of the run (rulings "
            "44, 45).")
        .def(
            "scheme_decay_record",
            [](const physics::native::NativeAdapter& adapter) {
                return std::const_pointer_cast<physics::native::DrivenSchemeDecayRecord>(adapter.scheme_decay_record());
            },
            "The same values as a shared record: take it before PhysicsParty takes the adapter, read it after the run.")
        .def(
            "efficiency_damping_record",
            [](const physics::native::NativeAdapter& adapter) {
                return std::const_pointer_cast<physics::native::EfficiencyDampingRecord>(
                    adapter.efficiency_damping_record());
            },
            "Per transmission whose frozen efficiency damping removed more than twice its loss in some step (E9): "
            "take it before PhysicsParty takes the adapter, read it after the run.")
        .def(
            "contact_activation_record",
            [](const physics::native::NativeAdapter& adapter) {
                return std::const_pointer_cast<physics::native::ContactActivationRecord>(
                    adapter.contact_activation_record());
            },
            "The contact activation line's numbers of this load (PHY-039 (6)), set by load.")
        .def(
            "rope_record",
            [](const physics::native::NativeAdapter& adapter) {
                return std::const_pointer_cast<physics::native::RopeRecord>(adapter.rope_record());
            },
            "What the run's report says of its ropes (PHY-041, PHY-036): take it before PhysicsParty takes the adapter, "
            "read it after the run.")
        .def(
            "tier_record",
            [](const physics::native::NativeAdapter& adapter) {
                return std::const_pointer_cast<physics::native::TierRecord>(adapter.tier_record());
            },
            "The integrator tier of this load (PHY-038, PHY-039): take it before PhysicsParty takes the adapter, read "
            "it "
            "after the run.")
        .def(
            "static_start_record",
            [](const physics::native::NativeAdapter& adapter) {
                return std::const_pointer_cast<physics::native::StaticStartRecord>(adapter.static_start_record());
            },
            "The static start of this load (ENG-054): take it before PhysicsParty takes the adapter, read it after the "
            "run.")
        .def(
            "carried_record",
            [](const physics::native::NativeAdapter& adapter) {
                return std::const_pointer_cast<physics::native::CarriedRecord>(adapter.carried_record());
            },
            "Per member: the run's largest carried deflection and the lag's stability at load, as a shared record: "
            "take it before PhysicsParty takes the adapter, read it after the run (ENG-052, PHY-035).")
        .def("carried_deflection", &physics::native::NativeAdapter::carried_deflection,
             "Per member (document order): the largest carried-joint deflection of any engine step since load, m "
             "(ENG-052, PHY-035).");

    py::class_<kernel::NullPhysicsAdapter, PhysicsAdapter, py::smart_holder>(m, "NullPhysicsAdapter")
        .def(py::init<>())
        .def_property_readonly("loaded", &kernel::NullPhysicsAdapter::loaded)
        .def_property_readonly("design_version", &kernel::NullPhysicsAdapter::design_version);

    m.def(
        "physics_adapter_step",
        [](PhysicsAdapter& adapter) {
            adapter.step();
            return adapter.outputs();
        },
        py::arg("adapter"),
        "Steps an adapter once through the C++ interface and returns a copy of its outputs, as a kernel party would.");

    m.def("physics_adapter_names", &physics_adapter_names, "Registered adapter names, in name order.");
    m.def("make_physics_adapter", &make_physics_adapter, py::arg("name"), "A registered adapter by name.");
}

}  // namespace

void bind_physics(py::module_& m) {
    bind_types(m);
    bind_adapter(m);
}

}  // namespace mechsim::bindings
