#include <pybind11/functional.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "bindings.hpp"
#include "canonical.hpp"
#include "mechsim/kernel/physics_types.hpp"
#include "mechsim/kernel/recorder_sink.hpp"
#include "mechsim/kernel/tick_record.hpp"

namespace py = pybind11;

namespace mechsim::bindings {

namespace {

using kernel::RecorderSink;
using kernel::SubscriptionId;
using kernel::TickCallback;
using kernel::TickRecord;

class PyRecorderSink : public RecorderSink, public py::trampoline_self_life_support {
public:
    void write_row(const TickRecord& row) override { call_override<void>(this, "write_row", TickRecord(row)); }

    [[nodiscard]] SubscriptionId subscribe(TickCallback callback) override {
        return call_override<SubscriptionId>(this, "subscribe", std::move(callback));
    }

    void unsubscribe(SubscriptionId id) override { call_override<void>(this, "unsubscribe", id); }
};

// Buffers every row in memory for Python to drain, and forwards rows to subscribers in subscription order inside
// write_row (REC-019). Rows are copied out, so no consumer can change the run (REC-020).
class BufferedRecorderSink final : public RecorderSink {
public:
    void write_row(const TickRecord& row) override {
        rows_.push_back(row);
        for (const auto& subscriber : subscribers_) {
            subscriber.second(row);
        }
    }

    [[nodiscard]] SubscriptionId subscribe(TickCallback callback) override {
        const SubscriptionId id(next_id_);
        ++next_id_;
        subscribers_.emplace_back(id, std::move(callback));
        return id;
    }

    void unsubscribe(SubscriptionId id) override {
        for (auto it = subscribers_.begin(); it != subscribers_.end(); ++it) {
            if (it->first == id) {
                subscribers_.erase(it);
                return;
            }
        }
    }

    [[nodiscard]] std::size_t pending() const noexcept { return rows_.size(); }
    [[nodiscard]] std::size_t subscriber_count() const noexcept { return subscribers_.size(); }

    [[nodiscard]] std::vector<TickRecord> take() {
        std::vector<TickRecord> out;
        out.swap(rows_);
        return out;
    }

private:
    std::vector<TickRecord> rows_;
    std::uint64_t next_id_ = 1;
    std::vector<std::pair<SubscriptionId, TickCallback>> subscribers_;
};

template <std::size_t N>
py::list to_list(const std::array<double, N>& values) {
    py::list out;
    for (const double value : values) {
        out.append(value);
    }
    return out;
}

py::dict wrench_dict(const kernel::Wrench& wrench) {
    py::dict out;
    out["moment"] = to_list(wrench.moment);
    out["force"] = to_list(wrench.force);
    return out;
}

py::list series_list(const std::vector<kernel::SeriesSample>& samples) {
    py::list out;
    for (const kernel::SeriesSample& sample : samples) {
        py::dict entry;
        entry["name"] = sample.name;
        entry["unit"] = sample.unit;
        entry["value"] = sample.value;
        out.append(entry);
    }
    return out;
}

py::dict physics_dict(const kernel::PhysicsOutputs& physics) {
    py::dict out;
    out["steps"] = physics.steps;
    py::list bodies;
    for (const kernel::BodyState& body : physics.bodies) {
        py::dict entry;
        entry["position"] = to_list(body.position);
        entry["orientation"] = to_list(body.orientation);
        entry["angular_velocity"] = to_list(body.angular_velocity);
        entry["linear_velocity"] = to_list(body.linear_velocity);
        bodies.append(entry);
    }
    out["bodies"] = bodies;
    py::list joints;
    for (const kernel::JointForce& joint : physics.joints) {
        py::dict entry;
        entry["generalized_force"] = py::cast(joint.generalized_force);
        entry["reaction"] = wrench_dict(joint.reaction);
        joints.append(entry);
    }
    out["joints"] = joints;
    py::list constraints;
    for (const kernel::ConstraintForce& constraint : physics.constraints) {
        py::dict entry;
        entry["force"] = py::cast(constraint.force);
        entry["translational_error"] = constraint.translational_error;
        entry["rotational_error"] = constraint.rotational_error;
        constraints.append(entry);
    }
    out["constraints"] = constraints;
    py::list contacts;
    for (const kernel::ContactForce& contact : physics.contacts) {
        py::dict entry;
        entry["body_a"] = contact.body_a;
        entry["body_b"] = contact.body_b;
        entry["point"] = to_list(contact.point);
        entry["force"] = to_list(contact.force);
        contacts.append(entry);
    }
    out["contacts"] = contacts;
    py::list members;
    for (const kernel::MemberEndLoads& member : physics.members) {
        py::dict entry;
        entry["start"] = wrench_dict(member.start);
        entry["end"] = wrench_dict(member.end);
        members.append(entry);
    }
    out["members"] = members;
    py::list ropes;
    for (const kernel::RopeTension& rope : physics.ropes) {
        py::dict entry;
        entry["tension"] = rope.tension;
        entry["max_tension"] = rope.max_tension;
        entry["slack"] = rope.slack;
        ropes.append(entry);
    }
    out["ropes"] = ropes;
    py::list transmissions;
    for (const kernel::TransmissionState& transmission : physics.transmissions) {
        py::dict entry;
        entry["slip"] = transmission.slip;
        entry["slipping"] = transmission.slipping;
        entry["shaft_load_torque"] = transmission.shaft_load_torque;
        entry["force"] = transmission.force;
        entry["stretch"] = transmission.stretch;
        entry["power_flow"] = static_cast<int>(transmission.power_flow);
        transmissions.append(entry);
    }
    out["transmissions"] = transmissions;
    out["joint_positions"] = py::cast(physics.joint_positions);
    py::list drive_torques;
    for (const kernel::JointDriveTorque& drive : physics.joint_drive_torques) {
        py::dict entry;
        entry["joint"] = drive.joint;
        entry["torque"] = drive.torque;
        drive_torques.append(entry);
    }
    out["joint_drive_torques"] = drive_torques;
    py::list payloads;
    for (const kernel::PayloadState& payload : physics.payloads) {
        py::dict entry;
        entry["body"] = payload.body;
        std::int64_t carrier = -1;
        if (payload.carrier != kernel::kWorldBody) {
            carrier = static_cast<std::int64_t>(payload.carrier);
        }
        entry["carrier"] = carrier;
        entry["attached"] = payload.attached;
        entry["force"] = to_list(payload.force);
        payloads.append(entry);
    }
    out["payloads"] = payloads;
    return out;
}

py::dict row_dict(const TickRecord& row, bool with_coupling) {
    py::dict out;
    out["time"] = row.time.count();
    out["physics"] = physics_dict(row.physics);
    out["pin_signals"] = series_list(row.pin_signals);
    out["rails"] = series_list(row.rails);
    out["actuator_efforts"] = series_list(row.actuator_efforts);
    out["controller_state"] = row.controller_state;
    if (with_coupling) {
        py::dict coupling;
        for (const kernel::CouplingSample& sample : row.coupling) {
            coupling[py::str(sample.name)] = coupling_to_python(sample.value);
        }
        out["coupling"] = coupling;
    }
    py::list events;
    for (const kernel::RecordedEvent& event : row.events) {
        py::dict entry;
        entry["time"] = event.time.count();
        entry["source"] = event.source;
        entry["kind"] = event.kind;
        entry["detail"] = event.detail;
        events.append(entry);
    }
    out["events"] = events;
    return out;
}

py::list drain_dicts(BufferedRecorderSink& sink) {
    py::list out;
    for (const TickRecord& row : sink.take()) {
        out.append(row_dict(row, true));
    }
    return out;
}

using SeriesMember = std::vector<kernel::SeriesSample> TickRecord::*;

// One float array per series name, in name order; NaN where a row lacks the name.
py::dict series_arrays(const std::vector<TickRecord>& rows, SeriesMember member) {
    std::map<std::string, std::vector<double>> columns;
    for (std::size_t r = 0; r < rows.size(); ++r) {
        for (const kernel::SeriesSample& sample : rows[r].*member) {
            auto found = columns.find(sample.name);
            if (found == columns.end()) {
                found = columns.emplace(sample.name, std::vector<double>(rows.size(),
                                                                         std::numeric_limits<double>::quiet_NaN()))
                            .first;
            }
            found->second[r] = sample.value;
        }
    }
    py::dict out;
    for (const auto& column : columns) {
        out[py::str(column.first)] = py::array_t<double>(static_cast<py::ssize_t>(column.second.size()),
                                                         column.second.data());
    }
    return out;
}

template <std::size_t N, typename Get>
py::array_t<double> body_array(const std::vector<TickRecord>& rows, std::size_t bodies, Get get) {
    py::array_t<double> out({static_cast<py::ssize_t>(rows.size()), static_cast<py::ssize_t>(bodies),
                             static_cast<py::ssize_t>(N)});
    auto view = out.mutable_unchecked<3>();
    for (std::size_t r = 0; r < rows.size(); ++r) {
        for (std::size_t b = 0; b < bodies; ++b) {
            const std::array<double, N>& values = get(rows[r].physics.bodies[b]);
            for (std::size_t k = 0; k < N; ++k) {
                view(static_cast<py::ssize_t>(r), static_cast<py::ssize_t>(b), static_cast<py::ssize_t>(k)) =
                    values[k];
            }
        }
    }
    return out;
}

// Columns: time and steps (int64, [rows]); body_* ([rows, bodies, 3 or 4]); rope_tension ([rows, ropes]);
// pin_signals, rails, actuator_efforts as {name: [rows]}. Body and rope counts must be the same in every row.
py::dict drain_arrays(BufferedRecorderSink& sink) {
    const std::vector<TickRecord> rows = sink.take();
    std::size_t bodies = 0;
    std::size_t ropes = 0;
    if (!rows.empty()) {
        bodies = rows.front().physics.bodies.size();
        ropes = rows.front().physics.ropes.size();
    }
    const auto count = static_cast<py::ssize_t>(rows.size());
    py::array_t<std::int64_t> time(count);
    py::array_t<std::int64_t> steps(count);
    py::array_t<double> tension({count, static_cast<py::ssize_t>(ropes)});
    auto time_view = time.mutable_unchecked<1>();
    auto steps_view = steps.mutable_unchecked<1>();
    auto tension_view = tension.mutable_unchecked<2>();
    for (std::size_t r = 0; r < rows.size(); ++r) {
        const TickRecord& row = rows[r];
        if (row.physics.bodies.size() != bodies || row.physics.ropes.size() != ropes) {
            throw std::invalid_argument("body or rope count changes between rows; drain as dicts instead");
        }
        const auto index = static_cast<py::ssize_t>(r);
        time_view(index) = row.time.count();
        steps_view(index) = row.physics.steps;
        for (std::size_t k = 0; k < ropes; ++k) {
            tension_view(index, static_cast<py::ssize_t>(k)) = row.physics.ropes[k].tension;
        }
    }
    py::dict out;
    out["time"] = time;
    out["steps"] = steps;
    out["body_position"] = body_array<3>(rows, bodies, [](const kernel::BodyState& b) -> const kernel::Vec3& {
        return b.position;
    });
    out["body_orientation"] = body_array<4>(rows, bodies, [](const kernel::BodyState& b) -> const kernel::Quat& {
        return b.orientation;
    });
    out["body_angular_velocity"] = body_array<3>(
        rows, bodies, [](const kernel::BodyState& b) -> const kernel::Vec3& { return b.angular_velocity; });
    out["body_linear_velocity"] = body_array<3>(
        rows, bodies, [](const kernel::BodyState& b) -> const kernel::Vec3& { return b.linear_velocity; });
    out["rope_tension"] = tension;
    out["pin_signals"] = series_arrays(rows, &TickRecord::pin_signals);
    out["rails"] = series_arrays(rows, &TickRecord::rails);
    out["actuator_efforts"] = series_arrays(rows, &TickRecord::actuator_efforts);
    return out;
}

// One coupling variable as the record's sample (REC-028): kind, value as float (NaN for none and payload) and the
// payload's canonical text (empty for a scalar), without building the Python payload object.
py::tuple coupling_sample_tuple(const kernel::CouplingSample& sample) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    if (std::holds_alternative<std::monostate>(sample.value)) {
        return py::make_tuple(sample.name, "none", nan, "");
    }
    if (const auto* real = std::get_if<double>(&sample.value)) {
        return py::make_tuple(sample.name, "real", *real, "");
    }
    if (const auto* integer = std::get_if<std::int64_t>(&sample.value)) {
        return py::make_tuple(sample.name, "integer", static_cast<double>(*integer), "");
    }
    if (const auto* level = std::get_if<bool>(&sample.value)) {
        double flag = 0.0;
        if (*level) {
            flag = 1.0;
        }
        return py::make_tuple(sample.name, "flag", flag, "");
    }
    return py::make_tuple(sample.name, "payload", nan, canonical_payload_text(sample.value));
}

py::list coupling_samples(const TickRecord& row) {
    py::list out;
    for (const kernel::CouplingSample& sample : row.coupling) {
        out.append(coupling_sample_tuple(sample));
    }
    return out;
}

// ===== Row blocks ==========================================================
// The layout the Python recorder fixes from its first row (`RowLayout`): a block ends where it changes.
struct RowShape {
    std::size_t bodies = 0;
    std::vector<std::size_t> joint_dofs;
    std::vector<std::size_t> constraint_rows;
    std::size_t members = 0;
    std::size_t ropes = 0;
    std::size_t transmissions = 0;
    std::size_t joint_coordinates = 0;
    std::size_t payloads = 0;
    std::array<std::vector<std::pair<std::string, std::string>>, 3> named;
    std::vector<std::size_t> coupling_order;  // indices of row.coupling in name order
    std::vector<std::string> coupling;        // names in name order

    bool operator==(const RowShape&) const = default;
};

std::array<const std::vector<kernel::SeriesSample>*, 3> named_groups(const TickRecord& row) {
    return {&row.pin_signals, &row.rails, &row.actuator_efforts};
}

RowShape row_shape(const TickRecord& row) {
    RowShape shape;
    const kernel::PhysicsOutputs& physics = row.physics;
    shape.bodies = physics.bodies.size();
    for (const kernel::JointForce& joint : physics.joints) {
        shape.joint_dofs.push_back(joint.generalized_force.size());
    }
    for (const kernel::ConstraintForce& constraint : physics.constraints) {
        shape.constraint_rows.push_back(constraint.force.size());
    }
    shape.members = physics.members.size();
    shape.ropes = physics.ropes.size();
    shape.transmissions = physics.transmissions.size();
    shape.joint_coordinates = physics.joint_positions.size();
    shape.payloads = physics.payloads.size();
    const auto groups = named_groups(row);
    for (std::size_t g = 0; g < groups.size(); ++g) {
        for (const kernel::SeriesSample& sample : *groups[g]) {
            shape.named[g].emplace_back(sample.name, sample.unit);
        }
    }
    for (std::size_t i = 0; i < row.coupling.size(); ++i) {
        shape.coupling_order.push_back(i);
    }
    std::stable_sort(shape.coupling_order.begin(), shape.coupling_order.end(),
                     [&row](std::size_t a, std::size_t b) { return row.coupling[a].name < row.coupling[b].name; });
    for (const std::size_t index : shape.coupling_order) {
        shape.coupling.push_back(row.coupling[index].name);
    }
    return shape;
}

template <typename T>
py::array_t<T> column(const std::vector<T>& values, const std::vector<py::ssize_t>& shape) {
    py::array_t<T> out(shape);
    std::copy(values.begin(), values.end(), out.mutable_data());
    return out;
}

py::array_t<bool> flags(const std::vector<std::uint8_t>& values, const std::vector<py::ssize_t>& shape) {
    py::array_t<bool> out(shape);
    bool* data = out.mutable_data();
    for (std::size_t i = 0; i < values.size(); ++i) {
        data[i] = values[i] != 0;
    }
    return out;
}

template <std::size_t N>
void append(std::vector<double>& out, const std::array<double, N>& values) {
    out.insert(out.end(), values.begin(), values.end());
}

std::int64_t contact_body(std::size_t index) {
    if (index > static_cast<std::size_t>(std::numeric_limits<std::int64_t>::max())) {
        return -1;
    }
    return static_cast<std::int64_t>(index);
}

std::int8_t coupling_kind(const kernel::CouplingValue& value) {
    if (std::holds_alternative<std::monostate>(value)) {
        return 0;
    }
    if (std::holds_alternative<double>(value)) {
        return 1;
    }
    if (std::holds_alternative<std::int64_t>(value)) {
        return 2;
    }
    if (std::holds_alternative<bool>(value)) {
        return 3;
    }
    return 4;
}

py::tuple sizes(const std::vector<std::size_t>& values) {
    py::tuple out(values.size());
    for (std::size_t i = 0; i < values.size(); ++i) {
        out[i] = values[i];
    }
    return out;
}

py::dict shape_dict(const RowShape& shape) {
    py::dict out;
    out["bodies"] = shape.bodies;
    out["joint_dofs"] = sizes(shape.joint_dofs);
    out["constraint_rows"] = sizes(shape.constraint_rows);
    out["members"] = shape.members;
    out["ropes"] = shape.ropes;
    out["transmissions"] = shape.transmissions;
    out["joint_coordinates"] = shape.joint_coordinates;
    out["payloads"] = shape.payloads;
    py::tuple named(shape.named.size());
    for (std::size_t g = 0; g < shape.named.size(); ++g) {
        py::tuple entries(shape.named[g].size());
        for (std::size_t i = 0; i < shape.named[g].size(); ++i) {
            entries[i] = py::make_tuple(shape.named[g][i].first, shape.named[g][i].second);
        }
        named[g] = entries;
    }
    out["named"] = named;
    py::tuple coupling(shape.coupling.size());
    for (std::size_t i = 0; i < shape.coupling.size(); ++i) {
        coupling[i] = shape.coupling[i];
    }
    out["coupling"] = coupling;
    return out;
}

// Rows [first, last) of one shape as columns, row-major, in the record's units and index conventions (contact body and
// payload carrier kWorldBody as -1); payload couplings carry their canonical text for the digest (REC-028).
py::dict row_block(const std::vector<TickRecord>& rows, std::size_t first, std::size_t last, const RowShape& shape) {
    const std::size_t n = last - first;
    const auto count = static_cast<py::ssize_t>(n);
    std::vector<std::int64_t> time;
    std::vector<std::int64_t> steps;
    std::array<std::vector<double>, 4> body;
    std::vector<double> joint_force;
    std::vector<double> reaction_moment;
    std::vector<double> reaction_force;
    std::vector<double> constraint_force;
    std::vector<double> translational_error;
    std::vector<double> rotational_error;
    std::vector<std::int64_t> contact_row;
    std::vector<std::int64_t> contact_tick;
    std::vector<std::int64_t> contact_a;
    std::vector<std::int64_t> contact_b;
    std::vector<double> contact_point;
    std::vector<double> contact_force;
    std::array<std::vector<double>, 4> member;
    std::vector<double> tension;
    std::vector<std::uint8_t> slack;
    std::vector<double> max_tension;
    std::vector<double> slip;
    std::vector<std::uint8_t> slipping;
    std::vector<double> shaft_load_torque;
    std::vector<double> transmission_force;
    std::vector<double> stretch;
    std::vector<std::int64_t> power_flow;
    std::vector<double> joint_positions;
    std::vector<double> drive_torque(n * shape.joint_coordinates, 0.0);
    std::vector<std::uint8_t> drive_driven(n * shape.joint_coordinates, 0);
    py::object drive_error = py::none();
    std::vector<std::int64_t> payload_body;
    std::vector<std::int64_t> payload_carrier;
    std::vector<std::uint8_t> payload_attached;
    std::vector<double> payload_force;
    std::array<std::vector<std::vector<double>>, 3> named;
    for (std::size_t g = 0; g < named.size(); ++g) {
        named[g].resize(shape.named[g].size());
    }
    const std::size_t couplings = shape.coupling.size();
    std::vector<std::vector<std::int8_t>> coupling_kinds(couplings);
    std::vector<std::vector<double>> coupling_values(couplings);
    std::vector<py::list> coupling_texts(couplings);
    std::vector<std::string> states;
    std::vector<std::int64_t> state_index;
    py::list events;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (std::size_t r = first; r < last; ++r) {
        const TickRecord& row = rows[r];
        const kernel::PhysicsOutputs& physics = row.physics;
        const auto local = static_cast<std::int64_t>(r - first);
        time.push_back(row.time.count());
        steps.push_back(physics.steps);
        for (const kernel::BodyState& b : physics.bodies) {
            append(body[0], b.position);
            append(body[1], b.orientation);
            append(body[2], b.angular_velocity);
            append(body[3], b.linear_velocity);
        }
        for (const kernel::JointForce& joint : physics.joints) {
            joint_force.insert(joint_force.end(), joint.generalized_force.begin(), joint.generalized_force.end());
            append(reaction_moment, joint.reaction.moment);
            append(reaction_force, joint.reaction.force);
        }
        for (const kernel::ConstraintForce& constraint : physics.constraints) {
            constraint_force.insert(constraint_force.end(), constraint.force.begin(), constraint.force.end());
            translational_error.push_back(constraint.translational_error);
            rotational_error.push_back(constraint.rotational_error);
        }
        for (const kernel::ContactForce& contact : physics.contacts) {
            contact_row.push_back(local);
            contact_tick.push_back(row.time.count());
            contact_a.push_back(contact_body(contact.body_a));
            contact_b.push_back(contact_body(contact.body_b));
            append(contact_point, contact.point);
            append(contact_force, contact.force);
        }
        for (const kernel::MemberEndLoads& m : physics.members) {
            append(member[0], m.start.moment);
            append(member[1], m.start.force);
            append(member[2], m.end.moment);
            append(member[3], m.end.force);
        }
        for (const kernel::RopeTension& rope : physics.ropes) {
            tension.push_back(rope.tension);
            slack.push_back(static_cast<std::uint8_t>(rope.slack));
            max_tension.push_back(rope.max_tension);
        }
        for (const kernel::TransmissionState& t : physics.transmissions) {
            slip.push_back(t.slip);
            slipping.push_back(static_cast<std::uint8_t>(t.slipping));
            shaft_load_torque.push_back(t.shaft_load_torque);
            transmission_force.push_back(t.force);
            stretch.push_back(t.stretch);
            power_flow.push_back(static_cast<std::int64_t>(t.power_flow));
        }
        joint_positions.insert(joint_positions.end(), physics.joint_positions.begin(), physics.joint_positions.end());
        const std::size_t base = (r - first) * shape.joint_coordinates;
        for (const kernel::JointDriveTorque& drive : physics.joint_drive_torques) {
            if (drive.joint >= shape.joint_coordinates) {
                if (drive_error.is_none()) {
                    drive_error = py::make_tuple(local, drive.joint, "outside");
                }
                continue;
            }
            if (drive_driven[base + drive.joint] != 0) {
                if (drive_error.is_none()) {
                    drive_error = py::make_tuple(local, drive.joint, "twice");
                }
                continue;
            }
            drive_torque[base + drive.joint] = drive.torque;
            drive_driven[base + drive.joint] = 1;
        }
        for (const kernel::PayloadState& payload : physics.payloads) {
            payload_body.push_back(static_cast<std::int64_t>(payload.body));
            std::int64_t carrier = -1;
            if (payload.carrier != kernel::kWorldBody) {
                carrier = static_cast<std::int64_t>(payload.carrier);
            }
            payload_carrier.push_back(carrier);
            payload_attached.push_back(static_cast<std::uint8_t>(payload.attached));
            append(payload_force, payload.force);
        }
        const auto groups = named_groups(row);
        for (std::size_t g = 0; g < groups.size(); ++g) {
            for (std::size_t i = 0; i < groups[g]->size(); ++i) {
                named[g][i].push_back((*groups[g])[i].value);
            }
        }
        for (std::size_t c = 0; c < couplings; ++c) {
            const kernel::CouplingValue& value = row.coupling[shape.coupling_order[c]].value;
            const std::int8_t kind = coupling_kind(value);
            coupling_kinds[c].push_back(kind);
            double scalar = nan;
            if (const auto* real = std::get_if<double>(&value)) {
                scalar = *real;
            } else if (const auto* integer = std::get_if<std::int64_t>(&value)) {
                scalar = static_cast<double>(*integer);
            } else if (const auto* level = std::get_if<bool>(&value)) {
                scalar = 0.0;
                if (*level) {
                    scalar = 1.0;
                }
            }
            coupling_values[c].push_back(scalar);
            if (kind == 4) {
                coupling_texts[c].append(py::str(canonical_payload_text(value)));
            } else {
                coupling_texts[c].append(py::str(""));
            }
        }
        std::size_t state = states.size();
        for (std::size_t s = 0; s < states.size(); ++s) {
            if (states[s] == row.controller_state) {
                state = s;
                break;
            }
        }
        if (state == states.size()) {
            states.push_back(row.controller_state);
        }
        state_index.push_back(static_cast<std::int64_t>(state));
        for (const kernel::RecordedEvent& event : row.events) {
            events.append(py::make_tuple(local, event.time.count(), event.source, event.kind, event.detail));
        }
    }
    const auto bodies = static_cast<py::ssize_t>(shape.bodies);
    const auto joints = static_cast<py::ssize_t>(shape.joint_dofs.size());
    const auto constraints = static_cast<py::ssize_t>(shape.constraint_rows.size());
    const auto members = static_cast<py::ssize_t>(shape.members);
    const auto ropes = static_cast<py::ssize_t>(shape.ropes);
    const auto transmissions = static_cast<py::ssize_t>(shape.transmissions);
    const auto coordinates = static_cast<py::ssize_t>(shape.joint_coordinates);
    const auto payloads = static_cast<py::ssize_t>(shape.payloads);
    const auto contacts = static_cast<py::ssize_t>(contact_row.size());
    std::size_t dofs = 0;
    for (const std::size_t d : shape.joint_dofs) {
        dofs += d;
    }
    std::size_t constraint_rows = 0;
    for (const std::size_t c : shape.constraint_rows) {
        constraint_rows += c;
    }
    py::dict out;
    out["layout"] = shape_dict(shape);
    out["time"] = column(time, {count});
    out["steps"] = column(steps, {count});
    out["body_position"] = column(body[0], {count, bodies, 3});
    out["body_orientation"] = column(body[1], {count, bodies, 4});
    out["body_angular_velocity"] = column(body[2], {count, bodies, 3});
    out["body_linear_velocity"] = column(body[3], {count, bodies, 3});
    out["joint_force"] = column(joint_force, {count, static_cast<py::ssize_t>(dofs)});
    out["reaction_moment"] = column(reaction_moment, {count, joints, 3});
    out["reaction_force"] = column(reaction_force, {count, joints, 3});
    out["constraint_force"] = column(constraint_force, {count, static_cast<py::ssize_t>(constraint_rows)});
    out["translational_error"] = column(translational_error, {count, constraints});
    out["rotational_error"] = column(rotational_error, {count, constraints});
    out["contact_row"] = column(contact_row, {contacts});
    out["contact_tick"] = column(contact_tick, {contacts});
    out["contact_body_a"] = column(contact_a, {contacts});
    out["contact_body_b"] = column(contact_b, {contacts});
    out["contact_point"] = column(contact_point, {contacts, 3});
    out["contact_force"] = column(contact_force, {contacts, 3});
    out["member_start_moment"] = column(member[0], {count, members, 3});
    out["member_start_force"] = column(member[1], {count, members, 3});
    out["member_end_moment"] = column(member[2], {count, members, 3});
    out["member_end_force"] = column(member[3], {count, members, 3});
    out["rope_tension"] = column(tension, {count, ropes});
    out["rope_slack"] = flags(slack, {count, ropes});
    out["rope_max_tension"] = column(max_tension, {count, ropes});
    out["transmission_slip"] = column(slip, {count, transmissions});
    out["transmission_slipping"] = flags(slipping, {count, transmissions});
    out["transmission_shaft_load_torque"] = column(shaft_load_torque, {count, transmissions});
    out["transmission_force"] = column(transmission_force, {count, transmissions});
    out["transmission_stretch"] = column(stretch, {count, transmissions});
    out["transmission_power_flow"] = column(power_flow, {count, transmissions});
    out["joint_positions"] = column(joint_positions, {count, coordinates});
    out["drive_torque"] = column(drive_torque, {count, coordinates});
    out["drive_driven"] = flags(drive_driven, {count, coordinates});
    out["drive_error"] = drive_error;
    out["payload_body"] = column(payload_body, {count, payloads});
    out["payload_carrier"] = column(payload_carrier, {count, payloads});
    out["payload_attached"] = flags(payload_attached, {count, payloads});
    out["payload_force"] = column(payload_force, {count, payloads, 3});
    py::tuple named_columns(named.size());
    for (std::size_t g = 0; g < named.size(); ++g) {
        py::tuple group(named[g].size());
        for (std::size_t i = 0; i < named[g].size(); ++i) {
            group[i] = column(named[g][i], {count});
        }
        named_columns[g] = group;
    }
    out["named"] = named_columns;
    py::tuple coupling(couplings);
    for (std::size_t c = 0; c < couplings; ++c) {
        coupling[c] = py::make_tuple(shape.coupling[c], column(coupling_kinds[c], {count}),
                                     column(coupling_values[c], {count}), coupling_texts[c]);
    }
    out["coupling"] = coupling;
    py::tuple state_names(states.size());
    for (std::size_t s = 0; s < states.size(); ++s) {
        state_names[s] = states[s];
    }
    out["states"] = state_names;
    out["state_index"] = column(state_index, {count});
    out["events"] = events;
    return out;
}

// A Python callback receives its own copy of each row (REC-020); the pybind11 function wrapper takes the GIL.
TickCallback copying_callback(std::function<void(TickRecord)> callback) {
    return [callback = std::move(callback)](const TickRecord& row) { callback(row); };
}

}  // namespace

py::list row_blocks(const std::vector<TickRecord>& rows) {
    py::list out;
    std::size_t first = 0;
    while (first < rows.size()) {
        const RowShape shape = row_shape(rows[first]);
        std::size_t last = first + 1;
        while (last < rows.size() && row_shape(rows[last]) == shape) {
            ++last;
        }
        out.append(row_block(rows, first, last, shape));
        first = last;
    }
    return out;
}

void bind_recorder(py::module_& m) {
    py::class_<kernel::SeriesSample>(m, "SeriesSample")
        .def(py::init<>())
        .def_readwrite("name", &kernel::SeriesSample::name)
        .def_readwrite("unit", &kernel::SeriesSample::unit)
        .def_readwrite("value", &kernel::SeriesSample::value);
    py::class_<kernel::RecordedEvent>(m, "RecordedEvent")
        .def(py::init<>())
        .def_readwrite("time", &kernel::RecordedEvent::time)
        .def_readwrite("source", &kernel::RecordedEvent::source)
        .def_readwrite("kind", &kernel::RecordedEvent::kind)
        .def_readwrite("detail", &kernel::RecordedEvent::detail);
    py::class_<TickRecord>(m, "TickRecord", "One recorder row per physics tick (KER-009, REC-011).")
        .def(py::init<>())
        .def_readwrite("time", &TickRecord::time)
        .def_readwrite("physics", &TickRecord::physics)
        .def_readwrite("pin_signals", &TickRecord::pin_signals)
        .def_readwrite("rails", &TickRecord::rails)
        .def_readwrite("actuator_efforts", &TickRecord::actuator_efforts)
        .def_readwrite("controller_state", &TickRecord::controller_state)
        .def_readwrite("events", &TickRecord::events)
        .def("to_dict", &row_dict, py::arg("coupling") = true,
             "The row as plain Python values; coupling=False leaves out the coupling column.")
        .def("coupling_samples", &coupling_samples,
             "[(name, kind, value, canonical text)] in row order: the recorder's coupling samples (REC-028).")
        .def(
            "set_coupling",
            [](TickRecord& row, const std::vector<std::pair<std::string, py::object>>& samples) {
                row.coupling.clear();
                for (const auto& [name, value] : samples) {
                    kernel::CouplingValue converted;
                    if (!value.is_none()) {
                        converted = coupling_from_python(value);
                    }
                    row.coupling.push_back(kernel::CouplingSample{name, std::move(converted)});
                }
            },
            py::arg("samples"), "Replaces the coupling column with [(name, value)], values as a coupling writer takes them.");
    m.def(
        "canonical_payload_text",
        [](const py::handle& value) { return canonical_object_text(value); }, py::arg("value"),
        "The canonical JSON text payload_digest hashes, for a bound payload object; None for anything else.");
    m.def("python_float_repr", &python_float_repr, py::arg("value"),
          "The float text the canonical form uses: Python's repr, built in C++.");
    py::class_<SubscriptionId>(m, "SubscriptionId")
        .def(py::init<>())
        .def(py::init<std::uint64_t>(), py::arg("value"))
        .def("value", &SubscriptionId::value)
        .def("__eq__", [](SubscriptionId a, SubscriptionId b) { return a == b; })
        .def("__hash__", [](SubscriptionId id) { return py::hash(py::int_(id.value())); });

    py::class_<RecorderSink, PyRecorderSink, py::smart_holder>(
        m, "RecorderSink", "Where the kernel streams each tick (KER-022); subclass it in Python to receive rows.")
        .def(py::init<>())
        .def("write_row", &RecorderSink::write_row, py::arg("row"))
        .def("subscribe", &RecorderSink::subscribe, py::arg("callback"))
        .def("unsubscribe", &RecorderSink::unsubscribe, py::arg("id"));

    py::class_<kernel::NullRecorderSink, RecorderSink, py::smart_holder>(m, "NullRecorderSink")
        .def(py::init<>())
        .def(
            "subscribe",
            [](kernel::NullRecorderSink& sink, std::function<void(TickRecord)> callback) {
                return sink.subscribe(copying_callback(std::move(callback)));
            },
            py::arg("callback"))
        .def_property_readonly("rows_written", &kernel::NullRecorderSink::rows_written)
        .def_property_readonly("subscriber_count", &kernel::NullRecorderSink::subscriber_count);

    py::class_<BufferedRecorderSink, RecorderSink, py::smart_holder>(
        m, "BufferedRecorderSink", "Buffers rows for drain_dicts() or drain_arrays(); forwards them to subscribers.")
        .def(py::init<>())
        .def(
            "subscribe",
            [](BufferedRecorderSink& sink, std::function<void(TickRecord)> callback) {
                return sink.subscribe(copying_callback(std::move(callback)));
            },
            py::arg("callback"), "Calls callback(row) inside each write_row, in subscription order (REC-019).")
        .def_property_readonly("pending", &BufferedRecorderSink::pending)
        .def_property_readonly("subscriber_count", &BufferedRecorderSink::subscriber_count)
        .def("drain_dicts", &drain_dicts, "Removes and returns the buffered rows as dicts, oldest first.")
        .def("drain_arrays", &drain_arrays, "Removes and returns the buffered rows as numpy columns.");
}

}  // namespace mechsim::bindings
