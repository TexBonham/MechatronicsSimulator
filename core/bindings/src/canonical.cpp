#include "canonical.hpp"

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <variant>
#include <vector>

#include "mechsim/kernel/physics_party.hpp"
#include "mechsim/kernel/physics_types.hpp"
#include "mechsim/pins/pins.hpp"
#include "mechsim/signals/operator_link.hpp"
#include "mechsim/signals/signal_layer.hpp"

namespace py = pybind11;

namespace mechsim::bindings {

namespace {

// Each struct writes its bound Python fields in name order (the order `sorted(dir(value))` gives): the canonical
// form is the Python one, so a field added to a binding needs its line here; the oracle test catches a mismatch.
void write(std::string& out, double value);
void write(std::string& out, bool value);
void write(std::string& out, const std::string& value);
void write(std::string& out, kernel::ModelChangeKind value);
void write(std::string& out, kernel::ModelChangeSource value);
void write(std::string& out, kernel::PowerFlow value);
void write(std::string& out, const kernel::Wrench& value);
void write(std::string& out, const kernel::BodyState& value);
void write(std::string& out, const kernel::JointForce& value);
void write(std::string& out, const kernel::ConstraintForce& value);
void write(std::string& out, const kernel::ContactForce& value);
void write(std::string& out, const kernel::MemberEndLoads& value);
void write(std::string& out, const kernel::RopeTension& value);
void write(std::string& out, const kernel::ModelChangeEvent& value);
void write(std::string& out, const kernel::TransmissionState& value);
void write(std::string& out, const kernel::PayloadState& value);
void write(std::string& out, const kernel::JointDriveTorque& value);
void write(std::string& out, const kernel::PhysicsOutputs& value);
void write(std::string& out, const kernel::BodyWrench& value);
void write(std::string& out, const kernel::JointDrive& value);
void write(std::string& out, const kernel::PhysicsInputs& value);
void write(std::string& out, const kernel::ModelChangeRequest& value);
void write(std::string& out, const kernel::ModelChangeRequests& value);
void write(std::string& out, pins::PeripheralResetCause value);
void write(std::string& out, const pins::BusRequest& value);
void write(std::string& out, const pins::BusReply& value);
void write(std::string& out, const pins::BusImage& value);
void write(std::string& out, const pins::BusLogEntry& value);
void write(std::string& out, const pins::PinInputs& value);
void write(std::string& out, const pins::EventLogEntry& value);
void write(std::string& out, const pins::PinOutputs& value);
void write(std::string& out, const pins::PowerRail& value);
void write(std::string& out, const signals::OperatorMessage& value);
void write(std::string& out, const signals::StatusMessage& value);
void write(std::string& out, const signals::OperatorCommands& value);
void write(std::string& out, const signals::ExternalInputs& value);

template <typename T>
    requires(std::is_integral_v<T> && !std::is_same_v<T, bool>)
void write(std::string& out, T value) {
    std::array<char, 32> buffer{};
    const std::to_chars_result result = std::to_chars(buffer.data(), buffer.data() + buffer.size(), value);
    out.append(buffer.data(), result.ptr);
}

template <typename T, std::size_t N>
void write(std::string& out, const std::array<T, N>& values) {
    out += '[';
    for (std::size_t i = 0; i < N; ++i) {
        if (i > 0) {
            out += ',';
        }
        write(out, values[i]);
    }
    out += ']';
}

template <typename T>
void write(std::string& out, const std::vector<T>& values) {
    out += '[';
    for (std::size_t i = 0; i < values.size(); ++i) {
        if (i > 0) {
            out += ',';
        }
        write(out, values[i]);
    }
    out += ']';
}

class Object {
public:
    explicit Object(std::string& out) : out_(out) {
        out_ += '{';
    }
    Object(const Object&) = delete;
    Object& operator=(const Object&) = delete;
    Object(Object&&) = delete;
    Object& operator=(Object&&) = delete;
    ~Object() {
        out_ += '}';
    }

    template <typename T>
    Object& field(std::string_view name, const T& value) {
        if (!first_) {
            out_ += ',';
        }
        first_ = false;
        out_ += '"';
        out_ += name;
        out_ += "\":";
        write(out_, value);
        return *this;
    }

private:
    std::string& out_;
    bool first_ = true;
};

void append_hex4(std::string& out, std::uint32_t unit) {
    constexpr std::string_view digits = "0123456789abcdef";
    out += "\\u";
    out += digits[(unit >> 12U) & 0xFU];
    out += digits[(unit >> 8U) & 0xFU];
    out += digits[(unit >> 4U) & 0xFU];
    out += digits[unit & 0xFU];
}

[[noreturn]] void not_utf8() {
    throw std::invalid_argument("coupling payload text is not UTF-8");
}

// One strictly decoded UTF-8 code point (what Python's str conversion accepts), advancing `i`.
std::uint32_t decode(const std::string& text, std::size_t& i) {
    const auto lead = static_cast<std::uint8_t>(text[i]);
    std::size_t extra = 0;
    std::uint32_t point = 0;
    std::uint32_t minimum = 0;
    if (lead < 0x80U) {
        ++i;
        return lead;
    }
    if (lead >= 0xC2U && lead <= 0xDFU) {
        extra = 1;
        point = lead & 0x1FU;
        minimum = 0x80U;
    } else if (lead >= 0xE0U && lead <= 0xEFU) {
        extra = 2;
        point = lead & 0x0FU;
        minimum = 0x800U;
    } else if (lead >= 0xF0U && lead <= 0xF4U) {
        extra = 3;
        point = lead & 0x07U;
        minimum = 0x10000U;
    } else {
        not_utf8();
    }
    if (i + extra >= text.size()) {
        not_utf8();
    }
    for (std::size_t k = 1; k <= extra; ++k) {
        const auto next = static_cast<std::uint8_t>(text[i + k]);
        if ((next & 0xC0U) != 0x80U) {
            not_utf8();
        }
        point = (point << 6U) | (next & 0x3FU);
    }
    if (point < minimum || point > 0x10FFFFU || (point >= 0xD800U && point <= 0xDFFFU)) {
        not_utf8();
    }
    i += extra + 1;
    return point;
}

// json.dumps with ensure_ascii: printable ASCII verbatim, the short escapes, everything else \uXXXX (surrogate pairs
// above the BMP).
void write_string(std::string& out, const std::string& text) {
    out += '"';
    std::size_t i = 0;
    while (i < text.size()) {
        const std::uint32_t point = decode(text, i);
        if (point == '"') {
            out += "\\\"";
        } else if (point == '\\') {
            out += "\\\\";
        } else if (point == '\n') {
            out += "\\n";
        } else if (point == '\r') {
            out += "\\r";
        } else if (point == '\t') {
            out += "\\t";
        } else if (point == '\b') {
            out += "\\b";
        } else if (point == '\f') {
            out += "\\f";
        } else if (point >= 0x20U && point <= 0x7EU) {
            out += static_cast<char>(point);
        } else if (point >= 0x10000U) {
            const std::uint32_t offset = point - 0x10000U;
            append_hex4(out, 0xD800U | (offset >> 10U));
            append_hex4(out, 0xDC00U | (offset & 0x3FFU));
        } else {
            append_hex4(out, point);
        }
    }
    out += '"';
}

template <typename Enum>
void write_enum(std::string& out, Enum value) {
    write_string(out, py::str(py::cast(value)).cast<std::string>());
}

void write(std::string& out, double value) {
    out += '"';
    out += python_float_repr(value);
    out += '"';
}

void write(std::string& out, bool value) {
    if (value) {
        out += "true";
    } else {
        out += "false";
    }
}

void write(std::string& out, const std::string& value) {
    write_string(out, value);
}

void write(std::string& out, kernel::ModelChangeKind value) {
    write_enum(out, value);
}

void write(std::string& out, kernel::ModelChangeSource value) {
    write_enum(out, value);
}

void write(std::string& out, kernel::PowerFlow value) {
    write_enum(out, value);
}

void write(std::string& out, const kernel::Wrench& value) {
    Object(out).field("force", value.force).field("moment", value.moment);
}

void write(std::string& out, const kernel::BodyState& value) {
    Object(out)
        .field("angular_velocity", value.angular_velocity)
        .field("linear_velocity", value.linear_velocity)
        .field("orientation", value.orientation)
        .field("position", value.position);
}

void write(std::string& out, const kernel::JointForce& value) {
    Object(out).field("generalized_force", value.generalized_force).field("reaction", value.reaction);
}

void write(std::string& out, const kernel::ConstraintForce& value) {
    Object(out)
        .field("force", value.force)
        .field("rotational_error", value.rotational_error)
        .field("translational_error", value.translational_error);
}

void write(std::string& out, const kernel::ContactForce& value) {
    Object(out)
        .field("body_a", value.body_a)
        .field("body_b", value.body_b)
        .field("force", value.force)
        .field("point", value.point);
}

void write(std::string& out, const kernel::MemberEndLoads& value) {
    Object(out).field("end", value.end).field("start", value.start);
}

void write(std::string& out, const kernel::RopeTension& value) {
    Object(out).field("max_tension", value.max_tension).field("slack", value.slack).field("tension", value.tension);
}

void write(std::string& out, const kernel::ModelChangeEvent& value) {
    Object(out)
        .field("index", value.index)
        .field("kind", value.kind)
        .field("source", value.source)
        .field("value", value.value);
}

void write(std::string& out, const kernel::TransmissionState& value) {
    Object(out)
        .field("force", value.force)
        .field("power_flow", value.power_flow)
        .field("shaft_load_torque", value.shaft_load_torque)
        .field("slip", value.slip)
        .field("slipping", value.slipping)
        .field("stretch", value.stretch);
}

void write(std::string& out, const kernel::PayloadState& value) {
    Object(out)
        .field("attached", value.attached)
        .field("body", value.body)
        .field("carrier", value.carrier)
        .field("force", value.force);
}

void write(std::string& out, const kernel::JointDriveTorque& value) {
    Object(out).field("joint", value.joint).field("torque", value.torque);
}

void write(std::string& out, const kernel::PhysicsOutputs& value) {
    Object(out)
        .field("bodies", value.bodies)
        .field("constraints", value.constraints)
        .field("contacts", value.contacts)
        .field("joint_drive_torques", value.joint_drive_torques)
        .field("joint_positions", value.joint_positions)
        .field("joints", value.joints)
        .field("members", value.members)
        .field("model_changes", value.model_changes)
        .field("payloads", value.payloads)
        .field("ropes", value.ropes)
        .field("steps", value.steps)
        .field("transmissions", value.transmissions);
}

void write(std::string& out, const kernel::BodyWrench& value) {
    Object(out).field("body", value.body).field("wrench", value.wrench);
}

void write(std::string& out, const kernel::JointDrive& value) {
    Object(out)
        .field("damping", value.damping)
        .field("enabled", value.enabled)
        .field("joint", value.joint)
        .field("rest", value.rest)
        .field("stiffness", value.stiffness);
}

void write(std::string& out, const kernel::PhysicsInputs& value) {
    Object(out)
        .field("body_wrenches", value.body_wrenches)
        .field("generalized_forces", value.generalized_forces)
        .field("joint_drives", value.joint_drives);
}

void write(std::string& out, const kernel::ModelChangeRequest& value) {
    Object(out).field("index", value.index).field("kind", value.kind).field("value", value.value);
}

void write(std::string& out, const kernel::ModelChangeRequests& value) {
    Object(out).field("requests", value.requests).field("sequence", value.sequence);
}

void write(std::string& out, pins::PeripheralResetCause value) {
    write_enum(out, value);
}

void write(std::string& out, const pins::BusRequest& value) {
    Object(out)
        .field("bus", value.bus)
        .field("device", value.device)
        .field("read_count", value.read_count)
        .field("tag", value.tag)
        .field("write", value.write)
        .field("write_count", value.write_count);
}

void write(std::string& out, const pins::BusReply& value) {
    Object(out)
        .field("bus", value.bus)
        .field("device", value.device)
        .field("read", value.read)
        .field("read_count", value.read_count)
        .field("status", value.status)
        .field("tag", value.tag);
}

void write(std::string& out, const pins::BusImage& value) {
    Object(out)
        .field("bus", value.bus)
        .field("device", value.device)
        .field("nack", value.nack)
        .field("registers", value.registers);
}

void write(std::string& out, const pins::BusLogEntry& value) {
    Object(out)
        .field("bus", value.bus)
        .field("count", value.count)
        .field("data", value.data)
        .field("device", value.device)
        .field("read", value.read)
        .field("reg", value.reg);
}

void write(std::string& out, const pins::PinInputs& value) {
    Object(out)
        .field("adc_sample", value.adc_sample)
        .field("bus_image", value.bus_image)
        .field("bus_image_count", value.bus_image_count)
        .field("bus_refused_bus", value.bus_refused_bus)
        .field("bus_refused_count", value.bus_refused_count)
        .field("bus_refused_device", value.bus_refused_device)
        .field("bus_refused_tag", value.bus_refused_tag)
        .field("bus_reply", value.bus_reply)
        .field("bus_reply_count", value.bus_reply_count)
        .field("counter_delta", value.counter_delta)
        .field("digital_in", value.digital_in)
        .field("frame_read_done", value.frame_read_done)
        .field("frame_ready", value.frame_ready)
        .field("frame_value", value.frame_value)
        .field("frame_word", value.frame_word)
        .field("uart_rx", value.uart_rx)
        .field("uart_rx_count", value.uart_rx_count);
}

void write(std::string& out, const pins::EventLogEntry& value) {
    Object(out).field("arg", value.arg).field("code", value.code);
}

void write(std::string& out, const pins::PinOutputs& value) {
    Object(out)
        .field("bus_log", value.bus_log)
        .field("bus_log_count", value.bus_log_count)
        .field("bus_request", value.bus_request)
        .field("bus_request_count", value.bus_request_count)
        .field("digital_out", value.digital_out)
        .field("direction", value.direction)
        .field("enable", value.enable)
        .field("event_count", value.event_count)
        .field("event_log", value.event_log)
        .field("fault_code", value.fault_code)
        .field("frame_read", value.frame_read)
        .field("peripheral_epoch", value.peripheral_epoch)
        .field("peripheral_reset_cause", value.peripheral_reset_cause)
        .field("state_code", value.state_code)
        .field("step_count", value.step_count)
        .field("uart_tx", value.uart_tx)
        .field("uart_tx_count", value.uart_tx_count);
}

void write(std::string& out, const pins::PowerRail& value) {
    Object(out).field("name", value.name).field("on", value.on).field("voltage", value.voltage);
}

void write(std::string& out, const signals::OperatorMessage& value) {
    Object(out).field("fields", value.fields).field("name", value.name);
}

void write(std::string& out, const signals::StatusMessage& value) {
    Object(out).field("label", value.label).field("message", value.message);
}

void write(std::string& out, const signals::OperatorCommands& value) {
    Object(out).field("messages", value.messages).field("sequence", value.sequence);
}

// std::map orders UTF-8 keys by bytes, which is code point order, the order Python's sorted() gives.
void write(std::string& out, const signals::ExternalInputs& value) {
    out += '{';
    bool first = true;
    for (const auto& [name, level] : value) {
        if (!first) {
            out += ',';
        }
        first = false;
        write_string(out, name);
        out += ':';
        write(out, level);
    }
    out += '}';
}

template <typename T>
const T* payload_if(const kernel::PayloadPtr& payload) {
    const auto* typed = dynamic_cast<const kernel::TypedPayload<T>*>(payload.get());
    if (typed == nullptr) {
        return nullptr;
    }
    return &typed->get();
}

template <typename T>
bool write_payload(std::string& out, const kernel::PayloadPtr& payload) {
    const T* typed = payload_if<T>(payload);
    if (typed == nullptr) {
        return false;
    }
    write(out, *typed);
    return true;
}

template <typename T>
bool write_object(std::string& out, const py::handle& value) {
    if (!py::isinstance<T>(value)) {
        return false;
    }
    write(out, value.cast<const T&>());
    return true;
}

}  // namespace

// Python's float repr (format_float_short, mode 'r'): the shortest round-trip digits, positional when the decimal
// exponent decpt (value = 0.d1d2... x 10^decpt) lies in (-4, 16], else d[.ddd]e+XX with at least two exponent digits.
// std::to_chars without a precision gives the same shortest, closest digits.
std::string python_float_repr(double value) {
    if (std::isnan(value)) {
        return "nan";
    }
    if (std::isinf(value)) {
        if (value < 0.0) {
            return "-inf";
        }
        return "inf";
    }
    std::array<char, 64> buffer{};
    const std::to_chars_result result =
        std::to_chars(buffer.data(), buffer.data() + buffer.size(), value, std::chars_format::scientific);
    const std::string_view text(buffer.data(), static_cast<std::size_t>(result.ptr - buffer.data()));
    std::string out;
    std::size_t at = 0;
    if (text[0] == '-') {
        out += '-';
        at = 1;
    }
    const std::size_t e = text.find('e');
    std::string digits;
    for (std::size_t i = at; i < e; ++i) {
        if (text[i] != '.') {
            digits += text[i];
        }
    }
    int exponent = 0;
    const char* exponent_begin = text.data() + e + 1;
    if (*exponent_begin == '+') {
        ++exponent_begin;
    }
    std::from_chars(exponent_begin, text.data() + text.size(), exponent);
    const int decpt = exponent + 1;
    const auto count = static_cast<int>(digits.size());
    if (decpt <= -4 || decpt > 16) {
        out += digits[0];
        if (count > 1) {
            out += '.';
            out.append(digits, 1);
        }
        out += 'e';
        if (exponent < 0) {
            out += '-';
        } else {
            out += '+';
        }
        int magnitude = exponent;
        if (magnitude < 0) {
            magnitude = -magnitude;
        }
        if (magnitude < 10) {
            out += '0';
        }
        out += std::to_string(magnitude);
        return out;
    }
    if (decpt <= 0) {
        out += "0.";
        out.append(static_cast<std::size_t>(-decpt), '0');
        out += digits;
        return out;
    }
    if (decpt >= count) {
        out += digits;
        out.append(static_cast<std::size_t>(decpt - count), '0');
        out += ".0";
        return out;
    }
    out.append(digits, 0, static_cast<std::size_t>(decpt));
    out += '.';
    out.append(digits, static_cast<std::size_t>(decpt));
    return out;
}

std::string canonical_payload_text(const kernel::CouplingValue& value) {
    const auto* payload = std::get_if<kernel::PayloadPtr>(&value);
    if (payload == nullptr || *payload == nullptr) {
        throw std::invalid_argument("canonical text is for coupling payloads only");
    }
    std::string out;
    out.reserve(4096);
    if (write_payload<kernel::PhysicsOutputs>(out, *payload) || write_payload<kernel::PhysicsInputs>(out, *payload) ||
        write_payload<pins::PinInputs>(out, *payload) || write_payload<pins::PinOutputs>(out, *payload) ||
        write_payload<std::vector<pins::PowerRail>>(out, *payload) ||
        write_payload<std::vector<signals::StatusMessage>>(out, *payload) ||
        write_payload<signals::ExternalInputs>(out, *payload) ||
        write_payload<signals::OperatorCommands>(out, *payload) ||
        write_payload<kernel::ModelChangeRequests>(out, *payload)) {
        return out;
    }
    throw std::invalid_argument("coupling payload '" + std::string((*payload)->kind()) + "' has no Python form");
}

std::optional<std::string> canonical_object_text(const py::handle& value) {
    std::string out;
    if (write_object<kernel::PhysicsOutputs>(out, value) || write_object<kernel::PhysicsInputs>(out, value) ||
        write_object<pins::PinInputs>(out, value) || write_object<pins::PinOutputs>(out, value) ||
        write_object<signals::OperatorCommands>(out, value) || write_object<kernel::ModelChangeRequests>(out, value)) {
        return out;
    }
    return std::nullopt;
}

}  // namespace mechsim::bindings
