#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "bindings.hpp"
#include "mechsim/kernel/physics_types.hpp"
#include "mechsim/signals/component_base.hpp"
#include "mechsim/signals/pin_binding.hpp"
#include "mechsim/signals/power_rail.hpp"
#include "mechsim/signals/signal_component.hpp"
#include "mechsim/signals/signal_name.hpp"

namespace py = pybind11;

namespace mechsim::bindings {

namespace {

using signals::PhysicalState;
using signals::SignalComponent;

std::vector<std::string> copy_names(std::span<const std::string> view) {
    return {view.begin(), view.end()};
}

// The Python tier (ADR 0005, SIG-030): derives from PythonSlowPathComponent so a Python plugin is a SignalComponent.
// Spans handed to C++ callers point into members refreshed on each call.
class PySignalComponent : public signals::PythonSlowPathComponent, public py::trampoline_self_life_support {
public:
    [[nodiscard]] std::string_view instance_name() const override {
        instance_ = call_override<std::string>(this, "instance_name");
        return instance_;
    }

    [[nodiscard]] std::span<const std::string> inputs() const override {
        inputs_ = call_override<std::vector<std::string>>(this, "inputs");
        return inputs_;
    }

    [[nodiscard]] std::span<const std::string> outputs() const override {
        outputs_ = call_override<std::vector<std::string>>(this, "outputs");
        return outputs_;
    }

    void sample(const PhysicalState& state) override { call_override<void>(this, "sample", PhysicalState(state)); }

    void set_inputs(std::span<const double> values) override {
        call_override<void>(this, "set_inputs", std::vector<double>(values.begin(), values.end()));
    }

    void latch_outputs() override { call_override<void>(this, "latch_outputs"); }

    [[nodiscard]] std::span<const double> output_values() const override {
        output_values_ = call_override<std::vector<double>>(this, "output_values");
        return output_values_;
    }

    void inject(const signals::FailureInjection& injection) override {
        call_override<void>(this, "inject", signals::FailureInjection(injection));
    }

    void start(const signals::ComponentClock& clock) override {
        const py::gil_scoped_acquire gil;
        if (static_cast<bool>(py::get_override(static_cast<const SignalComponent*>(this), "start"))) {
            call_override<void>(this, "start", signals::ComponentClock(clock));
        }
    }

    void begin_tick(kernel::SimTime t) override {
        const py::gil_scoped_acquire gil;
        if (static_cast<bool>(py::get_override(static_cast<const SignalComponent*>(this), "begin_tick"))) {
            call_override<void>(this, "begin_tick", t);
        }
    }

    // Optional, as in C++: a Python component that asks physics for no joint drive and raises no approximation line
    // defines neither; one that does is collected by the layer exactly as a built-in is (SIG-030).
    [[nodiscard]] std::span<const kernel::JointDrive> joint_drives() const override {
        const py::gil_scoped_acquire gil;
        if (!static_cast<bool>(py::get_override(static_cast<const SignalComponent*>(this), "joint_drives"))) {
            drives_.clear();
            return drives_;
        }
        drives_ = call_override<std::vector<kernel::JointDrive>>(this, "joint_drives");
        return drives_;
    }

    [[nodiscard]] std::vector<std::string> take_notes() override {
        const py::gil_scoped_acquire gil;
        if (!static_cast<bool>(py::get_override(static_cast<const SignalComponent*>(this), "take_notes"))) {
            return {};
        }
        return call_override<std::vector<std::string>>(this, "take_notes");
    }

private:
    mutable std::string instance_;
    mutable std::vector<std::string> inputs_;
    mutable std::vector<std::string> outputs_;
    mutable std::vector<double> output_values_;
    mutable std::vector<kernel::JointDrive> drives_;
};

// One tick of a component through the C++ interface, in the signals/CLAUDE.md order: sample, set_inputs,
// latch_outputs, output_values. Both plugin tiers run through this same path for the shared tests (SIG-030).
std::vector<double> component_tick(SignalComponent& component, const PhysicalState& state,
                                   const std::vector<double>& inputs) {
    component.sample(state);
    component.set_inputs(inputs);
    component.latch_outputs();
    const std::span<const double> values = component.output_values();
    return {values.begin(), values.end()};
}

void bind_pins(py::module_& m) {
    py::enum_<signals::PeripheralMode>(m, "PeripheralMode")
        .value("digital_input", signals::PeripheralMode::digital_input)
        .value("digital_output", signals::PeripheralMode::digital_output)
        .value("counter_input", signals::PeripheralMode::counter_input)
        .value("adc_input", signals::PeripheralMode::adc_input)
        .value("pulse_output", signals::PeripheralMode::pulse_output)
        .value("uart_rx", signals::PeripheralMode::uart_rx)
        .value("uart_tx", signals::PeripheralMode::uart_tx)
        .value("i2c_scl", signals::PeripheralMode::i2c_scl)
        .value("i2c_sda", signals::PeripheralMode::i2c_sda)
        .value("spi_sck", signals::PeripheralMode::spi_sck)
        .value("spi_mosi", signals::PeripheralMode::spi_mosi)
        .value("spi_miso", signals::PeripheralMode::spi_miso)
        .value("spi_cs", signals::PeripheralMode::spi_cs);
    py::enum_<signals::BusKind>(m, "BusKind")
        .value("i2c", signals::BusKind::i2c)
        .value("spi", signals::BusKind::spi);
    py::class_<signals::BusPin>(m, "BusPin")
        .def(py::init([](std::string pin, signals::PeripheralMode mode) {
                 return signals::BusPin{std::move(pin), mode};
             }),
             py::arg("pin"), py::arg("mode"))
        .def_readwrite("pin", &signals::BusPin::pin)
        .def_readwrite("mode", &signals::BusPin::mode);
    py::class_<signals::BusDevice>(m, "BusDevice")
        .def(py::init([](std::string component, std::uint8_t address) {
                 return signals::BusDevice{std::move(component), address};
             }),
             py::arg("component"), py::arg("address"))
        .def_readwrite("component", &signals::BusDevice::component)
        .def_readwrite("address", &signals::BusDevice::address);
    py::class_<signals::BusBinding>(m, "BusBinding", "A bound bus (ADR 0018); lists are copied in and out.")
        .def(py::init<>())
        .def_readwrite("name", &signals::BusBinding::name)
        .def_readwrite("kind", &signals::BusBinding::kind)
        .def_readwrite("index", &signals::BusBinding::index)
        .def_readwrite("clock_hz", &signals::BusBinding::clock_hz)
        .def_readwrite("pins", &signals::BusBinding::pins)
        .def_readwrite("devices", &signals::BusBinding::devices);
    py::class_<signals::FrameBinding>(m, "FrameBinding", "A frame device on a frame channel (SIG-043).")
        .def(py::init<>())
        .def_readwrite("component", &signals::FrameBinding::component)
        .def_readwrite("channel", &signals::FrameBinding::channel)
        .def_readwrite("rate_num", &signals::FrameBinding::rate_num)
        .def_readwrite("rate_den", &signals::FrameBinding::rate_den)
        .def_readwrite("clock_pin", &signals::FrameBinding::clock_pin)
        .def_readwrite("data_pin", &signals::FrameBinding::data_pin);

    py::class_<signals::PinBinding>(m, "PinBinding", "A dotted signal name bound to one MCU pin in one mode (SIG-023).")
        .def(py::init([](std::string signal, std::string pin, signals::PeripheralMode mode) {
                 return signals::PinBinding{std::move(signal), std::move(pin), mode};
             }),
             py::arg("signal"), py::arg("pin"), py::arg("mode") = signals::PeripheralMode::digital_input)
        .def_readwrite("signal", &signals::PinBinding::signal)
        .def_readwrite("pin", &signals::PinBinding::pin)
        .def_readwrite("mode", &signals::PinBinding::mode);

    py::class_<signals::PinBindingTable>(m, "PinBindingTable",
                                         "Every signal-controller value crosses through an entry (SIG-024).")
        .def(py::init<>())
        .def("add", &signals::PinBindingTable::add, py::arg("binding"))
        .def("add_bus", &signals::PinBindingTable::add_bus, py::arg("bus"))
        .def("add_frame", &signals::PinBindingTable::add_frame, py::arg("frame"))
        .def("buses", [](const signals::PinBindingTable& table) {
            const auto view = table.buses();
            return std::vector<signals::BusBinding>(view.begin(), view.end());
        })
        .def("frames", [](const signals::PinBindingTable& table) {
            const auto view = table.frames();
            return std::vector<signals::FrameBinding>(view.begin(), view.end());
        })
        .def("find_signal", &signals::PinBindingTable::find_signal, py::arg("signal"))
        .def("find_pin", &signals::PinBindingTable::find_pin, py::arg("pin"))
        .def("entries", [](const signals::PinBindingTable& table) {
            const auto view = table.entries();
            return std::vector<signals::PinBinding>(view.begin(), view.end());
        });

    py::class_<signals::PowerRail>(m, "PowerRail")
        .def(py::init([](std::string name, double voltage, bool on) {
                 return signals::PowerRail{std::move(name), voltage, on};
             }),
             py::arg("name") = "", py::arg("voltage") = 0.0, py::arg("on") = false)
        .def_readwrite("name", &signals::PowerRail::name)
        .def_readwrite("voltage", &signals::PowerRail::voltage)
        .def_readwrite("on", &signals::PowerRail::on);

    m.def("is_dotted_signal_name", &signals::is_dotted_signal_name, py::arg("name"));
    m.def("is_instance_name", &signals::is_instance_name, py::arg("name"));
    m.def(
        "signal_instance", [](std::string_view name) { return std::string(signals::signal_instance(name)); },
        py::arg("name"));
}

void bind_failures(py::module_& m) {
    py::enum_<signals::FailureMode>(m, "FailureMode")
        .value("stuck", signals::FailureMode::stuck)
        .value("noisy", signals::FailureMode::noisy)
        .value("dropped", signals::FailureMode::dropped)
        .value("forced_level", signals::FailureMode::forced_level)
        .value("stall", signals::FailureMode::stall)
        .value("slip", signals::FailureMode::slip)
        .value("power_loss", signals::FailureMode::power_loss)
        .value("bus_nack", signals::FailureMode::bus_nack)
        .value("bus_stuck", signals::FailureMode::bus_stuck)
        .value("bus_corrupt", signals::FailureMode::bus_corrupt);

    py::class_<signals::FailureInjection>(m, "FailureInjection", "Active for start <= t < end, in base ticks.")
        .def(py::init<>())
        .def_readwrite("mode", &signals::FailureInjection::mode)
        .def_readwrite("start", &signals::FailureInjection::start)
        .def_readwrite("end", &signals::FailureInjection::end)
        .def_readwrite("noise_magnitude", &signals::FailureInjection::noise_magnitude)
        .def_readwrite("forced_level", &signals::FailureInjection::forced_level)
        .def_readwrite("fraction", &signals::FailureInjection::fraction);

    m.def("validate_injection", &signals::validate_injection, py::arg("injection"));
}

void bind_components(py::module_& m) {
    py::class_<SignalComponent, PySignalComponent, py::smart_holder>(
        m, "SignalComponent",
        "One interface for every signal-layer component (SIG-030); subclass it in Python for the slow path.")
        .def(py::init<>())
        .def("instance_name", [](const SignalComponent& c) { return std::string(c.instance_name()); })
        .def("inputs", [](const SignalComponent& c) { return copy_names(c.inputs()); })
        .def("outputs", [](const SignalComponent& c) { return copy_names(c.outputs()); })
        .def("sample", &SignalComponent::sample, py::arg("state"))
        .def(
            "set_inputs", [](SignalComponent& c, const std::vector<double>& values) { c.set_inputs(values); },
            py::arg("values"))
        .def("latch_outputs", &SignalComponent::latch_outputs)
        .def("output_values",
             [](const SignalComponent& c) {
                 const auto view = c.output_values();
                 return std::vector<double>(view.begin(), view.end());
             })
        .def("inject", &SignalComponent::inject, py::arg("injection"))
        .def("start", &SignalComponent::start, py::arg("clock"))
        .def("begin_tick", &SignalComponent::begin_tick, py::arg("t"))
        .def("joint_drives",
             [](const SignalComponent& c) {
                 const auto view = c.joint_drives();
                 return std::vector<mechsim::kernel::JointDrive>(view.begin(), view.end());
             })
        .def("take_notes", &SignalComponent::take_notes);
    m.attr("PythonSlowPathComponent") = m.attr("SignalComponent");

    py::class_<signals::SignalRng>(m, "SignalRng",
                                   "The child generator every built-in draws from (SIG-005); a slow-path component "
                                   "seeds one from its ComponentClock.seed to draw the same stream (SIG-030).")
        .def(py::init<std::uint64_t>(), py::arg("seed") = 0)
        .def("next", &signals::SignalRng::next)
        .def("uniform", &signals::SignalRng::uniform)
        .def("gaussian", &signals::SignalRng::gaussian)
        .def("state", &signals::SignalRng::state);

    py::class_<signals::NullSignalComponent, SignalComponent, py::smart_holder>(m, "NullSignalComponent")
        .def(py::init<std::string, std::vector<std::string>, std::vector<std::string>>(), py::arg("instance"),
             py::arg("inputs"), py::arg("outputs"))
        .def_property_readonly("samples", &signals::NullSignalComponent::samples)
        .def_property_readonly("latches", &signals::NullSignalComponent::latches)
        .def_property_readonly("last_sample_step", &signals::NullSignalComponent::last_sample_step)
        .def_property_readonly("injections", [](const signals::NullSignalComponent& c) {
            const auto view = c.injections();
            return std::vector<signals::FailureInjection>(view.begin(), view.end());
        });

    py::class_<signals::SignalTable>(m, "SignalTable", "Signal names unique per design (SIG-023).")
        .def(py::init<>())
        .def("add", &signals::SignalTable::add, py::arg("component"))
        .def("contains", &signals::SignalTable::contains, py::arg("signal"))
        .def("__contains__", &signals::SignalTable::contains)
        .def("__len__", &signals::SignalTable::size);

    m.def("signal_component_tick", &component_tick, py::arg("component"), py::arg("state"), py::arg("inputs"),
          "Runs one tick of a component through the C++ interface and returns its latched output values.");
}

}  // namespace

void bind_signals(py::module_& m) {
    bind_pins(m);
    bind_failures(m);
    bind_components(m);
}

}  // namespace mechsim::bindings
