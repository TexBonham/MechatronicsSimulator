#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cstdint>
#include <string>
#include <utility>

#include "bindings.hpp"
#include "factories.hpp"
#include "mechsim/controller/controller_runtime.hpp"

namespace py = pybind11;

namespace mechsim::bindings {

void bind_controller(py::module_& m) {
    using controller::ControllerRuntime;
    using controller::PinInputs;
    using controller::PinOutputs;

    m.attr("digital_in_channels") = controller::digital_in_channels;
    m.attr("counter_channels") = controller::counter_channels;
    m.attr("adc_channels") = controller::adc_channels;
    m.attr("uart_buffer_bytes") = controller::uart_buffer_bytes;
    m.attr("stepper_channels") = controller::stepper_channels;
    m.attr("digital_out_channels") = controller::digital_out_channels;
    m.attr("event_log_entries") = controller::event_log_entries;

    m.attr("bus_count") = pins::bus_count;
    m.attr("bus_transactions") = pins::bus_transactions;
    m.attr("bus_write_bytes") = pins::bus_write_bytes;
    m.attr("bus_read_bytes") = pins::bus_read_bytes;
    m.attr("frame_channels") = pins::frame_channels;
    m.attr("bus_image_devices") = pins::bus_image_devices;
    m.attr("bus_image_bytes") = pins::bus_image_bytes;
    m.attr("bus_log_entries") = pins::bus_log_entries;
    m.attr("bus_log_data_bytes") = pins::bus_log_data_bytes;

    py::class_<pins::BusRequest>(m, "BusRequest", "One bus transaction a control tick requests (ADR 0018).")
        .def(py::init<>())
        .def_readwrite("bus", &pins::BusRequest::bus)
        .def_readwrite("device", &pins::BusRequest::device)
        .def_readwrite("write_count", &pins::BusRequest::write_count)
        .def_readwrite("read_count", &pins::BusRequest::read_count)
        .def_readwrite("write", &pins::BusRequest::write)
        .def_readwrite("tag", &pins::BusRequest::tag);

    py::class_<pins::BusReply>(m, "BusReply", "One completed bus transaction, by its request's tag (ADR 0018).")
        .def(py::init<>())
        .def_readwrite("tag", &pins::BusReply::tag)
        .def_readwrite("bus", &pins::BusReply::bus)
        .def_readwrite("device", &pins::BusReply::device)
        .def_readwrite("status", &pins::BusReply::status)
        .def_readwrite("read_count", &pins::BusReply::read_count)
        .def_readwrite("read", &pins::BusReply::read);

    py::class_<pins::BusImage>(m, "BusImage",
                               "One served bus device's registers and NACK flag (emulated mode, route 2; runtime side).")
        .def(py::init<>())
        .def_readwrite("bus", &pins::BusImage::bus)
        .def_readwrite("device", &pins::BusImage::device)
        .def_readwrite("nack", &pins::BusImage::nack)
        .def_readwrite("registers", &pins::BusImage::registers);

    py::class_<pins::BusLogEntry>(m, "BusLogEntry",
                                  "One firmware access to an emulated bus device in a period (route 2; runtime side).")
        .def(py::init<>())
        .def_readwrite("bus", &pins::BusLogEntry::bus)
        .def_readwrite("device", &pins::BusLogEntry::device)
        .def_readwrite("reg", &pins::BusLogEntry::reg)
        .def_readwrite("read", &pins::BusLogEntry::read)
        .def_readwrite("count", &pins::BusLogEntry::count)
        .def_readwrite("data", &pins::BusLogEntry::data);

    py::enum_<pins::PeripheralResetCause>(m, "PeripheralResetCause")
        .value("none", pins::PeripheralResetCause::none)
        .value("reset", pins::PeripheralResetCause::reset)
        .value("brownout", pins::PeripheralResetCause::brownout);

    py::class_<PinInputs>(m, "PinInputs", "Polled pin inputs (CTL-004); fixed sizes, no rail field (CTL-013).")
        .def(py::init<>())
        .def_readwrite("digital_in", &PinInputs::digital_in)
        .def_readwrite("counter_delta", &PinInputs::counter_delta)
        .def_readwrite("adc_sample", &PinInputs::adc_sample)
        .def_readwrite("uart_rx", &PinInputs::uart_rx)
        .def_readwrite("uart_rx_count", &PinInputs::uart_rx_count)
        .def_readwrite("bus_reply", &PinInputs::bus_reply)
        .def_readwrite("bus_reply_count", &PinInputs::bus_reply_count)
        .def_readwrite("bus_refused_tag", &PinInputs::bus_refused_tag)
        .def_readwrite("bus_refused_count", &PinInputs::bus_refused_count)
        .def_readwrite("bus_refused_bus", &PinInputs::bus_refused_bus)
        .def_readwrite("bus_refused_device", &PinInputs::bus_refused_device)
        .def_readwrite("frame_ready", &PinInputs::frame_ready)
        .def_readwrite("frame_value", &PinInputs::frame_value)
        .def_readwrite("frame_read_done", &PinInputs::frame_read_done)
        .def_readwrite("bus_image", &PinInputs::bus_image)
        .def_readwrite("bus_image_count", &PinInputs::bus_image_count)
        .def_readwrite("frame_word", &PinInputs::frame_word);

    py::class_<controller::EventLogEntry>(m, "EventLogEntry")
        .def(py::init<>())
        .def_readwrite("code", &controller::EventLogEntry::code)
        .def_readwrite("arg", &controller::EventLogEntry::arg);

    py::class_<PinOutputs>(m, "PinOutputs", "Pin outputs of one control tick (CTL-018 state, fault, event log).")
        .def(py::init<>())
        .def_readwrite("step_count", &PinOutputs::step_count)
        .def_readwrite("direction", &PinOutputs::direction)
        .def_readwrite("enable", &PinOutputs::enable)
        .def_readwrite("digital_out", &PinOutputs::digital_out)
        .def_readwrite("uart_tx", &PinOutputs::uart_tx)
        .def_readwrite("uart_tx_count", &PinOutputs::uart_tx_count)
        .def_readwrite("state_code", &PinOutputs::state_code)
        .def_readwrite("fault_code", &PinOutputs::fault_code)
        .def_readwrite("event_log", &PinOutputs::event_log)
        .def_readwrite("event_count", &PinOutputs::event_count)
        .def_readwrite("bus_request", &PinOutputs::bus_request)
        .def_readwrite("bus_request_count", &PinOutputs::bus_request_count)
        .def_readwrite("frame_read", &PinOutputs::frame_read)
        .def_readwrite("peripheral_epoch", &PinOutputs::peripheral_epoch)
        .def_readwrite("peripheral_reset_cause", &PinOutputs::peripheral_reset_cause)
        .def_readwrite("bus_log", &PinOutputs::bus_log)
        .def_readwrite("bus_log_count", &PinOutputs::bus_log_count);

    py::class_<controller::FirmwareImage>(m, "FirmwareImage")
        .def(py::init([](std::string path, std::uint32_t tick_hz) {
                 return controller::FirmwareImage{std::move(path), tick_hz};
             }),
             py::arg("path") = "", py::arg("tick_hz") = 0)
        .def_readwrite("path", &controller::FirmwareImage::path)
        .def_readwrite("tick_hz", &controller::FirmwareImage::tick_hz);

    py::class_<ControllerRuntime, py::smart_holder>(m, "ControllerRuntime",
                                                    "One runtime interface, native and emulated (CTL-001).")
        .def("load", &ControllerRuntime::load, py::arg("firmware"))
        .def("reset", &ControllerRuntime::reset, py::arg("rail"))
        .def("tick", &ControllerRuntime::tick, py::arg("inputs"), py::arg("outputs"), "Overwrites outputs in place.")
        .def("freeze", &ControllerRuntime::freeze, py::arg("frozen"))
        .def("brownout", &ControllerRuntime::brownout, py::arg("voltage"));

    py::class_<controller::NullControllerRuntime, ControllerRuntime, py::smart_holder>(m, "NullControllerRuntime")
        .def(py::init<kernel::Rate>(), py::arg("control_rate"))
        .def_property_readonly("firmware_path", &controller::NullControllerRuntime::firmware_path)
        .def_property_readonly("ticks_run", &controller::NullControllerRuntime::ticks_run)
        .def_property_readonly("resets", &controller::NullControllerRuntime::resets)
        .def_property_readonly("frozen", &controller::NullControllerRuntime::frozen)
        .def_property_readonly("supply_voltage", &controller::NullControllerRuntime::supply_voltage);

    m.def("controller_runtime_names", &controller_runtime_names, "Registered runtime names, in name order.");
    m.def("make_controller_runtime", &make_controller_runtime, py::arg("name"), py::arg("control_rate"),
          "A registered controller runtime by name, built with the run's control rate.");
}

}  // namespace mechsim::bindings
