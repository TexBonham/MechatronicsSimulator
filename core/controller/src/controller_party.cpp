#include "mechsim/controller/controller_party.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <memory>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "mechsim/controller/controller_runtime.hpp"
#include "mechsim/kernel/coupling.hpp"
#include "mechsim/kernel/party.hpp"
#include "mechsim/kernel/tick_record.hpp"
#include "mechsim/kernel/time.hpp"
#include "mechsim/pins/pins.hpp"

namespace mechsim::controller {

ControllerParty::ControllerParty(std::unique_ptr<ControllerRuntime> runtime, ControllerPartyConfig config)
    : runtime_(std::move(runtime)), config_(std::move(config)) {
    if (runtime_ == nullptr) {
        throw std::invalid_argument("controller party: null runtime");
    }
    published_ = {config_.name + ".pin_outputs"};
    consumed_ = {config_.pin_inputs};
    if (!config_.rail.empty()) {
        consumed_.push_back(config_.rails);
    }
}

std::string_view ControllerParty::name() const {
    return config_.name;
}

kernel::Rate ControllerParty::nominal_rate() const {
    return config_.rate;
}

kernel::PartyRole ControllerParty::role() const {
    return kernel::PartyRole::controller;
}

std::span<const std::string> ControllerParty::published() const {
    return published_;
}

std::span<const std::string> ControllerParty::consumed() const {
    return consumed_;
}

namespace {


void check_overlap(const std::vector<kernel::SimTime>& starts, const std::vector<kernel::SimTime>& ends,
                   const std::string& what) {
    for (std::size_t i = 0; i < starts.size(); ++i) {
        for (std::size_t j = i + 1; j < starts.size(); ++j) {
            if (starts[i] < ends[j] && starts[j] < ends[i]) {
                throw kernel::KernelConfigError(what + " windows [" + std::to_string(starts[i].count()) + ", " +
                                                std::to_string(ends[i].count()) + ") and [" +
                                                std::to_string(starts[j].count()) + ", " +
                                                std::to_string(ends[j].count()) + ") overlap");
            }
        }
    }
}

std::string cause_text(pins::PeripheralResetCause cause) {
    if (cause == pins::PeripheralResetCause::brownout) {
        return "brownout";
    }
    return "reset";
}

// Moves a step's deliveries (replies, refusals, frame read-done) out of inputs, leaving the levels and held words.
PinInputs take_deliveries(PinInputs& inputs) {
    PinInputs deliveries;
    deliveries.bus_reply = inputs.bus_reply;
    deliveries.bus_reply_count = inputs.bus_reply_count;
    deliveries.bus_refused_tag = inputs.bus_refused_tag;
    deliveries.bus_refused_bus = inputs.bus_refused_bus;
    deliveries.bus_refused_device = inputs.bus_refused_device;
    deliveries.bus_refused_count = inputs.bus_refused_count;
    deliveries.frame_read_done = inputs.frame_read_done;
    inputs.bus_reply = {};
    inputs.bus_reply_count = 0;
    inputs.bus_refused_tag = {};
    inputs.bus_refused_bus = {};
    inputs.bus_refused_device = {};
    inputs.bus_refused_count = 0;
    inputs.frame_read_done = {};
    return deliveries;
}

// Whether [start, end) holds a multiple of the period, start >= 0 (KER-023: a party steps on its period boundaries).
bool holds_step(kernel::SimTime start, kernel::SimTime end, kernel::Duration period) {
    const std::int64_t p = period.count();
    const std::int64_t first = ((start.count() + p - 1) / p) * p;
    return first < end.count();
}

// The kernel's simulated time of a step (CTL-019): an emulator's own clock stops while the controller is frozen, slowed
// or held in brownout, so only the kernel's time places a failure in the run.
std::string kernel_time_text(kernel::SimTime t, const std::optional<kernel::Rate>& base_rate) {
    std::ostringstream text;
    text << "at kernel time ";
    if (base_rate.has_value()) {
        text << std::setprecision(12) << kernel::to_seconds(t, *base_rate) << " s, ";
    }
    text << "tick " << t.count();
    return text.str();
}

}  // namespace

void ControllerParty::check_schedulable(kernel::SimTime start, kernel::SimTime end) const {
    if (started_) {
        throw kernel::KernelConfigError("controller party '" + config_.name + "': faults are scheduled before start()");
    }
    if (start.count() < 0 || end <= start) {
        throw kernel::KernelConfigError("controller party '" + config_.name + "': fault window [" +
                                        std::to_string(start.count()) + ", " + std::to_string(end.count()) +
                                        ") must start at or after 0 and end after it starts");
    }
}

void ControllerParty::schedule_freeze(kernel::SimTime start, kernel::SimTime end) {
    check_schedulable(start, end);
    freezes_.push_back(Window{start, end});
}

void ControllerParty::schedule_slowdown(kernel::SimTime start, kernel::SimTime end, std::int64_t factor) {
    check_schedulable(start, end);
    if (factor < 2) {
        throw kernel::KernelConfigError("controller party '" + config_.name + "': slow-down factor " +
                                        std::to_string(factor) + " must be an integer of at least 2");
    }
    slowdowns_.push_back(Window{start, end, factor});
}

void ControllerParty::start(const kernel::Rate& base_rate) {
    const auto by_start = [](const Window& a, const Window& b) { return a.start < b.start; };
    std::sort(freezes_.begin(), freezes_.end(), by_start);
    std::sort(slowdowns_.begin(), slowdowns_.end(), by_start);
    const auto check = [this](const std::vector<Window>& windows, const std::string& what) {
        std::vector<kernel::SimTime> starts;
        std::vector<kernel::SimTime> ends;
        for (const Window& window : windows) {
            starts.push_back(window.start);
            ends.push_back(window.end);
        }
        check_overlap(starts, ends, "controller party '" + config_.name + "': " + what);
    };
    check(freezes_, "freeze");
    check(slowdowns_, "slow-down");
    if (!freezes_.empty() || !slowdowns_.empty()) {
        period_ = kernel::period_in_ticks(config_.rate, base_rate);
        const auto check_steps = [this](const std::vector<Window>& windows, const std::string& what) {
            for (const Window& window : windows) {
                if (!holds_step(window.start, window.end, period_)) {
                    throw kernel::KernelConfigError("controller party '" + config_.name + "': " + what + " window [" +
                                                    std::to_string(window.start.count()) + ", " +
                                                    std::to_string(window.end.count()) + ") holds none of its steps");
                }
            }
        };
        check_steps(freezes_, "freeze");
        check_steps(slowdowns_, "slow-down");
    }
    base_rate_ = base_rate;
    started_ = true;
}

bool ControllerParty::advance(Window& window, kernel::SimTime t, const std::string& what) {
    if (!window.started && t >= window.start) {
        window.started = true;
        std::string detail = what + " start " + config_.name;
        if (window.factor > 1) {
            detail += " factor " + std::to_string(window.factor);
        }
        pending_events_.push_back(FaultEvent{t, detail});
    }
    if (window.started && !window.ended && t >= window.end) {
        window.ended = true;
        pending_events_.push_back(FaultEvent{t, what + " end " + config_.name});
    }
    return window.started && !window.ended;
}

void ControllerParty::carry(const PinInputs& deliveries) {
    const std::size_t replies = static_cast<std::size_t>(carried_.bus_reply_count) + deliveries.bus_reply_count;
    const std::size_t refusals = static_cast<std::size_t>(carried_.bus_refused_count) + deliveries.bus_refused_count;
    if (replies > pins::bus_transactions || refusals > pins::bus_transactions) {
        throw ControllerError("controller party '" + config_.name + "': more than " +
                              std::to_string(pins::bus_transactions) +
                              " bus replies or refusals wait for one tick (capacity invariant, ADR 0018)");
    }
    for (std::size_t index = 0; index < deliveries.bus_reply_count; ++index) {
        carried_.bus_reply.at(carried_.bus_reply_count) = deliveries.bus_reply.at(index);
        ++carried_.bus_reply_count;
    }
    for (std::size_t index = 0; index < deliveries.bus_refused_count; ++index) {
        carried_.bus_refused_tag.at(carried_.bus_refused_count) = deliveries.bus_refused_tag.at(index);
        carried_.bus_refused_bus.at(carried_.bus_refused_count) = deliveries.bus_refused_bus.at(index);
        carried_.bus_refused_device.at(carried_.bus_refused_count) = deliveries.bus_refused_device.at(index);
        ++carried_.bus_refused_count;
    }
    for (std::size_t channel = 0; channel < pins::frame_channels; ++channel) {
        if (deliveries.frame_read_done.at(channel) != 0U) {
            carried_.frame_read_done.at(channel) = 1U;
        }
    }
}

void ControllerParty::drop(const PinInputs& deliveries, kernel::SimTime t) {
    const std::string cause = " cause " + cause_text(cause_);
    for (std::size_t index = 0; index < deliveries.bus_reply_count; ++index) {
        const pins::BusReply& reply = deliveries.bus_reply.at(index);
        pending_events_.push_back(FaultEvent{t,
                                             "dropped reply bus " + std::to_string(reply.bus) + " device " +
                                                 std::to_string(reply.device) + " tag " + std::to_string(reply.tag) +
                                                 cause,
                                             config_.name, "bus_dropped"});
    }
    for (std::size_t index = 0; index < deliveries.bus_refused_count; ++index) {
        pending_events_.push_back(FaultEvent{t,
                                             "dropped refusal bus " +
                                                 std::to_string(deliveries.bus_refused_bus.at(index)) + " device " +
                                                 std::to_string(deliveries.bus_refused_device.at(index)) + " tag " +
                                                 std::to_string(deliveries.bus_refused_tag.at(index)) + cause,
                                             config_.name, "bus_dropped"});
    }
    for (std::size_t channel = 0; channel < pins::frame_channels; ++channel) {
        if (deliveries.frame_read_done.at(channel) != 0U) {
            pending_events_.push_back(FaultEvent{t, "dropped frame read channel " + std::to_string(channel) + cause,
                                                 config_.name, "bus_dropped"});
        }
    }
}

void ControllerParty::read_inputs(const kernel::CouplingReader& inputs) {
    if (inputs.has_value(config_.pin_inputs)) {
        inputs_ = inputs.payload<PinInputs>(config_.pin_inputs);
    }
    if (config_.rail.empty() || !inputs.has_value(config_.rails)) {
        return;
    }
    rail_.reset();
    for (const pins::PowerRail& rail : inputs.payload<std::vector<pins::PowerRail>>(config_.rails)) {
        if (rail.name == config_.rail) {
            rail_ = rail;
        }
    }
    if (!rail_.has_value()) {
        throw ControllerError("controller rail '" + config_.rail + "' is not among '" + config_.rails + "'");
    }
}

void ControllerParty::step(kernel::SimTime t, kernel::Duration dt) {
    try {
        step_runtime(t, dt);
    } catch (const ControllerError& error) {
        throw ControllerError("controller party '" + config_.name + "' " + kernel_time_text(t, base_rate_) + ": " +
                              error.what());
    }
}

void ControllerParty::step_runtime(kernel::SimTime t, kernel::Duration dt) {
    if ((!freezes_.empty() || !slowdowns_.empty()) && dt != period_) {
        throw kernel::KernelConfigError("controller party '" + config_.name + "': steps every " +
                                        std::to_string(dt.count()) + " ticks, but its fault windows were checked at " +
                                        "its nominal rate (" + std::to_string(period_.count()) + " ticks)");
    }
    bool peripherals_reset = false;
    if (rail_.has_value()) {
        double voltage = 0.0;
        if (rail_->on) {
            voltage = rail_->voltage;
        }
        if (!applied_voltage_.has_value()) {
            runtime_->reset(*rail_);
            peripherals_reset = true;
            cause_ = pins::PeripheralResetCause::reset;
        } else if (*applied_voltage_ != voltage) {
            const bool was_held = runtime_->held_in_reset();
            runtime_->brownout(voltage);
            if (!was_held && runtime_->held_in_reset()) {
                peripherals_reset = true;
                cause_ = pins::PeripheralResetCause::brownout;
            }
        }
        applied_voltage_ = voltage;
    }
    if (peripherals_reset) {
        ++epoch_;
        drop(carried_, t);
        carried_ = PinInputs{};
    }
    bool frozen = false;
    for (Window& window : freezes_) {
        if (advance(window, t, "freeze")) {
            frozen = true;
        }
    }
    if (frozen != frozen_) {
        runtime_->freeze(frozen);
        frozen_ = frozen;
    }
    bool tick = true;
    for (Window& window : slowdowns_) {
        if (advance(window, t, "slowdown")) {
            tick = window.steps % window.factor == 0;
            ++window.steps;
        }
    }
    PinInputs inputs = inputs_;
    const PinInputs fresh = take_deliveries(inputs);
    if (peripherals_reset || runtime_->held_in_reset()) {
        drop(fresh, t);
    } else if (frozen_ || !tick) {
        carry(fresh);
    } else {
        carry(fresh);
        inputs.bus_reply = carried_.bus_reply;
        inputs.bus_reply_count = carried_.bus_reply_count;
        inputs.bus_refused_tag = carried_.bus_refused_tag;
        inputs.bus_refused_bus = carried_.bus_refused_bus;
        inputs.bus_refused_device = carried_.bus_refused_device;
        inputs.bus_refused_count = carried_.bus_refused_count;
        inputs.frame_read_done = carried_.frame_read_done;
        carried_ = PinInputs{};
    }
    if (tick) {
        runtime_->tick(inputs, produced_);
    } else {
        produced_ = held_levels(produced_);
    }
    produced_.peripheral_epoch = epoch_;
    produced_.peripheral_reset_cause = cause_;
    publish(produced_);
}

void ControllerParty::publish(const PinOutputs& produced) {
    if (config_.latency_ticks == 0) {
        outputs_ = produced;
        return;
    }
    delayed_.push_back(produced);
    if (delayed_.size() > config_.latency_ticks) {
        outputs_ = delayed_.front();
        delayed_.pop_front();
    }
}

void ControllerParty::write_outputs(kernel::CouplingWriter& outputs) {
    outputs.set(published_[0], kernel::make_payload(outputs_, pins::pin_outputs_kind));
}

void ControllerParty::on_fault(const kernel::PartyFault& /*fault*/) noexcept {}

void ControllerParty::record(kernel::TickRecord& row) const {
    row.controller_state = std::to_string(outputs_.state_code);
    for (const FaultEvent& event : pending_events_) {
        row.events.push_back(kernel::RecordedEvent{event.time, event.source, event.kind, event.detail});
    }
    pending_events_.clear();
}

ControllerRuntime& ControllerParty::runtime() noexcept {
    return *runtime_;
}

const PinOutputs& ControllerParty::pin_outputs() const noexcept {
    return outputs_;
}

}  // namespace mechsim::controller
