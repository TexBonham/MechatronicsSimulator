#include "mechsim/signals/signal_layer.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "mechsim/kernel/coupling.hpp"
#include "mechsim/signals/component_base.hpp"

namespace mechsim::signals {

// ===== Helpers =====================================================================================================
namespace {

constexpr std::size_t no_source = std::numeric_limits<std::size_t>::max();
constexpr double adc_max = 65535.0;

bool level(double value) noexcept {
    return value >= 0.5;
}

bool is_input_side(PinField field) noexcept {
    return field == PinField::digital_in || field == PinField::counter_delta || field == PinField::adc_sample ||
           field == PinField::uart_rx;
}

bool mode_fits(PinField field, PeripheralMode mode) noexcept {
    switch (field) {
        case PinField::digital_in:
            return mode == PeripheralMode::digital_input;
        case PinField::counter_delta:
            return mode == PeripheralMode::counter_input;
        case PinField::adc_sample:
            return mode == PeripheralMode::adc_input;
        case PinField::uart_rx:
            return mode == PeripheralMode::uart_rx;
        case PinField::step_count:
            return mode == PeripheralMode::pulse_output;
        case PinField::direction:
        case PinField::enable:
        case PinField::digital_out:
            return mode == PeripheralMode::digital_output;
        case PinField::uart_tx:
            return mode == PeripheralMode::uart_tx;
    }
    return false;
}

std::size_t channels(PinField field) noexcept {
    switch (field) {
        case PinField::digital_in:
            return pins::digital_in_channels;
        case PinField::counter_delta:
            return pins::counter_channels;
        case PinField::adc_sample:
            return pins::adc_channels;
        case PinField::step_count:
        case PinField::direction:
        case PinField::enable:
            return pins::stepper_channels;
        case PinField::digital_out:
            return pins::digital_out_channels;
        case PinField::uart_rx:
        case PinField::uart_tx:
            return 1;
    }
    return 0;
}

std::string unit_of(PeripheralMode mode) {
    switch (mode) {
        case PeripheralMode::digital_input:
        case PeripheralMode::digital_output:
            return "1";
        case PeripheralMode::counter_input:
        case PeripheralMode::pulse_output:
        case PeripheralMode::adc_input:
            return "count";
        case PeripheralMode::uart_rx:
        case PeripheralMode::uart_tx:
            return "byte";
        case PeripheralMode::i2c_scl:
        case PeripheralMode::i2c_sda:
        case PeripheralMode::spi_sck:
        case PeripheralMode::spi_mosi:
        case PeripheralMode::spi_miso:
        case PeripheralMode::spi_cs:
            return "1";
    }
    return "1";
}

std::string format_number(double value) {
    std::array<char, 32> buffer{};
    const std::to_chars_result result = std::to_chars(buffer.data(), buffer.data() + buffer.size(), value);
    return {buffer.data(), result.ptr};
}

std::string status_name(std::uint8_t status) {
    if (status == pins::bus_ok) {
        return "ok";
    }
    if (status == pins::bus_nack) {
        return "nack";
    }
    return "error";
}

std::string short_name(std::string_view output) {
    const std::size_t dot = output.find('.');
    if (dot == std::string_view::npos) {
        return std::string(output);
    }
    return std::string(output.substr(dot + 1));
}

bool ends_with_stalled(std::string_view name) noexcept {
    return name.ends_with(".stalled");
}

struct DriveSum {
    kernel::JointDrive first;
    double stiffness = 0.0;
    double weighted_rest = 0.0;
    double damping = 0.0;
    std::size_t enabled_count = 0;
};

// Drives on one joint act as parallel springs (ruling 23): K = sum K_i, rest = sum K_i r_i / K, D = sum D_i over the
// enabled drives, exact for linear springs, so KER-027's one drive per joint holds at the kernel. Joints keep the order
// of their first drive. A joint with at most one enabled drive publishes that drive (else its first) unchanged; enabled
// drives with K = 0 keep the first enabled drive's rest.
std::vector<kernel::JointDrive> combine_drives(const std::vector<kernel::JointDrive>& drives) {
    std::vector<DriveSum> sums;
    for (const kernel::JointDrive& drive : drives) {
        const auto found = std::find_if(sums.begin(), sums.end(),
                                        [&drive](const DriveSum& sum) { return sum.first.joint == drive.joint; });
        const auto index = static_cast<std::size_t>(std::distance(sums.begin(), found));
        if (found == sums.end()) {
            DriveSum fresh;
            fresh.first = drive;
            sums.push_back(fresh);
        }
        DriveSum& sum = sums[index];
        if (!drive.enabled) {
            continue;
        }
        if (sum.enabled_count == 0) {
            sum.first = drive;
        }
        sum.enabled_count += 1;
        sum.stiffness += drive.stiffness;
        sum.weighted_rest += drive.stiffness * drive.rest;
        sum.damping += drive.damping;
    }
    std::vector<kernel::JointDrive> combined;
    combined.reserve(sums.size());
    for (const DriveSum& sum : sums) {
        if (sum.enabled_count <= 1) {
            combined.push_back(sum.first);
            continue;
        }
        kernel::JointDrive drive = sum.first;
        drive.stiffness = sum.stiffness;
        drive.damping = sum.damping;
        if (sum.stiffness > 0.0) {
            drive.rest = sum.weighted_rest / sum.stiffness;
        }
        combined.push_back(drive);
    }
    return combined;
}

}  // namespace

// ===== Construction ================================================================================================
SignalLayer::SignalLayer(SignalLayerConfig config) : config_(std::move(config)) {
    published_ = {config_.name + ".pin_inputs", config_.name + ".physics_inputs", config_.name + ".rails",
                  config_.name + ".operator_status"};
    consumed_ = {config_.physics_outputs, config_.pin_outputs};
    if (!config_.externals.empty()) {
        consumed_.push_back(config_.name + ".external_inputs");
    }
}

std::size_t SignalLayer::intern(const std::string& signal) {
    const auto it = bus_by_name_.find(signal);
    if (it != bus_by_name_.end()) {
        return it->second;
    }
    const std::size_t index = bus_names_.size();
    bus_by_name_.emplace(signal, index);
    bus_names_.push_back(signal);
    bus_.push_back(0.0);
    return index;
}

std::size_t SignalLayer::bus_index(const std::string& signal) const {
    const auto it = bus_by_name_.find(signal);
    if (it == bus_by_name_.end()) {
        throw SignalConfigError("signal '" + signal + "' belongs to no component of the layer");
    }
    return it->second;
}

void SignalLayer::add_component(std::unique_ptr<SignalComponent> component, Stage stage) {
    if (component == nullptr) {
        throw std::invalid_argument("signal layer: null component");
    }
    if (started_) {
        throw std::invalid_argument("signal layer: component added after start");
    }
    SignalTable table;
    for (const Entry& entry : entries_) {
        table.add(*entry.component);
    }
    table.add(*component);
    Entry entry{std::move(component), stage, {}, {}, {}, {}, {}};
    for (const std::string& output : entry.component->outputs()) {
        entry.output_bus.push_back(intern(output));
    }
    for (const std::string& input : entry.component->inputs()) {
        entry.input_sources.push_back(intern(input));
    }
    entry.input_values.assign(entry.input_sources.size(), 0.0);
    entries_.push_back(std::move(entry));
}

void SignalLayer::add_operator_link(std::unique_ptr<OperatorLink> link) {
    if (link_ != nullptr) {
        throw std::invalid_argument("signal layer: one operator link at most");
    }
    OperatorLink* raw = link.get();
    add_component(std::move(link), Stage::sensor);
    link_ = raw;
    consumed_.push_back(config_.name + ".operator_commands");
}

std::string_view SignalLayer::name() const {
    return config_.name;
}

kernel::Rate SignalLayer::nominal_rate() const {
    return config_.rate;
}

std::span<const std::string> SignalLayer::published() const {
    return published_;
}

std::span<const std::string> SignalLayer::consumed() const {
    return consumed_;
}

// ===== Resolve =====================================================================================================
void SignalLayer::resolve() {
    std::vector<bool> is_output(bus_.size(), false);
    std::vector<bool> is_input(bus_.size(), false);
    for (const Entry& entry : entries_) {
        for (const std::size_t index : entry.output_bus) {
            is_output[index] = true;
        }
        for (const std::size_t index : entry.input_sources) {
            is_input[index] = true;
        }
    }
    std::vector<std::size_t> sources(bus_.size(), 0);
    std::vector<std::size_t> connected(bus_.size(), no_source);
    const auto require_output = [&](const std::string& signal) {
        const std::size_t index = bus_index(signal);
        if (!is_output[index]) {
            throw SignalConfigError("signal '" + signal + "' is not a component output");
        }
        return index;
    };
    const auto require_input = [&](const std::string& signal) {
        const std::size_t index = bus_index(signal);
        if (!is_input[index]) {
            throw SignalConfigError("signal '" + signal + "' is not a component input");
        }
        ++sources[index];
        return index;
    };

    std::set<std::pair<PinField, std::size_t>> used;
    for (const ChannelSlot& slot : config_.slots) {
        const std::optional<PinBinding> binding = config_.bindings.find_signal(slot.signal);
        if (!binding.has_value()) {
            throw SignalConfigError("slot signal '" + slot.signal + "' has no pin-binding entry");
        }
        if (!mode_fits(slot.field, binding->mode)) {
            throw SignalConfigError("slot signal '" + slot.signal + "' is bound in another peripheral mode");
        }
        if (slot.channel >= channels(slot.field)) {
            throw SignalConfigError("slot signal '" + slot.signal + "' names a channel outside the interface");
        }
        const bool fresh = used.emplace(slot.field, slot.channel).second;
        if (!fresh && slot.field != PinField::counter_delta) {
            throw SignalConfigError("slot signal '" + slot.signal + "' reuses a channel");
        }
        std::size_t index = 0;
        if (is_input_side(slot.field)) {
            index = require_output(slot.signal);
        } else {
            index = require_input(slot.signal);
        }
        const bool link_field = slot.field == PinField::uart_rx || slot.field == PinField::uart_tx;
        if (link_field) {
            const bool links_signal = link_ != nullptr && (slot.signal == link_->outputs().front() ||
                                                           slot.signal == link_->inputs().front());
            if (!links_signal) {
                throw SignalConfigError("UART slot signal '" + slot.signal + "' is not the operator link's");
            }
        }
        slots_.push_back(ResolvedSlot{slot.field, slot.channel, index});
    }
    for (const Connection& connection : config_.connections) {
        const std::size_t from = require_output(connection.from);
        const std::size_t to = require_input(connection.to);
        connected[to] = from;
    }
    for (const ExternalInput& external : config_.externals) {
        const std::size_t index = require_input(external.signal);
        externals_.emplace(external.signal, index);
        bus_[index] = external.initial;
    }
    for (const RailSpec& rail : config_.rails) {
        ResolvedRail wiring{require_output(rail.supply), {}, {}};
        for (const std::string& gate : rail.gates) {
            wiring.gates.push_back(require_output(gate));
        }
        for (const std::string& consumer : rail.consumers) {
            wiring.consumers.push_back(require_input(consumer));
        }
        rail_wiring_.push_back(std::move(wiring));
        rails_.push_back(PowerRail{rail.name, 0.0, false});
    }
    if (!config_.controller_rail.empty()) {
        const bool known = std::any_of(config_.rails.begin(), config_.rails.end(),
                                       [this](const RailSpec& r) { return r.name == config_.controller_rail; });
        if (!known) {
            throw SignalConfigError("controller rail '" + config_.controller_rail + "' is not a rail");
        }
    }
    for (const ActuatorOutput& actuator : config_.actuators) {
        if (actuator.dof >= config_.velocity_dofs) {
            throw SignalConfigError("actuator '" + actuator.signal + "' names a DOF outside the model");
        }
        actuators_.emplace_back(require_output(actuator.signal), actuator.dof);
        applied_.push_back(actuator.applied);
    }
    for (const Entry& entry : entries_) {
        for (const std::size_t index : entry.input_sources) {
            if (sources[index] != 1) {
                throw SignalConfigError("input '" + bus_names_[index] + "' needs exactly one source, has " +
                                        std::to_string(sources[index]));
            }
        }
        for (const std::size_t index : entry.output_bus) {
            if (ends_with_stalled(bus_names_[index])) {
                stall_outputs_.push_back(index);
            }
        }
    }
    last_stall_.assign(stall_outputs_.size(), 0.0);
    for (Entry& entry : entries_) {
        for (std::size_t& source : entry.input_sources) {
            if (connected[source] != no_source) {
                source = connected[source];
            }
        }
    }
}

// ===== Start =======================================================================================================
void SignalLayer::start(const kernel::Rate& base_rate) {
    if (started_) {
        throw std::invalid_argument("signal layer: started twice");
    }
    resolve();
    started_ = true;
    const kernel::Duration period = kernel::period_in_ticks(config_.rate, base_rate);
    for (Entry& entry : entries_) {
        const ComponentClock clock{base_rate, period,
                                   derive_child_seed(config_.seed, entry.component->instance_name())};
        entry.component->start(clock);
    }
    physics_inputs_.generalized_forces.assign(config_.velocity_dofs, 0.0);
    period_seconds_ = kernel::to_seconds(period, base_rate);
    controller_period_ = kernel::period_in_ticks(config_.controller_rate.value_or(config_.rate), base_rate).count();
    layer_steps_ = std::max<std::int64_t>(controller_period_ / period.count(), 1);
    layer_step_ = 0;
    const kernel::Rate controller = config_.controller_rate.value_or(config_.rate);
    const bool bound = !config_.bindings.buses().empty() || !config_.bindings.frames().empty();
    if (bound && controller_period_ < period.count()) {
        throw SignalConfigError("serial buses and frame devices need a controller no faster than the signal layer");
    }
    if (bound && controller.denominator() != 1) {
        throw SignalConfigError("serial buses and frame devices need a whole-hertz controller rate");
    }
    // The hub answers a bus index the design does not bind with ERROR, so it runs on every layer whose controller it
    // can clock, bound or not (SIG-040); on any other a request ends the run (check_controller_requests).
    if (controller_period_ >= period.count() && controller.denominator() == 1) {
        controller_hz_ = controller.numerator();
        if (bound && controller_period_ > period.count()) {
            start_notes_.push_back("serial devices latch their registers and execute transactions at the controller's " +
                                   std::to_string(controller_hz_) +
                                   " Hz ticks, coarser than the signal layer's step (round 7 ruling 9)");
        }
    }
    start_buses();
}

// ===== Buses =======================================================================================================
void SignalLayer::start_buses() {
    const std::span<const BusBinding> buses = config_.bindings.buses();
    const std::span<const FrameBinding> frames = config_.bindings.frames();
    const auto entry_of = [this](const std::string& component) {
        for (std::size_t index = 0; index < entries_.size(); ++index) {
            if (entries_[index].component->instance_name() == component) {
                return index;
            }
        }
        throw SignalConfigError("'" + component + "' is bound as a serial or frame device but is no component");
    };
    const auto rail_of = [this](const std::string& rail) {
        std::optional<std::size_t> found;
        if (rail.empty()) {
            return found;
        }
        for (std::size_t index = 0; index < rails_.size(); ++index) {
            if (rails_[index].name == rail) {
                found = index;
            }
        }
        if (!found.has_value()) {
            throw SignalConfigError("device rail '" + rail + "' is not a rail of the layer");
        }
        return found;
    };
    for (const SerialDeviceSpec& spec : config_.serial_devices) {
        const bool bound = std::ranges::any_of(buses, [&spec](const BusBinding& bus) {
            return std::ranges::any_of(bus.devices, [&spec](const BusDevice& d) { return d.component == spec.component; });
        });
        if (!bound) {
            throw SignalConfigError("serial device '" + spec.component + "' is on no bound bus");
        }
    }
    for (const FrameDeviceSpec& spec : config_.frame_devices) {
        if (!std::ranges::any_of(frames, [&spec](const FrameBinding& f) { return f.component == spec.component; })) {
            throw SignalConfigError("frame device '" + spec.component + "' has no frame binding");
        }
    }
    if (buses.empty() && !bus_faults_.empty()) {
        throw SignalConfigError("bus fault on '" + bus_faults_.front().first + "': the design binds no bus");
    }
    if (controller_hz_ == 0) {
        return;
    }
    hub_ = std::make_unique<SerialBusHub>(controller_hz_);
    hub_->set_base_period(controller_period_);
    std::map<std::string, std::pair<std::uint8_t, std::uint8_t>, std::less<>> placed;
    for (const BusBinding& bus : buses) {
        hub_->add_bus(SerialBusConfig{bus.name, bus.kind, bus.index, bus.clock_hz});
        for (const BusDevice& device : bus.devices) {
            const auto spec = std::ranges::find_if(config_.serial_devices, [&device](const SerialDeviceSpec& item) {
                return item.component == device.component;
            });
            if (spec == config_.serial_devices.end()) {
                throw SignalConfigError("bus '" + bus.name + "': device '" + device.component + "' has no register map");
            }
            const std::size_t entry = entry_of(device.component);
            std::vector<std::string> outputs;
            for (const std::string& output : entries_[entry].component->outputs()) {
                outputs.push_back(short_name(output));
            }
            SerialSlot slot{entry,
                            std::make_unique<SerialDevice>(spec->map, outputs),
                            rail_of(spec->rail),
                            dynamic_cast<SerialSensor*>(entries_[entry].component.get()),
                            device.component,
                            bus.index,
                            device.address,
                            bus.kind};
            slot.device->set_layer_rate(controller_hz_, 1);
            hub_->attach(bus.index, device.address, *slot.device, device.component);
            placed.emplace(device.component, std::make_pair(bus.index, device.address));
            serial_.push_back(std::move(slot));
        }
    }
    if (config_.serve_bus_images && serial_.size() > pins::bus_image_devices) {
        throw SignalConfigError("emulated mode serves at most " + std::to_string(pins::bus_image_devices) +
                                " bus devices' register images; the design binds " + std::to_string(serial_.size()));
    }
    for (const FrameBinding& binding : frames) {
        const auto spec = std::ranges::find_if(config_.frame_devices, [&binding](const FrameDeviceSpec& item) {
            return item.component == binding.component;
        });
        if (spec == config_.frame_devices.end()) {
            throw SignalConfigError("frame device '" + binding.component + "' has no part data");
        }
        const std::size_t entry = entry_of(binding.component);
        const auto* amplifier = dynamic_cast<const LoadCellAmplifier*>(entries_[entry].component.get());
        if (amplifier == nullptr || !(spec->avdd > 0.0)) {
            throw SignalConfigError("frame device '" + binding.component +
                                    "' must be a load-cell amplifier with a positive AVDD");
        }
        FrameSlot slot{entry,
                       binding.channel,
                       *spec,
                       std::make_unique<FrameChannel>(binding.rate_num, binding.rate_den, controller_hz_,
                                                      spec->power_up_selection),
                       rail_of(spec->rail),
                       amplifier,
                       {}};
        if (spec->settling_conversions > 0) {
            start_notes_.push_back(binding.component + " (" + spec->part +
                                   "): the settling after power-up or a gain or channel change (" +
                                   std::to_string(spec->settling_conversions) +
                                   " conversions) is not modelled; conversions arrive at the new selection from the "
                                   "first (round 7 ruling 6)");
        }
        frames_.push_back(std::move(slot));
    }
    std::map<std::string, std::size_t, std::less<>> corrupt_windows;
    for (const auto& [target, injection] : bus_faults_) {
        BusFault fault;
        fault.mode = injection.mode;
        fault.start = injection.start.count();
        fault.end = injection.end.count();
        fault.fraction = injection.fraction;
        if (injection.mode == FailureMode::bus_stuck) {
            const auto bus = std::ranges::find_if(buses, [&target](const BusBinding& b) { return b.name == target; });
            if (bus == buses.end()) {
                throw SignalConfigError("bus_stuck on '" + target + "': not a bound bus");
            }
            fault.bus = bus->index;
        } else {
            const auto found = placed.find(target);
            if (found == placed.end()) {
                throw SignalConfigError("bus fault on '" + target + "': not a bus-bound component");
            }
            fault.bus = found->second.first;
            fault.device = found->second.second;
            if (injection.mode == FailureMode::bus_corrupt) {
                const std::size_t window = corrupt_windows[target]++;
                fault.seed = derive_child_seed(config_.seed, target + "/bus_corrupt/" + std::to_string(window));
            }
        }
        hub_->add_fault(fault);
    }
}

void SignalLayer::step_buses(kernel::SimTime t, bool first) {
    if (pin_outputs_.peripheral_epoch != peripheral_epoch_) {
        peripheral_epoch_ = pin_outputs_.peripheral_epoch;
        std::string cause = "reset";
        if (pin_outputs_.peripheral_reset_cause == pins::PeripheralResetCause::brownout) {
            cause = "brownout";
        }
        if (hub_ != nullptr) {
            hub_->drop_all(cause);
        }
        for (FrameSlot& slot : frames_) {
            slot.frame->controller_reset();
        }
        record_transactions(t);
    }
    if (first || hub_ == nullptr) {
        return;
    }
    const std::span<const pins::BusRequest> requests(pin_outputs_.bus_request.data(), pin_outputs_.bus_request_count);
    hub_->step(consumer_tick_ - 1, requests, bus_inputs_);
    replay_bus_log(t);
    for (const SerialSlot& slot : serial_) {
        if (slot.sensor != nullptr) {
            slot.sensor->select(*slot.device);
        }
    }
}

// Emulated mode (ADR 0019 decision 3, route 2): the accesses the firmware made to the emulated bus target during
// the previous period, replayed into the devices in order at the step the hub executes that period's requests, so
// control-register writes act from this tick and data reads clear their ready bits (SIG-044) as in native mode.
void SignalLayer::replay_bus_log(kernel::SimTime t) {
    for (std::size_t index = 0; index < pin_outputs_.bus_log_count; ++index) {
        const pins::BusLogEntry& entry = pin_outputs_.bus_log.at(index);
        const auto slot = std::ranges::find_if(serial_, [&entry](const SerialSlot& item) {
            return item.bus == entry.bus && item.address == entry.device;
        });
        if (slot == serial_.end()) {
            throw SignalRunError("controller bus_log[" + std::to_string(index) + "] names bus " +
                                 std::to_string(entry.bus) + " device " + std::to_string(entry.device) +
                                 ", where the design binds no serial device");
        }
        std::vector<std::uint8_t> write{entry.reg};
        std::size_t read_count = 0;
        std::string access = "write";
        if (entry.read != 0U) {
            read_count = entry.count;
            access = "read";
        } else {
            write.insert(write.end(), entry.data.begin(), entry.data.begin() + entry.count);
        }
        const DeviceReply reply = slot->device->transfer(slot->kind, write, read_count, consumer_tick_);
        std::string bus_name = "bus " + std::to_string(entry.bus);
        for (const BusBinding& bus : config_.bindings.buses()) {
            if (bus.index == entry.bus) {
                bus_name = bus.name;
            }
        }
        event(t, bus_name, "bus_transaction",
              "device " + std::to_string(entry.device) + " register " + std::to_string(entry.reg) + " " + access +
                  " " + std::to_string(entry.count) + " status " + status_name(reply.status) + " emulated");
    }
}

// Emulated mode: each served device's registers as a read would return them now, after this tick's latch, and
// whether it acknowledges (powered, no bus_nack window at the tick's time), for the runtime's bus target.
void SignalLayer::fill_bus_images() {
    bus_inputs_.bus_image = {};
    bus_inputs_.bus_image_count = 0;
    if (!config_.serve_bus_images) {
        return;
    }
    const std::int64_t at = consumer_tick_ * controller_period_;
    for (const SerialSlot& slot : serial_) {
        pins::BusImage& image = bus_inputs_.bus_image.at(bus_inputs_.bus_image_count);
        ++bus_inputs_.bus_image_count;
        image.bus = slot.bus;
        image.device = slot.address;
        for (std::size_t address = 0; address < pins::bus_image_bytes; ++address) {
            image.registers.at(address) = slot.device->peek(static_cast<std::uint8_t>(address));
        }
        bool nacked = !slot.device->powered();
        for (const auto& [target, injection] : bus_faults_) {
            if (injection.mode == FailureMode::bus_nack && target == slot.component && injection.start.count() <= at &&
                at < injection.end.count()) {
                nacked = true;
            }
        }
        if (nacked) {
            image.nack = 1;
        }
    }
}

// The sizes the board interface cannot express on a target end the run naming the field and its value (ADR 0018
// "Contract errors", invariant 7), before the hub reads a byte of the request.
void SignalLayer::check_controller_requests() const {
    const std::size_t count = pin_outputs_.bus_request_count;
    if (count > pins::bus_transactions) {
        throw SignalRunError("controller bus_request_count is " + std::to_string(count) + ", over " +
                             std::to_string(pins::bus_transactions));
    }
    for (std::size_t index = 0; index < count; ++index) {
        const pins::BusRequest& request = pin_outputs_.bus_request.at(index);
        const std::string field = "controller bus_request[" + std::to_string(index) + "].";
        if (request.write_count > pins::bus_write_bytes) {
            throw SignalRunError(field + "write_count is " + std::to_string(request.write_count) + ", over " +
                                 std::to_string(pins::bus_write_bytes));
        }
        if (request.read_count > pins::bus_read_bytes) {
            throw SignalRunError(field + "read_count is " + std::to_string(request.read_count) + ", over " +
                                 std::to_string(pins::bus_read_bytes));
        }
    }
    for (std::size_t channel = 0; channel < pins::frame_channels; ++channel) {
        const std::uint8_t code = pin_outputs_.frame_read.at(channel);
        const bool bound =
            std::ranges::any_of(frames_, [channel](const FrameSlot& slot) { return slot.channel == channel; });
        if (code != 0U && !bound) {
            throw SignalRunError("controller frame_read " + std::to_string(channel) + " is " + std::to_string(code) +
                                 ", but the design binds no frame device on channel " + std::to_string(channel) +
                                 " (round 7 ruling 13)");
        }
    }
    if (pin_outputs_.bus_log_count > pins::bus_log_entries) {
        throw SignalRunError("controller bus_log_count is " + std::to_string(pin_outputs_.bus_log_count) + ", over " +
                             std::to_string(pins::bus_log_entries));
    }
    for (std::size_t index = 0; index < pin_outputs_.bus_log_count; ++index) {
        const pins::BusLogEntry& entry = pin_outputs_.bus_log.at(index);
        if (entry.read == 0U && entry.count > pins::bus_log_data_bytes) {
            throw SignalRunError("controller bus_log[" + std::to_string(index) + "].count is " +
                                 std::to_string(entry.count) + " for a write, over " +
                                 std::to_string(pins::bus_log_data_bytes));
        }
    }
    if (count > 0 && hub_ == nullptr) {
        throw SignalRunError("controller issued " + std::to_string(count) +
                             " bus requests, which no bus can answer: the design binds none and its controller is not "
                             "a whole-hertz rate no faster than the signal layer (SIG-040)");
    }
}

void SignalLayer::power_devices() {
    for (SerialSlot& slot : serial_) {
        if (slot.rail.has_value()) {
            slot.device->power(rails_[*slot.rail].on);
            if (slot.sensor != nullptr) {
                slot.sensor->select(*slot.device);
            }
        }
    }
    for (FrameSlot& slot : frames_) {
        if (slot.rail.has_value()) {
            slot.frame->power(rails_[*slot.rail].on);
        }
    }
}

void SignalLayer::latch_devices() {
    for (SerialSlot& slot : serial_) {
        slot.device->latch(consumer_tick_, entries_[slot.entry].component->output_values());
    }
}

void SignalLayer::step_frames(bool first) {
    for (FrameSlot& slot : frames_) {
        FrameWords now{};
        for (std::size_t index = 0; index < now.size(); ++index) {
            const double volts =
                slot.amplifier->converter_voltage(slot.spec.channel_a.at(index), slot.spec.gains.at(index));
            now.at(index) = hx711_code(volts, slot.spec.avdd);
        }
        if (!first) {
            const std::uint8_t code = pin_outputs_.frame_read.at(slot.channel);
            const bool known = code == 0 || (code >= frame_selection_first && code <= frame_selection_last);
            if (!known) {
                throw SignalRunError("controller frame_read " + std::to_string(slot.channel) + " is " +
                                     std::to_string(code) + ", not 0, 25, 26 or 27");
            }
            slot.frame->step(consumer_tick_, code, slot.previous, now);
        }
        slot.previous = now;
        bus_inputs_.frame_ready.at(slot.channel) = slot.frame->ready();
        bus_inputs_.frame_value.at(slot.channel) = slot.frame->value();
        bus_inputs_.frame_read_done.at(slot.channel) = slot.frame->read_done();
        bus_inputs_.frame_word.at(slot.channel) = slot.frame->pending_word();
    }
}

void SignalLayer::record_transactions(kernel::SimTime t) {
    if (hub_ == nullptr) {
        return;
    }
    for (const BusTransactionRecord& record : hub_->take_records()) {
        std::string bus_name = "bus " + std::to_string(record.bus);
        std::int64_t clock = 1;
        for (const BusBinding& bus : config_.bindings.buses()) {
            if (bus.index == record.bus) {
                bus_name = bus.name;
                clock = bus.clock_hz;
            }
        }
        std::string detail = "device " + std::to_string(record.device) + " tag " + std::to_string(record.tag) +
                             " write " + std::to_string(record.write_count) + " read " +
                             std::to_string(record.read_count);
        if (!record.cause.empty()) {
            event(t, bus_name, "bus_dropped", detail + " cause " + record.cause);
            continue;
        }
        const auto scale = static_cast<double>(clock) * static_cast<double>(controller_hz_);
        detail += " status " + status_name(record.status) + " start " +
                  format_number(static_cast<double>(record.start_scaled) / scale) + " s end " +
                  format_number(static_cast<double>(record.end_scaled) / scale) + " s";
        if (!record.corrupted.empty()) {
            detail += " corrupt";
            for (std::size_t index = 0; index < record.corrupted.size(); ++index) {
                std::string separator = ",";
                if (index == 0) {
                    separator = " ";
                }
                detail += separator + std::to_string(record.corrupted[index]);
            }
        }
        event(t, bus_name, "bus_transaction", std::move(detail));
    }
}

void SignalLayer::inject_bus_fault(std::string_view target, const FailureInjection& injection) {
    if (started_) {
        throw std::invalid_argument("signal layer: bus fault injected after start");
    }
    validate_injection(injection);
    const bool bus_mode = injection.mode == FailureMode::bus_nack || injection.mode == FailureMode::bus_stuck ||
                          injection.mode == FailureMode::bus_corrupt;
    if (!bus_mode) {
        throw std::invalid_argument("signal layer: '" + std::string(target) + "' gets a fault that is not a bus fault");
    }
    bus_faults_.emplace_back(std::string(target), injection);
}

const SerialDevice* SignalLayer::serial_device(std::string_view component) const {
    for (const SerialSlot& slot : serial_) {
        if (entries_[slot.entry].component->instance_name() == component) {
            return slot.device.get();
        }
    }
    return nullptr;
}

// The controller steps after the layer within a tick, so it has consumed what the layer published at its last step,
// and published new outputs, when one of its period boundaries lies in [last layer step, t).
bool SignalLayer::controller_stepped_before(kernel::SimTime t) const {
    if (!last_step_.has_value()) {
        return true;
    }
    const std::int64_t from = last_step_->count();
    const std::int64_t next = ((from + controller_period_ - 1) / controller_period_) * controller_period_;
    return next < t.count();
}

void SignalLayer::event(kernel::SimTime t, std::string source, std::string kind, std::string detail) {
    events_.push_back(kernel::RecordedEvent{t, std::move(source), std::move(kind), std::move(detail)});
}

// ===== ReadPinOutputs ==============================================================================================
// SIG-038: of the N pulses of one controller tick the layer's step j of its R in that tick takes the whole ones due by
// its end less those due before it, floor((j + 1) N / R) - floor(j N / R): N in all, and none after the R.
std::uint32_t SignalLayer::pulses_due(std::size_t channel) const {
    if (layer_step_ >= layer_steps_) {
        return 0;
    }
    const auto whole = static_cast<std::uint64_t>(tick_pulses_.at(channel));
    const auto step = static_cast<std::uint64_t>(layer_step_);
    const auto steps = static_cast<std::uint64_t>(layer_steps_);
    return static_cast<std::uint32_t>((((step + 1) * whole) / steps) - ((step * whole) / steps));
}

void SignalLayer::read_pin_outputs(bool fresh) {
    ++layer_step_;
    if (fresh) {
        layer_step_ = 0;
        tick_pulses_ = pin_outputs_.step_count;
    }
    for (const ResolvedSlot& slot : slots_) {
        switch (slot.field) {
            case PinField::step_count:
                bus_[slot.bus] = static_cast<double>(pulses_due(slot.channel));
                break;
            case PinField::direction:
                bus_[slot.bus] = static_cast<double>(pin_outputs_.direction.at(slot.channel) != 0U);
                break;
            case PinField::enable:
                bus_[slot.bus] = static_cast<double>(pin_outputs_.enable.at(slot.channel) != 0U);
                break;
            case PinField::digital_out:
                bus_[slot.bus] = static_cast<double>(pin_outputs_.digital_out.at(slot.channel) != 0U);
                break;
            case PinField::uart_tx: {
                bus_[slot.bus] = 0.0;
                if (!fresh) {
                    break;
                }
                if (pin_outputs_.uart_tx_count > pins::uart_buffer_bytes) {
                    throw SignalRunError("controller sent " + std::to_string(pin_outputs_.uart_tx_count) +
                                         " UART bytes in one tick, over 64");
                }
                link_->accept_controller_bytes(
                    std::span<const std::uint8_t>(pin_outputs_.uart_tx.data(), pin_outputs_.uart_tx_count));
                bus_[slot.bus] = static_cast<double>(pin_outputs_.uart_tx_count);
                break;
            }
            case PinField::digital_in:
            case PinField::counter_delta:
            case PinField::adc_sample:
            case PinField::uart_rx:
                break;
        }
    }
}

// ===== ApportionDriveTorques =====================================================================================
void SignalLayer::apportion_drive_torques() {
    read_back_ = state_.joint_drive_torques;
    for (Entry& entry : entries_) {
        entry.shares.clear();
    }
    struct Part {
        std::size_t entry = 0;
        double spring = 0.0;
        double stiffness = 0.0;
        double damping = 0.0;
    };
    const auto add_share = [this](std::size_t e, std::size_t joint, double torque) {
        for (kernel::JointDriveTorque& share : entries_[e].shares) {
            if (share.joint == joint) {
                share.torque += torque;
                return;
            }
        }
        entries_[e].shares.push_back(kernel::JointDriveTorque{joint, torque});
    };
    for (const kernel::JointDriveTorque& applied : read_back_) {
        const std::size_t joint = applied.joint;
        std::vector<std::size_t> idle;
        std::vector<Part> parts;
        std::vector<const kernel::JointDrive*> drives;
        for (std::size_t e = 0; e < entries_.size(); ++e) {
            for (const kernel::JointDrive& drive : entries_[e].published) {
                if (drive.joint != joint) {
                    continue;
                }
                if (drive.enabled) {
                    parts.push_back(Part{e, 0.0, drive.stiffness, drive.damping});
                    drives.push_back(&drive);
                } else {
                    idle.push_back(e);
                }
            }
        }
        for (const std::size_t e : idle) {
            add_share(e, joint, 0.0);
        }
        if (parts.size() == 1) {
            add_share(parts[0].entry, joint, applied.torque);
        }
        if (parts.size() <= 1) {
            continue;
        }
        if (joint >= state_.joint_positions.size()) {
            throw SignalRunError("signal layer: drives on joint " + std::to_string(joint) +
                                 " outside the published joint positions");
        }
        const double theta = state_.joint_positions[joint];
        double omega = 0.0;
        if (positions_primed_ && joint < last_positions_.size() && period_seconds_ > 0.0) {
            omega = (theta - last_positions_[joint]) / period_seconds_;
        }
        double sum = 0.0;
        double magnitude = 0.0;
        double stiffness = 0.0;
        double damping = 0.0;
        for (std::size_t i = 0; i < parts.size(); ++i) {
            parts[i].spring = (drives[i]->stiffness * (drives[i]->rest - theta)) - (drives[i]->damping * omega);
            sum += parts[i].spring;
            magnitude += std::fabs(parts[i].spring);
            stiffness += parts[i].stiffness;
            damping += parts[i].damping;
        }
        const double residual = applied.torque - sum;
        for (const Part& part : parts) {
            double weight = 1.0 / static_cast<double>(parts.size());
            if (magnitude > 0.0) {
                weight = std::fabs(part.spring) / magnitude;
            } else if (stiffness > 0.0) {
                weight = part.stiffness / stiffness;
            } else if (damping > 0.0) {
                weight = part.damping / damping;
            }
            add_share(part.entry, joint, part.spring + (residual * weight));
        }
    }
}

// ===== RunStage ====================================================================================================
void SignalLayer::run_stage(Stage stage, kernel::SimTime t) {
    for (Entry& entry : entries_) {
        if (entry.stage != stage) {
            continue;
        }
        SignalComponent& component = *entry.component;
        component.begin_tick(t);
        for (std::size_t i = 0; i < entry.input_sources.size(); ++i) {
            entry.input_values[i] = bus_[entry.input_sources[i]];
        }
        component.set_inputs(entry.input_values);
        if (entry.shares.empty()) {
            component.sample(state_);
        } else {
            for (kernel::JointDriveTorque& applied : state_.joint_drive_torques) {
                for (const kernel::JointDriveTorque& share : entry.shares) {
                    if (share.joint == applied.joint) {
                        applied.torque = share.torque;
                    }
                }
            }
            component.sample(state_);
            state_.joint_drive_torques = read_back_;
        }
        component.latch_outputs();
        for (std::string& line : component.take_notes()) {
            event(t, std::string(component.instance_name()), "approximation", std::move(line));
        }
        const std::span<const double> values = component.output_values();
        for (std::size_t i = 0; i < entry.output_bus.size(); ++i) {
            bus_[entry.output_bus[i]] = values[i];
        }
    }
}

// ===== UpdateRails =================================================================================================
void SignalLayer::update_rails(kernel::SimTime t) {
    for (std::size_t r = 0; r < rails_.size(); ++r) {
        const ResolvedRail& wiring = rail_wiring_[r];
        const double supply = bus_[wiring.supply];
        const bool gates_closed = std::all_of(wiring.gates.begin(), wiring.gates.end(),
                                              [this](std::size_t gate) { return level(bus_[gate]); });
        const bool on = supply > 0.0 && gates_closed;
        double voltage = 0.0;
        if (on) {
            voltage = supply;
        }
        if (on != rails_[r].on && t.count() > 0) {
            std::string kind = "rail_off";
            if (on) {
                kind = "rail_on";
            }
            event(t, rails_[r].name, std::move(kind), format_number(voltage) + " V");
        }
        rails_[r].on = on;
        rails_[r].voltage = voltage;
        for (const std::size_t consumer : wiring.consumers) {
            bus_[consumer] = voltage;
        }
    }
}

// ===== WritePinInputs ==============================================================================================
void SignalLayer::write_pin_inputs(bool consumed) {
    const pins::PinInputs held = pin_inputs_;
    pin_inputs_ = pins::PinInputs{};
    if (!consumed) {
        pin_inputs_.counter_delta = held.counter_delta;
        pin_inputs_.uart_rx = held.uart_rx;
        pin_inputs_.uart_rx_count = held.uart_rx_count;
    }
    pin_inputs_.bus_reply = bus_inputs_.bus_reply;
    pin_inputs_.bus_reply_count = bus_inputs_.bus_reply_count;
    pin_inputs_.bus_refused_tag = bus_inputs_.bus_refused_tag;
    pin_inputs_.bus_refused_count = bus_inputs_.bus_refused_count;
    pin_inputs_.bus_refused_bus = bus_inputs_.bus_refused_bus;
    pin_inputs_.bus_refused_device = bus_inputs_.bus_refused_device;
    pin_inputs_.frame_ready = bus_inputs_.frame_ready;
    pin_inputs_.frame_value = bus_inputs_.frame_value;
    pin_inputs_.frame_read_done = bus_inputs_.frame_read_done;
    pin_inputs_.bus_image = bus_inputs_.bus_image;
    pin_inputs_.bus_image_count = bus_inputs_.bus_image_count;
    pin_inputs_.frame_word = bus_inputs_.frame_word;
    for (const ResolvedSlot& slot : slots_) {
        const double value = bus_[slot.bus];
        switch (slot.field) {
            case PinField::digital_in:
                pin_inputs_.digital_in.at(slot.channel) = static_cast<std::uint8_t>(level(value));
                break;
            case PinField::counter_delta: {
                const std::int64_t sum = pin_inputs_.counter_delta.at(slot.channel) + std::llround(value);
                if (sum > std::numeric_limits<std::int32_t>::max() || sum < std::numeric_limits<std::int32_t>::min()) {
                    throw SignalRunError("counter channel " + std::to_string(slot.channel) + " overflows in a tick");
                }
                pin_inputs_.counter_delta.at(slot.channel) = static_cast<std::int32_t>(sum);
                break;
            }
            case PinField::adc_sample:
                pin_inputs_.adc_sample.at(slot.channel) =
                    static_cast<std::uint16_t>(std::lround(std::clamp(value, 0.0, adc_max)));
                break;
            case PinField::uart_rx: {
                const std::span<const std::uint8_t> bytes = link_->controller_rx();
                const std::size_t held_bytes = pin_inputs_.uart_rx_count;
                if (held_bytes + bytes.size() > pins::uart_buffer_bytes) {
                    throw SignalRunError("UART rx: " + std::to_string(held_bytes + bytes.size()) +
                                         " bytes for one controller step, over 64 (SIG-038)");
                }
                std::copy(bytes.begin(), bytes.end(),
                          pin_inputs_.uart_rx.begin() + static_cast<std::ptrdiff_t>(held_bytes));
                pin_inputs_.uart_rx_count = static_cast<std::uint16_t>(held_bytes + bytes.size());
                break;
            }
            case PinField::step_count:
            case PinField::direction:
            case PinField::enable:
            case PinField::digital_out:
            case PinField::uart_tx:
                break;
        }
    }
}

// ===== Step ========================================================================================================
void SignalLayer::step(kernel::SimTime t, kernel::Duration /*dt*/) {
    if (!started_) {
        throw SignalRunError("signal layer stepped before start");
    }
    events_.clear();
    step_status_.clear();
    const bool controller_stepped = controller_stepped_before(t);
    const bool first = !last_step_.has_value();
    last_step_ = t;
    read_pin_outputs(controller_stepped);
    if (first) {
        for (std::string& line : start_notes_) {
            event(t, config_.name, "approximation", std::move(line));
        }
        start_notes_.clear();
    }
    if (controller_stepped && !first) {
        check_controller_requests();
    }
    const bool bus_tick = controller_stepped && controller_hz_ > 0;
    if (bus_tick) {
        consumer_tick_ = (t.count() + controller_period_ - 1) / controller_period_;
        step_buses(t, first);
    }
    if (link_ != nullptr) {
        for (StatusMessage& status : link_->take_status()) {
            std::string detail = status.label;
            const MessageSpec& status_spec = link_->codec().spec(status.message.name);
            for (std::size_t f = 0; f < status.message.fields.size(); ++f) {
                detail += " " + status_spec.fields.at(f) + "=" + format_number(status.message.fields[f]);
            }
            event(t, std::string(link_->instance_name()), "operator_status", std::move(detail));
            step_status_.push_back(status);
            status_.push_back(std::move(status));
        }
        for (const OperatorMessage& command : link_->take_posted()) {
            const MessageSpec& command_spec = link_->codec().spec(command.name);
            std::string detail = command_spec.label;
            for (std::size_t f = 0; f < command.fields.size(); ++f) {
                detail += " " + command_spec.fields.at(f) + "=" + format_number(command.fields[f]);
            }
            event(t, std::string(link_->instance_name()), "operator_command", std::move(detail));
        }
    }
    apportion_drive_torques();
    run_stage(Stage::power, t);
    update_rails(t);
    power_devices();
    run_stage(Stage::sensor, t);
    if (bus_tick) {
        latch_devices();
        fill_bus_images();
    }
    run_stage(Stage::front_end, t);
    if (bus_tick) {
        step_frames(first);
        record_transactions(t);
    }
    run_stage(Stage::driver, t);
    run_stage(Stage::actuator, t);
    write_pin_inputs(controller_stepped);
    std::fill(physics_inputs_.generalized_forces.begin(), physics_inputs_.generalized_forces.end(), 0.0);
    for (std::size_t i = 0; i < actuators_.size(); ++i) {
        if (applied_[i]) {
            physics_inputs_.generalized_forces[actuators_[i].second] += bus_[actuators_[i].first];
        }
    }
    std::vector<kernel::JointDrive> published;
    for (Entry& entry : entries_) {
        const std::span<const kernel::JointDrive> drives = entry.component->joint_drives();
        entry.published.assign(drives.begin(), drives.end());
        published.insert(published.end(), drives.begin(), drives.end());
    }
    physics_inputs_.joint_drives = combine_drives(published);
    last_positions_ = state_.joint_positions;
    positions_primed_ = true;
    for (std::size_t i = 0; i < stall_outputs_.size(); ++i) {
        const double stalled = bus_[stall_outputs_[i]];
        if (level(stalled) && !level(last_stall_[i])) {
            event(t, bus_names_[stall_outputs_[i]], "motor_stall", "demand above available torque");
        }
        last_stall_[i] = stalled;
    }
}

void SignalLayer::on_fault(const kernel::PartyFault& /*fault*/) noexcept {}

void SignalLayer::read_inputs(const kernel::CouplingReader& inputs) {
    if (inputs.has_value(config_.physics_outputs)) {
        state_ = inputs.payload<kernel::PhysicsOutputs>(config_.physics_outputs);
    }
    if (inputs.has_value(config_.pin_outputs)) {
        pin_outputs_ = inputs.payload<pins::PinOutputs>(config_.pin_outputs);
    }
    if (!config_.externals.empty()) {
        const std::string externals = config_.name + ".external_inputs";
        if (inputs.has_value(externals)) {
            for (const auto& [signal, value] : inputs.payload<ExternalInputs>(externals)) {
                set_external_input(signal, value);
            }
        }
    }
    if (link_ != nullptr) {
        const std::string commands = config_.name + ".operator_commands";
        if (inputs.has_value(commands)) {
            const auto& batch = inputs.payload<OperatorCommands>(commands);
            if (!command_sequence_.has_value() || *command_sequence_ != batch.sequence) {
                command_sequence_ = batch.sequence;
                for (const OperatorMessage& message : batch.messages) {
                    link_->post(message);
                }
            }
        }
    }
}

void SignalLayer::write_outputs(kernel::CouplingWriter& outputs) {
    outputs.set(published_[0], kernel::make_payload(pin_inputs_, pins::pin_inputs_kind));
    outputs.set(published_[1], kernel::make_payload(physics_inputs_, "PhysicsInputs"));
    outputs.set(published_[2], kernel::make_payload(rails_, pins::power_rails_kind));
    outputs.set(published_[3], kernel::make_payload(step_status_, operator_status_kind));
}

// ===== Coupling ====================================================================================================
void SignalLayer::set_physical_state(const PhysicalState& state) {
    state_ = state;
}

void SignalLayer::set_pin_outputs(const pins::PinOutputs& outputs) {
    pin_outputs_ = outputs;
}

void SignalLayer::set_external_input(std::string_view signal, double value) {
    const auto it = externals_.find(signal);
    if (it == externals_.end()) {
        throw SignalConfigError("signal '" + std::string(signal) + "' is not an external input");
    }
    bus_[it->second] = value;
}

void SignalLayer::post_operator_message(const OperatorMessage& message) {
    if (link_ == nullptr) {
        throw SignalConfigError("signal layer has no operator link");
    }
    link_->post(message);
}

std::vector<StatusMessage> SignalLayer::take_operator_status() {
    std::vector<StatusMessage> status = std::move(status_);
    status_.clear();
    return status;
}

const pins::PinInputs& SignalLayer::pin_inputs() const noexcept {
    return pin_inputs_;
}

const kernel::PhysicsInputs& SignalLayer::physics_inputs() const noexcept {
    return physics_inputs_;
}

std::span<const PowerRail> SignalLayer::rails() const noexcept {
    return rails_;
}

std::optional<PowerRail> SignalLayer::controller_rail() const {
    for (const PowerRail& rail : rails_) {
        if (rail.name == config_.controller_rail) {
            return rail;
        }
    }
    return std::nullopt;
}

double SignalLayer::signal_value(std::string_view signal) const {
    const auto it = bus_by_name_.find(signal);
    if (it == bus_by_name_.end()) {
        throw SignalConfigError("signal '" + std::string(signal) + "' is not on the layer");
    }
    return bus_[it->second];
}

// ===== Record ======================================================================================================
void SignalLayer::record(kernel::TickRecord& row) const {
    for (const PinBinding& binding : config_.bindings.entries()) {
        const auto it = bus_by_name_.find(binding.signal);
        if (it != bus_by_name_.end()) {
            row.pin_signals.push_back(kernel::SeriesSample{binding.signal, unit_of(binding.mode), bus_[it->second]});
        }
    }
    for (const PowerRail& rail : rails_) {
        row.rails.push_back(kernel::SeriesSample{rail.name + ".voltage", "V", rail.voltage});
        row.rails.push_back(kernel::SeriesSample{rail.name + ".on", "1", static_cast<double>(rail.on)});
    }
    for (std::size_t i = 0; i < actuators_.size(); ++i) {
        row.actuator_efforts.push_back(kernel::SeriesSample{config_.actuators[i].signal, config_.actuators[i].unit,
                                                            bus_[actuators_[i].first]});
    }
    row.events.insert(row.events.end(), events_.begin(), events_.end());
}

}  // namespace mechsim::signals
