#include "mechsim/signals/pin_binding.hpp"

#include <algorithm>
#include <cstdint>
#include <optional>
#include <set>
#include <string>
#include <span>
#include <string_view>
#include <utility>

#include "mechsim/pins/pins.hpp"
#include "mechsim/signals/signal_name.hpp"

namespace mechsim::signals {

std::optional<BusKind> bus_kind_of(PeripheralMode mode) noexcept {
    switch (mode) {
        case PeripheralMode::i2c_scl:
        case PeripheralMode::i2c_sda:
            return BusKind::i2c;
        case PeripheralMode::spi_sck:
        case PeripheralMode::spi_mosi:
        case PeripheralMode::spi_miso:
        case PeripheralMode::spi_cs:
            return BusKind::spi;
        case PeripheralMode::digital_input:
        case PeripheralMode::digital_output:
        case PeripheralMode::counter_input:
        case PeripheralMode::adc_input:
        case PeripheralMode::pulse_output:
        case PeripheralMode::uart_rx:
        case PeripheralMode::uart_tx:
            return std::nullopt;
    }
    return std::nullopt;
}

bool PinBindingTable::pin_taken(std::string_view pin) const {
    const bool signal = std::ranges::any_of(entries_, [pin](const PinBinding& entry) { return entry.pin == pin; });
    const bool bus = std::ranges::any_of(buses_, [pin](const BusBinding& binding) {
        return std::ranges::any_of(binding.pins, [pin](const BusPin& taken) { return taken.pin == pin; });
    });
    const bool frame = std::ranges::any_of(
        frames_, [pin](const FrameBinding& binding) { return binding.clock_pin == pin || binding.data_pin == pin; });
    return signal || bus || frame;
}

void PinBindingTable::add(PinBinding binding) {
    if (!is_dotted_signal_name(binding.signal)) {
        throw PinBindingError("signal '" + binding.signal + "' is not a dotted instance.signal name");
    }
    if (binding.pin.empty()) {
        throw PinBindingError("signal '" + binding.signal + "' has an empty pin");
    }
    if (bus_kind_of(binding.mode).has_value()) {
        throw PinBindingError("signal '" + binding.signal + "' names a bus pin mode; buses bind through add_bus");
    }
    if (pin_taken(binding.pin) && !find_pin(binding.pin).has_value()) {
        throw PinBindingError("pin '" + binding.pin + "' is already bound to a bus or frame device");
    }
    for (const PinBinding& entry : entries_) {
        if (entry.signal == binding.signal) {
            throw PinBindingError("signal '" + binding.signal + "' is already bound to pin '" + entry.pin + "'");
        }
        if (entry.pin == binding.pin) {
            throw PinBindingError("pin '" + binding.pin + "' is already bound to signal '" + entry.signal + "'");
        }
    }
    entries_.push_back(std::move(binding));
}

std::optional<PinBinding> PinBindingTable::find_signal(std::string_view signal) const {
    for (const PinBinding& entry : entries_) {
        if (entry.signal == signal) {
            return entry;
        }
    }
    return std::nullopt;
}

std::optional<PinBinding> PinBindingTable::find_pin(std::string_view pin) const {
    for (const PinBinding& entry : entries_) {
        if (entry.pin == pin) {
            return entry;
        }
    }
    return std::nullopt;
}

std::span<const PinBinding> PinBindingTable::entries() const noexcept {
    return entries_;
}

void PinBindingTable::add_bus(BusBinding bus) {
    const std::string name = "bus '" + bus.name + "'";
    if (bus.name.empty()) {
        throw PinBindingError("a bus needs a name");
    }
    if (bus.index >= pins::bus_count) {
        throw PinBindingError(name + ": index " + std::to_string(bus.index) + " is above 3");
    }
    if (bus.clock_hz <= 0) {
        throw PinBindingError(name + ": clock must be positive");
    }
    for (const BusBinding& other : buses_) {
        if (other.name == bus.name || other.index == bus.index) {
            throw PinBindingError(name + ": name or index " + std::to_string(bus.index) + " is bound to bus '" +
                                  other.name + "'");
        }
    }
    std::set<std::string> pins_seen;
    for (const BusPin& pin : bus.pins) {
        const std::optional<BusKind> kind = bus_kind_of(pin.mode);
        if (!kind.has_value() || *kind != bus.kind) {
            throw PinBindingError(name + ": pin '" + pin.pin + "' has a mode that is not of the bus's kind");
        }
        if (pin.pin.empty() || pin_taken(pin.pin) || !pins_seen.insert(pin.pin).second) {
            throw PinBindingError(name + ": pin '" + pin.pin + "' is empty or already bound");
        }
    }
    if (bus.devices.empty()) {
        throw PinBindingError(name + ": no device");
    }
    std::set<std::uint8_t> addresses;
    for (const BusDevice& device : bus.devices) {
        if (!is_instance_name(device.component)) {
            throw PinBindingError(name + ": device '" + device.component + "' is not an instance name");
        }
        if (!addresses.insert(device.address).second) {
            throw PinBindingError(name + ": two devices at address " + std::to_string(device.address));
        }
    }
    buses_.push_back(std::move(bus));
}

void PinBindingTable::add_frame(FrameBinding frame) {
    const std::string name = "frame device '" + frame.component + "'";
    if (!is_instance_name(frame.component)) {
        throw PinBindingError(name + ": not an instance name");
    }
    if (frame.channel >= pins::frame_channels) {
        throw PinBindingError(name + ": channel " + std::to_string(frame.channel) + " is above 3");
    }
    if (frame.rate_num <= 0 || frame.rate_den <= 0) {
        throw PinBindingError(name + ": data rate must be positive");
    }
    for (const FrameBinding& other : frames_) {
        if (other.channel == frame.channel || other.component == frame.component) {
            throw PinBindingError(name + ": channel " + std::to_string(frame.channel) + " or component is bound to '" +
                                  other.component + "'");
        }
    }
    const bool distinct = frame.clock_pin != frame.data_pin;
    if (frame.clock_pin.empty() || frame.data_pin.empty() || !distinct || pin_taken(frame.clock_pin) ||
        pin_taken(frame.data_pin)) {
        throw PinBindingError(name + ": pins '" + frame.clock_pin + "' and '" + frame.data_pin +
                              "' must be two unbound pins");
    }
    frames_.push_back(std::move(frame));
}

std::span<const BusBinding> PinBindingTable::buses() const noexcept {
    return buses_;
}

std::span<const FrameBinding> PinBindingTable::frames() const noexcept {
    return frames_;
}

}  // namespace mechsim::signals
