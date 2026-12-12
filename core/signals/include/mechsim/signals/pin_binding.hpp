#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "mechsim/signals/serial_bus.hpp"

namespace mechsim::signals {

enum class PeripheralMode : std::uint8_t {
    digital_input,
    digital_output,
    counter_input,  // encoder interface or pulse counter: counts accumulated over the tick (CTL-004)
    adc_input,
    pulse_output,  // step pulses: count per tick
    uart_rx,
    uart_tx,
    i2c_scl,  // bus pins (ADR 0018): bound through a BusBinding, never a PinBinding
    i2c_sda,
    spi_sck,
    spi_mosi,
    spi_miso,
    spi_cs,
};

// The bus kind a bus pin mode belongs to; nullopt for a signal pin mode.
[[nodiscard]] std::optional<BusKind> bus_kind_of(PeripheralMode mode) noexcept;

class PinBindingError : public std::invalid_argument {
public:
    using std::invalid_argument::invalid_argument;
};

// One entry: a dotted signal name bound to one MCU pin in one peripheral mode (SIG-023). Pin names are the chip's
// pin map names, opaque here.
struct PinBinding {
    std::string signal;
    std::string pin;
    PeripheralMode mode = PeripheralMode::digital_input;
};

struct BusPin {
    std::string pin;
    PeripheralMode mode = PeripheralMode::i2c_scl;
};

// A serial device on a bound bus: its component instance and the request's `device` byte that selects it (the I2C
// 7-bit address, or the SPI chip-select index).
struct BusDevice {
    std::string component;
    std::uint8_t address = 0;
};

// One bus of the design (ADR 0018 "Binding"): its board-interface index, kind, clock in whole hertz, pins and devices.
struct BusBinding {
    std::string name;
    BusKind kind = BusKind::i2c;
    std::uint8_t index = 0;
    std::int64_t clock_hz = 0;
    std::vector<BusPin> pins;
    std::vector<BusDevice> devices;
};

// A frame device on a frame channel: its component, channel 0 to 3, its data rate rate_num / rate_den samples per
// second, and its clock (digital_output) and data (digital_input) pins.
struct FrameBinding {
    std::string component;
    std::uint8_t channel = 0;
    std::int64_t rate_num = 0;
    std::int64_t rate_den = 1;
    std::string clock_pin;
    std::string data_pin;
};

// Every value crossing between the signal layer and the controller runtime crosses through an entry of this table
// (SIG-024, invariant 1): signal pins one by one, bus traffic through its bus binding, frame words through their frame
// binding (SIG-040, SIG-043). Signal names and pins are each unique across all three; entries keep insertion order
// (determinism).
class PinBindingTable {
public:
    // Throws PinBindingError on a name that is not dotted, an empty pin, a bus pin mode, a duplicate signal or a
    // duplicate pin.
    void add(PinBinding binding);
    // Throws PinBindingError on an empty or repeated name, an index above 3 or repeated, a clock <= 0, a pin whose mode
    // is not of the bus's kind or that is already bound, no device, a device that is not an instance name, or two
    // devices at one address.
    void add_bus(BusBinding bus);
    // Throws PinBindingError on a channel above 3 or repeated, a component bound twice or not an instance name, a rate
    // <= 0, or a pin empty or already bound.
    void add_frame(FrameBinding frame);

    [[nodiscard]] std::optional<PinBinding> find_signal(std::string_view signal) const;
    [[nodiscard]] std::optional<PinBinding> find_pin(std::string_view pin) const;
    [[nodiscard]] std::span<const PinBinding> entries() const noexcept;
    [[nodiscard]] std::span<const BusBinding> buses() const noexcept;
    [[nodiscard]] std::span<const FrameBinding> frames() const noexcept;

private:
    [[nodiscard]] bool pin_taken(std::string_view pin) const;

    std::vector<PinBinding> entries_;
    std::vector<BusBinding> buses_;
    std::vector<FrameBinding> frames_;
};

}  // namespace mechsim::signals
