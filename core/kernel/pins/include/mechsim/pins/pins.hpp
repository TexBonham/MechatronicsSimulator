#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

// The pin tables and rail state shared by the signal layer and the controller runtime (CTL-014, SIG-024): plain
// data, no physics type, so the controller side of invariant 1 is checkable by include.
namespace mechsim::pins {

// Fixed contract sizes, identical to the board interface C header (board_interface/, brief C6); not overridable.
inline constexpr std::size_t digital_in_channels = 32;
inline constexpr std::size_t counter_channels = 8;
inline constexpr std::size_t adc_channels = 16;
inline constexpr std::size_t uart_buffer_bytes = 64;
inline constexpr std::size_t stepper_channels = 8;
inline constexpr std::size_t digital_out_channels = 32;
inline constexpr std::size_t event_log_entries = 16;
inline constexpr std::size_t bus_count = 4;
inline constexpr std::size_t bus_transactions = 8;
inline constexpr std::size_t bus_write_bytes = 16;
inline constexpr std::size_t bus_read_bytes = 32;
inline constexpr std::size_t frame_channels = 4;

// Bus transaction status codes (ADR 0018).
inline constexpr std::uint8_t bus_ok = 0;
inline constexpr std::uint8_t bus_nack = 1;
inline constexpr std::uint8_t bus_error = 2;
inline constexpr std::uint8_t bus_refused = 3;

// Why the controller's own peripherals were reset (ADR 0018 "Reset, brownout, freeze, slow-down").
enum class PeripheralResetCause : std::uint8_t { none = 0, reset = 1, brownout = 2 };

struct BusRequest {
    std::uint8_t bus = 0;
    std::uint8_t device = 0;  // I2C 7-bit address or SPI chip-select index
    std::uint8_t write_count = 0;
    std::uint8_t read_count = 0;
    std::array<std::uint8_t, bus_write_bytes> write{};
    std::uint16_t tag = 0;
};

struct BusReply {
    std::uint16_t tag = 0;
    std::uint8_t bus = 0;
    std::uint8_t device = 0;
    std::uint8_t status = bus_ok;
    std::uint8_t read_count = 0;
    std::array<std::uint8_t, bus_read_bytes> read{};
};

// Polled semantics (CTL-004, ADR 0011 C3): levels latched at the sync point, counter deltas accumulated during the
// tick, bytes that arrived during the tick, nothing interrupts the tick. No rail field: the rail reaches the
// runtime through reset() and brownout() (CTL-013).
struct PinInputs {
    std::array<std::uint8_t, digital_in_channels> digital_in{};  // 0 or 1
    std::array<std::int32_t, counter_channels> counter_delta{};  // counts accumulated during the tick
    std::array<std::uint16_t, adc_channels> adc_sample{};
    std::array<std::uint8_t, uart_buffer_bytes> uart_rx{};
    std::uint16_t uart_rx_count = 0;
    std::array<BusReply, bus_transactions> bus_reply{};  // completion order
    std::uint8_t bus_reply_count = 0;
    std::array<std::uint16_t, bus_transactions> bus_refused_tag{};  // the previous tick's requests not accepted
    std::uint8_t bus_refused_count = 0;
    std::array<std::uint8_t, frame_channels> frame_ready{};  // data-ready level
    std::array<std::int32_t, frame_channels> frame_value{};  // last word read, sign-extended, held
    std::array<std::uint8_t, frame_channels> frame_read_done{};
    // Runtime side only, not in the board interface: the bus and device of each refused tag, for the drop events of
    // a controller reset.
    std::array<std::uint8_t, bus_transactions> bus_refused_bus{};
    std::array<std::uint8_t, bus_transactions> bus_refused_device{};
};

struct EventLogEntry {
    std::uint8_t code = 0;
    std::uint16_t arg = 0;
};

struct PinOutputs {
    std::array<std::uint32_t, stepper_channels> step_count{};  // pulses this tick
    std::array<std::uint8_t, stepper_channels> direction{};
    std::array<std::uint8_t, stepper_channels> enable{};
    std::array<std::uint8_t, digital_out_channels> digital_out{};
    std::array<std::uint8_t, uart_buffer_bytes> uart_tx{};
    std::uint16_t uart_tx_count = 0;
    std::uint8_t state_code = 0;  // CTL-018 controller state
    std::uint8_t fault_code = 0;  // CTL-018 fault
    std::array<EventLogEntry, event_log_entries> event_log{};  // CTL-018 fault log
    std::uint8_t event_count = 0;
    std::array<BusRequest, bus_transactions> bus_request{};  // this tick's requests, oldest first
    std::uint8_t bus_request_count = 0;
    std::array<std::uint8_t, frame_channels> frame_read{};  // 0, or 25 to 27: read now and select the next
    // Runtime side only, not in the board interface: counts the resets of the controller's own peripherals (reset,
    // brownout), so the signal layer drops transactions in flight when it changes (ADR 0018), and the last cause.
    std::uint32_t peripheral_epoch = 0;
    PeripheralResetCause peripheral_reset_cause = PeripheralResetCause::none;
};

// State of one power rail each tick (SIG-015, SIG-022, REC-006). The controller runtime receives this and pin
// inputs, nothing else (CTL-014).
struct PowerRail {
    std::string name;
    double voltage = 0.0;  // V
    bool on = false;
};

// Payload kinds in the kernel's coupling table (KER-008).
inline constexpr const char* pin_inputs_kind = "PinInputs";
inline constexpr const char* pin_outputs_kind = "PinOutputs";
inline constexpr const char* power_rails_kind = "PowerRails";

}  // namespace mechsim::pins
