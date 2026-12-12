#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "mechsim/pins/pins.hpp"
#include "mechsim/signals/bus_kind.hpp"
#include "mechsim/signals/component_base.hpp"
#include "mechsim/signals/signal_component.hpp"

// Serial buses in the signal layer (ADR 0018; SIG-042 timing and capacity, SIG-044 the device facet): the
// register-map device facet, the per-bus clock arithmetic, and the hub that applies the capacity invariant across
// every bound bus. Plain data and integer time: no physics type, no floating point in the bus timing (invariant 4).
namespace mechsim::signals {

// Clocks on the wire for one transaction of w bytes written and r read (ADR 0018 "Capacity rule"): I2C 9 (1 + w) + 1,
// plus 9 (1 + r) + 1 when r > 0, plus 1; SPI 8 (w + r) + 2.
[[nodiscard]] std::int64_t transaction_clocks(BusKind kind, std::int64_t write_count, std::int64_t read_count);

// Clocks of a transaction that ends on a byte not acknowledged (SIG-042): on I2C an address NACK (no device, an
// unpowered one, or a bus_nack fault; `byte` none) ends after START, the address byte with its acknowledge and STOP,
// 1 + 9 + 1; a written byte not acknowledged (`byte`, its index in the write bytes) ends after it, 1 + 9 (byte + 2)
// + 1. SPI has no acknowledge, so its master clocks the whole transaction: transaction_clocks.
[[nodiscard]] std::int64_t nack_clocks(BusKind kind, std::int64_t write_count, std::int64_t read_count,
                                       std::optional<std::int64_t> byte);

// The first controller tick starting at or after a transaction that ends end_clock bus clocks after t = 0, the bus
// at clock_hz and the ticks at tick_hz: the least k with k * clock_hz >= end_clock * tick_hz (integers, no ties lost).
[[nodiscard]] std::int64_t delivery_tick(std::int64_t end_clock_scaled, std::int64_t clock_hz);

enum class RegisterKind : std::uint8_t { constant, control, status, data };
enum class WritePolicy : std::uint8_t { acknowledge, nack };

struct RegisterField {
    std::string name;
    unsigned low_bit = 0;
    unsigned bits = 1;
};

struct ReadyBit {
    unsigned bit = 0;
    std::string rate;  // a rate table's name
};

// One register of a device's map (catalog serial_device, LIB-036).
struct SerialRegister {
    std::string name;
    std::uint8_t address = 0;
    std::uint8_t width = 1;  // bytes, 1 to 4
    bool little_endian = true;
    bool is_signed = false;
    RegisterKind kind = RegisterKind::control;
    std::int64_t value = 0;  // constant: the value; control, status, data: the reset value
    std::vector<RegisterField> fields;   // control: the writable fields
    std::vector<ReadyBit> ready_bits;    // status
    std::string output;                  // data: the component output it reports
    std::string rate;                    // data: its rate table
    std::string scale;                   // data: its scale table
};

struct RateCode {
    std::int64_t code = 0;
    std::int64_t millihertz = 0;  // > 0
};

// A control field's code selects a sampling rate; power_down stops sampling (ADR 0018 gating).
struct RateTable {
    std::string name;
    std::string register_name;
    std::string field;
    std::int64_t power_down = 0;
    std::vector<RateCode> codes;
};

struct ScaleCode {
    std::int64_t code = 0;
    double lsb = 0.0;  // SI units per least significant bit, > 0
};

struct ScaleTable {
    std::string name;
    std::string register_name;
    std::string field;
    std::vector<ScaleCode> codes;
};

// How an SPI transaction's first byte reads or writes, part data (round 7 ruling 8): the bit that marks a read, the
// level it has for a read, and the register address in the other bits (the LSM6DSO: bit 7 set reads).
struct SpiAccess {
    unsigned read_bit = 7;
    bool read_level = true;
};

struct SerialDeviceMap {
    std::vector<SerialRegister> registers;
    std::vector<RateTable> rates;
    std::vector<ScaleTable> scales;
    WritePolicy write_policy = WritePolicy::acknowledge;
    std::optional<SpiAccess> spi;  // none: the part is refused on an SPI bus
};

struct DeviceReply {
    std::uint8_t status = pins::bus_ok;
    std::vector<std::uint8_t> read;
    std::optional<std::size_t> nack_byte;  // NACK of a written byte: its index in the write bytes; none: the address
};

// The SerialDevice facet (SIG-044): answers bus transactions from its register map. Data registers report the
// owner's published sample (noise, resolution and delay already applied, invariant 1), latched at the selected rate,
// converted by the selected scale, rounded half away from zero and saturated to the register width. Gating from the
// reset state: while a rate's code is power_down its data registers hold their reset values and its ready bits stay
// 0; after a rate write executed at layer step n_w, sample m (m >= 1) latches at the first step n with
// (n - n_w) * rate >= m * layer rate, so the first data-ready comes no earlier than one sample period after the write.
// Reading any byte of a data register clears its rate's ready bits. Consecutive registers auto-increment; a read
// covering an unmapped address returns 0x00 there (ruling 5); a write to a read-only or unmapped address follows
// write_policy. Device state survives a controller reset; power(false) returns it to its reset values and the device
// then acknowledges nothing until power(true).
class SerialDevice {
public:
    // Throws SignalConfigError on a map the facet cannot answer from: duplicate or overlapping addresses, a width
    // outside 1 to 4, a data register naming an output, rate or scale that does not exist, a table naming an unknown
    // register or field, a non-positive rate or scale.
    SerialDevice(SerialDeviceMap map, std::vector<std::string> outputs);

    // Layer steps per second, numerator and denominator (the layer's rate); called before the first latch.
    void set_layer_rate(std::int64_t numerator, std::int64_t denominator);
    // One bus transaction executed at layer step `step`: I2C writes the register pointer then data, and reads from
    // the pointer; SPI's first byte is the register address with the map's read bit (`spi`) marking a read of the
    // bytes after it, else a write of the rest. An SPI transaction to a map without `spi` answers ERROR.
    [[nodiscard]] DeviceReply transfer(BusKind kind, std::span<const std::uint8_t> write, std::size_t read_count,
                                       std::int64_t step);
    // Latches the samples due by layer step `step` from the owner's published outputs (parallel to `outputs`).
    void latch(std::int64_t step, std::span<const double> published);
    void power(bool on);
    [[nodiscard]] bool powered() const noexcept;
    [[nodiscard]] bool speaks_spi() const noexcept;
    // The rate a rate table has selected, in Hz: 0 while powered off, at its power-down code or at a code it does not
    // list.
    [[nodiscard]] double selected_rate_hz(std::string_view table) const;
    // Current byte at an address as a read would return it, without the read's side effects (tests).
    [[nodiscard]] std::uint8_t peek(std::uint8_t address) const;

private:
    struct RateState {
        std::int64_t anchor_step = 0;
        std::int64_t latched = 0;
        std::int64_t code = 0;
    };

    void reset_state();
    [[nodiscard]] std::int64_t field_value(const std::string& register_name, const std::string& field) const;
    [[nodiscard]] std::uint8_t read_byte(std::uint8_t address, bool side_effects);
    [[nodiscard]] bool write_byte(std::uint8_t address, std::uint8_t byte, std::int64_t step);
    void apply_rate_changes(std::int64_t step);

    SerialDeviceMap map_;
    std::vector<std::string> outputs_;
    std::vector<std::optional<std::size_t>> byte_register_;  // per address 0 to 255: register index
    std::vector<std::int64_t> values_;                      // per register: current value
    std::vector<RateState> rate_states_;
    std::int64_t layer_num_ = 1;
    std::int64_t layer_den_ = 1;
    std::uint8_t pointer_ = 0;
    bool powered_ = true;
};

// A component whose published sample depends on its device's selections (the output data rate sets the serial IMU's
// noise bandwidth, SIG-045): the layer calls select() with its device before each sensor stage at a controller tick.
class SerialSensor {
public:
    SerialSensor() = default;
    SerialSensor(const SerialSensor&) = default;
    SerialSensor& operator=(const SerialSensor&) = default;
    SerialSensor(SerialSensor&&) = default;
    SerialSensor& operator=(SerialSensor&&) = default;
    virtual ~SerialSensor() = default;

    virtual void select(const SerialDevice& device) = 0;
};

struct SerialBusConfig {
    std::string name;
    BusKind kind = BusKind::i2c;
    std::uint8_t index = 0;   // 0 to pins::bus_count - 1
    std::int64_t clock_hz = 0;
};

// One executed or dropped transaction, for the run's record (SIG-041, Part C).
struct BusTransactionRecord {
    std::int64_t release_tick = 0;
    std::uint8_t bus = 0;
    std::uint8_t device = 0;
    std::uint16_t tag = 0;
    std::uint8_t write_count = 0;
    std::uint8_t read_count = 0;
    std::uint8_t status = pins::bus_ok;
    std::int64_t start_scaled = 0;  // bus clocks times the tick rate
    std::int64_t end_scaled = 0;
    std::string cause;  // empty when executed; else why it was dropped
    std::vector<std::uint8_t> corrupted;  // bus_corrupt: the indices of the reply bytes replaced
};

// A bus fault window (ADR 0018 "Fault modes", SIG-041) in base ticks of the kernel. bus_stuck acts on a bus, bus_nack
// and bus_corrupt on one device of it; a transaction belongs to the window when its start lies in [start, end).
struct BusFault {
    FailureMode mode = FailureMode::bus_nack;
    std::uint8_t bus = 0;
    std::uint8_t device = 0;  // ignored for bus_stuck
    std::int64_t start = 0;
    std::int64_t end = 0;
    double fraction = 0.0;    // bus_corrupt: probability that a reply byte is replaced
    std::uint64_t seed = 0;   // bus_corrupt: the child generator's seed
};

// All bound buses of one controller (SIG-042). Each controller tick: requests issued at tick k are released
// at t_k and accepted in order while fewer than pins::bus_transactions are outstanding (in flight, or completed and
// not yet delivered) across every bus; the rest are refused and listed at tick k + 1. One bus runs one transaction at
// a time in request order, each starting at the later of its release and the previous one's end; buses run in
// parallel. Times are integers in units of 1 / (clock_hz * tick_hz) s, so t_k = k * clock_hz. A transaction executes
// against its device at the layer step whose controller tick interval [t_{m-1}, t_m) holds its start, before that
// step's latch, and is delivered at the first tick m with t_m >= its end, at least one tick after its request, in
// completion order (end time, then bus index, then request order). Its length is fixed when it executes: the full
// transaction_clocks, or nack_clocks when it ends on a byte not acknowledged. A bus index the design does not bind
// answers ERROR at once; an address with no device, or a device without power, answers NACK.
class SerialBusHub {
public:
    // Throws SignalConfigError on a tick rate <= 0.
    explicit SerialBusHub(std::int64_t tick_hz);

    // Throws SignalConfigError on a duplicate index, an index above 3 or a clock <= 0.
    void add_bus(SerialBusConfig config);
    // Throws SignalConfigError on an unknown bus, a device already at that address, or a device without SPI access
    // data on an SPI bus (round 7 ruling 8). The device is not owned.
    void attach(std::uint8_t bus, std::uint8_t address, SerialDevice& device, std::string component);
    // The controller tick's length in kernel base ticks, for the fault windows (default 1).
    void set_base_period(std::int64_t base_ticks_per_tick);
    // Throws SignalConfigError on a mode other than the three bus modes, an unbound bus, bus_nack or bus_corrupt at
    // an address with no device, a fraction outside [0, 1] (bus_corrupt: outside (0, 1]), end <= start, or a window
    // overlapping one of the same mode on the same target. A stuck transaction answers ERROR after its full clock time
    // without reaching the device; a NACKed one answers NACK after its address (nack_clocks) without reaching it; a
    // corrupted reply has each read byte, with probability fraction, replaced by itself XOR a byte drawn uniformly from
    // 1 to 255 (two draws per byte replaced, one per byte kept).
    void add_fault(const BusFault& fault);

    // Tick k's requests, then the transactions starting before t_{k+1} execute and the replies ending by t_{k+1} are
    // written into `inputs` (bus_reply, bus_refused_*) for tick k + 1.
    void step(std::int64_t tick, std::span<const pins::BusRequest> requests, pins::PinInputs& inputs);
    // A controller reset: every transaction in flight and every reply not yet delivered is dropped and recorded.
    void drop_all(const std::string& cause);
    [[nodiscard]] std::size_t outstanding() const noexcept;
    [[nodiscard]] std::vector<BusTransactionRecord> take_records();
    [[nodiscard]] std::int64_t tick_hz() const noexcept;

private:
    struct Attached {
        std::uint8_t address = 0;
        SerialDevice* device = nullptr;
        std::string component;
    };
    struct Bus {
        SerialBusConfig config;
        std::vector<Attached> devices;
        std::int64_t free_at = 0;  // scaled end of the last executed transaction
    };
    struct Pending {
        std::size_t bus = 0;  // index into buses_, or buses_.size() for an unbound bus index
        std::uint64_t sequence = 0;
        pins::BusRequest request;
        std::int64_t release_tick = 0;
        std::int64_t start = 0;  // set when it executes
        std::int64_t end = 0;
        bool executed = false;
        pins::BusReply reply;
        std::vector<std::uint8_t> corrupted;
    };

    struct ActiveFault {
        BusFault fault;
        SignalRng rng;
    };

    [[nodiscard]] Bus* find_bus(std::uint8_t index);
    [[nodiscard]] ActiveFault* fault_for(FailureMode mode, const Pending& pending);
    // Fixes the start, answers and fixes the end; executes nothing while its bus is busy until t_next or later.
    void execute(Pending& pending, std::int64_t next);
    [[nodiscard]] bool completes_before(const Pending& a, const Pending& b) const;
    [[nodiscard]] std::int64_t clock_of(const Pending& pending) const;
    void record(const Pending& pending, const std::string& cause);

    std::int64_t tick_hz_;
    std::vector<Bus> buses_;
    std::vector<Pending> pending_;
    std::uint64_t sequence_ = 0;
    std::vector<BusTransactionRecord> records_;
    std::int64_t base_period_ = 1;
    std::vector<ActiveFault> faults_;
};

}  // namespace mechsim::signals
