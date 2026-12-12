#include "mechsim/signals/serial_bus.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "mechsim/pins/pins.hpp"
#include "mechsim/signals/component_base.hpp"

namespace mechsim::signals {

// ===== Clock arithmetic =====================================================

std::int64_t transaction_clocks(BusKind kind, std::int64_t write_count, std::int64_t read_count) {
    if (kind == BusKind::spi) {
        return (8 * (write_count + read_count)) + 2;
    }
    std::int64_t clocks = (9 * (1 + write_count)) + 1;
    if (read_count > 0) {
        clocks += (9 * (1 + read_count)) + 1;
    }
    return clocks + 1;
}

std::int64_t nack_clocks(BusKind kind, std::int64_t write_count, std::int64_t read_count,
                         std::optional<std::int64_t> byte) {
    if (kind == BusKind::spi) {
        return transaction_clocks(kind, write_count, read_count);
    }
    if (!byte.has_value()) {
        return 1 + 9 + 1;
    }
    return 1 + (9 * (*byte + 2)) + 1;
}

std::int64_t delivery_tick(std::int64_t end_clock_scaled, std::int64_t clock_hz) {
    if (end_clock_scaled <= 0) {
        return 0;
    }
    return ((end_clock_scaled - 1) / clock_hz) + 1;
}

// ===== SerialDevice =========================================================

namespace {

std::int64_t field_mask(const RegisterField& field) {
    return ((std::int64_t{1} << field.bits) - 1) << field.low_bit;
}

std::int64_t saturate(std::int64_t raw, const SerialRegister& reg) {
    const unsigned bits = 8U * reg.width;
    std::int64_t low = 0;
    std::int64_t high = (std::int64_t{1} << bits) - 1;
    if (reg.is_signed) {
        low = -(std::int64_t{1} << (bits - 1U));
        high = (std::int64_t{1} << (bits - 1U)) - 1;
    }
    return std::clamp(raw, low, high);
}

std::int64_t to_raw(double value, double lsb, const SerialRegister& reg) {
    const double scaled = value / lsb;
    const double limit = 4.0e18;
    if (!std::isfinite(scaled) || scaled > limit) {
        return saturate(std::numeric_limits<std::int64_t>::max(), reg);
    }
    if (scaled < -limit) {
        return saturate(std::numeric_limits<std::int64_t>::min(), reg);
    }
    return saturate(std::llround(scaled), reg);
}

std::uint8_t byte_of(std::int64_t value, const SerialRegister& reg, std::size_t offset) {
    std::size_t shift_byte = offset;
    if (!reg.little_endian) {
        shift_byte = reg.width - 1U - offset;
    }
    const auto bits = static_cast<std::uint64_t>(value);
    return static_cast<std::uint8_t>((bits >> (8U * shift_byte)) & 0xFFU);
}

}  // namespace

SerialDevice::SerialDevice(SerialDeviceMap map, std::vector<std::string> outputs)
    : map_(std::move(map)), outputs_(std::move(outputs)), byte_register_(256) {
    const auto register_named = [this](const std::string& name) {
        for (std::size_t index = 0; index < map_.registers.size(); ++index) {
            if (map_.registers[index].name == name) {
                return std::optional<std::size_t>(index);
            }
        }
        return std::optional<std::size_t>();
    };
    const auto check_field = [&](const std::string& table, const std::string& reg, const std::string& field) {
        const std::optional<std::size_t> index = register_named(reg);
        if (!index.has_value()) {
            throw SignalConfigError("serial device: table '" + table + "' names unknown register '" + reg + "'");
        }
        const std::vector<RegisterField>& fields = map_.registers[*index].fields;
        const bool known = std::ranges::any_of(fields, [&](const RegisterField& f) { return f.name == field; });
        if (!known) {
            throw SignalConfigError("serial device: table '" + table + "' names unknown field '" + reg + "." + field +
                                    "'");
        }
    };
    for (std::size_t index = 0; index < map_.registers.size(); ++index) {
        const SerialRegister& reg = map_.registers[index];
        if (reg.width < 1 || reg.width > 4) {
            throw SignalConfigError("serial device: register '" + reg.name + "' width " +
                                    std::to_string(reg.width) + " is outside 1 to 4");
        }
        for (std::size_t offset = 0; offset < reg.width; ++offset) {
            const std::size_t address = reg.address + offset;
            if (address > 255U || byte_register_[address].has_value()) {
                throw SignalConfigError("serial device: register '" + reg.name + "' overlaps address " +
                                        std::to_string(address));
            }
            byte_register_[address] = index;
        }
        if (reg.kind == RegisterKind::data) {
            if (std::ranges::find(outputs_, reg.output) == outputs_.end()) {
                throw SignalConfigError("serial device: data register '" + reg.name + "' names unknown output '" +
                                        reg.output + "'");
            }
            const bool rate = std::ranges::any_of(map_.rates, [&](const RateTable& t) { return t.name == reg.rate; });
            const bool scale =
                std::ranges::any_of(map_.scales, [&](const ScaleTable& t) { return t.name == reg.scale; });
            if (!rate || !scale) {
                throw SignalConfigError("serial device: data register '" + reg.name + "' names unknown rate '" +
                                        reg.rate + "' or scale '" + reg.scale + "'");
            }
        }
        for (const ReadyBit& ready : reg.ready_bits) {
            if (!std::ranges::any_of(map_.rates, [&](const RateTable& t) { return t.name == ready.rate; })) {
                throw SignalConfigError("serial device: status register '" + reg.name + "' names unknown rate '" +
                                        ready.rate + "'");
            }
        }
    }
    for (const RateTable& table : map_.rates) {
        check_field(table.name, table.register_name, table.field);
        for (const RateCode& code : table.codes) {
            if (code.millihertz <= 0) {
                throw SignalConfigError("serial device: rate '" + table.name + "' code " + std::to_string(code.code) +
                                        " has a non-positive rate");
            }
        }
    }
    for (const ScaleTable& table : map_.scales) {
        check_field(table.name, table.register_name, table.field);
        for (const ScaleCode& code : table.codes) {
            if (!(code.lsb > 0.0) || !std::isfinite(code.lsb)) {
                throw SignalConfigError("serial device: scale '" + table.name + "' code " +
                                        std::to_string(code.code) + " has a non-positive step");
            }
        }
    }
    reset_state();
}

void SerialDevice::set_layer_rate(std::int64_t numerator, std::int64_t denominator) {
    if (numerator <= 0 || denominator <= 0) {
        throw SignalConfigError("serial device: the layer rate must be positive");
    }
    layer_num_ = numerator;
    layer_den_ = denominator;
}

void SerialDevice::reset_state() {
    values_.assign(map_.registers.size(), 0);
    for (std::size_t index = 0; index < map_.registers.size(); ++index) {
        values_[index] = map_.registers[index].value;
    }
    rate_states_.assign(map_.rates.size(), RateState{});
    for (std::size_t index = 0; index < map_.rates.size(); ++index) {
        rate_states_[index].code = field_value(map_.rates[index].register_name, map_.rates[index].field);
    }
    pointer_ = 0;
}

std::int64_t SerialDevice::field_value(const std::string& register_name, const std::string& field) const {
    for (std::size_t index = 0; index < map_.registers.size(); ++index) {
        const SerialRegister& reg = map_.registers[index];
        if (reg.name != register_name) {
            continue;
        }
        for (const RegisterField& f : reg.fields) {
            if (f.name == field) {
                return (values_[index] & field_mask(f)) >> f.low_bit;
            }
        }
    }
    return 0;
}

void SerialDevice::apply_rate_changes(std::int64_t step) {
    for (std::size_t index = 0; index < map_.rates.size(); ++index) {
        const RateTable& table = map_.rates[index];
        const std::int64_t code = field_value(table.register_name, table.field);
        RateState& state = rate_states_[index];
        if (code == state.code) {
            continue;
        }
        state.code = code;
        state.anchor_step = step;
        state.latched = 0;
        for (std::size_t r = 0; r < map_.registers.size(); ++r) {
            const SerialRegister& reg = map_.registers[r];
            if (reg.kind == RegisterKind::data && reg.rate == table.name && code == table.power_down) {
                values_[r] = reg.value;
            }
            if (reg.kind == RegisterKind::status) {
                for (const ReadyBit& ready : reg.ready_bits) {
                    if (ready.rate == table.name && code == table.power_down) {
                        values_[r] &= ~(std::int64_t{1} << ready.bit);
                    }
                }
            }
        }
    }
}

void SerialDevice::latch(std::int64_t step, std::span<const double> published) {
    if (!powered_) {
        return;
    }
    for (std::size_t index = 0; index < map_.rates.size(); ++index) {
        const RateTable& table = map_.rates[index];
        RateState& state = rate_states_[index];
        if (state.code == table.power_down) {
            continue;
        }
        const auto found = std::ranges::find_if(table.codes, [&](const RateCode& c) { return c.code == state.code; });
        if (found == table.codes.end()) {
            continue;
        }
        // Samples due: the largest m with (step - anchor) / layer_rate >= m / rate, in integers.
        const std::int64_t elapsed = step - state.anchor_step;
        const std::int64_t due = (elapsed * found->millihertz * layer_den_) / (layer_num_ * 1000);
        if (due <= state.latched) {
            continue;
        }
        state.latched = due;
        for (std::size_t r = 0; r < map_.registers.size(); ++r) {
            const SerialRegister& reg = map_.registers[r];
            if (reg.kind == RegisterKind::data && reg.rate == table.name) {
                const std::size_t output = static_cast<std::size_t>(
                    std::ranges::find(outputs_, reg.output) - outputs_.begin());
                const ScaleTable& scale = *std::ranges::find_if(
                    map_.scales, [&](const ScaleTable& t) { return t.name == reg.scale; });
                const std::int64_t scale_code = field_value(scale.register_name, scale.field);
                const auto lsb =
                    std::ranges::find_if(scale.codes, [&](const ScaleCode& c) { return c.code == scale_code; });
                if (lsb == scale.codes.end() || output >= published.size()) {
                    continue;
                }
                values_[r] = to_raw(published[output], lsb->lsb, reg);
            }
            if (reg.kind == RegisterKind::status) {
                for (const ReadyBit& ready : reg.ready_bits) {
                    if (ready.rate == table.name) {
                        values_[r] |= std::int64_t{1} << ready.bit;
                    }
                }
            }
        }
    }
}

std::uint8_t SerialDevice::read_byte(std::uint8_t address, bool side_effects) {
    const std::optional<std::size_t> index = byte_register_[address];
    if (!index.has_value()) {
        return 0x00;
    }
    const SerialRegister& reg = map_.registers[*index];
    const std::uint8_t byte = byte_of(values_[*index], reg, static_cast<std::size_t>(address - reg.address));
    if (side_effects && reg.kind == RegisterKind::data) {
        for (std::size_t r = 0; r < map_.registers.size(); ++r) {
            if (map_.registers[r].kind != RegisterKind::status) {
                continue;
            }
            for (const ReadyBit& ready : map_.registers[r].ready_bits) {
                if (ready.rate == reg.rate) {
                    values_[r] &= ~(std::int64_t{1} << ready.bit);
                }
            }
        }
    }
    return byte;
}

std::uint8_t SerialDevice::peek(std::uint8_t address) const {
    const std::optional<std::size_t> index = byte_register_[address];
    if (!index.has_value()) {
        return 0x00;
    }
    const SerialRegister& reg = map_.registers[*index];
    return byte_of(values_[*index], reg, static_cast<std::size_t>(address - reg.address));
}

bool SerialDevice::write_byte(std::uint8_t address, std::uint8_t byte, std::int64_t step) {
    const std::optional<std::size_t> index = byte_register_[address];
    if (!index.has_value() || map_.registers[*index].kind != RegisterKind::control) {
        return map_.write_policy == WritePolicy::acknowledge;
    }
    const SerialRegister& reg = map_.registers[*index];
    std::int64_t writable = 0;
    for (const RegisterField& field : reg.fields) {
        writable |= field_mask(field);
    }
    auto shift_byte = static_cast<std::size_t>(address - reg.address);
    if (!reg.little_endian) {
        shift_byte = reg.width - 1U - shift_byte;
    }
    const std::int64_t byte_mask = std::int64_t{0xFF} << (8U * shift_byte);
    const std::int64_t mask = writable & byte_mask;
    const std::int64_t incoming = static_cast<std::int64_t>(byte) << (8U * shift_byte);
    values_[*index] = (values_[*index] & ~mask) | (incoming & mask);
    apply_rate_changes(step);
    return true;
}

DeviceReply SerialDevice::transfer(BusKind kind, std::span<const std::uint8_t> write, std::size_t read_count,
                                   std::int64_t step) {
    DeviceReply reply;
    if (!powered_) {
        reply.status = pins::bus_nack;
        return reply;
    }
    if (kind == BusKind::spi && !map_.spi.has_value()) {
        reply.status = pins::bus_error;
        return reply;
    }
    std::size_t data_from = 0;
    bool reads = read_count > 0;
    bool writes = true;
    if (!write.empty()) {
        if (kind == BusKind::spi) {
            const auto read_mask = static_cast<std::uint8_t>(1U << map_.spi->read_bit);
            const bool marked = (write[0] & read_mask) != 0U;
            const bool is_read = marked == map_.spi->read_level;
            pointer_ = static_cast<std::uint8_t>(write[0] & static_cast<std::uint8_t>(~read_mask));
            reads = reads && is_read;
            writes = !is_read;
        } else {
            pointer_ = write[0];
        }
        data_from = 1;
    }
    if (writes) {
        for (std::size_t index = data_from; index < write.size(); ++index) {
            if (!write_byte(pointer_, write[index], step)) {
                reply.status = pins::bus_nack;
                reply.nack_byte = index;
                return reply;
            }
            pointer_ = static_cast<std::uint8_t>(pointer_ + 1U);
        }
    }
    reply.read.assign(read_count, 0x00);
    if (reads) {
        for (std::size_t index = 0; index < read_count; ++index) {
            reply.read[index] = read_byte(pointer_, true);
            pointer_ = static_cast<std::uint8_t>(pointer_ + 1U);
        }
    }
    return reply;
}

void SerialDevice::power(bool on) {
    if (!on && powered_) {
        reset_state();
    }
    powered_ = on;
}

bool SerialDevice::powered() const noexcept {
    return powered_;
}

bool SerialDevice::speaks_spi() const noexcept {
    return map_.spi.has_value();
}

double SerialDevice::selected_rate_hz(std::string_view table) const {
    if (!powered_) {
        return 0.0;
    }
    for (std::size_t index = 0; index < map_.rates.size(); ++index) {
        const RateTable& rates = map_.rates[index];
        if (rates.name != table || rate_states_[index].code == rates.power_down) {
            continue;
        }
        for (const RateCode& code : rates.codes) {
            if (code.code == rate_states_[index].code) {
                return static_cast<double>(code.millihertz) / 1000.0;
            }
        }
    }
    return 0.0;
}

// ===== SerialBusHub =========================================================

SerialBusHub::SerialBusHub(std::int64_t tick_hz) : tick_hz_(tick_hz) {
    if (tick_hz_ <= 0) {
        throw SignalConfigError("serial buses: the controller tick rate must be positive");
    }
}

void SerialBusHub::add_bus(SerialBusConfig config) {
    if (config.index >= pins::bus_count) {
        throw SignalConfigError("serial bus '" + config.name + "': index " + std::to_string(config.index) +
                                " is above " + std::to_string(pins::bus_count - 1));
    }
    if (config.clock_hz <= 0) {
        throw SignalConfigError("serial bus '" + config.name + "': clock must be positive");
    }
    if (find_bus(config.index) != nullptr) {
        throw SignalConfigError("serial bus '" + config.name + "': index " + std::to_string(config.index) +
                                " is bound twice");
    }
    buses_.push_back(Bus{std::move(config), {}, 0});
}

void SerialBusHub::attach(std::uint8_t bus, std::uint8_t address, SerialDevice& device, std::string component) {
    Bus* found = find_bus(bus);
    if (found == nullptr) {
        throw SignalConfigError("serial bus index " + std::to_string(bus) + " is not bound");
    }
    for (const Attached& attached : found->devices) {
        if (attached.address == address) {
            throw SignalConfigError("serial bus '" + found->config.name + "': '" + component + "' and '" +
                                    attached.component + "' share address " + std::to_string(address));
        }
    }
    if (found->config.kind == BusKind::spi && !device.speaks_spi()) {
        throw SignalConfigError("serial bus '" + found->config.name + "': '" + component +
                                "' declares no SPI access (read bit), so it cannot sit on an SPI bus");
    }
    found->devices.push_back(Attached{address, &device, std::move(component)});
}

void SerialBusHub::set_base_period(std::int64_t base_ticks_per_tick) {
    if (base_ticks_per_tick <= 0) {
        throw SignalConfigError("serial buses: the base period must be positive");
    }
    base_period_ = base_ticks_per_tick;
}

void SerialBusHub::add_fault(const BusFault& fault) {
    const bool bus_mode = fault.mode == FailureMode::bus_nack || fault.mode == FailureMode::bus_stuck ||
                          fault.mode == FailureMode::bus_corrupt;
    if (!bus_mode) {
        throw SignalConfigError("serial buses: a fault of another mode than bus_nack, bus_stuck or bus_corrupt");
    }
    const Bus* bus = find_bus(fault.bus);
    if (bus == nullptr) {
        throw SignalConfigError("serial bus fault: bus index " + std::to_string(fault.bus) + " is not bound");
    }
    const bool device_fault = fault.mode != FailureMode::bus_stuck;
    if (device_fault) {
        const bool known = std::ranges::any_of(bus->devices,
                                               [&fault](const Attached& a) { return a.address == fault.device; });
        if (!known) {
            throw SignalConfigError("serial bus fault on '" + bus->config.name + "': no device at address " +
                                    std::to_string(fault.device));
        }
    }
    bool fraction_ok = fault.fraction >= 0.0 && fault.fraction <= 1.0;
    if (fault.mode == FailureMode::bus_corrupt) {
        fraction_ok = fault.fraction > 0.0 && fault.fraction <= 1.0;
    }
    if (fault.end <= fault.start || !fraction_ok) {
        throw SignalConfigError("serial bus fault on '" + bus->config.name +
                                "': needs end after start and a fraction in [0, 1] ((0, 1] for bus_corrupt)");
    }
    for (const ActiveFault& other : faults_) {
        const bool same_target = other.fault.mode == fault.mode && other.fault.bus == fault.bus &&
                                 (!device_fault || other.fault.device == fault.device);
        if (same_target && other.fault.start < fault.end && fault.start < other.fault.end) {
            throw SignalConfigError("serial bus fault on '" + bus->config.name + "': two overlapping windows");
        }
    }
    faults_.push_back(ActiveFault{fault, SignalRng(fault.seed)});
}

SerialBusHub::ActiveFault* SerialBusHub::fault_for(FailureMode mode, const Pending& pending) {
    if (pending.bus >= buses_.size()) {
        return nullptr;
    }
    const std::int64_t clock = buses_[pending.bus].config.clock_hz;
    const std::int64_t at = pending.start * base_period_;
    for (ActiveFault& active : faults_) {
        const BusFault& fault = active.fault;
        if (fault.mode != mode || fault.bus != pending.request.bus) {
            continue;
        }
        if (mode != FailureMode::bus_stuck && fault.device != pending.request.device) {
            continue;
        }
        if (at >= fault.start * clock && at < fault.end * clock) {
            return &active;
        }
    }
    return nullptr;
}

SerialBusHub::Bus* SerialBusHub::find_bus(std::uint8_t index) {
    for (Bus& bus : buses_) {
        if (bus.config.index == index) {
            return &bus;
        }
    }
    return nullptr;
}

std::int64_t SerialBusHub::clock_of(const Pending& pending) const {
    if (pending.bus < buses_.size()) {
        return buses_[pending.bus].config.clock_hz;
    }
    return 1;
}

bool SerialBusHub::completes_before(const Pending& a, const Pending& b) const {
    // End times in seconds are end / (clock * tick_hz): compare whole ticks first, then the remainders, so no
    // product exceeds clock^2.
    const std::int64_t fa = clock_of(a);
    const std::int64_t fb = clock_of(b);
    const std::int64_t qa = a.end / fa;
    const std::int64_t qb = b.end / fb;
    if (qa != qb) {
        return qa < qb;
    }
    const std::int64_t ra = (a.end % fa) * fb;
    const std::int64_t rb = (b.end % fb) * fa;
    if (ra != rb) {
        return ra < rb;
    }
    auto ia = static_cast<std::uint8_t>(pins::bus_count);
    auto ib = static_cast<std::uint8_t>(pins::bus_count);
    if (a.bus < buses_.size()) {
        ia = buses_[a.bus].config.index;
    }
    if (b.bus < buses_.size()) {
        ib = buses_[b.bus].config.index;
    }
    if (ia != ib) {
        return ia < ib;
    }
    return a.sequence < b.sequence;
}

void SerialBusHub::execute(Pending& pending, std::int64_t next) {
    pins::BusReply& reply = pending.reply;
    reply.tag = pending.request.tag;
    reply.bus = pending.request.bus;
    reply.device = pending.request.device;
    reply.read_count = 0;
    if (pending.bus >= buses_.size()) {
        pending.executed = true;
        pending.start = pending.release_tick;
        pending.end = pending.release_tick;
        reply.status = pins::bus_error;
        record(pending, "");
        return;
    }
    Bus& bus = buses_[pending.bus];
    const std::int64_t clock = bus.config.clock_hz;
    pending.start = std::max(pending.release_tick * clock, bus.free_at);
    if (pending.start >= next * clock) {
        return;
    }
    pending.executed = true;
    const BusKind kind = bus.config.kind;
    const std::int64_t write_count = pending.request.write_count;
    const std::int64_t read_count = pending.request.read_count;
    std::int64_t clocks = transaction_clocks(kind, write_count, read_count);
    if (fault_for(FailureMode::bus_stuck, pending) != nullptr) {
        reply.status = pins::bus_error;
    } else if (fault_for(FailureMode::bus_nack, pending) != nullptr) {
        reply.status = pins::bus_nack;
        clocks = nack_clocks(kind, write_count, read_count, std::nullopt);
    } else {
        reply.status = pins::bus_nack;
        std::optional<std::int64_t> nacked;
        for (Attached& attached : bus.devices) {
            if (attached.address != pending.request.device) {
                continue;
            }
            const std::span<const std::uint8_t> write(pending.request.write.data(), pending.request.write_count);
            const DeviceReply answer = attached.device->transfer(kind, write, pending.request.read_count, next);
            reply.status = answer.status;
            if (answer.status == pins::bus_ok) {
                reply.read_count = pending.request.read_count;
                std::ranges::copy(answer.read, reply.read.begin());
            }
            if (answer.nack_byte.has_value()) {
                nacked = static_cast<std::int64_t>(*answer.nack_byte);
            }
        }
        if (reply.status == pins::bus_nack) {
            clocks = nack_clocks(kind, write_count, read_count, nacked);
        }
        ActiveFault* corrupt = fault_for(FailureMode::bus_corrupt, pending);
        if (corrupt != nullptr && reply.status == pins::bus_ok) {
            for (std::size_t index = 0; index < reply.read_count; ++index) {
                if (corrupt->rng.uniform() >= corrupt->fault.fraction) {
                    continue;
                }
                const auto mask = static_cast<std::uint8_t>(1U + (corrupt->rng.next() % 255U));
                reply.read.at(index) = static_cast<std::uint8_t>(reply.read.at(index) ^ mask);
                pending.corrupted.push_back(static_cast<std::uint8_t>(index));
            }
        }
    }
    pending.end = pending.start + (clocks * tick_hz_);
    bus.free_at = pending.end;
    record(pending, "");
}

void SerialBusHub::record(const Pending& pending, const std::string& cause) {
    BusTransactionRecord row;
    row.release_tick = pending.release_tick;
    row.bus = pending.request.bus;
    row.device = pending.request.device;
    row.tag = pending.request.tag;
    row.write_count = pending.request.write_count;
    row.read_count = pending.request.read_count;
    row.status = pending.reply.status;
    row.start_scaled = pending.start;
    row.end_scaled = pending.end;
    row.cause = cause;
    row.corrupted = pending.corrupted;
    records_.push_back(row);
}

void SerialBusHub::step(std::int64_t tick, std::span<const pins::BusRequest> requests, pins::PinInputs& inputs) {
    inputs.bus_reply = {};
    inputs.bus_reply_count = 0;
    inputs.bus_refused_tag = {};
    inputs.bus_refused_bus = {};
    inputs.bus_refused_device = {};
    inputs.bus_refused_count = 0;
    for (const pins::BusRequest& request : requests) {
        if (pending_.size() >= pins::bus_transactions) {
            const std::size_t slot = inputs.bus_refused_count;
            inputs.bus_refused_tag.at(slot) = request.tag;
            inputs.bus_refused_bus.at(slot) = request.bus;
            inputs.bus_refused_device.at(slot) = request.device;
            ++inputs.bus_refused_count;
            continue;
        }
        Pending pending;
        pending.sequence = sequence_++;
        pending.request = request;
        pending.release_tick = tick;
        pending.bus = buses_.size();
        for (std::size_t index = 0; index < buses_.size(); ++index) {
            if (buses_[index].config.index == request.bus) {
                pending.bus = index;
            }
        }
        pending_.push_back(pending);
    }
    // In request order, so each bus's transactions start one after another; one not started leaves every later one
    // on its bus unstarted too, since the bus stays busy past t_next.
    const std::int64_t next = tick + 1;
    for (Pending& pending : pending_) {
        if (!pending.executed) {
            execute(pending, next);
        }
    }
    std::vector<Pending> due;
    std::vector<Pending> waiting;
    for (const Pending& pending : pending_) {
        const bool ended = pending.executed && pending.end <= next * clock_of(pending);
        if (ended && pending.release_tick < next) {
            due.push_back(pending);
        } else {
            waiting.push_back(pending);
        }
    }
    std::ranges::sort(due, [this](const Pending& a, const Pending& b) { return completes_before(a, b); });
    for (const Pending& pending : due) {
        inputs.bus_reply.at(inputs.bus_reply_count) = pending.reply;
        ++inputs.bus_reply_count;
    }
    pending_ = std::move(waiting);
}

void SerialBusHub::drop_all(const std::string& cause) {
    for (const Pending& pending : pending_) {
        record(pending, cause);
    }
    pending_.clear();
    for (Bus& bus : buses_) {
        bus.free_at = 0;
    }
}

std::size_t SerialBusHub::outstanding() const noexcept {
    return pending_.size();
}

std::vector<BusTransactionRecord> SerialBusHub::take_records() {
    std::vector<BusTransactionRecord> records = std::move(records_);
    records_.clear();
    return records;
}

std::int64_t SerialBusHub::tick_hz() const noexcept {
    return tick_hz_;
}

}  // namespace mechsim::signals
