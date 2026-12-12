// Serial buses in the signal layer (ADR 0018): the clock arithmetic and capacity of SerialBusHub, the register-map
// device facet SerialDevice, and the HX711 frame channel. Every bound below is derived in the comment beside it from
// ADR 0018's rules; times are integers (bus clocks scaled by the tick rate), never floating point.
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "mechsim/pins/pins.hpp"
#include "mechsim/signals/component_base.hpp"
#include "mechsim/signals/frame_channel.hpp"
#include "mechsim/signals/serial_bus.hpp"

using mechsim::pins::BusRequest;
using mechsim::pins::PinInputs;
using mechsim::signals::BusFault;
using mechsim::signals::BusKind;
using mechsim::signals::BusTransactionRecord;
using mechsim::signals::FailureMode;
using mechsim::signals::FrameChannel;
using mechsim::signals::FrameWords;
using mechsim::signals::nack_clocks;
using mechsim::signals::RegisterKind;
using mechsim::signals::SerialBusConfig;
using mechsim::signals::SerialBusHub;
using mechsim::signals::SerialDevice;
using mechsim::signals::SerialDeviceMap;
using mechsim::signals::SerialRegister;
using mechsim::signals::SignalConfigError;
using mechsim::signals::transaction_clocks;
using mechsim::signals::WritePolicy;

namespace {

constexpr std::int64_t tick_hz = 1000;
const std::vector<std::string> imu_outputs{"accel_x", "accel_y", "accel_z", "gyro_x", "gyro_y", "gyro_z"};

SerialRegister data_register(const std::string& name, std::uint8_t address, const std::string& output,
                             const std::string& rate, const std::string& scale) {
    SerialRegister reg;
    reg.name = name;
    reg.address = address;
    reg.width = 2;
    reg.little_endian = true;
    reg.is_signed = true;
    reg.kind = RegisterKind::data;
    reg.output = output;
    reg.rate = rate;
    reg.scale = scale;
    return reg;
}

// The LSM6DSO's map as K1 recorded it (catalog serial_imu, DS12140 Rev 3 Table 20), rates in millihertz and scales
// in SI per LSB (0.061e-3 g = 0.061e-3 * 9.80665 m/s^2).
SerialDeviceMap lsm6dso_map(mechsim::signals::WritePolicy policy = mechsim::signals::WritePolicy::acknowledge) {
    SerialDeviceMap map;
    map.write_policy = policy;
    map.spi = mechsim::signals::SpiAccess{7, true};
    SerialRegister who;
    who.name = "who_am_i";
    who.address = 0x0F;
    who.kind = RegisterKind::constant;
    who.value = 0x6C;
    SerialRegister ctrl1;
    ctrl1.name = "ctrl1_xl";
    ctrl1.address = 0x10;
    ctrl1.fields = {{"odr_xl", 4, 4}, {"fs_xl", 2, 2}, {"lpf2_xl_en", 1, 1}};
    SerialRegister ctrl2;
    ctrl2.name = "ctrl2_g";
    ctrl2.address = 0x11;
    ctrl2.fields = {{"odr_g", 4, 4}, {"fs_g", 1, 3}};
    SerialRegister status;
    status.name = "status_reg";
    status.address = 0x1E;
    status.kind = RegisterKind::status;
    status.ready_bits = {{0, "accel_rate"}, {1, "gyro_rate"}};
    map.registers = {who,
                     ctrl1,
                     ctrl2,
                     status,
                     data_register("outx_g", 0x22, "gyro_x", "gyro_rate", "gyro_scale"),
                     data_register("outy_g", 0x24, "gyro_y", "gyro_rate", "gyro_scale"),
                     data_register("outz_g", 0x26, "gyro_z", "gyro_rate", "gyro_scale"),
                     data_register("outx_a", 0x28, "accel_x", "accel_rate", "accel_scale"),
                     data_register("outy_a", 0x2A, "accel_y", "accel_rate", "accel_scale"),
                     data_register("outz_a", 0x2C, "accel_z", "accel_rate", "accel_scale")};
    map.rates = {{"accel_rate", "ctrl1_xl", "odr_xl", 0, {{1, 12500}, {4, 104000}, {10, 6664000}}},
                 {"gyro_rate", "ctrl2_g", "odr_g", 0, {{1, 12500}, {4, 104000}}}};
    const double g = 9.80665;
    map.scales = {{"accel_scale", "ctrl1_xl", "fs_xl", {{0, 0.061e-3 * g}, {1, 0.488e-3 * g}}},
                  {"gyro_scale", "ctrl2_g", "fs_g", {{0, 8.75e-3 * std::numbers::pi / 180.0}}}};
    return map;
}

BusRequest request(std::uint8_t bus, std::uint8_t device, std::vector<std::uint8_t> write, std::uint8_t read,
                   std::uint16_t tag) {
    BusRequest r;
    r.bus = bus;
    r.device = device;
    r.write_count = static_cast<std::uint8_t>(write.size());
    for (std::size_t index = 0; index < write.size(); ++index) {
        r.write.at(index) = write[index];
    }
    r.read_count = read;
    r.tag = tag;
    return r;
}

std::vector<std::uint8_t> read_bytes(SerialDevice& device, std::uint8_t address, std::size_t count,
                                     std::int64_t step) {
    const std::array<std::uint8_t, 1> pointer{address};
    return device.transfer(BusKind::i2c, pointer, count, step).read;
}

}  // namespace

// ===== Clock arithmetic =====================================================

TEST_CASE("Transaction clocks follow ADR 0018's capacity rule", "[SIG-042]") {
    // I2C: 9 (1 + w) + 1, plus 9 (1 + r) + 1 when r > 0, plus 1.
    // w 1, r 14: 19 + 136 + 1 = 156; w 1, r 1: 19 + 19 + 1 = 39; w 2, r 0: 28 + 1 = 29;
    // w 1, r 12: 19 + 118 + 1 = 138; w 1, r 16 (STATUS_REG 0x1E to OUTZ_H_A 0x2D): 19 + 154 + 1 = 174.
    CHECK(transaction_clocks(BusKind::i2c, 1, 14) == 156);
    CHECK(transaction_clocks(BusKind::i2c, 1, 1) == 39);
    CHECK(transaction_clocks(BusKind::i2c, 2, 0) == 29);
    CHECK(transaction_clocks(BusKind::i2c, 1, 12) == 138);
    CHECK(transaction_clocks(BusKind::i2c, 1, 16) == 174);
    // SPI: 8 (w + r) + 2: w 1, r 14 is 122.
    CHECK(transaction_clocks(BusKind::spi, 1, 14) == 122);
    CHECK(transaction_clocks(BusKind::spi, 0, 0) == 2);
}

TEST_CASE("A bus transaction ending on a byte not acknowledged takes the clocks up to that byte", "[SIG-042]") {
    // I2C address NACK: START 1, the address byte with its acknowledge 9, STOP 1 = 11, whatever w and r.
    // A written byte i not acknowledged: START, the address and the write bytes 0 to i, 9 each, STOP:
    // 1 + 9 (i + 2) + 1; i = 0 (the register address) is 20; i = 1 of a 2-byte write is 29, the full write's
    // transaction_clocks (the last byte NACKed ends where an acknowledged one would). SPI has no acknowledge, so the
    // master clocks the whole transaction: 8 (w + r) + 2.
    CHECK(nack_clocks(BusKind::i2c, 1, 14, std::nullopt) == 11);
    CHECK(nack_clocks(BusKind::i2c, 0, 0, std::nullopt) == 11);
    CHECK(nack_clocks(BusKind::i2c, 1, 14, 0) == 20);
    CHECK(nack_clocks(BusKind::i2c, 2, 0, 1) == 29);
    CHECK(nack_clocks(BusKind::i2c, 2, 0, 1) == transaction_clocks(BusKind::i2c, 2, 0));
    CHECK(nack_clocks(BusKind::i2c, 3, 0, 1) == 29);
    CHECK(nack_clocks(BusKind::spi, 1, 14, std::nullopt) == 122);
}

TEST_CASE("NACKed transactions end early on the bus; acknowledged and stuck ones keep their full length",
          "[SIG-042][SIG-041]") {
    // One 100 kHz bus, all released at t_0 = 0, in request order. Units of 1 / (f tick_hz) s, one clock = tick_hz.
    // 1: address 0x10, no device: address NACK, 11 clocks, [0, 11).
    // 2: a 3-byte write to WHO_AM_I (0x0F, read-only) on a NACK-policy device: byte 1 not acknowledged, 29 clocks
    //    (the full 3-byte write would be 9 * 4 + 1 + 1 = 38), [11, 40).
    // 3: WHO_AM_I read at 0x6B under a bus_nack fault: address NACK, 11 clocks, [40, 51).
    // 4: WHO_AM_I read at 0x6A, acknowledged: 39 clocks, [51, 90).
    // All end by 0.9 ms, before t_1 (100 clocks): all four delivered at tick 1. Under bus_stuck the same requests take
    // their full lengths, 39 + 38 + 39 + 39 = 155 clocks: two end by t_1 (39, 77), the third starts at 77 and ends at
    // 116, the fourth starts at 116 (after t_1, so it executes in tick 1's step) and ends at 155; both arrive at tick
    // 2. The stuck window [0, 1) ms holds the first three starts, which answer ERROR.
    SerialDeviceMap strict_map = lsm6dso_map();
    strict_map.write_policy = WritePolicy::nack;
    SerialDevice lenient(lsm6dso_map(), imu_outputs);
    SerialDevice strict(strict_map, imu_outputs);
    SerialDevice faulted(lsm6dso_map(), imu_outputs);
    const std::vector<BusRequest> requests{request(0, 0x10, {0x0F}, 1, 1), request(0, 0x6C, {0x0F, 0x00, 0x00}, 0, 2),
                                           request(0, 0x6B, {0x0F}, 1, 3), request(0, 0x6A, {0x0F}, 1, 4)};
    const auto run = [&](FailureMode mode) {
        SerialBusHub hub(tick_hz);
        hub.add_bus(SerialBusConfig{"slow", BusKind::i2c, 0, 100'000});
        hub.attach(0, 0x6A, lenient, "imu");
        hub.attach(0, 0x6C, strict, "strict");
        hub.attach(0, 0x6B, faulted, "faulted");
        BusFault fault;
        fault.mode = mode;
        fault.bus = 0;
        fault.device = 0x6B;
        fault.start = 0;
        fault.end = 1;
        hub.add_fault(fault);
        std::vector<std::uint8_t> delivered;
        PinInputs inputs;
        hub.step(0, requests, inputs);
        delivered.push_back(inputs.bus_reply_count);
        hub.step(1, {}, inputs);
        delivered.push_back(inputs.bus_reply_count);
        return std::make_pair(delivered, hub.take_records());
    };
    const auto [nack_delivered, nacked] = run(FailureMode::bus_nack);
    CHECK(nack_delivered == std::vector<std::uint8_t>{4, 0});
    REQUIRE(nacked.size() == 4);
    const std::vector<std::pair<std::int64_t, std::int64_t>> spans{{0, 11}, {11, 40}, {40, 51}, {51, 90}};
    const std::vector<std::uint8_t> statuses{mechsim::pins::bus_nack, mechsim::pins::bus_nack, mechsim::pins::bus_nack,
                                             mechsim::pins::bus_ok};
    for (std::size_t index = 0; index < nacked.size(); ++index) {
        INFO("request " << index + 1);
        CHECK(nacked[index].start_scaled == spans[index].first * tick_hz);
        CHECK(nacked[index].end_scaled == spans[index].second * tick_hz);
        CHECK(nacked[index].status == statuses[index]);
    }
    const auto [stuck_delivered, stuck] = run(FailureMode::bus_stuck);
    CHECK(stuck_delivered == std::vector<std::uint8_t>{2, 2});
    REQUIRE(stuck.size() == 4);
    CHECK(stuck[3].start_scaled == 116 * tick_hz);
    CHECK(stuck[3].end_scaled == 155 * tick_hz);
    // The window [0, 1) ms holds the first three starts; the fourth starts at 1.16 ms, outside it, and is answered.
    CHECK(stuck[0].status == mechsim::pins::bus_error);
    CHECK(stuck[1].status == mechsim::pins::bus_error);
    CHECK(stuck[2].status == mechsim::pins::bus_error);
    CHECK(stuck[3].status == mechsim::pins::bus_ok);
}

TEST_CASE("A reply is delivered at the first tick starting at or after its transaction's end", "[SIG-042]") {
    // Released at t_k (k = 5); end = 156 clocks later. In units of 1 / (f tick_hz) s, t_k = k f and the transaction
    // lasts 156 tick_hz, so delivery is the least m with m f >= k f + 156 tick_hz, i.e. k + ceil(156000 / f):
    // 400 kHz: k + ceil(0.39) = k + 1; 100 kHz: k + ceil(1.56) = k + 2; 1 MHz: k + ceil(0.156) = k + 1;
    // 156 kHz: k + ceil(1.0) = k + 1 exactly on the boundary (the tie is "at or after"); 300 kHz, a clock that does
    // not divide the tick rate: k + ceil(0.52) = k + 1.
    for (const auto& [clock, ticks] : std::vector<std::pair<std::int64_t, std::int64_t>>{
             {400'000, 1}, {100'000, 2}, {1'000'000, 1}, {156'000, 1}, {300'000, 1}}) {
        SerialDevice device(lsm6dso_map(), imu_outputs);
        device.set_layer_rate(tick_hz, 1);
        SerialBusHub hub(tick_hz);
        hub.add_bus(SerialBusConfig{"imu_bus", BusKind::i2c, 0, clock});
        hub.attach(0, 0x6A, device, "imu");
        const std::vector<BusRequest> burst{request(0, 0x6A, {0x20}, 14, 7)};
        PinInputs inputs;
        std::int64_t delivered_at = -1;
        for (std::int64_t k = 5; k < 10 && delivered_at < 0; ++k) {
            std::span<const BusRequest> issued;
            if (k == 5) {
                issued = burst;
            }
            hub.step(k, issued, inputs);
            if (inputs.bus_reply_count == 1) {
                delivered_at = k + 1;
            }
        }
        INFO("clock " << clock);
        CHECK(delivered_at == 5 + ticks);
        CHECK(inputs.bus_reply.at(0).tag == 7);
        CHECK(inputs.bus_reply.at(0).status == mechsim::pins::bus_ok);
        CHECK(inputs.bus_reply.at(0).read_count == 14);
    }
    // The tie directly: 400 clocks at 400 kHz end on t_{k+1}.
    CHECK(mechsim::signals::delivery_tick((std::int64_t{5} * 400'000) + (400 * tick_hz), 400'000) == 6);
    CHECK(mechsim::signals::delivery_tick((std::int64_t{5} * 400'000) + (400 * tick_hz) + 1, 400'000) == 7);
}

TEST_CASE("Capacity: the 14-byte burst every tick on a 100 kHz bus is first refused at tick 20", "[SIG-042]") {
    // Each burst takes 156 clocks = 1.56 ms, so the bus is backlogged from the second: burst j (all accepted) ends
    // at 1.56 (j + 1) ms and is delivered at tick ceil(1.56 (j + 1)). At tick k's acceptance the outstanding count
    // is k - floor(k / 1.56): 7 at k = 19 (19 - 12) and 8 at k = 20 (20 - 12), so tick 20's request is the first
    // refused, listed in tick 21's inputs (ADR 0018's script and the coordinator's count agree).
    SerialDevice device(lsm6dso_map(), imu_outputs);
    device.set_layer_rate(tick_hz, 1);
    SerialBusHub hub(tick_hz);
    hub.add_bus(SerialBusConfig{"imu_bus", BusKind::i2c, 0, 100'000});
    hub.attach(0, 0x6A, device, "imu");
    std::int64_t first_refused = -1;
    std::vector<std::uint16_t> delivered;
    for (std::int64_t k = 0; k < 60; ++k) {
        const std::vector<BusRequest> burst{request(0, 0x6A, {0x20}, 14, static_cast<std::uint16_t>(k))};
        PinInputs inputs;
        hub.step(k, burst, inputs);
        CHECK(hub.outstanding() <= 8U);
        if (inputs.bus_refused_count > 0 && first_refused < 0) {
            first_refused = k;
            CHECK(inputs.bus_refused_tag.at(0) == 20);
        }
        for (std::size_t index = 0; index < inputs.bus_reply_count; ++index) {
            delivered.push_back(inputs.bus_reply.at(index).tag);
        }
    }
    CHECK(first_refused == 20);
    for (std::size_t index = 1; index < delivered.size(); ++index) {
        CHECK(delivered[index - 1] < delivered[index]);
    }
}

TEST_CASE("Buses run in parallel; replies arrive in completion order; unbound buses and absent devices", "[SIG-042]") {
    SerialDevice imu(lsm6dso_map(), imu_outputs);
    imu.set_layer_rate(tick_hz, 1);
    SerialBusHub hub(tick_hz);
    hub.add_bus(SerialBusConfig{"slow", BusKind::i2c, 1, 100'000});
    hub.add_bus(SerialBusConfig{"fast", BusKind::spi, 2, 1'000'000});
    hub.attach(1, 0x6A, imu, "imu");
    hub.attach(2, 0, imu, "imu_spi");
    CHECK_THROWS_AS(hub.attach(1, 0x6A, imu, "other"), SignalConfigError);
    CHECK_THROWS_AS(hub.add_bus(SerialBusConfig{"again", BusKind::i2c, 1, 100'000}), SignalConfigError);
    CHECK_THROWS_AS(hub.add_bus(SerialBusConfig{"five", BusKind::i2c, 4, 100'000}), SignalConfigError);
    // Slow: WHO_AM_I (39 clocks at 100 kHz, 0.39 ms); fast: SPI read of 1 byte (8 * 2 + 2 = 18 clocks, 18 us);
    // a request on unbound bus 3 answers ERROR; address 0x10 on bus 1 has no device: an address NACK after 11 clocks
    // (SIG-042).
    const std::vector<BusRequest> requests{request(1, 0x6A, {0x0F}, 1, 1), request(2, 0, {0x8F}, 1, 2),
                                           request(3, 0x6A, {0x0F}, 1, 3), request(1, 0x10, {0x10, 0x40}, 0, 4)};
    PinInputs inputs;
    hub.step(0, requests, inputs);
    REQUIRE(inputs.bus_reply_count == 4);
    // Completion order: the unbound bus at t = 0 (ERROR at once), SPI at 18 us, I2C at 390 us, then the NACK at
    // 390 + 110 us.
    CHECK(inputs.bus_reply.at(0).tag == 3);
    CHECK(inputs.bus_reply.at(0).status == mechsim::pins::bus_error);
    CHECK(inputs.bus_reply.at(1).tag == 2);
    CHECK(inputs.bus_reply.at(1).read.at(0) == 0x6C);
    CHECK(inputs.bus_reply.at(2).tag == 1);
    CHECK(inputs.bus_reply.at(2).read.at(0) == 0x6C);
    CHECK(inputs.bus_reply.at(3).tag == 4);
    CHECK(inputs.bus_reply.at(3).status == mechsim::pins::bus_nack);
    CHECK(inputs.bus_reply.at(3).read_count == 0);
    // A corruption fraction is in (0, 1] (SIG-041): 0 is refused, 1 accepted.
    BusFault corrupt;
    corrupt.mode = FailureMode::bus_corrupt;
    corrupt.bus = 1;
    corrupt.device = 0x6A;
    corrupt.start = 0;
    corrupt.end = 5;
    CHECK_THROWS_AS(hub.add_fault(corrupt), SignalConfigError);
    corrupt.fraction = 1.0;
    CHECK_NOTHROW(hub.add_fault(corrupt));
}

// ===== Register-map device ==================================================

TEST_CASE("A device whose rate is never written reads its reset values and status 0 forever", "[SIG-044]") {
    SerialDevice device(lsm6dso_map(), imu_outputs);
    device.set_layer_rate(tick_hz, 1);
    const std::array<double, 6> published{1.0, 2.0, 9.8, 0.1, 0.2, 0.3};
    for (std::int64_t step = 0; step < 2000; ++step) {
        device.latch(step, published);
    }
    CHECK(read_bytes(device, 0x0F, 1, 2000) == std::vector<std::uint8_t>{0x6C});
    CHECK(read_bytes(device, 0x1E, 16, 2000) == std::vector<std::uint8_t>(16, 0x00));
}

TEST_CASE("After a rate write the first data-ready comes no earlier than one sample period later", "[SIG-044]") {
    // ODR code 4 = 104 Hz written at step 10 (1 kHz): sample m latches at the first step n with
    // (n - 10) * 104 >= m * 1000, so m = 1 at n = 20 (9.615 periods rounded up), m = 2 at n = 30 (19.23 -> 20).
    SerialDevice device(lsm6dso_map(), imu_outputs);
    device.set_layer_rate(tick_hz, 1);
    const std::array<std::uint8_t, 2> write{0x10, 0x40};
    REQUIRE(device.transfer(BusKind::i2c, write, 0, 10).status == mechsim::pins::bus_ok);
    std::array<double, 6> published{0.5, -0.25, 9.80665, 0.0, 0.0, 0.0};
    for (std::int64_t step = 10; step < 20; ++step) {
        device.latch(step, published);
        CHECK(device.peek(0x1E) == 0x00);
    }
    device.latch(20, published);
    CHECK(device.peek(0x1E) == 0x01);
    // accel_z = 9.80665 m/s^2 at 0.061e-3 g per LSB: round(1 / 0.061e-3) = round(16393.4) = 16393 = 0x4009, little
    // endian.
    CHECK(device.peek(0x2C) == 0x09);
    CHECK(device.peek(0x2D) == 0x40);
    // accel_x 0.5 / (0.061e-3 * 9.80665) = 835.83 -> 836 = 0x0344; accel_y -0.25 -> -417.92 -> -418 = 0xFE5E.
    const std::vector<std::uint8_t> burst = read_bytes(device, 0x28, 6, 21);
    CHECK(burst == std::vector<std::uint8_t>{0x44, 0x03, 0x5E, 0xFE, 0x09, 0x40});
    // Reading the data cleared XLDA; the next sample (n = 30) sets it again.
    CHECK(device.peek(0x1E) == 0x00);
    device.latch(29, published);
    CHECK(device.peek(0x1E) == 0x00);
    device.latch(30, published);
    CHECK(device.peek(0x1E) == 0x01);
    // Saturation to the register width: 1e6 m/s^2 is far above +-2 g.
    published[0] = 1.0e6;
    published[1] = -1.0e6;
    device.latch(40, published);
    CHECK(read_bytes(device, 0x28, 4, 41) == std::vector<std::uint8_t>{0xFF, 0x7F, 0x00, 0x80});
    // Full scale 16 g (fs_xl = 01, ctrl1 = 0x44): 9.80665 / (0.488e-3 g) = 2049.18 -> 2049 = 0x0801 at the next sample.
    const std::array<std::uint8_t, 2> scale{0x10, 0x44};
    REQUIRE(device.transfer(BusKind::i2c, scale, 0, 41).status == mechsim::pins::bus_ok);
    published = {0.0, 0.0, 9.80665, 0.0, 0.0, 0.0};
    device.latch(50, published);
    CHECK(read_bytes(device, 0x2C, 2, 51) == std::vector<std::uint8_t>{0x01, 0x08});
}

TEST_CASE("The 14-byte burst at 0x20 reads the two unmapped temperature bytes as 0x00, then the outputs",
          "[SIG-044]") {
    // Ruling 5: an unmapped address inside a mapped device's read is acknowledged as 0x00 and auto-increment goes on.
    SerialDevice device(lsm6dso_map(), imu_outputs);
    device.set_layer_rate(tick_hz, 1);
    const std::array<std::uint8_t, 3> both{0x10, 0x40, 0x40};
    REQUIRE(device.transfer(BusKind::i2c, both, 0, 0).status == mechsim::pins::bus_ok);
    CHECK(device.peek(0x10) == 0x40);
    CHECK(device.peek(0x11) == 0x40);
    const std::array<double, 6> published{0.0, 0.0, 0.0, 0.0, 0.0, 8.75e-3 * std::numbers::pi / 180.0 * 3.0};
    device.latch(10, published);
    const std::vector<std::uint8_t> burst = read_bytes(device, 0x20, 14, 11);
    REQUIRE(burst.size() == 14);
    CHECK(burst[0] == 0x00);
    CHECK(burst[1] == 0x00);
    // gyro_z = 3 LSB at 8.75 mdps: OUTZ_G (0x26) = 3.
    CHECK(burst[6] == 0x03);
    CHECK(burst[7] == 0x00);
}

TEST_CASE("Writes to read-only or unmapped registers follow the write policy; an unpowered device does not answer",
          "[SIG-044]") {
    SerialDevice lenient(lsm6dso_map(), imu_outputs);
    const std::array<std::uint8_t, 2> to_who{0x0F, 0x00};
    CHECK(lenient.transfer(BusKind::i2c, to_who, 0, 0).status == mechsim::pins::bus_ok);
    CHECK(lenient.peek(0x0F) == 0x6C);
    const std::array<std::uint8_t, 2> to_unmapped{0x50, 0x12};
    CHECK(lenient.transfer(BusKind::i2c, to_unmapped, 0, 0).status == mechsim::pins::bus_ok);

    SerialDevice strict(lsm6dso_map(mechsim::signals::WritePolicy::nack), imu_outputs);
    CHECK(strict.transfer(BusKind::i2c, to_who, 0, 0).status == mechsim::pins::bus_nack);
    CHECK(strict.transfer(BusKind::i2c, to_unmapped, 0, 0).status == mechsim::pins::bus_nack);

    // Device state survives everything but its own rail: power off resets the rate to power-down and NACKs.
    const std::array<std::uint8_t, 2> rate{0x10, 0x40};
    REQUIRE(lenient.transfer(BusKind::i2c, rate, 0, 0).status == mechsim::pins::bus_ok);
    lenient.power(false);
    CHECK(lenient.transfer(BusKind::i2c, rate, 0, 1).status == mechsim::pins::bus_nack);
    lenient.power(true);
    CHECK(lenient.peek(0x10) == 0x00);
}

TEST_CASE("A register map the facet cannot answer from is refused at construction", "[SIG-044]") {
    SerialDeviceMap overlap = lsm6dso_map();
    overlap.registers[1].address = 0x23;
    CHECK_THROWS_AS(SerialDevice(overlap, imu_outputs), SignalConfigError);
    SerialDeviceMap unknown_output = lsm6dso_map();
    unknown_output.registers[4].output = "temperature";
    CHECK_THROWS_AS(SerialDevice(unknown_output, imu_outputs), SignalConfigError);
    SerialDeviceMap unknown_field = lsm6dso_map();
    unknown_field.rates[0].field = "odr";
    CHECK_THROWS_AS(SerialDevice(unknown_field, imu_outputs), SignalConfigError);
    SerialDeviceMap wide = lsm6dso_map();
    wide.registers[4].width = 5;
    CHECK_THROWS_AS(SerialDevice(wide, imu_outputs), SignalConfigError);
}

// ===== Frame channel ========================================================

namespace {

// Runs a firmware that reads whenever it saw the level at the start of its tick; returns the ticks at which the
// level first read 1 for each conversion.
std::vector<std::int64_t> ready_ticks(std::int64_t rate, std::int64_t until) {
    FrameChannel channel(rate, 1, tick_hz);
    std::vector<std::int64_t> ticks;
    std::uint8_t read = 0;
    for (std::int64_t k = 1; k <= until; ++k) {
        const FrameWords words{static_cast<std::int32_t>(k), 0, 0};
        channel.step(k, read, words, words);
        read = 0;
        if (channel.ready() == 1U) {
            ticks.push_back(k);
            read = 25;
        }
    }
    return ticks;
}

}  // namespace

TEST_CASE("Frame conversions at 80 and 10 samples per second set the ready level at ceil(tick_hz m / rate)",
          "[SIG-043]") {
    // Conversion m completes at m / 80 s = 12.5 m ms, so the level first reads 1 at tick ceil(12.5 m): 13, 25, 38,
    // 50, 63, 75 (spacing alternating 12 and 13); at 10 samples per second every 100 ticks.
    CHECK(ready_ticks(80, 75) == std::vector<std::int64_t>{13, 25, 38, 50, 63, 75});
    CHECK(ready_ticks(10, 300) == std::vector<std::int64_t>{100, 200, 300});
}

TEST_CASE("A frame read delivers the unread word, or the last one again when not ready; unread words are overwritten",
          "[SIG-043]") {
    FrameChannel channel(80, 1, tick_hz);
    const auto words = [](std::int64_t k) { return FrameWords{static_cast<std::int32_t>(k), -1, 1000}; };
    for (std::int64_t k = 1; k <= 30; ++k) {
        channel.step(k, 0, words(k - 1), words(k));
    }
    // Conversions at 12.5 ms (previous sample, tick 12) and 25 ms (on the boundary: tick 25's sample); the first
    // was overwritten unread.
    CHECK(channel.conversions() == 2);
    CHECK(channel.ready() == 1);
    channel.step(31, 26, words(30), words(31));
    CHECK(channel.read_done() == 1);
    CHECK(channel.value() == 25);
    CHECK(channel.ready() == 0);
    CHECK(channel.selection() == 26);
    channel.step(32, 26, words(31), words(32));
    CHECK(channel.read_done() == 1);
    CHECK(channel.value() == 25);
    channel.step(33, 0, words(32), words(33));
    CHECK(channel.read_done() == 0);
    // The next conversion (37.5 ms, tick 37's sample) is at the new selection, channel B: -1.
    for (std::int64_t k = 34; k <= 38; ++k) {
        channel.step(k, 0, words(k - 1), words(k));
    }
    channel.step(39, 27, words(38), words(39));
    CHECK(channel.value() == -1);
    // A controller reset clears the held word only; the device's selection survives; its rail resets it.
    channel.controller_reset();
    CHECK(channel.value() == 0);
    CHECK(channel.selection() == 27);
    channel.power(false);
    CHECK(channel.selection() == 25);
    CHECK(channel.ready() == 0);
    CHECK(mechsim::signals::hx711_word(0.5 * 5.0 / 128.0, 128.0, 5.0) == 8388607);
    CHECK(mechsim::signals::hx711_word(-0.5 * 5.0 / 128.0, 128.0, 5.0) == -8388608);
    CHECK(mechsim::signals::hx711_word(0.0, 128.0, 5.0) == 0);
    CHECK(mechsim::signals::hx711_code(0.01 * 128.0, 5.0) == mechsim::signals::hx711_word(0.01, 128.0, 5.0));
    CHECK_THROWS_AS(FrameChannel(0, 1, tick_hz), SignalConfigError);
    CHECK_THROWS_AS(FrameChannel(80, 1, tick_hz, 24), SignalConfigError);
}

TEST_CASE("After the rail returns the first frame conversion completes one conversion period later", "[SIG-043]") {
    // 80 SPS at 1 kHz: from power-up, conversion m completes at 12.5 m ms (ready at ticks 13, 25). The rail drops
    // before tick 30 and returns before tick 40, the first tick the channel steps powered again: conversions count
    // from k0 = 40, so the first completes at 40 + 12.5 ms and reads ready at tick ceil(52.5) = 53, the next at 65
    // (40 + 25), and none between 40 and 52 (before the fix one completed at once, at tick 40).
    FrameChannel channel(80, 1, tick_hz);
    std::vector<std::int64_t> ready;
    std::uint8_t read = 0;
    for (std::int64_t k = 1; k <= 66; ++k) {
        if (k == 30) {
            channel.power(false);
        }
        if (k == 40) {
            channel.power(true);
        }
        const FrameWords words{static_cast<std::int32_t>(k), 0, 0};
        channel.step(k, read, words, words);
        read = 0;
        if (channel.ready() == 1U) {
            ready.push_back(k);
            read = 25;
        }
    }
    CHECK(ready == std::vector<std::int64_t>{13, 25, 53, 65});
    CHECK(channel.selection() == 25);
}
