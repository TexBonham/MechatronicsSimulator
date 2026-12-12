// The serial buses wired into the signal layer (ADR 0018; SIG-040, SIG-041, SIG-042, SIG-043, SIG-045): the pin
// table's bus and frame bindings, the layer's hub stepped at the controller's ticks, the devices latched after the
// sensor stage and powered from their component's rail, the frame channel on the load-cell amplifier, the drop on a
// controller reset, the bus faults and the transactions recorded as events. Every expected tick below is derived in
// the comment beside it from ADR 0018's integer rules at a 1 kHz layer and controller.
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

#include "mechsim/kernel/tick_record.hpp"
#include "mechsim/kernel/time.hpp"
#include "mechsim/pins/pins.hpp"
#include "mechsim/signals/front_end.hpp"
#include "mechsim/signals/safety.hpp"
#include "mechsim/signals/sensors.hpp"
#include "mechsim/signals/serial_bus.hpp"
#include "mechsim/signals/signal_layer.hpp"

using Catch::Matchers::ContainsSubstring;
using mechsim::kernel::Duration;
using mechsim::kernel::Rate;
using mechsim::kernel::RecordedEvent;
using mechsim::kernel::SimTime;
using mechsim::kernel::TickRecord;
using mechsim::pins::BusReply;
using mechsim::pins::BusRequest;
using mechsim::pins::PinOutputs;
using namespace mechsim::signals;  // NOLINT(google-build-using-namespace)

namespace {

constexpr double g0 = 9.80665;
const double accel_lsb = 0.061e-3 * g0;

SerialRegister data_register(const std::string& name, std::uint8_t address, const std::string& output,
                             const std::string& rate, const std::string& scale) {
    SerialRegister reg;
    reg.name = name;
    reg.address = address;
    reg.width = 2;
    reg.is_signed = true;
    reg.kind = RegisterKind::data;
    reg.output = output;
    reg.rate = rate;
    reg.scale = scale;
    return reg;
}

// The LSM6DSO's map as K1 recorded it (catalog serial_imu, DS12140 Rev 3), the rates the tests use.
SerialDeviceMap lsm6dso_map() {
    SerialDeviceMap map;
    map.spi = SpiAccess{7, true};
    SerialRegister who;
    who.name = "who_am_i";
    who.address = 0x0F;
    who.kind = RegisterKind::constant;
    who.value = 0x6C;
    SerialRegister ctrl1;
    ctrl1.name = "ctrl1_xl";
    ctrl1.address = 0x10;
    ctrl1.fields = {{"odr_xl", 4, 4}, {"fs_xl", 2, 2}};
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
    map.rates = {{"accel_rate", "ctrl1_xl", "odr_xl", 0, {{4, 104000}}},
                 {"gyro_rate", "ctrl2_g", "odr_g", 0, {{4, 104000}}}};
    map.scales = {{"accel_scale", "ctrl1_xl", "fs_xl", {{0, accel_lsb}}},
                  {"gyro_scale", "ctrl2_g", "fs_g", {{0, 8.75e-3 * std::numbers::pi / 180.0}}}};
    return map;
}

BusRequest request(std::vector<std::uint8_t> write, std::uint8_t read, std::uint16_t tag) {
    BusRequest r;
    r.bus = 0;
    r.device = 0x6A;
    r.write_count = static_cast<std::uint8_t>(write.size());
    for (std::size_t index = 0; index < write.size(); ++index) {
        r.write.at(index) = write[index];
    }
    r.read_count = read;
    r.tag = tag;
    return r;
}

PinOutputs issue(std::vector<BusRequest> requests) {
    PinOutputs out;
    for (std::size_t index = 0; index < requests.size(); ++index) {
        out.bus_request.at(index) = requests[index];
    }
    out.bus_request_count = static_cast<std::uint8_t>(requests.size());
    return out;
}

PhysicalState at_rest(double tilt = 0.0, double spin = 0.0) {
    PhysicalState state;
    mechsim::kernel::BodyState body;
    body.orientation = {std::cos(tilt / 2.0), std::sin(tilt / 2.0), 0.0, 0.0};
    body.angular_velocity = {0.0, 0.0, spin};
    state.bodies.push_back(body);
    return state;
}

struct ImuRig {
    std::unique_ptr<SignalLayer> layer;

    explicit ImuRig(std::int64_t clock_hz = 400'000, std::uint64_t seed = 11, double noise = 70e-6 * g0,
                    const std::string& rail = std::string(), bool serve_images = false) {
        SignalLayerConfig config;
        config.rate = Rate(1000);
        config.seed = seed;
        config.serve_bus_images = serve_images;
        config.bindings.add_bus(BusBinding{"imu_bus",
                                           BusKind::i2c,
                                           0,
                                           clock_hz,
                                           {{"PB8", PeripheralMode::i2c_scl}, {"PB9", PeripheralMode::i2c_sda}},
                                           {{"imu", 0x6A}}});
        config.serial_devices.push_back(SerialDeviceSpec{"imu", lsm6dso_map(), rail});
        if (!rail.empty()) {
            config.rails.push_back(RailSpec{rail, "psu.voltage", {}, {}});
        }
        layer = std::make_unique<SignalLayer>(config);
        SerialImuParams params;
        params.resolution = accel_lsb;
        params.noise_density = noise;
        params.delay = 0.003;
        params.accel_rate = "accel_rate";
        params.gyro_rate = "gyro_rate";
        layer->add_component(std::make_unique<SerialImu>("imu", params), Stage::sensor);
        if (!rail.empty()) {
            auto psu = std::make_unique<PowerSupply>("psu", 3.3);
            FailureInjection loss;
            loss.mode = FailureMode::power_loss;
            loss.start = SimTime(5);
            loss.end = SimTime(8);
            psu->inject(loss);
            layer->add_component(std::move(psu), Stage::power);
        }
    }

    void start() const { layer->start(Rate(1000)); }

    // Layer step k takes the outputs the controller published at tick k - 1.
    void step(std::int64_t k, const PinOutputs& outputs = {}, const PhysicalState& state = at_rest()) const {
        layer->set_physical_state(state);
        layer->set_pin_outputs(outputs);
        layer->step(SimTime(k), Duration(1));
    }

    // The events of the last step.
    [[nodiscard]] std::vector<RecordedEvent> events() const {
        TickRecord row;
        layer->record(row);
        return row.events;
    }

    [[nodiscard]] std::vector<BusReply> replies() const {
        const auto& inputs = layer->pin_inputs();
        return {inputs.bus_reply.begin(), inputs.bus_reply.begin() + inputs.bus_reply_count};
    }
};

std::int16_t word_at(const BusReply& reply, std::size_t offset) {
    const auto low = static_cast<std::uint16_t>(reply.read.at(offset));
    const auto high = static_cast<std::uint16_t>(reply.read.at(offset + 1));
    return static_cast<std::int16_t>(static_cast<std::uint16_t>(low | static_cast<std::uint16_t>(high << 8U)));
}

std::int64_t raw_of(double value, double lsb) {
    return std::clamp<std::int64_t>(std::llround(value / lsb), -32768, 32767);
}

// The message of the SignalRunError an action throws, empty when it throws none.
template <typename Action>
std::string run_error(const Action& action) {
    try {
        action();
    } catch (const SignalRunError& error) {
        return error.what();
    }
    return {};
}

bool has_event(const std::vector<RecordedEvent>& events, const std::string& kind, const std::string& part) {
    return std::ranges::any_of(events, [&kind, &part](const RecordedEvent& event) {
        return event.kind == kind && event.detail.find(part) != std::string::npos;
    });
}

}  // namespace

// ===== Bus and frame bindings ===============================================

TEST_CASE("The pin table binds buses and frame devices beside signal pins and refuses clashes", "[SIG-040]") {
    PinBindingTable table;
    table.add(PinBinding{"sw.out", "PA0", PeripheralMode::digital_input});
    CHECK_THROWS_AS(table.add(PinBinding{"x.scl", "PB8", PeripheralMode::i2c_scl}), PinBindingError);
    const BusBinding good{"imu_bus", BusKind::i2c, 0, 400'000, {{"PB8", PeripheralMode::i2c_scl}}, {{"imu", 0x6A}}};
    BusBinding bad = good;
    bad.index = 4;
    CHECK_THROWS_AS(table.add_bus(bad), PinBindingError);
    bad = good;
    bad.clock_hz = 0;
    CHECK_THROWS_AS(table.add_bus(bad), PinBindingError);
    bad = good;
    bad.pins = {{"PB8", PeripheralMode::spi_sck}};
    CHECK_THROWS_AS(table.add_bus(bad), PinBindingError);
    bad = good;
    bad.pins = {{"PA0", PeripheralMode::i2c_scl}};
    CHECK_THROWS_AS(table.add_bus(bad), PinBindingError);
    bad = good;
    bad.devices = {};
    CHECK_THROWS_AS(table.add_bus(bad), PinBindingError);
    bad = good;
    bad.devices = {{"imu", 0x6A}, {"other", 0x6A}};
    CHECK_THROWS_AS(table.add_bus(bad), PinBindingError);
    bad = good;
    bad.devices = {{"not.instance", 0x6A}};
    CHECK_THROWS_AS(table.add_bus(bad), PinBindingError);
    table.add_bus(good);
    bad = good;
    bad.name = "second";
    bad.pins = {};
    CHECK_THROWS_AS(table.add_bus(bad), PinBindingError);
    CHECK_THROWS_AS(table.add(PinBinding{"sw.other", "PB8", PeripheralMode::digital_input}), PinBindingError);
    const FrameBinding frame{"amp", 0, 80, 1, "PC0", "PC1"};
    FrameBinding wrong = frame;
    wrong.channel = 4;
    CHECK_THROWS_AS(table.add_frame(wrong), PinBindingError);
    wrong = frame;
    wrong.rate_num = 0;
    CHECK_THROWS_AS(table.add_frame(wrong), PinBindingError);
    wrong = frame;
    wrong.data_pin = "PB8";
    CHECK_THROWS_AS(table.add_frame(wrong), PinBindingError);
    wrong = frame;
    wrong.data_pin = "PC0";
    CHECK_THROWS_AS(table.add_frame(wrong), PinBindingError);
    table.add_frame(frame);
    wrong = frame;
    wrong.component = "amp2";
    wrong.clock_pin = "PC2";
    wrong.data_pin = "PC3";
    CHECK_THROWS_AS(table.add_frame(wrong), PinBindingError);
    CHECK(table.buses().size() == 1);
    CHECK(table.frames().size() == 1);
    CHECK(bus_kind_of(PeripheralMode::spi_cs) == BusKind::spi);
    CHECK(!bus_kind_of(PeripheralMode::uart_rx).has_value());
}

TEST_CASE("SPI access is part data: a map without it is refused on an SPI bus (ruling 8)", "[SIG-042]") {
    // The LSM6DSO: bit 7 of the first byte set reads from the address in bits 6:0, so 0x8F reads WHO_AM_I (0x6C);
    // 0x0F with a read count writes nothing and reads nothing (zeros), as the part's SDO stays idle.
    SerialDevice part(lsm6dso_map(), {"accel_x", "accel_y", "accel_z", "gyro_x", "gyro_y", "gyro_z"});
    const std::vector<std::uint8_t> read_who{0x8F};
    CHECK(part.transfer(BusKind::spi, read_who, 1, 0).read == std::vector<std::uint8_t>{0x6C});
    const std::vector<std::uint8_t> write_who{0x0F};
    CHECK(part.transfer(BusKind::spi, write_who, 1, 0).read == std::vector<std::uint8_t>{0x00});
    SerialDeviceMap inverted = lsm6dso_map();
    inverted.spi = SpiAccess{7, false};
    SerialDevice low_reads(inverted, {"accel_x", "accel_y", "accel_z", "gyro_x", "gyro_y", "gyro_z"});
    CHECK(low_reads.transfer(BusKind::spi, write_who, 1, 0).read == std::vector<std::uint8_t>{0x6C});
    SerialDeviceMap silent = lsm6dso_map();
    silent.spi.reset();
    SerialDevice i2c_only(silent, {"accel_x", "accel_y", "accel_z", "gyro_x", "gyro_y", "gyro_z"});
    CHECK(i2c_only.transfer(BusKind::spi, read_who, 1, 0).status == mechsim::pins::bus_error);
    SerialBusHub hub(1000);
    hub.add_bus(SerialBusConfig{"spi_bus", BusKind::spi, 1, 1'000'000});
    CHECK_THROWS_AS(hub.attach(1, 0, i2c_only, "imu"), SignalConfigError);
    hub.attach(1, 0, part, "imu");
}

// ===== The bus in the layer =================================================

TEST_CASE("A read returns the sensor's published sample, never the true state (invariant 1)",
          "[SIG-040][SIG-044][SIG-045]") {
    const ImuRig rig;
    rig.start();
    rig.step(0);
    // WHO_AM_I issued at tick 0: 39 clocks at 400 kHz end at 97.5 us, delivered at tick 1.
    rig.step(1, issue({request({0x0F}, 1, 1)}));
    REQUIRE(rig.replies().size() == 1);
    CHECK(rig.replies()[0].read.at(0) == 0x6C);
    // CTRL1_XL = 0x40 (ODR code 4, 104 Hz) issued at tick 1 executes at step n_w = 2; sample m latches at the first
    // step n with (n - 2) 104 >= 1000 m: m = 1 at n = 12 (10 x 104 = 1040), m = 2 at n = 22 (20 x 104 = 2080).
    rig.step(2, issue({request({0x10, 0x40}, 0, 2)}));
    double published_z = 0.0;
    double published_x = 0.0;
    for (std::int64_t k = 3; k <= 12; ++k) {
        rig.step(k, issue({request({0x1E}, 1, 3)}));
        REQUIRE(rig.replies().size() == 1);
        // Reads issued up to tick 11 execute before the latch of step 12: status 0, no data-ready yet.
        CHECK(rig.replies()[0].read.at(0) == 0x00);
    }
    published_x = rig.layer->signal_value("imu.accel_x");
    published_z = rig.layer->signal_value("imu.accel_z");
    // Issued at tick 12, executed at step 13 against step 12's latch: XLDA set, GDA 0 (the gyro rate never written);
    // the data are the published sample (noise drawn at sd 70 ug sqrt(52) = 4.95e-3 m/s^2, three periods of delay),
    // not the truth (0, 0, 9.81).
    rig.step(13, issue({request({0x1E}, 1, 4), request({0x22}, 12, 5)}));
    REQUIRE(rig.replies().size() == 2);
    CHECK(rig.replies()[0].read.at(0) == 0x01);
    const BusReply first = rig.replies()[1];
    CHECK(word_at(first, 0) == 0);
    CHECK(word_at(first, 4) == 0);
    CHECK(word_at(first, 6) == raw_of(published_x, accel_lsb));
    CHECK(word_at(first, 10) == raw_of(published_z, accel_lsb));
    const bool differs = word_at(first, 6) != raw_of(0.0, accel_lsb) || word_at(first, 10) != raw_of(9.81, accel_lsb);
    std::cout << "SIG-040 reply z " << word_at(first, 10) << " LSB = published " << raw_of(published_z, accel_lsb)
              << "; truth " << raw_of(9.81, accel_lsb) << "\n";
    CHECK(differs);
    // Perturb the truth (body turned 90 deg, spinning) within the sample period: the replies do not move until the
    // latch of step 22.
    for (std::int64_t k = 14; k <= 21; ++k) {
        rig.step(k, issue({request({0x22}, 12, 6)}), at_rest(std::numbers::pi / 2.0, 3.0));
        REQUIRE(rig.replies().size() == 1);
        CHECK(rig.replies()[0].read == first.read);
    }
    rig.step(22, issue({request({0x22}, 12, 7)}), at_rest(std::numbers::pi / 2.0, 3.0));
    rig.step(23, issue({request({0x22}, 12, 8)}), at_rest(std::numbers::pi / 2.0, 3.0));
    REQUIRE(rig.replies().size() == 1);
    // Tilted, the specific force moves from z to y: 9.81 m/s^2 is 16399 LSB, plus the sample's noise of standard
    // deviation 4.95e-3 / 5.98e-4 = 8.3 LSB: within 10 standard deviations, 83 LSB.
    CHECK(std::abs(word_at(rig.replies()[0], 8) - raw_of(9.81, accel_lsb)) <= 83);
    CHECK(word_at(rig.replies()[0], 0) == 0);
}

TEST_CASE("A controller reset drops the transactions in flight with an event", "[SIG-040][SIG-042]") {
    // 156 clocks at 100 kHz issued at tick 5 end at 6.56 ms: due at tick 7. The reset reaches the layer with tick 6's
    // outputs (peripheral_epoch counts up), so the burst is dropped and never delivered.
    const ImuRig rig(100'000);
    rig.start();
    for (std::int64_t k = 0; k <= 5; ++k) {
        rig.step(k);
    }
    rig.step(6, issue({request({0x20}, 14, 9)}));
    CHECK(rig.replies().empty());
    PinOutputs reset;
    reset.peripheral_epoch = 1;
    reset.peripheral_reset_cause = mechsim::pins::PeripheralResetCause::reset;
    rig.step(7, reset);
    const std::vector<RecordedEvent> events = rig.events();
    CHECK(rig.replies().empty());
    CHECK(has_event(events, "bus_dropped", "tag 9 write 1 read 14 cause reset"));
    rig.step(8);
    CHECK(rig.replies().empty());
}

TEST_CASE("A device's state returns to reset values only when its own rail drops", "[SIG-040][SIG-044]") {
    // The supply is lost for [5, 8): CTRL1_XL written at tick 1 reads back 0x40 at tick 3, the device NACKs while
    // its rail is off, and reads its reset value 0x00 once the rail is back.
    const ImuRig rig(400'000, 11, 0.0, "logic");
    rig.start();
    rig.step(0);
    rig.step(1);
    rig.step(2, issue({request({0x10, 0x40}, 0, 1)}));
    rig.step(3);
    rig.step(4, issue({request({0x10}, 1, 2)}));
    REQUIRE(rig.replies().size() == 1);
    CHECK(rig.replies()[0].read.at(0) == 0x40);
    rig.step(5);
    rig.step(6, issue({request({0x10}, 1, 3)}));
    REQUIRE(rig.replies().size() == 1);
    CHECK(rig.replies()[0].status == mechsim::pins::bus_nack);
    rig.step(7);
    rig.step(8);
    rig.step(9, issue({request({0x10}, 1, 4)}));
    REQUIRE(rig.replies().size() == 1);
    CHECK(rig.replies()[0].status == mechsim::pins::bus_ok);
    CHECK(rig.replies()[0].read.at(0) == 0x00);
}

TEST_CASE("A layer that binds no bus answers every request ERROR at the next tick, dropping none",
          "[SIG-040][SIG-042]") {
    // No bus and no frame binding at 1 kHz: the hub still runs, so each request, on any bus index, answers ERROR
    // (ADR 0018: a bus index the design does not bind) in the controller's next tick, and is recorded. Five ticks of
    // two requests give ten ERROR replies, no refusal (two outstanding at a time, under 8).
    SignalLayerConfig config;
    config.rate = Rate(1000);
    SignalLayer layer(config);
    layer.start(Rate(1000));
    layer.step(SimTime(0), Duration(1));
    std::size_t errors = 0;
    std::size_t recorded = 0;
    for (std::int64_t k = 1; k <= 5; ++k) {
        BusRequest other = request({0x0F}, 1, static_cast<std::uint16_t>(100 + k));
        other.bus = 3;
        layer.set_pin_outputs(issue({request({0x0F}, 1, static_cast<std::uint16_t>(k)), other}));
        layer.step(SimTime(k), Duration(1));
        const auto& inputs = layer.pin_inputs();
        CHECK(inputs.bus_reply_count == 2);
        CHECK(inputs.bus_refused_count == 0);
        for (std::size_t index = 0; index < inputs.bus_reply_count; ++index) {
            if (inputs.bus_reply.at(index).status == mechsim::pins::bus_error) {
                ++errors;
            }
        }
        TickRecord row;
        layer.record(row);
        recorded += static_cast<std::size_t>(std::ranges::count_if(row.events, [](const RecordedEvent& event) {
            return event.kind == "bus_transaction" && event.detail.find("status error") != std::string::npos;
        }));
    }
    CHECK(errors == 10);
    CHECK(recorded == 10);
    // A frame read on a channel the design does not bind ends the run naming the channel (round 7 ruling 13).
    PinOutputs read;
    read.frame_read.at(2) = 25;
    layer.set_pin_outputs(read);
    const std::string message = run_error([&layer] { layer.step(SimTime(6), Duration(1)); });
    CHECK(message.find("frame_read 2 is 25") != std::string::npos);
    CHECK(message.find("no frame device on channel 2") != std::string::npos);
}

TEST_CASE("Without a bound bus a controller the hub cannot clock ends the run on a request", "[SIG-040]") {
    // A controller faster than the layer, or of a rate that is not whole hertz, gives the hub no integer tick; with
    // nothing bound the layer starts, and a request ends the run rather than vanish (invariant 7). Base rate 2000:
    // the layer's period is 2 base ticks, the controllers' 1 (2 kHz) and 3 (2000 / 3 Hz).
    for (const Rate& controller : {Rate(2000), Rate(2000, 3)}) {
        SignalLayerConfig config;
        config.rate = Rate(1000);
        config.controller_rate = controller;
        SignalLayer layer(config);
        layer.start(Rate(2000));
        layer.step(SimTime(0), Duration(2));
        layer.step(SimTime(2), Duration(2));
        layer.set_pin_outputs(issue({request({0x0F}, 1, 1)}));
        const std::string message = run_error([&layer] { layer.step(SimTime(4), Duration(2)); });
        CHECK(message.find("controller issued 1 bus requests") != std::string::npos);
    }
}

TEST_CASE("Write and read counts past the board interface's sizes end the run naming the bus request's field",
          "[SIG-040]") {
    // ADR 0018 "Contract errors": write_count 0 to 16, read_count 0 to 32. 16 and 32 run; 17 and 33 end the run
    // before the hub copies a byte, naming the request's field and value (invariant 7).
    const auto issue_counts = [](std::uint8_t write, std::uint8_t read) {
        BusRequest r = request({0x10}, read, 1);
        r.write_count = write;
        const ImuRig rig;
        rig.start();
        rig.step(0);
        return run_error([&rig, &r] { rig.step(1, issue({request({0x0F}, 1, 0), r})); });
    };
    CHECK(issue_counts(16, 0).empty());
    CHECK(issue_counts(0, 32).empty());
    CHECK(issue_counts(17, 0).find("bus_request[1].write_count is 17, over 16") != std::string::npos);
    CHECK(issue_counts(0, 33).find("bus_request[1].read_count is 33, over 32") != std::string::npos);
    CHECK(issue_counts(200, 0).find("write_count is 200") != std::string::npos);
    CHECK(issue_counts(0, 255).find("read_count is 255") != std::string::npos);
    PinOutputs many;
    many.bus_request_count = 9;
    const ImuRig rig;
    rig.start();
    rig.step(0);
    CHECK(run_error([&rig, &many] { rig.step(1, many); }).find("bus_request_count is 9, over 8") != std::string::npos);
}

TEST_CASE("Buses need a whole-hertz controller no faster than the layer; a faster layer is noted (ruling 9)",
          "[SIG-040]") {
    const auto config = [](const Rate& layer, const Rate& controller) {
        SignalLayerConfig c;
        c.rate = layer;
        c.controller_rate = controller;
        c.bindings.add_bus(BusBinding{"b", BusKind::i2c, 0, 400'000, {}, {{"imu", 0x6A}}});
        c.serial_devices.push_back(SerialDeviceSpec{"imu", lsm6dso_map(), ""});
        return c;
    };
    const auto build = [&config](const Rate& layer, const Rate& controller) {
        auto built = std::make_unique<SignalLayer>(config(layer, controller));
        built->add_component(std::make_unique<SerialImu>("imu", SerialImuParams{}), Stage::sensor);
        return built;
    };
    CHECK_THROWS_AS(build(Rate(1000), Rate(2000))->start(Rate(2000)), SignalConfigError);
    CHECK_THROWS_AS(build(Rate(1000), Rate(2000, 3))->start(Rate(2000)), SignalConfigError);
    auto fast = build(Rate(2000), Rate(1000));
    fast->start(Rate(2000));
    fast->set_physical_state(at_rest());
    fast->step(SimTime(0), Duration(1));
    TickRecord row;
    fast->record(row);
    CHECK(has_event(row.events, "approximation", "controller's 1000 Hz ticks"));
    auto missing = std::make_unique<SignalLayer>(config(Rate(1000), Rate(1000)));
    CHECK_THROWS_AS(missing->start(Rate(1000)), SignalConfigError);
}

// ===== The frame channel in the layer =======================================

TEST_CASE("The HX711 frame channel runs on the amplifier's input at its selection (SIG-043)", "[SIG-043][SIG-040]") {
    // 80 SPS at 1 kHz: conversion 1 completes at 12.5 ms, so frame_ready first reads 1 at tick 13. Read 26 at tick 13
    // delivers conversion 1 (selection 25: channel A, gain 128) at tick 14: round(0.01 x 128 / 2.5 x 2^23) = 4294967
    // (0.512 x 8388608 = 4294967.3); conversion 2 (25 ms, tick 25) is at selection 26, channel B, which the model
    // does not carry: 0.
    SignalLayerConfig config;
    config.rate = Rate(1000);
    config.externals = {ExternalInput{"amp.signal_in", 0.01}};
    config.bindings.add_frame(FrameBinding{"amp", 0, 80, 1, "PC0", "PC1"});
    FrameDeviceSpec spec;
    spec.component = "amp";
    spec.part = "avia_hx711_class";
    spec.avdd = 5.0;
    spec.settling_conversions = 4;
    config.frame_devices.push_back(spec);
    SignalLayer layer(config);
    AmplifierParams amp;
    amp.gain = 128.0;
    amp.output_full_scale = 3.3;
    amp.bandwidth = 2.0;
    layer.add_component(std::make_unique<LoadCellAmplifier>("amp", amp), Stage::front_end);
    layer.start(Rate(1000));
    std::vector<std::uint8_t> ready;
    PinOutputs read26;
    read26.frame_read.at(0) = 26;
    PinOutputs read25;
    read25.frame_read.at(0) = 25;
    for (std::int64_t k = 0; k <= 26; ++k) {
        PinOutputs out;
        if (k == 14) {
            out = read26;
        }
        if (k == 26) {
            out = read25;
        }
        layer.set_pin_outputs(out);
        layer.step(SimTime(k), Duration(1));
        if (k == 0) {
            TickRecord row;
            layer.record(row);
            CHECK(has_event(row.events, "approximation", "amp (avia_hx711_class)"));
        }
        ready.push_back(layer.pin_inputs().frame_ready.at(0));
        if (k == 13) {
            CHECK(layer.pin_inputs().frame_word.at(0) == 4294967);
        }
        if (k == 14) {
            CHECK(layer.pin_inputs().frame_value.at(0) == 4294967);
            CHECK(layer.pin_inputs().frame_read_done.at(0) == 1);
        }
        if (k == 26) {
            CHECK(layer.pin_inputs().frame_value.at(0) == 0);
        }
    }
    CHECK(ready.at(12) == 0);
    CHECK(ready.at(13) == 1);
    CHECK(ready.at(14) == 0);
    CHECK(ready.at(25) == 1);
    PinOutputs wrong;
    wrong.frame_read.at(0) = 24;
    layer.set_pin_outputs(wrong);
    CHECK_THROWS_AS(layer.step(SimTime(27), Duration(1)), SignalRunError);
}

TEST_CASE("The amplifier's offset reaches the frame word at every selection (SIG-043)", "[SIG-043]") {
    // The converter sees gain times the lagged differential input plus the amplifier's offset (added after the gain,
    // as on its analog output): 0.01 V at a constant input with a 2 mV offset. Conversion 1 at selection 25 (channel
    // A, gain 128): round((0.01 x 128 + 0.002) / 2.5 x 2^23) = round(0.5128 x 8388608) = round(4301678.18) =
    // 4301678, not the offset-free 4294967; conversion 2 at selection 26 (channel B, no input): round(0.002 / 2.5 x
    // 2^23) = round(6710.89) = 6711, not 0. The amplifier type declares no failure mode, so the offset is the
    // amplifier's own term that reaches the word.
    SignalLayerConfig config;
    config.rate = Rate(1000);
    config.externals = {ExternalInput{"amp.signal_in", 0.01}};
    config.bindings.add_frame(FrameBinding{"amp", 0, 80, 1, "PC0", "PC1"});
    FrameDeviceSpec spec;
    spec.component = "amp";
    spec.part = "avia_hx711_class";
    spec.avdd = 5.0;
    config.frame_devices.push_back(spec);
    SignalLayer layer(config);
    AmplifierParams amp;
    amp.gain = 128.0;
    amp.offset = 0.002;
    amp.output_full_scale = 3.3;
    amp.bandwidth = 2.0;
    layer.add_component(std::make_unique<LoadCellAmplifier>("amp", amp), Stage::front_end);
    layer.start(Rate(1000));
    for (std::int64_t k = 0; k <= 26; ++k) {
        PinOutputs out;
        if (k == 14) {
            out.frame_read.at(0) = 26;
        }
        if (k == 26) {
            out.frame_read.at(0) = 25;
        }
        layer.set_pin_outputs(out);
        layer.step(SimTime(k), Duration(1));
        if (k == 14) {
            CHECK(layer.pin_inputs().frame_value.at(0) == 4301678);
        }
        if (k == 26) {
            CHECK(layer.pin_inputs().frame_value.at(0) == 6711);
        }
    }
}

// ===== Bus faults ===========================================================

TEST_CASE("Bus faults: no acknowledge, stuck bus and corrupted bytes in their windows", "[SIG-041]") {
    // Windows in ticks at 1 kHz, a transaction belonging to one when its start (its release at t_k on an idle bus)
    // lies in [start, end): NACK for tick 3 and 4's requests, not tick 2's or 5's; ERROR for tick 10's; at fraction 1
    // every reply byte of tick 20's WHO_AM_I read is replaced by itself XOR a nonzero byte, so it is not 0x6C.
    const ImuRig rig;
    FailureInjection nack;
    nack.mode = FailureMode::bus_nack;
    nack.start = SimTime(3);
    nack.end = SimTime(5);
    rig.layer->inject_bus_fault("imu", nack);
    FailureInjection stuck;
    stuck.mode = FailureMode::bus_stuck;
    stuck.start = SimTime(10);
    stuck.end = SimTime(11);
    rig.layer->inject_bus_fault("imu_bus", stuck);
    FailureInjection corrupt;
    corrupt.mode = FailureMode::bus_corrupt;
    corrupt.start = SimTime(20);
    corrupt.end = SimTime(21);
    corrupt.fraction = 1.0;
    rig.layer->inject_bus_fault("imu", corrupt);
    FailureInjection sensor;
    sensor.mode = FailureMode::stuck;
    sensor.end = SimTime(1);
    CHECK_THROWS_AS(rig.layer->inject_bus_fault("imu", sensor), std::invalid_argument);
    rig.start();
    rig.step(0);
    std::vector<std::uint8_t> status;
    std::vector<RecordedEvent> corrupt_events;
    for (std::int64_t k = 1; k <= 22; ++k) {
        rig.step(k, issue({request({0x0F}, 1, static_cast<std::uint16_t>(k))}));
        const std::vector<RecordedEvent> events = rig.events();
        REQUIRE(rig.replies().size() == 1);
        status.push_back(rig.replies()[0].status);
        if (k == 21) {
            CHECK(rig.replies()[0].read.at(0) != 0x6C);
            corrupt_events = events;
        }
        if (k == 22) {
            CHECK(rig.replies()[0].read.at(0) == 0x6C);
        }
    }
    // Index k - 1 holds the reply delivered at step k to the request issued at tick k - 1.
    CHECK(status.at(2) == mechsim::pins::bus_ok);
    CHECK(status.at(3) == mechsim::pins::bus_nack);
    CHECK(status.at(4) == mechsim::pins::bus_nack);
    CHECK(status.at(5) == mechsim::pins::bus_ok);
    CHECK(status.at(10) == mechsim::pins::bus_error);
    CHECK(status.at(11) == mechsim::pins::bus_ok);
    CHECK(has_event(corrupt_events, "bus_transaction", "tag 21 write 1 read 1 status ok"));
    CHECK(has_event(corrupt_events, "bus_transaction", "corrupt 0"));
    const ImuRig unknown;
    unknown.layer->inject_bus_fault("nobody", nack);
    CHECK_THROWS_AS(unknown.start(), SignalConfigError);
}

TEST_CASE("Corruption draws come from the seeded child generator: two runs record the same bytes",
          "[SIG-041][INV-004]") {
    // Fraction 0.5 over 12-byte reads: the replaced bytes and their masks depend only on the run seed, the
    // component and the window (derive_child_seed(seed, "imu/bus_corrupt/0")), so two layers built alike agree byte
    // for byte and event for event, and a different run seed changes them.
    const auto run = [](std::uint64_t seed) {
        const ImuRig rig(400'000, seed);
        FailureInjection corrupt;
        corrupt.mode = FailureMode::bus_corrupt;
        corrupt.start = SimTime(0);
        corrupt.end = SimTime(40);
        corrupt.fraction = 0.5;
        rig.layer->inject_bus_fault("imu", corrupt);
        rig.start();
        std::vector<std::string> trace;
        for (std::int64_t k = 0; k < 40; ++k) {
            PinOutputs out;
            if (k > 0) {
                out = issue({request({0x0F}, 12, static_cast<std::uint16_t>(k))});
            }
            rig.step(k, out);
            for (const RecordedEvent& event : rig.events()) {
                trace.push_back(event.kind + " " + event.detail);
            }
            for (const BusReply& reply : rig.replies()) {
                trace.emplace_back(reply.read.begin(), reply.read.begin() + reply.read_count);
            }
        }
        return trace;
    };
    const std::vector<std::string> first = run(5);
    CHECK(first == run(5));
    CHECK(first != run(6));
}

TEST_CASE("Two bus corruption windows on one component draw from their own generators", "[SIG-041][INV-004]") {
    // Windows [1, 6) and [6, 11) at fraction 0.5. A 12-byte read from WHO_AM_I issued at tick k - 1 (layer step k)
    // starts at t_{k-1} on an idle 400 kHz bus and is delivered at step k: steps 2 to 6 fall in window 0, 7 to 11 in
    // window 1. Nothing is written, so every reply's true bytes are 0x6C then eleven 0x00 (CTRL1_XL, CTRL2_G and the
    // unmapped 0x12 to 0x1A, ruling 5). Each window's generator is SignalRng(derive_child_seed(11, "imu/bus_corrupt/"
    // + its index)): per byte one uniform draw, and when it is below 0.5 a second draw x giving the mask 1 + x mod
    // 255 (SIG-041). One generator for both windows would repeat window 0's bytes in window 1.
    const ImuRig rig;
    for (const std::int64_t start : {1, 6}) {
        FailureInjection corrupt;
        corrupt.mode = FailureMode::bus_corrupt;
        corrupt.start = SimTime(start);
        corrupt.end = SimTime(start + 5);
        corrupt.fraction = 0.5;
        rig.layer->inject_bus_fault("imu", corrupt);
    }
    rig.start();
    rig.step(0);
    rig.step(1);
    std::array<std::vector<std::uint8_t>, 2> measured;
    for (std::int64_t k = 2; k <= 11; ++k) {
        rig.step(k, issue({request({0x0F}, 12, static_cast<std::uint16_t>(k))}));
        REQUIRE(rig.replies().size() == 1);
        const BusReply reply = rig.replies()[0];
        measured.at(static_cast<std::size_t>((k - 2) / 5))
            .insert(measured.at(static_cast<std::size_t>((k - 2) / 5)).end(), reply.read.begin(),
                    reply.read.begin() + 12);
    }
    for (std::size_t window = 0; window < 2; ++window) {
        SignalRng rng(derive_child_seed(11, "imu/bus_corrupt/" + std::to_string(window)));
        std::vector<std::uint8_t> expected;
        for (std::size_t reply = 0; reply < 5; ++reply) {
            for (std::size_t index = 0; index < 12; ++index) {
                std::uint8_t byte = 0x00;
                if (index == 0) {
                    byte = 0x6C;
                }
                if (rng.uniform() < 0.5) {
                    byte = static_cast<std::uint8_t>(byte ^ static_cast<std::uint8_t>(1U + (rng.next() % 255U)));
                }
                expected.push_back(byte);
            }
        }
        INFO("window " << window);
        CHECK(measured.at(window) == expected);
    }
    CHECK(measured[0] != measured[1]);
}

// ===== Emulated mode: images and the bus log (ADR 0019 decision 3, route 2) =============================================

namespace {

mechsim::pins::BusLogEntry logged(std::uint8_t reg, bool read, std::vector<std::uint8_t> data, std::uint8_t count = 0) {
    mechsim::pins::BusLogEntry entry;
    entry.bus = 0;
    entry.device = 0x6A;
    entry.reg = reg;
    entry.read = static_cast<std::uint8_t>(read);
    entry.count = static_cast<std::uint8_t>(data.size());
    if (read) {
        entry.count = count;
    }
    for (std::size_t index = 0; index < data.size(); ++index) {
        entry.data.at(index) = data[index];
    }
    return entry;
}

PinOutputs log_of(std::vector<mechsim::pins::BusLogEntry> entries) {
    PinOutputs out;
    for (std::size_t index = 0; index < entries.size(); ++index) {
        out.bus_log.at(index) = entries[index];
    }
    out.bus_log_count = static_cast<std::uint8_t>(entries.size());
    return out;
}

}  // namespace

TEST_CASE("Emulated mode: each controller tick publishes the device's image as a read would see it", "[SIG-044][CTL-024][CTL-036]") {
    const ImuRig native(400'000, 11, 0.0);
    native.start();
    native.step(0);
    CHECK(native.layer->pin_inputs().bus_image_count == 0);
    const ImuRig rig(400'000, 11, 0.0, std::string(), true);
    rig.start();
    rig.step(0);
    const auto& image = rig.layer->pin_inputs().bus_image.at(0);
    REQUIRE(rig.layer->pin_inputs().bus_image_count == 1);
    CHECK(image.bus == 0);
    CHECK(image.device == 0x6A);
    CHECK(image.nack == 0);
    CHECK(image.registers.at(0x0F) == 0x6C);
    const SerialDevice* device = rig.layer->serial_device("imu");
    REQUIRE(device != nullptr);
    for (std::size_t address = 0; address < 256; ++address) {
        INFO("address " << address);
        CHECK(image.registers.at(address) == device->peek(static_cast<std::uint8_t>(address)));
    }
}

TEST_CASE("Emulated mode: the bus log replays writes and reads into the device at the hub's step", "[SIG-044][CTL-024][CTL-036]") {
    const ImuRig rig(400'000, 11, 0.0, std::string(), true);
    rig.start();
    rig.step(0);
    rig.step(1);
    // CTRL1_XL = 0x40 written by the firmware during period 1 replays at step 2, as a request issued at tick 1 executes
    // there in native mode: the image of step 2 reads it back, and sample m = 1 latches at step 12 ((12 - 2) 104 >=
    // 1000), so the status byte's XLDA bit reads 0 in the image of step 11 and 1 in that of step 12.
    rig.step(2, log_of({logged(0x10, false, {0x40})}));
    CHECK(rig.layer->pin_inputs().bus_image.at(0).registers.at(0x10) == 0x40);
    CHECK(has_event(rig.events(), "bus_transaction", "device 106 register 16 write 1 status ok emulated"));
    for (std::int64_t k = 3; k <= 11; ++k) {
        rig.step(k);
        CHECK(rig.layer->pin_inputs().bus_image.at(0).registers.at(0x1E) == 0x00);
    }
    rig.step(12);
    CHECK(rig.layer->pin_inputs().bus_image.at(0).registers.at(0x1E) == 0x01);
    // A read of OUTX_A during period 12 replays at step 13 and clears XLDA (SIG-044), as the native read would.
    rig.step(13, log_of({logged(0x28, true, {}, 2)}));
    CHECK(rig.layer->pin_inputs().bus_image.at(0).registers.at(0x1E) == 0x00);
    CHECK(has_event(rig.events(), "bus_transaction", "device 106 register 40 read 2 status ok emulated"));
    // Two writes in order: the later value stands.
    rig.step(14, log_of({logged(0x10, false, {0x44}), logged(0x10, false, {0x48})}));
    CHECK(rig.layer->pin_inputs().bus_image.at(0).registers.at(0x10) == 0x48);
}

TEST_CASE("Emulated mode: an unpowered device or a bus_nack window marks the image NACK", "[SIG-041][SIG-044][CTL-024][CTL-036]") {
    // bus_nack over ticks [3, 5) and the device's rail off over [5, 8): NACK in the images of ticks 3 to 7 only.
    const ImuRig rig(400'000, 11, 0.0, "logic", true);
    FailureInjection nack;
    nack.mode = FailureMode::bus_nack;
    nack.start = SimTime(3);
    nack.end = SimTime(5);
    rig.layer->inject_bus_fault("imu", nack);
    rig.start();
    std::vector<std::uint8_t> flags;
    for (std::int64_t k = 0; k <= 9; ++k) {
        rig.step(k);
        flags.push_back(rig.layer->pin_inputs().bus_image.at(0).nack);
    }
    CHECK(flags == std::vector<std::uint8_t>{0, 0, 0, 1, 1, 1, 1, 1, 0, 0});
}

TEST_CASE("Emulated mode: a bus log naming no bound device or an oversized write ends the run by name", "[SIG-042][CTL-024][CTL-036]") {
    const ImuRig rig(400'000, 11, 0.0, std::string(), true);
    rig.start();
    rig.step(0);
    mechsim::pins::BusLogEntry stranger = logged(0x10, false, {0x40});
    stranger.device = 0x6B;
    CHECK_THAT(run_error([&rig, &stranger]() { rig.step(1, log_of({stranger})); }),
               ContainsSubstring("bus 0 device 107, where the design binds no serial device"));
    const ImuRig other(400'000, 11, 0.0, std::string(), true);
    other.start();
    other.step(0);
    mechsim::pins::BusLogEntry oversized = logged(0x10, false, {0x40});
    oversized.count = 29;
    CHECK_THAT(run_error([&other, &oversized]() { other.step(1, log_of({oversized})); }),
               ContainsSubstring("bus_log[0].count is 29 for a write, over 28"));
}

TEST_CASE("Emulated mode serves at most four bus devices' images", "[CTL-024][CTL-036]") {
    SignalLayerConfig config;
    config.rate = Rate(1000);
    config.serve_bus_images = true;
    BusBinding bus{"imu_bus", BusKind::i2c, 0, 400'000, {{"PB8", PeripheralMode::i2c_scl}, {"PB9", PeripheralMode::i2c_sda}}, {}};
    for (std::uint8_t index = 0; index < 5; ++index) {
        const std::string name = "imu" + std::to_string(index);
        bus.devices.push_back({name, static_cast<std::uint8_t>(0x60 + index)});
        config.serial_devices.push_back(SerialDeviceSpec{name, lsm6dso_map(), std::string()});
    }
    config.bindings.add_bus(bus);
    SignalLayer layer(config);
    SerialImuParams params;
    params.resolution = accel_lsb;
    params.accel_rate = "accel_rate";
    params.gyro_rate = "gyro_rate";
    for (std::uint8_t index = 0; index < 5; ++index) {
        layer.add_component(std::make_unique<SerialImu>("imu" + std::to_string(index), params), Stage::sensor);
    }
    try {
        layer.start(Rate(1000));
        FAIL("five devices were accepted");
    } catch (const SignalConfigError& error) {
        CHECK_THAT(std::string(error.what()), ContainsSubstring("at most 4 bus devices' register images; the design binds 5"));
    }
}
