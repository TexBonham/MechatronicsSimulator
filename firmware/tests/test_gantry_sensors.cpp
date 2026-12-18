#include "test_gantry_plant.cpp"

#include <numbers>

extern "C" {
#include "imu.h"
}

using gantry_test::Event;
using gantry_test::has_event;
using gantry_test::Plant;

// ===== IMU driver (FW-060) ============================================================================================

namespace {

constexpr double gyro_lsb_urad_s = 8.75e-3 * std::numbers::pi / 180.0 * 1e6;
constexpr double accel_lsb_um_s2 = 0.122e-3 * 9.80665 * 1e6;

mechsim_board_outputs empty_outputs()
{
    mechsim_board_outputs outputs{};
    return outputs;
}

void add_reply(mechsim_board_inputs& inputs, std::uint16_t tag, std::uint8_t status,
    const std::vector<std::int32_t>& words = {})
{
    mechsim_bus_reply& reply = inputs.bus_reply[inputs.bus_reply_count];
    inputs.bus_reply_count = static_cast<std::uint8_t>(inputs.bus_reply_count + 1U);
    reply.tag = tag;
    reply.bus = GANTRY_IMU_BUS;
    reply.device = GANTRY_IMU_ADDRESS;
    reply.status = status;
    if (status == MECHSIM_BUS_OK && tag == GANTRY_IMU_TAG_READ) {
        reply.read_count = 12U;
        for (std::size_t index = 0U; index < words.size(); ++index) {
            const auto word = static_cast<std::uint16_t>(words[index] & 0xFFFF);
            reply.read[2U * index] = static_cast<std::uint8_t>(word & 0xFFU);
            reply.read[(2U * index) + 1U] = static_cast<std::uint8_t>(word >> 8U);
        }
    }
}

gantry_imu_events receive_read(gantry_imu& imu, std::uint8_t status, const std::vector<std::int32_t>& words = {})
{
    mechsim_board_inputs inputs{};
    add_reply(inputs, GANTRY_IMU_TAG_READ, status, words);
    return gantry_imu_receive(&imu, &inputs);
}

// Init, then the first tick's four requests answered OK, the read with the zero data of a part not yet sampling.
gantry_imu configured_imu()
{
    gantry_imu imu{};
    gantry_imu_init(&imu);
    mechsim_board_outputs out = empty_outputs();
    gantry_imu_request(&imu, &out);
    mechsim_board_inputs inputs{};
    add_reply(inputs, GANTRY_IMU_TAG_CTRL3_C, MECHSIM_BUS_OK);
    add_reply(inputs, GANTRY_IMU_TAG_CTRL1_XL, MECHSIM_BUS_OK);
    add_reply(inputs, GANTRY_IMU_TAG_CTRL2_G, MECHSIM_BUS_OK);
    add_reply(inputs, GANTRY_IMU_TAG_READ, MECHSIM_BUS_OK, {0, 0, 0, 0, 0, 0});
    REQUIRE(gantry_imu_receive(&imu, &inputs).count == 0U);
    REQUIRE(imu.valid == 0U);
    return imu;
}

void require_read_request(const mechsim_bus_request& request)
{
    REQUIRE(request.bus == GANTRY_IMU_BUS);
    REQUIRE(request.device == GANTRY_IMU_ADDRESS);
    REQUIRE(request.write_count == 1U);
    REQUIRE(request.write[0] == 0x22U);
    REQUIRE(request.read_count == 12U);
    REQUIRE(request.tag == GANTRY_IMU_TAG_READ);
}

}  // namespace

TEST_CASE("IMU: the first tick writes CTRL3_C (BDU), CTRL1_XL and CTRL2_G, then issues the 12-byte burst read",
    "[FW-060][FW-032]")
{
    STATIC_REQUIRE(GANTRY_IMU_ADDRESS == 0x6A);
    STATIC_REQUIRE(GANTRY_IMU_BUS == 0);
    gantry_imu imu{};
    gantry_imu_init(&imu);
    REQUIRE(imu.valid == 0U);
    mechsim_board_outputs out = empty_outputs();
    gantry_imu_request(&imu, &out);
    REQUIRE(out.bus_request_count == 4U);
    // CTRL3_C 0x44: BDU (bit 6) and IF_INC (bit 2, kept).
    const std::uint8_t expected[3][2] = {{0x12U, 0x44U}, {0x10U, 0x68U}, {0x11U, 0x60U}};
    const std::uint16_t tags[3] = {GANTRY_IMU_TAG_CTRL3_C, GANTRY_IMU_TAG_CTRL1_XL, GANTRY_IMU_TAG_CTRL2_G};
    for (std::uint32_t index = 0U; index < 3U; ++index) {
        REQUIRE(out.bus_request[index].bus == GANTRY_IMU_BUS);
        REQUIRE(out.bus_request[index].device == GANTRY_IMU_ADDRESS);
        REQUIRE(out.bus_request[index].write_count == 2U);
        REQUIRE(out.bus_request[index].read_count == 0U);
        REQUIRE(out.bus_request[index].write[0] == expected[index][0]);
        REQUIRE(out.bus_request[index].write[1] == expected[index][1]);
        REQUIRE(out.bus_request[index].tag == tags[index]);
    }
    require_read_request(out.bus_request[3]);
}

TEST_CASE("IMU: no read is issued while one is outstanding, and the configuration is not repeated", "[FW-060]")
{
    gantry_imu imu{};
    gantry_imu_init(&imu);
    mechsim_board_outputs out = empty_outputs();
    gantry_imu_request(&imu, &out);
    out = empty_outputs();
    gantry_imu_request(&imu, &out);
    REQUIRE(out.bus_request_count == 0U);
    mechsim_board_inputs inputs{};
    add_reply(inputs, GANTRY_IMU_TAG_READ, MECHSIM_BUS_OK, {0, 0, 0, 0, 0, 0});
    REQUIRE(gantry_imu_receive(&imu, &inputs).count == 0U);
    out = empty_outputs();
    gantry_imu_request(&imu, &out);
    REQUIRE(out.bus_request_count == 1U);
    require_read_request(out.bus_request[0]);
}

TEST_CASE("IMU: an OK read converts the six words, low byte first, to micro SI units", "[FW-060]")
{
    gantry_imu imu = configured_imu();
    const std::vector<std::int32_t> words = {1000, -1, 32767, -32768, 8197, -8197};
    REQUIRE(receive_read(imu, MECHSIM_BUS_OK, words).count == 0U);
    REQUIRE(imu.valid == 1U);
    REQUIRE(imu.faulted == 0U);
    for (std::uint32_t axis = 0U; axis < 3U; ++axis) {
        const double gyro = words[axis] * gyro_lsb_urad_s;
        const double accel = words[3U + axis] * accel_lsb_um_s2;
        REQUIRE(std::fabs(imu.gyro_urad_s[axis] - gyro) < 1.0);
        REQUIRE(std::fabs(imu.accel_um_s2[axis] - accel) < 1.0);
    }
    // 8197 LSB at 0.122 mg is one standard gravity within one LSB.
    REQUIRE(std::llabs(imu.accel_um_s2[1] - 9806650) < 1197);
}

TEST_CASE("IMU: consecutive NACK, ERROR or refused transactions fault the sensor once at the third", "[FW-060]")
{
    const std::uint8_t statuses[3] = {MECHSIM_BUS_NACK, MECHSIM_BUS_ERROR, MECHSIM_BUS_REFUSED};
    for (std::uint8_t status : statuses) {
        gantry_imu imu = configured_imu();
        REQUIRE(receive_read(imu, MECHSIM_BUS_OK, {500, 500, 500, 500, 500, 500}).count == 0U);
        for (std::uint32_t failure = 1U; failure <= 4U; ++failure) {
            mechsim_board_outputs out = empty_outputs();
            gantry_imu_request(&imu, &out);
            REQUIRE(out.bus_request_count == 1U);
            mechsim_board_inputs inputs{};
            if (status == MECHSIM_BUS_REFUSED) {
                inputs.bus_refused_tag[0] = GANTRY_IMU_TAG_READ;
                inputs.bus_refused_count = 1U;
            } else {
                add_reply(inputs, GANTRY_IMU_TAG_READ, status);
            }
            const gantry_imu_events events = gantry_imu_receive(&imu, &inputs);
            if (failure == GANTRY_IMU_FAULT_REPLIES) {
                REQUIRE(events.count == 1U);
                REQUIRE(events.code[0] == GANTRY_EVENT_IMU_FAULT);
                REQUIRE(events.arg[0] == status);
                REQUIRE(imu.faulted == 1U);
                REQUIRE(imu.valid == 0U);
                REQUIRE(imu.gyro_urad_s[0] == 0);
                REQUIRE(imu.accel_um_s2[2] == 0);
            } else {
                REQUIRE(events.count == 0U);
            }
            if (failure < GANTRY_IMU_FAULT_REPLIES) {
                REQUIRE(imu.faulted == 0U);
                REQUIRE(imu.valid == 1U);
            }
        }
    }
}

TEST_CASE("IMU: a success between failures restarts the count", "[FW-060]")
{
    gantry_imu imu = configured_imu();
    for (std::uint32_t round = 0U; round < 3U; ++round) {
        for (std::uint32_t failure = 1U; failure < GANTRY_IMU_FAULT_REPLIES; ++failure) {
            REQUIRE(receive_read(imu, MECHSIM_BUS_NACK).count == 0U);
        }
        REQUIRE(receive_read(imu, MECHSIM_BUS_OK, {0, 0, 0, 0, 0, 0}).count == 0U);
        REQUIRE(imu.faulted == 0U);
    }
}

TEST_CASE("IMU: the first success after a fault recovers it and holds the values invalid until the configuration is "
          "acknowledged",
    "[FW-060]")
{
    gantry_imu imu = configured_imu();
    for (std::uint32_t failure = 0U; failure < GANTRY_IMU_FAULT_REPLIES; ++failure) {
        receive_read(imu, MECHSIM_BUS_ERROR);
    }
    REQUIRE(imu.faulted == 1U);
    gantry_imu_events events = receive_read(imu, MECHSIM_BUS_OK, {10, 0, 0, 0, 0, 0});
    REQUIRE(events.count == 1U);
    REQUIRE(events.code[0] == GANTRY_EVENT_IMU_RECOVERED);
    REQUIRE(events.arg[0] == 0U);
    REQUIRE(imu.faulted == 0U);
    REQUIRE(imu.valid == 0U);
    REQUIRE(imu.gyro_urad_s[0] == 0);
    mechsim_board_outputs out = empty_outputs();
    gantry_imu_request(&imu, &out);
    REQUIRE(out.bus_request_count == 4U);
    REQUIRE(out.bus_request[0].tag == GANTRY_IMU_TAG_CTRL3_C);
    REQUIRE(out.bus_request[1].tag == GANTRY_IMU_TAG_CTRL1_XL);
    REQUIRE(out.bus_request[2].tag == GANTRY_IMU_TAG_CTRL2_G);
    require_read_request(out.bus_request[3]);
    mechsim_board_inputs inputs{};
    add_reply(inputs, GANTRY_IMU_TAG_CTRL3_C, MECHSIM_BUS_OK);
    add_reply(inputs, GANTRY_IMU_TAG_READ, MECHSIM_BUS_OK, {10, 0, 0, 0, 0, 0});
    REQUIRE(gantry_imu_receive(&imu, &inputs).count == 0U);
    REQUIRE(imu.valid == 0U);
    inputs = mechsim_board_inputs{};
    add_reply(inputs, GANTRY_IMU_TAG_CTRL1_XL, MECHSIM_BUS_OK);
    add_reply(inputs, GANTRY_IMU_TAG_CTRL2_G, MECHSIM_BUS_OK);
    add_reply(inputs, GANTRY_IMU_TAG_READ, MECHSIM_BUS_OK, {10, 0, 0, 0, 0, 0});
    REQUIRE(gantry_imu_receive(&imu, &inputs).count == 0U);
    REQUIRE(imu.valid == 1U);
    REQUIRE(std::fabs(imu.gyro_urad_s[0] - (10 * gyro_lsb_urad_s)) < 1.0);
}

TEST_CASE("IMU: an all-zero burst is no sample before the part samples and a lost configuration after", "[FW-060]")
{
    gantry_imu imu = configured_imu();
    REQUIRE(receive_read(imu, MECHSIM_BUS_OK, {0, 0, 0, 0, 0, 0}).count == 0U);
    REQUIRE(imu.valid == 0U);
    mechsim_board_outputs out = empty_outputs();
    gantry_imu_request(&imu, &out);
    REQUIRE(out.bus_request_count == 1U);
    require_read_request(out.bus_request[0]);
    REQUIRE(receive_read(imu, MECHSIM_BUS_OK, {0, 0, 0, 0, 0, 8197}).count == 0U);
    REQUIRE(imu.valid == 1U);
    REQUIRE(receive_read(imu, MECHSIM_BUS_OK, {0, 0, 0, 0, 0, 0}).count == 0U);
    REQUIRE(imu.valid == 0U);
    REQUIRE(imu.accel_um_s2[2] == 0);
    out = empty_outputs();
    gantry_imu_request(&imu, &out);
    REQUIRE(out.bus_request_count == 4U);
    REQUIRE(out.bus_request[0].tag == GANTRY_IMU_TAG_CTRL3_C);
    mechsim_board_inputs inputs{};
    add_reply(inputs, GANTRY_IMU_TAG_CTRL3_C, MECHSIM_BUS_OK);
    add_reply(inputs, GANTRY_IMU_TAG_CTRL1_XL, MECHSIM_BUS_OK);
    add_reply(inputs, GANTRY_IMU_TAG_CTRL2_G, MECHSIM_BUS_OK);
    add_reply(inputs, GANTRY_IMU_TAG_READ, MECHSIM_BUS_OK, {0, 0, 0, 0, 0, 0});
    REQUIRE(gantry_imu_receive(&imu, &inputs).count == 0U);
    REQUIRE(imu.valid == 0U);
    out = empty_outputs();
    gantry_imu_request(&imu, &out);
    REQUIRE(out.bus_request_count == 1U);
    REQUIRE(receive_read(imu, MECHSIM_BUS_OK, {0, 0, 0, 0, 0, 8197}).count == 0U);
    REQUIRE(imu.valid == 1U);
}

TEST_CASE("IMU: values stay invalid while a configuration write is pending or unanswered", "[FW-060]")
{
    gantry_imu imu{};
    gantry_imu_init(&imu);
    mechsim_board_outputs out = empty_outputs();
    gantry_imu_request(&imu, &out);
    mechsim_board_inputs inputs{};
    add_reply(inputs, GANTRY_IMU_TAG_CTRL3_C, MECHSIM_BUS_OK);
    add_reply(inputs, GANTRY_IMU_TAG_READ, MECHSIM_BUS_OK, {1, 2, 3, 4, 5, 8197});
    REQUIRE(gantry_imu_receive(&imu, &inputs).count == 0U);
    REQUIRE(imu.valid == 0U);
    inputs = mechsim_board_inputs{};
    add_reply(inputs, GANTRY_IMU_TAG_CTRL1_XL, MECHSIM_BUS_NACK);
    add_reply(inputs, GANTRY_IMU_TAG_CTRL2_G, MECHSIM_BUS_OK);
    add_reply(inputs, GANTRY_IMU_TAG_READ, MECHSIM_BUS_OK, {1, 2, 3, 4, 5, 8197});
    REQUIRE(gantry_imu_receive(&imu, &inputs).count == 0U);
    REQUIRE(imu.valid == 0U);
    out = empty_outputs();
    gantry_imu_request(&imu, &out);
    REQUIRE(out.bus_request_count == 4U);
    inputs = mechsim_board_inputs{};
    add_reply(inputs, GANTRY_IMU_TAG_CTRL3_C, MECHSIM_BUS_OK);
    add_reply(inputs, GANTRY_IMU_TAG_CTRL1_XL, MECHSIM_BUS_OK);
    add_reply(inputs, GANTRY_IMU_TAG_CTRL2_G, MECHSIM_BUS_OK);
    add_reply(inputs, GANTRY_IMU_TAG_READ, MECHSIM_BUS_OK, {1, 2, 3, 4, 5, 8197});
    REQUIRE(gantry_imu_receive(&imu, &inputs).count == 0U);
    REQUIRE(imu.valid == 1U);
}

TEST_CASE("IMU: a failed configuration write is sent again once all three writes are answered", "[FW-060]")
{
    gantry_imu imu{};
    gantry_imu_init(&imu);
    mechsim_board_outputs out = empty_outputs();
    gantry_imu_request(&imu, &out);
    mechsim_board_inputs inputs{};
    add_reply(inputs, GANTRY_IMU_TAG_CTRL1_XL, MECHSIM_BUS_NACK);
    REQUIRE(gantry_imu_receive(&imu, &inputs).count == 0U);
    out = empty_outputs();
    gantry_imu_request(&imu, &out);
    REQUIRE(out.bus_request_count == 0U);
    inputs = mechsim_board_inputs{};
    add_reply(inputs, GANTRY_IMU_TAG_CTRL3_C, MECHSIM_BUS_OK);
    inputs.bus_refused_tag[0] = GANTRY_IMU_TAG_CTRL2_G;
    inputs.bus_refused_count = 1U;
    add_reply(inputs, GANTRY_IMU_TAG_READ, MECHSIM_BUS_OK, {0, 0, 0, 0, 0, 0});
    REQUIRE(gantry_imu_receive(&imu, &inputs).count == 0U);
    out = empty_outputs();
    gantry_imu_request(&imu, &out);
    REQUIRE(out.bus_request_count == 4U);
    REQUIRE(out.bus_request[0].write[0] == 0x12U);
    REQUIRE(out.bus_request[1].write[0] == 0x10U);
    REQUIRE(out.bus_request[2].write[0] == 0x11U);
    require_read_request(out.bus_request[3]);
}

TEST_CASE("IMU: replies to another device, bus or tag are not the IMU's", "[FW-060]")
{
    gantry_imu imu = configured_imu();
    mechsim_board_outputs out = empty_outputs();
    gantry_imu_request(&imu, &out);
    mechsim_board_inputs inputs{};
    add_reply(inputs, GANTRY_IMU_TAG_READ, MECHSIM_BUS_NACK);
    add_reply(inputs, GANTRY_IMU_TAG_READ, MECHSIM_BUS_NACK);
    add_reply(inputs, 99U, MECHSIM_BUS_NACK);
    inputs.bus_reply[0].device = static_cast<std::uint8_t>(GANTRY_IMU_ADDRESS + 1);
    inputs.bus_reply[1].bus = static_cast<std::uint8_t>(GANTRY_IMU_BUS + 1);
    inputs.bus_refused_tag[0] = 99U;
    inputs.bus_refused_count = 1U;
    for (int tick = 0; tick < 5; ++tick) {
        REQUIRE(gantry_imu_receive(&imu, &inputs).count == 0U);
    }
    REQUIRE(imu.faulted == 0U);
    out = empty_outputs();
    gantry_imu_request(&imu, &out);
    REQUIRE(out.bus_request_count == 0U);
}

TEST_CASE("IMU: requests are appended after others and never past the eight slots", "[FW-060]")
{
    gantry_imu imu{};
    gantry_imu_init(&imu);
    mechsim_board_outputs out = empty_outputs();
    out.bus_request_count = 7U;
    gantry_imu_request(&imu, &out);
    REQUIRE(out.bus_request_count == 8U);
    require_read_request(out.bus_request[7]);
    REQUIRE(imu.configure == 1U);
    out = empty_outputs();
    out.bus_request_count = 6U;
    imu.read_outstanding = 0U;
    gantry_imu_request(&imu, &out);
    REQUIRE(out.bus_request_count == 7U);
    REQUIRE(imu.configure == 1U);
    out = empty_outputs();
    out.bus_request_count = 5U;
    imu.read_outstanding = 0U;
    gantry_imu_request(&imu, &out);
    REQUIRE(out.bus_request_count == 8U);
    REQUIRE(out.bus_request[5].tag == GANTRY_IMU_TAG_CTRL3_C);
    REQUIRE(out.bus_request[6].tag == GANTRY_IMU_TAG_CTRL1_XL);
    REQUIRE(out.bus_request[7].tag == GANTRY_IMU_TAG_CTRL2_G);
    REQUIRE(imu.read_outstanding == 0U);
    gantry_imu_init(&imu);
    out = empty_outputs();
    out.bus_request_count = 8U;
    gantry_imu_request(&imu, &out);
    REQUIRE(out.bus_request_count == 8U);
    REQUIRE(imu.read_outstanding == 0U);
    REQUIRE(imu.configure == 1U);
}

TEST_CASE("IMU: the gantry configures the part and reads it every tick through the mailbox only", "[FW-060][FW-032]")
{
    Plant plant(0, 0, 0);
    mechsim_board_outputs out = plant.tick();
    REQUIRE(out.bus_request_count == 4U);
    for (int tick = 0; tick < 20; ++tick) {
        out = plant.tick();
        REQUIRE(out.bus_request_count == 1U);
        require_read_request(out.bus_request[0]);
    }
    REQUIRE(plant.imu_registers[0x10] == 0x68U);
    REQUIRE(plant.imu_registers[0x11] == 0x60U);
    REQUIRE(plant.imu_registers[0x12] == 0x44U);
    REQUIRE(plant.bus_requests.size() == 23U);
    REQUIRE(plant.take_events().empty());
}

TEST_CASE("IMU: a silent IMU logs one fault, leaves the gantry working, and recovers when it answers", "[FW-060]")
{
    Plant plant(0, 0, 0);
    plant.imu_status = MECHSIM_BUS_NACK;
    plant.home();
    REQUIRE(plant.last.state_code == GANTRY_STATE_READY);
    plant.tick("target 0.01 0\n");
    REQUIRE(plant.run_until([](const mechsim_board_outputs& out) { return out.state_code == GANTRY_STATE_READY; },
                100000)
        > 0);
    plant.tick();
    REQUIRE(plant.position[0] == 800);
    plant.imu_status = MECHSIM_BUS_OK;
    plant.imu_registers[0x10] = 0U;
    mechsim_board_outputs out = plant.tick();
    const std::vector<Event> events = plant.take_events();
    REQUIRE(has_event(events, GANTRY_EVENT_IMU_RECOVERED, 0U));
    REQUIRE(out.bus_request_count == 4U);
    plant.tick();
    REQUIRE(plant.imu_registers[0x10] == 0x68U);
}

TEST_CASE("IMU: the fault event names the status and is logged once", "[FW-060]")
{
    Plant plant(0, 0, 0);
    plant.imu_status = MECHSIM_BUS_ERROR;
    for (int tick = 0; tick < 50; ++tick) {
        plant.tick();
    }
    std::vector<Event> events = plant.take_events();
    std::size_t faults = 0U;
    for (const Event& event : events) {
        if (event.code == GANTRY_EVENT_IMU_FAULT) {
            faults = faults + 1U;
            REQUIRE(event.arg == MECHSIM_BUS_ERROR);
        }
    }
    REQUIRE(faults == 1U);
    REQUIRE(plant.last.state_code == GANTRY_STATE_NOT_HOMED);
    REQUIRE(plant.last.fault_code == GANTRY_FAULT_NONE);
}

// ===== Load frame channel (FW-061) ====================================================================================

namespace {

constexpr std::int32_t load_over = gantry_test::load_counts(GANTRY_OVERLOAD_LIMIT_MILLIKG + 1);
constexpr std::int64_t lift_steps_mm = gantry_test::lift_steps_per_m / 1000;

bool ready_state(const mechsim_board_outputs& out)
{
    return out.state_code == GANTRY_STATE_READY;
}

}  // namespace

TEST_CASE("load: the counts per kilogram follow from the cell and the HX711 at gain 128", "[FW-061]")
{
    // 1.0e-3 V/V x 5 V over the 5 kg capacity, 2^23 counts over 0.5 x 5 V / 128.
    const double counts_per_kg = (1.0e-3 * 5.0 / 5.0) * 8388608.0 / (0.5 * 5.0 / 128.0);
    REQUIRE(std::fabs(GANTRY_LOAD_COUNTS_PER_KG - counts_per_kg) < 0.5);
    REQUIRE(GANTRY_LOAD_FRAME_SELECT == 25U);
    REQUIRE(gantry_test::load_counts(GANTRY_OVERLOAD_LIMIT_MILLIKG) == 2240256);
}

TEST_CASE("load: a conversion is read on each tick it is ready and only then, 80 per second", "[FW-061]")
{
    Plant plant(0, 0, 0);
    plant.conversion_hz = 80U;
    plant.load_word = 1234;
    for (int tick = 0; tick < 2000; ++tick) {
        plant.tick();
    }
    plant.frame_reads.push_back(plant.last.frame_read[GANTRY_FRAME_LOAD]);
    std::size_t reads = 0U;
    for (std::uint8_t code : plant.frame_reads) {
        if (code != 0U) {
            REQUIRE(code == GANTRY_LOAD_FRAME_SELECT);
            reads = reads + 1U;
        }
    }
    REQUIRE(plant.conversions == 160);
    REQUIRE(reads == 160U);
}

TEST_CASE("load: no overload before the first conversion is read, and a read conversion is held", "[FW-061][FW-018]")
{
    // One conversion a second: the first completes 1 s after start, after homing and a 1 mm lift.
    Plant plant(0, 0, 0);
    plant.conversion_hz = 1U;
    plant.load_word = load_over;
    plant.home();
    REQUIRE(plant.conversions == 0);
    REQUIRE(plant.tick("lift 0.001\n").fault_code == GANTRY_FAULT_NONE);
    REQUIRE(plant.run_until(ready_state, 100000) > 0);
    plant.tick();
    REQUIRE(plant.conversions == 0);
    REQUIRE(plant.position[2] == lift_steps_mm);
    REQUIRE(plant.run_until([&](const mechsim_board_outputs&) { return plant.conversions > 0; }, 1000) > 0);
    plant.load_word = 0;
    REQUIRE(plant.tick("lift 0.002\n").fault_code == GANTRY_FAULT_OVERLOAD);
    // Held until the next conversion, a second later.
    for (int tick = 0; tick < 900; ++tick) {
        plant.tick();
    }
    REQUIRE(plant.conversions == 1);
    REQUIRE(plant.tick("lift 0.002\n").fault_code == GANTRY_FAULT_OVERLOAD);
    REQUIRE(plant.run_until([&](const mechsim_board_outputs&) { return plant.conversions > 1; }, 1000) > 0);
    plant.tick();
    REQUIRE(plant.tick("lift 0.002\n").fault_code == GANTRY_FAULT_NONE);
    REQUIRE(plant.run_until(ready_state, 100000) > 0);
}

TEST_CASE("load: an upward lift trips within one conversion period and a tick of the per-tick reading", "[FW-061][FW-019]")
{
    // The per-tick ADC reading it replaced tripped on the second tick over the limit: one tick after the step.
    const std::int64_t max_delay = ((MECHSIM_APP_TICK_HZ * 10 / 80) + 10) / 10;
    for (std::int64_t offset = 0; offset < 13; ++offset) {
        Plant plant(0, 0, 0);
        plant.conversion_hz = 80U;
        plant.home();
        plant.tick("lift 0.4\n");
        for (int tick = 0; tick < 1000; ++tick) {
            plant.tick();
        }
        const std::int64_t conversions = plant.conversions;
        REQUIRE(plant.run_until([&](const mechsim_board_outputs&) { return plant.conversions > conversions; }, 20) > 0);
        for (std::int64_t tick = 0; tick < offset; ++tick) {
            plant.tick();
        }
        plant.load_word = load_over;
        const std::int64_t old_trip = plant.ticks + 1;
        std::int64_t trip = -1;
        for (int tick = 0; tick < 100 && trip < 0; ++tick) {
            if (plant.tick().fault_code == GANTRY_FAULT_OVERLOAD) {
                trip = plant.ticks - 1;
            }
        }
        REQUIRE(trip >= old_trip);
        REQUIRE(trip - old_trip <= max_delay);
        REQUIRE(plant.run_until(ready_state, 100000) > 0);
    }
}
