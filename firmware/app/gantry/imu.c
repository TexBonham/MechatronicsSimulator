/* Gantry IMU driver (FW-060), pipelined as ADR 0018 "Latency" describes: each tick issues the next burst read and
 * converts the reply the previous tick's read brought.
 */
#include "mechsim_board.h"
#include "gantry_config.h"
#include "imu.h"

#if (GANTRY_IMU_BUS < 0) || (GANTRY_IMU_BUS >= MECHSIM_BUS_COUNT)
#error "GANTRY_IMU_BUS is not a bus index"
#endif
#if (GANTRY_IMU_ADDRESS < 0) || (GANTRY_IMU_ADDRESS > 127)
#error "GANTRY_IMU_ADDRESS is not a 7-bit I2C address"
#endif
#if GANTRY_IMU_FAULT_REPLIES < 1
#error "GANTRY_IMU_FAULT_REPLIES must be at least 1"
#endif
#if (GANTRY_IMU_GYRO_SCALE_DEN < 1) || (GANTRY_IMU_ACCEL_SCALE_DEN < 1)
#error "IMU scale denominators must be positive"
#endif

#define IMU_BURST_BYTES 12u

/* A refused transaction carries no reply, so its settle reads no bytes; this stands in for them. */
static const uint8_t g_no_reply_bytes[MECHSIM_BUS_READ_BYTES] = {0u};

static int32_t word_at(const uint8_t *bytes, uint32_t index)
{
    int32_t value = (int32_t)((uint32_t)bytes[index] | ((uint32_t)bytes[index + 1u] << 8u));
    if (value >= 32768) {
        value = value - 65536;
    }
    return value;
}

static int32_t scaled(int32_t raw, int64_t numerator, int64_t denominator)
{
    return (int32_t)(((int64_t)raw * numerator) / denominator);
}

static void add_event(gantry_imu_events *events, uint8_t code, uint16_t arg)
{
    if (events->count < GANTRY_IMU_MAX_EVENTS) {
        events->code[events->count] = code;
        events->arg[events->count] = arg;
        events->count = (uint8_t)(events->count + 1u);
    }
}

static void clear_values(gantry_imu *imu)
{
    uint32_t axis;
    for (axis = 0u; axis < GANTRY_IMU_AXES; axis = axis + 1u) {
        imu->gyro_urad_s[axis] = 0;
        imu->accel_um_s2[axis] = 0;
    }
    imu->valid = 0u;
}

static void reconfigure(gantry_imu *imu)
{
    clear_values(imu);
    imu->sampled = 0u;
    imu->configure = 1u;
}

static void succeed(gantry_imu *imu, gantry_imu_events *events)
{
    imu->failures = 0u;
    if (imu->faulted != 0u) {
        /* The failures may have been the device's power loss, which returns its registers to power-down. */
        imu->faulted = 0u;
        reconfigure(imu);
        add_event(events, GANTRY_EVENT_IMU_RECOVERED, 0u);
    }
}

static void fail(gantry_imu *imu, gantry_imu_events *events, uint8_t status)
{
    if (imu->failures < (uint32_t)GANTRY_IMU_FAULT_REPLIES) {
        imu->failures = imu->failures + 1u;
    }
    if ((imu->faulted == 0u) && (imu->failures >= (uint32_t)GANTRY_IMU_FAULT_REPLIES)) {
        imu->faulted = 1u;
        clear_values(imu);
        imu->sampled = 0u;
        add_event(events, GANTRY_EVENT_IMU_FAULT, (uint16_t)status);
    }
}

static void store_burst(gantry_imu *imu, const uint8_t *bytes)
{
    uint32_t axis;
    for (axis = 0u; axis < GANTRY_IMU_AXES; axis = axis + 1u) {
        imu->gyro_urad_s[axis] = scaled(word_at(bytes, 2u * axis), (int64_t)GANTRY_IMU_GYRO_SCALE_NUM,
            (int64_t)GANTRY_IMU_GYRO_SCALE_DEN);
        imu->accel_um_s2[axis] = scaled(word_at(bytes, 6u + (2u * axis)), (int64_t)GANTRY_IMU_ACCEL_SCALE_NUM,
            (int64_t)GANTRY_IMU_ACCEL_SCALE_DEN);
    }
    imu->valid = 1u;
}

static uint8_t burst_is_zero(const uint8_t *bytes)
{
    uint32_t index;
    for (index = 0u; index < IMU_BURST_BYTES; index = index + 1u) {
        if (bytes[index] != 0u) {
            return 0u;
        }
    }
    return 1u;
}

/* A configured accelerometer reads gravity (about 8200 LSB at 4 g), so twelve zero bytes are the reset values of a
 * device in power-down: before its first sample after a configuration they are no sample, after one the device has
 * lost its configuration (a power blip shorter than a fault) and is configured again. */
static void take_burst(gantry_imu *imu, const uint8_t *bytes)
{
    if ((imu->configure != 0u) || (imu->config_outstanding != 0u)) {
        clear_values(imu);
        return;
    }
    if (burst_is_zero(bytes) == 1u) {
        if (imu->sampled != 0u) {
            reconfigure(imu);
        } else {
            clear_values(imu);
        }
        return;
    }
    store_burst(imu, bytes);
    imu->sampled = 1u;
}

static void settle(gantry_imu *imu, gantry_imu_events *events, uint16_t tag, uint8_t status, const uint8_t *bytes)
{
    if (tag == GANTRY_IMU_TAG_READ) {
        imu->read_outstanding = 0u;
        if (status == MECHSIM_BUS_OK) {
            succeed(imu, events);
            take_burst(imu, bytes);
        } else {
            fail(imu, events, status);
        }
        return;
    }
    if (imu->config_outstanding > 0u) {
        imu->config_outstanding = (uint8_t)(imu->config_outstanding - 1u);
    }
    if (status == MECHSIM_BUS_OK) {
        succeed(imu, events);
    } else {
        imu->configure = 1u;
        clear_values(imu);
        fail(imu, events, status);
    }
}

static uint8_t is_imu_tag(uint16_t tag)
{
    if ((tag == GANTRY_IMU_TAG_CTRL3_C) || (tag == GANTRY_IMU_TAG_CTRL1_XL) || (tag == GANTRY_IMU_TAG_CTRL2_G)
        || (tag == GANTRY_IMU_TAG_READ)) {
        return 1u;
    }
    return 0u;
}

void gantry_imu_init(gantry_imu *imu)
{
    clear_values(imu);
    imu->faulted = 0u;
    imu->failures = 0u;
    imu->configure = 1u;
    imu->config_outstanding = 0u;
    imu->read_outstanding = 0u;
    imu->sampled = 0u;
}

gantry_imu_events gantry_imu_receive(gantry_imu *imu, const mechsim_board_inputs *inputs)
{
    gantry_imu_events events;
    uint32_t index;
    events.count = 0u;
    for (index = 0u; index < GANTRY_IMU_MAX_EVENTS; index = index + 1u) {
        events.code[index] = 0u;
        events.arg[index] = 0u;
    }
    for (index = 0u; (index < (uint32_t)inputs->bus_reply_count) && (index < MECHSIM_BUS_TRANSACTION_COUNT);
         index = index + 1u) {
        const mechsim_bus_reply *reply = &inputs->bus_reply[index];
        if ((reply->bus == (uint8_t)GANTRY_IMU_BUS) && (reply->device == (uint8_t)GANTRY_IMU_ADDRESS)
            && (is_imu_tag(reply->tag) == 1u)) {
            settle(imu, &events, reply->tag, reply->status, reply->read);
        }
    }
    for (index = 0u; (index < (uint32_t)inputs->bus_refused_count) && (index < MECHSIM_BUS_TRANSACTION_COUNT);
         index = index + 1u) {
        if (is_imu_tag(inputs->bus_refused_tag[index]) == 1u) {
            settle(imu, &events, inputs->bus_refused_tag[index], (uint8_t)MECHSIM_BUS_REFUSED, g_no_reply_bytes);
        }
    }
    return events;
}

static mechsim_bus_request *next_request(mechsim_board_outputs *outputs)
{
    mechsim_bus_request *request;
    uint32_t index;
    if (outputs->bus_request_count >= (uint8_t)MECHSIM_BUS_TRANSACTION_COUNT) {
        return (mechsim_bus_request *)0;
    }
    request = &outputs->bus_request[outputs->bus_request_count];
    request->bus = (uint8_t)GANTRY_IMU_BUS;
    request->device = (uint8_t)GANTRY_IMU_ADDRESS;
    request->write_count = 0u;
    request->read_count = 0u;
    for (index = 0u; index < MECHSIM_BUS_WRITE_BYTES; index = index + 1u) {
        request->write[index] = 0u;
    }
    request->tag = 0u;
    outputs->bus_request_count = (uint8_t)(outputs->bus_request_count + 1u);
    return request;
}

static uint8_t write_register(mechsim_board_outputs *outputs, uint16_t tag, uint8_t address, uint8_t value)
{
    mechsim_bus_request *request = next_request(outputs);
    if (request == (mechsim_bus_request *)0) {
        return 0u;
    }
    request->write_count = 2u;
    request->write[0] = address;
    request->write[1] = value;
    request->tag = tag;
    return 1u;
}

void gantry_imu_request(gantry_imu *imu, mechsim_board_outputs *outputs)
{
    if ((imu->configure != 0u) && (imu->config_outstanding == 0u)
        && (outputs->bus_request_count <= (uint8_t)(MECHSIM_BUS_TRANSACTION_COUNT - 3u))) {
        (void)write_register(outputs, GANTRY_IMU_TAG_CTRL3_C, GANTRY_IMU_REG_CTRL3_C, GANTRY_IMU_CTRL3_C);
        (void)write_register(outputs, GANTRY_IMU_TAG_CTRL1_XL, GANTRY_IMU_REG_CTRL1_XL, GANTRY_IMU_CTRL1_XL);
        (void)write_register(outputs, GANTRY_IMU_TAG_CTRL2_G, GANTRY_IMU_REG_CTRL2_G, GANTRY_IMU_CTRL2_G);
        imu->configure = 0u;
        imu->config_outstanding = 3u;
    }
    if (imu->read_outstanding == 0u) {
        mechsim_bus_request *request = next_request(outputs);
        if (request != (mechsim_bus_request *)0) {
            request->write_count = 1u;
            request->write[0] = GANTRY_IMU_REG_BURST;
            request->read_count = (uint8_t)IMU_BURST_BYTES;
            request->tag = GANTRY_IMU_TAG_READ;
            imu->read_outstanding = 1u;
        }
    }
}
