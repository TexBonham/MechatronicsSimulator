// Test application for the native shim: every output field is a fixed function of one input field, so a round trip
// shows each field crossed the board interface unchanged (CTL-003). Bus replies come back as requests (tag, bus,
// device, the read bytes as the write bytes), refused tags as requests on bus 0xFF, and a frame read-done as a
// frame read of 26 on that channel, so the party's delivery rules show in the outputs (CTL-025, CTL-026). The stepper direction and enable arrays stay low:
// the shim derives them from digital_out (fw.md ruling). Compile definitions vary the version symbol and
// the declared tick rate.
#include <cstddef>
#include <cstdint>

#include "mechsim_board.h"

#ifndef MIRROR_VERSION_OFFSET
#define MIRROR_VERSION_OFFSET 0U
#endif
#ifndef MIRROR_TICK_HZ
#define MIRROR_TICK_HZ 1000U
#endif

namespace {

std::uint8_t ticks_since_init = 0;
std::uint8_t init_count = 0;

}  // namespace

extern "C" {

void mechsim_app_init() {
    ticks_since_init = 0;
    init_count = static_cast<std::uint8_t>(init_count + 1U);
}

void mechsim_app_tick(const mechsim_board_inputs* inputs, mechsim_board_outputs* outputs) {
    ticks_since_init = static_cast<std::uint8_t>(ticks_since_init + 1U);
    for (std::size_t axis = 0; axis < MECHSIM_AXIS_COUNT; ++axis) {
        outputs->step_count[axis] = static_cast<std::uint32_t>(inputs->counter_delta[axis]);
        outputs->direction[axis] = MECHSIM_LEVEL_LOW;
        outputs->enable[axis] = MECHSIM_LEVEL_LOW;
    }
    for (std::size_t pin = 0; pin < MECHSIM_DIGITAL_OUT_COUNT; ++pin) {
        outputs->digital_out[pin] = inputs->digital_in[MECHSIM_DIGITAL_IN_COUNT - 1U - pin];
    }
    for (std::size_t byte = 0; byte < MECHSIM_UART_TX_BYTES; ++byte) {
        outputs->uart_tx[byte] = static_cast<std::uint8_t>(inputs->uart_rx[byte] ^ 0xFFU);
    }
    outputs->uart_tx_count = inputs->uart_rx_count;
    for (std::size_t entry = 0; entry < MECHSIM_EVENT_LOG_COUNT; ++entry) {
        outputs->event_log[entry].code = static_cast<std::uint8_t>(entry + 1U);
        outputs->event_log[entry].arg = inputs->adc_sample[entry];
    }
    outputs->event_count = static_cast<std::uint8_t>(MECHSIM_EVENT_LOG_COUNT);
    outputs->state_code = ticks_since_init;
    outputs->fault_code = init_count;
    std::uint8_t issued = 0;
    for (std::size_t index = 0; index < inputs->bus_reply_count && issued < MECHSIM_BUS_TRANSACTION_COUNT; ++index) {
        const mechsim_bus_reply& reply = inputs->bus_reply[index];
        mechsim_bus_request& request = outputs->bus_request[issued];
        request.tag = reply.tag;
        request.bus = reply.bus;
        request.device = reply.device;
        request.write_count = reply.read_count;
        if (request.write_count > MECHSIM_BUS_WRITE_BYTES) {
            request.write_count = MECHSIM_BUS_WRITE_BYTES;
        }
        for (std::size_t byte = 0; byte < request.write_count; ++byte) {
            request.write[byte] = reply.read[byte];
        }
        issued = static_cast<std::uint8_t>(issued + 1U);
    }
    for (std::size_t index = 0; index < inputs->bus_refused_count && issued < MECHSIM_BUS_TRANSACTION_COUNT; ++index) {
        outputs->bus_request[issued].tag = inputs->bus_refused_tag[index];
        outputs->bus_request[issued].bus = 0xFFU;
        issued = static_cast<std::uint8_t>(issued + 1U);
    }
    outputs->bus_request_count = issued;
    for (std::size_t channel = 0; channel < MECHSIM_FRAME_COUNT; ++channel) {
        if (inputs->frame_read_done[channel] != 0U) {
            outputs->frame_read[channel] = 26U;
        }
    }
    // A full set of requests and every frame read code, so each output field's copy shows.
    if (inputs->adc_sample[MECHSIM_ADC_COUNT - 1U] == 0xFFF9U) {
        for (std::size_t index = 0; index < MECHSIM_BUS_TRANSACTION_COUNT; ++index) {
            mechsim_bus_request& request = outputs->bus_request[index];
            request.bus = static_cast<std::uint8_t>(index % MECHSIM_BUS_COUNT);
            request.device = static_cast<std::uint8_t>(0x60U + index);
            request.write_count = static_cast<std::uint8_t>(MECHSIM_BUS_WRITE_BYTES);
            request.read_count = static_cast<std::uint8_t>(MECHSIM_BUS_READ_BYTES);
            for (std::size_t byte = 0; byte < MECHSIM_BUS_WRITE_BYTES; ++byte) {
                request.write[byte] = static_cast<std::uint8_t>((index * 16U) + byte);
            }
            request.tag = static_cast<std::uint16_t>(1000U + index);
        }
        outputs->bus_request_count = static_cast<std::uint8_t>(MECHSIM_BUS_TRANSACTION_COUNT);
        outputs->frame_read[0] = 0U;
        outputs->frame_read[1] = 25U;
        outputs->frame_read[2] = 26U;
        outputs->frame_read[3] = 27U;
    }
    // Requests beyond the count stay as written; the shim must not copy them.
    if (inputs->adc_sample[MECHSIM_ADC_COUNT - 1U] == 0xFFF8U) {
        outputs->bus_request[7].tag = 77U;
        outputs->bus_request[7].write_count = 200U;
    }
    // Trigger values on the last ADC channel make the application break the output bounds (overflow tests).
    if (inputs->adc_sample[MECHSIM_ADC_COUNT - 1U] == 0xFFFFU) {
        outputs->uart_tx_count = static_cast<std::uint16_t>(MECHSIM_UART_TX_BYTES + 1U);
    }
    if (inputs->adc_sample[MECHSIM_ADC_COUNT - 1U] == 0xFFFEU) {
        outputs->event_count = static_cast<std::uint8_t>(MECHSIM_EVENT_LOG_COUNT + 1U);
    }
    if (inputs->adc_sample[MECHSIM_ADC_COUNT - 1U] == 0xFFFDU) {
        outputs->bus_request_count = static_cast<std::uint8_t>(MECHSIM_BUS_TRANSACTION_COUNT + 1U);
    }
    if (inputs->adc_sample[MECHSIM_ADC_COUNT - 1U] == 0xFFFCU) {
        outputs->bus_request_count = 2U;
        outputs->bus_request[1].write_count = static_cast<std::uint8_t>(MECHSIM_BUS_WRITE_BYTES + 1U);
    }
    if (inputs->adc_sample[MECHSIM_ADC_COUNT - 1U] == 0xFFFBU) {
        outputs->bus_request_count = 1U;
        outputs->bus_request[0].read_count = static_cast<std::uint8_t>(MECHSIM_BUS_READ_BYTES + 1U);
    }
    if (inputs->adc_sample[MECHSIM_ADC_COUNT - 1U] == 0xFFFAU) {
        outputs->frame_read[2] = 24U;
    }
}

uint32_t mechsim_app_tick_hz() {
    return MIRROR_TICK_HZ;
}

#ifndef MIRROR_NO_VERSION
uint32_t mechsim_app_board_interface_version() {
#ifdef MIRROR_VERSION_OVERRIDE
    return MIRROR_VERSION_OVERRIDE;
#else
    return MECHSIM_BOARD_INTERFACE_VERSION + MIRROR_VERSION_OFFSET;
#endif
}
#endif

}  // extern "C"
