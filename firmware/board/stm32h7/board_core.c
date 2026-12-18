/* Portable part of the STM32 H7 board layer (ADR 0019 decision 2; ADR 0018 "Outputs are per tick", "Semantics per
 * tick", "Capacity invariant", "HX711 representation"); also built into the host tests (FW-034 to FW-039, FW-050 to
 * FW-052). */
#include "board_blocks.h"

uint32_t mechsim_h7_step_window(uint32_t period, uint32_t quantum, uint32_t tick_time)
{
    uint32_t used = (2u * quantum) + tick_time;
    uint32_t half = period / 2u;
    if (used >= half) {
        return 0u;
    }
    return half - used;
}

uint32_t mechsim_h7_burst_deadline(uint32_t period, uint32_t quantum)
{
    return mechsim_h7_step_window(period, quantum, 0u);
}

uint32_t mechsim_h7_tick_flags(uint32_t period, uint32_t tick_time, uint32_t burst_end)
{
    uint32_t bound = period / MECHSIM_H7_BOUND_DIVISOR;
    uint32_t flags = 0u;
    if (tick_time > bound) {
        flags |= MECHSIM_BOARD_FLAG_TICK_OVER_BOUND;
    }
    if (burst_end > mechsim_h7_burst_deadline(period, bound)) {
        flags |= MECHSIM_BOARD_FLAG_BURST_OVER_WINDOW;
    }
    return flags;
}

uint32_t mechsim_h7_on_expiry(uint32_t ready, volatile mechsim_board_debug_block *debug)
{
    if (ready == 0u) {
        debug->skipped_ticks = debug->skipped_ticks + 1u;
        return 0u;
    }
    return 1u;
}

uint32_t mechsim_h7_pulses_for(uint32_t requested, uint8_t *capped)
{
    if (requested > MECHSIM_H7_MAX_PULSES_PER_AXIS) {
        *capped = 1u;
        return MECHSIM_H7_MAX_PULSES_PER_AXIS;
    }
    return requested;
}

static void zero_bytes(void *target, size_t size)
{
    volatile uint8_t *bytes = (volatile uint8_t *)target;
    for (size_t index = 0u; index < size; index++) {
        bytes[index] = 0u;
    }
}

MECHSIM_BOARD_STATIC_ASSERT((sizeof(mechsim_board_inputs) % 4u) == 0u, "the inputs are zeroed a word at a time");
MECHSIM_BOARD_STATIC_ASSERT((sizeof(mechsim_board_outputs) % 4u) == 0u, "the outputs are zeroed a word at a time");
MECHSIM_BOARD_STATIC_ASSERT(_Alignof(mechsim_board_inputs) >= 4u, "the inputs are word aligned");
MECHSIM_BOARD_STATIC_ASSERT(_Alignof(mechsim_board_outputs) >= 4u, "the outputs are word aligned");

/* The two fills run in every tick's budget e = T/10 (FW-035), so a word at a time, and volatile keeps the loop from
 * becoming a C library call of unknown cost. Nothing in this file calls the fills, so the word stores are never inlined
 * beside the structs' field accesses (strict aliasing). */
static void zero_words(void *target, size_t size)
{
    volatile uint32_t *words = (volatile uint32_t *)target;
    for (size_t index = 0u; index < (size / 4u); index++) {
        words[index] = 0u;
    }
}

void mechsim_h7_zero_outputs(mechsim_board_outputs *outputs)
{
    zero_words(outputs, sizeof(*outputs));
}

void mechsim_h7_zero_inputs(mechsim_board_inputs *inputs)
{
    zero_words(inputs, sizeof(*inputs));
}

uint32_t mechsim_h7_contract_error(const mechsim_board_outputs *outputs)
{
    if (outputs->bus_request_count > MECHSIM_BUS_TRANSACTION_COUNT) {
        return 1u;
    }
    for (uint8_t index = 0u; index < outputs->bus_request_count; index++) {
        const mechsim_bus_request *request = &outputs->bus_request[index];
        if (request->write_count > MECHSIM_BUS_WRITE_BYTES || request->read_count > MECHSIM_BUS_READ_BYTES) {
            return 1u;
        }
    }
    for (uint32_t channel = 0u; channel < MECHSIM_FRAME_COUNT; channel++) {
        uint8_t pulses = outputs->frame_read[channel];
        if (pulses != 0u && (pulses < 25u || pulses > 27u)) {
            return 1u;
        }
        if (pulses != 0u && channel != MECHSIM_H7_FRAME_CHANNEL) {
            return 1u;
        }
    }
    if (outputs->uart_tx_count > MECHSIM_UART_TX_BYTES) {
        return 1u;
    }
    if (outputs->event_count > MECHSIM_EVENT_LOG_COUNT) {
        return 1u;
    }
    return 0u;
}

int32_t mechsim_h7_counter_delta(uint16_t now, uint16_t last)
{
    uint16_t difference = (uint16_t)(now - last);
    if (difference >= 0x8000u) {
        return (int32_t)difference - 0x10000;
    }
    return (int32_t)difference;
}

/* ===== Bus mailbox ================================================================================================ */

void mechsim_h7_bus_reset(mechsim_h7_bus_queue *queue)
{
    zero_bytes(queue, sizeof(*queue));
}

static uint8_t free_entry(const mechsim_h7_bus_queue *queue)
{
    for (uint8_t candidate = 0u; candidate < MECHSIM_BUS_TRANSACTION_COUNT; candidate++) {
        uint8_t used = 0u;
        for (uint8_t index = 0u; index < queue->pending_count; index++) {
            if (queue->pending[index] == candidate) {
                used = 1u;
            }
        }
        for (uint8_t index = 0u; index < queue->done_count; index++) {
            if (queue->done[index] == candidate) {
                used = 1u;
            }
        }
        if (used == 0u) {
            return candidate;
        }
    }
    return (uint8_t)MECHSIM_BUS_TRANSACTION_COUNT;
}

static void complete(mechsim_h7_bus_queue *queue, uint8_t slot, uint8_t status, const uint8_t *read)
{
    mechsim_h7_bus_entry *entry = &queue->entry[slot];
    zero_bytes(&entry->reply, sizeof(entry->reply));
    entry->reply.tag = entry->request.tag;
    entry->reply.bus = entry->request.bus;
    entry->reply.device = entry->request.device;
    entry->reply.status = status;
    if (status == MECHSIM_BUS_OK) {
        entry->reply.read_count = entry->request.read_count;
        for (uint8_t index = 0u; index < entry->request.read_count; index++) {
            entry->reply.read[index] = read[index];
        }
    }
    entry->done_tick = queue->tick;
    queue->done[queue->done_count] = slot;
    queue->done_count++;
}

void mechsim_h7_bus_begin_tick(mechsim_h7_bus_queue *queue, mechsim_board_inputs *inputs)
{
    queue->tick++;
    uint8_t kept = 0u;
    uint8_t delivered = 0u;
    for (uint8_t index = 0u; index < queue->done_count; index++) {
        uint8_t slot = queue->done[index];
        if (queue->entry[slot].done_tick != queue->tick) {
            inputs->bus_reply[delivered] = queue->entry[slot].reply;
            delivered++;
        } else {
            queue->done[kept] = slot;
            kept++;
        }
    }
    queue->done_count = kept;
    inputs->bus_reply_count = delivered;
    for (uint8_t index = 0u; index < queue->refused_count; index++) {
        inputs->bus_refused_tag[index] = queue->refused_tag[index];
    }
    inputs->bus_refused_count = queue->refused_count;
    queue->refused_count = 0u;
}

uint32_t mechsim_h7_bus_outstanding(const mechsim_h7_bus_queue *queue)
{
    return (uint32_t)queue->pending_count + (uint32_t)queue->done_count;
}

void mechsim_h7_bus_accept(mechsim_h7_bus_queue *queue, const mechsim_board_outputs *outputs, uint8_t bus)
{
    uint8_t count = outputs->bus_request_count;
    if (count > MECHSIM_BUS_TRANSACTION_COUNT) {
        count = (uint8_t)MECHSIM_BUS_TRANSACTION_COUNT;
    }
    for (uint8_t index = 0u; index < count; index++) {
        const mechsim_bus_request *request = &outputs->bus_request[index];
        if (mechsim_h7_bus_outstanding(queue) >= MECHSIM_BUS_TRANSACTION_COUNT) {
            queue->refused_tag[queue->refused_count] = request->tag;
            queue->refused_count++;
            continue;
        }
        uint8_t slot = free_entry(queue);
        queue->entry[slot].request = *request;
        if (request->bus != bus || request->write_count > MECHSIM_BUS_WRITE_BYTES ||
            request->read_count > MECHSIM_BUS_READ_BYTES) {
            complete(queue, slot, (uint8_t)MECHSIM_BUS_ERROR, (const uint8_t *)0);
            continue;
        }
        queue->pending[queue->pending_count] = slot;
        queue->pending_count++;
    }
}

const mechsim_bus_request *mechsim_h7_bus_active(const mechsim_h7_bus_queue *queue)
{
    if (queue->pending_count == 0u) {
        return (const mechsim_bus_request *)0;
    }
    return &queue->entry[queue->pending[0]].request;
}

void mechsim_h7_bus_finish(mechsim_h7_bus_queue *queue, uint8_t status, const uint8_t *read)
{
    if (queue->pending_count == 0u) {
        return;
    }
    uint8_t slot = queue->pending[0];
    for (uint8_t index = 1u; index < queue->pending_count; index++) {
        queue->pending[index - 1u] = queue->pending[index];
    }
    queue->pending_count--;
    complete(queue, slot, status, read);
}

/* ===== I2C wire =================================================================================================== */

uint32_t mechsim_h7_i2c_clocks(uint32_t write_count, uint32_t read_count)
{
    uint32_t clocks = (9u * (1u + write_count)) + 1u;
    if (read_count > 0u) {
        clocks += (9u * (1u + read_count)) + 1u;
    }
    return clocks + 1u;
}

uint32_t mechsim_h7_i2c_timeout_cycles(uint32_t write_count, uint32_t read_count, uint32_t systick_hz,
                                       uint32_t scl_hz)
{
    uint32_t cycles_per_clock = (systick_hz + scl_hz - 1u) / scl_hz;
    return 2u * mechsim_h7_i2c_clocks(write_count, read_count) * cycles_per_clock;
}

/* RM0433's I2C timing examples for a 16 MHz kernel clock (PRESC, SCLL, SCLH, SDADEL, SCLDEL), with PRESC raised so
 * the prescaled period is the same at 64 MHz: 100 kHz 3, 0x13, 0xF, 2, 4; 400 kHz 1, 0x9, 0x3, 2, 3; 1 MHz 0, 0x4,
 * 0x2, 0, 2. Renode does not model the fields; on silicon the SCL period also holds the synchronisation and rise
 * times, to be checked with ST's timing tool. */
uint32_t mechsim_h7_i2c_timing(uint32_t scl_hz)
{
    if (scl_hz == 100000u) {
        return 0xF0420F13u;
    }
    if (scl_hz == 400000u) {
        return 0x70320309u;
    }
    if (scl_hz == 1000000u) {
        return 0x30200204u;
    }
    return 0u;
}

/* ===== HX711 frame channel ======================================================================================== */

void mechsim_h7_frame_begin_tick(mechsim_h7_frame_channel *frame, uint32_t dout_level, mechsim_board_inputs *inputs,
                                 uint32_t index)
{
    frame->ready = 0u;
    if (dout_level == MECHSIM_LEVEL_LOW) {
        frame->ready = 1u;
    }
    inputs->frame_ready[index] = frame->ready;
    inputs->frame_value[index] = frame->value;
    inputs->frame_read_done[index] = frame->done;
    frame->done = 0u;
}

uint32_t mechsim_h7_frame_request(mechsim_h7_frame_channel *frame, uint8_t frame_read)
{
    if (frame_read < 25u || frame_read > 27u) {
        return 0u;
    }
    frame->done = 1u;
    if (frame->ready == 0u) {
        return 0u;
    }
    frame->ready = 0u;
    return frame_read;
}

uint32_t mechsim_h7_frame_accumulate(uint32_t word, uint32_t pulse, uint32_t level)
{
    if (pulse >= MECHSIM_H7_HX711_WORD_BITS) {
        return word;
    }
    return (word << 1u) | (level & 1u);
}

int32_t mechsim_h7_frame_word(uint32_t raw)
{
    uint32_t word = raw & 0xFFFFFFu;
    if ((word & 0x800000u) != 0u) {
        return (int32_t)word - 0x1000000;
    }
    return (int32_t)word;
}

void mechsim_h7_frame_store(mechsim_h7_frame_channel *frame, uint32_t raw)
{
    frame->value = mechsim_h7_frame_word(raw);
}
