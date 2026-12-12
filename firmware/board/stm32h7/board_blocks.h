/* STM32 H7 board layer for emulated mode on Renode's reference platform (ADR 0019): the block addresses, the tick
 * timing, the bus mailbox queue and the HX711 frame channel, portable C11 so the host tests check them (FW-034 to
 * FW-039, FW-050 to FW-052). The block layouts, symbol names, magics, flags and fault kinds are the board interface
 * header's (FW-040). The application never touches any of this.
 */
#ifndef MECHSIM_BOARD_STM32H7_BLOCKS_H
#define MECHSIM_BOARD_STM32H7_BLOCKS_H

#include <stddef.h>
#include <stdint.h>

#include "mechsim_board.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Kept by the linker script's ASSERTs and the CI nm checks (FW-037). */
#define MECHSIM_BOARD_CONSTANT_ADDRESS 0x08000400u
#define MECHSIM_BOARD_DEBUG_ADDRESS 0x20000000u

/* SysTick on the reference platform: rcc_c_ck from HSI after reset, 64 MHz (report-r1-feasibility.md). Renode's
 * SysTick counts RELOAD cycles per period where the silicon counts RELOAD + 1, so this layer, shaped for emulation
 * (ADR 0019 decision 2), loads the period itself. */
#define MECHSIM_H7_SYSTICK_HZ 64000000u
#define MECHSIM_H7_PERIOD_CYCLES (MECHSIM_H7_SYSTICK_HZ / MECHSIM_APP_TICK_HZ)
#define MECHSIM_H7_FIRST_EXPIRY_CYCLES (MECHSIM_H7_PERIOD_CYCLES / 2u)
#define MECHSIM_H7_BOUND_DIVISOR 10u
#define MECHSIM_H7_MAX_PULSES_PER_AXIS 64u

MECHSIM_BOARD_STATIC_ASSERT((MECHSIM_H7_SYSTICK_HZ % MECHSIM_APP_TICK_HZ) == 0u,
                            "the tick rate must divide the SysTick clock");
MECHSIM_BOARD_STATIC_ASSERT(MECHSIM_H7_PERIOD_CYCLES <= 0x1000000u, "SysTick reload is 24 bits");

/* The board interface bus index served by I2C1 and the frame channel served by PE2 and PE3; the design binds them
 * (DES-053) and the build may set them to match. Requests on any other bus index get MECHSIM_BUS_ERROR (ADR 0018). */
#ifndef MECHSIM_H7_I2C_BUS
#define MECHSIM_H7_I2C_BUS 0u
#endif
#ifndef MECHSIM_H7_FRAME_CHANNEL
#define MECHSIM_H7_FRAME_CHANNEL 0u
#endif
/* The I2C1 SCL clock, one of 100 kHz, 400 kHz or 1 MHz (the chip file's limit, Fast-mode Plus). */
#ifndef MECHSIM_H7_I2C_HZ
#define MECHSIM_H7_I2C_HZ 400000u
#endif

MECHSIM_BOARD_STATIC_ASSERT(MECHSIM_H7_I2C_BUS < MECHSIM_BUS_COUNT, "I2C bus index");
MECHSIM_BOARD_STATIC_ASSERT(MECHSIM_H7_FRAME_CHANNEL < MECHSIM_FRAME_COUNT, "frame channel");
MECHSIM_BOARD_STATIC_ASSERT(MECHSIM_H7_I2C_HZ == 100000u || MECHSIM_H7_I2C_HZ == 400000u ||
                                MECHSIM_H7_I2C_HZ == 1000000u,
                            "I2C clock: 100 kHz, 400 kHz or 1 MHz");
/* A write goes out as one NBYTES chunk; the overlay's I2C target logs a register pointer and 28 bytes per entry. */
MECHSIM_BOARD_STATIC_ASSERT(MECHSIM_BUS_WRITE_BYTES <= 29u, "a write fits one chunk of at most 29 bytes");
MECHSIM_BOARD_STATIC_ASSERT(MECHSIM_BUS_READ_BYTES <= 255u, "a read fits one NBYTES chunk");

/* HX711 PD_SCK high and low time, 1 us each at 64 MHz: above the part's 0.2 us minimum and far below the 50 us after
 * which a high PD_SCK powers the part down. */
#define MECHSIM_H7_HX711_HALF_CYCLES 64u
#define MECHSIM_H7_HX711_WORD_BITS 24u

/* The burst window W = T/2 - 2q - e (ADR 0019 decision 2), in the unit of its arguments; 0 when it closes. */
uint32_t mechsim_h7_step_window(uint32_t period, uint32_t quantum, uint32_t tick_time);

/* Latest burst end after the SysTick expiry that keeps the burst inside the period's last quantum boundary: the tick
 * starts up to T/2 + q after the period starts and the burst must end before T - q, so T/2 - 2q. */
uint32_t mechsim_h7_burst_deadline(uint32_t period, uint32_t quantum);

/* Board flags for one tick: MECHSIM_BOARD_FLAG_TICK_OVER_BOUND when the application tick took more than T/10 after the
 * expiry, MECHSIM_BOARD_FLAG_BURST_OVER_WINDOW when the burst ended after the T/2 - 2q deadline with q = T/10. */
uint32_t mechsim_h7_tick_flags(uint32_t period, uint32_t tick_time, uint32_t burst_end);

/* One SysTick expiry: returns 1 when the application tick runs (init complete), else counts it as skipped and
 * returns 0. */
uint32_t mechsim_h7_on_expiry(uint32_t ready, volatile mechsim_board_debug_block *debug);

/* Pulses to emit for one axis this tick, at most MECHSIM_H7_MAX_PULSES_PER_AXIS; sets *capped when it cut the request. */
uint32_t mechsim_h7_pulses_for(uint32_t requested, uint8_t *capped);

/* Clock, pins and peripherals (board.c); called by the reset handler after SysTick is started. */
void mechsim_h7_board_init(void);

/* The board layer's SysTick handler body: one application tick and its outputs (board.c). */
void mechsim_h7_tick(void);

/* Records a fault in the debug block and stops the core (board.c); frame is the stacked exception frame or null. */
void mechsim_h7_fault(const uint32_t *frame, uint32_t kind);

/* Every byte of the outputs to 0 before each tick (ADR 0018, outputs are per tick). */
void mechsim_h7_zero_outputs(mechsim_board_outputs *outputs);

/* Every byte of the inputs to 0 before the board layer fills them, so entries past a count read 0. */
void mechsim_h7_zero_inputs(mechsim_board_inputs *inputs);

/* 1 when the outputs break a contract size of ADR 0018 (MECHSIM_BOARD_FLAG_CONTRACT_ERROR): bus_request_count above
 * MECHSIM_BUS_TRANSACTION_COUNT; a write or read count above its size in one of the first min(count, 8) requests; a
 * frame_read other than 0, 25, 26 or 27, or a nonzero one on a channel other than MECHSIM_H7_FRAME_CHANNEL;
 * uart_tx_count above MECHSIM_UART_TX_BYTES; event_count above MECHSIM_EVENT_LOG_COUNT. Else 0. */
uint32_t mechsim_h7_contract_error(const mechsim_board_outputs *outputs);

/* Encoder timers start at mid-scale under ARR 0xFFFF (FW-039, round 7 ruling 22): Renode 1.17.1's timer throws when a
   count leaves [0, ARR], so the start leaves +-32767 counts either way; the layer reports per-tick deltas only. */
#define MECHSIM_H7_ENCODER_START 0x8000u
#define MECHSIM_H7_ENCODER_RELOAD 0xFFFFu

/* Signed count since the last read of a 16-bit encoder counter, across its wrap. */
int32_t mechsim_h7_counter_delta(uint16_t now, uint16_t last);

/* ===== Bus mailbox (FW-050, ADR 0018) ================================================================================
 * Accepted transactions wait in request order and run one at a time; each completed one waits, stamped with the tick
 * it completed in, until the first later tick, where it is delivered in completion order. Outstanding (waiting,
 * running, or completed and undelivered) never exceeds MECHSIM_BUS_TRANSACTION_COUNT. The tick stamp wraps; a
 * delivery compares it for inequality, so a transaction completed in tick 0xFFFFFFFF is delivered in tick 0. */

typedef struct mechsim_h7_bus_entry {
    mechsim_bus_request request;
    mechsim_bus_reply reply;
    uint32_t done_tick;
} mechsim_h7_bus_entry;

typedef struct mechsim_h7_bus_queue {
    mechsim_h7_bus_entry entry[MECHSIM_BUS_TRANSACTION_COUNT];
    /* Entry indices waiting or running, in request order; the first is the running one. */
    uint8_t pending[MECHSIM_BUS_TRANSACTION_COUNT];
    uint8_t pending_count;
    /* Entry indices completed and undelivered, in completion order. */
    uint8_t done[MECHSIM_BUS_TRANSACTION_COUNT];
    uint8_t done_count;
    uint16_t refused_tag[MECHSIM_BUS_TRANSACTION_COUNT];
    uint8_t refused_count;
    uint32_t tick;
} mechsim_h7_bus_queue;

/* Empty queue at tick 0: nothing waiting, running, undelivered or refused. */
void mechsim_h7_bus_reset(mechsim_h7_bus_queue *queue);

/* Starts the next tick: fills bus_reply with every transaction completed in an earlier tick, in completion order, and
 * bus_refused_tag with the previous tick's refusals, in request order; both leave the queue. */
void mechsim_h7_bus_begin_tick(mechsim_h7_bus_queue *queue, mechsim_board_inputs *inputs);

/* Takes this tick's requests in order while fewer than MECHSIM_BUS_TRANSACTION_COUNT are outstanding and refuses the
 * rest for the next tick's list. A request on a bus other than bus, or with a count above its size, completes at once
 * with MECHSIM_BUS_ERROR; the others wait for the controller. */
void mechsim_h7_bus_accept(mechsim_h7_bus_queue *queue, const mechsim_board_outputs *outputs, uint8_t bus);

/* The running transaction (the oldest accepted one not complete), or null when none waits. */
const mechsim_bus_request *mechsim_h7_bus_active(const mechsim_h7_bus_queue *queue);

/* Completes the running transaction in this tick: status, and on MECHSIM_BUS_OK its requested read bytes from read. */
void mechsim_h7_bus_finish(mechsim_h7_bus_queue *queue, uint8_t status, const uint8_t *read);

/* Transactions accepted and not yet delivered. */
uint32_t mechsim_h7_bus_outstanding(const mechsim_h7_bus_queue *queue);

/* ===== I2C wire (FW-051) =============================================================================================
 * ADR 0018's clock count of one transaction: 9 (1 + w) + 1, plus 9 (1 + r) + 1 when r > 0, plus 1 for the STOP. */
uint32_t mechsim_h7_i2c_clocks(uint32_t write_count, uint32_t read_count);

/* The timeout in SysTick cycles of controller service: twice the transaction's clock count at the SCL clock. */
uint32_t mechsim_h7_i2c_timeout_cycles(uint32_t write_count, uint32_t read_count, uint32_t systick_hz,
                                       uint32_t scl_hz);

/* I2C_TIMINGR for a 64 MHz kernel clock at 100 kHz, 400 kHz or 1 MHz; 0 for any other clock. */
uint32_t mechsim_h7_i2c_timing(uint32_t scl_hz);

/* ===== HX711 frame channel (FW-052, ADR 0018) ======================================================================== */

typedef struct mechsim_h7_frame_channel {
    /* The last word read, sign-extended; held. */
    int32_t value;
    /* DOUT low at the start of this tick. */
    uint8_t ready;
    /* A read was asked this tick: frame_read_done 1 in the next. */
    uint8_t done;
} mechsim_h7_frame_channel;

/* Latches the channel at the start of a tick from the DOUT level and writes frame_ready, frame_value and
 * frame_read_done for channel index; the read-done mark is consumed. */
void mechsim_h7_frame_begin_tick(mechsim_h7_frame_channel *frame, uint32_t dout_level, mechsim_board_inputs *inputs,
                                 uint32_t index);

/* PD_SCK pulses to clock for this tick's frame_read: 25, 26 or 27 when the channel was ready, 0 when it asked no read,
 * a value other than 25 to 27, or a read while not ready (then the last word is delivered again). Any of 25 to 27
 * marks the read done. */
uint32_t mechsim_h7_frame_request(mechsim_h7_frame_channel *frame, uint8_t frame_read);

/* The word after pulse number pulse (from 0) sampled DOUT at level: the first 24 pulses shift a bit in, MSB first. */
uint32_t mechsim_h7_frame_accumulate(uint32_t word, uint32_t pulse, uint32_t level);

/* A 24-bit two's complement word sign-extended to 32 bits; bits above 23 are ignored. */
int32_t mechsim_h7_frame_word(uint32_t raw);

/* Stores a clocked-out word as the channel's held value. */
void mechsim_h7_frame_store(mechsim_h7_frame_channel *frame, uint32_t raw);

#ifdef __cplusplus
}
#endif

#endif
