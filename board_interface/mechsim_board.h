/* MechSim board interface: the only coupling between the simulator and firmware (invariant 8; FW-003, FW-009, FW-010).
 *
 * Native mode is polled (C3; CTL-004): the runtime fills one mechsim_board_inputs before each tick, calls
 * mechsim_app_tick, then reads mechsim_board_outputs. No interrupts. Levels are latched at the start of the tick;
 * counters carry the counts accumulated during the tick; byte buffers carry what arrived or must leave during one tick.
 * Sizes are fixed contract constants (docs/spec/fw.md, Open parameters), mirrored by the C++ shim.
 *
 * Outputs are per tick (ADR 0018): the runtime, and the target's main loop, zero-fill mechsim_board_outputs before
 * each tick, so every output field means "this tick" and a zero count or code is "nothing this tick". What persists
 * across ticks (bus transactions in flight, completed replies not yet delivered, each frame channel's selection and
 * unread conversion, the devices' register state) is held by the runtime or the peripheral, never read back from the
 * outputs.
 */
#ifndef MECHSIM_BOARD_H
#define MECHSIM_BOARD_H

#include <stddef.h>
#include <stdint.h>

#define MECHSIM_BOARD_INTERFACE_VERSION_MAJOR 3u
#define MECHSIM_BOARD_INTERFACE_VERSION_MINOR 0u
#define MECHSIM_BOARD_INTERFACE_VERSION \
    ((MECHSIM_BOARD_INTERFACE_VERSION_MAJOR * 65536u) + MECHSIM_BOARD_INTERFACE_VERSION_MINOR)

#define MECHSIM_DIGITAL_IN_COUNT 32u
#define MECHSIM_COUNTER_COUNT 8u
#define MECHSIM_ADC_COUNT 16u
#define MECHSIM_UART_RX_BYTES 64u
#define MECHSIM_UART_TX_BYTES 64u
#define MECHSIM_AXIS_COUNT 8u
#define MECHSIM_DIGITAL_OUT_COUNT 32u
#define MECHSIM_EVENT_LOG_COUNT 16u
#define MECHSIM_BUS_COUNT 4u
#define MECHSIM_BUS_TRANSACTION_COUNT 8u
#define MECHSIM_BUS_WRITE_BYTES 16u
#define MECHSIM_BUS_READ_BYTES 32u
#define MECHSIM_FRAME_COUNT 4u

/* Bus transaction status (ADR 0018). */
#define MECHSIM_BUS_OK 0u
/* The address or a written byte was not acknowledged; no read data. */
#define MECHSIM_BUS_NACK 1u
/* Bus stuck, timed out, or a bus index the design does not bind. */
#define MECHSIM_BUS_ERROR 2u
/* Used in the refused list only. */
#define MECHSIM_BUS_REFUSED 3u

#define MECHSIM_LEVEL_LOW 0u
#define MECHSIM_LEVEL_HIGH 1u

/* The build defines this from the design's control rate (C4); the simulator errors when it differs from the design. */
#ifndef MECHSIM_APP_TICK_HZ
#define MECHSIM_APP_TICK_HZ 1000u
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* One bus transaction's reply, delivered in the first tick that starts at or after the transaction's end. */
typedef struct mechsim_bus_reply {
    /* The request's tag, echoed. */
    uint16_t tag;
    /* Bus index, 0 to MECHSIM_BUS_COUNT - 1, as requested. */
    uint8_t bus;
    /* I2C 7-bit address or SPI chip-select index, as requested. */
    uint8_t device;
    /* MECHSIM_BUS_OK, MECHSIM_BUS_NACK or MECHSIM_BUS_ERROR. */
    uint8_t status;
    /* Number of valid bytes in read: the requested count when status is MECHSIM_BUS_OK, else 0. */
    uint8_t read_count;
    /* Bytes read, in bus order. */
    uint8_t read[MECHSIM_BUS_READ_BYTES];
} mechsim_bus_reply;

typedef struct mechsim_board_inputs {
    /* Level of each digital input pin, MECHSIM_LEVEL_LOW or MECHSIM_LEVEL_HIGH, latched at the start of the tick. */
    uint8_t digital_in[MECHSIM_DIGITAL_IN_COUNT];
    /* Signed counts accumulated on each counter channel during the tick just ended (CTL-004); 0 when idle. */
    int32_t counter_delta[MECHSIM_COUNTER_COUNT];
    /* Raw ADC code per channel in LSB, the latest conversion latched at the start of the tick. */
    uint16_t adc_sample[MECHSIM_ADC_COUNT];
    /* UART bytes received during the tick just ended, oldest first; only the first uart_rx_count are valid. */
    uint8_t uart_rx[MECHSIM_UART_RX_BYTES];
    /* Number of valid bytes in uart_rx, 0 to MECHSIM_UART_RX_BYTES. */
    uint16_t uart_rx_count;
    /* Bus replies delivered this tick, in completion order; only the first bus_reply_count are valid. */
    mechsim_bus_reply bus_reply[MECHSIM_BUS_TRANSACTION_COUNT];
    /* Number of valid entries in bus_reply, 0 to MECHSIM_BUS_TRANSACTION_COUNT. */
    uint8_t bus_reply_count;
    /* Tags of the previous tick's requests that were not accepted (MECHSIM_BUS_REFUSED), in request order. */
    uint16_t bus_refused_tag[MECHSIM_BUS_TRANSACTION_COUNT];
    /* Number of valid entries in bus_refused_tag, 0 to MECHSIM_BUS_TRANSACTION_COUNT. */
    uint8_t bus_refused_count;
    /* Data-ready level per frame channel, latched at the start of the tick: 1 while a conversion is unread. */
    uint8_t frame_ready[MECHSIM_FRAME_COUNT];
    /* The last word read per frame channel, 24-bit two's complement sign-extended, held. */
    int32_t frame_value[MECHSIM_FRAME_COUNT];
    /* 1 in the tick after a read delivered frame_value, else 0. */
    uint8_t frame_read_done[MECHSIM_FRAME_COUNT];
} mechsim_board_inputs;

typedef struct mechsim_board_event {
    /* Firmware-defined event code; meaningful only for entries below event_count. */
    uint8_t code;
    /* Firmware-defined argument of the event. */
    uint16_t arg;
} mechsim_board_event;

/* One bus transaction, released to the bus at the tick that issues it. */
typedef struct mechsim_bus_request {
    /* Bus index, 0 to MECHSIM_BUS_COUNT - 1. */
    uint8_t bus;
    /* I2C 7-bit address, or the SPI chip-select index. */
    uint8_t device;
    /* Bytes to write, 0 to MECHSIM_BUS_WRITE_BYTES. */
    uint8_t write_count;
    /* Bytes to read after the write, 0 to MECHSIM_BUS_READ_BYTES. */
    uint8_t read_count;
    /* Bytes to write, in bus order; only the first write_count are sent. */
    uint8_t write[MECHSIM_BUS_WRITE_BYTES];
    /* Firmware-defined tag, echoed in the reply or the refused list. */
    uint16_t tag;
} mechsim_bus_request;

typedef struct mechsim_board_outputs {
    /* Step pulses per axis to emit during the next tick; 0 for no motion. */
    uint32_t step_count[MECHSIM_AXIS_COUNT];
    /* Direction level per axis, held from the end of this tick until the next tick writes it. */
    uint8_t direction[MECHSIM_AXIS_COUNT];
    /* Driver enable level per axis, held from the end of this tick until the next tick writes it. */
    uint8_t enable[MECHSIM_AXIS_COUNT];
    /* Level of each digital output pin, held from the end of this tick until the next tick writes it. */
    uint8_t digital_out[MECHSIM_DIGITAL_OUT_COUNT];
    /* UART bytes to send after this tick, oldest first; only the first uart_tx_count are sent. */
    uint8_t uart_tx[MECHSIM_UART_TX_BYTES];
    /* Number of valid bytes in uart_tx, 0 to MECHSIM_UART_TX_BYTES. */
    uint16_t uart_tx_count;
    /* Firmware-defined controller state at the end of this tick, published each tick (CTL-018). */
    uint8_t state_code;
    /* Firmware-defined fault at the end of this tick, 0 for none, published each tick (CTL-018). */
    uint8_t fault_code;
    /* Events raised during this tick, oldest first (CTL-018). */
    mechsim_board_event event_log[MECHSIM_EVENT_LOG_COUNT];
    /* Number of valid entries in event_log, 0 to MECHSIM_EVENT_LOG_COUNT; starts at 0 every tick. */
    uint8_t event_count;
    /* This tick's bus requests, oldest first; only the first bus_request_count are issued. */
    mechsim_bus_request bus_request[MECHSIM_BUS_TRANSACTION_COUNT];
    /* Number of valid entries in bus_request, 0 to MECHSIM_BUS_TRANSACTION_COUNT. */
    uint8_t bus_request_count;
    /* Per frame channel: 0 no read this tick; 25, 26 or 27 read the channel's conversion now and select the next one
     * (25 channel A gain 128, 26 channel B gain 32, 27 channel A gain 64, the pulse counts of the part). */
    uint8_t frame_read[MECHSIM_FRAME_COUNT];
} mechsim_board_outputs;

/* Runtime-to-firmware contract of the target board layer (ADR 0019): the board layer defines both blocks under these
 * symbol names and the runtime reads them over the system bus; the application never touches them, and native mode
 * does not use them. */

#define MECHSIM_BOARD_BLOCK_LAYOUT_VERSION 1u
#define MECHSIM_BOARD_CONSTANT_MAGIC 0x4342534Du
#define MECHSIM_BOARD_DEBUG_MAGIC 0x4442534Du

/* Fault record kinds. */
#define MECHSIM_BOARD_FAULT_NONE 0u
#define MECHSIM_BOARD_FAULT_HARD 1u
#define MECHSIM_BOARD_FAULT_MEMMANAGE 2u
#define MECHSIM_BOARD_FAULT_BUS 3u
#define MECHSIM_BOARD_FAULT_USAGE 4u
#define MECHSIM_BOARD_FAULT_NMI 5u
#define MECHSIM_BOARD_FAULT_UNEXPECTED_IRQ 6u

/* Debug block board_flags bits. */
#define MECHSIM_BOARD_FLAG_TICK_OVER_BOUND 0x1u
#define MECHSIM_BOARD_FLAG_BURST_OVER_WINDOW 0x2u
#define MECHSIM_BOARD_FLAG_STEPS_CAPPED 0x4u
#define MECHSIM_BOARD_FLAG_PERIPHERAL_TIMEOUT 0x8u
#define MECHSIM_BOARD_FLAG_UART_OVERRUN 0x10u
/* Set by a target board layer when the firmware's outputs break a contract size ADR 0018 lists (bus_request_count
   above 8, a write or read count above its size, a frame_read other than 0, 25, 26 or 27, uart_tx_count above 64,
   event_count above 16); native mode ends the run on these (CTL-025), the emulated runtime on any board flag set. */
#define MECHSIM_BOARD_FLAG_CONTRACT_ERROR 0x20u

/* Board interface version and tick rate as built; read once at load. */
typedef struct mechsim_board_constant_block {
    uint32_t magic;
    uint32_t board_interface_version;
    uint32_t tick_hz;
    uint32_t layout_version;
} mechsim_board_constant_block;

/* Written by the board layer's fault handlers before they stop the core: the fault kind, the fault status registers
 * and the stacked exception frame's PC, LR and xPSR. */
typedef struct mechsim_board_fault_record {
    uint32_t kind;
    uint32_t cfsr;
    uint32_t hfsr;
    uint32_t mmfar;
    uint32_t bfar;
    uint32_t stacked_pc;
    uint32_t stacked_lr;
    uint32_t stacked_xpsr;
} mechsim_board_fault_record;

/* Read once per period: the board layer's tick counter and timing, the outputs that have no pin (state, fault,
 * events), the pulses emitted per axis and the fault record. Cycle counts are timer cycles since the expiry that
 * started the tick. */
typedef struct mechsim_board_debug_block {
    uint32_t magic;
    uint32_t tick_count;
    uint32_t skipped_ticks;
    uint32_t board_flags;
    uint32_t tick_cycles;
    uint32_t tick_cycles_max;
    uint32_t burst_end_cycles;
    uint8_t state_code;
    uint8_t fault_code;
    uint8_t event_count;
    uint8_t reserved;
    uint8_t event_code[MECHSIM_EVENT_LOG_COUNT];
    uint16_t event_arg[MECHSIM_EVENT_LOG_COUNT];
    uint32_t emitted_pulses[MECHSIM_AXIS_COUNT];
    mechsim_board_fault_record fault;
} mechsim_board_debug_block;

extern const mechsim_board_constant_block mechsim_board_constants;
extern volatile mechsim_board_debug_block mechsim_board_debug;

#ifdef __cplusplus
#define MECHSIM_BOARD_STATIC_ASSERT(condition, message) static_assert(condition, message)
#else
#define MECHSIM_BOARD_STATIC_ASSERT(condition, message) _Static_assert(condition, message)
#endif

MECHSIM_BOARD_STATIC_ASSERT(sizeof(mechsim_board_constant_block) == 16u, "constant block layout");
MECHSIM_BOARD_STATIC_ASSERT(sizeof(mechsim_board_fault_record) == 32u, "fault record layout");
MECHSIM_BOARD_STATIC_ASSERT(offsetof(mechsim_board_debug_block, event_code) == 32u, "debug block layout");
MECHSIM_BOARD_STATIC_ASSERT(offsetof(mechsim_board_debug_block, event_arg) == 48u, "debug block layout");
MECHSIM_BOARD_STATIC_ASSERT(offsetof(mechsim_board_debug_block, emitted_pulses) == 80u, "debug block layout");
MECHSIM_BOARD_STATIC_ASSERT(offsetof(mechsim_board_debug_block, fault) == 112u, "debug block layout");
MECHSIM_BOARD_STATIC_ASSERT(sizeof(mechsim_board_debug_block) == 144u, "debug block layout");

/* Called once after each reset, before the first tick. */
void mechsim_app_init(void);

/* Called once per control tick at mechsim_app_tick_hz(). Both pointers are non-null; outputs are zero-filled on entry
 * (per-tick outputs, ADR 0018), so a field the firmware does not write reads 0 this tick. */
void mechsim_app_tick(const mechsim_board_inputs *inputs, mechsim_board_outputs *outputs);

/* MECHSIM_APP_TICK_HZ as built, in hertz; the simulator reads it once at load and checks it against the design. */
uint32_t mechsim_app_tick_hz(void);

/* MECHSIM_BOARD_INTERFACE_VERSION of the header the application was compiled against; the simulator reads it once at
 * load and rejects a library built against another version. */
uint32_t mechsim_app_board_interface_version(void);

#ifdef __cplusplus
}
#endif

#endif
