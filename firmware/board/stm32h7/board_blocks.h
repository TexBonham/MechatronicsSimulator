/* STM32 H7 board layer for emulated mode on Renode's reference platform (ADR 0019): the runtime-to-firmware contract
 * blocks and the tick timing, portable C11 so the host tests check them (FW-034 to FW-038). The block layouts and
 * symbol names belong in board_interface/mechsim_board.h with the 3.0 header (ADR 0019 decision 5, brief K2); they
 * are defined here until then. The application never touches them.
 */
#ifndef MECHSIM_BOARD_STM32H7_BLOCKS_H
#define MECHSIM_BOARD_STM32H7_BLOCKS_H

#include <stddef.h>
#include <stdint.h>

#include "mechsim_board.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifdef __cplusplus
#define MECHSIM_H7_STATIC_ASSERT(condition, message) static_assert(condition, message)
#else
#define MECHSIM_H7_STATIC_ASSERT(condition, message) _Static_assert(condition, message)
#endif

#define MECHSIM_BOARD_BLOCK_LAYOUT_VERSION 1u
#define MECHSIM_BOARD_CONSTANT_MAGIC 0x4342534Du
#define MECHSIM_BOARD_DEBUG_MAGIC 0x4442534Du
#define MECHSIM_BOARD_CONSTANT_ADDRESS 0x08000400u
#define MECHSIM_BOARD_DEBUG_ADDRESS 0x20000000u

#define MECHSIM_BOARD_FAULT_NONE 0u
#define MECHSIM_BOARD_FAULT_HARD 1u
#define MECHSIM_BOARD_FAULT_MEMMANAGE 2u
#define MECHSIM_BOARD_FAULT_BUS 3u
#define MECHSIM_BOARD_FAULT_USAGE 4u
#define MECHSIM_BOARD_FAULT_NMI 5u
#define MECHSIM_BOARD_FAULT_UNEXPECTED_IRQ 6u

#define MECHSIM_BOARD_FLAG_TICK_OVER_BOUND 0x1u
#define MECHSIM_BOARD_FLAG_BURST_OVER_WINDOW 0x2u
#define MECHSIM_BOARD_FLAG_STEPS_CAPPED 0x4u
#define MECHSIM_BOARD_FLAG_PERIPHERAL_TIMEOUT 0x8u
#define MECHSIM_BOARD_FLAG_UART_OVERRUN 0x10u

/* Board interface version and tick rate as built; flash, read once at load (ADR 0019 decision 1, load checks). */
typedef struct mechsim_board_constant_block {
    uint32_t magic;
    uint32_t board_interface_version;
    uint32_t tick_hz;
    uint32_t layout_version;
} mechsim_board_constant_block;

/* Written by the fault handlers before they stop the core (ADR 0019 decision 4, firmware hard fault). */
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

/* Read by the runtime once per period (ADR 0019 decision 3, debug channel). Cycle counts are SysTick cycles since the
 * SysTick expiry that started the tick. */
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

MECHSIM_H7_STATIC_ASSERT(sizeof(mechsim_board_constant_block) == 16u, "constant block layout (FW-037)");
MECHSIM_H7_STATIC_ASSERT(sizeof(mechsim_board_fault_record) == 32u, "fault record layout (FW-038)");
MECHSIM_H7_STATIC_ASSERT(offsetof(mechsim_board_debug_block, event_code) == 32u, "debug block layout (FW-037)");
MECHSIM_H7_STATIC_ASSERT(offsetof(mechsim_board_debug_block, event_arg) == 48u, "debug block layout (FW-037)");
MECHSIM_H7_STATIC_ASSERT(offsetof(mechsim_board_debug_block, emitted_pulses) == 80u, "debug block layout (FW-037)");
MECHSIM_H7_STATIC_ASSERT(offsetof(mechsim_board_debug_block, fault) == 112u, "debug block layout (FW-037)");
MECHSIM_H7_STATIC_ASSERT(sizeof(mechsim_board_debug_block) == 144u, "debug block layout (FW-037)");

/* SysTick on the reference platform: rcc_c_ck from HSI after reset, 64 MHz (report-r1-feasibility.md). Renode's
 * SysTick counts RELOAD cycles per period where the silicon counts RELOAD + 1, so this layer, shaped for emulation
 * (ADR 0019 decision 2), loads the period itself. */
#define MECHSIM_H7_SYSTICK_HZ 64000000u
#define MECHSIM_H7_PERIOD_CYCLES (MECHSIM_H7_SYSTICK_HZ / MECHSIM_APP_TICK_HZ)
#define MECHSIM_H7_FIRST_EXPIRY_CYCLES (MECHSIM_H7_PERIOD_CYCLES / 2u)
#define MECHSIM_H7_BOUND_DIVISOR 10u
#define MECHSIM_H7_MAX_PULSES_PER_AXIS 64u

MECHSIM_H7_STATIC_ASSERT((MECHSIM_H7_SYSTICK_HZ % MECHSIM_APP_TICK_HZ) == 0u, "the tick rate must divide the SysTick clock");
MECHSIM_H7_STATIC_ASSERT(MECHSIM_H7_PERIOD_CYCLES <= 0x1000000u, "SysTick reload is 24 bits");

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

/* Signed count since the last read of a 16-bit encoder counter, across its wrap. */
int32_t mechsim_h7_counter_delta(uint16_t now, uint16_t last);

#ifdef __cplusplus
}
#endif

#endif
