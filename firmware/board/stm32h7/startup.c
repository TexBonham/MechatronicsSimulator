/* Reset, vector table and fault entry for the STM32 H7 board layer (ADR 0019 decisions 2 and 4). */
#include "board_blocks.h"
#include "stm32h753xx.h"

#define H7_VECTOR_COUNT 166u

extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;
extern uint32_t _estack;

void Reset_Handler(void);
void SysTick_Handler(void);
void NMI_Handler(void);
void HardFault_Handler(void);
void MemManage_Handler(void);
void BusFault_Handler(void);
void UsageFault_Handler(void);
void Unexpected_Handler(void);

typedef void (*mechsim_h7_vector)(void);

static volatile uint32_t board_ready;

/* Decision 2: SysTick starts before anything else, first expiry half a period after reset and one period after that,
 * so ticks fall at reset + T/2 + nT whatever init takes; expiries before init completes are counted and skipped. */
void Reset_Handler(void)
{
    SysTick->LOAD = MECHSIM_H7_FIRST_EXPIRY_CYCLES;
    SysTick->VAL = 0u;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
    SysTick->LOAD = MECHSIM_H7_PERIOD_CYCLES;

    /* Masked until RAM is set: a reset that keeps RAM must not carry a stale ready flag or count; an expiry in this
     * window stays pending and is counted as skipped once unmasked. */
    __disable_irq();
    SCB->CPACR = SCB->CPACR | (0xFu << 20u);
    __DSB();
    __ISB();
    uint32_t *source = &_sidata;
    for (uint32_t *target = &_sdata; target < &_edata; target++) {
        *target = *source;
        source++;
    }
    for (uint32_t *target = &_sbss; target < &_ebss; target++) {
        *target = 0u;
    }
    volatile uint8_t *debug = (volatile uint8_t *)&mechsim_board_debug;
    for (uint32_t index = 0u; index < sizeof(mechsim_board_debug); index++) {
        debug[index] = 0u;
    }
    mechsim_board_debug.magic = MECHSIM_BOARD_DEBUG_MAGIC;
    __enable_irq();

    mechsim_h7_board_init();
    mechsim_app_init();
    board_ready = 1u;
    for (;;) {
        __WFI();
    }
}

void SysTick_Handler(void)
{
    if (mechsim_h7_on_expiry(board_ready, &mechsim_board_debug) != 0u) {
        mechsim_h7_tick();
    }
}

/* Each entry passes the stacked frame (MSP or PSP by EXC_RETURN bit 2) and the fault kind to mechsim_h7_fault. */
__attribute__((naked)) void HardFault_Handler(void)
{
    __asm__ volatile("tst lr, #4\n ite eq\n mrseq r0, msp\n mrsne r0, psp\n movs r1, #1\n b mechsim_h7_fault\n");
}

__attribute__((naked)) void MemManage_Handler(void)
{
    __asm__ volatile("tst lr, #4\n ite eq\n mrseq r0, msp\n mrsne r0, psp\n movs r1, #2\n b mechsim_h7_fault\n");
}

__attribute__((naked)) void BusFault_Handler(void)
{
    __asm__ volatile("tst lr, #4\n ite eq\n mrseq r0, msp\n mrsne r0, psp\n movs r1, #3\n b mechsim_h7_fault\n");
}

__attribute__((naked)) void UsageFault_Handler(void)
{
    __asm__ volatile("tst lr, #4\n ite eq\n mrseq r0, msp\n mrsne r0, psp\n movs r1, #4\n b mechsim_h7_fault\n");
}

__attribute__((naked)) void NMI_Handler(void)
{
    __asm__ volatile("tst lr, #4\n ite eq\n mrseq r0, msp\n mrsne r0, psp\n movs r1, #5\n b mechsim_h7_fault\n");
}

__attribute__((naked)) void Unexpected_Handler(void)
{
    __asm__ volatile("tst lr, #4\n ite eq\n mrseq r0, msp\n mrsne r0, psp\n movs r1, #6\n b mechsim_h7_fault\n");
}

#define H7_UNEXPECTED_4 Unexpected_Handler, Unexpected_Handler, Unexpected_Handler, Unexpected_Handler
#define H7_UNEXPECTED_16 H7_UNEXPECTED_4, H7_UNEXPECTED_4, H7_UNEXPECTED_4, H7_UNEXPECTED_4

__attribute__((section(".isr_vector"), used)) const mechsim_h7_vector mechsim_h7_vectors[H7_VECTOR_COUNT] = {
    (mechsim_h7_vector)(uintptr_t)&_estack,
    Reset_Handler,
    NMI_Handler,
    HardFault_Handler,
    MemManage_Handler,
    BusFault_Handler,
    UsageFault_Handler,
    0,
    0,
    0,
    0,
    Unexpected_Handler,
    Unexpected_Handler,
    0,
    Unexpected_Handler,
    SysTick_Handler,
    H7_UNEXPECTED_16, H7_UNEXPECTED_16, H7_UNEXPECTED_16, H7_UNEXPECTED_16, H7_UNEXPECTED_16,
    H7_UNEXPECTED_16, H7_UNEXPECTED_16, H7_UNEXPECTED_16, H7_UNEXPECTED_16, H7_UNEXPECTED_4,
    Unexpected_Handler, Unexpected_Handler,
};
