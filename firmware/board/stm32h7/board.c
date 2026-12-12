/* STM32 H7 board layer for emulated mode on Renode's reference platform (ADR 0019; pin assignment in
 * chips/stm32h7/README.md). Vendor headers stay in this folder (invariant 8, C5). No RTC or backup domain use. */
#include "board_blocks.h"
#include "stm32h753xx.h"

#define H7_DIGITAL_IN_PINS 16u
#define H7_DIGITAL_OUT_PINS 16u
#define H7_ENCODERS 4u
#define H7_ADC_CHANNELS 4u
#define H7_ADC_FIRST_CHANNEL 10u
#define H7_POLL_LIMIT 1000u
#define H7_REGULATOR_WAIT 2000u
#define H7_USART_BRR 556u

#define H7_MODE_INPUT 0u
#define H7_MODE_OUTPUT 1u
#define H7_MODE_ALTERNATE 2u

__attribute__((section(".mechsim_constants"), used)) const mechsim_board_constant_block mechsim_board_constants = {
    MECHSIM_BOARD_CONSTANT_MAGIC,
    MECHSIM_BOARD_INTERFACE_VERSION,
    MECHSIM_APP_TICK_HZ,
    MECHSIM_BOARD_BLOCK_LAYOUT_VERSION,
};

__attribute__((section(".mechsim_debug"), used)) volatile mechsim_board_debug_block mechsim_board_debug;

static mechsim_board_inputs board_inputs;
static mechsim_board_outputs board_outputs;
static uint16_t encoder_last[H7_ENCODERS];
static uint16_t adc_last[H7_ADC_CHANNELS];

static TIM_TypeDef *encoder_timer(uint32_t index)
{
    if (index == 0u) {
        return TIM2;
    }
    if (index == 1u) {
        return TIM3;
    }
    if (index == 2u) {
        return TIM4;
    }
    return TIM5;
}

static void gpio_mode(GPIO_TypeDef *port, uint32_t pin, uint32_t mode)
{
    uint32_t shift = pin * 2u;
    port->MODER = (port->MODER & ~(3u << shift)) | (mode << shift);
}

static void gpio_alternate(GPIO_TypeDef *port, uint32_t pin, uint32_t function)
{
    uint32_t index = pin / 8u;
    uint32_t shift = (pin % 8u) * 4u;
    port->AFR[index] = (port->AFR[index] & ~(0xFu << shift)) | (function << shift);
    gpio_mode(port, pin, H7_MODE_ALTERNATE);
}

static void flag(uint32_t bits)
{
    mechsim_board_debug.board_flags = mechsim_board_debug.board_flags | bits;
}

static uint32_t cycles_since_expiry(void)
{
    return MECHSIM_H7_PERIOD_CYCLES - SysTick->VAL;
}

static uint32_t wait_set(volatile uint32_t *reg, uint32_t mask)
{
    for (uint32_t polls = 0u; polls < H7_POLL_LIMIT; polls++) {
        if ((*reg & mask) != 0u) {
            return 1u;
        }
    }
    flag(MECHSIM_BOARD_FLAG_PERIPHERAL_TIMEOUT);
    return 0u;
}

static void init_clocks(void)
{
    RCC->AHB4ENR = RCC->AHB4ENR | RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIOCEN |
                   RCC_AHB4ENR_GPIOFEN | RCC_AHB4ENR_GPIOHEN | RCC_AHB4ENR_GPIOJEN | RCC_AHB4ENR_GPIOKEN;
    RCC->APB1LENR = RCC->APB1LENR | RCC_APB1LENR_TIM2EN | RCC_APB1LENR_TIM3EN | RCC_APB1LENR_TIM4EN |
                    RCC_APB1LENR_TIM5EN;
    RCC->APB2ENR = RCC->APB2ENR | RCC_APB2ENR_USART1EN;
    RCC->AHB1ENR = RCC->AHB1ENR | RCC_AHB1ENR_ADC12EN;
    (void)RCC->AHB1ENR;
}

static void init_pins(void)
{
    for (uint32_t pin = 0u; pin < H7_DIGITAL_IN_PINS; pin++) {
        gpio_mode(GPIOF, pin, H7_MODE_INPUT);
    }
    GPIOJ->BSRR = 0xFFFFu << 16u;
    for (uint32_t pin = 0u; pin < H7_DIGITAL_OUT_PINS; pin++) {
        gpio_mode(GPIOJ, pin, H7_MODE_OUTPUT);
    }
    GPIOK->BSRR = 0xFFu << 16u;
    for (uint32_t axis = 0u; axis < MECHSIM_AXIS_COUNT; axis++) {
        gpio_mode(GPIOK, axis, H7_MODE_OUTPUT);
    }
    gpio_alternate(GPIOA, 15u, 1u);
    gpio_alternate(GPIOB, 3u, 1u);
    gpio_alternate(GPIOA, 6u, 2u);
    gpio_alternate(GPIOA, 7u, 2u);
    gpio_alternate(GPIOB, 6u, 2u);
    gpio_alternate(GPIOB, 7u, 2u);
    gpio_alternate(GPIOH, 10u, 2u);
    gpio_alternate(GPIOH, 11u, 2u);
    gpio_alternate(GPIOA, 9u, 7u);
    gpio_alternate(GPIOA, 10u, 7u);
}

static void init_encoders(void)
{
    for (uint32_t index = 0u; index < H7_ENCODERS; index++) {
        TIM_TypeDef *timer = encoder_timer(index);
        timer->CR1 = 0u;
        timer->ARR = 0xFFFFu;
        /* IC1F and IC2F stay 0: the input filter is off, as edges arrive at one instant (ADR 0019 decision 3). */
        timer->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0;
        timer->CCER = 0u;
        timer->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;
        timer->CNT = 0u;
        timer->CR1 = TIM_CR1_CEN;
        encoder_last[index] = 0u;
    }
}

static void init_usart(void)
{
    USART1->CR1 = 0u;
    USART1->BRR = H7_USART_BRR;
    USART1->CR1 = USART_CR1_FIFOEN | USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

static void init_adc(void)
{
    ADC12_COMMON->CCR = ADC_CCR_CKMODE_0;
    ADC1->CR = 0u;
    ADC1->CR = ADC_CR_ADVREGEN;
    for (volatile uint32_t wait = 0u; wait < H7_REGULATOR_WAIT; wait++) {
    }
    ADC1->CFGR = 0u;
    ADC1->PCSEL = ((1u << H7_ADC_CHANNELS) - 1u) << H7_ADC_FIRST_CHANNEL;
    ADC1->ISR = ADC_ISR_ADRDY;
    ADC1->CR = ADC_CR_ADVREGEN | ADC_CR_ADEN;
    (void)wait_set(&ADC1->ISR, ADC_ISR_ADRDY);
    for (uint32_t channel = 0u; channel < H7_ADC_CHANNELS; channel++) {
        adc_last[channel] = 0u;
    }
}

void mechsim_h7_board_init(void)
{
    init_clocks();
    init_pins();
    init_encoders();
    init_usart();
    init_adc();
}

static void read_inputs(void)
{
    uint32_t levels = GPIOF->IDR;
    for (uint32_t pin = 0u; pin < MECHSIM_DIGITAL_IN_COUNT; pin++) {
        board_inputs.digital_in[pin] = MECHSIM_LEVEL_LOW;
        if (pin < H7_DIGITAL_IN_PINS && ((levels >> pin) & 1u) != 0u) {
            board_inputs.digital_in[pin] = MECHSIM_LEVEL_HIGH;
        }
    }
    for (uint32_t channel = 0u; channel < MECHSIM_COUNTER_COUNT; channel++) {
        board_inputs.counter_delta[channel] = 0;
    }
    for (uint32_t index = 0u; index < H7_ENCODERS; index++) {
        uint16_t now = (uint16_t)encoder_timer(index)->CNT;
        board_inputs.counter_delta[2u * index] = mechsim_h7_counter_delta(now, encoder_last[index]);
        encoder_last[index] = now;
    }
    for (uint32_t channel = 0u; channel < MECHSIM_ADC_COUNT; channel++) {
        board_inputs.adc_sample[channel] = 0u;
    }
    for (uint32_t channel = 0u; channel < H7_ADC_CHANNELS; channel++) {
        ADC1->SQR1 = (H7_ADC_FIRST_CHANNEL + channel) << ADC_SQR1_SQ1_Pos;
        ADC1->CR = ADC1->CR | ADC_CR_ADSTART;
        if (wait_set(&ADC1->ISR, ADC_ISR_EOC) != 0u) {
            adc_last[channel] = (uint16_t)ADC1->DR;
        }
        board_inputs.adc_sample[channel] = adc_last[channel];
    }
    uint16_t count = 0u;
    while (count < MECHSIM_UART_RX_BYTES && (USART1->ISR & USART_ISR_RXNE_RXFNE) != 0u) {
        board_inputs.uart_rx[count] = (uint8_t)USART1->RDR;
        count++;
    }
    if ((USART1->ISR & USART_ISR_ORE) != 0u) {
        USART1->ICR = USART_ICR_ORECF;
        flag(MECHSIM_BOARD_FLAG_PERIPHERAL_TIMEOUT);
    }
    board_inputs.uart_rx_count = count;
}

static void write_levels(void)
{
    uint32_t set = 0u;
    uint32_t reset = 0u;
    for (uint32_t pin = 0u; pin < H7_DIGITAL_OUT_PINS; pin++) {
        if (board_outputs.digital_out[pin] != MECHSIM_LEVEL_LOW) {
            set |= 1u << pin;
        } else {
            reset |= 1u << pin;
        }
    }
    GPIOJ->BSRR = set | (reset << 16u);
}

static void transmit(void)
{
    uint32_t count = board_outputs.uart_tx_count;
    if (count > MECHSIM_UART_TX_BYTES) {
        count = MECHSIM_UART_TX_BYTES;
    }
    for (uint32_t index = 0u; index < count; index++) {
        if (wait_set(&USART1->ISR, USART_ISR_TXE_TXFNF) == 0u) {
            return;
        }
        USART1->TDR = board_outputs.uart_tx[index];
    }
}

/* Decision 2's burst: after the application tick, direction levels already written by write_levels, one axis after
 * another, never spread over the period. At T = 1 ms (64000 SysTick cycles at 64 MHz) with q and e each at most T/10
 * (6400 cycles), the burst must end by T/2 - 2q = 300 us (19200 cycles) after the expiry and W = T/2 - 2q - e is at
 * least 200 us (12800 cycles). Two stores per pulse run far above the 40 kHz (8 pulses in 200 us) the gantry needs. */
static void emit_steps(void)
{
    uint8_t capped = 0u;
    for (uint32_t axis = 0u; axis < MECHSIM_AXIS_COUNT; axis++) {
        uint32_t pulses = mechsim_h7_pulses_for(board_outputs.step_count[axis], &capped);
        uint32_t line = 1u << axis;
        for (uint32_t pulse = 0u; pulse < pulses; pulse++) {
            GPIOK->BSRR = line;
            GPIOK->BSRR = line << 16u;
        }
        mechsim_board_debug.emitted_pulses[axis] = pulses;
    }
    if (capped != 0u) {
        flag(MECHSIM_BOARD_FLAG_STEPS_CAPPED);
    }
}

static void publish(uint32_t tick_cycles, uint32_t burst_end)
{
    mechsim_board_debug.state_code = board_outputs.state_code;
    mechsim_board_debug.fault_code = board_outputs.fault_code;
    uint8_t events = board_outputs.event_count;
    if (events > MECHSIM_EVENT_LOG_COUNT) {
        events = (uint8_t)MECHSIM_EVENT_LOG_COUNT;
    }
    for (uint32_t index = 0u; index < MECHSIM_EVENT_LOG_COUNT; index++) {
        mechsim_board_debug.event_code[index] = 0u;
        mechsim_board_debug.event_arg[index] = 0u;
        if (index < events) {
            mechsim_board_debug.event_code[index] = board_outputs.event_log[index].code;
            mechsim_board_debug.event_arg[index] = board_outputs.event_log[index].arg;
        }
    }
    mechsim_board_debug.event_count = events;
    mechsim_board_debug.tick_cycles = tick_cycles;
    if (tick_cycles > mechsim_board_debug.tick_cycles_max) {
        mechsim_board_debug.tick_cycles_max = tick_cycles;
    }
    if (tick_cycles > MECHSIM_H7_PERIOD_CYCLES / MECHSIM_H7_BOUND_DIVISOR) {
        flag(MECHSIM_BOARD_FLAG_TICK_OVER_BOUND);
    }
    mechsim_board_debug.burst_end_cycles = burst_end;
    if (burst_end > mechsim_h7_burst_deadline(MECHSIM_H7_PERIOD_CYCLES,
                                              MECHSIM_H7_PERIOD_CYCLES / MECHSIM_H7_BOUND_DIVISOR)) {
        flag(MECHSIM_BOARD_FLAG_BURST_OVER_WINDOW);
    }
    mechsim_board_debug.tick_count = mechsim_board_debug.tick_count + 1u;
}

void mechsim_h7_tick(void)
{
    read_inputs();
    mechsim_h7_zero_outputs(&board_outputs);
    mechsim_app_tick(&board_inputs, &board_outputs);
    uint32_t tick_cycles = cycles_since_expiry();
    write_levels();
    transmit();
    emit_steps();
    publish(tick_cycles, cycles_since_expiry());
}

void mechsim_h7_fault(const uint32_t *frame, uint32_t kind)
{
    __disable_irq();
    mechsim_board_debug.fault.cfsr = SCB->CFSR;
    mechsim_board_debug.fault.hfsr = SCB->HFSR;
    mechsim_board_debug.fault.mmfar = SCB->MMFAR;
    mechsim_board_debug.fault.bfar = SCB->BFAR;
    if (frame != (const uint32_t *)0) {
        mechsim_board_debug.fault.stacked_lr = frame[5];
        mechsim_board_debug.fault.stacked_pc = frame[6];
        mechsim_board_debug.fault.stacked_xpsr = frame[7];
    }
    mechsim_board_debug.fault.kind = kind;
    for (;;) {
        __WFI();
    }
}
