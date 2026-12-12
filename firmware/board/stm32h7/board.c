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

#define H7_I2C_SCL_PIN 8u
#define H7_I2C_SDA_PIN 9u
#define H7_I2C_ALTERNATE 4u
#define H7_HX711_SCK_PIN 2u
#define H7_HX711_DOUT_PIN 3u

/* Controller phases of the running transaction (FW-051). */
#define H7_I2C_IDLE 0u
#define H7_I2C_WRITE 1u
#define H7_I2C_READ 2u
#define H7_I2C_STOP 3u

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
static mechsim_h7_bus_queue bus_queue;
static mechsim_h7_frame_channel frame_channel;

static struct {
    uint32_t phase;
    uint32_t index;
    uint32_t active_cycles;
    uint32_t timeout_cycles;
    uint8_t status;
    uint8_t read[MECHSIM_BUS_READ_BYTES];
} i2c;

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

/* Busy-waits at least cycles SysTick cycles; a SysTick wrap (the tick ran past the next expiry) ends the wait. */
static void wait_cycles(uint32_t cycles)
{
    uint32_t start = cycles_since_expiry();
    for (;;) {
        uint32_t now = cycles_since_expiry();
        if (now < start || (now - start) >= cycles) {
            return;
        }
    }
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
                   RCC_AHB4ENR_GPIOEEN | RCC_AHB4ENR_GPIOFEN | RCC_AHB4ENR_GPIOHEN | RCC_AHB4ENR_GPIOJEN |
                   RCC_AHB4ENR_GPIOKEN;
    RCC->APB1LENR = RCC->APB1LENR | RCC_APB1LENR_TIM2EN | RCC_APB1LENR_TIM3EN | RCC_APB1LENR_TIM4EN |
                    RCC_APB1LENR_TIM5EN | RCC_APB1LENR_I2C1EN;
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
    GPIOB->OTYPER = GPIOB->OTYPER | (1u << H7_I2C_SCL_PIN) | (1u << H7_I2C_SDA_PIN);
    gpio_alternate(GPIOB, H7_I2C_SCL_PIN, H7_I2C_ALTERNATE);
    gpio_alternate(GPIOB, H7_I2C_SDA_PIN, H7_I2C_ALTERNATE);
    GPIOE->BSRR = (1u << H7_HX711_SCK_PIN) << 16u;
    gpio_mode(GPIOE, H7_HX711_SCK_PIN, H7_MODE_OUTPUT);
    gpio_mode(GPIOE, H7_HX711_DOUT_PIN, H7_MODE_INPUT);
}

static void init_encoders(void)
{
    for (uint32_t index = 0u; index < H7_ENCODERS; index++) {
        TIM_TypeDef *timer = encoder_timer(index);
        timer->CR1 = 0u;
        timer->ARR = MECHSIM_H7_ENCODER_RELOAD;
        /* IC1F and IC2F stay 0: the input filter is off, as edges arrive at one instant (ADR 0019 decision 3). */
        timer->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0;
        timer->CCER = 0u;
        timer->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;
        timer->CNT = MECHSIM_H7_ENCODER_START;
        timer->CR1 = TIM_CR1_CEN;
        encoder_last[index] = (uint16_t)MECHSIM_H7_ENCODER_START;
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

/* I2C1's kernel clock is rcc_pclk1, 64 MHz from HSI after reset; Fast-mode Plus also needs the pins' drive. */
static void init_i2c(void)
{
    I2C1->CR1 = 0u;
    if (MECHSIM_H7_I2C_HZ > 400000u) {
        RCC->APB4ENR = RCC->APB4ENR | RCC_APB4ENR_SYSCFGEN;
        SYSCFG->PMCR = SYSCFG->PMCR | SYSCFG_PMCR_I2C_PB8_FMP | SYSCFG_PMCR_I2C_PB9_FMP | SYSCFG_PMCR_I2C1_FMP;
    }
    I2C1->TIMINGR = mechsim_h7_i2c_timing(MECHSIM_H7_I2C_HZ);
    I2C1->CR1 = I2C_CR1_PE;
    i2c.phase = H7_I2C_IDLE;
    mechsim_h7_bus_reset(&bus_queue);
}

void mechsim_h7_board_init(void)
{
    init_clocks();
    init_pins();
    init_encoders();
    init_usart();
    init_adc();
    init_i2c();
    frame_channel.value = 0;
    frame_channel.ready = 0u;
    frame_channel.done = 0u;
}

static uint32_t dout_level(void)
{
    return (GPIOE->IDR >> H7_HX711_DOUT_PIN) & 1u;
}

static void read_inputs(void)
{
    mechsim_h7_zero_inputs(&board_inputs);
    mechsim_h7_bus_begin_tick(&bus_queue, &board_inputs);
    mechsim_h7_frame_begin_tick(&frame_channel, dout_level(), &board_inputs, MECHSIM_H7_FRAME_CHANNEL);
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
        flag(MECHSIM_BOARD_FLAG_UART_OVERRUN);
    }
    board_inputs.uart_rx_count = count;
}

/* digital_out[0..15] only; digital_out[16..31], direction[] and enable[] reach no pin (FW-035; direction and enable
 * come from digital_out channels, invariant 1 ruling of 2026-11-04). */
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

/* The T/2 - 2q deadline after the expiry with q = T/10 (FW-035): pin activity and bus traffic the runtime must see in
 * this period end by it. */
static uint32_t pin_deadline(void)
{
    return mechsim_h7_burst_deadline(MECHSIM_H7_PERIOD_CYCLES, MECHSIM_H7_PERIOD_CYCLES / MECHSIM_H7_BOUND_DIVISOR);
}

/* FW-052: the read clocks after the burst, PD_SCK high and low for MECHSIM_H7_HX711_HALF_CYCLES each and DOUT
 * sampled while high. 27 pulses take 27 * 128 = 3456 cycles (54 us) at 64 MHz, 27 percent of W's minimum of 200 us
 * (12800 cycles) at 1 kHz, so the burst and the read both fit W. Returns 1 when the read ended past the deadline. */
static uint32_t read_frame(void)
{
    uint32_t pulses = mechsim_h7_frame_request(&frame_channel, board_outputs.frame_read[MECHSIM_H7_FRAME_CHANNEL]);
    if (pulses == 0u || dout_level() != MECHSIM_LEVEL_LOW) {
        return 0u;
    }
    uint32_t line = 1u << H7_HX711_SCK_PIN;
    uint32_t word = 0u;
    for (uint32_t pulse = 0u; pulse < pulses; pulse++) {
        GPIOE->BSRR = line;
        wait_cycles(MECHSIM_H7_HX711_HALF_CYCLES);
        word = mechsim_h7_frame_accumulate(word, pulse, dout_level());
        GPIOE->BSRR = line << 16u;
        wait_cycles(MECHSIM_H7_HX711_HALF_CYCLES);
    }
    mechsim_h7_frame_store(&frame_channel, word);
    if (cycles_since_expiry() > pin_deadline()) {
        return 1u;
    }
    return 0u;
}

static uint32_t i2c_target(const mechsim_bus_request *request)
{
    return ((uint32_t)request->device << 1u) & I2C_CR2_SADD_Msk;
}

static void i2c_start_read(const mechsim_bus_request *request)
{
    I2C1->CR2 = i2c_target(request) | I2C_CR2_RD_WRN | ((uint32_t)request->read_count << I2C_CR2_NBYTES_Pos) |
                I2C_CR2_AUTOEND | I2C_CR2_START;
    i2c.phase = H7_I2C_READ;
    i2c.index = 0u;
}

/* FW-051: the register pointer and the data in one NBYTES chunk; a write alone ends with AUTOEND's STOP; with a read
 * the write ends with TC, then a repeated start and the read, which AUTOEND ends with a STOP; a read with no write
 * starts at the read. No device answers an address wider than 7 bits, so it is a NACK without bus traffic. */
static void i2c_begin(const mechsim_bus_request *request)
{
    i2c.active_cycles = 0u;
    i2c.timeout_cycles = mechsim_h7_i2c_timeout_cycles(request->write_count, request->read_count,
                                                       MECHSIM_H7_SYSTICK_HZ, MECHSIM_H7_I2C_HZ);
    i2c.status = (uint8_t)MECHSIM_BUS_OK;
    if (request->device > 0x7Fu) {
        mechsim_h7_bus_finish(&bus_queue, (uint8_t)MECHSIM_BUS_NACK, i2c.read);
        return;
    }
    if (request->write_count == 0u && request->read_count > 0u) {
        i2c_start_read(request);
        return;
    }
    uint32_t end = 0u;
    if (request->read_count == 0u) {
        end = I2C_CR2_AUTOEND;
    }
    I2C1->CR2 = i2c_target(request) | ((uint32_t)request->write_count << I2C_CR2_NBYTES_Pos) | end | I2C_CR2_START;
    i2c.phase = H7_I2C_WRITE;
    i2c.index = 0u;
}

/* A NACK on the address or a data byte makes the controller send STOP itself; the STOP phase then reports it. */
static void i2c_step(const mechsim_bus_request *request)
{
    uint32_t status = I2C1->ISR;
    if (i2c.phase != H7_I2C_STOP && (status & I2C_ISR_NACKF) != 0u) {
        i2c.phase = H7_I2C_STOP;
        return;
    }
    if (i2c.phase == H7_I2C_WRITE) {
        if (i2c.index < request->write_count) {
            if ((status & I2C_ISR_TXIS) != 0u) {
                I2C1->TXDR = request->write[i2c.index];
                i2c.index++;
            }
            return;
        }
        if (request->read_count == 0u) {
            i2c.phase = H7_I2C_STOP;
            return;
        }
        if ((status & I2C_ISR_TC) != 0u) {
            i2c_start_read(request);
        }
        return;
    }
    if (i2c.phase == H7_I2C_READ) {
        if ((status & I2C_ISR_RXNE) != 0u) {
            i2c.read[i2c.index] = (uint8_t)I2C1->RXDR;
            i2c.index++;
            if (i2c.index >= request->read_count) {
                i2c.phase = H7_I2C_STOP;
            }
        }
        return;
    }
    if ((status & I2C_ISR_STOPF) != 0u) {
        if ((status & I2C_ISR_NACKF) != 0u) {
            i2c.status = (uint8_t)MECHSIM_BUS_NACK;
        }
        I2C1->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF;
        I2C1->ISR = I2C_ISR_TXE;
        i2c.phase = H7_I2C_IDLE;
        mechsim_h7_bus_finish(&bus_queue, i2c.status, i2c.read);
    }
}

/* PE low for at least three APB clocks resets the controller's state machine and releases the lines (RM0433). The
 * firmware sees the timeout as ERROR and no board flag is set, as native mode answers a stuck bus (ADR 0018). */
static void i2c_abort(void)
{
    I2C1->CR1 = 0u;
    for (uint32_t read = 0u; read < 4u; read++) {
        (void)I2C1->CR1;
    }
    I2C1->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF;
    I2C1->CR1 = I2C_CR1_PE;
    i2c.phase = H7_I2C_IDLE;
    mechsim_h7_bus_finish(&bus_queue, (uint8_t)MECHSIM_BUS_ERROR, i2c.read);
}

/* FW-051: runs the accepted transactions one at a time until none waits or the T/2 - 2q deadline, so the target's
 * write log holds every write before the period ends; a transaction not done by then continues next tick. Only the
 * cycles spent here count towards its timeout, since the controller stretches SCL while it waits for this loop. */
static void service_bus(void)
{
    uint32_t deadline = pin_deadline();
    uint32_t mark = cycles_since_expiry();
    for (;;) {
        const mechsim_bus_request *request = mechsim_h7_bus_active(&bus_queue);
        if (request == (const mechsim_bus_request *)0 || mark >= deadline) {
            return;
        }
        if (i2c.phase == H7_I2C_IDLE) {
            i2c_begin(request);
            request = mechsim_h7_bus_active(&bus_queue);
        }
        if (i2c.phase != H7_I2C_IDLE) {
            i2c_step(request);
        }
        uint32_t now = cycles_since_expiry();
        if (now < mark) {
            now = mark;
        }
        i2c.active_cycles = i2c.active_cycles + (now - mark);
        mark = now;
        if (i2c.phase != H7_I2C_IDLE && i2c.active_cycles > i2c.timeout_cycles) {
            i2c_abort();
        }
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
    mechsim_board_debug.burst_end_cycles = burst_end;
    flag(mechsim_h7_tick_flags(MECHSIM_H7_PERIOD_CYCLES, tick_cycles, burst_end));
    mechsim_board_debug.tick_count = mechsim_board_debug.tick_count + 1u;
}

void mechsim_h7_tick(void)
{
    read_inputs();
    mechsim_h7_zero_outputs(&board_outputs);
    mechsim_app_tick(&board_inputs, &board_outputs);
    uint32_t tick_cycles = cycles_since_expiry();
    if (mechsim_h7_contract_error(&board_outputs) != 0u) {
        flag(MECHSIM_BOARD_FLAG_CONTRACT_ERROR);
    }
    write_levels();
    transmit();
    emit_steps();
    uint32_t burst_end = cycles_since_expiry();
    if (read_frame() != 0u) {
        flag(MECHSIM_BOARD_FLAG_BURST_OVER_WINDOW);
    }
    mechsim_h7_bus_accept(&bus_queue, &board_outputs, (uint8_t)MECHSIM_H7_I2C_BUS);
    service_bus();
    publish(tick_cycles, burst_end);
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
