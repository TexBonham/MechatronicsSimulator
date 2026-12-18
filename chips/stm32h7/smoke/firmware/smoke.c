#include <stdint.h>

#define REG32(address) (*(volatile uint32_t *)(address))

#define SYST_CTRL REG32(0xE000E010u)
#define SYST_LOAD REG32(0xE000E014u)
#define SYST_VAL REG32(0xE000E018u)
#define SCB_CPACR REG32(0xE000ED88u)

#define RCC_AHB4ENR REG32(0x580244E0u)
#define RCC_APB1LENR REG32(0x580244E8u)

#define GPIOE_MODER REG32(0x58021000u)
#define GPIOE_IDR REG32(0x58021010u)
#define GPIOE_BSRR REG32(0x58021018u)

#define I2C1_CR1 REG32(0x40005400u)
#define I2C1_CR2 REG32(0x40005404u)
#define I2C1_TIMINGR REG32(0x40005410u)
#define I2C1_ISR REG32(0x40005418u)
#define I2C1_ICR REG32(0x4000541Cu)
#define I2C1_RXDR REG32(0x40005424u)
#define I2C1_TXDR REG32(0x40005428u)

#define ISR_TXIS (1u << 1)
#define ISR_RXNE (1u << 2)
#define ISR_NACKF (1u << 4)
#define ISR_STOPF (1u << 5)
#define ISR_TC (1u << 6)
#define ISR_TCR (1u << 7)
#define CR2_RD_WRN (1u << 10)
#define CR2_START (1u << 13)
#define CR2_RELOAD (1u << 24)
#define CR2_AUTOEND (1u << 25)

/* Renode's SysTick counts RELOAD cycles per period (the H7 model's rcc_c_ck: HSI, 64 MHz after reset). */
#define SYSTICK_PERIOD 64000u
#define SYSTICK_HALF 32000u

#define DEVICE_A 0x68u
#define DEVICE_B 0x69u
#define CONTROL_REGISTER 0x6Bu
#define DATA_REGISTER 0x3Bu
#define DATA_LENGTH 14u
#define DEVICE_B_REGISTER 0x10u
#define CHUNKED_REGISTER 0x50u
#define CHUNKED_LENGTH 3u
#define LONG_REGISTER 0x20u
#define LONG_LENGTH 40u
#define STOCK_A 0x48u
#define STOCK_A_REGISTER 0x00u
#define STOCK_B 0x6Au
#define STOCK_B_REGISTER 0x0Fu
#define POLL_LIMIT 10000u

#define HX_SCK (1u << 2)
#define HX_DOUT (1u << 3)

typedef struct {
    uint32_t mode;
    uint32_t ticks;
    uint32_t i2c_status;
    uint32_t i2c_control_value;
    uint8_t i2c_data[16];
    uint32_t hx_status;
    int32_t hx_word;
    uint32_t hx_pulses;
    uint32_t hx_reads;
    uint32_t fault;
    uint32_t early_ticks;
    uint32_t i2c_more_status;
    uint8_t stock_data[4];
} smoke_mailbox;

enum {
    MODE_I2C = 1u,
    MODE_HX711 = 2u,
    I2C_A_WRITE = 1u,
    I2C_A_READ = 2u,
    I2C_B_NACK = 4u,
    I2C_B_ACK = 8u,
    I2C_TIMEOUT = 16u,
    MORE_CHUNKED = 1u,
    MORE_LONG = 2u,
    MORE_STOCK_A = 4u,
    MORE_STOCK_B = 8u,
    HX_READ = 1u,
    HX_NOT_READY = 2u
};

__attribute__((section(".mailbox"))) volatile smoke_mailbox smoke_box;

extern uint32_t smoke_data_start;
extern uint32_t smoke_data_end;
extern uint32_t smoke_data_load;
extern uint32_t smoke_bss_start;
extern uint32_t smoke_bss_end;
extern uint32_t smoke_stack_top;

static volatile uint32_t init_done;

static int32_t wait_flags(uint32_t flags)
{
    uint32_t polls = 0u;
    while ((I2C1_ISR & flags) == 0u) {
        polls++;
        if (polls > POLL_LIMIT) {
            return -1;
        }
    }
    return (int32_t)(I2C1_ISR & flags);
}

static void clear_stop(void)
{
    I2C1_ICR = ISR_STOPF | ISR_NACKF;
}

static uint32_t cr2_for(uint32_t address, uint32_t count, uint32_t extra)
{
    return ((address << 1u) & 0x3FEu) | (count << 16u) | extra | CR2_START;
}

/* Returns 1 when acknowledged and written, 0 on NACK, -1 on timeout. */
static int32_t i2c_write(uint32_t address, uint8_t reg, const uint8_t *bytes, uint32_t count)
{
    I2C1_CR2 = cr2_for(address, count + 1u, CR2_AUTOEND);
    int32_t seen = wait_flags(ISR_TXIS | ISR_NACKF);
    if (seen < 0) {
        return -1;
    }
    if (((uint32_t)seen & ISR_NACKF) != 0u) {
        clear_stop();
        return 0;
    }
    I2C1_TXDR = reg;
    for (uint32_t i = 0u; i < count; i++) {
        if (wait_flags(ISR_TXIS) < 0) {
            return -1;
        }
        I2C1_TXDR = bytes[i];
    }
    if (wait_flags(ISR_STOPF) < 0) {
        return -1;
    }
    clear_stop();
    return 1;
}

/* The register pointer in one NBYTES chunk (RELOAD), the data in the next. */
static int32_t i2c_write_chunked(uint32_t address, uint8_t reg, const uint8_t *bytes, uint32_t count)
{
    I2C1_CR2 = cr2_for(address, 1u, CR2_RELOAD);
    int32_t seen = wait_flags(ISR_TXIS | ISR_NACKF);
    if (seen < 0) {
        return -1;
    }
    if (((uint32_t)seen & ISR_NACKF) != 0u) {
        clear_stop();
        return 0;
    }
    I2C1_TXDR = reg;
    if (wait_flags(ISR_TCR) < 0) {
        return -1;
    }
    I2C1_CR2 = ((address << 1u) & 0x3FEu) | (count << 16u) | CR2_AUTOEND;
    for (uint32_t i = 0u; i < count; i++) {
        if (wait_flags(ISR_TXIS) < 0) {
            return -1;
        }
        I2C1_TXDR = bytes[i];
    }
    if (wait_flags(ISR_STOPF) < 0) {
        return -1;
    }
    clear_stop();
    return 1;
}

static uint32_t more_bit(int32_t result, uint32_t ok)
{
    if (result == 1) {
        return ok;
    }
    if (result < 0) {
        return I2C_TIMEOUT;
    }
    return 0u;
}

static int32_t i2c_read(uint32_t address, uint8_t reg, volatile uint8_t *bytes, uint32_t count)
{
    I2C1_CR2 = cr2_for(address, 1u, 0u);
    int32_t seen = wait_flags(ISR_TXIS | ISR_NACKF);
    if (seen < 0) {
        return -1;
    }
    if (((uint32_t)seen & ISR_NACKF) != 0u) {
        clear_stop();
        return 0;
    }
    I2C1_TXDR = reg;
    if (wait_flags(ISR_TC) < 0) {
        return -1;
    }
    I2C1_CR2 = cr2_for(address, count, CR2_RD_WRN | CR2_AUTOEND);
    for (uint32_t i = 0u; i < count; i++) {
        if (wait_flags(ISR_RXNE) < 0) {
            return -1;
        }
        bytes[i] = (uint8_t)I2C1_RXDR;
    }
    if (wait_flags(ISR_STOPF) < 0) {
        return -1;
    }
    clear_stop();
    return 1;
}

static void run_i2c(uint32_t ticks)
{
    uint32_t status = 0u;
    uint8_t value = (uint8_t)((ticks * 37u + 11u) & 0xFFu);
    smoke_box.i2c_control_value = value;
    int32_t result = i2c_write(DEVICE_A, CONTROL_REGISTER, &value, 1u);
    if (result == 1) {
        status |= I2C_A_WRITE;
    }
    if (result < 0) {
        status |= I2C_TIMEOUT;
    }
    result = i2c_read(DEVICE_A, DATA_REGISTER, smoke_box.i2c_data, DATA_LENGTH);
    if (result == 1) {
        status |= I2C_A_READ;
    }
    if (result < 0) {
        status |= I2C_TIMEOUT;
    }
    uint8_t other = (uint8_t)(value ^ 0x5Au);
    result = i2c_write(DEVICE_B, DEVICE_B_REGISTER, &other, 1u);
    if (result == 1) {
        status |= I2C_B_ACK;
    }
    if (result == 0) {
        status |= I2C_B_NACK;
    }
    if (result < 0) {
        status |= I2C_TIMEOUT;
    }
    smoke_box.i2c_status = status;

    uint32_t more = 0u;
    uint8_t chunked[CHUNKED_LENGTH] = {(uint8_t)(value ^ 0x33u), (uint8_t)(value + 1u), (uint8_t)(value + 2u)};
    more |= more_bit(i2c_write_chunked(DEVICE_A, CHUNKED_REGISTER, chunked, CHUNKED_LENGTH), MORE_CHUNKED);
    uint8_t long_data[LONG_LENGTH];
    for (uint32_t i = 0u; i < LONG_LENGTH; i++) {
        long_data[i] = (uint8_t)(value + i * 3u);
    }
    more |= more_bit(i2c_write(DEVICE_A, LONG_REGISTER, long_data, LONG_LENGTH), MORE_LONG);
    more |= more_bit(i2c_read(STOCK_A, STOCK_A_REGISTER, &smoke_box.stock_data[0], 2u), MORE_STOCK_A);
    more |= more_bit(i2c_read(STOCK_B, STOCK_B_REGISTER, &smoke_box.stock_data[2], 2u), MORE_STOCK_B);
    smoke_box.i2c_more_status = more;
}

static void run_hx711(void)
{
    uint32_t polls = 0u;
    while ((GPIOE_IDR & HX_DOUT) != 0u) {
        polls++;
        if (polls > 200u) {
            smoke_box.hx_status = HX_NOT_READY;
            smoke_box.hx_pulses = 0u;
            return;
        }
    }
    uint32_t pulses = 25u + (smoke_box.hx_reads % 3u);
    uint32_t word = 0u;
    for (uint32_t i = 0u; i < pulses; i++) {
        GPIOE_BSRR = HX_SCK;
        uint32_t bit = (GPIOE_IDR & HX_DOUT) >> 3u;
        GPIOE_BSRR = HX_SCK << 16u;
        if (i < 24u) {
            word = (word << 1u) | bit;
        }
    }
    if ((word & 0x800000u) != 0u) {
        word |= 0xFF000000u;
    }
    smoke_box.hx_word = (int32_t)word;
    smoke_box.hx_pulses = pulses;
    smoke_box.hx_reads = smoke_box.hx_reads + 1u;
    smoke_box.hx_status = HX_READ;
}

void smoke_systick(void)
{
    if (init_done == 0u) {
        smoke_box.early_ticks = smoke_box.early_ticks + 1u;
        return;
    }
    uint32_t ticks = smoke_box.ticks + 1u;
    smoke_box.ticks = ticks;
    if (smoke_box.mode == MODE_I2C) {
        run_i2c(ticks);
    }
    if (smoke_box.mode == MODE_HX711) {
        run_hx711();
    }
}

void smoke_fault(void)
{
    smoke_box.fault = 1u;
    for (;;) {
    }
}

void smoke_reset(void)
{
    SYST_LOAD = SYSTICK_HALF;
    SYST_VAL = 0u;
    SYST_CTRL = 7u;
    SYST_LOAD = SYSTICK_PERIOD;

    SCB_CPACR = SCB_CPACR | (0xFu << 20u);
    uint32_t *source = &smoke_data_load;
    for (uint32_t *target = &smoke_data_start; target < &smoke_data_end; target++) {
        *target = *source;
        source++;
    }
    for (uint32_t *target = &smoke_bss_start; target < &smoke_bss_end; target++) {
        *target = 0u;
    }

    RCC_AHB4ENR = RCC_AHB4ENR | (1u << 4u);
    RCC_APB1LENR = RCC_APB1LENR | (1u << 21u);
    GPIOE_MODER = (GPIOE_MODER & ~(0xFu << 4u)) | (1u << 4u);
    GPIOE_BSRR = HX_SCK << 16u;
    I2C1_TIMINGR = 0x10C0ECFFu;
    I2C1_CR1 = 1u;
    init_done = 1u;
    for (;;) {
        __asm__ volatile("wfi");
    }
}

typedef void (*smoke_vector)(void);

__attribute__((section(".isr_vector"), used)) const smoke_vector smoke_vectors[16] = {
    (smoke_vector)(uintptr_t)&smoke_stack_top, smoke_reset, smoke_fault, smoke_fault, smoke_fault, smoke_fault,
    smoke_fault, 0, 0, 0, 0, smoke_fault, smoke_fault, 0, smoke_fault, smoke_systick,
};
