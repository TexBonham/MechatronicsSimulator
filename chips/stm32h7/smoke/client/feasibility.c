/* Client side of the overlay feasibility check (ADR 0019 decision 0): drives the smoke firmware through the External
 * Control client, one run_for of 1 ms per period, and checks each period against the pass criteria. */
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "renode_api.h"

#define MAILBOX 0x20000000u
#define SYST_CVR 0xE000E018u
#define GPIOE_IDR 0x58021010u
#define I2C_TARGET 0x5F000000u
#define I2C_SLOT_STRIDE 0x200u
#define I2C_REGISTERS 0x100u
#define I2C_LOG 0x800u
#define I2C_LOG_ENTRIES 0x810u
#define I2C_LOG_ENTRY 0x20u
#define HX711 0x5F001000u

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
#define LOG_ENTRY_DATA 28u
#define STOCK_A 0x48u
#define STOCK_A_REGISTER 0x00u
#define STOCK_B 0x6Au
#define STOCK_B_REGISTER 0x0Fu
#define SYSTICK_PHASE 32000u
#define LOG_ENTRIES_READ 6u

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
} mailbox_t;

typedef struct {
    renode_t *renode;
    renode_bus_context_t *sysbus;
    renode_time_t period;
} session_t;

typedef struct {
    const char *name;
    uint32_t failures;
    int64_t first_failure;
} criterion_t;

static uint32_t rng_state = 0x2545F491u;

static uint32_t next_random(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    return rng_state;
}

static void check(renode_error_t *err, const char *what)
{
    if (err != NO_ERROR) {
        fprintf(stderr, "%s failed: %s\n", what, err->message);
        renode_free_error(err);
        exit(2);
    }
}

static void write_bytes(session_t *s, uint64_t address, const void *data, uint32_t count)
{
    check(renode_sysbus_write(s->sysbus, address, AW_BYTE, data, count), "sysbus write");
}

static void write_word(session_t *s, uint64_t address, uint32_t value)
{
    check(renode_sysbus_write(s->sysbus, address, AW_DOUBLE_WORD, &value, 1), "sysbus write");
}

static void read_bytes(session_t *s, uint64_t address, void *data, uint32_t count)
{
    check(renode_sysbus_read(s->sysbus, address, AW_BYTE, data, count), "sysbus read");
}

static void read_words(session_t *s, uint64_t address, uint32_t *data, uint32_t count)
{
    check(renode_sysbus_read(s->sysbus, address, AW_DOUBLE_WORD, data, count), "sysbus read");
}

static uint32_t read_systick(session_t *s)
{
    uint32_t value = 0;
    check(renode_sysbus_read(s->sysbus, SYST_CVR, AW_DOUBLE_WORD, &value, 1), "sysbus read");
    return value;
}

static uint32_t read_word(session_t *s, uint64_t address)
{
    uint32_t value = 0;
    check(renode_sysbus_read(s->sysbus, address, AW_DOUBLE_WORD, &value, 1), "sysbus read");
    return value;
}

static void expect(criterion_t *c, bool ok, uint32_t period)
{
    if (!ok) {
        if (c->failures == 0) {
            c->first_failure = period;
        }
        c->failures++;
    }
}

static double now_seconds(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

static bool entry_is(const uint8_t *entry, uint8_t address, uint8_t reg, const uint8_t *data, uint8_t length)
{
    return entry[0] == address && entry[1] == reg && entry[2] == length && memcmp(entry + 4, data, length) == 0;
}

static int report(criterion_t *criteria, size_t count, uint32_t periods, double wall, uint32_t cvr_min,
                  uint32_t cvr_max)
{
    int failed = 0;
    printf("periods %" PRIu32 " wall %.3f s\n", periods, wall);
    printf("systick CVR after run_for: min %" PRIu32 " max %" PRIu32 "\n", cvr_min, cvr_max);
    for (size_t i = 0; i < count; i++) {
        if (criteria[i].failures == 0) {
            printf("PASS %s\n", criteria[i].name);
        } else {
            printf("FAIL %s: %" PRIu32 " periods, first %" PRId64 "\n", criteria[i].name, criteria[i].failures,
                   criteria[i].first_failure);
            failed = 1;
        }
    }
    if (wall >= 60.0) {
        printf("FAIL wall time %.3f s not under 60 s\n", wall);
        failed = 1;
    } else {
        printf("PASS wall time under 60 s\n");
    }
    return failed;
}

static int run_i2c(session_t *s, uint32_t periods)
{
    criterion_t criteria[] = {
        {"one firmware tick per period", 0, -1},
        {"device A write and read acknowledged, no timeout", 0, -1},
        {"14 bytes equal the image written before run_for", 0, -1},
        {"control write in the log after the same run_for, device, register and byte exact", 0, -1},
        {"NACK-flagged device not acknowledged, firmware sees it; unflagged device acknowledged", 0, -1},
        {"log holds exactly the period's writes in order, no overflow", 0, -1},
        {"pointer and data in separate NBYTES chunks logged as one write", 0, -1},
        {"write of 40 data bytes logged as 28 + 12 at consecutive registers", 0, -1},
        {"slots at stock addresses 0x48 and 0x6A register and answer from the image", 0, -1},
        {"SysTick phase T/2 after every run_for (CVR 32000)", 0, -1},
    };
    uint8_t slot_a[2] = {DEVICE_A, 1u};
    write_bytes(s, I2C_TARGET, slot_a, 2);
    uint8_t address_b = DEVICE_B;
    write_bytes(s, I2C_TARGET + I2C_SLOT_STRIDE, &address_b, 1);
    uint8_t slot_stock_a[2] = {STOCK_A, 1u};
    write_bytes(s, I2C_TARGET + 2u * I2C_SLOT_STRIDE, slot_stock_a, 2);
    uint8_t slot_stock_b[2] = {STOCK_B, 1u};
    write_bytes(s, I2C_TARGET + 3u * I2C_SLOT_STRIDE, slot_stock_b, 2);
    write_word(s, MAILBOX, 1u);
    uint32_t cvr_min = UINT32_MAX;
    uint32_t cvr_max = 0;
    double start = now_seconds();
    for (uint32_t k = 0; k < periods; k++) {
        uint8_t image[DATA_LENGTH];
        for (uint32_t i = 0; i < DATA_LENGTH; i++) {
            image[i] = (uint8_t)next_random();
            if (k % 16u == 3u) {
                image[i] = 0x00u;
            }
            if (k % 16u == 7u) {
                image[i] = 0xFFu;
            }
        }
        uint8_t stock[4];
        for (uint32_t i = 0; i < 4u; i++) {
            stock[i] = (uint8_t)next_random();
        }
        bool nack_b = (k % 2u) == 1u;
        uint8_t flags_b = 1u;
        if (nack_b) {
            flags_b = 3u;
        }
        write_bytes(s, I2C_TARGET + I2C_REGISTERS + DATA_REGISTER, image, DATA_LENGTH);
        write_bytes(s, I2C_TARGET + I2C_SLOT_STRIDE + 1u, &flags_b, 1);
        write_bytes(s, I2C_TARGET + 2u * I2C_SLOT_STRIDE + I2C_REGISTERS + STOCK_A_REGISTER, stock, 2);
        write_bytes(s, I2C_TARGET + 3u * I2C_SLOT_STRIDE + I2C_REGISTERS + STOCK_B_REGISTER, stock + 2, 2);
        check(renode_run_for(s->renode, s->period), "run_for");

        mailbox_t box;
        read_bytes(s, MAILBOX, &box, sizeof(box));
        uint8_t log[I2C_LOG_ENTRIES - I2C_LOG + LOG_ENTRIES_READ * I2C_LOG_ENTRY];
        read_bytes(s, I2C_TARGET + I2C_LOG, log, sizeof(log));
        write_word(s, I2C_TARGET + I2C_LOG, 0u);
        uint32_t cvr = read_systick(s);
        if (cvr < cvr_min) {
            cvr_min = cvr;
        }
        if (cvr > cvr_max) {
            cvr_max = cvr;
        }

        uint32_t entries = 0;
        uint32_t overflow = 0;
        memcpy(&entries, log, 4);
        memcpy(&overflow, log + 4, 4);
        const uint8_t *entry = log + (I2C_LOG_ENTRIES - I2C_LOG);
        uint8_t control = (uint8_t)((box.ticks * 37u + 11u) & 0xFFu);
        uint8_t control_b = (uint8_t)(control ^ 0x5Au);
        uint8_t chunked[CHUNKED_LENGTH] = {(uint8_t)(control ^ 0x33u), (uint8_t)(control + 1u),
                                           (uint8_t)(control + 2u)};
        uint8_t long_data[LONG_LENGTH];
        for (uint32_t i = 0; i < LONG_LENGTH; i++) {
            long_data[i] = (uint8_t)(control + i * 3u);
        }
        uint32_t expected_entries = 4u;
        const uint8_t *chunked_entry = entry + I2C_LOG_ENTRY;
        if (!nack_b) {
            expected_entries = 5u;
            chunked_entry = entry + 2u * I2C_LOG_ENTRY;
        }
        const uint8_t *long_first = chunked_entry + I2C_LOG_ENTRY;
        const uint8_t *long_second = long_first + I2C_LOG_ENTRY;
        bool chunked_ok = entries == expected_entries &&
                          entry_is(chunked_entry, DEVICE_A, CHUNKED_REGISTER, chunked, CHUNKED_LENGTH);
        bool long_ok = entries == expected_entries &&
                       entry_is(long_first, DEVICE_A, LONG_REGISTER, long_data, LOG_ENTRY_DATA) &&
                       entry_is(long_second, DEVICE_A, LONG_REGISTER + LOG_ENTRY_DATA, long_data + LOG_ENTRY_DATA,
                                LONG_LENGTH - LOG_ENTRY_DATA);
        bool b_ok = nack_b || entry_is(entry + I2C_LOG_ENTRY, DEVICE_B, DEVICE_B_REGISTER, &control_b, 1u);

        expect(&criteria[0], box.ticks == k + 1u && box.fault == 0u, k);
        expect(&criteria[1], (box.i2c_status & 3u) == 3u && (box.i2c_status & 16u) == 0u &&
                                 (box.i2c_more_status & 16u) == 0u, k);
        expect(&criteria[2], memcmp(box.i2c_data, image, DATA_LENGTH) == 0, k);
        expect(&criteria[3], entries >= 1u && entry_is(entry, DEVICE_A, CONTROL_REGISTER, &control, 1u) &&
                                 box.i2c_control_value == control, k);
        if (nack_b) {
            expect(&criteria[4], (box.i2c_status & 12u) == 4u, k);
        } else {
            expect(&criteria[4], (box.i2c_status & 12u) == 8u, k);
        }
        expect(&criteria[5], overflow == 0u && b_ok && chunked_ok && long_ok, k);
        expect(&criteria[6], (box.i2c_more_status & 1u) != 0u && chunked_ok, k);
        expect(&criteria[7], (box.i2c_more_status & 2u) != 0u && long_ok, k);
        expect(&criteria[8], (box.i2c_more_status & 12u) == 12u && memcmp(box.stock_data, stock, 4) == 0, k);
        expect(&criteria[9], cvr == SYSTICK_PHASE, k);
    }
    double wall = now_seconds() - start;
    return report(criteria, sizeof(criteria) / sizeof(criteria[0]), periods, wall, cvr_min, cvr_max);
}

static int32_t sign_extend(uint32_t word)
{
    if ((word & 0x800000u) != 0u) {
        return (int32_t)(word | 0xFF000000u);
    }
    return (int32_t)word;
}

static int run_hx711(session_t *s, uint32_t periods)
{
    criterion_t criteria[] = {
        {"one firmware tick per period", 0, -1},
        {"word equals the image's, sign-extended (ready periods)", 0, -1},
        {"0x800000 read as -8388608", 0, -1},
        {"0x7FFFFF read as 8388607", 0, -1},
        {"DOUT high when ready is 0: firmware saw not ready, pin high after run_for", 0, -1},
        {"pulse counts 25, 26, 27 in turn, as clocked", 0, -1},
        {"log holds each read's pulse count in order, nothing on not-ready periods", 0, -1},
        {"SysTick phase T/2 after every run_for (CVR 32000)", 0, -1},
    };
    write_word(s, MAILBOX, 2u);
    uint32_t reads = 0;
    uint32_t seen_min = 0;
    uint32_t seen_max = 0;
    uint32_t cvr_min = UINT32_MAX;
    uint32_t cvr_max = 0;
    double start = now_seconds();
    for (uint32_t k = 0; k < periods; k++) {
        uint32_t word = next_random() & 0xFFFFFFu;
        switch (k % 8u) {
        case 0u:
            word = 0x800000u;
            break;
        case 1u:
            word = 0x7FFFFFu;
            break;
        case 2u:
            word = 0x000000u;
            break;
        case 3u:
            word = 0xFFFFFFu;
            break;
        default:
            break;
        }
        bool ready = (k % 5u) != 4u;
        write_word(s, HX711, word);
        write_word(s, HX711 + 4u, ready);
        check(renode_run_for(s->renode, s->period), "run_for");

        mailbox_t box;
        read_bytes(s, MAILBOX, &box, sizeof(box));
        uint32_t log[2 + 4];
        read_words(s, HX711 + 8u, log, (uint32_t)(sizeof(log) / sizeof(log[0])));
        write_word(s, HX711 + 8u, 0u);
        uint32_t idr = read_word(s, GPIOE_IDR);
        uint32_t cvr = read_systick(s);
        if (cvr < cvr_min) {
            cvr_min = cvr;
        }
        if (cvr > cvr_max) {
            cvr_max = cvr;
        }
        bool dout_high = (idr & (1u << 3)) != 0u;
        uint32_t entries = log[0];
        if (getenv("FEASIBILITY_TRACE") != NULL) {
            printf("period %" PRIu32 " ready %d status %" PRIu32 " word %" PRId32 " log %" PRIu32 " %" PRIu32
                   " %" PRIu32 " %" PRIu32 "\n", k, (int)ready, box.hx_status, box.hx_word, log[0], log[1], log[2],
                   log[3]);
        }

        expect(&criteria[0], box.ticks == k + 1u && box.fault == 0u, k);
        expect(&criteria[7], cvr == SYSTICK_PHASE, k);
        if (ready) {
            uint32_t pulses = 25u + (reads % 3u);
            expect(&criteria[1], box.hx_status == 1u && box.hx_word == sign_extend(word) && box.hx_reads == reads + 1u,
                   k);
            if (word == 0x800000u) {
                expect(&criteria[2], box.hx_word == -8388608, k);
                seen_min++;
            }
            if (word == 0x7FFFFFu) {
                expect(&criteria[3], box.hx_word == 8388607, k);
                seen_max++;
            }
            expect(&criteria[4], dout_high, k);
            expect(&criteria[5], box.hx_pulses == pulses, k);
            expect(&criteria[6], entries == 1u && log[1] == 0u && log[2] == pulses, k);
            reads++;
        } else {
            expect(&criteria[4], box.hx_status == 2u && dout_high && box.hx_reads == reads, k);
            expect(&criteria[6], entries == 0u && log[1] == 0u, k);
        }
    }
    double wall = now_seconds() - start;
    printf("reads %" PRIu32 ", 0x800000 periods %" PRIu32 ", 0x7FFFFF periods %" PRIu32 "\n", reads, seen_min,
           seen_max);
    if (seen_min == 0 || seen_max == 0) {
        criteria[2].failures++;
    }
    return report(criteria, sizeof(criteria) / sizeof(criteria[0]), periods, wall, cvr_min, cvr_max);
}

int main(int argc, char **argv)
{
    if (argc < 3) {
        fprintf(stderr, "usage: %s <port> <i2c|hx711> [periods]\n", argv[0]);
        return 2;
    }
    uint32_t periods = 1000;
    if (argc > 3) {
        periods = (uint32_t)strtoul(argv[3], NULL, 0);
    }
    session_t s;
    renode_machine_t *machine = NULL;
    double connect_start = now_seconds();
    check(renode_connect(argv[1], &s.renode), "connect");
    check(renode_get_machine(s.renode, "h7", &machine), "get machine");
    check(renode_get_sysbus(machine, &s.sysbus), "get sysbus");
    check(renode_create_time(1, TU_MILLISECONDS, &s.period), "create time");
    printf("connected in %.3f s\n", now_seconds() - connect_start);
    int failed = 1;
    if (strcmp(argv[2], "i2c") == 0) {
        failed = run_i2c(&s, periods);
    } else if (strcmp(argv[2], "hx711") == 0) {
        failed = run_hx711(&s, periods);
    } else {
        fprintf(stderr, "unknown model %s\n", argv[2]);
    }
    renode_time_t now = 0;
    check(renode_get_current_time(s.renode, &now), "current time");
    printf("virtual time %" PRIu64 " us\n", renode_time_to_time_unit(now, TU_MICROSECONDS));
    free(machine);
    free(s.sysbus);
    check(renode_disconnect(&s.renode), "disconnect");
    return failed;
}
