/* Gantry reference controller: G1 to G4 (FW-013 to FW-016, FW-022, FW-023, FW-029, FW-030) and G5 to G14 (FW-017 to
 * FW-021, FW-024 to FW-028), and the anti-sway policy on the hook's IMU (FW-033).
 * Integer fixed point throughout: positions and speeds in steps scaled by 2^16 (Q16), per tick.
 */
#include "mechsim_board.h"
#include "gantry_config.h"
#include "imu.h"

#if !defined(__STDC_VERSION__) || (__STDC_VERSION__ != 201112L)
#error "firmware application code is C11 (FW-001)"
#endif

#if (GANTRY_SWAY_RATE_GAIN_MILLI < 0) || (GANTRY_SWAY_DEADBAND_URAD_S < 0) || (GANTRY_SWAY_POSITION_RATE_MILLI < 1)
#error "anti-sway parameters out of range"
#endif
#if (GANTRY_SWAY_QUIET_MS < 1) || (GANTRY_SWAY_HOLD_UM < 0)
#error "anti-sway hand-over parameters out of range"
#endif
#if (GANTRY_SWAY_GYRO_AXIS_X > 2) || (GANTRY_SWAY_GYRO_AXIS_Y > 2)
#error "anti-sway gyroscope axes are 0, 1 or 2"
#endif
#if MECHSIM_APP_TICK_HZ < 1
#error "MECHSIM_APP_TICK_HZ must be at least 1"
#endif
#if (GANTRY_WORKSPACE_X_UM < 1) || (GANTRY_WORKSPACE_Y_UM < 1) || (GANTRY_STEPS_PER_M_X < 1) || (GANTRY_STEPS_PER_M_Y < 1)
#error "gantry workspace and scale parameters must be positive"
#endif
#if (GANTRY_STEPS_PER_M_LIFT < 1) || (GANTRY_COUNTS_PER_M_X < 1) || (GANTRY_COUNTS_PER_M_Y < 1) || (GANTRY_COUNTS_PER_M_LIFT < 1)
#error "gantry workspace and scale parameters must be positive"
#endif
#if (GANTRY_MAX_ACCEL_UM_S2 < 1) || (GANTRY_MAX_SPEED_UM_S < 1) || (GANTRY_SLOW_SPEED_UM_S < 1)
#error "gantry profile parameters must be positive"
#endif
#if (GANTRY_HOMING_SPEED_UM_S < 1) || (GANTRY_STATUS_PERIOD_TICKS < 1) || (GANTRY_SLOW_ZONE_UM < 0)
#error "gantry homing, status and zone parameters out of range"
#endif
#if GANTRY_LINE_MAX < 8
#error "GANTRY_LINE_MAX must hold the longest status line"
#endif
#if (GANTRY_LIFT_TRAVEL_UM < 1) || (GANTRY_LOAD_COUNTS_PER_KG < 1) || (GANTRY_OVERLOAD_LIMIT_MILLIKG < 0)
#error "gantry lift and load parameters out of range"
#endif
#if (GANTRY_HEARTBEAT_PERIOD_TICKS < 1) || (GANTRY_OVERLOAD_TICKS < 1) || (GANTRY_ENCODER_MISMATCH_UM < 0)
#error "gantry heartbeat, overload filter and encoder threshold out of range"
#endif
#if (GANTRY_FRAME_LOAD < 0) || (GANTRY_FRAME_LOAD >= MECHSIM_FRAME_COUNT)
#error "GANTRY_FRAME_LOAD is not a frame channel"
#endif
#if (GANTRY_LOAD_FRAME_SELECT < 25) || (GANTRY_LOAD_FRAME_SELECT > 27)
#error "GANTRY_LOAD_FRAME_SELECT is not 25, 26 or 27"
#endif
#if (GANTRY_CH_ESTOP_STATUS_IN < 0) || (GANTRY_CH_ESTOP_STATUS_IN >= MECHSIM_DIGITAL_IN_COUNT)
#error "GANTRY_CH_ESTOP_STATUS_IN is not a digital input"
#endif
#if (GANTRY_CH_BRAKE_RELEASE_OUT < 0) || (GANTRY_CH_BRAKE_RELEASE_OUT >= MECHSIM_DIGITAL_OUT_COUNT)
#error "GANTRY_CH_BRAKE_RELEASE_OUT is not a digital output"
#endif
#if (GANTRY_CH_HEARTBEAT_OUT < 0) || (GANTRY_CH_HEARTBEAT_OUT >= MECHSIM_DIGITAL_OUT_COUNT)
#error "GANTRY_CH_HEARTBEAT_OUT is not a digital output"
#endif

#define Q16_ONE 65536
#define Q32_ONE ((int64_t)1 << 32)
#define Q32_HALF ((int64_t)1 << 31)
/* min_stop_speed_cap's range, where a^2 + 8 a d stays below 2^63. */
#define STOP_RANGE_ACCEL ((int64_t)1 << 24)
#define STOP_RANGE_REMAINING ((int64_t)1 << 35)
#define UM_PER_M 1000000

// ===== State ==========================================================================================================

typedef struct gantry_axis {
    int32_t position_steps;
    int32_t move_start_steps;
    int32_t move_sign;
    int64_t move_total_q16;
    int64_t move_progress_q16;
    int64_t velocity_q16;
    int64_t homing_progress_q16;
    int32_t encoder_counts;
    uint8_t direction_level;
    uint8_t homed;
    uint8_t profile_active;
    uint32_t steps_this_tick;
    /* FW-033: the anti-sway policy's net steps, its offset from the profile (Q32 steps) and speed (Q32 steps per
     * tick); the profile's signed speed this tick and last tick (Q16). */
    int32_t sway_steps;
    int64_t sway_offset_q32;
    int64_t sway_speed_q32;
    int64_t profile_tick_q16;
    int64_t profile_speed_q16;
    uint32_t sway_quiet_ticks;
    uint8_t sway_holding;
    /* The swing rate's notch against the payload's pitch (low and band, Q8 urad/s), its two low-pass stages and the
     * quiet measure's third (Q8 urad/s), the learned zero-rate offset (urad/s), whether it sits at its limit, and the
     * window it is learned over (sum, extremes and length of the filtered rate). */
    int64_t sway_notch_q8[2];
    int64_t sway_filter_q8[2];
    int64_t sway_quiet_q8;
    int64_t sway_bias_urad_s;
    uint8_t sway_bias_limited;
    int64_t sway_window_sum;
    int64_t sway_window_min;
    int64_t sway_window_max;
    uint32_t sway_window_ticks;
} gantry_axis;

/* Every length, speed and acceleration in each axis's own steps (its GANTRY_STEPS_PER_M_*). */
typedef struct gantry_limits {
    int64_t accel_q16[GANTRY_AXIS_COUNT];
    int64_t speed_q16[GANTRY_AXIS_COUNT];
    int64_t slow_speed_q16[GANTRY_AXIS_COUNT];
    int64_t homing_speed_q16[GANTRY_AXIS_COUNT];
    int64_t slow_zone_q16[GANTRY_AXIS_COUNT];
    int64_t homing_max_q16[GANTRY_AXIS_COUNT];
    int64_t workspace_q16[GANTRY_AXIS_COUNT];
    int32_t workspace_steps[GANTRY_AXIS_COUNT];
    int32_t slow_zone_steps[GANTRY_AXIS_COUNT];
    int64_t mismatch_counts[GANTRY_AXIS_COUNT];
    int64_t um_s2_q32[GANTRY_AXIS_COUNT];
    int64_t sway_hold_q32[GANTRY_AXIS_COUNT];
} gantry_limits;

#define GANTRY_QUEUED_NONE 0u
#define GANTRY_QUEUED_TARGET 1u
#define GANTRY_QUEUED_LIFT 2u

typedef struct gantry_app {
    uint8_t state;
    uint8_t latched_fault;
    uint8_t tick_fault;
    uint8_t heartbeat;
    uint32_t heartbeat_ticks;
    uint8_t entering_fault;
    uint8_t rail_live;
    uint8_t overloaded;
    uint32_t overload_ticks;
    uint8_t stop_reason;
    gantry_axis axis[GANTRY_AXIS_COUNT];
    gantry_limits limits;
    uint8_t queued_kind;
    int32_t queued_steps[GANTRY_AXIS_COUNT];
    uint32_t status_ticks;
    uint8_t line[GANTRY_LINE_MAX];
    uint32_t line_length;
    uint8_t line_overflow;
    uint8_t tx_queue[GANTRY_TX_QUEUE_BYTES];
    uint32_t tx_head;
    uint32_t tx_count;
    mechsim_board_event event_queue[GANTRY_EVENT_QUEUE_COUNT];
    uint32_t event_head;
    uint32_t event_count;
    uint32_t brake_released_ticks;
    gantry_imu imu;
} gantry_app;

static gantry_app g_app;

#define GANTRY_BRAKE_RELEASE_WAIT_TICKS \
    ((((uint32_t)GANTRY_BRAKE_RELEASE_WAIT_MS * (uint32_t)MECHSIM_APP_TICK_HZ) + 999u) / 1000u)

static void sway_reset(void);

/* The profile's own position: the steps issued less the anti-sway policy's (FW-033). */
static int32_t reference_steps(uint32_t index)
{
    return g_app.axis[index].position_steps - g_app.axis[index].sway_steps;
}

// ===== Fixed point ====================================================================================================

static const int64_t steps_per_m[GANTRY_AXIS_COUNT] = {
    (int64_t)GANTRY_STEPS_PER_M_X, (int64_t)GANTRY_STEPS_PER_M_Y, (int64_t)GANTRY_STEPS_PER_M_LIFT};
static const int64_t counts_per_m[GANTRY_AXIS_COUNT] = {
    (int64_t)GANTRY_COUNTS_PER_M_X, (int64_t)GANTRY_COUNTS_PER_M_Y, (int64_t)GANTRY_COUNTS_PER_M_LIFT};

static int64_t speed_to_q16(uint32_t index, int64_t um_per_s)
{
    return (um_per_s * steps_per_m[index] * Q16_ONE) / ((int64_t)UM_PER_M * (int64_t)MECHSIM_APP_TICK_HZ);
}

static int64_t accel_to_q16(uint32_t index, int64_t um_per_s2)
{
    int64_t hz = (int64_t)MECHSIM_APP_TICK_HZ;
    int64_t value = (um_per_s2 * steps_per_m[index] * Q16_ONE) / ((int64_t)UM_PER_M * hz * hz);
    if (value < 1) {
        return 1;
    }
    return value;
}

static int64_t length_to_q16(uint32_t index, int64_t um)
{
    return ((um * steps_per_m[index] + (UM_PER_M / 2)) / UM_PER_M) * Q16_ONE;
}

static int32_t um_to_steps(uint32_t index, int64_t um)
{
    return (int32_t)((um * steps_per_m[index] + (UM_PER_M / 2)) / UM_PER_M);
}

/* floor(sqrt(value)) for every 64-bit value: the root's bits from its top one (half the value's bit length) down, each
 * kept while its square stays within the value; a 32-bit candidate's square fits 64 bits (brief M4-K4d). */
static int64_t isqrt64(uint64_t value)
{
    uint32_t word = (uint32_t)(value >> 32u);
    uint32_t top = 16u;
    uint32_t root = 0u;
    uint32_t bit;
    if (word == 0u) {
        word = (uint32_t)value;
        top = 0u;
    }
    if (word >= 0x10000u) {
        word = word >> 16u;
        top = top + 8u;
    }
    if (word >= 0x100u) {
        word = word >> 8u;
        top = top + 4u;
    }
    if (word >= 0x10u) {
        word = word >> 4u;
        top = top + 2u;
    }
    if (word >= 0x4u) {
        top = top + 1u;
    }
    bit = (uint32_t)1u << top;
    while (bit != 0u) {
        uint32_t candidate = root | bit;
        if (((uint64_t)candidate * (uint64_t)candidate) <= value) {
            root = candidate;
        }
        bit = bit >> 1u;
    }
    return (int64_t)root;
}

/* isqrt64(squared) >= least without the root: a root has at most 32 bits, and for 0 < f < 2^32, root >= f exactly
 * when f * f <= squared. */
static uint8_t root_at_least(uint64_t squared, int64_t least)
{
    if (least <= 0) {
        return 1u;
    }
    if (least > (int64_t)0xFFFFFFFF) {
        return 0u;
    }
    if (((uint64_t)least * (uint64_t)least) <= squared) {
        return 1u;
    }
    return 0u;
}

static int64_t min64(int64_t a, int64_t b)
{
    if (a < b) {
        return a;
    }
    return b;
}

static int64_t max64(int64_t a, int64_t b)
{
    if (a > b) {
        return a;
    }
    return b;
}

static int64_t clamp64(int64_t value, int64_t low, int64_t high)
{
    return min64(max64(value, low), high);
}

static int64_t abs64(int64_t value)
{
    if (value < 0) {
        return -value;
    }
    return value;
}

// ===== Queues =========================================================================================================

static void enter_fault(uint8_t code);

static void log_event(uint8_t code, uint16_t arg)
{
    uint32_t slot;
    if (g_app.event_count >= (uint32_t)GANTRY_EVENT_QUEUE_COUNT) {
        if (g_app.state != GANTRY_STATE_FAULT) {
            enter_fault(GANTRY_FAULT_EVENT_OVERFLOW);
        }
        return;
    }
    slot = (g_app.event_head + g_app.event_count) % (uint32_t)GANTRY_EVENT_QUEUE_COUNT;
    g_app.event_queue[slot].code = code;
    g_app.event_queue[slot].arg = arg;
    g_app.event_count = g_app.event_count + 1u;
}

static void send_bytes(const uint8_t *bytes, uint32_t length)
{
    uint32_t index;
    if (length > (uint32_t)GANTRY_TX_QUEUE_BYTES - g_app.tx_count) {
        if (g_app.state != GANTRY_STATE_FAULT) {
            enter_fault(GANTRY_FAULT_TX_OVERFLOW);
        }
        return;
    }
    for (index = 0u; index < length; index = index + 1u) {
        uint32_t slot = (g_app.tx_head + g_app.tx_count) % (uint32_t)GANTRY_TX_QUEUE_BYTES;
        g_app.tx_queue[slot] = bytes[index];
        g_app.tx_count = g_app.tx_count + 1u;
    }
}

// ===== Status lines ===================================================================================================

static uint32_t append_text(uint8_t *buffer, uint32_t length, const char *text)
{
    uint32_t index = 0u;
    while (text[index] != '\0') {
        buffer[length] = (uint8_t)text[index];
        length = length + 1u;
        index = index + 1u;
    }
    return length;
}

static uint32_t append_unsigned(uint8_t *buffer, uint32_t length, uint32_t value, uint32_t min_digits)
{
    uint8_t digits[10];
    uint32_t count = 0u;
    while ((value != 0u) || (count < min_digits) || (count == 0u)) {
        digits[count] = (uint8_t)('0' + (value % 10u));
        value = value / 10u;
        count = count + 1u;
    }
    while (count > 0u) {
        count = count - 1u;
        buffer[length] = digits[count];
        length = length + 1u;
    }
    return length;
}

static uint32_t append_metres(uint8_t *buffer, uint32_t length, int64_t um)
{
    uint64_t magnitude;
    if (um < 0) {
        buffer[length] = (uint8_t)'-';
        length = length + 1u;
        magnitude = (uint64_t)(-um);
    } else {
        magnitude = (uint64_t)um;
    }
    length = append_unsigned(buffer, length, (uint32_t)(magnitude / (uint64_t)UM_PER_M), 1u);
    buffer[length] = (uint8_t)'.';
    length = length + 1u;
    return append_unsigned(buffer, length, (uint32_t)(magnitude % (uint64_t)UM_PER_M), 6u);
}

static int64_t encoder_um(uint32_t index)
{
    return ((int64_t)g_app.axis[index].encoder_counts * UM_PER_M) / counts_per_m[index];
}

static void send_position(void)
{
    uint8_t line[48];
    uint32_t length = append_text(line, 0u, "current_position ");
    length = append_metres(line, length, encoder_um(GANTRY_AXIS_X));
    line[length] = (uint8_t)' ';
    length = append_metres(line, length + 1u, encoder_um(GANTRY_AXIS_Y));
    line[length] = (uint8_t)'\n';
    send_bytes(line, length + 1u);
}

/* The design's "ready / fault" message, named status: the state code and the fault code of this report. */
static void send_status(uint8_t fault)
{
    uint8_t line[20];
    uint32_t length = append_text(line, 0u, "status ");
    length = append_unsigned(line, length, (uint32_t)g_app.state, 1u);
    line[length] = (uint8_t)' ';
    length = append_unsigned(line, length + 1u, (uint32_t)fault, 1u);
    line[length] = (uint8_t)'\n';
    send_bytes(line, length + 1u);
}

// ===== State machine ==================================================================================================

static void set_state(uint8_t next)
{
    if (next == g_app.state) {
        return;
    }
    log_event(GANTRY_EVENT_STATE, (uint16_t)(((uint32_t)g_app.state << 8u) | next));
    g_app.state = next;
    g_app.status_ticks = 0u;
}

static void profile_begin(uint32_t index)
{
    if (g_app.axis[index].profile_active == 0u) {
        g_app.axis[index].profile_active = 1u;
        log_event(GANTRY_EVENT_MOTION_START, (uint16_t)index);
    }
}

static void profile_end(uint32_t index)
{
    if (g_app.axis[index].profile_active != 0u) {
        g_app.axis[index].profile_active = 0u;
        log_event(GANTRY_EVENT_MOTION_END, (uint16_t)index);
    }
}

static void stop_axes(void)
{
    uint32_t index;
    for (index = 0u; index < GANTRY_AXIS_COUNT; index = index + 1u) {
        g_app.axis[index].velocity_q16 = 0;
        g_app.axis[index].move_total_q16 = 0;
        g_app.axis[index].move_progress_q16 = 0;
        profile_end(index);
    }
}

/* Shortens every active profile to the distance that brings it to rest at the deceleration limit (FW-019 to FW-021,
 * FW-022): with v the last tick's speed and a the limit, (v - a) v / 2a leaves stop_speed_cap at v - a on this tick. */
static void begin_stop(uint8_t reason)
{
    uint32_t index;
    g_app.stop_reason = reason;
    g_app.queued_kind = GANTRY_QUEUED_NONE;
    for (index = 0u; index < GANTRY_AXIS_COUNT; index = index + 1u) {
        const int64_t accel = g_app.limits.accel_q16[index];
        gantry_axis *axis = &g_app.axis[index];
        int64_t distance = 0;
        if (axis->velocity_q16 > accel) {
            distance = (((axis->velocity_q16 - accel) * axis->velocity_q16) + (2 * accel) - 1) / (2 * accel);
        }
        if (axis->move_progress_q16 + distance < axis->move_total_q16) {
            axis->move_total_q16 = axis->move_progress_q16 + distance;
        }
    }
}

static void enter_fault(uint8_t code)
{
    uint32_t index;
    /* Logging the fault can overflow the queue again; the first fault entered wins. */
    if (g_app.entering_fault != 0u) {
        return;
    }
    g_app.entering_fault = 1u;
    g_app.latched_fault = code;
    g_app.stop_reason = GANTRY_FAULT_NONE;
    stop_axes();
    sway_reset();
    for (index = 0u; index < GANTRY_AXIS_COUNT; index = index + 1u) {
        g_app.axis[index].homed = 0u;
        g_app.axis[index].steps_this_tick = 0u;
    }
    g_app.queued_kind = GANTRY_QUEUED_NONE;
    set_state(GANTRY_STATE_FAULT);
    log_event(GANTRY_EVENT_FAULT, code);
    send_status(code);
    g_app.entering_fault = 0u;
}

static void refuse(uint8_t code)
{
    g_app.tick_fault = code;
    log_event(GANTRY_EVENT_REFUSED, code);
    send_status(code);
}

/* Faults that name their own exit refuse commands with their code; the milestone 1 faults refuse with "in fault". */
static uint8_t fault_refusal_code(void)
{
    if ((g_app.latched_fault == GANTRY_FAULT_ESTOP) || (g_app.latched_fault == GANTRY_FAULT_ENCODER_MISMATCH)
        || (g_app.latched_fault == GANTRY_FAULT_LIMIT_TRIP)) {
        return g_app.latched_fault;
    }
    return GANTRY_FAULT_IN_FAULT;
}

static void start_move(const int32_t target_steps[GANTRY_AXIS_COUNT])
{
    uint32_t index;
    g_app.stop_reason = GANTRY_FAULT_NONE;
    g_app.overload_ticks = 0u;
    set_state(GANTRY_STATE_MOVING);
    for (index = 0u; index < GANTRY_AXIS_COUNT; index = index + 1u) {
        gantry_axis *axis = &g_app.axis[index];
        int64_t delta = (int64_t)target_steps[index] - (int64_t)reference_steps(index);
        axis->move_start_steps = reference_steps(index);
        axis->move_progress_q16 = 0;
        axis->velocity_q16 = 0;
        if (delta < 0) {
            axis->move_sign = -1;
            axis->move_total_q16 = -delta * Q16_ONE;
            axis->direction_level = GANTRY_DIR_NEGATIVE_LEVEL;
        } else {
            axis->move_sign = 1;
            axis->move_total_q16 = delta * Q16_ONE;
            if (delta > 0) {
                axis->direction_level = GANTRY_DIR_POSITIVE_LEVEL;
            }
        }
        if (delta != 0) {
            profile_begin(index);
        }
    }
}

static void start_homing(void)
{
    uint32_t index;
    g_app.latched_fault = GANTRY_FAULT_NONE;
    g_app.queued_kind = GANTRY_QUEUED_NONE;
    g_app.stop_reason = GANTRY_FAULT_NONE;
    stop_axes();
    sway_reset();
    set_state(GANTRY_STATE_HOMING);
    for (index = 0u; index < GANTRY_AXIS_COUNT; index = index + 1u) {
        g_app.axis[index].homed = 0u;
        g_app.axis[index].homing_progress_q16 = 0;
        g_app.axis[index].direction_level = GANTRY_DIR_NEGATIVE_LEVEL;
        profile_begin(index);
    }
}

// ===== Command parsing ================================================================================================

static uint8_t parse_metres(const uint8_t *text, uint32_t length, int64_t *um_out)
{
    uint32_t index = 0u;
    uint32_t digits = 0u;
    uint32_t fraction_digits = 0u;
    int64_t whole = 0;
    int64_t fraction = 0;
    int64_t negative = 0;
    if ((index < length) && ((text[index] == (uint8_t)'-') || (text[index] == (uint8_t)'+'))) {
        if (text[index] == (uint8_t)'-') {
            negative = 1;
        }
        index = index + 1u;
    }
    while ((index < length) && (text[index] >= (uint8_t)'0') && (text[index] <= (uint8_t)'9')) {
        if (whole < (int64_t)UM_PER_M) {
            whole = (whole * 10) + (int64_t)(text[index] - (uint8_t)'0');
        }
        digits = digits + 1u;
        index = index + 1u;
    }
    if ((index < length) && (text[index] == (uint8_t)'.')) {
        index = index + 1u;
        while ((index < length) && (text[index] >= (uint8_t)'0') && (text[index] <= (uint8_t)'9')) {
            if (fraction_digits >= 6u) {
                return 0u;
            }
            fraction = (fraction * 10) + (int64_t)(text[index] - (uint8_t)'0');
            fraction_digits = fraction_digits + 1u;
            index = index + 1u;
        }
    }
    if ((index != length) || ((digits + fraction_digits) == 0u)) {
        return 0u;
    }
    while (fraction_digits < 6u) {
        fraction = fraction * 10;
        fraction_digits = fraction_digits + 1u;
    }
    *um_out = (whole * UM_PER_M) + fraction;
    if (negative == 1) {
        *um_out = -*um_out;
    }
    return 1u;
}

static uint8_t token_is(const uint8_t *text, uint32_t length, const char *word)
{
    uint32_t index = 0u;
    while ((index < length) && (word[index] != '\0')) {
        if (text[index] != (uint8_t)word[index]) {
            return 0u;
        }
        index = index + 1u;
    }
    if ((index == length) && (word[index] == '\0')) {
        return 1u;
    }
    return 0u;
}

static uint8_t inside_workspace(int64_t x_um, int64_t y_um)
{
    if ((x_um < 0) || (y_um < 0) || (x_um > (int64_t)GANTRY_WORKSPACE_X_UM) || (y_um > (int64_t)GANTRY_WORKSPACE_Y_UM)) {
        return 0u;
    }
    return 1u;
}

static uint8_t lift_is_up(int32_t lift_steps)
{
    if (lift_steps > g_app.axis[GANTRY_AXIS_LIFT].position_steps) {
        return 1u;
    }
    return 0u;
}

static void hold_axes_except(int32_t target_steps[GANTRY_AXIS_COUNT], uint32_t first, uint32_t last)
{
    uint32_t index;
    for (index = 0u; index < GANTRY_AXIS_COUNT; index = index + 1u) {
        if ((index < first) || (index > last)) {
            target_steps[index] = reference_steps(index);
        }
    }
}

static void handle_target(uint8_t parsed, int64_t x_um, int64_t y_um)
{
    int32_t target_steps[GANTRY_AXIS_COUNT];
    log_event(GANTRY_EVENT_COMMAND, GANTRY_COMMAND_TARGET);
    if (parsed == 0u) {
        refuse(GANTRY_FAULT_MALFORMED);
        return;
    }
    if (g_app.state == GANTRY_STATE_FAULT) {
        refuse(fault_refusal_code());
        return;
    }
    if (g_app.state == GANTRY_STATE_NOT_HOMED) {
        refuse(GANTRY_FAULT_NOT_HOMED);
        return;
    }
    if (g_app.state == GANTRY_STATE_HOMING) {
        refuse(GANTRY_FAULT_BUSY);
        return;
    }
    if (inside_workspace(x_um, y_um) == 0u) {
        refuse(GANTRY_FAULT_OUTSIDE_WORKSPACE);
        return;
    }
    target_steps[GANTRY_AXIS_X] = um_to_steps(GANTRY_AXIS_X, x_um);
    target_steps[GANTRY_AXIS_Y] = um_to_steps(GANTRY_AXIS_Y, y_um);
    if (g_app.state == GANTRY_STATE_MOVING) {
        if ((GANTRY_NEW_TARGET_POLICY != GANTRY_POLICY_QUEUE) || (g_app.stop_reason != GANTRY_FAULT_NONE)) {
            refuse(GANTRY_FAULT_BUSY);
            return;
        }
        if (g_app.queued_kind != GANTRY_QUEUED_NONE) {
            refuse(GANTRY_FAULT_QUEUE_FULL);
            return;
        }
        g_app.queued_steps[GANTRY_AXIS_X] = target_steps[GANTRY_AXIS_X];
        g_app.queued_steps[GANTRY_AXIS_Y] = target_steps[GANTRY_AXIS_Y];
        g_app.queued_kind = GANTRY_QUEUED_TARGET;
        return;
    }
    hold_axes_except(target_steps, GANTRY_AXIS_X, GANTRY_AXIS_Y);
    start_move(target_steps);
}

/* FW-018, FW-027: `lift <z>`, z in metres above the lift home switch (clarification 8); lower is a smaller z. */
static void handle_lift(uint8_t parsed, int64_t z_um)
{
    int32_t target_steps[GANTRY_AXIS_COUNT];
    log_event(GANTRY_EVENT_COMMAND, GANTRY_COMMAND_LIFT);
    if (parsed == 0u) {
        refuse(GANTRY_FAULT_MALFORMED);
        return;
    }
    if (g_app.state == GANTRY_STATE_FAULT) {
        refuse(fault_refusal_code());
        return;
    }
    if (g_app.state == GANTRY_STATE_NOT_HOMED) {
        refuse(GANTRY_FAULT_NOT_HOMED);
        return;
    }
    if (g_app.state == GANTRY_STATE_HOMING) {
        refuse(GANTRY_FAULT_BUSY);
        return;
    }
    if ((z_um < 0) || (z_um > (int64_t)GANTRY_LIFT_TRAVEL_UM)) {
        refuse(GANTRY_FAULT_OUTSIDE_WORKSPACE);
        return;
    }
    target_steps[GANTRY_AXIS_LIFT] = um_to_steps(GANTRY_AXIS_LIFT, z_um);
    if ((g_app.overloaded != 0u) && (lift_is_up(target_steps[GANTRY_AXIS_LIFT]) == 1u)) {
        refuse(GANTRY_FAULT_OVERLOAD);
        return;
    }
    if (g_app.state == GANTRY_STATE_MOVING) {
        if ((GANTRY_LIFT_WHILE_MOVING_POLICY != GANTRY_POLICY_QUEUE) || (g_app.stop_reason != GANTRY_FAULT_NONE)) {
            refuse(GANTRY_FAULT_BUSY);
            return;
        }
        if (g_app.queued_kind != GANTRY_QUEUED_NONE) {
            refuse(GANTRY_FAULT_QUEUE_FULL);
            return;
        }
        g_app.queued_steps[GANTRY_AXIS_LIFT] = target_steps[GANTRY_AXIS_LIFT];
        g_app.queued_kind = GANTRY_QUEUED_LIFT;
        return;
    }
    hold_axes_except(target_steps, GANTRY_AXIS_LIFT, GANTRY_AXIS_LIFT);
    start_move(target_steps);
}

/* FW-024: the E-stop fault leaves only through `reset` with the rail live, to NOT_HOMED (clarification 7). */
static void handle_reset(void)
{
    log_event(GANTRY_EVENT_COMMAND, GANTRY_COMMAND_RESET);
    if (g_app.state != GANTRY_STATE_FAULT) {
        refuse(GANTRY_FAULT_NOTHING_TO_RESET);
        return;
    }
    if (g_app.latched_fault != GANTRY_FAULT_ESTOP) {
        refuse(fault_refusal_code());
        return;
    }
    if (g_app.rail_live == 0u) {
        refuse(GANTRY_FAULT_ESTOP);
        return;
    }
    g_app.latched_fault = GANTRY_FAULT_NONE;
    set_state(GANTRY_STATE_NOT_HOMED);
    send_status(GANTRY_FAULT_NONE);
}

static void handle_home(void)
{
    log_event(GANTRY_EVENT_COMMAND, GANTRY_COMMAND_HOME);
    if ((g_app.state == GANTRY_STATE_FAULT) && (g_app.latched_fault == GANTRY_FAULT_ESTOP)) {
        refuse(GANTRY_FAULT_ESTOP);
        return;
    }
    if ((g_app.state == GANTRY_STATE_HOMING) || (g_app.state == GANTRY_STATE_MOVING)) {
        refuse(GANTRY_FAULT_BUSY);
        return;
    }
    start_homing();
}

static void dispatch_line(void)
{
    uint32_t starts[4];
    uint32_t lengths[4];
    uint32_t tokens = 0u;
    uint32_t index = 0u;
    uint32_t length = g_app.line_length;
    int64_t x_um = 0;
    int64_t y_um = 0;
    int64_t z_um = 0;
    uint8_t parsed = 0u;

    if ((length > 0u) && (g_app.line[length - 1u] == (uint8_t)'\r')) {
        length = length - 1u;
    }
    while (index < length) {
        if (g_app.line[index] == (uint8_t)' ') {
            index = index + 1u;
        } else {
            if (tokens == 4u) {
                tokens = 5u;
                break;
            }
            starts[tokens] = index;
            while ((index < length) && (g_app.line[index] != (uint8_t)' ')) {
                index = index + 1u;
            }
            lengths[tokens] = index - starts[tokens];
            tokens = tokens + 1u;
        }
    }
    if (tokens == 0u) {
        return;
    }
    if ((tokens <= 4u) && (token_is(&g_app.line[starts[0]], lengths[0], "target") == 1u)) {
        if ((tokens == 3u) && (parse_metres(&g_app.line[starts[1]], lengths[1], &x_um) == 1u)
            && (parse_metres(&g_app.line[starts[2]], lengths[2], &y_um) == 1u)) {
            parsed = 1u;
        }
        handle_target(parsed, x_um, y_um);
        return;
    }
    if ((tokens <= 4u) && (token_is(&g_app.line[starts[0]], lengths[0], "lift") == 1u)) {
        if ((tokens == 2u) && (parse_metres(&g_app.line[starts[1]], lengths[1], &z_um) == 1u)) {
            parsed = 1u;
        }
        handle_lift(parsed, z_um);
        return;
    }
    if ((tokens == 1u) && (token_is(&g_app.line[starts[0]], lengths[0], "home") == 1u)) {
        handle_home();
        return;
    }
    if ((tokens == 1u) && (token_is(&g_app.line[starts[0]], lengths[0], "reset") == 1u)) {
        handle_reset();
        return;
    }
    log_event(GANTRY_EVENT_COMMAND, GANTRY_COMMAND_UNKNOWN);
    refuse(GANTRY_FAULT_MALFORMED);
}

static void receive_bytes(const mechsim_board_inputs *inputs)
{
    uint32_t index;
    uint32_t count = inputs->uart_rx_count;
    if (count > (uint32_t)MECHSIM_UART_RX_BYTES) {
        count = (uint32_t)MECHSIM_UART_RX_BYTES;
    }
    for (index = 0u; index < count; index = index + 1u) {
        uint8_t byte = inputs->uart_rx[index];
        if (byte == (uint8_t)'\n') {
            if (g_app.line_overflow != 0u) {
                log_event(GANTRY_EVENT_COMMAND, GANTRY_COMMAND_UNKNOWN);
                refuse(GANTRY_FAULT_MALFORMED);
            } else {
                dispatch_line();
            }
            g_app.line_length = 0u;
            g_app.line_overflow = 0u;
        } else if (g_app.line_length < (uint32_t)GANTRY_LINE_MAX) {
            g_app.line[g_app.line_length] = byte;
            g_app.line_length = g_app.line_length + 1u;
        } else {
            g_app.line_overflow = 1u;
        }
    }
}

// ===== Motion =========================================================================================================

static uint32_t advance_progress(int64_t *progress_q16, int64_t velocity_q16)
{
    int64_t before = *progress_q16 / Q16_ONE;
    *progress_q16 = *progress_q16 + velocity_q16;
    return (uint32_t)((*progress_q16 / Q16_ONE) - before);
}

/* The slow zone's cap on this tick's speed (FW-023), or `velocity` where the cap is at least that: the root is taken
 * only where the cap may bind (brief M4-K4d). */
static int64_t zone_speed_cap(const gantry_axis *axis, uint32_t index, int64_t velocity)
{
    const gantry_limits *limits = &g_app.limits;
    int64_t position_q16 = ((int64_t)axis->move_start_steps * Q16_ONE) + (axis->move_sign * axis->move_progress_q16);
    int64_t distance_q16;
    uint64_t squared;
    if (axis->move_sign > 0) {
        distance_q16 = (limits->workspace_q16[index] - limits->slow_zone_q16[index]) - position_q16;
    } else {
        distance_q16 = position_q16 - limits->slow_zone_q16[index];
    }
    if (distance_q16 <= 0) {
        return limits->slow_speed_q16[index];
    }
    squared = (uint64_t)(limits->slow_speed_q16[index] * limits->slow_speed_q16[index])
        + (uint64_t)(2 * limits->accel_q16[index]) * (uint64_t)distance_q16;
    if (root_at_least(squared, velocity) != 0u) {
        return velocity;
    }
    return isqrt64(squared);
}

static uint64_t stop_squared(int64_t accel_q16, int64_t remaining_q16)
{
    return (uint64_t)(accel_q16 * accel_q16) + (uint64_t)(8 * accel_q16) * (uint64_t)remaining_q16;
}

static int64_t stop_speed_cap(int64_t accel_q16, int64_t remaining_q16)
{
    return (isqrt64(stop_squared(accel_q16, remaining_q16)) - accel_q16) / 2;
}

/* min(value, stop_speed_cap(accel_q16, remaining_q16)), the root taken only where the cap may be below value (brief
 * M4-K4d). Inside the range the square a^2 + 8 a d does not wrap, so its root r >= a and the cap (r - a) / 2 >= 0, and
 * for 0 < v < 2^31, (r - a) / 2 >= v exactly when r >= 2 v + a. */
static int64_t min_stop_speed_cap(int64_t value, int64_t accel_q16, int64_t remaining_q16)
{
    if ((accel_q16 >= 0) && (accel_q16 < STOP_RANGE_ACCEL) && (remaining_q16 >= 0)
        && (remaining_q16 < STOP_RANGE_REMAINING)) {
        if (value <= 0) {
            return value;
        }
        if ((value < Q32_HALF)
            && (root_at_least(stop_squared(accel_q16, remaining_q16), (2 * value) + accel_q16) != 0u)) {
            return value;
        }
    }
    return min64(value, stop_speed_cap(accel_q16, remaining_q16));
}

/* min(value, stop_speed_cap(accel_q16, remaining_q16) * Q16_ONE) through min_stop_speed_cap on the speed in Q16 that
 * covers value: with m = ceil(value / Q16_ONE), a cap c >= m leaves value, and c < m gives c. */
static int64_t min_stop_cap_q32(int64_t value, int64_t accel_q16, int64_t remaining_q16)
{
    int64_t least_q16 = 0;
    if (value > 0) {
        least_q16 = ((value - 1) / Q16_ONE) + 1;
    }
    return min64(value, min_stop_speed_cap(least_q16, accel_q16, remaining_q16) * Q16_ONE);
}

/* The lift waits while its brake may still hold after the release output went high. */
static uint8_t lift_brake_settling(uint32_t index)
{
    if (index != GANTRY_AXIS_LIFT) {
        return 0u;
    }
    if (g_app.brake_released_ticks < GANTRY_BRAKE_RELEASE_WAIT_TICKS) {
        return 1u;
    }
    return 0u;
}

static uint8_t move_axis(gantry_axis *axis, uint32_t index)
{
    const gantry_limits *limits = &g_app.limits;
    int64_t remaining_q16 = axis->move_total_q16 - axis->move_progress_q16;
    int64_t velocity;
    uint32_t steps;
    if ((remaining_q16 > 0) && (lift_brake_settling(index) != 0u)) {
        return 0u;
    }
    if (remaining_q16 <= 0) {
        axis->velocity_q16 = 0;
        profile_end(index);
        return 1u;
    }
    velocity = min64(axis->velocity_q16 + limits->accel_q16[index], limits->speed_q16[index]);
    velocity =
        min64(velocity, max64(zone_speed_cap(axis, index, velocity), axis->velocity_q16 - limits->accel_q16[index]));
    velocity = min_stop_speed_cap(velocity, limits->accel_q16[index], remaining_q16);
    velocity = max64(velocity, limits->accel_q16[index]);
    velocity = min64(velocity, remaining_q16);
    steps = advance_progress(&axis->move_progress_q16, velocity);
    axis->profile_tick_q16 = (int64_t)axis->move_sign * velocity;
    axis->velocity_q16 = velocity;
    axis->steps_this_tick = steps;
    axis->position_steps = axis->position_steps + (axis->move_sign * (int32_t)steps);
    if (axis->move_progress_q16 >= axis->move_total_q16) {
        profile_end(index);
        return 1u;
    }
    return 0u;
}

static void run_moving(void)
{
    uint8_t reason;
    uint8_t arrived = 1u;
    uint32_t index;
    for (index = 0u; index < GANTRY_AXIS_COUNT; index = index + 1u) {
        if (move_axis(&g_app.axis[index], index) == 0u) {
            arrived = 0u;
        }
    }
    if (arrived == 0u) {
        return;
    }
    stop_axes();
    reason = g_app.stop_reason;
    g_app.stop_reason = GANTRY_FAULT_NONE;
    if ((reason == GANTRY_FAULT_ENCODER_MISMATCH) || (reason == GANTRY_FAULT_LIMIT_TRIP)) {
        enter_fault(reason);
        return;
    }
    set_state(GANTRY_STATE_READY);
    send_position();
    send_status(GANTRY_FAULT_NONE);
}

static void start_queued_target(void)
{
    int32_t target_steps[GANTRY_AXIS_COUNT];
    uint8_t kind = g_app.queued_kind;
    if ((g_app.state != GANTRY_STATE_READY) || (kind == GANTRY_QUEUED_NONE)) {
        return;
    }
    g_app.queued_kind = GANTRY_QUEUED_NONE;
    target_steps[GANTRY_AXIS_X] = g_app.queued_steps[GANTRY_AXIS_X];
    target_steps[GANTRY_AXIS_Y] = g_app.queued_steps[GANTRY_AXIS_Y];
    target_steps[GANTRY_AXIS_LIFT] = g_app.queued_steps[GANTRY_AXIS_LIFT];
    if (kind == GANTRY_QUEUED_LIFT) {
        if ((g_app.overloaded != 0u) && (lift_is_up(target_steps[GANTRY_AXIS_LIFT]) == 1u)) {
            refuse(GANTRY_FAULT_OVERLOAD);
            return;
        }
        hold_axes_except(target_steps, GANTRY_AXIS_LIFT, GANTRY_AXIS_LIFT);
    } else {
        hold_axes_except(target_steps, GANTRY_AXIS_X, GANTRY_AXIS_Y);
    }
    start_move(target_steps);
}

// ===== Anti-sway ======================================================================================================

static void sway_filter_empty(gantry_axis *axis)
{
    axis->sway_notch_q8[0] = 0;
    axis->sway_notch_q8[1] = 0;
    axis->sway_filter_q8[0] = 0;
    axis->sway_filter_q8[1] = 0;
    axis->sway_quiet_q8 = 0;
}

/* The state-variable notch at the payload's pitch (GANTRY_SWAY_NOTCH_MHZ, damping GANTRY_SWAY_NOTCH_ZETA_MILLI; FW-033,
 * brief M4-K4c): f = 2 pi f_n / tick rate in Q30, q = 2 zeta_n. */
static int64_t sway_notch_q8(gantry_axis *axis, int64_t in_q8)
{
    const int64_t q30 = (int64_t)1 << 30;
    const int64_t f_nano = ((int64_t)6283185307 * (int64_t)GANTRY_SWAY_NOTCH_MHZ) / (1000 * (int64_t)MECHSIM_APP_TICK_HZ);
    const int64_t f_q30 = (f_nano * q30) / 1000000000;
    const int64_t q_milli = 2 * (int64_t)GANTRY_SWAY_NOTCH_ZETA_MILLI;
    int64_t high;
    axis->sway_notch_q8[0] = axis->sway_notch_q8[0] + ((f_q30 * axis->sway_notch_q8[1]) / q30);
    high = in_q8 - axis->sway_notch_q8[0] - ((q_milli * axis->sway_notch_q8[1]) / 1000);
    axis->sway_notch_q8[1] = axis->sway_notch_q8[1] + ((f_q30 * high) / q30);
    return in_q8 - ((q_milli * axis->sway_notch_q8[1]) / 1000);
}

/* FW-033: the swing rate of an axis's vertical plane (urad/s) from the IMU's gyroscope, notched at the payload's
 * pitch and low-passed against the hook's 32.5 Hz mode (GANTRY_SWAY_FILTER_MS), and the quiet measure, one more stage
 * on it; 0 with the filter emptied while the IMU has no valid sample or is faulted (FW-060), so the policy reads
 * sensor values only (invariant 1). */
static int64_t sway_filtered_rate_urad_s(gantry_axis *axis, uint32_t index, uint8_t *sampled, int64_t *quiet)
{
    static const uint32_t gyro_axis[2] = {GANTRY_SWAY_GYRO_AXIS_X, GANTRY_SWAY_GYRO_AXIS_Y};
    static const int64_t gyro_sign[2] = {GANTRY_SWAY_GYRO_SIGN_X, GANTRY_SWAY_GYRO_SIGN_Y};
    const int64_t ticks = max64(1, ((int64_t)GANTRY_SWAY_FILTER_MS * (int64_t)MECHSIM_APP_TICK_HZ) / 1000);
    int64_t raw_q8;
    if ((g_app.imu.valid == 0u) || (g_app.imu.faulted != 0u)) {
        sway_filter_empty(axis);
        *sampled = 0u;
        *quiet = 0;
        return 0;
    }
    raw_q8 = sway_notch_q8(axis, gyro_sign[index] * (int64_t)g_app.imu.gyro_urad_s[gyro_axis[index]] * 256);
    axis->sway_filter_q8[0] = axis->sway_filter_q8[0] + ((raw_q8 - axis->sway_filter_q8[0]) / ticks);
    axis->sway_filter_q8[1] = axis->sway_filter_q8[1] + ((axis->sway_filter_q8[0] - axis->sway_filter_q8[1]) / ticks);
    axis->sway_quiet_q8 = axis->sway_quiet_q8 + ((axis->sway_filter_q8[1] - axis->sway_quiet_q8) / ticks);
    *sampled = 1u;
    *quiet = axis->sway_quiet_q8 / 256;
    return axis->sway_filter_q8[1] / 256;
}

/* The zero-rate offset (ruling 23 of round 7): learned once the axis's profile has ended, from each swing period whose
 * filtered rate stays within GANTRY_SWAY_BIAS_SPREAD_URAD_S peak to peak, a quarter of the way to its mean, within
 * GANTRY_SWAY_BIAS_LIMIT_URAD_S; reaching the limit logs event 10 once until the offset is back inside it. */
static void sway_learn_bias(gantry_axis *axis, uint32_t index, int64_t rate, uint8_t learning, uint32_t window_ticks)
{
    if (learning == 0u) {
        axis->sway_window_ticks = 0u;
        return;
    }
    if (axis->sway_window_ticks == 0u) {
        axis->sway_window_sum = 0;
        axis->sway_window_min = rate;
        axis->sway_window_max = rate;
    }
    axis->sway_window_sum = axis->sway_window_sum + rate;
    axis->sway_window_min = min64(axis->sway_window_min, rate);
    axis->sway_window_max = max64(axis->sway_window_max, rate);
    axis->sway_window_ticks = axis->sway_window_ticks + 1u;
    if (axis->sway_window_ticks >= window_ticks) {
        if ((axis->sway_window_max - axis->sway_window_min) <= (int64_t)GANTRY_SWAY_BIAS_SPREAD_URAD_S) {
            const int64_t mean = axis->sway_window_sum / (int64_t)axis->sway_window_ticks;
            const int64_t limit = (int64_t)GANTRY_SWAY_BIAS_LIMIT_URAD_S;
            const int64_t learned = axis->sway_bias_urad_s
                + ((mean - axis->sway_bias_urad_s) / (int64_t)GANTRY_SWAY_BIAS_DIVISOR);
            axis->sway_bias_urad_s = clamp64(learned, -limit, limit);
            if (abs64(learned) >= limit) {
                if (axis->sway_bias_limited == 0u) {
                    log_event(GANTRY_EVENT_SWAY_OFFSET_LIMIT, (uint16_t)index);
                }
                axis->sway_bias_limited = 1u;
            } else {
                axis->sway_bias_limited = 0u;
            }
        }
        axis->sway_window_ticks = 0u;
    }
}

static int64_t sway_rate_urad_s(int64_t rate)
{
    if (rate > (int64_t)GANTRY_SWAY_DEADBAND_URAD_S) {
        return rate - (int64_t)GANTRY_SWAY_DEADBAND_URAD_S;
    }
    if (rate < -(int64_t)GANTRY_SWAY_DEADBAND_URAD_S) {
        return rate + (int64_t)GANTRY_SWAY_DEADBAND_URAD_S;
    }
    return 0;
}

static int64_t sway_rate_accel_q32(uint32_t index, int64_t rate, int64_t accel_q32)
{
    int64_t accel_um_s2 = (sway_rate_urad_s(rate) * (int64_t)GANTRY_SWAY_RATE_GAIN_MILLI) / 1000;
    accel_um_s2 = clamp64(accel_um_s2, -(int64_t)GANTRY_MAX_ACCEL_UM_S2, (int64_t)GANTRY_MAX_ACCEL_UM_S2);
    return clamp64((accel_um_s2 * g_app.limits.um_s2_q32[index]) / UM_PER_M, -accel_q32, accel_q32);
}

static int64_t sway_position_accel_q32(const gantry_axis *axis)
{
    const int64_t per_tick = 1000 * (int64_t)MECHSIM_APP_TICK_HZ;
    const int64_t rate = (int64_t)GANTRY_SWAY_POSITION_RATE_MILLI;
    int64_t stiffness = (((axis->sway_offset_q32 * rate) / per_tick) * rate) / per_tick;
    int64_t damping = (axis->sway_speed_q32 * 2 * rate) / per_tick;
    return -(stiffness + damping);
}

/* The speed allowed toward a travel end distance_q16 away: cruise, and the slow zone's approach and cap (FW-023), as
 * the profile's caps are. */
static int64_t sway_speed_cap_q16(uint32_t index, int64_t distance_q16)
{
    const gantry_limits *limits = &g_app.limits;
    int64_t to_zone = distance_q16 - limits->slow_zone_q16[index];
    int64_t cap = limits->speed_q16[index];
    uint64_t squared;
    if (to_zone <= 0) {
        return min64(cap, limits->slow_speed_q16[index]);
    }
    squared = (uint64_t)(limits->slow_speed_q16[index] * limits->slow_speed_q16[index])
        + ((uint64_t)(2 * limits->accel_q16[index]) * (uint64_t)to_zone);
    if (root_at_least(squared, cap) != 0u) {
        return cap;
    }
    return min64(cap, isqrt64(squared));
}

/* The offset's speed value bounded by its own speed toward a bound room_q32 away, stopping at it at the deceleration
 * limit; half a step short, so the nearest step never passes it. */
static int64_t sway_room_bound_q32(int64_t value, int64_t accel_q16, int64_t room_q32)
{
    if (room_q32 <= Q32_HALF) {
        return min64(value, 0);
    }
    return min_stop_cap_q32(value, accel_q16, (room_q32 - Q32_HALF) / Q16_ONE);
}

/* The offset keeps the axis inside its travel (FW-016): no further below 0 than the lower end of the profile's move
 * (its start or target) and no further above the workspace than its upper end. */
static void sway_room(const gantry_axis *axis, uint32_t index, int64_t *below_q32, int64_t *above_q32)
{
    int64_t low = (int64_t)reference_steps(index);
    int64_t high = low;
    if (axis->profile_active != 0u) {
        int64_t final = (int64_t)axis->move_start_steps + ((int64_t)axis->move_sign * (axis->move_total_q16 / Q16_ONE));
        low = min64((int64_t)axis->move_start_steps, final);
        high = max64((int64_t)axis->move_start_steps, final);
    }
    *below_q32 = axis->sway_offset_q32 + (low * Q32_ONE);
    *above_q32 = (((int64_t)g_app.limits.workspace_steps[index] - high) * Q32_ONE) - axis->sway_offset_q32;
}

/* min(value, the stopping speed toward a travel end to_q32 away, 0 at or past it), in Q32 steps per tick. */
static int64_t sway_end_cap_bound_q32(int64_t value, int64_t accel_q16, int64_t to_q32)
{
    if (to_q32 <= 0) {
        return min64(value, 0);
    }
    return min_stop_cap_q32(value, accel_q16, to_q32 / Q16_ONE);
}

/* FW-016: the commanded position, the profile's plus the offset, stops at the deceleration limit at either travel end
 * whatever the offset a move starts with, measured from the tick's start on the profile's exact and stepped positions,
 * whichever is nearer that end; the offset's speed bounded by the speeds that allows. */
static int64_t sway_end_bound_q32(const gantry_axis *axis, uint32_t index, int64_t profile_q32, int64_t speed)
{
    const int64_t accel_q16 = g_app.limits.accel_q16[index];
    const int64_t stepped_q32 =
        ((int64_t)reference_steps(index) - ((int64_t)axis->move_sign * (int64_t)axis->steps_this_tick)) * Q32_ONE;
    int64_t exact_q32 = stepped_q32;
    int64_t to_high_q32;
    int64_t to_low_q32;
    if ((axis->profile_active != 0u) || (profile_q32 != 0)) {
        exact_q32 = ((int64_t)axis->move_start_steps * Q32_ONE)
            + ((int64_t)axis->move_sign * axis->move_progress_q16 * Q16_ONE) - profile_q32;
    }
    to_high_q32 = ((int64_t)g_app.limits.workspace_steps[index] * Q32_ONE) - max64(exact_q32, stepped_q32)
        - axis->sway_offset_q32;
    to_low_q32 = min64(exact_q32, stepped_q32) + axis->sway_offset_q32;
    speed = -sway_end_cap_bound_q32(-speed - profile_q32, accel_q16, to_low_q32) - profile_q32;
    return sway_end_cap_bound_q32(speed + profile_q32, accel_q16, to_high_q32) - profile_q32;
}

static int64_t nearest_step(int64_t value_q32)
{
    if (value_q32 < 0) {
        return -((Q32_HALF - value_q32) / Q32_ONE);
    }
    return (value_q32 + Q32_HALF) / Q32_ONE;
}

/* The policy's offset rides on the profile: the sum's acceleration stays within the axis limit (FW-022) and its
 * speed within the caps at the axis's position (FW-022, FW-023), the policy never pushing past a limit the profile
 * already meets (the profile keeps its own, its step from one move into the next included). The rate feedback acts
 * once the axis's profile has ended or holds it, the position loop always: in the deceleration the profile already
 * uses the whole limit, so the policy could only push on, and it overran G12's target by 24 mm (brief M4-K4). */
static void sway_axis(uint32_t index)
{
    gantry_axis *axis = &g_app.axis[index];
    const gantry_limits *limits = &g_app.limits;
    const int64_t accel_q32 = limits->accel_q16[index] * Q16_ONE;
    const int64_t profile_q32 = axis->profile_tick_q16 * Q16_ONE;
    const int64_t profile_accel_q32 = (axis->profile_tick_q16 - axis->profile_speed_q16) * Q16_ONE;
    const int64_t position_q16 = (int64_t)axis->position_steps * Q16_ONE;
    const uint32_t quiet_ticks = (uint32_t)(((uint64_t)GANTRY_SWAY_QUIET_MS * (uint64_t)MECHSIM_APP_TICK_HZ) / 1000u);
    uint8_t sampled = 0u;
    int64_t quiet = 0;
    const int64_t filtered = sway_filtered_rate_urad_s(axis, index, &sampled, &quiet);
    int64_t rate = 0;
    int64_t quiet_rate = 0;
    int64_t rate_q32 = 0;
    int64_t below_q32;
    int64_t above_q32;
    int64_t speed;
    int64_t net;
    int32_t delta;
    axis->profile_speed_q16 = axis->profile_tick_q16;
    if (sampled != 0u) {
        rate = filtered - axis->sway_bias_urad_s;
        quiet_rate = quiet - axis->sway_bias_urad_s;
    }
    sway_learn_bias(axis, index, filtered,
        (uint8_t)((sampled != 0u) && (axis->profile_active == 0u) && (axis->profile_tick_q16 == 0)), quiet_ticks);
    if ((axis->profile_active == 0u) && (axis->profile_tick_q16 == 0)) {
        rate_q32 = sway_rate_accel_q32(index, rate, accel_q32);
        if (abs64(quiet_rate) <= 2 * (int64_t)GANTRY_SWAY_DEADBAND_URAD_S) {
            if (axis->sway_quiet_ticks < quiet_ticks) {
                axis->sway_quiet_ticks = axis->sway_quiet_ticks + 1u;
            }
        } else {
            axis->sway_quiet_ticks = 0u;
            axis->sway_holding = 0u;
        }
        if ((axis->sway_quiet_ticks >= quiet_ticks) && (abs64(axis->sway_offset_q32) <= limits->sway_hold_q32[index])) {
            axis->sway_holding = 1u;
        }
    } else {
        axis->sway_quiet_ticks = 0u;
        axis->sway_holding = 0u;
    }
    if (axis->sway_holding != 0u) {
        rate_q32 = 0;
    }
    if ((rate_q32 == 0) && (profile_q32 == 0) && (profile_accel_q32 == 0) && (abs64(axis->sway_offset_q32) < Q32_HALF)
        && (abs64(axis->sway_speed_q32) <= accel_q32)) {
        axis->sway_offset_q32 = 0;
        axis->sway_speed_q32 = 0;
        return;
    }
    if (axis->sway_holding != 0u) {
        speed = axis->sway_speed_q32 - clamp64(axis->sway_speed_q32, -accel_q32, accel_q32);
    } else {
        speed = axis->sway_speed_q32 + rate_q32 + sway_position_accel_q32(axis);
    }
    speed = clamp64(speed, min64(0, (-sway_speed_cap_q16(index, position_q16) * Q16_ONE) - profile_q32),
        max64(0, (sway_speed_cap_q16(index, limits->workspace_q16[index] - position_q16) * Q16_ONE) - profile_q32));
    sway_room(axis, index, &below_q32, &above_q32);
    speed = -sway_room_bound_q32(-speed, limits->accel_q16[index], below_q32);
    speed = sway_room_bound_q32(speed, limits->accel_q16[index], above_q32);
    speed = sway_end_bound_q32(axis, index, profile_q32, speed);
    speed = clamp64(speed, axis->sway_speed_q32 + min64(0, -accel_q32 - profile_accel_q32),
        axis->sway_speed_q32 + max64(0, accel_q32 - profile_accel_q32));
    axis->sway_speed_q32 = speed;
    axis->sway_offset_q32 = axis->sway_offset_q32 + speed;
    delta = (int32_t)(nearest_step(axis->sway_offset_q32) - (int64_t)axis->sway_steps);
    axis->sway_steps = axis->sway_steps + delta;
    axis->position_steps = axis->position_steps + delta;
    net = ((int64_t)axis->move_sign * (int64_t)axis->steps_this_tick) + (int64_t)delta;
    axis->steps_this_tick = 0u;
    if (net > 0) {
        axis->direction_level = GANTRY_DIR_POSITIVE_LEVEL;
        axis->steps_this_tick = (uint32_t)net;
    } else if (net < 0) {
        axis->direction_level = GANTRY_DIR_NEGATIVE_LEVEL;
        axis->steps_this_tick = (uint32_t)(-net);
    }
}

static void run_sway(void)
{
    sway_axis(GANTRY_AXIS_X);
    sway_axis(GANTRY_AXIS_Y);
}

static void sway_reset(void)
{
    uint32_t index;
    for (index = 0u; index < GANTRY_AXIS_COUNT; index = index + 1u) {
        g_app.axis[index].sway_steps = 0;
        g_app.axis[index].sway_offset_q32 = 0;
        g_app.axis[index].sway_speed_q32 = 0;
        g_app.axis[index].profile_speed_q16 = 0;
        g_app.axis[index].sway_quiet_ticks = 0u;
        g_app.axis[index].sway_holding = 0u;
        sway_filter_empty(&g_app.axis[index]);
        g_app.axis[index].sway_window_ticks = 0u;
    }
}

// ===== Supervision ====================================================================================================

/* FW-019: an upward lift over the load limit for GANTRY_OVERLOAD_TICKS consecutive ticks stops at the deceleration
 * limit and ends in READY, so a lower command runs at once. */
static void supervise_overload(void)
{
    const gantry_axis *lift = &g_app.axis[GANTRY_AXIS_LIFT];
    if ((lift->profile_active == 0u) || (lift->move_sign <= 0) || (g_app.stop_reason != GANTRY_FAULT_NONE)) {
        g_app.overload_ticks = 0u;
        return;
    }
    if (g_app.overloaded == 0u) {
        g_app.overload_ticks = 0u;
        return;
    }
    g_app.overload_ticks = g_app.overload_ticks + 1u;
    if (g_app.overload_ticks >= (uint32_t)GANTRY_OVERLOAD_TICKS) {
        g_app.overload_ticks = 0u;
        refuse(GANTRY_FAULT_OVERLOAD);
        begin_stop(GANTRY_FAULT_OVERLOAD);
    }
}

/* FW-020: the encoder counts accumulated since the origin against the steps issued, scaled to counts. The deltas of
 * this tick cover the steps of the last, so the check runs before this tick's steps. */
static void supervise_encoders(void)
{
    uint32_t index;
    if (g_app.stop_reason != GANTRY_FAULT_NONE) {
        return;
    }
    for (index = 0u; index < GANTRY_AXIS_COUNT; index = index + 1u) {
        const gantry_axis *axis = &g_app.axis[index];
        int64_t expected = ((int64_t)axis->position_steps * counts_per_m[index]) / steps_per_m[index];
        int64_t difference = (int64_t)axis->encoder_counts - expected;
        if (difference < 0) {
            difference = -difference;
        }
        if (difference > g_app.limits.mismatch_counts[index]) {
            begin_stop(GANTRY_FAULT_ENCODER_MISMATCH);
            return;
        }
    }
}

/* FW-021: a travel-end switch is expected only inside the slow zone of its own end; anywhere else it means the
 * position is wrong. */
static void supervise_limits(const mechsim_board_inputs *inputs)
{
    static const uint32_t min_channel[GANTRY_AXIS_COUNT] = {
        MECHSIM_CH_X_MIN_SWITCH_OUT, MECHSIM_CH_Y_MIN_SWITCH_OUT, MECHSIM_CH_LIFT_MIN_SWITCH_OUT};
    static const uint32_t max_channel[GANTRY_AXIS_COUNT] = {
        MECHSIM_CH_X_MAX_SWITCH_OUT, MECHSIM_CH_Y_MAX_SWITCH_OUT, MECHSIM_CH_LIFT_MAX_SWITCH_OUT};
    const gantry_limits *limits = &g_app.limits;
    uint8_t tripped = 0u;
    uint32_t index;
    if (g_app.stop_reason != GANTRY_FAULT_NONE) {
        return;
    }
    for (index = 0u; index < GANTRY_AXIS_COUNT; index = index + 1u) {
        int32_t position = g_app.axis[index].position_steps;
        if ((inputs->digital_in[min_channel[index]] == GANTRY_SWITCH_ACTIVE_LEVEL)
            && (position > limits->slow_zone_steps[index])) {
            tripped = 1u;
        }
        if ((inputs->digital_in[max_channel[index]] == GANTRY_SWITCH_ACTIVE_LEVEL)
            && (position < limits->workspace_steps[index] - limits->slow_zone_steps[index])) {
            tripped = 1u;
        }
    }
    if (tripped == 0u) {
        return;
    }
    if (g_app.state == GANTRY_STATE_MOVING) {
        begin_stop(GANTRY_FAULT_LIMIT_TRIP);
        return;
    }
    enter_fault(GANTRY_FAULT_LIMIT_TRIP);
}

static void run_homing(const mechsim_board_inputs *inputs)
{
    static const uint32_t switch_channel[GANTRY_AXIS_COUNT] = {
        MECHSIM_CH_X_MIN_SWITCH_OUT, MECHSIM_CH_Y_MIN_SWITCH_OUT, MECHSIM_CH_LIFT_MIN_SWITCH_OUT};
    const gantry_limits *limits = &g_app.limits;
    uint8_t all_homed = 1u;
    uint32_t index;
    for (index = 0u; index < GANTRY_AXIS_COUNT; index = index + 1u) {
        gantry_axis *axis = &g_app.axis[index];
        if (axis->homed != 0u) {
            continue;
        }
        if (inputs->digital_in[switch_channel[index]] == GANTRY_SWITCH_ACTIVE_LEVEL) {
            axis->homed = 1u;
            axis->velocity_q16 = 0;
            axis->position_steps = 0;
            axis->encoder_counts = 0;
            log_event(GANTRY_EVENT_ORIGIN, (uint16_t)index);
            profile_end(index);
            continue;
        }
        all_homed = 0u;
        if (lift_brake_settling(index) != 0u) {
            continue;
        }
        if (axis->homing_progress_q16 >= limits->homing_max_q16[index]) {
            enter_fault(GANTRY_FAULT_HOMING_FAILED);
            return;
        }
        axis->velocity_q16 = min64(axis->velocity_q16 + limits->accel_q16[index], limits->homing_speed_q16[index]);
        axis->steps_this_tick = advance_progress(&axis->homing_progress_q16, axis->velocity_q16);
    }
    if (all_homed == 1u) {
        set_state(GANTRY_STATE_READY);
        send_status(GANTRY_FAULT_NONE);
    }
}

static void accumulate_encoders(const mechsim_board_inputs *inputs)
{
    /* Quadrature: the A and B edge counts together are the encoder's full count (four per line). */
    static const uint32_t channel_a[GANTRY_AXIS_COUNT] = {
        MECHSIM_CH_X_ENCODER_CHANNEL_A, MECHSIM_CH_Y_ENCODER_CHANNEL_A, MECHSIM_CH_LIFT_ENCODER_CHANNEL_A};
    static const uint32_t channel_b[GANTRY_AXIS_COUNT] = {
        MECHSIM_CH_X_ENCODER_CHANNEL_B, MECHSIM_CH_Y_ENCODER_CHANNEL_B, MECHSIM_CH_LIFT_ENCODER_CHANNEL_B};
    uint32_t index;
    for (index = 0u; index < GANTRY_AXIS_COUNT; index = index + 1u) {
        int64_t sum = (int64_t)g_app.axis[index].encoder_counts + (int64_t)inputs->counter_delta[channel_a[index]] +
                      (int64_t)inputs->counter_delta[channel_b[index]];
        if (sum > (int64_t)INT32_MAX) {
            sum = (int64_t)INT32_MAX;
        }
        if (sum < (int64_t)INT32_MIN) {
            sum = (int64_t)INT32_MIN;
        }
        g_app.axis[index].encoder_counts = (int32_t)sum;
    }
}

/* FW-061: the overload flag follows the last conversion read; a ready conversion is read at once (FW-018, FW-019). */
static void read_load(const mechsim_board_inputs *inputs, mechsim_board_outputs *outputs)
{
    if (inputs->frame_read_done[GANTRY_FRAME_LOAD] != 0u) {
        int64_t load_counts = (int64_t)inputs->frame_value[GANTRY_FRAME_LOAD] - (int64_t)GANTRY_LOAD_ZERO_COUNTS;
        g_app.overloaded = 0u;
        if ((load_counts * 1000) > ((int64_t)GANTRY_OVERLOAD_LIMIT_MILLIKG * (int64_t)GANTRY_LOAD_COUNTS_PER_KG)) {
            g_app.overloaded = 1u;
        }
    }
    if (inputs->frame_ready[GANTRY_FRAME_LOAD] != 0u) {
        outputs->frame_read[GANTRY_FRAME_LOAD] = (uint8_t)GANTRY_LOAD_FRAME_SELECT;
    }
}

static void read_imu(const mechsim_board_inputs *inputs)
{
    gantry_imu_events events = gantry_imu_receive(&g_app.imu, inputs);
    uint32_t index;
    for (index = 0u; index < (uint32_t)events.count; index = index + 1u) {
        log_event(events.code[index], events.arg[index]);
    }
}

static void read_sensors(const mechsim_board_inputs *inputs, mechsim_board_outputs *outputs)
{
    read_load(inputs, outputs);
    read_imu(inputs);
    g_app.rail_live = 0u;
    if (inputs->digital_in[GANTRY_CH_ESTOP_STATUS_IN] == MECHSIM_LEVEL_HIGH) {
        g_app.rail_live = 1u;
    }
}

/* FW-024: with the motor rail cut no step reaches a motor, so the profiles end at once rather than decelerating. */
static void supervise_estop(void)
{
    if ((g_app.rail_live == 0u)
        && ((g_app.state == GANTRY_STATE_HOMING) || (g_app.state == GANTRY_STATE_READY)
            || (g_app.state == GANTRY_STATE_MOVING))) {
        enter_fault(GANTRY_FAULT_ESTOP);
    }
}

// ===== Outputs ========================================================================================================

static void clear_outputs(mechsim_board_outputs *outputs)
{
    uint32_t index;
    for (index = 0u; index < (uint32_t)MECHSIM_AXIS_COUNT; index = index + 1u) {
        outputs->step_count[index] = 0u;
        /* The pin-table digital_out channels own direction and enable; the native shim fills these from them. */
        outputs->direction[index] = MECHSIM_LEVEL_LOW;
        outputs->enable[index] = MECHSIM_LEVEL_LOW;
    }
    for (index = 0u; index < (uint32_t)MECHSIM_DIGITAL_OUT_COUNT; index = index + 1u) {
        outputs->digital_out[index] = MECHSIM_LEVEL_LOW;
    }
    for (index = 0u; index < (uint32_t)MECHSIM_UART_TX_BYTES; index = index + 1u) {
        outputs->uart_tx[index] = 0u;
    }
    for (index = 0u; index < (uint32_t)MECHSIM_EVENT_LOG_COUNT; index = index + 1u) {
        outputs->event_log[index].code = 0u;
        outputs->event_log[index].arg = 0u;
    }
    outputs->uart_tx_count = 0u;
    outputs->event_count = 0u;
    outputs->bus_request_count = 0u;
    for (index = 0u; index < (uint32_t)MECHSIM_FRAME_COUNT; index = index + 1u) {
        outputs->frame_read[index] = 0u;
    }
}

static void write_axis(mechsim_board_outputs *outputs, uint32_t index, uint32_t step_ch, uint32_t dir_ch, uint32_t en_ch)
{
    uint8_t enable = GANTRY_ENABLE_INACTIVE_LEVEL;
    if ((g_app.state == GANTRY_STATE_HOMING) || (g_app.state == GANTRY_STATE_READY)
        || (g_app.state == GANTRY_STATE_MOVING)) {
        enable = GANTRY_ENABLE_ACTIVE_LEVEL;
    }
    outputs->step_count[step_ch] = g_app.axis[index].steps_this_tick;
    outputs->digital_out[dir_ch] = g_app.axis[index].direction_level;
    outputs->digital_out[en_ch] = enable;
}

/* The power-off brake holds the lift whenever its driver is off (ruling 1); FAULT always engages it. */
static void write_brake(mechsim_board_outputs *outputs)
{
    outputs->digital_out[GANTRY_CH_BRAKE_RELEASE_OUT] = MECHSIM_LEVEL_LOW;
    if ((g_app.state != GANTRY_STATE_FAULT)
        && (outputs->digital_out[MECHSIM_CH_LIFT_DRIVER_ENABLE] == GANTRY_ENABLE_ACTIVE_LEVEL)) {
        outputs->digital_out[GANTRY_CH_BRAKE_RELEASE_OUT] = MECHSIM_LEVEL_HIGH;
    }
    if (outputs->digital_out[GANTRY_CH_BRAKE_RELEASE_OUT] != MECHSIM_LEVEL_HIGH) {
        g_app.brake_released_ticks = 0u;
    } else if (g_app.brake_released_ticks < GANTRY_BRAKE_RELEASE_WAIT_TICKS) {
        g_app.brake_released_ticks = g_app.brake_released_ticks + 1u;
    }
}

/* FW-025: toggles every GANTRY_HEARTBEAT_PERIOD_TICKS ticks from init, first on the first tick; held low in FAULT so
 * the watchdog drops the rail, and restarted from its first toggle when FAULT is left. */
static void update_heartbeat(void)
{
    if (g_app.state == GANTRY_STATE_FAULT) {
        g_app.heartbeat = MECHSIM_LEVEL_LOW;
        g_app.heartbeat_ticks = 0u;
        return;
    }
    if (g_app.heartbeat_ticks == 0u) {
        if (g_app.heartbeat == MECHSIM_LEVEL_LOW) {
            g_app.heartbeat = MECHSIM_LEVEL_HIGH;
        } else {
            g_app.heartbeat = MECHSIM_LEVEL_LOW;
        }
    }
    g_app.heartbeat_ticks = g_app.heartbeat_ticks + 1u;
    if (g_app.heartbeat_ticks >= (uint32_t)GANTRY_HEARTBEAT_PERIOD_TICKS) {
        g_app.heartbeat_ticks = 0u;
    }
}

static void drain_queues(mechsim_board_outputs *outputs)
{
    uint32_t sent = 0u;
    uint32_t logged = 0u;
    while ((g_app.tx_count > 0u) && (sent < (uint32_t)MECHSIM_UART_TX_BYTES)) {
        outputs->uart_tx[sent] = g_app.tx_queue[g_app.tx_head];
        g_app.tx_head = (g_app.tx_head + 1u) % (uint32_t)GANTRY_TX_QUEUE_BYTES;
        g_app.tx_count = g_app.tx_count - 1u;
        sent = sent + 1u;
    }
    while ((g_app.event_count > 0u) && (logged < (uint32_t)MECHSIM_EVENT_LOG_COUNT)) {
        outputs->event_log[logged] = g_app.event_queue[g_app.event_head];
        g_app.event_head = (g_app.event_head + 1u) % (uint32_t)GANTRY_EVENT_QUEUE_COUNT;
        g_app.event_count = g_app.event_count - 1u;
        logged = logged + 1u;
    }
    outputs->uart_tx_count = (uint16_t)sent;
    outputs->event_count = (uint8_t)logged;
}

// ===== Entry points ===================================================================================================

void mechsim_app_init(void)
{
    uint32_t index;
    uint8_t *bytes = (uint8_t *)&g_app;
    for (index = 0u; index < (uint32_t)sizeof(g_app); index = index + 1u) {
        bytes[index] = 0u;
    }
    g_app.state = GANTRY_STATE_NOT_HOMED;
    g_app.heartbeat = MECHSIM_LEVEL_LOW;
    for (index = 0u; index < GANTRY_AXIS_COUNT; index = index + 1u) {
        g_app.limits.accel_q16[index] = accel_to_q16(index, GANTRY_MAX_ACCEL_UM_S2);
        g_app.limits.speed_q16[index] = speed_to_q16(index, GANTRY_MAX_SPEED_UM_S);
        g_app.limits.slow_speed_q16[index] = speed_to_q16(index, GANTRY_SLOW_SPEED_UM_S);
        g_app.limits.homing_speed_q16[index] = speed_to_q16(index, GANTRY_HOMING_SPEED_UM_S);
        g_app.limits.slow_zone_q16[index] = length_to_q16(index, GANTRY_SLOW_ZONE_UM);
        g_app.limits.homing_max_q16[index] = length_to_q16(index, GANTRY_HOMING_MAX_TRAVEL_UM);
        g_app.limits.slow_zone_steps[index] = um_to_steps(index, GANTRY_SLOW_ZONE_UM);
        g_app.limits.mismatch_counts[index] = ((int64_t)GANTRY_ENCODER_MISMATCH_UM * counts_per_m[index]) / UM_PER_M;
        g_app.limits.sway_hold_q32[index] = (((int64_t)GANTRY_SWAY_HOLD_UM * steps_per_m[index]) / UM_PER_M) * Q32_ONE;
        g_app.limits.um_s2_q32[index] =
            (steps_per_m[index] * Q32_ONE) / ((int64_t)MECHSIM_APP_TICK_HZ * (int64_t)MECHSIM_APP_TICK_HZ);
    }
    g_app.limits.workspace_q16[GANTRY_AXIS_X] = length_to_q16(GANTRY_AXIS_X, GANTRY_WORKSPACE_X_UM);
    g_app.limits.workspace_q16[GANTRY_AXIS_Y] = length_to_q16(GANTRY_AXIS_Y, GANTRY_WORKSPACE_Y_UM);
    g_app.limits.workspace_q16[GANTRY_AXIS_LIFT] = length_to_q16(GANTRY_AXIS_LIFT, GANTRY_LIFT_TRAVEL_UM);
    g_app.limits.workspace_steps[GANTRY_AXIS_X] = um_to_steps(GANTRY_AXIS_X, GANTRY_WORKSPACE_X_UM);
    g_app.limits.workspace_steps[GANTRY_AXIS_Y] = um_to_steps(GANTRY_AXIS_Y, GANTRY_WORKSPACE_Y_UM);
    g_app.limits.workspace_steps[GANTRY_AXIS_LIFT] = um_to_steps(GANTRY_AXIS_LIFT, GANTRY_LIFT_TRAVEL_UM);
    for (index = 0u; index < GANTRY_AXIS_COUNT; index = index + 1u) {
        g_app.axis[index].direction_level = GANTRY_DIR_NEGATIVE_LEVEL;
    }
    gantry_imu_init(&g_app.imu);
}

void mechsim_app_tick(const mechsim_board_inputs *inputs, mechsim_board_outputs *outputs)
{
    uint32_t index;
    g_app.tick_fault = GANTRY_FAULT_NONE;
    for (index = 0u; index < GANTRY_AXIS_COUNT; index = index + 1u) {
        g_app.axis[index].steps_this_tick = 0u;
        g_app.axis[index].profile_tick_q16 = 0;
    }
    clear_outputs(outputs);
    accumulate_encoders(inputs);
    read_sensors(inputs, outputs);
    start_queued_target();
    receive_bytes(inputs);
    supervise_estop();
    if (g_app.state == GANTRY_STATE_MOVING) {
        supervise_overload();
        supervise_encoders();
        supervise_limits(inputs);
    } else if (g_app.state == GANTRY_STATE_READY) {
        supervise_limits(inputs);
    }
    if (g_app.state == GANTRY_STATE_HOMING) {
        run_homing(inputs);
    } else if (g_app.state == GANTRY_STATE_MOVING) {
        run_moving();
    }
    if ((g_app.state == GANTRY_STATE_READY) || (g_app.state == GANTRY_STATE_MOVING)) {
        run_sway();
        g_app.status_ticks = g_app.status_ticks + 1u;
        if (g_app.status_ticks >= (uint32_t)GANTRY_STATUS_PERIOD_TICKS) {
            g_app.status_ticks = 0u;
            send_position();
        }
    }
    write_axis(outputs, GANTRY_AXIS_X, MECHSIM_CH_X_DRIVER_STEP, MECHSIM_CH_X_DRIVER_DIR, MECHSIM_CH_X_DRIVER_ENABLE);
    write_axis(outputs, GANTRY_AXIS_Y, MECHSIM_CH_Y_DRIVER_STEP, MECHSIM_CH_Y_DRIVER_DIR, MECHSIM_CH_Y_DRIVER_ENABLE);
    write_axis(outputs, GANTRY_AXIS_LIFT, MECHSIM_CH_LIFT_DRIVER_STEP, MECHSIM_CH_LIFT_DRIVER_DIR,
        MECHSIM_CH_LIFT_DRIVER_ENABLE);
    write_brake(outputs);
    gantry_imu_request(&g_app.imu, outputs);
    drain_queues(outputs);
    update_heartbeat();
    if (g_app.state == GANTRY_STATE_FAULT) {
        outputs->fault_code = g_app.latched_fault;
    } else {
        outputs->fault_code = g_app.tick_fault;
    }
    outputs->digital_out[GANTRY_CH_HEARTBEAT_OUT] = g_app.heartbeat;
    outputs->state_code = g_app.state;
}

uint32_t mechsim_app_tick_hz(void)
{
    return (uint32_t)MECHSIM_APP_TICK_HZ;
}

uint32_t mechsim_app_board_interface_version(void)
{
    return (uint32_t)MECHSIM_BOARD_INTERFACE_VERSION;
}
