/* Two-joint arm controller (FW-062 to FW-070; designs/arm, ACC-046 to ACC-054): homing on the rotary switches, the
 * ASCII line codec, the reach and joint-range check, elbow-up inverse kinematics in fixed point, two synchronised
 * joint trapezoids, both power-off brakes, the E-stop, the heartbeat and the encoder-mismatch supervisor that also
 * catches a stall. The state machine, codec, queues and supervisor follow the gantry controller's patterns by copy
 * (firmware/app/gantry/gantry.c), never by include.
 * Integer fixed point throughout: joint positions and speeds in microsteps scaled by 2^16 (Q16), per tick; angles in
 * microradians, lengths in micrometres, the kinematics' angles in nanoradians.
 */
#include "mechsim_board.h"
#include "arm_config.h"

#if !defined(__STDC_VERSION__) || (__STDC_VERSION__ != 201112L)
#error "firmware application code is C11 (FW-001)"
#endif

#if MECHSIM_APP_TICK_HZ < 1
#error "MECHSIM_APP_TICK_HZ must be at least 1"
#endif
#if (ARM_STEPS_PER_JOINT_REV < 1) || (ARM_COUNTS_PER_JOINT_REV < 1) || (ARM_L1_UM < 1) || (ARM_L2_UM < 1)
#error "arm scale and geometry parameters must be positive"
#endif
#if (ARM_REACH_MIN_UM < 0) || (ARM_REACH_MAX_UM <= ARM_REACH_MIN_UM) || (ARM_REACH_MAX_UM > (ARM_L1_UM + ARM_L2_UM))
#error "arm reach bounds out of range"
#endif
#if (ARM_REACH_MIN_UM < (ARM_L1_UM - ARM_L2_UM)) || (ARM_REACH_MIN_UM < (ARM_L2_UM - ARM_L1_UM))
#error "arm reach minimum below the links' difference"
#endif
#if (ARM_SHOULDER_MAX_URAD <= ARM_SHOULDER_MIN_URAD) || (ARM_ELBOW_MAX_URAD <= ARM_ELBOW_MIN_URAD)
#error "arm joint ranges out of order"
#endif
#if (ARM_MAX_SPEED_URAD_S < 1) || (ARM_MAX_ACCEL_URAD_S2 < 1) || (ARM_HOMING_SPEED_URAD_S < 1)
#error "arm profile parameters must be positive"
#endif
#if (ARM_HOMING_MAX_SHOULDER_URAD < 1) || (ARM_HOMING_MAX_ELBOW_URAD < 1) || (ARM_ENCODER_MISMATCH_URAD < 0)
#error "arm homing travel and encoder threshold out of range"
#endif
#if (ARM_HOMING_BACKOFF_SHOULDER_URAD < 1) || (ARM_HOMING_BACKOFF_SHOULDER_URAD > ARM_HOMING_MAX_SHOULDER_URAD) \
    || (ARM_HOMING_BACKOFF_ELBOW_URAD < 1) || (ARM_HOMING_BACKOFF_ELBOW_URAD > ARM_HOMING_MAX_ELBOW_URAD)
#error "arm back-off travel out of range"
#endif
#if (ARM_HOMING_BACKOFF_SHOULDER_URAD < ARM_SHOULDER_HOME_URAD - ARM_SHOULDER_LOWER_LIMIT_URAD) \
    || (ARM_HOMING_BACKOFF_ELBOW_URAD < ARM_ELBOW_HOME_URAD - ARM_ELBOW_LOWER_LIMIT_URAD)
#error "arm back-off travel shorter than the span from the lower limit to the home switch"
#endif
#if (ARM_HEARTBEAT_PERIOD_TICKS < 1) || (ARM_STATUS_PERIOD_TICKS < 1) || (ARM_LINE_MAX < 8)
#error "arm heartbeat, status and line parameters out of range"
#endif
#if (ARM_CH_ESTOP_STATUS_IN < 0) || (ARM_CH_ESTOP_STATUS_IN >= MECHSIM_DIGITAL_IN_COUNT)
#error "ARM_CH_ESTOP_STATUS_IN is not a digital input"
#endif
#if (ARM_CH_SHOULDER_BRAKE_OUT < 0) || (ARM_CH_SHOULDER_BRAKE_OUT >= MECHSIM_DIGITAL_OUT_COUNT)
#error "ARM_CH_SHOULDER_BRAKE_OUT is not a digital output"
#endif
#if (ARM_CH_ELBOW_BRAKE_OUT < 0) || (ARM_CH_ELBOW_BRAKE_OUT >= MECHSIM_DIGITAL_OUT_COUNT)
#error "ARM_CH_ELBOW_BRAKE_OUT is not a digital output"
#endif
#if (ARM_CH_HEARTBEAT_OUT < 0) || (ARM_CH_HEARTBEAT_OUT >= MECHSIM_DIGITAL_OUT_COUNT)
#error "ARM_CH_HEARTBEAT_OUT is not a digital output"
#endif

#define Q16_ONE 65536
#define Q32_HALF ((int64_t)1 << 31)
/* min_stop_speed_cap's range, where a^2 + 8 a d stays below 2^63. */
#define STOP_RANGE_ACCEL ((int64_t)1 << 24)
#define STOP_RANGE_REMAINING ((int64_t)1 << 35)
#define URAD_PER_RAD 1000000
#define NRAD_PER_URAD 1000
#define CORDIC_STEPS 24u
/* atan2_nrad scales its pair so the larger magnitude lies in [2^28, 2^29) and rotates on 32 bits (FW-070's budget): the
 * rotations grow it by at most 1.647 sqrt(2) < 2.4, below 2^31, the last shift (2^-23) still keeps five bits, and the
 * angle's partial sums stay within the table's sum (1.74e9 nrad). */
#define CORDIC_TOP_BITS 29u
#define HOMING_PHASE_START 0u
#define HOMING_PHASE_BACKOFF 1u
#define HOMING_PHASE_APPROACH 2u
/* The solve's stages (FW-065), one atan2 per tick (FW-070). */
#define SOLVE_IDLE 0u
#define SOLVE_ELBOW 1u
#define SOLVE_HEADING 2u
#define SOLVE_SHOULDER 3u
/* The kinematics scale r^2 - l1^2 - l2^2 and 2 l1 l2 (square micrometres) down by 2^8 before squaring them, so the
 * square fits 63 bits while 2 l1 l2 stays below 7.7e11 um^2 (the shipped links: 1.5e11, 5.9e8 after the shift). */
#define KINEMATICS_SHIFT 256

// ===== State ==========================================================================================================

typedef struct arm_joint {
    int32_t position_steps;
    int32_t origin_steps;
    int32_t move_sign;
    int64_t move_total_q16;
    int64_t move_progress_q16;
    int64_t velocity_q16;
    int64_t accel_q16;
    int64_t speed_q16;
    int64_t homing_progress_q16;
    uint8_t homing_phase;
    int32_t encoder_counts;
    uint8_t direction_level;
    uint8_t homed;
    uint8_t profile_active;
    uint32_t steps_this_tick;
} arm_joint;

typedef struct arm_limits {
    int64_t accel_q16;
    int64_t speed_q16;
    int64_t homing_speed_q16;
    int64_t homing_max_q16[ARM_JOINT_COUNT];
    int64_t backoff_max_q16[ARM_JOINT_COUNT];
    int32_t origin_steps[ARM_JOINT_COUNT];
    int64_t origin_urad[ARM_JOINT_COUNT];
    int64_t mismatch_counts;
} arm_limits;

typedef struct arm_app {
    uint8_t state;
    uint8_t latched_fault;
    uint8_t tick_fault;
    uint8_t heartbeat;
    uint32_t heartbeat_ticks;
    uint8_t entering_fault;
    uint8_t rail_live;
    uint8_t stop_reason;
    uint8_t pending;
    int32_t pending_steps[ARM_JOINT_COUNT];
    uint8_t solve_stage;
    int64_t solve_x_um;
    int64_t solve_y_um;
    int64_t solve_c;
    int64_t solve_d;
    int64_t solve_s;
    int64_t solve_elbow_nrad;
    int64_t solve_heading_nrad;
    arm_joint joint[ARM_JOINT_COUNT];
    arm_limits limits;
    uint32_t status_ticks;
    uint8_t line[ARM_LINE_MAX];
    uint32_t line_length;
    uint8_t line_overflow;
    uint8_t rx_queue[ARM_RX_QUEUE_BYTES];
    uint32_t rx_head;
    uint32_t rx_count;
    uint8_t tx_queue[ARM_TX_QUEUE_BYTES];
    uint32_t tx_head;
    uint32_t tx_count;
    mechsim_board_event event_queue[ARM_EVENT_QUEUE_COUNT];
    uint32_t event_head;
    uint32_t event_count;
    uint32_t brake_released_ticks;
} arm_app;

static arm_app g_app;

#define ARM_BRAKE_RELEASE_WAIT_TICKS ((((uint32_t)ARM_BRAKE_RELEASE_WAIT_MS * (uint32_t)MECHSIM_APP_TICK_HZ) + 999u) / 1000u)

// ===== Fixed point ====================================================================================================

/* atan(2^-i) in nanoradians, i = 0 to 23. */
static const int32_t cordic_atan_nrad[CORDIC_STEPS] = {785398163, 463647609, 244978663, 124354995, 62418810, 31239833,
    15623729, 7812341, 3906230, 1953123, 976562, 488281, 244141, 122070, 61035, 30518, 15259, 7629, 3815, 1907, 954,
    477, 238, 119};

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

static int64_t abs64(int64_t value)
{
    if (value < 0) {
        return -value;
    }
    return value;
}

/* value / 2^shift rounded toward zero: a right shift of a negative value is implementation-defined in C11. */
static int64_t shift_down(int64_t value, uint32_t shift)
{
    if (value < 0) {
        return -((-value) >> shift);
    }
    return value >> shift;
}

static int32_t shift_down32(int32_t value, uint32_t shift)
{
    if (value < 0) {
        return -((-value) >> shift);
    }
    return value >> shift;
}

/* The number of significant bits of value, 0 for 0. */
static uint32_t bit_length64(uint64_t value)
{
    uint32_t length = 0u;
    if (value >= ((uint64_t)1 << 32u)) {
        value = value >> 32u;
        length = length + 32u;
    }
    if (value >= ((uint64_t)1 << 16u)) {
        value = value >> 16u;
        length = length + 16u;
    }
    if (value >= ((uint64_t)1 << 8u)) {
        value = value >> 8u;
        length = length + 8u;
    }
    if (value >= ((uint64_t)1 << 4u)) {
        value = value >> 4u;
        length = length + 4u;
    }
    if (value >= ((uint64_t)1 << 2u)) {
        value = value >> 2u;
        length = length + 2u;
    }
    if (value >= ((uint64_t)1 << 1u)) {
        value = value >> 1u;
        length = length + 1u;
    }
    return length + (uint32_t)value;
}

/* Nearest integer of numerator / denominator, denominator > 0, halves away from zero. */
static int64_t divide_rounded(int64_t numerator, int64_t denominator)
{
    if (numerator < 0) {
        return -(((-numerator) + (denominator / 2)) / denominator);
    }
    return (numerator + (denominator / 2)) / denominator;
}

static int64_t speed_to_q16(int64_t urad_per_s)
{
    return (urad_per_s * (int64_t)ARM_STEPS_PER_JOINT_REV * NRAD_PER_URAD * Q16_ONE)
        / ((int64_t)ARM_TWO_PI_NRAD * (int64_t)MECHSIM_APP_TICK_HZ);
}

static int64_t accel_to_q16(int64_t urad_per_s2)
{
    int64_t hz = (int64_t)MECHSIM_APP_TICK_HZ;
    int64_t value = (urad_per_s2 * (int64_t)ARM_STEPS_PER_JOINT_REV * NRAD_PER_URAD * Q16_ONE)
        / ((int64_t)ARM_TWO_PI_NRAD * hz * hz);
    if (value < 1) {
        return 1;
    }
    return value;
}

static int32_t urad_to_steps(int64_t urad)
{
    return (int32_t)divide_rounded(urad * (int64_t)ARM_STEPS_PER_JOINT_REV * NRAD_PER_URAD, (int64_t)ARM_TWO_PI_NRAD);
}

static int64_t counts_to_urad(int64_t counts)
{
    return divide_rounded(counts * (int64_t)ARM_TWO_PI_NRAD, (int64_t)ARM_COUNTS_PER_JOINT_REV * NRAD_PER_URAD);
}

/* floor(sqrt(value)) for every 64-bit value: the root's bits from its top one (half the value's bit length) down, each
 * kept while its square stays within the value; a 32-bit candidate's square fits 64 bits (the gantry's). */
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

/* isqrt64(squared) >= least without the root (the gantry's). */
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

/* atan2(y, x) in nanoradians in (-pi, pi], 0 at the origin: CORDIC in vectoring mode on 32-bit operands, the pair
 * scaled first (toward zero, so atan2(-y, x) = -atan2(y, x) exactly) and the left half plane turned by pi; within
 * 2e-7 rad (the residual atan 2^-23 and 24 truncations at 2^-28, FW-065). */
static int64_t atan2_nrad(int64_t y, int64_t x)
{
    int64_t offset = 0;
    int32_t angle = 0;
    int32_t x32;
    int32_t y32;
    uint32_t length;
    uint32_t index;
    if ((x == 0) && (y == 0)) {
        return 0;
    }
    length = bit_length64((uint64_t)max64(abs64(x), abs64(y)));
    if (length > CORDIC_TOP_BITS) {
        x = shift_down(x, length - CORDIC_TOP_BITS);
        y = shift_down(y, length - CORDIC_TOP_BITS);
    } else {
        x = x * ((int64_t)1 << (CORDIC_TOP_BITS - length));
        y = y * ((int64_t)1 << (CORDIC_TOP_BITS - length));
    }
    if (x < 0) {
        if (y >= 0) {
            offset = (int64_t)ARM_PI_NRAD;
        } else {
            offset = -(int64_t)ARM_PI_NRAD;
        }
        x = -x;
        y = -y;
    }
    x32 = (int32_t)x;
    y32 = (int32_t)y;
    for (index = 0u; index < CORDIC_STEPS; index = index + 1u) {
        int32_t x_shifted = shift_down32(x32, index);
        int32_t y_shifted = shift_down32(y32, index);
        if (y32 > 0) {
            x32 = x32 + y_shifted;
            y32 = y32 - x_shifted;
            angle = angle + cordic_atan_nrad[index];
        } else if (y32 < 0) {
            x32 = x32 - y_shifted;
            y32 = y32 + x_shifted;
            angle = angle - cordic_atan_nrad[index];
        } else {
            break;
        }
    }
    return offset + (int64_t)angle;
}

// ===== Kinematics =====================================================================================================

/* FW-065: the elbow-up solution, theta_2 = -acos(D) with D = (r^2 - l1^2 - l2^2) / (2 l1 l2) and theta_1 =
 * atan2(y, x) - atan2(l2 sin theta_2, l1 + l2 cos theta_2), as atan2 of integer pairs only: with c = r^2 - l1^2 - l2^2
 * and d = 2 l1 l2 (both scaled down), sin theta_2 = -sqrt(d^2 - c^2) / d, so theta_2 = -atan2(s, c) with
 * s = sqrt(d^2 - c^2), and the second atan2 is atan2(-l2 s, l1 d + l2 c). Needs |c| <= d (the reach check). This
 * stage finds c, d and s on the command's tick; solve_step runs the three atan2 on the next three ticks. */
static void solve_begin(int64_t x_um, int64_t y_um)
{
    const int64_t l1 = (int64_t)ARM_L1_UM;
    const int64_t l2 = (int64_t)ARM_L2_UM;
    int64_t c = ((x_um * x_um) + (y_um * y_um) - (l1 * l1) - (l2 * l2)) / KINEMATICS_SHIFT;
    int64_t d = (2 * l1 * l2) / KINEMATICS_SHIFT;
    if (c > d) {
        c = d;
    }
    if (c < -d) {
        c = -d;
    }
    g_app.solve_x_um = x_um;
    g_app.solve_y_um = y_um;
    g_app.solve_c = c;
    g_app.solve_d = d;
    g_app.solve_s = isqrt64((uint64_t)((d * d) - (c * c)));
    g_app.solve_stage = SOLVE_ELBOW;
}

/* FW-064: the reach annulus, bounds inclusive; each coordinate is bounded first so the squares cannot overflow. */
static uint8_t inside_reach(int64_t x_um, int64_t y_um)
{
    const int64_t low = (int64_t)ARM_REACH_MIN_UM;
    const int64_t high = (int64_t)ARM_REACH_MAX_UM;
    int64_t squared;
    if ((abs64(x_um) > high) || (abs64(y_um) > high)) {
        return 0u;
    }
    squared = (x_um * x_um) + (y_um * y_um);
    if ((squared > (high * high)) || (squared < (low * low))) {
        return 0u;
    }
    return 1u;
}

static uint8_t inside_joint_ranges(const int64_t joint_urad[ARM_JOINT_COUNT])
{
    if ((joint_urad[ARM_JOINT_SHOULDER] < (int64_t)ARM_SHOULDER_MIN_URAD)
        || (joint_urad[ARM_JOINT_SHOULDER] > (int64_t)ARM_SHOULDER_MAX_URAD)) {
        return 0u;
    }
    if ((joint_urad[ARM_JOINT_ELBOW] < (int64_t)ARM_ELBOW_MIN_URAD)
        || (joint_urad[ARM_JOINT_ELBOW] > (int64_t)ARM_ELBOW_MAX_URAD)) {
        return 0u;
    }
    return 1u;
}

// ===== Queues =========================================================================================================

static void enter_fault(uint8_t code);

static void log_event(uint8_t code, uint16_t arg)
{
    uint32_t slot;
    if (g_app.event_count >= (uint32_t)ARM_EVENT_QUEUE_COUNT) {
        if (g_app.state != ARM_STATE_FAULT) {
            enter_fault(ARM_FAULT_EVENT_OVERFLOW);
        }
        return;
    }
    slot = (g_app.event_head + g_app.event_count) % (uint32_t)ARM_EVENT_QUEUE_COUNT;
    g_app.event_queue[slot].code = code;
    g_app.event_queue[slot].arg = arg;
    g_app.event_count = g_app.event_count + 1u;
}

static void send_bytes(const uint8_t *bytes, uint32_t length)
{
    uint32_t index;
    if (length > (uint32_t)ARM_TX_QUEUE_BYTES - g_app.tx_count) {
        if (g_app.state != ARM_STATE_FAULT) {
            enter_fault(ARM_FAULT_TX_OVERFLOW);
        }
        return;
    }
    for (index = 0u; index < length; index = index + 1u) {
        uint32_t slot = (g_app.tx_head + g_app.tx_count) % (uint32_t)ARM_TX_QUEUE_BYTES;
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

/* A value in millionths as a decimal with six places: radians from microradians. */
static uint32_t append_micro(uint8_t *buffer, uint32_t length, int64_t micro)
{
    uint64_t magnitude;
    if (micro < 0) {
        buffer[length] = (uint8_t)'-';
        length = length + 1u;
        magnitude = (uint64_t)(-micro);
    } else {
        magnitude = (uint64_t)micro;
    }
    length = append_unsigned(buffer, length, (uint32_t)(magnitude / (uint64_t)URAD_PER_RAD), 1u);
    buffer[length] = (uint8_t)'.';
    length = length + 1u;
    return append_unsigned(buffer, length, (uint32_t)(magnitude % (uint64_t)URAD_PER_RAD), 6u);
}

/* A joint's angle from its encoder: the origin's angle plus the counts since the origin was set. */
static int64_t encoder_urad(uint32_t index)
{
    return g_app.limits.origin_urad[index] + counts_to_urad((int64_t)g_app.joint[index].encoder_counts);
}

static void send_joints(void)
{
    uint8_t line[48];
    uint32_t length = append_text(line, 0u, "current_joints ");
    length = append_micro(line, length, encoder_urad(ARM_JOINT_SHOULDER));
    line[length] = (uint8_t)' ';
    length = append_micro(line, length + 1u, encoder_urad(ARM_JOINT_ELBOW));
    line[length] = (uint8_t)'\n';
    send_bytes(line, length + 1u);
}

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
    log_event(ARM_EVENT_STATE, (uint16_t)(((uint32_t)g_app.state << 8u) | next));
    g_app.state = next;
    g_app.status_ticks = 0u;
}

static void profile_begin(uint32_t index)
{
    if (g_app.joint[index].profile_active == 0u) {
        g_app.joint[index].profile_active = 1u;
        log_event(ARM_EVENT_MOTION_START, (uint16_t)index);
    }
}

static void profile_end(uint32_t index)
{
    if (g_app.joint[index].profile_active != 0u) {
        g_app.joint[index].profile_active = 0u;
        log_event(ARM_EVENT_MOTION_END, (uint16_t)index);
    }
}

static void stop_joints(void)
{
    uint32_t index;
    for (index = 0u; index < ARM_JOINT_COUNT; index = index + 1u) {
        g_app.joint[index].velocity_q16 = 0;
        g_app.joint[index].move_total_q16 = 0;
        g_app.joint[index].move_progress_q16 = 0;
        profile_end(index);
    }
}

/* FW-069: shortens both profiles to the distance that brings each to rest at its own (synchronised) deceleration,
 * so both stop together: with v the last tick's speed and a the joint's acceleration, (v - a) v / 2a. */
static void begin_stop(uint8_t reason)
{
    uint32_t index;
    g_app.stop_reason = reason;
    g_app.pending = 0u;
    for (index = 0u; index < ARM_JOINT_COUNT; index = index + 1u) {
        arm_joint *joint = &g_app.joint[index];
        const int64_t accel = joint->accel_q16;
        int64_t distance = 0;
        if ((accel > 0) && (joint->velocity_q16 > accel)) {
            distance = (((joint->velocity_q16 - accel) * joint->velocity_q16) + (2 * accel) - 1) / (2 * accel);
        }
        if (joint->move_progress_q16 + distance < joint->move_total_q16) {
            joint->move_total_q16 = joint->move_progress_q16 + distance;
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
    g_app.stop_reason = ARM_FAULT_NONE;
    g_app.pending = 0u;
    g_app.solve_stage = SOLVE_IDLE;
    stop_joints();
    for (index = 0u; index < ARM_JOINT_COUNT; index = index + 1u) {
        g_app.joint[index].homed = 0u;
        g_app.joint[index].steps_this_tick = 0u;
    }
    set_state(ARM_STATE_FAULT);
    log_event(ARM_EVENT_FAULT, code);
    send_status(code);
    g_app.entering_fault = 0u;
}

static void refuse(uint8_t code)
{
    g_app.tick_fault = code;
    log_event(ARM_EVENT_REFUSED, code);
    send_status(code);
}

/* Faults that name their own exit refuse commands with their code; the others refuse with "in fault". */
static uint8_t fault_refusal_code(void)
{
    if ((g_app.latched_fault == ARM_FAULT_ESTOP) || (g_app.latched_fault == ARM_FAULT_ENCODER_MISMATCH)) {
        return g_app.latched_fault;
    }
    return ARM_FAULT_IN_FAULT;
}

/* FW-066: each joint's trapezoid from its position to its target; the joint with the longer travel keeps the full
 * cruise speed and acceleration, the other's both scale by the ratio of the travels, so the two trapezoids share one
 * duration and start and end together. */
static void start_move(const int32_t target_steps[ARM_JOINT_COUNT])
{
    int64_t longest = 0;
    uint32_t index;
    g_app.stop_reason = ARM_FAULT_NONE;
    set_state(ARM_STATE_MOVING);
    for (index = 0u; index < ARM_JOINT_COUNT; index = index + 1u) {
        arm_joint *joint = &g_app.joint[index];
        int64_t delta = (int64_t)target_steps[index] - (int64_t)joint->position_steps;
        joint->move_progress_q16 = 0;
        joint->velocity_q16 = 0;
        if (delta < 0) {
            joint->move_sign = -1;
            joint->move_total_q16 = -delta * Q16_ONE;
            joint->direction_level = ARM_DIR_NEGATIVE_LEVEL;
        } else {
            joint->move_sign = 1;
            joint->move_total_q16 = delta * Q16_ONE;
            if (delta > 0) {
                joint->direction_level = ARM_DIR_POSITIVE_LEVEL;
            }
        }
        longest = max64(longest, joint->move_total_q16);
    }
    for (index = 0u; index < ARM_JOINT_COUNT; index = index + 1u) {
        arm_joint *joint = &g_app.joint[index];
        joint->accel_q16 = g_app.limits.accel_q16;
        joint->speed_q16 = g_app.limits.speed_q16;
        if (longest > 0) {
            joint->accel_q16 = max64((g_app.limits.accel_q16 * joint->move_total_q16) / longest, 1);
            joint->speed_q16 = max64((g_app.limits.speed_q16 * joint->move_total_q16) / longest, 1);
        }
        if (joint->move_total_q16 > 0) {
            profile_begin(index);
        }
    }
}

static void start_homing(void)
{
    uint32_t index;
    g_app.latched_fault = ARM_FAULT_NONE;
    g_app.stop_reason = ARM_FAULT_NONE;
    g_app.pending = 0u;
    stop_joints();
    set_state(ARM_STATE_HOMING);
    for (index = 0u; index < ARM_JOINT_COUNT; index = index + 1u) {
        g_app.joint[index].homed = 0u;
        g_app.joint[index].homing_progress_q16 = 0;
        g_app.joint[index].homing_phase = HOMING_PHASE_START;
        g_app.joint[index].direction_level = ARM_DIR_NEGATIVE_LEVEL;
        profile_begin(index);
    }
}

// ===== Command parsing ================================================================================================

/* A decimal with an optional sign and at most six places, in millionths: metres to micrometres, radians to
 * microradians (FW-063). */
static uint8_t parse_micro(const uint8_t *text, uint32_t length, int64_t *micro_out)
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
        if (whole < (int64_t)URAD_PER_RAD) {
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
    *micro_out = (whole * URAD_PER_RAD) + fraction;
    if (negative == 1) {
        *micro_out = -*micro_out;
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

/* The checks every motion command shares (FW-062, FW-063): a refusal code, or ARM_FAULT_NONE to go on. */
static uint8_t motion_refusal(void)
{
    if (g_app.state == ARM_STATE_FAULT) {
        return fault_refusal_code();
    }
    if (g_app.state == ARM_STATE_NOT_HOMED) {
        return ARM_FAULT_NOT_HOMED;
    }
    if ((g_app.state == ARM_STATE_HOMING) || (g_app.state == ARM_STATE_MOVING) || (g_app.pending != 0u)
        || (g_app.solve_stage != SOLVE_IDLE)) {
        return ARM_FAULT_BUSY;
    }
    return ARM_FAULT_NONE;
}

/* FW-064, FW-065: a checked command's joint angles become the pending targets; the profiles start on the next tick,
 * so the kinematics and the first motion tick never share a tick (the H7 budget, FW-070). */
static void accept_joints(const int64_t joint_urad[ARM_JOINT_COUNT])
{
    if (inside_joint_ranges(joint_urad) == 0u) {
        refuse(ARM_FAULT_OUTSIDE_WORKSPACE);
        return;
    }
    g_app.pending_steps[ARM_JOINT_SHOULDER] = urad_to_steps(joint_urad[ARM_JOINT_SHOULDER]);
    g_app.pending_steps[ARM_JOINT_ELBOW] = urad_to_steps(joint_urad[ARM_JOINT_ELBOW]);
    g_app.pending = 1u;
}

/* FW-065: one stage a tick while READY, so no tick runs more than one atan2 (FW-070); theta_1 is wrapped into
 * (-pi, pi], and the last stage's angles (microradians) go to the range check. */
static void solve_step(void)
{
    const int64_t l1 = (int64_t)ARM_L1_UM;
    const int64_t l2 = (int64_t)ARM_L2_UM;
    int64_t joint_urad[ARM_JOINT_COUNT];
    int64_t shoulder_nrad;
    if (g_app.solve_stage == SOLVE_IDLE) {
        return;
    }
    if (g_app.state != ARM_STATE_READY) {
        g_app.solve_stage = SOLVE_IDLE;
        return;
    }
    if (g_app.solve_stage == SOLVE_ELBOW) {
        g_app.solve_elbow_nrad = -atan2_nrad(g_app.solve_s, g_app.solve_c);
        g_app.solve_stage = SOLVE_HEADING;
        return;
    }
    if (g_app.solve_stage == SOLVE_HEADING) {
        g_app.solve_heading_nrad = atan2_nrad(g_app.solve_y_um, g_app.solve_x_um);
        g_app.solve_stage = SOLVE_SHOULDER;
        return;
    }
    g_app.solve_stage = SOLVE_IDLE;
    shoulder_nrad = g_app.solve_heading_nrad
        - atan2_nrad(-(l2 * g_app.solve_s), (l1 * g_app.solve_d) + (l2 * g_app.solve_c));
    if (shoulder_nrad > (int64_t)ARM_PI_NRAD) {
        shoulder_nrad = shoulder_nrad - (int64_t)ARM_TWO_PI_NRAD;
    }
    joint_urad[ARM_JOINT_SHOULDER] = divide_rounded(shoulder_nrad, NRAD_PER_URAD);
    joint_urad[ARM_JOINT_ELBOW] = divide_rounded(g_app.solve_elbow_nrad, NRAD_PER_URAD);
    accept_joints(joint_urad);
}

static void handle_target(uint8_t parsed, int64_t x_um, int64_t y_um)
{
    uint8_t refusal;
    log_event(ARM_EVENT_COMMAND, ARM_COMMAND_TARGET);
    if (parsed == 0u) {
        refuse(ARM_FAULT_MALFORMED);
        return;
    }
    refusal = motion_refusal();
    if (refusal != ARM_FAULT_NONE) {
        refuse(refusal);
        return;
    }
    if (inside_reach(x_um, y_um) == 0u) {
        refuse(ARM_FAULT_OUTSIDE_WORKSPACE);
        return;
    }
    solve_begin(x_um, y_um);
}

static void handle_joints(uint8_t parsed, int64_t shoulder_urad, int64_t elbow_urad)
{
    int64_t joint_urad[ARM_JOINT_COUNT];
    uint8_t refusal;
    log_event(ARM_EVENT_COMMAND, ARM_COMMAND_JOINTS);
    if (parsed == 0u) {
        refuse(ARM_FAULT_MALFORMED);
        return;
    }
    refusal = motion_refusal();
    if (refusal != ARM_FAULT_NONE) {
        refuse(refusal);
        return;
    }
    joint_urad[ARM_JOINT_SHOULDER] = shoulder_urad;
    joint_urad[ARM_JOINT_ELBOW] = elbow_urad;
    accept_joints(joint_urad);
}

/* FW-068: the E-stop fault leaves only through `reset` with the rail live, to NOT_HOMED. */
static void handle_reset(void)
{
    log_event(ARM_EVENT_COMMAND, ARM_COMMAND_RESET);
    if (g_app.state != ARM_STATE_FAULT) {
        refuse(ARM_FAULT_NOTHING_TO_RESET);
        return;
    }
    if (g_app.latched_fault != ARM_FAULT_ESTOP) {
        refuse(fault_refusal_code());
        return;
    }
    if (g_app.rail_live == 0u) {
        refuse(ARM_FAULT_ESTOP);
        return;
    }
    g_app.latched_fault = ARM_FAULT_NONE;
    set_state(ARM_STATE_NOT_HOMED);
    send_status(ARM_FAULT_NONE);
}

static void handle_home(void)
{
    log_event(ARM_EVENT_COMMAND, ARM_COMMAND_HOME);
    if ((g_app.state == ARM_STATE_FAULT) && (g_app.latched_fault == ARM_FAULT_ESTOP)) {
        refuse(ARM_FAULT_ESTOP);
        return;
    }
    if ((g_app.state == ARM_STATE_HOMING) || (g_app.state == ARM_STATE_MOVING) || (g_app.pending != 0u)
        || (g_app.solve_stage != SOLVE_IDLE)) {
        refuse(ARM_FAULT_BUSY);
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
    int64_t first = 0;
    int64_t second = 0;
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
        if ((tokens == 3u) && (parse_micro(&g_app.line[starts[1]], lengths[1], &first) == 1u)
            && (parse_micro(&g_app.line[starts[2]], lengths[2], &second) == 1u)) {
            parsed = 1u;
        }
        handle_target(parsed, first, second);
        return;
    }
    if ((tokens <= 4u) && (token_is(&g_app.line[starts[0]], lengths[0], "joints") == 1u)) {
        if ((tokens == 3u) && (parse_micro(&g_app.line[starts[1]], lengths[1], &first) == 1u)
            && (parse_micro(&g_app.line[starts[2]], lengths[2], &second) == 1u)) {
            parsed = 1u;
        }
        handle_joints(parsed, first, second);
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
    log_event(ARM_EVENT_COMMAND, ARM_COMMAND_UNKNOWN);
    refuse(ARM_FAULT_MALFORMED);
}

/* Round 8 ruling 13 (FW-063): this tick's bytes join the receive queue in order, or, if they do not fit, clear it and
 * latch rx_overflow (in FAULT the latched fault stays and the loss is reported as a refusal); then queued bytes enter
 * the line until one line completes or ARM_LINE_MAX + 1 bytes are taken, so at most one line is handled a tick
 * (FW-070's input). Lost bytes that end inside a line leave its tail to come: line_overflow discards that tail through
 * its newline and reports it malformed, so it is never read as a line of its own. */
static void receive_bytes(const mechsim_board_inputs *inputs)
{
    uint32_t index;
    uint32_t taken = 0u;
    uint32_t count = inputs->uart_rx_count;
    if (count > (uint32_t)MECHSIM_UART_RX_BYTES) {
        count = (uint32_t)MECHSIM_UART_RX_BYTES;
    }
    if (count > ((uint32_t)ARM_RX_QUEUE_BYTES - g_app.rx_count)) {
        g_app.rx_head = 0u;
        g_app.rx_count = 0u;
        g_app.line_length = 0u;
        g_app.line_overflow = 1u;
        if (inputs->uart_rx[count - 1u] == (uint8_t)'\n') {
            g_app.line_overflow = 0u;
        }
        if (g_app.state == ARM_STATE_FAULT) {
            refuse(ARM_FAULT_RX_OVERFLOW);
        } else {
            enter_fault(ARM_FAULT_RX_OVERFLOW);
        }
        return;
    }
    for (index = 0u; index < count; index = index + 1u) {
        uint32_t slot = g_app.rx_head + g_app.rx_count;
        if (slot >= (uint32_t)ARM_RX_QUEUE_BYTES) {
            slot = slot - (uint32_t)ARM_RX_QUEUE_BYTES;
        }
        g_app.rx_queue[slot] = inputs->uart_rx[index];
        g_app.rx_count = g_app.rx_count + 1u;
    }
    while ((g_app.rx_count > 0u) && (taken <= (uint32_t)ARM_LINE_MAX)) {
        uint8_t byte = g_app.rx_queue[g_app.rx_head];
        g_app.rx_head = g_app.rx_head + 1u;
        if (g_app.rx_head == (uint32_t)ARM_RX_QUEUE_BYTES) {
            g_app.rx_head = 0u;
        }
        g_app.rx_count = g_app.rx_count - 1u;
        taken = taken + 1u;
        if (byte == (uint8_t)'\n') {
            if (g_app.line_overflow != 0u) {
                log_event(ARM_EVENT_COMMAND, ARM_COMMAND_UNKNOWN);
                refuse(ARM_FAULT_MALFORMED);
            } else {
                dispatch_line();
            }
            g_app.line_length = 0u;
            g_app.line_overflow = 0u;
            return;
        }
        if (g_app.line_length < (uint32_t)ARM_LINE_MAX) {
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

static uint64_t stop_squared(int64_t accel_q16, int64_t remaining_q16)
{
    return (uint64_t)(accel_q16 * accel_q16) + (uint64_t)(8 * accel_q16) * (uint64_t)remaining_q16;
}

static int64_t stop_speed_cap(int64_t accel_q16, int64_t remaining_q16)
{
    return (isqrt64(stop_squared(accel_q16, remaining_q16)) - accel_q16) / 2;
}

/* min(value, stop_speed_cap(accel_q16, remaining_q16)), the root taken only where the cap may be below value (the
 * gantry's, brief M4-K4d). */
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

/* FW-067: no joint steps while its brake may still hold after the release outputs went high. */
static uint8_t brakes_settling(void)
{
    if (g_app.brake_released_ticks < ARM_BRAKE_RELEASE_WAIT_TICKS) {
        return 1u;
    }
    return 0u;
}

static uint8_t move_joint(arm_joint *joint, uint32_t index)
{
    int64_t remaining_q16 = joint->move_total_q16 - joint->move_progress_q16;
    int64_t velocity;
    uint32_t steps;
    if (remaining_q16 <= 0) {
        joint->velocity_q16 = 0;
        profile_end(index);
        return 1u;
    }
    if (brakes_settling() != 0u) {
        return 0u;
    }
    velocity = min64(joint->velocity_q16 + joint->accel_q16, joint->speed_q16);
    velocity = min_stop_speed_cap(velocity, joint->accel_q16, remaining_q16);
    velocity = max64(velocity, joint->accel_q16);
    velocity = min64(velocity, remaining_q16);
    steps = advance_progress(&joint->move_progress_q16, velocity);
    joint->velocity_q16 = velocity;
    joint->steps_this_tick = steps;
    joint->position_steps = joint->position_steps + (joint->move_sign * (int32_t)steps);
    if (joint->move_progress_q16 >= joint->move_total_q16) {
        joint->velocity_q16 = 0;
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
    for (index = 0u; index < ARM_JOINT_COUNT; index = index + 1u) {
        if (move_joint(&g_app.joint[index], index) == 0u) {
            arrived = 0u;
        }
    }
    if (arrived == 0u) {
        return;
    }
    stop_joints();
    reason = g_app.stop_reason;
    g_app.stop_reason = ARM_FAULT_NONE;
    if (reason == ARM_FAULT_ENCODER_MISMATCH) {
        enter_fault(reason);
        return;
    }
    set_state(ARM_STATE_READY);
    send_joints();
    send_status(ARM_FAULT_NONE);
}

static void start_pending(void)
{
    if ((g_app.pending == 0u) || (g_app.state != ARM_STATE_READY)) {
        return;
    }
    g_app.pending = 0u;
    start_move(g_app.pending_steps);
}

// ===== Supervision ====================================================================================================

/* FW-069 (round 8 ruling 4): each joint's encoder counts since its origin against the steps issued since then, scaled
 * to counts; a lost step, a slipping gear or a stalled motor (the overload case) all open the difference. The deltas of
 * this tick cover the steps of the last, so the check runs before this tick's steps. In MOVING both profiles stop at
 * their deceleration and the fault latches on arrival; in READY it latches at once. */
static void supervise_encoders(void)
{
    uint32_t index;
    if (g_app.stop_reason != ARM_FAULT_NONE) {
        return;
    }
    for (index = 0u; index < ARM_JOINT_COUNT; index = index + 1u) {
        const arm_joint *joint = &g_app.joint[index];
        int64_t steps = (int64_t)joint->position_steps - (int64_t)joint->origin_steps;
        int64_t expected = divide_rounded(steps * (int64_t)ARM_COUNTS_PER_JOINT_REV, (int64_t)ARM_STEPS_PER_JOINT_REV);
        int64_t difference = abs64((int64_t)joint->encoder_counts - expected);
        if (difference > g_app.limits.mismatch_counts) {
            if (g_app.state == ARM_STATE_MOVING) {
                begin_stop(ARM_FAULT_ENCODER_MISMATCH);
            } else {
                enter_fault(ARM_FAULT_ENCODER_MISMATCH);
            }
            return;
        }
    }
}

/* FW-062: both joints turn negative to their home switches together; each origin is its switch's angle. A joint whose
 * switch is active on homing's first tick lies below it (review F1): it backs off positive until the switch clears,
 * stops on that tick and approaches as from above. The back-off is bounded by the span from the lower limit to the
 * switch plus a margin, so a switch stuck active drives no further; the approach by the joint's whole travel. */
static void run_homing(const mechsim_board_inputs *inputs)
{
    static const uint32_t switch_channel[ARM_JOINT_COUNT] = {MECHSIM_CH_SHOULDER_HOME_OUT, MECHSIM_CH_ELBOW_HOME_OUT};
    const arm_limits *limits = &g_app.limits;
    uint8_t all_homed = 1u;
    uint32_t index;
    for (index = 0u; index < ARM_JOINT_COUNT; index = index + 1u) {
        arm_joint *joint = &g_app.joint[index];
        int64_t bound_q16 = limits->homing_max_q16[index];
        uint8_t active = 0u;
        if (joint->homed != 0u) {
            continue;
        }
        if (inputs->digital_in[switch_channel[index]] == ARM_SWITCH_ACTIVE_LEVEL) {
            active = 1u;
        }
        if (joint->homing_phase == HOMING_PHASE_START) {
            joint->homing_phase = HOMING_PHASE_APPROACH;
            if (active != 0u) {
                joint->homing_phase = HOMING_PHASE_BACKOFF;
                joint->direction_level = ARM_DIR_POSITIVE_LEVEL;
            }
        }
        if (joint->homing_phase == HOMING_PHASE_BACKOFF) {
            if (active == 0u) {
                joint->homing_phase = HOMING_PHASE_APPROACH;
                joint->direction_level = ARM_DIR_NEGATIVE_LEVEL;
                joint->velocity_q16 = 0;
                joint->homing_progress_q16 = 0;
                all_homed = 0u;
                continue;
            }
            bound_q16 = limits->backoff_max_q16[index];
        } else if (active != 0u) {
            joint->homed = 1u;
            joint->velocity_q16 = 0;
            joint->position_steps = limits->origin_steps[index];
            joint->origin_steps = limits->origin_steps[index];
            joint->encoder_counts = 0;
            log_event(ARM_EVENT_ORIGIN, (uint16_t)index);
            profile_end(index);
            continue;
        }
        all_homed = 0u;
        if (brakes_settling() != 0u) {
            continue;
        }
        if (joint->homing_progress_q16 >= bound_q16) {
            enter_fault(ARM_FAULT_HOMING_FAILED);
            return;
        }
        joint->velocity_q16 = min64(joint->velocity_q16 + limits->accel_q16, limits->homing_speed_q16);
        joint->steps_this_tick = advance_progress(&joint->homing_progress_q16, joint->velocity_q16);
    }
    if (all_homed == 1u) {
        set_state(ARM_STATE_READY);
        send_status(ARM_FAULT_NONE);
    }
}

static void accumulate_encoders(const mechsim_board_inputs *inputs)
{
    /* Quadrature: the A and B edge counts together are the encoder's full count (four per line). */
    static const uint32_t channel_a[ARM_JOINT_COUNT] = {
        MECHSIM_CH_SHOULDER_ENCODER_CHANNEL_A, MECHSIM_CH_ELBOW_ENCODER_CHANNEL_A};
    static const uint32_t channel_b[ARM_JOINT_COUNT] = {
        MECHSIM_CH_SHOULDER_ENCODER_CHANNEL_B, MECHSIM_CH_ELBOW_ENCODER_CHANNEL_B};
    uint32_t index;
    for (index = 0u; index < ARM_JOINT_COUNT; index = index + 1u) {
        int64_t sum = (int64_t)g_app.joint[index].encoder_counts + (int64_t)inputs->counter_delta[channel_a[index]]
            + (int64_t)inputs->counter_delta[channel_b[index]];
        if (sum > (int64_t)INT32_MAX) {
            sum = (int64_t)INT32_MAX;
        }
        if (sum < (int64_t)INT32_MIN) {
            sum = (int64_t)INT32_MIN;
        }
        g_app.joint[index].encoder_counts = (int32_t)sum;
    }
}

/* The E-stop relay's status, read before the commands so `reset` sees this tick's rail. */
static void read_rail(const mechsim_board_inputs *inputs)
{
    g_app.rail_live = 0u;
    if (inputs->digital_in[ARM_CH_ESTOP_STATUS_IN] == MECHSIM_LEVEL_HIGH) {
        g_app.rail_live = 1u;
    }
}

/* FW-068: with the motor rail cut no step reaches a motor, so the profiles end at once rather than decelerating. */
static void supervise_estop(void)
{
    if ((g_app.rail_live == 0u)
        && ((g_app.state == ARM_STATE_HOMING) || (g_app.state == ARM_STATE_READY)
            || (g_app.state == ARM_STATE_MOVING))) {
        enter_fault(ARM_FAULT_ESTOP);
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

static uint8_t drivers_enabled(void)
{
    if ((g_app.state == ARM_STATE_HOMING) || (g_app.state == ARM_STATE_READY) || (g_app.state == ARM_STATE_MOVING)) {
        return 1u;
    }
    return 0u;
}

static void write_joint(mechsim_board_outputs *outputs, uint32_t index, uint32_t step_ch, uint32_t dir_ch, uint32_t en_ch)
{
    uint8_t enable = ARM_ENABLE_INACTIVE_LEVEL;
    if (drivers_enabled() != 0u) {
        enable = ARM_ENABLE_ACTIVE_LEVEL;
    }
    outputs->step_count[step_ch] = g_app.joint[index].steps_this_tick;
    outputs->digital_out[dir_ch] = g_app.joint[index].direction_level;
    outputs->digital_out[en_ch] = enable;
}

/* FW-067 (round 8 ruling 2): both power-off brakes are released exactly while the drivers are enabled; NOT_HOMED and
 * FAULT always engage them, and a cut rail engages them whatever the outputs. */
static void write_brakes(mechsim_board_outputs *outputs)
{
    uint8_t release = MECHSIM_LEVEL_LOW;
    if (drivers_enabled() != 0u) {
        release = MECHSIM_LEVEL_HIGH;
    }
    outputs->digital_out[ARM_CH_SHOULDER_BRAKE_OUT] = release;
    outputs->digital_out[ARM_CH_ELBOW_BRAKE_OUT] = release;
    if (release != MECHSIM_LEVEL_HIGH) {
        g_app.brake_released_ticks = 0u;
    } else if (g_app.brake_released_ticks < ARM_BRAKE_RELEASE_WAIT_TICKS) {
        g_app.brake_released_ticks = g_app.brake_released_ticks + 1u;
    }
}

/* FW-068: toggles every ARM_HEARTBEAT_PERIOD_TICKS ticks from init, first on the first tick; held low in FAULT so the
 * watchdog drops the rail, and restarted from its first toggle when FAULT is left (the gantry's FW-025). */
static void update_heartbeat(void)
{
    if (g_app.state == ARM_STATE_FAULT) {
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
    if (g_app.heartbeat_ticks >= (uint32_t)ARM_HEARTBEAT_PERIOD_TICKS) {
        g_app.heartbeat_ticks = 0u;
    }
}

static void drain_queues(mechsim_board_outputs *outputs)
{
    uint32_t sent = 0u;
    uint32_t logged = 0u;
    while ((g_app.tx_count > 0u) && (sent < (uint32_t)MECHSIM_UART_TX_BYTES)) {
        outputs->uart_tx[sent] = g_app.tx_queue[g_app.tx_head];
        g_app.tx_head = (g_app.tx_head + 1u) % (uint32_t)ARM_TX_QUEUE_BYTES;
        g_app.tx_count = g_app.tx_count - 1u;
        sent = sent + 1u;
    }
    while ((g_app.event_count > 0u) && (logged < (uint32_t)MECHSIM_EVENT_LOG_COUNT)) {
        outputs->event_log[logged] = g_app.event_queue[g_app.event_head];
        g_app.event_head = (g_app.event_head + 1u) % (uint32_t)ARM_EVENT_QUEUE_COUNT;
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
    g_app.state = ARM_STATE_NOT_HOMED;
    g_app.heartbeat = MECHSIM_LEVEL_LOW;
    g_app.limits.accel_q16 = accel_to_q16(ARM_MAX_ACCEL_URAD_S2);
    g_app.limits.speed_q16 = speed_to_q16(ARM_MAX_SPEED_URAD_S);
    g_app.limits.homing_speed_q16 = speed_to_q16(ARM_HOMING_SPEED_URAD_S);
    g_app.limits.homing_max_q16[ARM_JOINT_SHOULDER] = (int64_t)urad_to_steps(ARM_HOMING_MAX_SHOULDER_URAD) * Q16_ONE;
    g_app.limits.homing_max_q16[ARM_JOINT_ELBOW] = (int64_t)urad_to_steps(ARM_HOMING_MAX_ELBOW_URAD) * Q16_ONE;
    g_app.limits.backoff_max_q16[ARM_JOINT_SHOULDER] =
        (int64_t)urad_to_steps(ARM_HOMING_BACKOFF_SHOULDER_URAD) * Q16_ONE;
    g_app.limits.backoff_max_q16[ARM_JOINT_ELBOW] = (int64_t)urad_to_steps(ARM_HOMING_BACKOFF_ELBOW_URAD) * Q16_ONE;
    g_app.limits.origin_urad[ARM_JOINT_SHOULDER] = (int64_t)ARM_SHOULDER_HOME_URAD;
    g_app.limits.origin_urad[ARM_JOINT_ELBOW] = (int64_t)ARM_ELBOW_HOME_URAD;
    g_app.limits.origin_steps[ARM_JOINT_SHOULDER] = urad_to_steps(ARM_SHOULDER_HOME_URAD);
    g_app.limits.origin_steps[ARM_JOINT_ELBOW] = urad_to_steps(ARM_ELBOW_HOME_URAD);
    g_app.limits.mismatch_counts = ((int64_t)ARM_ENCODER_MISMATCH_URAD * (int64_t)ARM_COUNTS_PER_JOINT_REV
                                       * NRAD_PER_URAD)
        / (int64_t)ARM_TWO_PI_NRAD;
    for (index = 0u; index < ARM_JOINT_COUNT; index = index + 1u) {
        g_app.joint[index].direction_level = ARM_DIR_NEGATIVE_LEVEL;
        g_app.joint[index].accel_q16 = g_app.limits.accel_q16;
        g_app.joint[index].speed_q16 = g_app.limits.speed_q16;
    }
}

void mechsim_app_tick(const mechsim_board_inputs *inputs, mechsim_board_outputs *outputs)
{
    uint32_t index;
    g_app.tick_fault = ARM_FAULT_NONE;
    for (index = 0u; index < ARM_JOINT_COUNT; index = index + 1u) {
        g_app.joint[index].steps_this_tick = 0u;
    }
    clear_outputs(outputs);
    accumulate_encoders(inputs);
    read_rail(inputs);
    start_pending();
    solve_step();
    receive_bytes(inputs);
    supervise_estop();
    if ((g_app.state == ARM_STATE_MOVING) || (g_app.state == ARM_STATE_READY)) {
        supervise_encoders();
    }
    if (g_app.state == ARM_STATE_HOMING) {
        run_homing(inputs);
    } else if (g_app.state == ARM_STATE_MOVING) {
        run_moving();
    }
    if ((g_app.state == ARM_STATE_READY) || (g_app.state == ARM_STATE_MOVING)) {
        g_app.status_ticks = g_app.status_ticks + 1u;
        if (g_app.status_ticks >= (uint32_t)ARM_STATUS_PERIOD_TICKS) {
            g_app.status_ticks = 0u;
            send_joints();
        }
    }
    write_joint(outputs, ARM_JOINT_SHOULDER, MECHSIM_CH_SHOULDER_DRIVER_STEP, MECHSIM_CH_SHOULDER_DRIVER_DIR,
        MECHSIM_CH_SHOULDER_DRIVER_ENABLE);
    write_joint(outputs, ARM_JOINT_ELBOW, MECHSIM_CH_ELBOW_DRIVER_STEP, MECHSIM_CH_ELBOW_DRIVER_DIR,
        MECHSIM_CH_ELBOW_DRIVER_ENABLE);
    write_brakes(outputs);
    drain_queues(outputs);
    update_heartbeat();
    if (g_app.state == ARM_STATE_FAULT) {
        outputs->fault_code = g_app.latched_fault;
    } else {
        outputs->fault_code = g_app.tick_fault;
    }
    outputs->digital_out[ARM_CH_HEARTBEAT_OUT] = g_app.heartbeat;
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
