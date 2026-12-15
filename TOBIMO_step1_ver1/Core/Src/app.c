#include "app.h"
#include "board.h"
#include "encoder_speed.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef LEFT_MOTOR_ENCODER_CPR
#define LEFT_MOTOR_ENCODER_CPR 0
#endif
#ifndef RIGHT_MOTOR_ENCODER_CPR
#define RIGHT_MOTOR_ENCODER_CPR 0
#endif

_Static_assert(LEFT_MOTOR_ENCODER_CPR >= 0 && LEFT_MOTOR_ENCODER_CPR <= UINT16_MAX,
               "LEFT_MOTOR_ENCODER_CPR must fit uint16_t");
_Static_assert(RIGHT_MOTOR_ENCODER_CPR >= 0 && RIGHT_MOTOR_ENCODER_CPR <= UINT16_MAX,
               "RIGHT_MOTOR_ENCODER_CPR must fit uint16_t");

enum {
    WHEEL_REST_MS = 150,
    QDD_POLL_MS = 50,
    QDD_CONFIG_MAX_AGE_MS = 600,
    QDD_FRAME_MS = 10,
    QDD_FEEDBACK_MS = 40,
    QDD_STOP_MS = 200,
    QDD_TIMEOUT_MIN = 1000,  /* 50 ms, in EL05 50-us ticks */
    QDD_TIMEOUT_MAX = 3000,  /* 150 ms */
};

typedef struct {
    uint32_t mode_at;
    uint32_t timeout_at;
    uint32_t timeout_ticks;
    uint32_t feedback_at;
    bool motion_mode;
    bool running;
    bool fault;
} QddState;

static const uint8_t motor_id[SIDE_COUNT] = {1, 2};
static const uint32_t encoder_mask[SIDE_COUNT] = {UINT32_MAX, UINT16_MAX};
static QddState qdd[SIDE_COUNT];
static Bench bench;
static uint32_t counts[SIDE_COUNT], moved_at[SIDE_COUNT];
static EncoderSpeed motor_speed[SIDE_COUNT];
static int32_t jog_peak_rpm_x10[SIDE_COUNT];
static bool jog_peak_valid[SIDE_COUNT];
static uint32_t last_poll, last_qdd_frame, qdd_started, stop_started;
static unsigned poll_index;
static int driven_qdd = -1;
static int stopping_qdd = -1;

static void reset_motor_speed(Side side, uint16_t counts_per_rev, uint32_t now)
{
    encoder_speed_init(&motor_speed[side], counts_per_rev, encoder_mask[side], counts[side], now);
    jog_peak_valid[side] = false;
}

static uint32_t rpm_magnitude(int32_t rpm_x10)
{
    return (uint32_t)(rpm_x10 < 0 ? -(int64_t)rpm_x10 : rpm_x10);
}

static void read_motor_replies(uint32_t now)
{
    El05Frame frame;
    for (unsigned received = 0; received < 3 && board_can_receive(&frame); ++received) {
        for (unsigned side = 0; side < SIDE_COUNT; ++side) {
            QddState *state = &qdd[side];
            uint32_t value;
            if (el05_read_reply(&frame, motor_id[side], EL05_MODE_REGISTER, &value)) {
                state->motion_mode = (value & 0xffu) == 0;
                state->mode_at = now;
            } else if (el05_read_reply(&frame, motor_id[side], EL05_TIMEOUT_REGISTER, &value)) {
                state->timeout_ticks = value;
                state->timeout_at = now;
            } else if ((frame.identifier >> 24) == 2u &&
                       (frame.identifier & 0xffffu) == (((unsigned)motor_id[side] << 8) | EL05_HOST_ID)) {
                state->fault = ((frame.identifier >> 16) & 0x3fu) != 0;
                state->running = ((frame.identifier >> 22) & 0x3u) == 2;
                state->feedback_at = now;
            }
        }
    }
}

static bool qdd_configured(unsigned side, uint32_t now)
{
    const QddState *state = &qdd[side];
    return state->motion_mode && now - state->mode_at < QDD_CONFIG_MAX_AGE_MS &&
           now - state->timeout_at < QDD_CONFIG_MAX_AGE_MS &&
           state->timeout_ticks >= QDD_TIMEOUT_MIN && state->timeout_ticks <= QDD_TIMEOUT_MAX &&
           !state->fault && board_can_healthy();
}

static void poll_qdd_config(uint32_t now)
{
    if (now - last_poll >= QDD_POLL_MS) {
        last_poll = now;
        const uint8_t node = motor_id[poll_index / 2];
        const uint16_t reg = (poll_index % 2) ? EL05_TIMEOUT_REGISTER : EL05_MODE_REGISTER;
        const El05Frame frame = el05_read(node, reg);
        (void)board_can_send(&frame);
        poll_index = (poll_index + 1) % (2 * SIDE_COUNT);
    }
}

static void update_qdd(uint32_t now, const BenchOutputs *out)
{
    int requested = -1;
    for (unsigned side = 0; side < SIDE_COUNT; ++side) {
        if (out->qdd_millinewton_m[side]) {
            requested = (int)side;
        }
    }
    if (requested < 0 && driven_qdd >= 0) {
        stopping_qdd = driven_qdd;
        driven_qdd = -1;
        stop_started = now;
        last_qdd_frame = now - QDD_FRAME_MS;
    }
    if (stopping_qdd >= 0) {
        if (now - stop_started >= QDD_STOP_MS) {
            stopping_qdd = -1;
        } else if (now - last_qdd_frame >= QDD_FRAME_MS) {
            const El05Frame frame = el05_command(4, motor_id[stopping_qdd]);
            (void)board_can_send(&frame);
            last_qdd_frame = now;
        }
        return;
    }
    if (requested < 0) {
        if (bench.action == ACTION_NONE) {
            poll_qdd_config(now);
        }
        return;
    }
    const unsigned side = (unsigned)requested;
    if (driven_qdd < 0) {
        qdd[side].running = false;
        const El05Frame frame = el05_command(3, motor_id[side]);
        if (board_can_send(&frame)) {
            driven_qdd = requested;
            qdd_started = now;
            last_qdd_frame = now;
        } else {
            bench_stop(&bench);
        }
        return;
    }
    if ((now - qdd_started >= QDD_FEEDBACK_MS && !qdd[side].running) ||
        (qdd[side].running && now - qdd[side].feedback_at >= QDD_FEEDBACK_MS)) {
        bench_stop(&bench);
        return;
    }
    if (qdd[side].running && now - last_qdd_frame >= QDD_FRAME_MS) {
        const El05Frame frame = el05_torque(motor_id[side], out->qdd_millinewton_m[side]);
        if (!board_can_send(&frame)) {
            bench_stop(&bench);
        }
        last_qdd_frame = now;
    }
}

static void read_inputs(BenchInputs *inputs, uint32_t now)
{
    uint32_t sample[SIDE_COUNT];
    board_read_inputs(inputs, sample);
    for (unsigned side = 0; side < SIDE_COUNT; ++side) {
        if (counts[side] != sample[side]) {
            moved_at[side] = now;
            counts[side] = sample[side];
        }
        inputs->stationary[side] = now - moved_at[side] >= WHEEL_REST_MS;
        inputs->qdd_verified[side] = qdd_configured(side, now);
        EncoderSpeed *speed = &motor_speed[side];
        if (encoder_speed_update(speed, counts[side], now) && bench.action == ACTION_WHEEL &&
            (unsigned)bench.side == side &&
            (!jog_peak_valid[side] ||
             rpm_magnitude(speed->rpm_x10) > rpm_magnitude(jog_peak_rpm_x10[side]))) {
            jog_peak_rpm_x10[side] = speed->rpm_x10;
            jog_peak_valid[side] = true;
        }
    }
}

static void format_rpm(char out[16], bool valid, int32_t rpm_x10)
{
    if (!valid) {
        memcpy(out, "NA", sizeof "NA");
        return;
    }
    const uint32_t magnitude = rpm_magnitude(rpm_x10);
    snprintf(out, 16, "%s%" PRIu32 ".%" PRIu32, rpm_x10 < 0 ? "-" : "",
             magnitude / 10, magnitude % 10);
}

static void print_status(const BenchInputs *inputs)
{
    char line[128];
    ImuRaw imu;
    snprintf(line, sizeof line, "ARM_SW=%u READY=%u,%u ENC=%" PRIu32 ",%" PRIu32
             " QDD_OK=%u,%u CAN_TIMEOUT=%" PRIu32 ",%" PRIu32 "\r\n",
             (unsigned)inputs->interlock, (unsigned)inputs->ready[0], (unsigned)inputs->ready[1],
             counts[0], counts[1], (unsigned)inputs->qdd_verified[0],
             (unsigned)inputs->qdd_verified[1], qdd[0].timeout_ticks, qdd[1].timeout_ticks);
    board_print(line);
    char rpm[SIDE_COUNT][16], peak[SIDE_COUNT][16];
    for (unsigned side = 0; side < SIDE_COUNT; ++side) {
        format_rpm(rpm[side], motor_speed[side].valid, motor_speed[side].rpm_x10);
        format_rpm(peak[side], jog_peak_valid[side], jog_peak_rpm_x10[side]);
    }
    snprintf(line, sizeof line, "MOTOR_RPM=%s,%s CPR=%u,%u JOG_PEAK_RPM=%s,%s\r\n",
             rpm[0], rpm[1], (unsigned)motor_speed[0].counts_per_rev,
             (unsigned)motor_speed[1].counts_per_rev, peak[0], peak[1]);
    board_print(line);
    board_print_as5601_status();
    if (!board_read_imu(&imu)) {
        board_print("IMU unavailable\r\n");
        return;
    }
    snprintf(line, sizeof line, "IMU raw ACC=%d,%d,%d GYRO=%d,%d,%d\r\n",
             imu.accel[0], imu.accel[1], imu.accel[2], imu.gyro[0], imu.gyro[1], imu.gyro[2]);
    board_print(line);
}

static void handle_line(const char *line, uint32_t now, const BenchInputs *inputs)
{
    if (strcmp(line, "STOP") == 0) {
        bench_stop(&bench);
        return;
    }
    if (bench.action != ACTION_NONE || stopping_qdd >= 0 || driven_qdd >= 0) {
        return;
    }
    if (strcmp(line, "STATUS") == 0) {
        print_status(inputs);
        return;
    }
    if (strcmp(line, "ARM") == 0) {
        board_print(bench_arm(&bench, now, inputs->interlock) ? "ARMED\r\n" : "INTERLOCK OPEN\r\n");
        return;
    }
    if (strncmp(line, "CPR ", 4) == 0) {
        if ((line[4] == 'L' || line[4] == 'R') && line[5] == ' ' &&
            line[6] >= '0' && line[6] <= '9') {
            char *end;
            const unsigned long cpr = strtoul(line + 6, &end, 10);
            if (!*end && cpr > 0 && cpr <= UINT16_MAX) {
                reset_motor_speed(line[4] == 'L' ? SIDE_LEFT : SIDE_RIGHT, (uint16_t)cpr, now);
                board_print("CPR SET\r\n");
                return;
            }
        }
        board_print("USE: CPR L <1-65535> or CPR R <1-65535>\r\n");
        return;
    }
    if (strlen(line) == 3 && (line[1] == 'L' || line[1] == 'R') &&
        (line[2] == '+' || line[2] == '-')) {
        const Side side = line[1] == 'L' ? SIDE_LEFT : SIDE_RIGHT;
        const int sign = line[2] == '+' ? 1 : -1;
        const Action action = line[0] == 'W' ? ACTION_WHEEL :
                              line[0] == 'S' ? ACTION_SERVO :
                              line[0] == 'Q' ? ACTION_QDD : ACTION_NONE;
        if (bench_start(&bench, action, side, sign, now, inputs)) {
            if (action == ACTION_WHEEL) {
                reset_motor_speed(side, motor_speed[side].counts_per_rev, now);
            }
            return;
        }
        board_print("REJECTED: ARM/Ready/rest/EL05 settings\r\n");
        return;
    }
    board_print("STATUS CPR ARM STOP WL+ WR+ SL+ SR+ QL+ QR+; use + or -\r\n");
}

static void read_console(uint32_t now, const BenchInputs *inputs)
{
    static char line[20];
    static unsigned length;
    static bool discard;
    const int byte = board_read_byte();
    if (byte == -1) {
        return;
    }
    if (byte == -2 || byte == 0x1b) {
        bench_stop(&bench);
        length = 0;
        discard = byte == -2;
        return;
    }
    if (byte == '\r' || byte == '\n') {
        if (!discard && length) {
            line[length] = '\0';
            handle_line(line, now, inputs);
        }
        length = 0;
        discard = false;
    } else if (length + 1 >= sizeof line || byte < ' ' || byte > '~') {
        discard = true;
    } else if (!discard) {
        line[length++] = (char)byte;
    }
}

void app_run(void)
{
    board_init();
    BenchInputs initial_inputs = {0};
    board_read_inputs(&initial_inputs, counts);
    const uint32_t started_at = board_now();
    moved_at[SIDE_LEFT] = moved_at[SIDE_RIGHT] = started_at;
    reset_motor_speed(SIDE_LEFT, LEFT_MOTOR_ENCODER_CPR, started_at);
    reset_motor_speed(SIDE_RIGHT, RIGHT_MOTOR_ENCODER_CPR, started_at);
    board_print("PROT-4 bench / DEC 50/5 / STATUS for inputs\r\n");
    board_print_as5601_status();
    for (;;) {
        BenchInputs inputs = {0};
        uint32_t now = board_now();
        read_motor_replies(now);
        read_inputs(&inputs, now);
        read_console(now, &inputs);
        now = board_now();
        read_inputs(&inputs, now);
        const BenchOutputs outputs = bench_update(&bench, now, &inputs);
        board_apply(&outputs);
        update_qdd(now, &outputs);
        board_watchdog();
    }
}
