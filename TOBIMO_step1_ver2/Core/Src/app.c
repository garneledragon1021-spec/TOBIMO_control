#include "app.h"
#include "board.h"
#include "robot_config.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* maxon ECの静止判定時間と、脚QDDのCAN通信の監視間隔。 */
enum {
    MAXON_REST_MS = 150,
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
    uint32_t current_limit_at;
    bool speed_mode;
    bool current_limit_ok;
    bool running;
    bool fault;
} QddState;

/* EL05のCANノードIDと受信設定のキャッシュ。 */
static const uint8_t qdd_node_id[SIDE_COUNT] = {QDD_LEFT_CAN_ID, QDD_RIGHT_CAN_ID};
static QddState qdd[SIDE_COUNT];

/* maxon ECのエンコーダは左がTIM2の32ビット、右がTIM4の16ビット。 */
static WheelFeedback maxon_feedback[SIDE_COUNT];
static int32_t jog_peak_rpm_x10[SIDE_COUNT];
static bool jog_peak_valid[SIDE_COUNT];

static Bench bench;
/* CANで駆動中・停止送信中の脚を記録する。-1は該当する脚なし。 */
static uint32_t last_poll, last_qdd_frame, qdd_started, stop_started;
static unsigned poll_index;
static int driven_qdd = -1;
static int stopping_qdd = -1;
static bool qdd_enable_sent;

static void reset_maxon_speed(Side side, uint16_t counts_per_rev)
{
    board_reset_encoder_speed(side, counts_per_rev);
    jog_peak_valid[side] = false;
}

static uint32_t rpm_magnitude(int32_t rpm_x10)
{
    return (uint32_t)(rpm_x10 < 0 ? -(int64_t)rpm_x10 : rpm_x10);
}

/* CAN受信を1ループ3フレームに制限し、操作入力と停止判定に処理時間を残す。 */
static void read_qdd_replies(uint32_t now)
{
    El05Frame frame;
    for (unsigned received = 0; received < 3 && board_can_receive(&frame); ++received) {
        for (unsigned side = 0; side < SIDE_COUNT; ++side) {
            if (!qdd_node_id[side]) {
                continue;
            }
            QddState *state = &qdd[side];
            uint32_t value;
            if (el05_read_reply(&frame, qdd_node_id[side], EL05_MODE_REGISTER, &value)) {
                state->speed_mode = (value & 0xffu) == EL05_SPEED_MODE;
                state->mode_at = now;
            } else if (el05_read_reply(&frame, qdd_node_id[side], EL05_TIMEOUT_REGISTER, &value)) {
                state->timeout_ticks = value;
                state->timeout_at = now;
            } else if (el05_read_reply(&frame, qdd_node_id[side], EL05_CURRENT_LIMIT_REGISTER, &value)) {
                float current_limit;
                memcpy(&current_limit, &value, sizeof current_limit);
                state->current_limit_ok = current_limit >= QDD_TEST_CURRENT_A - 0.01f &&
                                          current_limit <= QDD_TEST_CURRENT_A + 0.01f;
                state->current_limit_at = now;
            } else if ((frame.identifier >> 24) == EL05_COMM_FEEDBACK &&
                       (frame.identifier & 0xffffu) == (((unsigned)qdd_node_id[side] << 8) | EL05_HOST_ID)) {
                state->fault = ((frame.identifier >> 16) & 0x3fu) != 0;
                state->running = ((frame.identifier >> 22) & 0x3u) == 2;
                state->feedback_at = now;
            }
        }
    }
}

/* 脚QDDは、直近の設定応答とCANバスの状態を確認した場合だけ許可する。 */
static bool qdd_configured(unsigned side, uint32_t now)
{
    const QddState *state = &qdd[side];
    return qdd_node_id[side] && state->speed_mode && state->current_limit_ok &&
           now - state->current_limit_at < QDD_CONFIG_MAX_AGE_MS &&
           now - state->mode_at < QDD_CONFIG_MAX_AGE_MS &&
           now - state->timeout_at < QDD_CONFIG_MAX_AGE_MS &&
           state->timeout_ticks >= QDD_TIMEOUT_MIN && state->timeout_ticks <= QDD_TIMEOUT_MAX &&
           !state->fault && board_can_healthy();
}

static void poll_qdd_config(uint32_t now)
{
    /* Type 0x11で、速度モード・CANタイムアウト・電流制限を交互に読む。 */
    static const uint16_t registers[] = {
        EL05_MODE_REGISTER, EL05_TIMEOUT_REGISTER, EL05_CURRENT_LIMIT_REGISTER,
    };
    const unsigned register_count = sizeof registers / sizeof registers[0];
    if (now - last_poll >= QDD_POLL_MS) {
        last_poll = now;
        const uint8_t node = qdd_node_id[poll_index / register_count];
        if (node) {
            const El05Frame frame = el05_read(node, registers[poll_index % register_count]);
            (void)board_can_send(&frame);
        }
        poll_index = (poll_index + 1) % (register_count * SIDE_COUNT);
    }
}

/* QCFGはZIPで動作確認済みの停止・モード設定・電流設定・速度設定の手順を使う。
 * 速度ゼロで待機し、CANの通信断保護も設定する。設定の成否はSTATUSで読み戻す。 */
static bool configure_qdd(Side side)
{
    const uint8_t node = qdd_node_id[side];
    if (!node || !board_can_healthy()) {
        return false;
    }
    bench_stop(&bench);
    board_can_cancel_pending();
    qdd[side] = (QddState){0};
    const El05Frame frames[] = {
        el05_command(EL05_COMM_STOP, node),
        el05_write_u8(node, EL05_MODE_REGISTER, EL05_SPEED_MODE),
        el05_write_float(node, EL05_CURRENT_LIMIT_REGISTER, QDD_TEST_CURRENT_A),
        el05_write_u32(node, EL05_TIMEOUT_REGISTER, QDD_TEST_TIMEOUT_TICKS),
        el05_write_float(node, EL05_SPEED_REGISTER, 0.0f),
    };
    board_delay(5);
    for (unsigned i = 0; i < sizeof frames / sizeof frames[0]; ++i) {
        if (!board_can_send(&frames[i])) {
            board_can_cancel_pending();
            return false;
        }
        board_delay(5);
    }
    return true;
}

static void update_qdd(uint32_t now, const BenchOutputs *out)
{
    /* 脚QDDは試験指令を1台ずつ処理し、停止時は保留速度指令を取り消す。 */
    int requested = -1;
    for (unsigned side = 0; side < SIDE_COUNT; ++side) {
        if (out->qdd_speed_rad_s[side] != 0.0f) {
            requested = (int)side;
        }
    }
    if (requested < 0 && driven_qdd >= 0) {
        board_can_cancel_pending();
        stopping_qdd = driven_qdd;
        driven_qdd = -1;
        stop_started = now;
        last_qdd_frame = now - QDD_FRAME_MS;
    }
    if (stopping_qdd >= 0) {
        if (now - stop_started >= QDD_STOP_MS) {
            board_can_cancel_pending();
            stopping_qdd = -1;
        } else if (now - last_qdd_frame >= QDD_FRAME_MS) {
            const El05Frame frame = el05_command(EL05_COMM_STOP, qdd_node_id[stopping_qdd]);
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
    const uint8_t node = qdd_node_id[side];
    if (driven_qdd < 0) {
        /* 過去の速度指令が残っていても、Enableの前にゼロを送る。 */
        const El05Frame frame = el05_write_float(node, EL05_SPEED_REGISTER, 0.0f);
        if (board_can_send(&frame)) {
            driven_qdd = requested;
            qdd_enable_sent = false;
            qdd_started = now;
            last_qdd_frame = now;
        } else {
            bench_stop(&bench);
        }
        return;
    }
    if (!qdd_enable_sent) {
        if (now - qdd_started >= QDD_FEEDBACK_MS) {
            bench_stop(&bench);
        } else if (now - last_qdd_frame >= QDD_FRAME_MS) {
            const El05Frame frame = el05_command(EL05_COMM_ENABLE, node);
            if (board_can_send(&frame)) {
                qdd[side].running = false;
                qdd_enable_sent = true;
                qdd_started = now;
            }
            last_qdd_frame = now;
        }
        return;
    }

    /* Enable応答と連続受信を確認してから、検証済みのType 0x12で速度を送る。 */
    if ((now - qdd_started >= QDD_FEEDBACK_MS && !qdd[side].running) ||
        (qdd[side].running && now - qdd[side].feedback_at >= QDD_FEEDBACK_MS)) {
        bench_stop(&bench);
        return;
    }
    if (qdd[side].running && now - last_qdd_frame >= QDD_FRAME_MS) {
        const El05Frame frame = el05_write_float(node, EL05_SPEED_REGISTER, out->qdd_speed_rad_s[side]);
        if (!board_can_send(&frame)) {
            bench_stop(&bench);
        }
        last_qdd_frame = now;
    }
}

static void read_inputs(BenchInputs *inputs)
{
    board_read_inputs(inputs, maxon_feedback);
    /* ISRのスナップショット取得より後の時刻を使い、時刻差のアンダーフローを防ぐ。 */
    const uint32_t now = board_now();
    for (unsigned side = 0; side < SIDE_COUNT; ++side) {
        /* 左右それぞれの1 ms割込みで計測した値を使い、メインでは計数しない。 */
        const WheelFeedback *feedback = &maxon_feedback[side];
        inputs->maxon_stationary[side] = now - feedback->moved_at >= MAXON_REST_MS;
        inputs->qdd_verified[side] = qdd_configured(side, now);
        const EncoderSpeed *speed = &feedback->speed;
        if (speed->valid && bench.action == ACTION_MAXON_EC &&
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
    /* ENCとMOTOR_RPMはmaxon EC車輪、QDD_OKとCAN_TIMEOUTは脚EL05。 */
    snprintf(line, sizeof line, "ARM_SW=%u ENC=%" PRIu32 ",%" PRIu32
             " QDD_OK=%u,%u CAN_TIMEOUT=%" PRIu32 ",%" PRIu32 "\r\n",
             (unsigned)inputs->interlock, maxon_feedback[0].count, maxon_feedback[1].count, (unsigned)inputs->qdd_verified[0],
             (unsigned)inputs->qdd_verified[1], qdd[0].timeout_ticks, qdd[1].timeout_ticks);
    board_print(line);
    snprintf(line, sizeof line, "QDD_ID=0x%02X,0x%02X MODE_SPEED=%u,%u CURRENT_OK=%u,%u\r\n",
             (unsigned)qdd_node_id[0], (unsigned)qdd_node_id[1],
             (unsigned)qdd[0].speed_mode, (unsigned)qdd[1].speed_mode,
             (unsigned)qdd[0].current_limit_ok, (unsigned)qdd[1].current_limit_ok);
    board_print(line);
    char rpm[SIDE_COUNT][16], peak[SIDE_COUNT][16];
    for (unsigned side = 0; side < SIDE_COUNT; ++side) {
        format_rpm(rpm[side], maxon_feedback[side].speed.valid, maxon_feedback[side].speed.rpm_x10);
        format_rpm(peak[side], jog_peak_valid[side], jog_peak_rpm_x10[side]);
    }
    snprintf(line, sizeof line, "MOTOR_RPM=%s,%s CPR=%u,%u JOG_PEAK_RPM=%s,%s\r\n",
             rpm[0], rpm[1], (unsigned)maxon_feedback[0].speed.counts_per_rev,
             (unsigned)maxon_feedback[1].speed.counts_per_rev, peak[0], peak[1]);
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
    /* STOPは試験中にも受け付け、他のコマンドは待機に戻ってから受け付ける。 */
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
    if (strcmp(line, "QCFG L") == 0 || strcmp(line, "QCFG R") == 0) {
        const Side side = line[5] == 'L' ? SIDE_LEFT : SIDE_RIGHT;
        if (!qdd_node_id[side]) {
            board_print("QDD ID NOT SET - edit robot_config.h\r\n");
        } else if (!inputs->interlock) {
            board_print("INTERLOCK OPEN\r\n");
        } else {
            board_print(configure_qdd(side) ? "QDD CONFIG SENT - check STATUS\r\n"
                                            : "QDD CONFIG SEND ERROR\r\n");
        }
        return;
    }
    if (strncmp(line, "CPR ", 4) == 0) {
        if ((line[4] == 'L' || line[4] == 'R') && line[5] == ' ' &&
            line[6] >= '0' && line[6] <= '9') {
            char *end;
            const unsigned long cpr = strtoul(line + 6, &end, 10);
            if (!*end && cpr > 0 && cpr <= UINT16_MAX) {
                reset_maxon_speed(line[4] == 'L' ? SIDE_LEFT : SIDE_RIGHT, (uint16_t)cpr);
                board_print("CPR SET\r\n");
                return;
            }
        }
        board_print("USE: CPR L <1-65535> or CPR R <1-65535>\r\n");
        return;
    }
    if (strlen(line) == 3 && (line[1] == 'L' || line[1] == 'R') &&
        (line[2] == '+' || line[2] == '-')) {
        /* Wはmaxon EC車輪、Sは股関節サーボ、Qは脚QDD。 */
        const Side side = line[1] == 'L' ? SIDE_LEFT : SIDE_RIGHT;
        const int sign = line[2] == '+' ? 1 : -1;
        const Action action = line[0] == 'W' ? ACTION_MAXON_EC :
                              line[0] == 'S' ? ACTION_SERVO :
                              line[0] == 'Q' ? ACTION_QDD : ACTION_NONE;
        if (bench_start(&bench, action, side, sign, now, inputs)) {
            if (action == ACTION_MAXON_EC) {
                reset_maxon_speed(side, maxon_feedback[side].speed.counts_per_rev);
            }
            return;
        }
        if (action == ACTION_QDD && !inputs->qdd_verified[side]) {
            board_print("REJECTED: QDD ID/mode/current/CAN timeout - check STATUS\r\n");
        } else if (action == ACTION_MAXON_EC && !inputs->maxon_stationary[side]) {
            board_print("REJECTED: maxon EC encoder not stationary\r\n");
        } else {
            board_print("REJECTED: ARM expired or PC0 open\r\n");
        }
        return;
    }
    board_print("STATUS QCFG CPR ARM STOP WL+ WR+ SL+ SR+ QL+ QR+; use + or -\r\n");
}

static void read_console(uint32_t now, const BenchInputs *inputs)
{
    /* CR/LFでコマンドを区切り、EscやUART受信異常では試験を停止する。 */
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
    board_print("TOBIMO ver2 / LPUART1 / STATUS for inputs\r\n");
    board_print_as5601_status();
    for (;;) {
        BenchInputs inputs = {0};
        uint32_t now = board_now();
        read_qdd_replies(now);
        read_inputs(&inputs);
        read_console(now, &inputs);
        /* UART応答送信後の時刻と入力で、出力の期限とPC0を再確認する。 */
        now = board_now();
        read_inputs(&inputs);
        const BenchOutputs outputs = bench_update(&bench, now, &inputs);
        board_apply(&outputs);
        update_qdd(now, &outputs);
        board_watchdog();
    }
}
