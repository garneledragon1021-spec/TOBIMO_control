#include "app.h"
#include "board.h"
#include "robot_config.h"
#include "imu_attitude.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* maxon ECの静止判定時間と、脚QDDのCAN通信の監視間隔。 */
enum {
    MAXON_REST_MS = 150,
    QDD_POLL_MS = 25,
    QDD_CONFIG_MAX_AGE_MS = 600,
    QDD_FRAME_MS = 10,
    QDD_FEEDBACK_MS = 40,
    QDD_STOP_MS = 200,
    QDD_CSP_MS = 2,
    SWITCH_STABLE_MS = 30,
    CONFIG_GAP_MS = 5,
    CONFIG_STEP_COUNT = 5,
};

typedef struct {
    uint32_t mode_at;
    uint32_t timeout_at;
    uint32_t timeout_ticks;
    uint32_t feedback_at;
    uint32_t current_limit_at;
    uint32_t speed_limit_at;
    bool config_sent;
    bool csp_mode;
    bool speed_limit_ok;
    bool position_requested;
    bool position_received;
    float position_rad;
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

typedef struct {
    float step_rad;
    float speed_rad_s;
    float current_a;
} CspJog;

static CspJog jog[SIDE_COUNT];
static bool app_started;
static enum { WAIT_POSITION, PRELOADED, WAIT_ENABLE, SPEED_SET, TRACK } phase;
static float target_rad;
static const char *qdd_result = "IDLE";

/* 起動時にmain.cから呼ぶ。移動方向はUARTから指定するため正の幅だけを受け付ける。 */
bool RobStride_SetCSPJog(uint8_t motor_id, float step_rad,
                         float speed_limit_rad_s, float current_limit_a)
{
    if (app_started || !motor_id ||
        !(step_rad > 0 && step_rad <= QDD_MAX_STEP_RAD) ||
        !(speed_limit_rad_s > 0 && speed_limit_rad_s <= QDD_MAX_SPEED_RAD_S) ||
        !(current_limit_a > 0 && current_limit_a <= QDD_MAX_CURRENT_A)) {
        return false;
    }
    for (unsigned side = 0; side < SIDE_COUNT; ++side) {
        if (qdd_node_id[side] == motor_id) {
            jog[side] = (CspJog){step_rad, speed_limit_rad_s, current_limit_a};
            return true;
        }
    }
    return false;
}

/* QTESTは通常のARMとは排他。起動時・STOP後は必ず通常モード。 */
typedef struct {
    float offset[2];
    uint32_t delay[2];
} CspCycle;
static CspCycle cycles[SIDE_COUNT];
static struct {
    enum { NORMAL_MODE, NEED_RELEASE, RELEASED, PRESSING, SETTING, VERIFYING, CYCLING } mode;
    Side side;
    unsigned config_index;
    unsigned point;
    uint32_t since;
    uint32_t point_at;
} test;

bool RobStride_SetCSPCycle(uint8_t motor_id, QddAngleDelay first, QddAngleDelay second)
{
    const float scale = 3.14159265f / 180.0f;
    const float a = first.degrees * scale, b = second.degrees * scale;
    if (app_started || !motor_id || !first.delay_ms || !second.delay_ms ||
        !(a >= -QDD_MAX_STEP_RAD && a <= QDD_MAX_STEP_RAD) ||
        !(b >= -QDD_MAX_STEP_RAD && b <= QDD_MAX_STEP_RAD) ||
        !(a - b >= -QDD_MAX_STEP_RAD && a - b <= QDD_MAX_STEP_RAD)) {
        return false;
    }
    for (unsigned i = 0; i < SIDE_COUNT; ++i) {
        if (qdd_node_id[i] == motor_id) {
            cycles[i] = (CspCycle){{a, b}, {first.delay_ms, second.delay_ms}};
            return true;
        }
    }
    return false;
}

/* UART表示は停止指令の後に回し、出力停止を待たせない。 */
static bool report_exit;

static void leave_test(void)
{
    if (test.mode != NORMAL_MODE) {
        report_exit = true;
        if (test.mode == SETTING || test.mode == VERIFYING) {
            board_can_cancel_pending();
            qdd[test.side].config_sent = false;
        }
    }
    bench_stop(&bench);
    test.mode = NORMAL_MODE;
}

static void require_release(uint32_t now)
{
    test.mode = NEED_RELEASE;
    test.since = now;
}

static bool within_limit(float value, float expected, float tolerance)
{
    const float delta = value - expected;
    return delta >= -tolerance && delta <= tolerance;
}

static float float_from_bits(uint32_t bits)
{
    float result;
    memcpy(&result, &bits, sizeof result);
    return result;
}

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
            if (RobStride_ReadReply(&frame, qdd_node_id[side], EL05_MODE_REGISTER, &value)) {
                state->csp_mode = (value & 0xffu) == EL05_CSP_MODE;
                state->mode_at = now;
            } else if (RobStride_ReadReply(&frame, qdd_node_id[side], EL05_TIMEOUT_REGISTER, &value)) {
                state->timeout_ticks = value;
                state->timeout_at = now;
            } else if (RobStride_ReadReply(&frame, qdd_node_id[side], EL05_CURRENT_LIMIT_REGISTER, &value)) {
                const float current = float_from_bits(value);
                state->current_limit_ok = current > 0 &&
                    within_limit(current, jog[side].current_a, 0.001f);
                state->current_limit_at = now;
            } else if (RobStride_ReadReply(&frame, qdd_node_id[side], EL05_SPEED_LIMIT_REGISTER, &value)) {
                const float speed = float_from_bits(value);
                state->speed_limit_ok = speed > 0 &&
                    within_limit(speed, jog[side].speed_rad_s, 0.001f);
                state->speed_limit_at = now;
            } else if (driven_qdd == (int)side && phase == WAIT_POSITION &&
                       state->position_requested && RobStride_ReadReply(&frame, qdd_node_id[side], EL05_MECH_POS_REGISTER, &value)) {
                state->position_rad = float_from_bits(value);
                state->position_received = RobStride_IsFinite(state->position_rad);
            } else if ((frame.identifier >> 24) == EL05_COMM_FEEDBACK &&
                       (frame.identifier & 0xffffu) == (((unsigned)qdd_node_id[side] << 8) | EL05_HOST_ID)) {
                /* 異常を保持し、正常フレームで上書きしない。再確認はQCFGから行う。 */
                state->fault |= ((frame.identifier >> 16) & 0x3fu) != 0;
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
    return qdd_node_id[side] && state->config_sent && state->csp_mode &&
           state->current_limit_ok && state->speed_limit_ok &&
           now - state->speed_limit_at < QDD_CONFIG_MAX_AGE_MS &&
           now - state->current_limit_at < QDD_CONFIG_MAX_AGE_MS &&
           now - state->mode_at < QDD_CONFIG_MAX_AGE_MS &&
           now - state->timeout_at < QDD_CONFIG_MAX_AGE_MS &&
           state->timeout_ticks == QDD_TEST_TIMEOUT_TICKS &&
           !state->fault && board_can_healthy();
}

static const uint16_t config_regs[] = {
    EL05_MODE_REGISTER, EL05_TIMEOUT_REGISTER, EL05_CURRENT_LIMIT_REGISTER, EL05_SPEED_LIMIT_REGISTER,
};
enum { CONFIG_REG_COUNT = sizeof config_regs / sizeof config_regs[0] };

static void poll_qdd_config(uint32_t now)
{
    if (test.mode == SETTING) {
        return;  /* 設定書込みと照会を同じ送信枠で競合させない。 */
    }
    if (now - last_poll >= QDD_POLL_MS) {
        last_poll = now;
        /* 左右を交互に扱う。各IDへの照会間隔は通常50 msで、100 msの監視期間内。 */
        const uint8_t node = qdd_node_id[poll_index % SIDE_COUNT];
        if (node) {
            (void)RobStride_ReadParam(node, config_regs[poll_index / SIDE_COUNT]);
        }
        poll_index = (poll_index + 1) % (CONFIG_REG_COUNT * SIDE_COUNT);
    }
}

/* 手動のQCFGとPC0試験で書き込む内容を共通化。ここではEnableしない。 */
static bool write_config_step(Side side, unsigned index)
{
    const uint8_t id = qdd_node_id[side];
    switch (index) {
    case 0: return RobStride_Stop(id);
    case 1: return RobStride_WriteParamU8(id, EL05_MODE_REGISTER, EL05_CSP_MODE);
    case 2: return RobStride_WriteParamFloat(id, EL05_CURRENT_LIMIT_REGISTER, jog[side].current_a);
    case 3: return RobStride_WriteParamU32(id, EL05_TIMEOUT_REGISTER, QDD_TEST_TIMEOUT_TICKS);
    case 4: return RobStride_WriteParamFloat(id, EL05_SPEED_LIMIT_REGISTER, jog[side].speed_rad_s);
    default: return false;
    }
}

static bool prepare_config(Side side)
{
    bench_stop(&bench);
    board_can_cancel_pending();
    qdd[side] = (QddState){0};
    return qdd_node_id[side] && jog[side].step_rad > 0 && board_can_healthy();
}

static bool configure_qdd(Side side)
{
    if (!prepare_config(side)) {
        return false;
    }
    for (unsigned i = 0; i < CONFIG_STEP_COUNT; ++i) {
        board_delay(CONFIG_GAP_MS);
        board_watchdog();
        read_qdd_replies(board_now());
        BenchInputs in = {0};
        board_read_inputs(&in, maxon_feedback);
        if (!in.interlock || !board_can_healthy() || !write_config_step(side, i)) {
            board_can_cancel_pending();
            qdd_result = "CONFIG_ERROR";
            return false;
        }
    }
    qdd[side].config_sent = true;
    last_poll = board_now();
    qdd_result = "CHECK_READBACK";
    return true;
}

/* UARTで選択した側だけをPC0で動かす。待機中も受信、停止判定、IWDGを継続。 */
static void update_test(uint32_t now, const BenchInputs *in)
{
    if (test.mode == NORMAL_MODE || stopping_qdd >= 0) return;
    const Side side = test.side;
    if (!in->interlock) {
        if (test.mode == NEED_RELEASE) {
            if (now - test.since >= SWITCH_STABLE_MS) {
                test.mode = RELEASED;
                board_print("QTEST READY / HOLD PC0\r\n");
            }
        } else if (test.mode != RELEASED) {
            if (test.mode == SETTING || test.mode == VERIFYING) {
                board_can_cancel_pending();
                qdd[side].config_sent = false;
            }
            require_release(now);
        }
        return;  /* bench_updateも同じ周回でPC0解放を検出する。 */
    }

    switch (test.mode) {
    case NEED_RELEASE:
        test.since = now;
        break;
    case RELEASED:
        test.mode = PRESSING;
        test.since = now;
        break;
    case PRESSING:
        if (now - test.since < SWITCH_STABLE_MS) break;
        if (!prepare_config(side)) {
            qdd_result = "CAN_ERROR";
            require_release(now);
            break;
        }
        test.config_index = 0;
        test.mode = SETTING;
        test.since = now;
        break;
    case SETTING:
        if (now - test.since < CONFIG_GAP_MS) break;
        if (!board_can_healthy() || !write_config_step(side, test.config_index)) {
            board_can_cancel_pending();
            qdd_result = "CONFIG_ERROR";
            require_release(now);
            break;
        }
        test.since = now;
        if (++test.config_index == CONFIG_STEP_COUNT) {
            qdd[side].config_sent = true;
            test.mode = VERIFYING;
            qdd_result = "CHECK_READBACK";
            last_poll = now;
        }
        break;
    case VERIFYING:
        if (now - test.since >= QDD_CONFIG_MAX_AGE_MS || qdd[side].fault || !board_can_healthy()) {
            qdd_result = "VERIFY_FAILED";
            qdd[side].config_sent = false;
            require_release(now);
        } else if (in->qdd_verified[side]) {
            /* 新たな押下を1回限りの開始許可に変換し、この場で消費する。 */
            if (bench_arm(&bench, now, in->interlock) &&
                bench_start(&bench, ACTION_QDD_CYCLE, side, 1, now, in)) {
                test.mode = CYCLING;
            } else {
                bench_stop(&bench);
                require_release(now);
            }
        }
        break;
    case CYCLING:
    case NORMAL_MODE:
        break;
    }
}

/* 保留している位置指令を破棄し、停止フレームを一定期間再送する。 */
static void stop_qdd(uint32_t now, const char *reason)
{
    bench_stop(&bench);
    board_can_cancel_pending();
    if (test.mode != NORMAL_MODE) require_release(now);
    stopping_qdd = driven_qdd;
    driven_qdd = -1;
    stop_started = now;
    last_qdd_frame = now - QDD_FRAME_MS;
    qdd_result = reason;
    if (stopping_qdd >= 0) {
        qdd[stopping_qdd].running = false;
        if (RobStride_Stop(qdd_node_id[stopping_qdd])) {
            last_qdd_frame = now;
        }
    }
}

/* 単発・往復とも開始時のmechPosを基準にする。角度を累積しない。 */
static void update_qdd(uint32_t now, const BenchOutputs *out)
{
    if (stopping_qdd >= 0) {
        if (now - stop_started >= QDD_STOP_MS) {
            board_can_cancel_pending();
            stopping_qdd = -1;
        } else if (now - last_qdd_frame >= QDD_FRAME_MS) {
            (void)RobStride_Stop(qdd_node_id[stopping_qdd]);
            last_qdd_frame = now;
        }
        return;
    }

    int requested = -1;
    for (unsigned i = 0; i < SIDE_COUNT; ++i) {
        if (out->qdd_jog_sign[i]) {
            requested = (int)i;
        }
    }
    if (driven_qdd >= 0 && driven_qdd != requested) {
        stop_qdd(now, phase == TRACK ? "STOP_REQUESTED" : "ABORTED");
        return;
    }
    if (requested < 0) {
        if (bench.action == ACTION_NONE) {
            poll_qdd_config(now);
        }
        return;
    }

    const uint8_t id = qdd_node_id[requested];
    QddState *state = &qdd[requested];
    if (driven_qdd < 0) {
        driven_qdd = requested;
        phase = WAIT_POSITION;
        state->position_requested = false;
        state->position_received = false;
        qdd_started = now;
        qdd_result = "READ_POSITION";
        /* 待機時のパラメータ読出しが保留中なら取り消し、次の周期で読出す。 */
        board_can_cancel_pending();
        last_qdd_frame = now;
        return;
    }

    bool sent;
    switch (phase) {
    case WAIT_POSITION:
        if (now - qdd_started >= QDD_FEEDBACK_MS) {
            stop_qdd(now, "NO_MECH_POS");
            return;
        }
        if (now - last_qdd_frame < QDD_CSP_MS) {
            return;
        }
        if (!state->position_received) {
            if (state->position_requested) {
                return;  /* 同じ読出しを重ねず、応答またはタイムアウトまで待つ。 */
            }
            sent = RobStride_ReadParam(id, EL05_MECH_POS_REGISTER);
            state->position_requested = sent;
        } else {
            const float start = state->position_rad;
            test.point = 0;
            target_rad = start + (test.mode == CYCLING ? cycles[requested].offset[0] :
                                  out->qdd_jog_sign[requested] * jog[requested].step_rad);
            if (!RobStride_IsFinite(target_rad) ||
                !within_limit(target_rad, start, QDD_MAX_STEP_RAD + 0.00001f)) {
                stop_qdd(now, "INVALID_TARGET");
                return;
            }
            /* Enable前に旧目標を実測した現在位置で置き換える。 */
            sent = RobStride_SetPositionCSP(id, start);
            phase = PRELOADED;
        }
        break;
    case PRELOADED:
        if (now - last_qdd_frame < 5u) {
            return;
        }
        state->running = false;
        sent = RobStride_Enable(id);
        qdd_started = now;
        phase = WAIT_ENABLE;
        break;
    case WAIT_ENABLE:
        if (now - qdd_started >= QDD_FEEDBACK_MS) {
            stop_qdd(now, "NO_ENABLE_REPLY");
            return;
        }
        if (!state->running || now - last_qdd_frame < QDD_CSP_MS) {
            return;
        }
        /* EL05のCSP手順に従いEnable後も速度上限を明示してから位置を送る。 */
        sent = RobStride_WriteParamFloat(id, EL05_SPEED_LIMIT_REGISTER, jog[requested].speed_rad_s);
        phase = SPEED_SET;
        break;
    case SPEED_SET:
    case TRACK:
        if (!state->running || now - state->feedback_at >= QDD_FEEDBACK_MS) {
            stop_qdd(now, "LOST_FEEDBACK");
            return;
        }
        if (now - last_qdd_frame < QDD_CSP_MS) {
            return;
        }
        if (test.mode == CYCLING) {
            const CspCycle *cycle = &cycles[requested];
            if (phase == SPEED_SET) {
                test.point_at = now;
                last_poll = now;
                poll_index = 0;
            } else if (now - last_poll >= QDD_POLL_MS) {
                /* 長時間保持中も4項目の読戻しを継続。位置送信と同じ枠を使い分ける。 */
                sent = RobStride_ReadParam(id, config_regs[poll_index]);
                poll_index = (poll_index + 1u) % CONFIG_REG_COUNT;
                last_poll = now;
                break;
            } else if (now - test.point_at >= cycle->delay[test.point]) {
                test.point ^= 1u;
                test.point_at = now;
                target_rad = state->position_rad + cycle->offset[test.point];
                if (!RobStride_IsFinite(target_rad) ||
                    !within_limit(target_rad, state->position_rad, QDD_MAX_STEP_RAD + 0.00001f)) {
                    stop_qdd(now, "INVALID_TARGET");
                    return;
                }
            }
        }
        sent = RobStride_SetPositionCSP(id, target_rad);
        phase = TRACK;
        qdd_result = "CSP_SENT";
        break;
    default:
        stop_qdd(now, "STATE_ERROR");
        return;
    }
    last_qdd_frame = now;
    if (!sent) {
        stop_qdd(now, "TX_FAILED");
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

static ImuAttitude attitude;
static uint32_t imu_poll_at, imu_stream_at;
static bool imu_stream;
static bool imu_x_active;
static uint32_t imu_x_at;
static float imu_x_velocity, imu_x_position;

static void print_attitude(uint32_t now)
{
    char line[128];
    if (!attitude.calibrated || !attitude.valid || now - attitude.last_ms > 75u) {
        snprintf(line, sizeof line, "IMU ATTITUDE INVALID CAL=%u/%u\r\n", attitude.calibration_count,
                 (unsigned)IMU_CALIBRATION_SAMPLES);
    } else {
        snprintf(line, sizeof line,
                 "IMU ROLL_CDEG=%ld PITCH_CDEG=%ld GYRO_CDPS=%ld,%ld,%ld ACC_USED=%u\r\n",
                 (long)(attitude.roll_deg * 100.0f), (long)(attitude.pitch_deg * 100.0f),
                 (long)(attitude.gyro_dps[0] * 100.0f), (long)(attitude.gyro_dps[1] * 100.0f),
                 (long)(attitude.gyro_dps[2] * 100.0f), (unsigned)attitude.accel_used);
    }
    board_print(line);
    if (attitude.valid && now - attitude.last_ms <= 75u) {
        snprintf(line, sizeof line, "IMU ACC_RAW=%d,%d,%d ACC_MG=%ld,%ld,%ld\r\n",
                 attitude.accel_raw[0], attitude.accel_raw[1], attitude.accel_raw[2],
                 (long)(attitude.accel_g[0]*1000.0f), (long)(attitude.accel_g[1]*1000.0f),
                 (long)(attitude.accel_g[2]*1000.0f));
        board_print(line);
        if (imu_x_active) {
            snprintf(line, sizeof line, "IMU X_VEL_MMPS=%ld X_POS_MM=%ld\r\n",
                     (long)(imu_x_velocity*1000.0f), (long)(imu_x_position*1000.0f));
            board_print(line);
        }
    }
}

static void update_attitude(uint32_t now, const BenchInputs *inputs)
{
    /* 既存のCAN駆動・停止試験中はブロッキングI2C/UARTを追加しない。 */
    if (inputs->interlock || test.mode != NORMAL_MODE || bench.action != ACTION_NONE ||
        driven_qdd >= 0 || stopping_qdd >= 0) {
        attitude.valid = false;
        imu_x_active = false;
        return;
    }
    if (now - imu_poll_at < IMU_SAMPLE_MS) return;
    imu_poll_at = now;
    ImuRaw raw;
    bool ready;
    if (board_read_imu_fresh(&raw, &ready)) {
        if (ready) {
            const uint32_t sampled = board_now();
            imu_attitude_update(&attitude, raw.accel, raw.gyro, sampled);
            if (imu_x_active) {
                const uint32_t elapsed = sampled - imu_x_at;
                imu_x_at = sampled;
                if (elapsed > 75u || !attitude.valid ||
                    attitude.pitch_deg > 3.0f || attitude.pitch_deg < -3.0f ||
                    attitude.roll_deg > 3.0f || attitude.roll_deg < -3.0f) {
                    imu_x_active = false;
                    board_print("IMU X STOP: TILT OR DATA GAP\r\n");
                } else {
                    const float dt = elapsed * 0.001f;
                    imu_x_velocity += attitude.accel_g[0] * 9.80665f * dt;
                    imu_x_position += imu_x_velocity * dt;
                    /* Bound conversion to signed millimetres in diagnostic output. */
                    if (imu_x_position > 2000000.0f || imu_x_position < -2000000.0f ||
                        imu_x_velocity > 2000000.0f || imu_x_velocity < -2000000.0f) {
                        imu_x_active = false;
                    }
                }
            }
        } else if (now - attitude.last_ms > 75u) {
            attitude.valid = false;
            imu_x_active = false;
        }
    } else {
        attitude.valid = false;
        imu_x_active = false;
        if (!attitude.calibrated) imu_attitude_calibrate(&attitude, attitude.level_calibration);
    }
    if (imu_stream && now - imu_stream_at >= 100u) {
        imu_stream_at = now;
        print_attitude(board_now());
    }
}

static void print_status(const BenchInputs *inputs)
{
    char line[128];
    ImuRaw imu;
    board_print(test.mode == NORMAL_MODE ? "MODE=NORMAL\r\n" :
                test.side == SIDE_LEFT ? "MODE=QTEST L\r\n" : "MODE=QTEST R\r\n");
    /* ENCとMOTOR_RPMはmaxon EC車輪、QDD_OKとCAN_TIMEOUTは脚EL05。 */
    snprintf(line, sizeof line, "ARM_SW=%u ENC=%" PRIu32 ",%" PRIu32
             " QDD_OK=%u,%u CAN_TIMEOUT=%" PRIu32 ",%" PRIu32 "\r\n",
             (unsigned)inputs->interlock, maxon_feedback[0].count, maxon_feedback[1].count, (unsigned)inputs->qdd_verified[0],
             (unsigned)inputs->qdd_verified[1], qdd[0].timeout_ticks, qdd[1].timeout_ticks);
    board_print(line);
    snprintf(line, sizeof line, "QDD_ID=0x%02X,0x%02X MODE_CSP=%u,%u CURRENT_OK=%u,%u\r\n",
             (unsigned)qdd_node_id[0], (unsigned)qdd_node_id[1],
             (unsigned)qdd[0].csp_mode, (unsigned)qdd[1].csp_mode,
             (unsigned)qdd[0].current_limit_ok, (unsigned)qdd[1].current_limit_ok);
    board_print(line);
    snprintf(line, sizeof line, "SPEED_LIMIT_OK=%u,%u FAULT=%u,%u CAN_OK=%u QDD_LAST=%s\r\n",
             (unsigned)qdd[0].speed_limit_ok, (unsigned)qdd[1].speed_limit_ok,
             (unsigned)qdd[0].fault, (unsigned)qdd[1].fault, (unsigned)board_can_healthy(), qdd_result);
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
    print_attitude(board_now());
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
        leave_test();
        return;
    }
    if (bench.action != ACTION_NONE || stopping_qdd >= 0 || driven_qdd >= 0) {
        return;
    }
    if (strcmp(line, "STATUS") == 0) {
        print_status(inputs);
        return;
    }
    if (strcmp(line, "IMU OFF") == 0) {
        imu_stream = false;
        imu_x_active = false;
        board_print("IMU STREAM OFF\r\n");
        return;
    }
    if (strcmp(line, "IMU ON") == 0 || strcmp(line, "IMU CAL") == 0 ||
        strcmp(line, "IMU LEVEL") == 0 || strcmp(line, "IMU X") == 0) {
        if (inputs->interlock || test.mode != NORMAL_MODE) {
            board_print("STOP AND RELEASE PC0 FOR IMU TEST\r\n");
            return;
        }
        if (strcmp(line, "IMU CAL") == 0 || strcmp(line, "IMU LEVEL") == 0) {
            const bool level = strcmp(line, "IMU LEVEL") == 0;
            imu_x_active = false;
            imu_attitude_calibrate(&attitude, level);
            board_print(level ? "IMU LEVEL: KEEP STILL +Z UP\r\n" : "IMU CAL: KEEP STILL\r\n");
        } else if (strcmp(line, "IMU X") == 0) {
            if (!attitude.valid || !attitude.calibrated || now - attitude.last_ms > 75u ||
                attitude.pitch_deg > 3.0f || attitude.pitch_deg < -3.0f ||
                attitude.roll_deg > 3.0f || attitude.roll_deg < -3.0f) {
                board_print("IMU X: CALIBRATE AND LEVEL FIRST\r\n");
                return;
            }
            imu_x_at = now;
            imu_x_velocity = 0;
            imu_x_position = 0;
            imu_x_active = true;
            imu_stream = true;
            board_print("IMU X: ZERO / LEVEL TRANSLATION TEST\r\n");
        } else {
            imu_stream = true;
            board_print("IMU STREAM ON\r\n");
        }
        return;
    }
    if (strcmp(line, "STATUS MAG") == 0) {
        if (test.mode != NORMAL_MODE || inputs->interlock) {
            board_print("STOP AND RELEASE PC0 FOR MAG TEST\r\n");
            return;
        }
        print_status(inputs);
        board_print_as5601_magnetic();
        return;
    }
    if (test.mode != NORMAL_MODE) {
        board_print("QTEST SELECTED / STOP TO EXIT\r\n");
        return;
    }
    if (strcmp(line, "QTEST L") == 0 || strcmp(line, "QTEST R") == 0) {
        const Side side = line[6] == 'L' ? SIDE_LEFT : SIDE_RIGHT;
        bench_stop(&bench);
        if (!qdd_node_id[side] || !cycles[side].delay[0] || !jog[side].step_rad) {
            board_print("QTEST ID OR PARAMS NOT SET\r\n");
            return;
        }
        test.side = side;
        require_release(now);
        board_print(side == SIDE_LEFT ? "QTEST L" : "QTEST R");
        board_print(" / RELEASE THEN HOLD PC0 / STOP TO EXIT\r\n");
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
            board_print("REJECTED: QDD ID/CSP/limits/CAN timeout - check STATUS\r\n");
        } else if (action == ACTION_MAXON_EC && !inputs->maxon_stationary[side]) {
            board_print("REJECTED: maxon EC encoder not stationary\r\n");
        } else {
            board_print("REJECTED: ARM expired or PC0 open\r\n");
        }
        return;
    }
    board_print("STATUS / IMU ON/OFF/CAL/LEVEL/X / STATUS MAG (ONE AS5601) / QTEST L/R QCFG CPR ARM STOP WL+ WR+ SL+ SR+ QL+ QR+; use + or -\r\n");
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
        leave_test();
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
    app_started = true;
    board_init();
    imu_attitude_reset(&attitude);
    board_print("TOBIMO STEP2 VER1 / IMU / CSP5 / LPUART1 / STATUS / IMU ON\r\n");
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
        update_test(now, &inputs);
        const BenchOutputs outputs = bench_update(&bench, now, &inputs);
        board_apply(&outputs);
        update_qdd(now, &outputs);
        update_attitude(now, &inputs);
        if (report_exit && stopping_qdd < 0) {
            report_exit = false;
            board_print("QTEST EXIT / MODE=NORMAL\r\n");
        }
        board_watchdog();
    }
}
