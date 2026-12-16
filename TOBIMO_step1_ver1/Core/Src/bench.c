#include "bench.h"

/* 開始許可の有効時間、各アクチュエーターの試験時間と指令値。 */
enum {
    ARM_MS = 5000,
    MAXON_DIRECTION_SETTLE_MS = 45,
    MAXON_PULSE_MS = 150,
    MAXON_DAC_CODE = 700,
    SERVO_JOG_MS = 200,
    SERVO_JOG_OFFSET_US = 25,
    QDD_PULSE_MS = 120,
    QDD_JOG_MILLINEWTON_M = 120,
};

/* STOPで進行中の試験と、次の1回分の開始許可を破棄する。 */
void bench_stop(Bench *bench)
{
    bench->action = ACTION_NONE;
    bench->armed = false;
}

/* PC0が押されている待機中に、1回分だけ開始を許可する。 */
bool bench_arm(Bench *bench, uint32_t now, bool interlock)
{
    if (!interlock || bench->action != ACTION_NONE) {
        return false;
    }
    bench->armed_at = now;
    bench->armed = true;
    return true;
}

/* 機種ごとの開始条件を確認してからARMを消費する。 */
bool bench_start(Bench *bench, Action action, Side side, int sign, uint32_t now,
                 const BenchInputs *inputs)
{
    if (!bench->armed || !inputs->interlock || bench->action != ACTION_NONE ||
        now - bench->armed_at >= ARM_MS || (unsigned)side >= SIDE_COUNT ||
        (sign != -1 && sign != 1) || action <= ACTION_NONE || action > ACTION_QDD) {
        return false;
    }
    if (action == ACTION_MAXON_EC && !inputs->maxon_stationary[side]) {
        return false;
    }
    if (action == ACTION_QDD && !inputs->qdd_verified[side]) {
        return false;
    }
    bench->armed = false;
    bench->action = action;
    bench->side = side;
    bench->sign = sign;
    bench->started_at = now;
    bench->direction_prepared = false;
    bench->maxon_running = false;
    return true;
}

BenchOutputs bench_update(Bench *bench, uint32_t now, const BenchInputs *inputs)
{
    /* 待機・停止時は両サーボを90°へ戻し、maxon ECとQDDの駆動指令をゼロにする。 */
    BenchOutputs output = {.servo_pwm_us = {SERVO_NEUTRAL_US, SERVO_NEUTRAL_US}};
    if (!inputs->interlock || (bench->armed && now - bench->armed_at >= ARM_MS)) {
        bench_stop(bench);
        return output;
    }

    const Side side = bench->side;
    const uint32_t elapsed = now - bench->started_at;
    switch (bench->action) {
    case ACTION_MAXON_EC:
        /* DECのDirectionを先に反映し、静止を確認してからEnableとDACを出す。 */
        if (elapsed < MAXON_DIRECTION_SETTLE_MS + MAXON_PULSE_MS &&
            (bench->maxon_running || inputs->maxon_stationary[side])) {
            output.maxon_direction_valid[side] = true;
            output.maxon_direction[side] = bench->sign < 0;
            if (!bench->direction_prepared) {
                bench->direction_at = now;
                bench->direction_prepared = true;
            }
            if (now - bench->direction_at >= MAXON_DIRECTION_SETTLE_MS) {
                bench->maxon_running = true;
                output.maxon_enable[side] = true;
                output.maxon_dac[side] = MAXON_DAC_CODE;
            }
            return output;
        }
        break;
    case ACTION_SERVO:
        /* 選んだ側だけ90°からずらし、時間切れで両側を90°に戻す。 */
        if (elapsed < SERVO_JOG_MS) {
            output.servo_pwm_us[side] = (uint16_t)(SERVO_NEUTRAL_US + SERVO_JOG_OFFSET_US * bench->sign);
            return output;
        }
        break;
    case ACTION_QDD:
        /* EL05のCAN状態を確認できる間だけ、脚のトルク指令を出す。 */
        if (elapsed < QDD_PULSE_MS && inputs->qdd_verified[side]) {
            output.qdd_millinewton_m[side] = (int16_t)(QDD_JOG_MILLINEWTON_M * bench->sign);
            return output;
        }
        break;
    case ACTION_NONE:
        return output;
    }
    bench_stop(bench);
    return output;
}
