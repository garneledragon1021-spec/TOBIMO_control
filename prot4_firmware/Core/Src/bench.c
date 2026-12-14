#include "bench.h"

enum {
    ARM_MS = 5000,
    DIRECTION_SETTLE_MS = 45,
    WHEEL_PULSE_MS = 150,
    SERVO_PULSE_MS = 200,
    QDD_PULSE_MS = 120,
    WHEEL_DAC_CODE = 700,
};

void bench_stop(Bench *bench)
{
    bench->action = ACTION_NONE;
    bench->armed = false;
}

bool bench_arm(Bench *bench, uint32_t now, bool interlock)
{
    if (!interlock || bench->action != ACTION_NONE) {
        return false;
    }
    bench->armed_at = now;
    bench->armed = true;
    return true;
}

bool bench_start(Bench *bench, Action action, Side side, int sign, uint32_t now,
                 const BenchInputs *inputs)
{
    if (!bench->armed || !inputs->interlock || bench->action != ACTION_NONE ||
        now - bench->armed_at >= ARM_MS || (unsigned)side >= SIDE_COUNT ||
        (sign != -1 && sign != 1) || action <= ACTION_NONE || action > ACTION_QDD) {
        return false;
    }
    if (action == ACTION_WHEEL && (!inputs->ready[side] || !inputs->stationary[side])) {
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
    bench->wheel_running = false;
    return true;
}

BenchOutputs bench_update(Bench *bench, uint32_t now, const BenchInputs *inputs)
{
    BenchOutputs output = {0};
    if (!inputs->interlock || (bench->armed && now - bench->armed_at >= ARM_MS)) {
        bench_stop(bench);
        return output;
    }

    const Side side = bench->side;
    const uint32_t elapsed = now - bench->started_at;
    switch (bench->action) {
    case ACTION_WHEEL:
        if (inputs->ready[side] && elapsed < DIRECTION_SETTLE_MS + WHEEL_PULSE_MS &&
            (bench->wheel_running || inputs->stationary[side])) {
            output.direction_valid[side] = true;
            output.direction[side] = bench->sign < 0;
            if (!bench->direction_prepared) {
                bench->direction_at = now;
                bench->direction_prepared = true;
            }
            if (now - bench->direction_at >= DIRECTION_SETTLE_MS) {
                bench->wheel_running = true;
                output.wheel_enable[side] = true;
                output.wheel_dac[side] = WHEEL_DAC_CODE;
            }
            return output;
        }
        break;
    case ACTION_SERVO:
        if (elapsed < SERVO_PULSE_MS) {
            output.servo_pwm_us[side] = (uint16_t)(1500 + 25 * bench->sign);
            return output;
        }
        break;
    case ACTION_QDD:
        if (elapsed < QDD_PULSE_MS && inputs->qdd_verified[side]) {
            output.qdd_millinewton_m[side] = (int16_t)(120 * bench->sign);
            return output;
        }
        break;
    case ACTION_NONE:
        return output;
    }
    bench_stop(bench);
    return output;
}
