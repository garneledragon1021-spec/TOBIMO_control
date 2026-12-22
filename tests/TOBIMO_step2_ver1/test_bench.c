#include "bench.h"
#include "el05.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void maxon_interlock_and_direction(void)
{
    Bench bench = {0};
    BenchInputs inputs = {0};
    inputs.maxon_stationary[SIDE_LEFT] = true;
    assert(!bench_arm(&bench, 0, inputs.interlock));
    inputs.interlock = true;
    assert(bench_arm(&bench, 0, true));
    assert(bench_start(&bench, ACTION_MAXON_EC, SIDE_LEFT, -1, 10, &inputs));
    assert(!bench_start(&bench, ACTION_SERVO, SIDE_RIGHT, 1, 10, &inputs));
    BenchOutputs out = bench_update(&bench, 10, &inputs);
    assert(out.maxon_direction_valid[SIDE_LEFT] && !out.maxon_enable[SIDE_LEFT]);
    out = bench_update(&bench, 54, &inputs);
    assert(out.maxon_direction[SIDE_LEFT] && !out.maxon_enable[SIDE_LEFT]);
    assert(out.maxon_dac[SIDE_LEFT] == 0);
    out = bench_update(&bench, 55, &inputs);
    assert(out.maxon_enable[SIDE_LEFT] && out.maxon_dac[SIDE_LEFT] == 700);
    assert(!out.maxon_enable[SIDE_RIGHT]);
    assert(out.servo_pwm_us[SIDE_LEFT] == 1500 && out.servo_pwm_us[SIDE_RIGHT] == 1500);

    /* 駆動後のカウント変化は正常。PC0を離すと即停止し、再ARMまで再開しない。 */
    inputs.maxon_stationary[SIDE_LEFT] = false;
    out = bench_update(&bench, 56, &inputs);
    assert(out.maxon_enable[SIDE_LEFT]);
    inputs.interlock = false;
    out = bench_update(&bench, 57, &inputs);
    assert(!out.maxon_enable[SIDE_LEFT] && out.maxon_dac[SIDE_LEFT] == 0);
    inputs.interlock = true;
    out = bench_update(&bench, 58, &inputs);
    assert(!out.maxon_enable[SIDE_LEFT]);
}

static void expiry_and_stationary_start(void)
{
    Bench bench = {0};
    BenchInputs inputs = {.interlock = true};
    assert(bench_arm(&bench, UINT32_MAX - 1, true));
    assert(!bench_start(&bench, ACTION_MAXON_EC, SIDE_RIGHT, 1, 1, &inputs));
    inputs.maxon_stationary[SIDE_RIGHT] = true;
    assert(bench_start(&bench, ACTION_MAXON_EC, SIDE_RIGHT, 1, 1, &inputs));
    BenchOutputs out = bench_update(&bench, 1, &inputs);
    assert(!out.maxon_enable[SIDE_RIGHT]);
    out = bench_update(&bench, 46, &inputs);
    assert(out.maxon_enable[SIDE_RIGHT]);
    out = bench_update(&bench, 196, &inputs);
    assert(!out.maxon_enable[SIDE_RIGHT]);
    assert(!bench_start(&bench, ACTION_MAXON_EC, SIDE_RIGHT, 1, 197, &inputs));
    assert(bench_arm(&bench, 500, true));
    assert(!bench_start(&bench, ACTION_SERVO, SIDE_RIGHT, 1, 5500, &inputs));
}

static void late_update_still_settles_direction(void)
{
    Bench bench = {0};
    BenchInputs inputs = {.interlock = true, .maxon_stationary = {true}};
    assert(bench_arm(&bench, 0, true));
    assert(bench_start(&bench, ACTION_MAXON_EC, SIDE_LEFT, -1, 1, &inputs));
    BenchOutputs out = bench_update(&bench, 51, &inputs);
    assert(out.maxon_direction_valid[SIDE_LEFT] && !out.maxon_enable[SIDE_LEFT]);
    inputs.maxon_stationary[SIDE_LEFT] = false;
    out = bench_update(&bench, 96, &inputs);
    assert(!out.maxon_enable[SIDE_LEFT] && !out.maxon_direction_valid[SIDE_LEFT]);
}

static void servo_and_qdd_require_explicit_arm(void)
{
    Bench bench = {0};
    BenchInputs inputs = {.interlock = true};
    assert(bench_arm(&bench, 10, true));
    assert(!bench_start(&bench, ACTION_QDD, SIDE_LEFT, 1, 11, &inputs));
    inputs.qdd_verified[SIDE_LEFT] = true;
    assert(bench_start(&bench, ACTION_QDD, SIDE_LEFT, 1, 11, &inputs));
    BenchOutputs out = bench_update(&bench, 12, &inputs);
    assert(out.qdd_jog_sign[SIDE_LEFT] == 1);
    assert(out.servo_pwm_us[SIDE_LEFT] == 1500 && out.servo_pwm_us[SIDE_RIGHT] == 1500);
    inputs.interlock = false;
    out = bench_update(&bench, 13, &inputs);
    assert(out.qdd_jog_sign[SIDE_LEFT] == 0);
    inputs.interlock = true;
    assert(!bench_start(&bench, ACTION_SERVO, SIDE_RIGHT, -1, 14, &inputs));
    assert(bench_arm(&bench, 14, true));
    assert(bench_start(&bench, ACTION_SERVO, SIDE_RIGHT, -1, 15, &inputs));
    out = bench_update(&bench, 15, &inputs);
    assert(out.servo_pwm_us[SIDE_LEFT] == 1500 && out.servo_pwm_us[SIDE_RIGHT] == 500);
    bench_stop(&bench);
    out = bench_update(&bench, 16, &inputs);
    assert(out.servo_pwm_us[SIDE_LEFT] == 1500 && out.servo_pwm_us[SIDE_RIGHT] == 1500);
}

static void servo_centers_at_start_timeout_and_interlock_release(void)
{
    Bench bench = {0};
    BenchInputs inputs = {0};
    BenchOutputs out = bench_update(&bench, 0, &inputs);
    assert(out.servo_pwm_us[SIDE_LEFT] == 1500 && out.servo_pwm_us[SIDE_RIGHT] == 1500);

    inputs.interlock = true;
    assert(bench_arm(&bench, 1, true));
    assert(bench_start(&bench, ACTION_SERVO, SIDE_LEFT, 1, 2, &inputs));
    out = bench_update(&bench, 201, &inputs);
    assert(out.servo_pwm_us[SIDE_LEFT] == 2500 && out.servo_pwm_us[SIDE_RIGHT] == 1500);
    out = bench_update(&bench, 202, &inputs);
    assert(out.servo_pwm_us[SIDE_LEFT] == 1500 && out.servo_pwm_us[SIDE_RIGHT] == 1500);
    assert(!bench_start(&bench, ACTION_SERVO, SIDE_LEFT, -1, 203, &inputs));

    assert(bench_arm(&bench, 203, true));
    assert(bench_start(&bench, ACTION_SERVO, SIDE_LEFT, -1, 204, &inputs));
    out = bench_update(&bench, 204, &inputs);
    assert(out.servo_pwm_us[SIDE_LEFT] == 500);
    inputs.interlock = false;
    out = bench_update(&bench, 205, &inputs);
    assert(out.servo_pwm_us[SIDE_LEFT] == 1500 && out.servo_pwm_us[SIDE_RIGHT] == 1500);
}

/* 送信直前の宛先、通信種別、8バイトのデータを記録する。 */
static El05Frame sent;
bool RobStride_SendFrame(uint8_t motor_id, uint8_t type, const uint8_t data[8])
{
    sent.identifier = ((uint32_t)type << 24) | ((uint32_t)QDD_HOST_CAN_ID << 8) | motor_id;
    memcpy(sent.data, data, 8);
    return true;
}

static void el05_extended_frames(void)
{
    const uint8_t zeros[8] = {0};
    const uint8_t mode_data[8] = {0x05, 0x70, 0, 0, 5};
    const uint8_t position_data[8] = {0x16, 0x70, 0, 0, 0, 0, 0x80, 0x3F};
    const uint8_t speed_data[8] = {0x17, 0x70, 0, 0, 0, 0, 0, 0x3F};
    const uint8_t current_data[8] = {0x18, 0x70, 0, 0, 0, 0, 0x80, 0x3F};
    const uint8_t timeout_data[8] = {0x28, 0x70, 0, 0, 0xD0, 0x07, 0, 0};
    assert(RobStride_Stop(2));
    assert(sent.identifier == 0x0400FD02 && memcmp(sent.data, zeros, 8) == 0);
    assert(RobStride_WriteParamU8(6, EL05_MODE_REGISTER, EL05_CSP_MODE));
    assert(sent.identifier == 0x1200FD06 && memcmp(sent.data, mode_data, 8) == 0);
    assert(RobStride_SetPositionCSP(7, 1.0f));
    assert(sent.identifier == 0x1200FD07 && memcmp(sent.data, position_data, 8) == 0);
    assert(RobStride_WriteParamFloat(7, EL05_SPEED_LIMIT_REGISTER, 0.5f));
    assert(sent.identifier == 0x1200FD07 && memcmp(sent.data, speed_data, 8) == 0);
    assert(RobStride_WriteParamFloat(6, EL05_CURRENT_LIMIT_REGISTER, 1.0f));
    assert(sent.identifier == 0x1200FD06 && memcmp(sent.data, current_data, 8) == 0);
    assert(RobStride_WriteParamU32(7, EL05_TIMEOUT_REGISTER, 2000));
    assert(sent.identifier == 0x1200FD07 && memcmp(sent.data, timeout_data, 8) == 0);
    assert(RobStride_ReadParam(1, 0x7028));
    assert(sent.identifier == 0x1100FD01);
    assert(sent.data[0] == 0x28 && sent.data[1] == 0x70);
    El05Frame reply = {.identifier = 0x110001FD, .data = {0x28, 0x70, 0, 0, 0xB8, 0x0B}};
    uint32_t value = 0;
    assert(RobStride_ReadReply(&reply, 1, 0x7028, &value) && value == 3000);
    assert(!RobStride_ReadReply(&reply, 2, 0x7028, &value));
}

int main(void)
{
    maxon_interlock_and_direction();
    expiry_and_stationary_start();
    late_update_still_settles_direction();
    servo_and_qdd_require_explicit_arm();
    servo_centers_at_start_timeout_and_interlock_release();
    el05_extended_frames();
    puts("6 bench and EL05 tests passed");
}
