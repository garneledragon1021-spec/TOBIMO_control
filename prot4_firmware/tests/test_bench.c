#include "bench.h"
#include "el05.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void wheel_interlocks_and_direction(void)
{
    Bench bench = {0};
    BenchInputs inputs = {0};
    inputs.ready[SIDE_LEFT] = true;
    inputs.stationary[SIDE_LEFT] = true;
    assert(!bench_arm(&bench, 0, inputs.interlock));
    inputs.interlock = true;
    assert(bench_arm(&bench, 0, true));
    assert(bench_start(&bench, ACTION_WHEEL, SIDE_LEFT, -1, 10, &inputs));
    assert(!bench_start(&bench, ACTION_SERVO, SIDE_RIGHT, 1, 10, &inputs));
    BenchOutputs out = bench_update(&bench, 10, &inputs);
    assert(out.direction_valid[SIDE_LEFT] && !out.wheel_enable[SIDE_LEFT]);
    out = bench_update(&bench, 54, &inputs);
    assert(out.direction[SIDE_LEFT] && !out.wheel_enable[SIDE_LEFT]);
    assert(out.wheel_dac[SIDE_LEFT] == 0);
    out = bench_update(&bench, 55, &inputs);
    assert(out.wheel_enable[SIDE_LEFT] && out.wheel_dac[SIDE_LEFT] == 700);
    assert(!out.wheel_enable[SIDE_RIGHT]);

    inputs.ready[SIDE_LEFT] = false;
    out = bench_update(&bench, 56, &inputs);
    assert(!out.wheel_enable[SIDE_LEFT] && out.wheel_dac[SIDE_LEFT] == 0);
    inputs.ready[SIDE_LEFT] = true;
    out = bench_update(&bench, 57, &inputs);
    assert(!out.wheel_enable[SIDE_LEFT]);
}

static void expiry_and_stationary_start(void)
{
    Bench bench = {0};
    BenchInputs inputs = {.interlock = true};
    inputs.ready[SIDE_RIGHT] = true;
    assert(bench_arm(&bench, UINT32_MAX - 1, true));
    assert(!bench_start(&bench, ACTION_WHEEL, SIDE_RIGHT, 1, 1, &inputs));
    inputs.stationary[SIDE_RIGHT] = true;
    assert(bench_start(&bench, ACTION_WHEEL, SIDE_RIGHT, 1, 1, &inputs));
    BenchOutputs out = bench_update(&bench, 1, &inputs);
    assert(!out.wheel_enable[SIDE_RIGHT]);
    out = bench_update(&bench, 46, &inputs);
    assert(out.wheel_enable[SIDE_RIGHT]);
    out = bench_update(&bench, 196, &inputs);
    assert(!out.wheel_enable[SIDE_RIGHT]);
    assert(!bench_start(&bench, ACTION_WHEEL, SIDE_RIGHT, 1, 197, &inputs));
    assert(bench_arm(&bench, 500, true));
    assert(!bench_start(&bench, ACTION_SERVO, SIDE_RIGHT, 1, 5500, &inputs));
}

static void late_update_still_settles_direction(void)
{
    Bench bench = {0};
    BenchInputs inputs = {.interlock = true, .ready = {true}, .stationary = {true}};
    assert(bench_arm(&bench, 0, true));
    assert(bench_start(&bench, ACTION_WHEEL, SIDE_LEFT, -1, 1, &inputs));
    BenchOutputs out = bench_update(&bench, 51, &inputs);
    assert(out.direction_valid[SIDE_LEFT] && !out.wheel_enable[SIDE_LEFT]);
    inputs.stationary[SIDE_LEFT] = false;
    out = bench_update(&bench, 96, &inputs);
    assert(!out.wheel_enable[SIDE_LEFT] && !out.direction_valid[SIDE_LEFT]);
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
    assert(out.qdd_millinewton_m[SIDE_LEFT] == 120);
    inputs.interlock = false;
    out = bench_update(&bench, 13, &inputs);
    assert(out.qdd_millinewton_m[SIDE_LEFT] == 0);
    inputs.interlock = true;
    assert(bench_arm(&bench, 14, true));
    assert(bench_start(&bench, ACTION_SERVO, SIDE_RIGHT, -1, 15, &inputs));
    out = bench_update(&bench, 15, &inputs);
    assert(out.servo_pwm_us[SIDE_RIGHT] == 1475);
    bench_stop(&bench);
    out = bench_update(&bench, 16, &inputs);
    assert(out.servo_pwm_us[SIDE_RIGHT] == 0);
}

static void el05_extended_frames(void)
{
    El05Frame stop = el05_command(4, 2);
    assert(stop.identifier == 0x0400FD02);
    const uint8_t zeros[8] = {0};
    assert(memcmp(stop.data, zeros, sizeof zeros) == 0);
    El05Frame torque = el05_torque(2, 120);
    assert(torque.identifier == 0x0182CA02);
    const uint8_t torque_payload[8] = {0x7f, 0xff, 0x7f, 0xff, 0, 0, 0, 0};
    assert(memcmp(torque.data, torque_payload, sizeof torque_payload) == 0);
    El05Frame read = el05_read(1, 0x7028);
    assert(read.identifier == 0x1100FD01);
    assert(read.data[0] == 0x28 && read.data[1] == 0x70);
    El05Frame reply = {.identifier = 0x110001FD, .data = {0x28, 0x70, 0, 0, 0xB8, 0x0B}};
    uint32_t value = 0;
    assert(el05_read_reply(&reply, 1, 0x7028, &value) && value == 3000);
    assert(!el05_read_reply(&reply, 2, 0x7028, &value));
}

int main(void)
{
    wheel_interlocks_and_direction();
    expiry_and_stationary_start();
    late_update_still_settles_direction();
    servo_and_qdd_require_explicit_arm();
    el05_extended_frames();
    puts("5 bench and EL05 tests passed");
}
