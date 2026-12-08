#ifndef PROT4_BENCH_H
#define PROT4_BENCH_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { SIDE_LEFT, SIDE_RIGHT, SIDE_COUNT } Side;
typedef enum { ACTION_NONE, ACTION_WHEEL, ACTION_SERVO, ACTION_QDD } Action;

typedef struct {
    bool interlock;
    bool ready[SIDE_COUNT];
    bool stationary[SIDE_COUNT];
    bool qdd_verified[SIDE_COUNT];
} BenchInputs;

typedef struct {
    bool wheel_enable[SIDE_COUNT];
    bool direction[SIDE_COUNT];
    bool direction_valid[SIDE_COUNT];
    uint16_t wheel_dac[SIDE_COUNT];
    uint16_t servo_pwm_us[SIDE_COUNT];
    int16_t qdd_millinewton_m[SIDE_COUNT];
} BenchOutputs;

typedef struct {
    bool armed;
    uint32_t armed_at;
    Action action;
    Side side;
    int sign;
    uint32_t started_at;
    uint32_t direction_at;
    bool direction_prepared;
    bool wheel_running;
} Bench;

bool bench_arm(Bench *bench, uint32_t now, bool interlock);
bool bench_start(Bench *bench, Action action, Side side, int sign, uint32_t now,
                 const BenchInputs *inputs);
BenchOutputs bench_update(Bench *bench, uint32_t now, const BenchInputs *inputs);
void bench_stop(Bench *bench);

#endif
