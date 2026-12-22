#ifndef PROT4_BENCH_H
#define PROT4_BENCH_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { SIDE_LEFT, SIDE_RIGHT, SIDE_COUNT } Side;
typedef enum { ACTION_NONE, ACTION_MAXON_EC, ACTION_SERVO, ACTION_QDD, ACTION_QDD_CYCLE } Action;

/* 股関節サーボの90°指令。実際の関節角はサーボホーンの取り付け位置で決まる。 */
enum { SERVO_NEUTRAL_US = 1500 };

typedef struct {
    bool interlock;                     /* PC0の試験許可スイッチ */
    bool maxon_stationary[SIDE_COUNT];  /* 車輪のA/Bカウントから判定した静止状態 */
    bool qdd_verified[SIDE_COUNT];      /* EL05のモード、タイムアウト、CAN状態 */
} BenchInputs;

typedef struct {
    /* maxon EC車輪へのDEC Module 50/5信号。DAC値は12ビット。 */
    bool maxon_enable[SIDE_COUNT];
    bool maxon_direction[SIDE_COUNT];
    bool maxon_direction_valid[SIDE_COUNT];
    uint16_t maxon_dac[SIDE_COUNT];
    /* 股関節サーボのパルス幅 [µs] と、脚QDDのCSP試験方向（-1/0/+1）。 */
    uint16_t servo_pwm_us[SIDE_COUNT];
    int8_t qdd_jog_sign[SIDE_COUNT];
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
    bool maxon_running;
} Bench;

bool bench_arm(Bench *bench, uint32_t now, bool interlock);
bool bench_start(Bench *bench, Action action, Side side, int sign, uint32_t now,
                 const BenchInputs *inputs);
BenchOutputs bench_update(Bench *bench, uint32_t now, const BenchInputs *inputs);
void bench_stop(Bench *bench);

#endif
