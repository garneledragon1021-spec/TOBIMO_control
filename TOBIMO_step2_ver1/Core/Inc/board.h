#ifndef PROT4_BOARD_H
#define PROT4_BOARD_H

#include "bench.h"
#include "el05.h"
#include "encoder_speed.h"

/* ISRが更新する左右のECエンコーダ計測値。メイン側は一貫したコピーを使用する。 */
typedef struct {
    uint32_t count;
    uint32_t moved_at;
    EncoderSpeed speed;
} WheelFeedback;

typedef struct {
    int16_t accel[3];
    int16_t gyro[3];
} ImuRaw;

void board_init(void);
void board_fault(void);
uint32_t board_now(void);
void board_watchdog(void);
void board_read_inputs(BenchInputs *inputs, WheelFeedback feedback[SIDE_COUNT]);
void board_reset_encoder_speed(Side side, uint16_t cpr);
void board_delay(uint32_t ms);
void board_apply(const BenchOutputs *outputs);
int board_read_byte(void);
void board_print(const char *text);
void board_print_as5601_status(void);
void board_print_as5601_magnetic(void);
bool board_read_imu(ImuRaw *imu);
/* false: bus error, true with ready=false: no new paired sample. */
bool board_read_imu_fresh(ImuRaw *imu, bool *ready);
/* FDCAN1の全QDD送信をこの関数に集約する。 */
bool RobStride_SendFrame(uint8_t motor_id, uint8_t comm_type, const uint8_t data[8]);
bool board_can_receive(El05Frame *frame);
bool board_can_healthy(void);
void board_can_cancel_pending(void);

#endif
