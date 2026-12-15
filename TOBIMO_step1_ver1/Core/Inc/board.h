#ifndef PROT4_BOARD_H
#define PROT4_BOARD_H

#include "bench.h"
#include "el05.h"

typedef struct {
    int16_t accel[3];
    int16_t gyro[3];
} ImuRaw;

void board_init(void);
void board_fault(void);
uint32_t board_now(void);
void board_watchdog(void);
void board_read_inputs(BenchInputs *inputs, uint32_t counts[SIDE_COUNT]);
void board_apply(const BenchOutputs *outputs);
int board_read_byte(void);
void board_print(const char *text);
void board_print_as5601_status(void);
bool board_read_imu(ImuRaw *imu);
bool board_can_send(const El05Frame *frame);
bool board_can_receive(El05Frame *frame);
bool board_can_healthy(void);

#endif
