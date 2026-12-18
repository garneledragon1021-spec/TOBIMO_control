#ifndef PROT4_EL05_H
#define PROT4_EL05_H

#include <stdbool.h>
#include <stdint.h>
#include "robot_config.h"

enum {
    EL05_HOST_ID = QDD_HOST_CAN_ID,
    EL05_COMM_ENABLE = 0x03,
    EL05_COMM_STOP = 0x04,
    EL05_COMM_FEEDBACK = 0x02,
    EL05_COMM_READ = 0x11,
    EL05_COMM_WRITE = 0x12,
    EL05_SPEED_MODE = 2,
    EL05_MODE_REGISTER = 0x7005,
    EL05_SPEED_REGISTER = 0x700A,
    EL05_CURRENT_LIMIT_REGISTER = 0x7018,
    EL05_TIMEOUT_REGISTER = 0x7028,
};

typedef struct {
    uint32_t identifier;
    uint8_t data[8];
} El05Frame;

El05Frame el05_command(uint8_t type, uint8_t node);
El05Frame el05_write_u8(uint8_t node, uint16_t address, uint8_t value);
El05Frame el05_write_u32(uint8_t node, uint16_t address, uint32_t value);
El05Frame el05_write_float(uint8_t node, uint16_t address, float value);
El05Frame el05_read(uint8_t node, uint16_t address);
bool el05_read_reply(const El05Frame *frame, uint8_t node, uint16_t address, uint32_t *value);

#endif
