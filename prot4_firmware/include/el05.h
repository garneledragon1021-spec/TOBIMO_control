#ifndef PROT4_EL05_H
#define PROT4_EL05_H

#include <stdbool.h>
#include <stdint.h>

enum {
    EL05_HOST_ID = 0xfd,
    EL05_MODE_REGISTER = 0x7005,
    EL05_TIMEOUT_REGISTER = 0x7028,
};

typedef struct {
    uint32_t identifier;
    uint8_t data[8];
} El05Frame;

El05Frame el05_command(uint8_t type, uint8_t node);
El05Frame el05_torque(uint8_t node, int16_t torque_millinewton_m);
El05Frame el05_read(uint8_t node, uint16_t address);
bool el05_read_reply(const El05Frame *frame, uint8_t node, uint16_t address, uint32_t *value);

#endif
