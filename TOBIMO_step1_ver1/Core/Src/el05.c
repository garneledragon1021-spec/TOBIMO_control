#include "el05.h"

/* 脚QDD（EL05）専用の拡張CAN IDとペイロードの組み立て・解析。 */
El05Frame el05_command(uint8_t type, uint8_t node)
{
    return (El05Frame){.identifier = ((uint32_t)(type & 0x1f) << 24) |
                         ((uint32_t)EL05_HOST_ID << 8) | node};
}

El05Frame el05_torque(uint8_t node, int16_t torque_millinewton_m)
{
    if (torque_millinewton_m > 120) {
        torque_millinewton_m = 120;
    } else if (torque_millinewton_m < -120) {
        torque_millinewton_m = -120;
    }
    /* EL05 private protocol quantizes torque over -5.5 to +5.5 N m. */
    const uint32_t torque = (uint32_t)(5500 + torque_millinewton_m) * 65535u / 11000u;
    return (El05Frame){.identifier = (1u << 24) | (torque << 8) | node,
                      .data = {0x7f, 0xff, 0x7f, 0xff, 0, 0, 0, 0}};
}

El05Frame el05_read(uint8_t node, uint16_t address)
{
    El05Frame request = el05_command(17, node);
    request.data[0] = (uint8_t)address;
    request.data[1] = (uint8_t)(address >> 8);
    return request;
}

bool el05_read_reply(const El05Frame *frame, uint8_t node, uint16_t address, uint32_t *value)
{
    const uint32_t expected = (17u << 24) | ((uint32_t)node << 8) | EL05_HOST_ID;
    if (frame->identifier != expected || frame->data[0] != (uint8_t)address ||
        frame->data[1] != (uint8_t)(address >> 8)) {
        return false;
    }
    *value = (uint32_t)frame->data[4] | ((uint32_t)frame->data[5] << 8) |
             ((uint32_t)frame->data[6] << 16) | ((uint32_t)frame->data[7] << 24);
    return true;
}
