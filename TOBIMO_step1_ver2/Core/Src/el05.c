#include "el05.h"
#include <string.h>

/* ZIPのRobStride_MakeExtIdと同じ29ビットID。脚QDDごとのIDを引数にする。 */
El05Frame el05_command(uint8_t type, uint8_t node)
{
    return (El05Frame){.identifier = ((uint32_t)(type & 0x1f) << 24) |
                         ((uint32_t)EL05_HOST_ID << 8) | node};
}

El05Frame el05_write_u32(uint8_t node, uint16_t address, uint32_t value)
{
    /* Type 0x12：レジスタ番号と32ビット値はリトルエンディアン、予約領域は0。 */
    El05Frame frame = el05_command(EL05_COMM_WRITE, node);
    frame.data[0] = (uint8_t)address;
    frame.data[1] = (uint8_t)(address >> 8);
    for (unsigned i = 0; i < 4; ++i) {
        frame.data[4 + i] = (uint8_t)(value >> (8u * i));
    }
    return frame;
}

El05Frame el05_write_u8(uint8_t node, uint16_t address, uint8_t value)
{
    /* ZIPのRobStride_WriteParamU8：run_modeなどの1バイト値。 */
    return el05_write_u32(node, address, value);
}

El05Frame el05_write_float(uint8_t node, uint16_t address, float value)
{
    /* ZIPのRobStride_WriteParamFloat：速度や電流上限のIEEE754バイト列。 */
    _Static_assert(sizeof(float) == sizeof(uint32_t), "EL05 requires float32");
    uint32_t bits;
    memcpy(&bits, &value, sizeof bits);
    return el05_write_u32(node, address, bits);
}

El05Frame el05_read(uint8_t node, uint16_t address)
{
    El05Frame request = el05_command(EL05_COMM_READ, node);
    request.data[0] = (uint8_t)address;
    request.data[1] = (uint8_t)(address >> 8);
    return request;
}

bool el05_read_reply(const El05Frame *frame, uint8_t node, uint16_t address, uint32_t *value)
{
    const uint32_t expected = ((uint32_t)EL05_COMM_READ << 24) | ((uint32_t)node << 8) | EL05_HOST_ID;
    if (frame->identifier != expected || frame->data[0] != (uint8_t)address ||
        frame->data[1] != (uint8_t)(address >> 8)) {
        return false;
    }
    *value = (uint32_t)frame->data[4] | ((uint32_t)frame->data[5] << 8) |
             ((uint32_t)frame->data[6] << 16) | ((uint32_t)frame->data[7] << 24);
    return true;
}
