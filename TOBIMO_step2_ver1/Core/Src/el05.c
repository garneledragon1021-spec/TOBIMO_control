#include "el05.h"
#include "board.h"

#include <string.h>

_Static_assert(sizeof(float) == 4, "EL05 requires float32");

/* 送信はすべて添付版のRobStride_SendFrameを通す。受信処理はapp.cだけで行う。 */
bool RobStride_Enable(uint8_t motor_id)
{
    const uint8_t data[8] = {0};
    return RobStride_SendFrame(motor_id, EL05_COMM_ENABLE, data);
}

bool RobStride_Stop(uint8_t motor_id)
{
    const uint8_t data[8] = {0};  /* 故障情報は自動で消去しない */
    return RobStride_SendFrame(motor_id, EL05_COMM_STOP, data);
}

/* パラメータ番号とデータはリトルエンディアン。予約バイトは0。 */
bool RobStride_ReadParam(uint8_t motor_id, uint16_t index)
{
    const uint8_t data[8] = {(uint8_t)index, (uint8_t)(index >> 8)};
    return RobStride_SendFrame(motor_id, EL05_COMM_READ, data);
}

bool RobStride_WriteParamU8(uint8_t motor_id, uint16_t index, uint8_t val)
{
    uint8_t data[8] = {(uint8_t)index, (uint8_t)(index >> 8)};
    data[4] = val;
    return RobStride_SendFrame(motor_id, EL05_COMM_WRITE, data);
}

bool RobStride_WriteParamU32(uint8_t motor_id, uint16_t index, uint32_t val)
{
    uint8_t data[8] = {(uint8_t)index, (uint8_t)(index >> 8)};
    for (unsigned i = 0; i < 4; ++i) {
        data[4 + i] = (uint8_t)(val >> (8u * i));
    }
    return RobStride_SendFrame(motor_id, EL05_COMM_WRITE, data);
}

/* IEEE754の指数部が全ビット1の値（NaN、±Inf）は送信しない。 */
bool RobStride_IsFinite(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof bits);
    return (bits & 0x7f800000u) != 0x7f800000u;
}

bool RobStride_WriteParamFloat(uint8_t motor_id, uint16_t index, float val)
{
    if (!RobStride_IsFinite(val)) {
        return false;
    }
    uint8_t data[8] = {(uint8_t)index, (uint8_t)(index >> 8)};
    memcpy(&data[4], &val, sizeof val);  /* STM32G474はリトルエンディアン */
    return RobStride_SendFrame(motor_id, EL05_COMM_WRITE, data);
}

bool RobStride_SetPositionCSP(uint8_t motor_id, float position_rad)
{
    return RobStride_WriteParamFloat(motor_id, EL05_POSITION_REGISTER, position_rad);
}

/* Type 0x11で成功した返信だけを採用。送信先、送信元、レジスタを照合する。 */
bool RobStride_ReadReply(const El05Frame *frame, uint8_t node, uint16_t address, uint32_t *value)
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
