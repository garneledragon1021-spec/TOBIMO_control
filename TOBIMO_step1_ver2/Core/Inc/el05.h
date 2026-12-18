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
    EL05_CSP_MODE = 5,
    EL05_MODE_REGISTER = 0x7005,
    EL05_POSITION_REGISTER = 0x7016,      /* loc_ref [rad] */
    EL05_SPEED_LIMIT_REGISTER = 0x7017,   /* limit_spd [rad/s] */
    EL05_MECH_POS_REGISTER = 0x7019,      /* mechPos [rad] */
    EL05_CURRENT_LIMIT_REGISTER = 0x7018,
    EL05_TIMEOUT_REGISTER = 0x7028,
};

typedef struct {
    uint32_t identifier;
    uint8_t data[8];
} El05Frame;

/* 添付の関数にmotor_idを追加。trueは送信キューへの登録成功を示す。
 * 低レイヤはアプリの許可・監視処理から使用する。単位はrad、rad/s、A。 */
bool RobStride_IsFinite(float value);
bool RobStride_Stop(uint8_t motor_id);
bool RobStride_Enable(uint8_t motor_id);
bool RobStride_ReadParam(uint8_t motor_id, uint16_t index);
bool RobStride_WriteParamU8(uint8_t motor_id, uint16_t index, uint8_t val);
bool RobStride_WriteParamU32(uint8_t motor_id, uint16_t index, uint32_t val);
bool RobStride_WriteParamFloat(uint8_t motor_id, uint16_t index, float val);
/* 絶対位置指令。相対移動量の加算はapp.cで開始時の1回だけ行う。 */
bool RobStride_SetPositionCSP(uint8_t motor_id, float position_rad);
bool RobStride_ReadReply(const El05Frame *frame, uint8_t motor_id, uint16_t index, uint32_t *value);

#endif
