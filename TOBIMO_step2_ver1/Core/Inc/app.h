#ifndef PROT4_APP_H
#define PROT4_APP_H

#include <stdint.h>
#include <stdbool.h>

/* app_run前に登録。step_radは正の移動幅で、方向はQL+/-、QR+/-で選択する。 */
bool RobStride_SetCSPJog(uint8_t motor_id, float step_rad,
                         float speed_limit_rad_s, float current_limit_a);
/* QTEST用の2点。角度は押したときの位置からの相対角度、時間は次の指令まで。 */
typedef struct {
    float degrees;
    uint32_t delay_ms;
} QddAngleDelay;

bool RobStride_SetCSPCycle(uint8_t motor_id, QddAngleDelay first, QddAngleDelay second);
void app_run(void);

#endif
