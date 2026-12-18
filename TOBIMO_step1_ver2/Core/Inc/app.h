#ifndef PROT4_APP_H
#define PROT4_APP_H

#include <stdint.h>
#include <stdbool.h>

/* app_run前に登録。step_radは正の移動幅で、方向はQL+/-、QR+/-で選択する。 */
bool RobStride_SetCSPJog(uint8_t motor_id, float step_rad,
                         float speed_limit_rad_s, float current_limit_a);
void app_run(void);

#endif
