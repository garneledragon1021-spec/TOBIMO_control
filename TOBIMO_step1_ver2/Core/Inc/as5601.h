#ifndef TOBIMO_AS5601_H
#define TOBIMO_AS5601_H

#include "stm32g4xx_hal.h"
#include <stdbool.h>

/* 左右の固定アドレス0x36に同じ設定を書き込む。ACKはバス全体の結果。 */
bool as5601_configure_shared(I2C_HandleTypeDef *bus);

#endif
