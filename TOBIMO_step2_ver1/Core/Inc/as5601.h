#ifndef TOBIMO_AS5601_H
#define TOBIMO_AS5601_H

#include "stm32g4xx_hal.h"
#include <stdbool.h>

/* 左右の固定アドレス0x36に同じ設定を書き込む。ACKはバス全体の結果。 */
bool as5601_configure_shared(I2C_HandleTypeDef *bus);

typedef struct {
    uint16_t raw_angle;
    uint16_t magnitude;
    uint8_t agc;
    uint8_t status;
} As5601MagneticSample;

/* 読み出し時はアドレス0x36のセンサを1台だけ接続する。 */
bool as5601_read_single(I2C_HandleTypeDef *bus, As5601MagneticSample *sample);

#endif
