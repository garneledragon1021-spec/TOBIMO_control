#ifndef TOBIMO_AS5601_H
#define TOBIMO_AS5601_H

#include "stm32g4xx_hal.h"

typedef enum {
    AS5601_CONFIG_OK,
    AS5601_CONFIG_WRITE_ERROR,
    AS5601_CONFIG_READ_ERROR,
    AS5601_CONFIG_MISMATCH,
} As5601ConfigStatus;

typedef struct {
    As5601ConfigStatus status;
    uint8_t abn;
} As5601Config;

As5601Config as5601_configure(I2C_HandleTypeDef *bus);

#endif
