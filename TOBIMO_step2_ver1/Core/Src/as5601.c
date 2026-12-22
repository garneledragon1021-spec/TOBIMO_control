#include "as5601.h"

/* 共通I2C1上のAS5601 2台を、起動時だけ同じABNに設定する。 */
enum {
    AS5601_I2C_ADDRESS = 0x36 << 1,  /* STM32 HAL expects a shifted address. */
    AS5601_ABN_REGISTER = 0x09,
    AS5601_STATUS_REGISTER = 0x0B,
    AS5601_AGC_REGISTER = 0x1A,
    AS5601_ABN_2048_POSITIONS = 0x08,
    AS5601_POWER_UP_MS = 10,
    AS5601_WRITE_SETTLE_MS = 1,
    AS5601_TIMEOUT_MS = 5,
};

bool as5601_configure_shared(I2C_HandleTypeDef *bus)
{
    HAL_Delay(AS5601_POWER_UP_MS);
    uint8_t value = AS5601_ABN_2048_POSITIONS;
    if (HAL_I2C_Mem_Write(bus, AS5601_I2C_ADDRESS, AS5601_ABN_REGISTER,
                          I2C_MEMADD_SIZE_8BIT, &value, 1, AS5601_TIMEOUT_MS) != HAL_OK) {
        return false;
    }
    HAL_Delay(AS5601_WRITE_SETTLE_MS);

    /* 左右の読み出しは個別A/B相を使用する。共通アドレスでは個別のACKを識別できない。 */
    return true;
}

bool as5601_read_single(I2C_HandleTypeDef *bus, As5601MagneticSample *sample)
{
    uint8_t angle[3], strength[3];
    if (HAL_I2C_Mem_Read(bus, AS5601_I2C_ADDRESS, AS5601_STATUS_REGISTER,
                         I2C_MEMADD_SIZE_8BIT, angle, sizeof angle, AS5601_TIMEOUT_MS) != HAL_OK ||
        HAL_I2C_Mem_Read(bus, AS5601_I2C_ADDRESS, AS5601_AGC_REGISTER,
                         I2C_MEMADD_SIZE_8BIT, strength, sizeof strength, AS5601_TIMEOUT_MS) != HAL_OK) {
        return false;
    }
    *sample = (As5601MagneticSample){
        .status = angle[0],
        .raw_angle = (uint16_t)(((angle[1] & 0x0Fu) << 8) | angle[2]),
        .agc = strength[0],
        .magnitude = (uint16_t)(((strength[1] & 0x0Fu) << 8) | strength[2]),
    };
    return true;
}
