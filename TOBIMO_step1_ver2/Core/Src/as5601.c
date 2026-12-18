#include "as5601.h"

/* 共通I2C1上のAS5601 2台を、起動時だけ同じABNに設定する。 */
enum {
    AS5601_I2C_ADDRESS = 0x36 << 1,  /* STM32 HAL expects a shifted address. */
    AS5601_ABN_REGISTER = 0x09,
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
