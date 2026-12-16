#include "as5601.h"

/* maxon ECの回転計測用AS5601。ABNの揮発設定を起動ごとに確認する。 */
enum {
    AS5601_I2C_ADDRESS = 0x36 << 1,  /* STM32 HAL expects a shifted address. */
    AS5601_ABN_REGISTER = 0x09,
    AS5601_ABN_MASK = 0x0f,
    AS5601_ABN_2048_POSITIONS = 0x08,
    AS5601_POWER_UP_MS = 10,
    AS5601_WRITE_SETTLE_MS = 1,
    AS5601_TIMEOUT_MS = 5,
};

As5601Config as5601_configure(I2C_HandleTypeDef *bus)
{
    HAL_Delay(AS5601_POWER_UP_MS);
    uint8_t value = AS5601_ABN_2048_POSITIONS;
    if (HAL_I2C_Mem_Write(bus, AS5601_I2C_ADDRESS, AS5601_ABN_REGISTER,
                          I2C_MEMADD_SIZE_8BIT, &value, 1, AS5601_TIMEOUT_MS) != HAL_OK) {
        return (As5601Config){.status = AS5601_CONFIG_WRITE_ERROR};
    }
    HAL_Delay(AS5601_WRITE_SETTLE_MS);

    if (HAL_I2C_Mem_Read(bus, AS5601_I2C_ADDRESS, AS5601_ABN_REGISTER,
                         I2C_MEMADD_SIZE_8BIT, &value, 1, AS5601_TIMEOUT_MS) != HAL_OK) {
        return (As5601Config){.status = AS5601_CONFIG_READ_ERROR};
    }

    value &= AS5601_ABN_MASK;
    return (As5601Config){
        .status = value == AS5601_ABN_2048_POSITIONS ? AS5601_CONFIG_OK : AS5601_CONFIG_MISMATCH,
        .abn = value,
    };
}
