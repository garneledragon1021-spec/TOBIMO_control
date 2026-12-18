#ifndef MOCK_STM32G4XX_HAL_H
#define MOCK_STM32G4XX_HAL_H

#include <stdint.h>

typedef struct {
    unsigned unused;
} I2C_HandleTypeDef;

typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;

#define I2C_MEMADD_SIZE_8BIT 1U

void HAL_Delay(uint32_t milliseconds);
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *bus, uint16_t address, uint16_t reg,
                                    uint16_t reg_size, uint8_t *data, uint16_t size, uint32_t timeout);
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *bus, uint16_t address, uint16_t reg,
                                   uint16_t reg_size, uint8_t *data, uint16_t size, uint32_t timeout);

#endif
