#include "as5601.h"
#include <assert.h>
#include <stdio.h>

static I2C_HandleTypeDef i2c1;
static HAL_StatusTypeDef result;
static unsigned step;

void HAL_Delay(uint32_t milliseconds)
{
    assert((step == 0 && milliseconds == 10) || (step == 2 && milliseconds == 1));
    ++step;
}

HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *bus, uint16_t address, uint16_t reg,
                                    uint16_t reg_size, uint8_t *data, uint16_t size, uint32_t timeout)
{
    assert(step++ == 1);
    assert(bus == &i2c1 && address == (0x36 << 1) && reg == 0x09);
    assert(reg_size == I2C_MEMADD_SIZE_8BIT && size == 1 && timeout == 5);
    assert(*data == 0x08);
    return result;
}

HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *bus, uint16_t address, uint16_t reg,
                                   uint16_t reg_size, uint8_t *data, uint16_t size, uint32_t timeout)
{
    (void)bus; (void)address; (void)reg; (void)reg_size;
    (void)data; (void)size; (void)timeout;
    assert(!"shared address must not be treated as two separate readable sensors");
    return HAL_ERROR;
}

int main(void)
{
    result = HAL_OK;
    assert(as5601_configure_shared(&i2c1));
    assert(step == 3);
    step = 0;
    result = HAL_ERROR;
    assert(!as5601_configure_shared(&i2c1));
    assert(step == 2);
    puts("2 shared AS5601 write tests passed");
}
