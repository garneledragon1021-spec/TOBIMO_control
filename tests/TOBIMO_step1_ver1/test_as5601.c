#include "as5601.h"

#include <assert.h>
#include <stdio.h>

static I2C_HandleTypeDef i2c1;
static HAL_StatusTypeDef write_result, read_result;
static uint8_t returned_value;
static unsigned step;

void HAL_Delay(uint32_t milliseconds)
{
    assert((step == 0 && milliseconds == 10) || (step == 2 && milliseconds == 1));
    ++step;
}

static void check_access(const I2C_HandleTypeDef *bus, uint16_t address, uint16_t reg,
                         uint16_t reg_size, uint16_t size, uint32_t timeout)
{
    assert(bus == &i2c1);
    assert(address == (0x36 << 1) && reg == 0x09);
    assert(reg_size == I2C_MEMADD_SIZE_8BIT && size == 1 && timeout == 5);
}

HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *bus, uint16_t address, uint16_t reg,
                                    uint16_t reg_size, uint8_t *data, uint16_t size, uint32_t timeout)
{
    assert(step == 1 && *data == 0x08);
    ++step;
    check_access(bus, address, reg, reg_size, size, timeout);
    return write_result;
}

HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *bus, uint16_t address, uint16_t reg,
                                   uint16_t reg_size, uint8_t *data, uint16_t size, uint32_t timeout)
{
    assert(step == 3);
    ++step;
    check_access(bus, address, reg, reg_size, size, timeout);
    *data = returned_value;
    return read_result;
}

int main(void)
{
    const struct {
        HAL_StatusTypeDef write;
        HAL_StatusTypeDef read;
        uint8_t read_value;
        As5601ConfigStatus expected_status;
        uint8_t expected_abn;
        unsigned expected_steps;
    } cases[] = {
        {HAL_OK, HAL_OK, 0x08, AS5601_CONFIG_OK, 0x08, 4},
        {HAL_OK, HAL_OK, 0xf8, AS5601_CONFIG_OK, 0x08, 4},
        {HAL_OK, HAL_OK, 0x07, AS5601_CONFIG_MISMATCH, 0x07, 4},
        {HAL_ERROR, HAL_OK, 0x08, AS5601_CONFIG_WRITE_ERROR, 0x00, 2},
        {HAL_OK, HAL_TIMEOUT, 0x08, AS5601_CONFIG_READ_ERROR, 0x00, 4},
    };

    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        step = 0;
        write_result = cases[i].write;
        read_result = cases[i].read;
        returned_value = cases[i].read_value;
        As5601Config result = as5601_configure(&i2c1);
        assert(result.status == cases[i].expected_status && result.abn == cases[i].expected_abn);
        assert(step == cases[i].expected_steps);
    }
    puts("5 AS5601 tests passed");
}
