#include "i2c.h"

/* AS5601の起動設定とLSM9DS1のセンサ読み出しに使うI²C1。 */
I2C_HandleTypeDef hi2c1;

void MX_I2C1_Init(void)
{
    hi2c1.Instance = I2C1;
    hi2c1.Init = (I2C_InitTypeDef){.Timing = 0x00303d5b, .AddressingMode = I2C_ADDRESSINGMODE_7BIT};
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
        Error_Handler();
    }
}

void HAL_I2C_MspInit(I2C_HandleTypeDef *i2c)
{
    if (i2c->Instance == I2C1) {
        __HAL_RCC_I2C1_CONFIG(RCC_I2C1CLKSOURCE_PCLK1);
        __HAL_RCC_I2C1_CLK_ENABLE();
        GPIO_InitTypeDef config = {
            .Pin = GPIO_PIN_8 | GPIO_PIN_9, .Mode = GPIO_MODE_AF_OD, .Pull = GPIO_NOPULL,
            .Speed = GPIO_SPEED_FREQ_LOW, .Alternate = GPIO_AF4_I2C1,
        };
        HAL_GPIO_Init(GPIOB, &config);
    }
}
