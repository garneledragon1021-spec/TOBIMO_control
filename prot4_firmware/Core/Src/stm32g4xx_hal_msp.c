#include "main.h"

static void init_pin(GPIO_TypeDef *port, uint32_t pin, uint32_t mode, uint32_t pull, uint32_t af)
{
    GPIO_InitTypeDef config = {
        .Pin = pin, .Mode = mode, .Pull = pull,
        .Speed = GPIO_SPEED_FREQ_LOW, .Alternate = af,
    };
    HAL_GPIO_Init(port, &config);
}

void HAL_MspInit(void)
{
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_RCC_PWR_CLK_ENABLE();
}

void HAL_DAC_MspInit(DAC_HandleTypeDef *dac)
{
    if (dac->Instance == DAC1) {
        __HAL_RCC_DAC1_CLK_ENABLE();
        init_pin(GPIOA, GPIO_PIN_4, GPIO_MODE_ANALOG, GPIO_NOPULL, 0);
    } else if (dac->Instance == DAC2) {
        __HAL_RCC_DAC2_CLK_ENABLE();
        init_pin(GPIOA, GPIO_PIN_6, GPIO_MODE_ANALOG, GPIO_NOPULL, 0);
    }
}

void HAL_FDCAN_MspInit(FDCAN_HandleTypeDef *can)
{
    if (can->Instance == FDCAN1) {
        __HAL_RCC_FDCAN_CONFIG(RCC_FDCANCLKSOURCE_PCLK1);
        __HAL_RCC_FDCAN_CLK_ENABLE();
        init_pin(GPIOA, GPIO_PIN_11 | GPIO_PIN_12, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF9_FDCAN1);
    }
}

void HAL_I2C_MspInit(I2C_HandleTypeDef *i2c)
{
    if (i2c->Instance == I2C1) {
        __HAL_RCC_I2C1_CONFIG(RCC_I2C1CLKSOURCE_PCLK1);
        __HAL_RCC_I2C1_CLK_ENABLE();
        init_pin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_MODE_AF_OD, GPIO_NOPULL, GPIO_AF4_I2C1);
    }
}

void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *timer)
{
    if (timer->Instance == TIM1) {
        __HAL_RCC_TIM1_CLK_ENABLE();
    }
}

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *timer)
{
    if (timer->Instance == TIM1) {
        init_pin(GPIOA, GPIO_PIN_8 | GPIO_PIN_9, GPIO_MODE_AF_PP, GPIO_PULLDOWN, GPIO_AF6_TIM1);
    }
}

void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef *timer)
{
    if (timer->Instance == TIM2) {
        __HAL_RCC_TIM2_CLK_ENABLE();
        init_pin(GPIOA, GPIO_PIN_0 | GPIO_PIN_1, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF1_TIM2);
    } else if (timer->Instance == TIM4) {
        __HAL_RCC_TIM4_CLK_ENABLE();
        init_pin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF2_TIM4);
    }
}

void HAL_UART_MspInit(UART_HandleTypeDef *uart)
{
    if (uart->Instance == USART2) {
        __HAL_RCC_USART2_CONFIG(RCC_USART2CLKSOURCE_PCLK1);
        __HAL_RCC_USART2_CLK_ENABLE();
        init_pin(GPIOA, GPIO_PIN_2 | GPIO_PIN_3, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF7_USART2);
    }
}
