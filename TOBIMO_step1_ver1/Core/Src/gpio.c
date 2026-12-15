#include "gpio.h"

void MX_GPIO_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    const uint16_t dec_outputs = DEC_L_DIR_Pin | DEC_R_DIR_Pin | DEC_L_EN_Pin | DEC_R_EN_Pin;
    HAL_GPIO_WritePin(GPIOB, dec_outputs, GPIO_PIN_RESET);
    GPIO_InitTypeDef output = {
        .Pin = dec_outputs, .Mode = GPIO_MODE_OUTPUT_PP, .Pull = GPIO_NOPULL,
        .Speed = GPIO_SPEED_FREQ_LOW,
    };
    HAL_GPIO_Init(GPIOB, &output);

    GPIO_InitTypeDef input = {
        .Pin = ARM_SW_Pin | DEC_L_READY_Pin | DEC_R_READY_Pin,
        .Mode = GPIO_MODE_INPUT, .Pull = GPIO_PULLDOWN,
    };
    HAL_GPIO_Init(GPIOC, &input);
}
