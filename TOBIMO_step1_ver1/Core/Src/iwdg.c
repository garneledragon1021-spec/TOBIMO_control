#include "iwdg.h"

IWDG_HandleTypeDef hiwdg;

void MX_IWDG_Init(void)
{
    hiwdg.Instance = IWDG;
    hiwdg.Init = (IWDG_InitTypeDef){.Prescaler = IWDG_PRESCALER_32, .Reload = 199, .Window = 4095};
    if (HAL_IWDG_Init(&hiwdg) != HAL_OK) {
        Error_Handler();
    }
}
