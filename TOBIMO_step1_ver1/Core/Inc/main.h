#ifndef PROT4_MAIN_H
#define PROT4_MAIN_H

#include "stm32g4xx_hal.h"

void Error_Handler(void);

#define DEC_L_DIR_Pin GPIO_PIN_0
#define DEC_L_DIR_GPIO_Port GPIOB
#define DEC_R_DIR_Pin GPIO_PIN_1
#define DEC_R_DIR_GPIO_Port GPIOB
#define DEC_L_EN_Pin GPIO_PIN_2
#define DEC_L_EN_GPIO_Port GPIOB
#define DEC_R_EN_Pin GPIO_PIN_10
#define DEC_R_EN_GPIO_Port GPIOB
#define DEC_L_READY_Pin GPIO_PIN_2
#define DEC_L_READY_GPIO_Port GPIOC
#define DEC_R_READY_Pin GPIO_PIN_3
#define DEC_R_READY_GPIO_Port GPIOC
#define ARM_SW_Pin GPIO_PIN_0
#define ARM_SW_GPIO_Port GPIOC

#endif
