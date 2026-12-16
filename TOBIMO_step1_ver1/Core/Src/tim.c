#include "tim.h"

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;

static void init_encoder_timer(TIM_HandleTypeDef *timer, TIM_TypeDef *instance, uint32_t period)
{
    /* maxon ECのA/B相を両方カウントする。左TIM2は32ビット、右TIM4は16ビット。 */
    timer->Instance = instance;
    timer->Init = (TIM_Base_InitTypeDef){.CounterMode = TIM_COUNTERMODE_UP, .Period = period};
    const TIM_Encoder_InitTypeDef input = {
        .EncoderMode = TIM_ENCODERMODE_TI12,
        .IC1Polarity = TIM_ICPOLARITY_RISING, .IC1Selection = TIM_ICSELECTION_DIRECTTI,
        .IC1Prescaler = TIM_ICPSC_DIV1, .IC1Filter = 4,
        .IC2Polarity = TIM_ICPOLARITY_RISING, .IC2Selection = TIM_ICSELECTION_DIRECTTI,
        .IC2Prescaler = TIM_ICPSC_DIV1, .IC2Filter = 4,
    };
    if (HAL_TIM_Encoder_Init(timer, &input) != HAL_OK) {
        Error_Handler();
    }
}

void MX_TIM1_Init(void)
{
    /* 股関節サーボ用。16 MHzを16分周して1 µs/カウント、20 ms周期にする。 */
    htim1.Instance = TIM1;
    htim1.Init = (TIM_Base_InitTypeDef){
        .Prescaler = 15, .CounterMode = TIM_COUNTERMODE_UP, .Period = 19999,
    };
    const TIM_OC_InitTypeDef pwm = {.OCMode = TIM_OCMODE_PWM1, .OCPolarity = TIM_OCPOLARITY_HIGH};
    /* board_initで90°の比較値を反映してから、左右のPWMを開始する。 */
    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK ||
        HAL_TIM_PWM_ConfigChannel(&htim1, &pwm, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_ConfigChannel(&htim1, &pwm, TIM_CHANNEL_2) != HAL_OK) {
        Error_Handler();
    }
    HAL_TIM_MspPostInit(&htim1);
}

void MX_TIM2_Init(void)
{
    init_encoder_timer(&htim2, TIM2, UINT32_MAX);
}

void MX_TIM4_Init(void)
{
    init_encoder_timer(&htim4, TIM4, UINT16_MAX);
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
        GPIO_InitTypeDef config = {
            .Pin = GPIO_PIN_8 | GPIO_PIN_9, .Mode = GPIO_MODE_AF_PP, .Pull = GPIO_PULLDOWN,
            .Speed = GPIO_SPEED_FREQ_LOW, .Alternate = GPIO_AF6_TIM1,
        };
        HAL_GPIO_Init(GPIOA, &config);
    }
}

void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef *timer)
{
    if (timer->Instance == TIM2) {
        __HAL_RCC_TIM2_CLK_ENABLE();
        GPIO_InitTypeDef config = {
            .Pin = GPIO_PIN_0 | GPIO_PIN_1, .Mode = GPIO_MODE_AF_PP, .Pull = GPIO_NOPULL,
            .Speed = GPIO_SPEED_FREQ_LOW, .Alternate = GPIO_AF1_TIM2,
        };
        HAL_GPIO_Init(GPIOA, &config);
    } else if (timer->Instance == TIM4) {
        __HAL_RCC_TIM4_CLK_ENABLE();
        GPIO_InitTypeDef config = {
            .Pin = GPIO_PIN_6 | GPIO_PIN_7, .Mode = GPIO_MODE_AF_PP, .Pull = GPIO_NOPULL,
            .Speed = GPIO_SPEED_FREQ_LOW, .Alternate = GPIO_AF2_TIM4,
        };
        HAL_GPIO_Init(GPIOB, &config);
    }
}
