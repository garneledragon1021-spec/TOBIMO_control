#include "dac.h"

/* 左右のmaxon EC用DEC Module 50/5へ、車輪の電圧指令を出力する。 */
DAC_HandleTypeDef hdac1;
DAC_HandleTypeDef hdac2;

static void init_dac_output(DAC_HandleTypeDef *dac, DAC_TypeDef *instance)
{
    dac->Instance = instance;
    if (HAL_DAC_Init(dac) != HAL_OK) {
        Error_Handler();
    }
    DAC_ChannelConfTypeDef channel = {
        .DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_AUTOMATIC,
        .DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE,
        .DAC_Trigger = DAC_TRIGGER_NONE, .DAC_Trigger2 = DAC_TRIGGER_NONE,
        .DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE,
        .DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_EXTERNAL,
        .DAC_UserTrimming = DAC_TRIMMING_FACTORY,
    };
    if (HAL_DAC_ConfigChannel(dac, &channel, DAC_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }
}

void MX_DAC1_Init(void)
{
    init_dac_output(&hdac1, DAC1);
}

void MX_DAC2_Init(void)
{
    init_dac_output(&hdac2, DAC2);
}

void HAL_DAC_MspInit(DAC_HandleTypeDef *dac)
{
    if (dac->Instance == DAC1) {
        __HAL_RCC_DAC1_CLK_ENABLE();
        GPIO_InitTypeDef config = {
            .Pin = GPIO_PIN_4, .Mode = GPIO_MODE_ANALOG, .Pull = GPIO_NOPULL,
            .Speed = GPIO_SPEED_FREQ_LOW, .Alternate = 0,
        };
        HAL_GPIO_Init(GPIOA, &config);
    } else if (dac->Instance == DAC2) {
        __HAL_RCC_DAC2_CLK_ENABLE();
        GPIO_InitTypeDef config = {
            .Pin = GPIO_PIN_6, .Mode = GPIO_MODE_ANALOG, .Pull = GPIO_NOPULL,
            .Speed = GPIO_SPEED_FREQ_LOW, .Alternate = 0,
        };
        HAL_GPIO_Init(GPIOA, &config);
    }
}
