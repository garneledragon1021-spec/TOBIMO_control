#include "fdcan.h"

/* 左右の脚QDD（EL05）とのClassic CAN通信。PCLK1が16 MHzのとき1 Mbps。 */
FDCAN_HandleTypeDef hfdcan1;

void MX_FDCAN1_Init(void)
{
    hfdcan1.Instance = FDCAN1;
    hfdcan1.Init = (FDCAN_InitTypeDef){
        .ClockDivider = FDCAN_CLOCK_DIV1, .FrameFormat = FDCAN_FRAME_CLASSIC,
        .Mode = FDCAN_MODE_NORMAL, .AutoRetransmission = DISABLE,
        .TransmitPause = DISABLE, .ProtocolException = DISABLE,
        .NominalPrescaler = 1, .NominalSyncJumpWidth = 2,
        .NominalTimeSeg1 = 13, .NominalTimeSeg2 = 2,
        .DataPrescaler = 1, .DataSyncJumpWidth = 1, .DataTimeSeg1 = 1, .DataTimeSeg2 = 1,
        .TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION,
    };
    if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK) {
        Error_Handler();
    }
}

void HAL_FDCAN_MspInit(FDCAN_HandleTypeDef *can)
{
    if (can->Instance == FDCAN1) {
        __HAL_RCC_FDCAN_CONFIG(RCC_FDCANCLKSOURCE_PCLK1);
        __HAL_RCC_FDCAN_CLK_ENABLE();
        GPIO_InitTypeDef config = {
            .Pin = GPIO_PIN_11 | GPIO_PIN_12, .Mode = GPIO_MODE_AF_PP, .Pull = GPIO_NOPULL,
            .Speed = GPIO_SPEED_FREQ_LOW, .Alternate = GPIO_AF9_FDCAN1,
        };
        HAL_GPIO_Init(GPIOA, &config);
    }
}
