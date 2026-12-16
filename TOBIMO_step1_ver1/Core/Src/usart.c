#include "usart.h"

/* ST-LINK仮想COM経由でPCとコマンド・状態をやり取りするUSART2。 */
UART_HandleTypeDef huart2;

void MX_USART2_UART_Init(void)
{
    huart2.Instance = USART2;
    huart2.Init = (UART_InitTypeDef){
        .BaudRate = 115200, .WordLength = UART_WORDLENGTH_8B, .StopBits = UART_STOPBITS_1,
        .Parity = UART_PARITY_NONE, .Mode = UART_MODE_TX_RX, .HwFlowCtl = UART_HWCONTROL_NONE,
        .OverSampling = UART_OVERSAMPLING_16, .ClockPrescaler = UART_PRESCALER_DIV1,
    };
    if (HAL_UART_Init(&huart2) != HAL_OK) {
        Error_Handler();
    }
}

void HAL_UART_MspInit(UART_HandleTypeDef *uart)
{
    if (uart->Instance == USART2) {
        __HAL_RCC_USART2_CONFIG(RCC_USART2CLKSOURCE_PCLK1);
        __HAL_RCC_USART2_CLK_ENABLE();
        GPIO_InitTypeDef config = {
            .Pin = GPIO_PIN_2 | GPIO_PIN_3, .Mode = GPIO_MODE_AF_PP, .Pull = GPIO_NOPULL,
            .Speed = GPIO_SPEED_FREQ_LOW, .Alternate = GPIO_AF7_USART2,
        };
        HAL_GPIO_Init(GPIOA, &config);
    }
}
