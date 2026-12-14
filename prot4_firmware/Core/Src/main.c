#include "main.h"

/* USER CODE BEGIN Includes */
#include "app.h"
#include "board.h"
/* USER CODE END Includes */

DAC_HandleTypeDef hdac1;
DAC_HandleTypeDef hdac2;
FDCAN_HandleTypeDef hfdcan1;
I2C_HandleTypeDef hi2c1;
IWDG_HandleTypeDef hiwdg;
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;
UART_HandleTypeDef huart2;

void SystemClock_Config(void);
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);
static void MX_GPIO_Init(void);
static void MX_DAC1_Init(void);
static void MX_DAC2_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_I2C1_Init(void);
static void MX_IWDG_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART2_UART_Init(void);

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_DAC1_Init();
    MX_DAC2_Init();
    MX_FDCAN1_Init();
    MX_I2C1_Init();
    MX_TIM1_Init();
    MX_TIM2_Init();
    MX_TIM4_Init();
    MX_USART2_UART_Init();
    MX_IWDG_Init();

    /* USER CODE BEGIN 2 */
    app_run();
    /* USER CODE END 2 */

    /* USER CODE BEGIN WHILE */
    while (1) {
        /* USER CODE END WHILE */
        /* USER CODE BEGIN 3 */
    }
    /* USER CODE END 3 */
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {
        .OscillatorType = RCC_OSCILLATORTYPE_HSI | RCC_OSCILLATORTYPE_LSI,
        .HSIState = RCC_HSI_ON,
        .HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT,
        .LSIState = RCC_LSI_ON,
        .PLL.PLLState = RCC_PLL_NONE,
    };
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitTypeDef clocks = {
        .ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2,
        .SYSCLKSource = RCC_SYSCLKSOURCE_HSI,
        .AHBCLKDivider = RCC_SYSCLK_DIV1,
        .APB1CLKDivider = RCC_HCLK_DIV1,
        .APB2CLKDivider = RCC_HCLK_DIV1,
    };
    if (HAL_RCC_ClockConfig(&clocks, FLASH_LATENCY_0) != HAL_OK) {
        Error_Handler();
    }
}

static void MX_GPIO_Init(void)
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

static void MX_DAC1_Init(void)
{
    init_dac_output(&hdac1, DAC1);
}

static void MX_DAC2_Init(void)
{
    init_dac_output(&hdac2, DAC2);
}

static void MX_FDCAN1_Init(void)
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

static void MX_I2C1_Init(void)
{
    hi2c1.Instance = I2C1;
    hi2c1.Init = (I2C_InitTypeDef){.Timing = 0x00303d5b, .AddressingMode = I2C_ADDRESSINGMODE_7BIT};
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
        Error_Handler();
    }
}

static void MX_IWDG_Init(void)
{
    hiwdg.Instance = IWDG;
    hiwdg.Init = (IWDG_InitTypeDef){.Prescaler = IWDG_PRESCALER_32, .Reload = 199, .Window = 4095};
    if (HAL_IWDG_Init(&hiwdg) != HAL_OK) {
        Error_Handler();
    }
}

static void MX_TIM1_Init(void)
{
    htim1.Instance = TIM1;
    htim1.Init = (TIM_Base_InitTypeDef){
        .Prescaler = 15, .CounterMode = TIM_COUNTERMODE_UP, .Period = 19999,
    };
    const TIM_OC_InitTypeDef pwm = {.OCMode = TIM_OCMODE_PWM1, .OCPolarity = TIM_OCPOLARITY_HIGH};
    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK ||
        HAL_TIM_PWM_ConfigChannel(&htim1, &pwm, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_ConfigChannel(&htim1, &pwm, TIM_CHANNEL_2) != HAL_OK) {
        Error_Handler();
    }
    HAL_TIM_MspPostInit(&htim1);
}

static void init_encoder_timer(TIM_HandleTypeDef *timer, TIM_TypeDef *instance, uint32_t period)
{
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

static void MX_TIM2_Init(void)
{
    init_encoder_timer(&htim2, TIM2, UINT32_MAX);
}

static void MX_TIM4_Init(void)
{
    init_encoder_timer(&htim4, TIM4, UINT16_MAX);
}

static void MX_USART2_UART_Init(void)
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

void Error_Handler(void)
{
    /* USER CODE BEGIN Error_Handler_Debug */
    board_fault();
    /* USER CODE END Error_Handler_Debug */
}
