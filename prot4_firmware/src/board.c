#include "board.h"
#include "stm32g4xx_hal.h"

#include <string.h>

static DAC_HandleTypeDef left_dac = {.Instance = DAC1};
static DAC_HandleTypeDef right_dac = {.Instance = DAC2};
static DAC_HandleTypeDef *const wheel_dac[SIDE_COUNT] = {&left_dac, &right_dac};
static TIM_HandleTypeDef servo_timer = {.Instance = TIM1};
static TIM_HandleTypeDef encoder[SIDE_COUNT] = {{.Instance = TIM2}, {.Instance = TIM4}};
static UART_HandleTypeDef console = {.Instance = USART2};
static FDCAN_HandleTypeDef can = {.Instance = FDCAN1};
static I2C_HandleTypeDef i2c = {.Instance = I2C1};
static IWDG_HandleTypeDef watchdog = {.Instance = IWDG};
static const uint16_t enable_pin[SIDE_COUNT] = {GPIO_PIN_2, GPIO_PIN_10};
static const uint16_t direction_pin[SIDE_COUNT] = {GPIO_PIN_0, GPIO_PIN_1};
static const uint16_t ready_pin[SIDE_COUNT] = {GPIO_PIN_2, GPIO_PIN_3};
static const uint32_t servo_channel[SIDE_COUNT] = {TIM_CHANNEL_1, TIM_CHANNEL_2};
static bool servo_running[SIDE_COUNT];
static uint16_t imu_address;

static void require_ok(HAL_StatusTypeDef status)
{
    if (status != HAL_OK) {
        GPIOB->BSRR = (uint32_t)(GPIO_PIN_2 | GPIO_PIN_10) << 16;
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        __disable_irq();
        for (;;) {
        }
    }
}

static void gpio(GPIO_TypeDef *port, uint32_t pins, uint32_t mode, uint32_t pull, uint32_t af)
{
    GPIO_InitTypeDef config = {.Pin = pins, .Mode = mode, .Pull = pull,
                              .Speed = GPIO_SPEED_FREQ_LOW, .Alternate = af};
    HAL_GPIO_Init(port, &config);
}

static void init_encoders(void)
{
    TIM_Encoder_InitTypeDef input = {.EncoderMode = TIM_ENCODERMODE_TI12,
        .IC1Polarity = TIM_ICPOLARITY_RISING, .IC1Selection = TIM_ICSELECTION_DIRECTTI,
        .IC1Prescaler = TIM_ICPSC_DIV1, .IC1Filter = 4,
        .IC2Polarity = TIM_ICPOLARITY_RISING, .IC2Selection = TIM_ICSELECTION_DIRECTTI,
        .IC2Prescaler = TIM_ICPSC_DIV1, .IC2Filter = 4};
    for (unsigned side = 0; side < SIDE_COUNT; ++side) {
        encoder[side].Init.CounterMode = TIM_COUNTERMODE_UP;
        encoder[side].Init.Period = side == SIDE_LEFT ? UINT32_MAX : UINT16_MAX;
        require_ok(HAL_TIM_Encoder_Init(&encoder[side], &input));
        require_ok(HAL_TIM_Encoder_Start(&encoder[side], TIM_CHANNEL_ALL));
    }
}

static void init_wheel_outputs(void)
{
    DAC_ChannelConfTypeDef config = {.DAC_Trigger = DAC_TRIGGER_NONE,
        .DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE,
        .DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_EXTERNAL,
        .DAC_UserTrimming = DAC_TRIMMING_FACTORY};
    for (unsigned side = 0; side < SIDE_COUNT; ++side) {
        require_ok(HAL_DAC_Init(wheel_dac[side]));
        require_ok(HAL_DAC_ConfigChannel(wheel_dac[side], &config, DAC_CHANNEL_1));
        require_ok(HAL_DAC_SetValue(wheel_dac[side], DAC_CHANNEL_1, DAC_ALIGN_12B_R, 0));
        require_ok(HAL_DAC_Start(wheel_dac[side], DAC_CHANNEL_1));
    }
}

static void init_servo(void)
{
    servo_timer.Init.Prescaler = 15;
    servo_timer.Init.CounterMode = TIM_COUNTERMODE_UP;
    servo_timer.Init.Period = 19999;
    require_ok(HAL_TIM_PWM_Init(&servo_timer));
    TIM_OC_InitTypeDef pwm = {.OCMode = TIM_OCMODE_PWM1, .Pulse = 0,
                              .OCPolarity = TIM_OCPOLARITY_HIGH};
    require_ok(HAL_TIM_PWM_ConfigChannel(&servo_timer, &pwm, TIM_CHANNEL_1));
    require_ok(HAL_TIM_PWM_ConfigChannel(&servo_timer, &pwm, TIM_CHANNEL_2));
}

static void init_can(void)
{
    __HAL_RCC_FDCAN_CONFIG(RCC_FDCANCLKSOURCE_PCLK1);
    can.Init = (FDCAN_InitTypeDef){
        .ClockDivider = FDCAN_CLOCK_DIV1, .FrameFormat = FDCAN_FRAME_CLASSIC,
        .Mode = FDCAN_MODE_NORMAL, .AutoRetransmission = DISABLE,
        .TransmitPause = DISABLE, .ProtocolException = DISABLE,
        .NominalPrescaler = 1, .NominalSyncJumpWidth = 2,
        .NominalTimeSeg1 = 13, .NominalTimeSeg2 = 2,
        .DataPrescaler = 1, .DataSyncJumpWidth = 1, .DataTimeSeg1 = 1, .DataTimeSeg2 = 1,
        .TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION};
    require_ok(HAL_FDCAN_Init(&can));
    require_ok(HAL_FDCAN_ConfigGlobalFilter(&can, FDCAN_REJECT, FDCAN_ACCEPT_IN_RX_FIFO0,
                                            FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE));
    require_ok(HAL_FDCAN_Start(&can));
}

static bool imu_write(uint8_t address, uint8_t value)
{
    return HAL_I2C_Mem_Write(&i2c, imu_address, address, I2C_MEMADD_SIZE_8BIT,
                            &value, 1, 5) == HAL_OK;
}

static void init_imu(void)
{
    i2c.Init = (I2C_InitTypeDef){.Timing = 0x00303d5b, .AddressingMode = I2C_ADDRESSINGMODE_7BIT};
    require_ok(HAL_I2C_Init(&i2c));
    for (uint16_t address = 0x6a; address <= 0x6b; ++address) {
        uint8_t identity = 0;
        imu_address = address << 1;
        if (HAL_I2C_Mem_Read(&i2c, imu_address, 0x0f, I2C_MEMADD_SIZE_8BIT,
                            &identity, 1, 5) == HAL_OK && identity == 0x68 &&
            imu_write(0x22, 0x44) && imu_write(0x10, 0x60) && imu_write(0x20, 0x60)) {
            return;
        }
    }
    imu_address = 0;
}

void board_init(void)
{
    HAL_Init();
    /* The reset clock is HSI16. Explicitly keep all bus clocks at 16 MHz. */
    RCC_ClkInitTypeDef clocks = {.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
            RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2, .SYSCLKSource = RCC_SYSCLKSOURCE_HSI,
        .AHBCLKDivider = RCC_SYSCLK_DIV1, .APB1CLKDivider = RCC_HCLK_DIV1,
        .APB2CLKDivider = RCC_HCLK_DIV1};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_10, GPIO_PIN_RESET);
    gpio(GPIOB, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_10, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);
    gpio(GPIOC, GPIO_PIN_0 | GPIO_PIN_2 | GPIO_PIN_3, GPIO_MODE_INPUT, GPIO_PULLDOWN, 0);
    require_ok(HAL_RCC_ClockConfig(&clocks, FLASH_LATENCY_0));

    __HAL_RCC_DAC1_CLK_ENABLE();
    __HAL_RCC_DAC2_CLK_ENABLE();
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_FDCAN_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();
    gpio(GPIOA, GPIO_PIN_4 | GPIO_PIN_6, GPIO_MODE_ANALOG, GPIO_NOPULL, 0);
    gpio(GPIOA, GPIO_PIN_0 | GPIO_PIN_1, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF1_TIM2);
    gpio(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF2_TIM4);
    gpio(GPIOA, GPIO_PIN_8 | GPIO_PIN_9, GPIO_MODE_AF_PP, GPIO_PULLDOWN, GPIO_AF6_TIM1);
    gpio(GPIOA, GPIO_PIN_2 | GPIO_PIN_3, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF7_USART2);
    gpio(GPIOA, GPIO_PIN_11 | GPIO_PIN_12, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF9_FDCAN1);
    gpio(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_MODE_AF_OD, GPIO_NOPULL, GPIO_AF4_I2C1);

    console.Init = (UART_InitTypeDef){.BaudRate = 115200, .WordLength = UART_WORDLENGTH_8B,
        .StopBits = UART_STOPBITS_1, .Parity = UART_PARITY_NONE, .Mode = UART_MODE_TX_RX,
        .HwFlowCtl = UART_HWCONTROL_NONE, .OverSampling = UART_OVERSAMPLING_16,
        .ClockPrescaler = UART_PRESCALER_DIV1};
    require_ok(HAL_UART_Init(&console));
    init_wheel_outputs();
    init_servo();
    init_encoders();
    init_can();
    init_imu();

    watchdog.Init = (IWDG_InitTypeDef){.Prescaler = IWDG_PRESCALER_32, .Reload = 199, .Window = 4095};
    require_ok(HAL_IWDG_Init(&watchdog));
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

uint32_t board_now(void)
{
    return HAL_GetTick();
}

void board_watchdog(void)
{
    require_ok(HAL_IWDG_Refresh(&watchdog));
}

void board_read_inputs(BenchInputs *inputs, uint32_t counts[SIDE_COUNT])
{
    inputs->interlock = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_0) == GPIO_PIN_SET;
    for (unsigned side = 0; side < SIDE_COUNT; ++side) {
        inputs->ready[side] = HAL_GPIO_ReadPin(GPIOC, ready_pin[side]) == GPIO_PIN_SET;
        counts[side] = __HAL_TIM_GET_COUNTER(&encoder[side]);
    }
}

void board_apply(const BenchOutputs *outputs)
{
    for (unsigned side = 0; side < SIDE_COUNT; ++side) {
        if (!outputs->wheel_enable[side]) {
            HAL_GPIO_WritePin(GPIOB, enable_pin[side], GPIO_PIN_RESET);
        }
        if (outputs->direction_valid[side]) {
            HAL_GPIO_WritePin(GPIOB, direction_pin[side],
                              outputs->direction[side] ? GPIO_PIN_SET : GPIO_PIN_RESET);
        }
        require_ok(HAL_DAC_SetValue(wheel_dac[side], DAC_CHANNEL_1, DAC_ALIGN_12B_R,
                                   outputs->wheel_dac[side]));
        if (outputs->wheel_enable[side]) {
            HAL_GPIO_WritePin(GPIOB, enable_pin[side], GPIO_PIN_SET);
        }

        uint16_t pulse = outputs->servo_pwm_us[side];
        const uint32_t channel = servo_channel[side];
        if (pulse && !servo_running[side]) {
            __HAL_TIM_SET_COMPARE(&servo_timer, channel, pulse);
            require_ok(HAL_TIM_GenerateEvent(&servo_timer, TIM_EVENTSOURCE_UPDATE));
            require_ok(HAL_TIM_PWM_Start(&servo_timer, channel));
            servo_running[side] = true;
        } else if (!pulse && servo_running[side]) {
            require_ok(HAL_TIM_PWM_Stop(&servo_timer, channel));
            __HAL_TIM_SET_COMPARE(&servo_timer, channel, 0);
            servo_running[side] = false;
        }
    }
}

int board_read_byte(void)
{
    if (USART2->ISR & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) {
        USART2->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
        USART2->RQR = USART_RQR_RXFRQ;
        return -2;
    }
    return (USART2->ISR & USART_ISR_RXNE_RXFNE) ? (int)(USART2->RDR & 0xffu) : -1;
}

void board_print(const char *text)
{
    (void)HAL_UART_Transmit(&console, (const uint8_t *)text, (uint16_t)strlen(text), 30);
}

static bool imu_vector(uint8_t reg, int16_t values[3])
{
    uint8_t bytes[6];
    if (HAL_I2C_Mem_Read(&i2c, imu_address, reg, I2C_MEMADD_SIZE_8BIT,
                        bytes, sizeof bytes, 5) != HAL_OK) {
        return false;
    }
    for (unsigned axis = 0; axis < 3; ++axis) {
        values[axis] = (int16_t)((uint16_t)bytes[2 * axis] | (uint16_t)(bytes[2 * axis + 1] << 8));
    }
    return true;
}

bool board_read_imu(ImuRaw *imu)
{
    return imu_address && imu_vector(0x18, imu->gyro) && imu_vector(0x28, imu->accel);
}

bool board_can_send(const El05Frame *frame)
{
    FDCAN_TxHeaderTypeDef header = {.Identifier = frame->identifier, .IdType = FDCAN_EXTENDED_ID,
        .TxFrameType = FDCAN_DATA_FRAME, .DataLength = FDCAN_DLC_BYTES_8,
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE, .BitRateSwitch = FDCAN_BRS_OFF,
        .FDFormat = FDCAN_CLASSIC_CAN, .TxEventFifoControl = FDCAN_NO_TX_EVENTS};
    uint8_t data[8];
    memcpy(data, frame->data, sizeof data);
    return HAL_FDCAN_AddMessageToTxFifoQ(&can, &header, data) == HAL_OK;
}

bool board_can_receive(El05Frame *frame)
{
    if (!HAL_FDCAN_GetRxFifoFillLevel(&can, FDCAN_RX_FIFO0)) {
        return false;
    }
    FDCAN_RxHeaderTypeDef header;
    /* HAL takes the length from the received frame before returning it. */
    uint8_t data[64];
    if (HAL_FDCAN_GetRxMessage(&can, FDCAN_RX_FIFO0, &header, data) != HAL_OK ||
        header.IdType != FDCAN_EXTENDED_ID || header.RxFrameType != FDCAN_DATA_FRAME ||
        header.DataLength != FDCAN_DLC_BYTES_8 || header.FDFormat != FDCAN_CLASSIC_CAN) {
        return false;
    }
    frame->identifier = header.Identifier;
    memcpy(frame->data, data, sizeof frame->data);
    return true;
}

bool board_can_healthy(void)
{
    FDCAN_ProtocolStatusTypeDef status;
    return HAL_FDCAN_GetProtocolStatus(&can, &status) == HAL_OK &&
           !status.BusOff && !status.ErrorPassive;
}
