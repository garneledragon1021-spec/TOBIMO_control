#include "board.h"
#include "as5601.h"
#include "dac.h"
#include "fdcan.h"
#include "i2c.h"
#include "iwdg.h"
#include "tim.h"
#include "usart.h"

#include <stdio.h>
#include <string.h>

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
} BoardPin;

/* maxon EC車輪のDEC出力とA/B相タイマ。配列は左、右の順。 */
static DAC_HandleTypeDef *const maxon_dac[SIDE_COUNT] = {&hdac1, &hdac2};
static TIM_HandleTypeDef *const maxon_encoder[SIDE_COUNT] = {&htim2, &htim4};
static const BoardPin maxon_enable_pin[SIDE_COUNT] = {
    {DEC_L_EN_GPIO_Port, DEC_L_EN_Pin}, {DEC_R_EN_GPIO_Port, DEC_R_EN_Pin},
};
static const BoardPin maxon_direction_pin[SIDE_COUNT] = {
    {DEC_L_DIR_GPIO_Port, DEC_L_DIR_Pin}, {DEC_R_DIR_GPIO_Port, DEC_R_DIR_Pin},
};
/* 股関節サーボはTIM1 CH1（左）とCH2（右）で連続PWMを出力する。 */
static const uint32_t servo_channel[SIDE_COUNT] = {TIM_CHANNEL_1, TIM_CHANNEL_2};
static bool outputs_initialized;
static uint16_t imu_address;
static As5601Config as5601_config;

void board_fault(void)
{
    __disable_irq();
    if (outputs_initialized) {
        /* HALの異常時はDECを無効化し、TIM1の主出力を遮断する。 */
        for (unsigned side = 0; side < SIDE_COUNT; ++side) {
            const BoardPin pin = maxon_enable_pin[side];
            HAL_GPIO_WritePin(pin.port, pin.pin, GPIO_PIN_RESET);
        }
        htim1.Instance->BDTR &= ~TIM_BDTR_MOE;
    }
    for (;;) {
    }
}

static void require_ok(HAL_StatusTypeDef status)
{
    if (status != HAL_OK) {
        board_fault();
    }
}

static bool imu_write(uint8_t address, uint8_t value)
{
    return HAL_I2C_Mem_Write(&hi2c1, imu_address, address, I2C_MEMADD_SIZE_8BIT,
                            &value, 1, 5) == HAL_OK;
}

static void init_imu(void)
{
    /* LSM9DS1のアドレス候補を識別し、加速度とジャイロの読み出しを設定する。 */
    for (uint16_t address = 0x6a; address <= 0x6b; ++address) {
        uint8_t identity = 0;
        imu_address = address << 1;
        if (HAL_I2C_Mem_Read(&hi2c1, imu_address, 0x0f, I2C_MEMADD_SIZE_8BIT,
                            &identity, 1, 5) == HAL_OK && identity == 0x68 &&
            imu_write(0x22, 0x44) && imu_write(0x10, 0x60) && imu_write(0x20, 0x60)) {
            return;
        }
    }
    imu_address = 0;
}

void board_init(void)
{
    outputs_initialized = true;
    /* AS5601のA/B分解能を設定してから、車輪のカウントを開始する。 */
    as5601_config = as5601_configure(&hi2c1);
    for (unsigned side = 0; side < SIDE_COUNT; ++side) {
        require_ok(HAL_DAC_SetValue(maxon_dac[side], DAC_CHANNEL_1, DAC_ALIGN_12B_R, 0));
        require_ok(HAL_DAC_Start(maxon_dac[side], DAC_CHANNEL_1));
        require_ok(HAL_TIM_Encoder_Start(maxon_encoder[side], TIM_CHANNEL_ALL));
    }

    /* 最初のPWM周期から90°を指令できるよう、開始前に両CCRの値を反映する。 */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, SERVO_NEUTRAL_US);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, SERVO_NEUTRAL_US);
    require_ok(HAL_TIM_GenerateEvent(&htim1, TIM_EVENTSOURCE_UPDATE));
    require_ok(HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1));
    require_ok(HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2));

    /* FDCAN1は脚QDD（EL05）の拡張IDフレームを受信する。 */
    require_ok(HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_ACCEPT_IN_RX_FIFO0,
                                          FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE));
    require_ok(HAL_FDCAN_Start(&hfdcan1));
    init_imu();
}

uint32_t board_now(void)
{
    return HAL_GetTick();
}

void board_watchdog(void)
{
    require_ok(HAL_IWDG_Refresh(&hiwdg));
}

void board_read_inputs(BenchInputs *inputs, uint32_t counts[SIDE_COUNT])
{
    inputs->interlock = HAL_GPIO_ReadPin(ARM_SW_GPIO_Port, ARM_SW_Pin) == GPIO_PIN_SET;
    for (unsigned side = 0; side < SIDE_COUNT; ++side) {
        counts[side] = __HAL_TIM_GET_COUNTER(maxon_encoder[side]);
    }
}

void board_apply(const BenchOutputs *outputs)
{
    for (unsigned side = 0; side < SIDE_COUNT; ++side) {
        const BoardPin enable = maxon_enable_pin[side];
        const BoardPin direction = maxon_direction_pin[side];

        /* maxon ECのDECは停止時にEnableを先に下げ、起動時にDACの値を先に適用する。 */
        if (!outputs->maxon_enable[side]) {
            HAL_GPIO_WritePin(enable.port, enable.pin, GPIO_PIN_RESET);
        }
        if (outputs->maxon_direction_valid[side]) {
            HAL_GPIO_WritePin(direction.port, direction.pin,
                              outputs->maxon_direction[side] ? GPIO_PIN_SET : GPIO_PIN_RESET);
        }
        require_ok(HAL_DAC_SetValue(maxon_dac[side], DAC_CHANNEL_1, DAC_ALIGN_12B_R,
                                   outputs->maxon_dac[side]));
        if (outputs->maxon_enable[side]) {
            HAL_GPIO_WritePin(enable.port, enable.pin, GPIO_PIN_SET);
        }

        /* サーボの周期を維持し、次の周期の先頭でパルス幅だけを切り替える。 */
        __HAL_TIM_SET_COMPARE(&htim1, servo_channel[side], outputs->servo_pwm_us[side]);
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
    (void)HAL_UART_Transmit(&huart2, (const uint8_t *)text, (uint16_t)strlen(text), 30);
}

void board_print_as5601_status(void)
{
    if (as5601_config.status == AS5601_CONFIG_WRITE_ERROR) {
        board_print("AS5601 WRITE_ERR\r\n");
    } else if (as5601_config.status == AS5601_CONFIG_READ_ERROR) {
        board_print("AS5601 READ_ERR\r\n");
    } else {
        char line[32];
        snprintf(line, sizeof line, "AS5601 ABN=0x%02X %s\r\n",
                 (unsigned)as5601_config.abn,
                 as5601_config.status == AS5601_CONFIG_OK ? "OK" : "MISMATCH");
        board_print(line);
    }
}

static bool imu_vector(uint8_t reg, int16_t values[3])
{
    /* LSM9DS1のXYZを、下位バイトから並ぶ符号付き16ビット値として読む。 */
    uint8_t bytes[6];
    if (HAL_I2C_Mem_Read(&hi2c1, imu_address, reg, I2C_MEMADD_SIZE_8BIT,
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
    /* EL05 QDDは29ビット拡張IDのClassic CAN、ペイロードは8バイト。 */
    FDCAN_TxHeaderTypeDef header = {.Identifier = frame->identifier, .IdType = FDCAN_EXTENDED_ID,
        .TxFrameType = FDCAN_DATA_FRAME, .DataLength = FDCAN_DLC_BYTES_8,
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE, .BitRateSwitch = FDCAN_BRS_OFF,
        .FDFormat = FDCAN_CLASSIC_CAN, .TxEventFifoControl = FDCAN_NO_TX_EVENTS};
    uint8_t data[8];
    memcpy(data, frame->data, sizeof data);
    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, data) == HAL_OK;
}

bool board_can_receive(El05Frame *frame)
{
    if (!HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0)) {
        return false;
    }
    FDCAN_RxHeaderTypeDef header;
    /* HAL takes the length from the received frame before returning it. */
    uint8_t data[64];
    if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &header, data) != HAL_OK ||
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
    return HAL_FDCAN_GetProtocolStatus(&hfdcan1, &status) == HAL_OK &&
           !status.BusOff && !status.ErrorPassive;
}
