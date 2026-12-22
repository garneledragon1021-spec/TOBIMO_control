#include "board.h"
#include "as5601.h"
#include "dac.h"
#include "fdcan.h"
#include "i2c.h"
#include "iwdg.h"
#include "robot_config.h"
#include "tim.h"
#include "usart.h"

#include <string.h>
#include <stdio.h>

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
static const uint32_t encoder_mask[SIDE_COUNT] = {UINT32_MAX, UINT16_MAX};
static const uint16_t encoder_cpr[SIDE_COUNT] = {MAXON_LEFT_ENCODER_CPR, MAXON_RIGHT_ENCODER_CPR};
/* TIM6が左、TIM7が右の独立した1 ms周期割込み。 */
static WheelFeedback wheel_feedback[SIDE_COUNT];
static bool outputs_initialized;
static uint16_t imu_address;
static bool as5601_write_ok;
static uint32_t can_pending_buffer, can_pending_at;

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
        board_can_cancel_pending();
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
    as5601_write_ok = as5601_configure_shared(&hi2c1);
    for (unsigned side = 0; side < SIDE_COUNT; ++side) {
        require_ok(HAL_DAC_SetValue(maxon_dac[side], DAC_CHANNEL_1, DAC_ALIGN_12B_R, 0));
        require_ok(HAL_DAC_Start(maxon_dac[side], DAC_CHANNEL_1));
        require_ok(HAL_TIM_Encoder_Start(maxon_encoder[side], TIM_CHANNEL_ALL));
        WheelFeedback *feedback = &wheel_feedback[side];
        feedback->count = __HAL_TIM_GET_COUNTER(maxon_encoder[side]);
        feedback->moved_at = HAL_GetTick();
        encoder_speed_init(&feedback->speed, encoder_cpr[side], encoder_mask[side],
                           feedback->count, feedback->moved_at);
    }

    /* 最初のPWM周期から90°を指令できるよう、開始前に両CCRの値を反映する。 */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, SERVO_NEUTRAL_US);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, SERVO_NEUTRAL_US);
    require_ok(HAL_TIM_GenerateEvent(&htim1, TIM_EVENTSOURCE_UPDATE));
    require_ok(HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1));
    require_ok(HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2));

    /* FDCAN1は脚QDD（EL05）の拡張IDフレームを受信する。 */
    FDCAN_FilterTypeDef filter = {
        .IdType = FDCAN_EXTENDED_ID, .FilterIndex = 0, .FilterType = FDCAN_FILTER_MASK,
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
        .FilterID1 = QDD_HOST_CAN_ID, .FilterID2 = 0xffu,
    };
    require_ok(HAL_FDCAN_ConfigFilter(&hfdcan1, &filter));
    require_ok(HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                          FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE));
    require_ok(HAL_FDCAN_Start(&hfdcan1));
    init_imu();
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
    __HAL_TIM_CLEAR_FLAG(&htim7, TIM_FLAG_UPDATE);
    require_ok(HAL_TIM_Base_Start_IT(&htim6));
    require_ok(HAL_TIM_Base_Start_IT(&htim7));
}

uint32_t board_now(void)
{
    return HAL_GetTick();
}

void board_watchdog(void)
{
    require_ok(HAL_IWDG_Refresh(&hiwdg));
}

void board_delay(uint32_t ms)
{
    HAL_Delay(ms);
}

void board_read_inputs(BenchInputs *inputs, WheelFeedback feedback[SIDE_COUNT])
{
    inputs->interlock = HAL_GPIO_ReadPin(ARM_SW_GPIO_Port, ARM_SW_Pin) == GPIO_PIN_SET;
    /* ISRが書いている64ビット積算値を含め、一貫したコピーを取り出す。 */
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    memcpy(feedback, wheel_feedback, sizeof wheel_feedback);
    __set_PRIMASK(primask);
}

void board_reset_encoder_speed(Side side, uint16_t cpr)
{
    /* CPRの変更は割込みとの競合を防いで反映する。静止判定の時刻は維持する。 */
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    WheelFeedback *feedback = &wheel_feedback[side];
    encoder_speed_init(&feedback->speed, cpr, encoder_mask[side],
                       feedback->count, HAL_GetTick());
    __set_PRIMASK(primask);
}

static void sample_encoder(Side side)
{
    WheelFeedback *feedback = &wheel_feedback[side];
    const uint32_t count = __HAL_TIM_GET_COUNTER(maxon_encoder[side]);
    const uint32_t now = HAL_GetTick();
    if (count != feedback->count) {
        feedback->count = count;
        feedback->moved_at = now;
    }
    (void)encoder_speed_update(&feedback->speed, count, now);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *timer)
{
    /* A/B相はタイマのハードウェアで計数し、ISRではカウントとRPMだけ更新する。 */
    if (timer->Instance == TIM6) {
        sample_encoder(SIDE_LEFT);
    } else if (timer->Instance == TIM7) {
        sample_encoder(SIDE_RIGHT);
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
    if (LPUART1->ISR & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) {
        LPUART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
        LPUART1->RQR = USART_RQR_RXFRQ;
        return -2;
    }
    return (LPUART1->ISR & USART_ISR_RXNE_RXFNE) ? (int)(LPUART1->RDR & 0xffu) : -1;
}

void board_print(const char *text)
{
    (void)HAL_UART_Transmit(&hlpuart1, (const uint8_t *)text, (uint16_t)strlen(text), 30);
}

void board_print_as5601_status(void)
{
    board_print(as5601_write_ok ? "AS5601 SHARED WRITE_ACK ABN=0x08\r\n"
                               : "AS5601 SHARED WRITE_ERR\r\n");
}

void board_print_as5601_magnetic(void)
{
    As5601MagneticSample sample;
    if (!as5601_read_single(&hi2c1, &sample)) {
        board_print("AS5601 MAG READ_ERR\r\n");
        return;
    }
    char line[128];
    snprintf(line, sizeof line,
             "AS5601 SINGLE RAW_ANGLE=%u AGC=%u MAGNITUDE=%u MD=%u ML=%u MH=%u\r\n",
             (unsigned)sample.raw_angle, (unsigned)sample.agc, (unsigned)sample.magnitude,
             (unsigned)((sample.status >> 5) & 1u), (unsigned)((sample.status >> 4) & 1u),
             (unsigned)((sample.status >> 3) & 1u));
    board_print(line);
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

bool board_read_imu_fresh(ImuRaw *imu, bool *ready)
{
    uint8_t status = 0;
    *ready = false;
    if (!imu_address || HAL_I2C_Mem_Read(&hi2c1, imu_address, 0x17, I2C_MEMADD_SIZE_8BIT,
                                        &status, 1, 5) != HAL_OK) return false;
    if ((status & 0x03u) != 0x03u) return true;
    *ready = board_read_imu(imu);
    return *ready;
}

/* 添付版の29ビット拡張ID。下位8ビットだけを左右の送信先で切り替える。 */
static uint32_t RobStride_MakeExtId(uint8_t comm_type, uint16_t host_id, uint8_t motor_id)
{
    return ((uint32_t)(comm_type & 0x1fu) << 24) | ((uint32_t)host_id << 8) | motor_id;
}

bool RobStride_SendFrame(uint8_t motor_id, uint8_t comm_type, const uint8_t data[8])
{
    if (!motor_id || (motor_id != QDD_LEFT_CAN_ID && motor_id != QDD_RIGHT_CAN_ID) ||
        !data || comm_type > 0x1fu) {
        return false;
    }
    /* 自動再送時にも前回の指令を追跡し、停止前にキャンセルできるようにする。 */
    if (can_pending_buffer &&
        HAL_FDCAN_IsTxBufferMessagePending(&hfdcan1, can_pending_buffer)) {
        if (HAL_GetTick() - can_pending_at >= 10u) {
            board_can_cancel_pending();
        }
        return false;
    }
    FDCAN_TxHeaderTypeDef fdcan1TxHeader = {0};
    fdcan1TxHeader.Identifier = RobStride_MakeExtId(comm_type, QDD_HOST_CAN_ID, motor_id);
    fdcan1TxHeader.IdType = FDCAN_EXTENDED_ID;
    fdcan1TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    fdcan1TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    fdcan1TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    fdcan1TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
    fdcan1TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
    fdcan1TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    fdcan1TxHeader.MessageMarker = 0;
    uint8_t bytes[8];
    memcpy(bytes, data, sizeof bytes);
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &fdcan1TxHeader, bytes) != HAL_OK) {
        return false;
    }
    can_pending_buffer = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan1);
    can_pending_at = HAL_GetTick();
    return true;
}

void board_can_cancel_pending(void)
{
    /* 自動再送が有効なので、停止時は古い位置指令が残らないよう取り消す。 */
    if (can_pending_buffer &&
        HAL_FDCAN_IsTxBufferMessagePending(&hfdcan1, can_pending_buffer)) {
        (void)HAL_FDCAN_AbortTxRequest(&hfdcan1, can_pending_buffer);
    }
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
