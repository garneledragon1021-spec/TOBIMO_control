#include "app.h"
#include "board.h"
#include "robot_config.h"

#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>

/* Firmwareのapp_runをCANとUARTの模擬ボードに接続する。実機は駆動しない。 */
typedef struct {
    uint8_t mode;
    uint32_t timeout;
    uint32_t current_bits;
    bool enabled;
    bool configured;
    unsigned moves;
    unsigned stops;
} MockMotor;

static const uint8_t node_ids[SIDE_COUNT] = {QDD_LEFT_CAN_ID, QDD_RIGHT_CAN_ID};
static MockMotor motors[SIDE_COUNT];
static El05Frame replies[32];
static unsigned read_at, write_at, tx_count;
static uint32_t now;
static jmp_buf finished;
static char console[2048];

static const struct {
    uint32_t at;
    const char *text;
} commands[] = {
    {5, "QCFG L\r"}, {90, "QCFG R\r"}, {400, "STATUS\r"},
    {450, "ARM\r"}, {470, "QL+\r"},
    {870, "ARM\r"}, {900, "QR-\r"}, {960, "STOP\r"},
};

void board_init(void) {}
uint32_t board_now(void) { return now; }
void board_delay(uint32_t ms) { now += ms; }
void board_watchdog(void)
{
    if (++now >= 1300) {
        longjmp(finished, 1);
    }
}
void board_read_inputs(BenchInputs *inputs, WheelFeedback feedback[SIDE_COUNT])
{
    inputs->interlock = true;
    memset(feedback, 0, sizeof(*feedback) * SIDE_COUNT);
}
void board_reset_encoder_speed(Side side, uint16_t cpr) { (void)side; (void)cpr; }
void board_apply(const BenchOutputs *outputs)
{
    for (unsigned side = 0; side < SIDE_COUNT; ++side) {
        assert(!outputs->maxon_enable[side]);
        assert(outputs->servo_pwm_us[side] == 1500);
    }
}
int board_read_byte(void)
{
    static unsigned command, byte;
    if (command >= sizeof commands / sizeof commands[0] || now < commands[command].at) {
        return -1;
    }
    const unsigned char ch = (unsigned char)commands[command].text[byte++];
    if (ch == '\r') {
        ++command;
        byte = 0;
    }
    return ch;
}
void board_print(const char *text)
{
    size_t offset = strlen(console);
    assert(offset + strlen(text) < sizeof console);
    memcpy(console + offset, text, strlen(text) + 1);
}
void board_print_as5601_status(void) {}
bool board_read_imu(ImuRaw *imu) { (void)imu; return false; }
bool board_can_healthy(void) { return true; }
void board_can_cancel_pending(void) {}

bool board_can_send(const El05Frame *frame)
{
    ++tx_count;
    const uint8_t node = (uint8_t)frame->identifier;
    const unsigned side = node == node_ids[SIDE_LEFT] ? SIDE_LEFT : SIDE_RIGHT;
    assert(node && node == node_ids[side]);
    assert(((frame->identifier >> 8) & 0xffffu) == QDD_HOST_CAN_ID);
    MockMotor *motor = &motors[side];
    const uint8_t type = (uint8_t)(frame->identifier >> 24);
    const uint16_t reg = (uint16_t)(frame->data[0] | (frame->data[1] << 8));
    uint32_t value = (uint32_t)frame->data[4] | ((uint32_t)frame->data[5] << 8) |
                     ((uint32_t)frame->data[6] << 16) | ((uint32_t)frame->data[7] << 24);
    El05Frame reply = {0};
    if (type == EL05_COMM_READ) {
        reply.identifier = ((uint32_t)EL05_COMM_READ << 24) | ((uint32_t)node << 8) | QDD_HOST_CAN_ID;
        reply.data[0] = frame->data[0];
        reply.data[1] = frame->data[1];
        value = reg == EL05_MODE_REGISTER ? motor->mode :
                reg == EL05_TIMEOUT_REGISTER ? motor->timeout : motor->current_bits;
        for (unsigned i = 0; i < 4; ++i) {
            reply.data[4 + i] = (uint8_t)(value >> (8u * i));
        }
    } else {
        if (type == EL05_COMM_STOP) {
            motor->enabled = false;
            ++motor->stops;
        } else if (type == EL05_COMM_ENABLE) {
            assert(motor->configured);
            motor->enabled = true;
        } else {
            assert(type == EL05_COMM_WRITE);
            switch (reg) {
            case EL05_MODE_REGISTER: motor->mode = (uint8_t)value; break;
            case EL05_TIMEOUT_REGISTER: motor->timeout = value; break;
            case EL05_CURRENT_LIMIT_REGISTER: motor->current_bits = value; break;
            case EL05_SPEED_REGISTER:
                if (value) {
                    assert(motor->enabled);
                    assert(value == (side == SIDE_LEFT ? 0x3f800000u : 0xbf800000u));
                    ++motor->moves;
                } else {
                    motor->configured = motor->mode == EL05_SPEED_MODE &&
                                        motor->timeout == QDD_TEST_TIMEOUT_TICKS &&
                                        motor->current_bits == 0x3f800000u;
                }
                break;
            default: assert(false);
            }
        }
        reply.identifier = ((uint32_t)EL05_COMM_FEEDBACK << 24) |
                           (motor->enabled ? 2u << 22 : 0) |
                           ((uint32_t)node << 8) | QDD_HOST_CAN_ID;
    }
    assert(write_at - read_at < 32);
    replies[write_at++ % 32] = reply;
    return true;
}
bool board_can_receive(El05Frame *frame)
{
    if (read_at == write_at) {
        return false;
    }
    *frame = replies[read_at++ % 32];
    return true;
}

int main(void)
{
    if (setjmp(finished) == 0) {
        app_run();
    }
    if (!node_ids[SIDE_LEFT] && !node_ids[SIDE_RIGHT]) {
        assert(tx_count == 0 && strstr(console, "QDD ID NOT SET"));
        puts("Unassigned QDD IDs: no CAN command frames");
    } else {
        assert(strstr(console, "QDD_OK=1,1"));
        for (unsigned side = 0; side < SIDE_COUNT; ++side) {
            assert(motors[side].configured);
            assert(motors[side].moves > 0 && motors[side].stops > 1 && !motors[side].enabled);
        }
        puts("Both QDD IDs: configure, verify, jog, and stop passed");
    }
}
