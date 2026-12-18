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
    uint32_t speed_bits;
    bool preloaded;
    unsigned enables;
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
/* 引数0〜7で模擬ボードの動作を選択する。省略時は正常動作。 */
enum {
    NORMAL, NO_POSITION, NAN_POSITION, WRONG_MODE, NO_ENABLE_REPLY,
    POSITION_TX_ERROR, SWITCH_RELEASE, WRONG_SPEED_LIMIT
};
static int scenario;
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
    inputs->interlock = scenario != SWITCH_RELEASE || now < 502;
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

bool RobStride_SendFrame(uint8_t id, uint8_t comm_type, const uint8_t data[8])
{
    El05Frame input = {0};
    input.identifier = ((uint32_t)comm_type << 24) | ((uint32_t)QDD_HOST_CAN_ID<<8) | id;
    memcpy(input.data,data,8);
    const El05Frame *frame=&input;
    assert(!data[2] && !data[3]);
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
        switch(reg) {
        case EL05_MODE_REGISTER: value = scenario == WRONG_MODE ? 2 : motor->mode; break;
        case EL05_CURRENT_LIMIT_REGISTER: value = motor->current_bits; break;
        case EL05_TIMEOUT_REGISTER: value = motor->timeout; break;
        case EL05_SPEED_LIMIT_REGISTER: value = scenario == WRONG_SPEED_LIMIT ? 0 : motor->speed_bits; break;
        case EL05_MECH_POS_REGISTER:
          if (scenario == NO_POSITION) return true;
          value = scenario == NAN_POSITION ? 0x7fc00000u : 0x3f800000u;
          break;
        default: assert(false);
        }
        for (unsigned i = 0; i < 4; ++i) {
            reply.data[4 + i] = (uint8_t)(value >> (8u * i));
        }
    } else {
        if (type == EL05_COMM_STOP) {
            motor->enabled = false;
            ++motor->stops;
        } else if (type == EL05_COMM_ENABLE) {
            assert(motor->configured && motor->preloaded);
            motor->enables++;
            if (scenario == NO_ENABLE_REPLY) return true;
            motor->enabled = true;
        } else {
            assert(type == EL05_COMM_WRITE);
            switch (reg) {
            case EL05_MODE_REGISTER: motor->mode = (uint8_t)value; break;
            case EL05_TIMEOUT_REGISTER: motor->timeout = value; break;
            case EL05_CURRENT_LIMIT_REGISTER: motor->current_bits = value; break;
            case EL05_SPEED_LIMIT_REGISTER:
                assert(value==0x3f000000u);
                motor->speed_bits=value;
                motor->configured = motor->mode==5 && motor->current_bits==0x3f800000u && motor->timeout==2000;
                break;
            case EL05_POSITION_REGISTER: {
                float target;
                memcpy(&target,&value,sizeof target);
                if(!motor->enabled) {
                    assert(target==1.0f);
                    motor->preloaded=true;
                } else {
                    assert(target == (side==0 ? 1.03f : 0.97f));
                    if(scenario == POSITION_TX_ERROR) return false;
                    assert(scenario != SWITCH_RELEASE || now < 502);
                    ++motor->moves;
                }
                break;
            }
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

int main(int argc, char **argv)
{
    scenario = argc > 1 ? argv[1][0] - '0' : NORMAL;
    assert(scenario >= NORMAL && scenario <= WRONG_SPEED_LIMIT);
    assert(!RobStride_SetCSPJog(0,0.03f,0.5f,1.0f));
    for(unsigned i=0;i<SIDE_COUNT;++i){
        if (!node_ids[i]) continue;
        assert(!RobStride_SetCSPJog(node_ids[i],0.09f,0.5f,1.0f));
        assert(!RobStride_SetCSPJog(node_ids[i],0.03f,0.5f,10.0f));
        assert(!RobStride_SetCSPJog(node_ids[i],0.03f,45.0f,1.0f));
        assert(RobStride_SetCSPJog(node_ids[i],0.03f,0.5f,1.0f));
    }
    if (!setjmp(finished)) {
        app_run();
    }
    if (scenario == NORMAL && node_ids[0] && node_ids[1]) {
        assert(strstr(console, "QDD_OK=1,1") && strstr(console, "MODE_CSP=1,1"));
    }
    for(unsigned i=0;i<SIDE_COUNT;++i) {
        MockMotor *m=&motors[i];
        if(!node_ids[i]) { assert(!m->moves && !m->enables); continue; }
        assert(!m->enabled && m->configured);
        if (scenario == NORMAL || (scenario == SWITCH_RELEASE && i==0)) {
            assert(m->moves && m->enables==1 && m->stops>1);
        } else {
            assert(!m->moves);
            if(scenario != NO_ENABLE_REPLY && scenario != POSITION_TX_ERROR) assert(!m->enables);
            else assert(m->enables==1 && m->stops>1);
        }
    }
    if(!node_ids[0] && !node_ids[1]) assert(!tx_count);
    printf("PASS ids=%u,%u scenario=%d\n",node_ids[0],node_ids[1],scenario);
}
