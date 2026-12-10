#include "g2_test.h"

#include "app_motor.h"
#include "main.h"

#include <string.h>

enum { REQUEST_STOP = 1, CONFIRM_FOLD, REQUEST_PULSE, ESTOP, CLEAR_ESTOP, REQUEST_CROUCH };

typedef struct {
    uint32_t commit, handled, operation, accepted, protocol_pass;
    float q[MOTOR_COUNT];
} g2_probe_t;

static volatile g2_probe_t g2_probe __attribute__((section(".dtcm_bss.g2_probe")));

bool g2_test_protocol(void)
{
    /* STOP ID 3 from Unitree r1-7a_sdk MotorProtocol::buildControlPacket. */
    const uint8_t stop[IM6014_REQUEST_SIZE] = {
        0xfe, 0xee, 0x03, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xa1, 0x78, 0xf1, 0x1a
    };
    const uint8_t feedback[IM6014_RESPONSE_SIZE] = {
        0xfc, 0xee, 0x93, 0xf9, 0x65, 0x60, 0x80, 0xfd, 0x58, 0, 0xff, 0x7f, 0xff, 0xff,
        0, 0x10, 4, 0, 0, 0x60, 0, 0, 0xdc, 0xb8, 0x40, 0xa6
    };
    im6014_command_t cmd = { .id = 3, .mode = IM6014_STOP };
    im6014_feedback_t f;
    uint8_t frame[IM6014_REQUEST_SIZE];
    bool pass = im6014_encode(&cmd, frame) && memcmp(frame, stop, sizeof(stop)) == 0 &&
                im6014_decode(feedback, sizeof(feedback), 3, &f) == IM6014_OK &&
                f.voltage == 48.0f && f.driver_c == -7 && f.winding_c == 101 &&
                f.torque == -0.25f && f.warning == 3 && f.fault == 0x41000U;
    g2_probe.protocol_pass = pass;
    return pass;
}

void g2_test_poll(void)
{
    uint32_t commit = g2_probe.commit;
    if (commit == 0U || commit == g2_probe.handled) {
        return;
    }
    __DMB();
    uint32_t operation = g2_probe.operation;
    app_motor_request_t request = {0};
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        request.q[i] = g2_probe.q[i];
    }
    __DMB();
    if (commit != g2_probe.commit) {
        return;
    }

    bool accepted = true;
    switch (operation) {
    case REQUEST_STOP:
        accepted = app_motor_write(&request, sizeof(request)) > 0;
        break;
    case CONFIRM_FOLD:
        app_motor_confirm_folded();
        break;
    case REQUEST_PULSE:
        request.mode = MOTOR_STAND;
        request.enable = true;
        accepted = app_motor_write(&request, sizeof(request)) > 0;
        break;
    case ESTOP:
        app_motor_emergency(true);
        break;
    case CLEAR_ESTOP:
        app_motor_emergency(false);
        break;
    case REQUEST_CROUCH:
        /* Local crouch never serves as the enable operation for debugging. */
        request.mode = MOTOR_CROUCH;
        accepted = !app_motor_bench_only() && app_motor_write(&request, sizeof(request)) > 0;
        break;
    default:
        accepted = false;
        break;
    }
    g2_probe.accepted = accepted;
    g2_probe.handled = commit;
}
