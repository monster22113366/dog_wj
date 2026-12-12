#include "mcu_udp.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

int main(int argc, char **argv)
{
    assert(argc == 2);
    FILE *gold = fopen(argv[1], "rb");
    assert(gold);
    uint8_t vectors[MCU_UDP_STATE_SIZE + MCU_UDP_TARGET_SIZE], state[MCU_UDP_STATE_SIZE + 1];
    assert(fread(vectors, sizeof(vectors), 1, gold) == 1 && !fclose(gold));
    mcu_udp_state_t decoded = {
        .header = {1250001, 0x11223344, 0x55667788}, .sample_time_us = UINT64_C(5000000000),
        .max_sensor_age_us = 1500, .ack_target_seq = 200, .joint_valid_mask = 4095,
        .imu_valid = 1, .mode = MCU_READY, .remote_mode = 2, .vx_ref = -.375f,
        .omega = {.015625f, -.03125f, .0625f}, .gravity = {0,0,-1},
        .q = {0,-1,.625f,.03125f,-.96875f,.59375f,-.03125f,-1.03125f,.65625f,.0625f,-.9375f,.5625f},
        .dq = {0,.015625f,-.03125f,-.015625f,.03125f,0,.046875f,-.0625f,.078125f,-.046875f,.0625f,-.078125f},
    };
    mcu_udp_encode_state(state + 1, &decoded);
    assert(memcmp(state + 1, vectors, MCU_UDP_STATE_SIZE) == 0);
    decoded.joint_valid_mask &= ~2U;
    decoded.imu_valid = 0;
    decoded.fault_bits = UINT32_MAX;
    mcu_udp_encode_state(state, &decoded);
    assert(state[49] == 0 && state[51] == 0 && state[155] == 0 && state[157] == 0 && state[36] == 255 &&
           state[37] == 1 && state[38] == 0 && state[39] == 0);

    uint8_t *data = vectors + MCU_UDP_STATE_SIZE;
    mcu_udp_target_t target;
    assert(mcu_udp_decode_target(data, MCU_UDP_TARGET_SIZE, &target));
    assert(target.header.seq == 201 && target.header.session_id == 0x55667788 &&
           target.header.boot_id == 0x11223344 && target.state_seq_used == 1250001 &&
           target.q[1] == -.984375f && target.q[11] == .578125f && target.mode == MCU_REQ_POLICY);
    assert(!mcu_udp_decode_target(data, MCU_UDP_TARGET_SIZE-1, &target));
    static const struct { unsigned offset; uint8_t value; } errors[] = {
        {0,0}, {4,1}, {5,1}, {6,57}, {7,1}, {8,0}, {24,4}, {25,1}, {26,1}, {27,1},
    };
    for (unsigned i = 0; i < sizeof(errors)/sizeof(*errors); ++i) {
        unsigned offset = errors[i].offset;
        uint8_t old = data[offset];
        data[offset] = errors[i].value;
        assert(!mcu_udp_decode_target(data, MCU_UDP_TARGET_SIZE, &target));
        data[offset] = old;
    }
    uint8_t original[4];
    memcpy(original, data+28, 4);
    memcpy(data+28,(uint8_t[]){0,0x00,0x80,0x7f},4);
    assert(!mcu_udp_decode_target(data, MCU_UDP_TARGET_SIZE, &target));
    data[30] = 0xc0;
    assert(!mcu_udp_decode_target(data, MCU_UDP_TARGET_SIZE, &target));
    memcpy(data+28,original,4);
    data[24] = MCU_REQ_STAND;
    assert(mcu_udp_decode_target(data, MCU_UDP_TARGET_SIZE, &target));
    data[24] = MCU_REQ_CROUCH;
    assert(!mcu_udp_decode_target(data, MCU_UDP_TARGET_SIZE, &target));
    memset(data+20,0,4);
    memset(data+28,0,MCU_UDP_AXIS_COUNT*4);
    assert(mcu_udp_decode_target(data, MCU_UDP_TARGET_SIZE, &target));
    data[24] = MCU_REQ_DISABLE;
    assert(mcu_udp_decode_target(data, MCU_UDP_TARGET_SIZE, &target));
    memset(data+16,0,4);
    assert(!mcu_udp_decode_target(data, MCU_UDP_TARGET_SIZE, &target));
    assert(mcu_udp_newer(1, UINT32_MAX) && !mcu_udp_newer(0, UINT32_MAX) &&
           !mcu_udp_newer(UINT32_C(0x80000001), 1) && !mcu_udp_newer(9, 9) &&
           mcu_udp_next(UINT32_MAX)==1);
    puts("PASS production V2 codec: independent golden STATE/TARGET, all field offsets, 64-bit time, NaN/Inf, validity and sequence wrap");
}
