#include "mcu_udp.h"

#include <float.h>
#include <math.h>
#include <string.h>

_Static_assert(sizeof(float) == 4 && FLT_RADIX == 2 && FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128,
               "UDP V2 requires IEEE 754 binary32");

static uint32_t get_u32(const uint8_t *p)
{
    return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void put_u16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

static void put_u32(uint8_t *p, uint32_t value)
{
    put_u16(p, (uint16_t)value);
    put_u16(p + 2, (uint16_t)(value >> 16));
}

static float get_float(const uint8_t *p)
{
    uint32_t bits = get_u32(p);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static void put_float(uint8_t *p, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    put_u32(p, bits);
}

bool mcu_udp_decode_target(const uint8_t *data, size_t size, mcu_udp_target_t *target)
{
    if (size != MCU_UDP_TARGET_SIZE || memcmp(data, "SMC1", 4) != 0 ||
        data[4] != MCU_UDP_VERSION || data[5] != MCU_UDP_TARGET ||
        data[6] != MCU_UDP_TARGET_SIZE - MCU_UDP_HEADER || data[7] != 0 ||
        data[24] > MCU_REQ_CROUCH || data[25] || data[26] || data[27]) {
        return false;
    }
    target->header = (mcu_udp_header_t){get_u32(data + 8), get_u32(data + 12), get_u32(data + 16)};
    if (!target->header.seq || !target->header.boot_id || !target->header.session_id) {
        return false;
    }
    target->state_seq_used = get_u32(data + 20);
    target->mode = data[24];
    bool uses_q = target->mode == MCU_REQ_STAND || target->mode == MCU_REQ_POLICY;
    for (unsigned i = 0; i < MCU_UDP_AXIS_COUNT; ++i) {
        target->q[i] = get_float(data + 28 + 4 * i);
        if (!isfinite(target->q[i]) || (!uses_q && target->q[i] != 0.0f)) {
            return false;
        }
    }
    return !uses_q || target->state_seq_used != 0;
}

void mcu_udp_encode_state(uint8_t data[MCU_UDP_STATE_SIZE], const mcu_udp_state_t *s)
{
    memcpy(data, "SMC1", 4);
    data[4] = MCU_UDP_VERSION;
    data[5] = MCU_UDP_STATE;
    put_u16(data + 6, MCU_UDP_STATE_SIZE - MCU_UDP_HEADER);
    put_u32(data + 8, s->header.seq);
    put_u32(data + 12, s->header.boot_id);
    put_u32(data + 16, s->header.session_id);
    put_u32(data + 20, (uint32_t)s->sample_time_us);
    put_u32(data + 24, (uint32_t)(s->sample_time_us >> 32));
    put_u32(data + 28, s->max_sensor_age_us);
    put_u32(data + 32, s->ack_target_seq);
    put_u32(data + 36, s->fault_bits & 0x1ffU);
    put_u16(data + 40, s->joint_valid_mask & MCU_UDP_JOINT_MASK);
    data[42] = s->imu_valid;
    data[43] = s->mode;
    for (unsigned i = 0; i < MCU_UDP_AXIS_COUNT; ++i) {
        bool valid = (s->joint_valid_mask & (1U << i)) != 0;
        put_float(data + 44 + 4 * i, valid ? s->q[i] : 0.0f);
        put_float(data + 92 + 4 * i, valid ? s->dq[i] : 0.0f);
    }
    for (unsigned i = 0; i < 3; ++i) {
        put_float(data + 140 + 4 * i, s->imu_valid ? s->omega[i] : 0.0f);
        put_float(data + 152 + 4 * i, s->imu_valid ? s->gravity[i] : 0.0f);
    }
    data[164] = s->remote_mode;
    put_float(data + 165, s->vx_ref);
}

bool mcu_udp_newer(uint32_t seq, uint32_t last)
{
    uint32_t delta = seq - last;
    return seq != 0 && delta != 0 && delta < UINT32_C(0x80000000);
}

uint32_t mcu_udp_next(uint32_t seq)
{
    return ++seq == 0 ? 1 : seq;
}
