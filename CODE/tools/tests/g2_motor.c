#include "app_motor.c"
#include "app_observer.h"
#include "app_attitude.h"
#include "app_remote.h"
#include "pd.h"
#include "telemetry_generated.h"
#include "telemetry_system.h"
#include "telemetry_wire.h"

#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

app_motor_observation_t app_motor_observation;
app_attitude_snapshot_t app_attitude_o01;
app_remote_snapshot_t app_remote_o01;
app_control_snapshot_t app_control_o01;
volatile telemetry_system_t telemetry_system;
volatile app_runtime_stats_t app_runtime_stats;

/* Independent CRC reference follows the SDK word ingestion order. */
static uint32_t ref_crc(const uint8_t *data, size_t size)
{
    uint32_t crc = UINT32_MAX;
    for (size_t word = 0; word < size; word += 4) {
        for (int b = 3; b >= 0; --b) {
            uint8_t next = data[word + (size_t)b];
            for (int x = 7; x >= 0; --x) {
                unsigned differs = (crc >> 31) ^ ((next >> x) & 1U);
                crc <<= 1;
                if (differs) crc ^= 0x04c11db7U;
            }
        }
    }
    return crc;
}

static void put(uint8_t *p, unsigned bytes, uint32_t value)
{
    for (unsigned i = 0; i < bytes; ++i) p[i] = (uint8_t)(value >> (8U * i));
}

static void update_crc(uint8_t *data)
{
    put(data + 22, 4, ref_crc(data + 2, 20));
}

static int read_wire_i16(const uint8_t *bytes)
{
    unsigned value = bytes[0] | (unsigned)bytes[1] << 8;
    return value < 32768U ? (int)value : (int)value - 65536;
}

static const uint8_t stop_vector[] = {
    0xfe, 0xee, 0x03, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xa1, 0x78, 0xf1, 0x1a
};
static const uint8_t foc_positive[] = {
    0xfe, 0xee, 0x93, 0x00, 0x98, 0, 0x5f, 0xff, 0x6f, 0xce, 0, 0, 3, 1, 0x26, 0,
    0xd0, 0x81, 0x83, 0xa0
};
static const uint8_t foc_negative[] = {
    0xfe, 0xee, 0x98, 0x00, 0x68, 0xff, 0xa1, 0, 0x91, 0x31, 0xff, 0xff, 3, 1, 0x26, 0,
    0xa1, 0x99, 0x51, 0xb8
};
static const uint8_t response_vector[] = {
    0xfc, 0xee, 0x93, 0xf9, 0x65, 0x60, 0x80, 0xfd, 0x58, 0, 0xff, 0x7f, 0xff, 0xff,
    0, 0x10, 4, 0, 0, 0x60, 0, 0, 0xdc, 0xb8, 0x40, 0xa6
};

static void protocol_test(void)
{
    uint8_t data[IM6014_REQUEST_SIZE];
    im6014_command_t cmd = { .id = 3, .mode = IM6014_STOP };
    assert(im6014_encode(&cmd, data) && memcmp(data, stop_vector, sizeof(data)) == 0);
    const float ratio = 38.0f / 3.0f;
    cmd = (im6014_command_t) {
        .id = 3, .mode = IM6014_FOC, .watchdog = true, .torque = .75f / ratio,
        .velocity = -1.25f * ratio, .position = .8f * ratio, .kp = 3.25f / (ratio * ratio),
        .kd = .12f / (ratio * ratio),
    };
    assert(im6014_encode(&cmd, data) && memcmp(data, foc_positive, sizeof(data)) == 0);
    cmd.id = 8;
    cmd.torque = -cmd.torque;
    cmd.velocity = -cmd.velocity;
    cmd.position = -cmd.position;
    assert(im6014_encode(&cmd, data) && memcmp(data, foc_negative, sizeof(data)) == 0);
    assert(im6014_crc32(data, 4) == ref_crc(data, 16));
    cmd.torque = FLT_MAX;
    cmd.velocity = -FLT_MAX;
    cmd.position = -FLT_MAX;
    cmd.kp = cmd.kd = FLT_MAX;
    assert(im6014_encode(&cmd, data));
    assert(read_wire_i16(data + 4) == 32767 && read_wire_i16(data + 6) == -32768 && data[11] == 0x80 &&
           data[10] == 0 && data[9] == 0 && data[8] == 0 && read_wire_i16(data + 12) == 32767 &&
           read_wire_i16(data + 14) == 32767);
    cmd.position = NAN;
    assert(!im6014_encode(&cmd, data));
    cmd.position = 0;
    cmd.torque = INFINITY;
    assert(!im6014_encode(&cmd, data));
    cmd.torque = 0;
    cmd.id = 15;
    assert(!im6014_encode(&cmd, data));
    cmd.id = 3;
    cmd.mode = (im6014_mode_t)7;
    assert(!im6014_encode(&cmd, data));

    im6014_feedback_t f;
    uint8_t frame[sizeof(response_vector)];
    memcpy(frame, response_vector, sizeof(frame));
    assert(im6014_decode(frame, sizeof(frame), 3, &f) == IM6014_OK);
    assert(f.mode == IM6014_FOC && f.watchdog && f.driver_c == -7 && f.winding_c == 101);
    assert(f.voltage == 48.0f && f.torque == -.25f &&
           fabsf(f.velocity / ratio - .682056308f) < 1e-6f &&
           fabsf(f.position / ratio - (-.49605608f)) < 1e-6f &&
           f.warning == 3 && f.fault == 0x41000U);
    assert(im6014_decode(frame, sizeof(frame) - 1, 3, &f) == IM6014_LENGTH);
    assert(im6014_decode(frame, sizeof(frame), 4, &f) == IM6014_ID);
    frame[0] ^= 1;
    assert(im6014_decode(frame, sizeof(frame), 3, &f) == IM6014_HEADER);
    frame[0] ^= 1;
    frame[3] ^= 1;
    assert(im6014_decode(frame, sizeof(frame), 3, &f) == IM6014_CRC);
    frame[2] = 0x23;
    update_crc(frame);
    assert(im6014_decode(frame, sizeof(frame), 3, &f) == IM6014_MODE);
}

static motor_profile_t test_profile(void)
{
    motor_profile_t p = {
        .rs485_verified = true, .control_verified = true, .feedback_age_ms = 6, .stable_ms = 10,
        .fold_timeout_ms = 24, .foc_enter_ms = 40, .fold_speed = .05f, .fold_motion = .02f,
        .driver_max_c = 80, .winding_max_c = 105, .voltage_min = 24, .voltage_max = 55,
    };
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        p.joint[i] = (motor_joint_config_t) {
            .bus = i / 6, .id = i % 6, .sign = i % 2 ? -1 : 1, .ratio = 38.0f / 3.0f,
            .fold_q = .1f, .torque_limit = .3f, .speed_limit = 3,
            .angle = { -.5f, .6f, -.6f, .7f },
        };
    }
    for (unsigned i = 0; i < MOTOR_LEGS; ++i) {
        p.leg[i] = (motor_coupling_t){ 1, 1, { -.5f, .4f, -.7f, .5f } };
    }
    return p;
}

static motor_feedback_t motors[MOTOR_COUNT];

static void live(uint32_t now)
{
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        motors[i] = (motor_feedback_t) {
            .received = true, .valid = true, .decoded = true, .mode_matches = true,
            .position_received = true, .control_received = true, .position_usable = true,
            .rx_ms = now, .control_ms = now, .position_ms = now, .last_position = (float)i,
            .value = {.position = (float)i, .voltage = 48, .driver_c = 20, .winding_c = 20},
        };
    }
}

static void step(motor_policy_t *p, uint32_t now, motor_target_t *target, bool fold)
{
    live(now);
    if (target) {
        target->accepted_ms = now;
    }
    motor_policy_step(p, motors, now, target, fold, false);
    if (p->output.state == MOTOR_ENTER_FOC) {
        for (unsigned i=0; i<MOTOR_COUNT; ++i) {
            if (!active(p,i)) continue;
            im6014_feedback_t feedback = motors[i].value;
            feedback.mode = IM6014_FOC;
            motor_feedback_update(&motors[i], &feedback, now, MOTOR_WIRE_ENTER_FOC, p->profile, i);
        }
        motor_policy_step(p, motors, now, NULL, false, false);
    }
}

static void calibrate_ok(motor_policy_t *p, uint32_t now)
{
    step(p, now, NULL, true);
    assert(p->output.state == MOTOR_CALIBRATING);
    for (uint32_t dt = 2; dt <= p->profile->stable_ms; dt += 2) {
        step(p, now + dt, NULL, false);
    }
    assert(p->output.calibrated && p->output.state == MOTOR_READY && p->output.mode == MOTOR_DISABLE);
}

static void policy_test(void)
{
    motor_policy_t p;
    motor_policy_init(&p, &motor_config);
    assert(p.mapped && p.active_mask==(1U<<FR_ROLL) && motor_config.bench_only);
    for(unsigned a=1;a<MOTOR_COUNT;a++)assert(motor_config.joint[a].bus==MOTOR_UNMAPPED && motor_config.joint[a].id==MOTOR_UNMAPPED);
#ifdef G2_SELF_TEST
    assert(p.verified);
#else
    assert(!p.verified);
#endif
    motor_profile_t empty=motor_config;
    empty.joint[FR_ROLL].bus=empty.joint[FR_ROLL].id=MOTOR_UNMAPPED;
    motor_policy_init(&p,&empty);
    assert(!p.verified && !p.mapped);
    motor_policy_step(&p, motors, 0, NULL, true, false);
    assert(p.output.state == MOTOR_INHIBITED && !p.output.calibrated);

    motor_profile_t cfg = test_profile();
    cfg.joint[1].id = cfg.joint[0].id;
    motor_policy_init(&p, &cfg);
    assert(!p.verified && !p.mapped);
    cfg = test_profile();
    motor_policy_init(&p, &cfg);
    assert(p.verified && p.mapped && p.active_mask == 0xfffU);
    motor_policy_step(&p, motors, 0, NULL, true, false);
    assert(p.output.state == MOTOR_WAIT_FEEDBACK && !p.output.calibrated);
    step(&p, 2, NULL, true);
    for (uint32_t now = 4; now <= 26; now += 2) {
        live(now);
        motors[FR_HIP].value.velocity = 2.0f; /* Moves too fast for calibration. */
        motor_policy_step(&p, motors, now, NULL, false, false);
    }
    assert(!p.output.calibrated && p.output.reason == MOTOR_LIMIT_FOLD);
    motor_policy_init(&p, &cfg);
    calibrate_ok(&p, UINT32_MAX - 6U); /* HAL/RT age and hold window wrap. */

    motor_target_t want = { .mode = MOTOR_STAND, .enable = true };
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) want.tau[i] = .5f;
    assert(motor_target_valid(want.mode, want.tau, 40U));
    assert(!motor_target_valid(want.mode, want.tau, 41U));
    want.tau[0] = NAN;
    assert(!motor_target_valid(want.mode, want.tau, 0U));
    want.tau[0] = 10.0f;
    assert(motor_target_valid(want.mode, want.tau, 0U));
    step(&p, 6, &want, false);
    assert(p.output.state == MOTOR_ACTIVE && p.output.mode == MOTOR_STAND);
    assert(fabsf(p.output.requested_tau[0] - 10.0f) < 1e-6f);
    assert((p.output.limited_mask & 7U) == 7U);
    assert((p.output.limited_mask & 1U) != 0U);
    assert(fabsf(p.output.rotor_tau[0] - .3f / cfg.joint[0].ratio) < 1e-6f);
    for (uint32_t now = 8; now < 200; now += 2) {
        want.mode = MOTOR_MOTION;
        step(&p, now, &want, true); /* Repeated fold input cannot change an established zero. */
        assert(pose_within_soft_limits(&p) && fabsf(p.output.rotor_tau[FR_HIP])*cfg.joint[FR_HIP].ratio <= cfg.joint[FR_HIP].torque_limit+1e-6f);
    }
    assert(p.zero[FR_HIP] == 1.0f && p.output.calibrated);
    live(200);
    motors[FR_HIP].value.position -= cfg.joint[FR_HIP].ratio * .1f;
    motors[FR_HIP].value.velocity = -cfg.joint[FR_HIP].ratio;
    motors[FR_HIP].value.torque = -.1f;
    motor_policy_step(&p, motors, 200, NULL, false, false);
    assert(fabsf(p.output.q[FR_HIP] - .2f) < 1e-6f && fabsf(p.output.dq[FR_HIP] - 1.0f) < 1e-6f);
    assert(fabsf(p.output.torque[FR_HIP] - .1f * cfg.joint[FR_HIP].ratio) < 1e-6f);
    motor_policy_t boundary=p;boundary.output.q[FR_HIP]=.3f;boundary.output.q[FR_KNEE_MOTOR]=.101f;boundary.desired[FR_HIP]=.1f;boundary.output.q[0]=.6f;calculate_output(&boundary);assert((boundary.output.clipped_mask&7)==7 && boundary.output.rotor_tau[FR_HIP]==0);
    assert(fabsf(pd_torque(2.0f, .5f, .4f, -.2f, .3f) - 1.0f) < 1e-6f);

    motor_target_t crouch = { .mode = MOTOR_CROUCH };
    step(&p, 202, &crouch, false);
    assert(p.output.state == MOTOR_CROUCHING);
    for (uint32_t now = 204; now < 650; now += 2) step(&p, now, &crouch, false);
    assert(p.output.mode == MOTOR_CROUCH && p.output.state == MOTOR_CROUCHING);
    assert(fabsf(p.output.rotor_tau[FR_HIP]) < 1e-6f);

    want.tau[0] = .2f;
    step(&p, 650, &want, false);
    step(&p, 712, NULL, false);
    assert(p.output.mode == MOTOR_DISABLE && p.output.reason == MOTOR_LIMIT_TARGET_TIMEOUT);
    want.enable = false;
    step(&p, 714, &want, false);
    assert(p.output.mode == MOTOR_DISABLE);
    motor_policy_step(&p, motors, 714, NULL, false, true);
    assert(p.output.state == MOTOR_ESTOP && p.output.rotor_tau[0] == 0);
    want.enable = true;
    step(&p, 716, &want, false);
    assert(p.output.mode == MOTOR_DISABLE);
    step(&p, 728, NULL, false);
    assert(p.output.mode == MOTOR_DISABLE);
    live(729);
    motors[FR_HIP].value.mode = IM6014_FOC;
    want.accepted_ms = 729;
    motor_policy_step(&p, motors, 729, &want, false, false);
    assert(p.output.mode == MOTOR_DISABLE);
    step(&p, 730, &want, false);
    assert(p.output.mode == MOTOR_MOTION);

    for (unsigned test = 0; test < 7; ++test) {
        uint32_t now = 732 + 20 * test;
        live(now);
        uint32_t expected;
        switch (test) {
        case 0: motors[0].value.driver_c = 100; expected = MOTOR_LIMIT_TEMP; break;
        case 1: motors[0].value.voltage = 0; expected = MOTOR_LIMIT_VOLTAGE; break;
        case 2: motors[0].value.fault = 4; expected = MOTOR_LIMIT_DRIVE; break;
        case 3: motors[0].valid = false; expected = MOTOR_LIMIT_LINK; break;
        case 4: motors[0].value.velocity = 100; expected = MOTOR_LIMIT_SPEED; break;
        case 5: motors[0].value.position += 20.0f; expected = MOTOR_LIMIT_TRAVEL; break;
        default:
            motors[FR_HIP].value.position -= 3.0f;
            motors[FR_KNEE_MOTOR].value.position += 2.0f;
            expected = MOTOR_LIMIT_TRAVEL;
        }
        motor_policy_step(&p, motors, now, NULL, false, false);
        assert(p.output.state == MOTOR_FAULT && p.output.reason == expected && p.output.rotor_tau[0] == 0);
        step(&p, now + 2, &want, false);
        assert(p.output.mode == MOTOR_DISABLE);
        step(&p, now + 14, NULL, false);
        want.accepted_ms = now - 160;
        motor_policy_step(&p, motors, now + 14, &want, false, false);
        assert(p.output.mode == MOTOR_DISABLE);
        step(&p, now + 16, &want, false);
        assert(p.output.mode == MOTOR_MOTION);
    }
    live(890);
    motors[6].rx_ms -= cfg.feedback_age_ms + 1;
    motors[6].control_ms = motors[6].position_ms = motors[6].rx_ms;
    motor_policy_step(&p, motors, 890, NULL, false, false);
    assert(!p.output.calibrated && p.output.reason == MOTOR_LIMIT_LINK);
    float saved_zero[MOTOR_COUNT];memcpy(saved_zero,p.zero,sizeof saved_zero);
    uint8_t calibration_count=p.output.calibration_count;
    for(uint32_t t=892;t<930;t+=2)step(&p,t,NULL,true);
    assert(!p.output.calibrated && p.output.mode==MOTOR_DISABLE && p.output.reason==MOTOR_LIMIT_FOLD);
    assert(p.output.calibration_count==calibration_count && calibration_count==1);
    assert(memcmp(saved_zero,p.zero,sizeof saved_zero)==0);
}

static void continuity_test(void)
{
    motor_policy_t p;
    motor_profile_t cfg=test_profile();
    motor_policy_init(&p,&cfg);
    calibrate_ok(&p, 100);
    const unsigned index=FR_ROLL;
    im6014_feedback_t value=motors[index].value;
    value.mode=IM6014_FOC; /* Structurally valid response to a STOP request. */
    for (unsigned legacy_gap=2; legacy_gap<=22; legacy_gap+=2) {
        for (unsigned i=1;i<MOTOR_COUNT;++i) {
            motors[i].rx_ms=motors[i].control_ms=motors[i].position_ms=110+legacy_gap;
        }
        motor_feedback_update(&motors[index],&value,110+legacy_gap,true,&cfg,index);
        motor_policy_step(&p,motors,110+legacy_gap,NULL,false,false);
        assert(motors[index].decoded && !motors[index].mode_matches && !motors[index].position_usable);
    }
    assert(!p.output.calibrated && motors[index].rx_ms==132 && motors[index].position_ms==110 &&
           motors[index].control_ms==110 && p.output.reason==MOTOR_LIMIT_LINK);
    value.mode=IM6014_STOP;
    motor_feedback_update(&motors[index],&value,134,true,&cfg,index);
    assert(motors[index].reference_events==1);
    motor_policy_step(&p,motors,134,NULL,false,false);
    assert(!p.output.calibrated);
}

static void command_age_test(void)
{
    motor_policy_t p;
    motor_profile_t cfg=test_profile();
    motor_policy_init(&p,&cfg);
    calibrate_ok(&p,UINT32_MAX-30);
    motor_target_t cmd={.mode=MOTOR_STAND,.enable=true};
    const uint32_t accepted=UINT32_MAX-18;
    step(&p,accepted,&cmd,false);
    assert(p.output.mode==MOTOR_STAND);
    step(&p,accepted+60U,NULL,false);
    assert(p.output.mode==MOTOR_STAND);
    step(&p,accepted+61U,NULL,false);
    assert(p.output.mode==MOTOR_DISABLE && p.output.reason==MOTOR_LIMIT_TARGET_TIMEOUT);
}

typedef struct {
    bool pending;
    uint8_t received_id, mode;
    int torque;
    uint8_t reply[IM6014_RESPONSE_SIZE];
} mock_link_t;

static mock_link_t mock[MOTOR_BUSES];

static bool motor_begin(unsigned channel, const uint8_t *tx, size_t tx_size, size_t rx_size)
{
    mock_link_t *m = &mock[channel];
    if (m->pending) return false;
    assert(tx_size == sizeof(stop_vector) && rx_size == sizeof(response_vector));
    assert(tx[0] == 0xfe && tx[1] == 0xee && (tx[2] & 0x0f) <= IM6014_MAX_ID);
    uint8_t crc[4];
    put(crc, 4, ref_crc(tx, 16));
    assert(memcmp(tx + 16, crc, 4) == 0);
    m->pending = true;
    m->received_id = tx[2] & 0x0f;
    m->mode = (tx[2] >> 4) & 7;
    m->torque = read_wire_i16(tx + 4);
    assert(tx[12] == 0 && tx[13] == 0 && tx[14] == 0 && tx[15] == 0);
    uint8_t *r = m->reply;
    memset(r, 0, IM6014_RESPONSE_SIZE);
    r[0] = 0xfc;
    r[1] = 0xee;
    r[2] = m->mode << 4 | m->received_id;
    r[3] = 20;
    r[4] = 27;
    r[5] = 96;
    put(r + 6, 2, (uint16_t)m->torque);
    put(r + 10, 4, m->received_id * 5199U);
    update_crc(r);
    return true;
}

static wire_result_t mock_read(unsigned channel, uint8_t *rx, size_t size, bool *tx_complete)
{
    mock_link_t *m = &mock[channel];
    if (!m->pending) return WIRE_PENDING;
    assert(size == sizeof(m->reply));
    memcpy(rx, m->reply, size);
    *tx_complete = true;
    m->pending = false;
    return WIRE_RECEIVED;
}

static void no_action(unsigned channel) { (void)channel; }
static bool mock_ready(unsigned channel) { return !mock[channel].pending; }
static wire_status_t mock_status(unsigned channel) { return mock_ready(channel) ? WIRE_IDLE : WIRE_ACTIVE; }
static uint32_t mock_stamp(unsigned channel) { return channel; }

static bool encode_and_send(unsigned channel, const im6014_command_t *cmd, uint16_t counts)
{
    uint8_t frame[IM6014_REQUEST_SIZE];
    return im6014_encode_limited(cmd, frame, counts) && im6014_begin(channel, frame);
}

static void integer_limit_test(void)
{
    const float limits[]={ .098f,.300f,.0001f,32767.0f/2560.0f,32768.0f/2560.0f };
    const float ratios[]={38.0f/3.0f,38.0f/3.0f,38.0f/3.0f,1.0f,1.0f};
    memset(mock, 0, sizeof(mock));
    assert(im6014_register(motor_begin, mock_read, no_action, no_action, mock_ready, mock_status, mock_stamp));
    for (unsigned i=0;i<sizeof(limits)/sizeof(*limits);++i) {
        uint16_t bound=motor_torque_bound(limits[i],ratios[i]);
        for (int direction=-1;direction<=1;direction+=2) {
            im6014_command_t cmd={.id=0,.mode=IM6014_FOC,.torque=direction*limits[i]/ratios[i]};
            assert(encode_and_send(0,&cmd,bound));
            assert(fabs(mock[0].torque/2560.0*ratios[i]) <= (double)limits[i]);
            assert(mock[0].torque==(direction==1 && bound==32768 ? 32767 : direction*bound));
            mock[0].pending=false;
        }
        if (i==0) assert(bound==19);
        if (i==1) assert(bound==60);
        if (i==2) assert(bound==0);
    }
}

static void integrated_round(motor_policy_t *p, uint32_t now, motor_target_t *target, bool fold)
{
    motor_policy_step(p, motors, now, target, fold, false);
    const motor_profile_t *cfg = p->profile;
    memset(mock, 0, sizeof(mock));
    for (unsigned i = 0; i < 6; ++i) {
        for (unsigned b = 0; b < MOTOR_BUSES; ++b) {
            unsigned j = 6 * b + i;
            im6014_command_t cmd = {
                .id = cfg->joint[j].id, .mode = p->output.mode ? IM6014_FOC : IM6014_STOP,
                .watchdog = p->output.mode != MOTOR_DISABLE, .torque = p->output.rotor_tau[j],
            };
            assert(encode_and_send(b, &cmd, p->torque_counts[j]));
            assert(!encode_and_send(b, &cmd, p->torque_counts[j]));
        }
        for (unsigned b = 0; b < MOTOR_BUSES; ++b) {
            unsigned j = 6 * b + i;
            im6014_decode_t decode;
            bool sent;
            im6014_feedback_t value;
            uint32_t receive_ms;
            assert(im6014_take(b, cfg->joint[j].id, &value,
                               &decode, &sent, &receive_ms) == WIRE_RECEIVED);
            assert(receive_ms == b);
            assert(decode == IM6014_OK && sent && mock[b].received_id == i);
            motor_wire_mode_t request = p->output.mode == MOTOR_DISABLE ? MOTOR_WIRE_STOP :
                p->output.state == MOTOR_ENTER_FOC ? MOTOR_WIRE_ENTER_FOC : MOTOR_WIRE_FOC;
            motor_feedback_update(&motors[j], &value, now, request, cfg, j);
        }
    }
}

static void integration(FILE *stream)
{
    memset(motors, 0, sizeof(motors));
    motor_profile_t cfg = test_profile();
    motor_policy_t p;
    motor_policy_init(&p, &cfg);
    for (unsigned now = 0; now <= 12; now += 2) integrated_round(&p, now, NULL, now == 2);
    assert(p.output.calibrated);
    motor_target_t target = { .mode = MOTOR_STAND, .enable = true, .accepted_ms = 14 };
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) target.tau[i] = .2f;
    integrated_round(&p, 14, &target, false);
    assert(p.output.state == MOTOR_ENTER_FOC && motors[0].value.mode == IM6014_FOC &&
           motors[0].value.torque == 0);
    integrated_round(&p, 16, NULL, false);
    assert(p.output.state == MOTOR_ACTIVE);
    assert(motors[0].value.torque > 0 && motors[1].value.torque < 0);
    assert(fabsf(motors[0].value.torque - p.output.rotor_tau[0]) <= 1.0f / 2560.0f);
    integrated_round(&p, 18, NULL, false);
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        app_motor_observation.encoder[i] = motors[i].value.position;
        app_motor_observation.q[i] = p.output.q[i];
        app_motor_observation.rotor_torque[i] = motors[i].value.torque;
        app_motor_observation.voltage[i] = motors[i].value.voltage;
    }
    app_motor_observation.mode = p.output.mode;
    app_motor_observation.calibrated = p.output.calibrated;
    app_motor_observation.valid = p.output.feedback_mask;
    for (uint8_t i = 2; i < TELEMETRY_GROUP_COUNT; ++i) {
        telemetry_values_t values;
        uint8_t frame[TELEMETRY_FRAME_MAX];
        telemetry_snapshot(i, &values);
        uint8_t *payload = wire_header(frame, telemetry_wire_id[i], telemetry_payload_size[i], 0, 16000);
        assert(telemetry_encode(i, &values, payload) == telemetry_payload_size[i]);
        size_t n = wire_finish(frame, telemetry_payload_size[i]);
        assert(fwrite(frame, 1, n, stream) == n);
    }
}

#ifdef G2_SELF_TEST
static void bench_test(void)
{
    motor_profile_t p = test_profile();
    p.bench_only = true;
    p.bench_joint = FR_ROLL;
    p.joint[FR_ROLL].torque_limit = .1f;
    p.joint[FR_ROLL].speed_limit = .5f;
    p.joint[FR_ROLL].angle = (motor_range_t){ .06f, .14f, .05f, .15f };
    for (unsigned i = 1; i < MOTOR_COUNT; ++i) p.joint[i].bus = p.joint[i].id = MOTOR_UNMAPPED;
    motor_policy_t policy;
    motor_policy_init(&policy, &p);
    assert(policy.verified && policy.active_mask == 1U);
    calibrate_ok(&policy, 0);
    motor_target_t command = { .mode = MOTOR_STAND, .enable = true, .tau = {.11f} };
    step(&policy, 12, &command, false);
    assert(policy.output.mode == MOTOR_STAND && policy.output.rotor_tau[FR_ROLL] > 0);
    assert(policy.output.rotor_tau[RR_ROLL] == 0);
    step(&policy, 74, NULL, false);
    assert(policy.output.mode == MOTOR_DISABLE);
    p.joint[FR_ROLL].torque_limit = 0.5f;
    p.joint[FR_ROLL].speed_limit = 5.0f;
    motor_policy_init(&policy, &p);
    assert(policy.mapped && policy.verified);

    p.joint[FR_ROLL].torque_limit = 10.0f;
    motor_policy_init(&policy, &p);
    assert(policy.mapped && policy.verified);

    p.joint[FR_ROLL].torque_limit = 10.01f;
    motor_policy_init(&policy, &p);
    assert(policy.mapped && !policy.verified);

    p.joint[FR_ROLL].torque_limit = 10.0f;
    p.joint[FR_ROLL].speed_limit = 5.01f;
    motor_policy_init(&policy, &p);
    assert(policy.mapped && !policy.verified);

    /* 连续旋转台架配置及行程边界。 */
    p.joint[FR_ROLL].fold_q = 0.0f;
    p.joint[FR_ROLL].torque_limit = 5.0f;
    p.joint[FR_ROLL].speed_limit = 5.0f;
    p.joint[FR_ROLL].angle =
        (motor_range_t){-100.0f, 100.0f, -105.0f, 105.0f};

    motor_policy_init(&policy, &p);
    assert(policy.mapped && policy.verified);

    p.joint[FR_ROLL].angle.soft_max = 100.01f;
    motor_policy_init(&policy, &p);
    assert(policy.mapped && !policy.verified);

    p.joint[FR_ROLL].angle.soft_max = 100.0f;
    p.joint[FR_ROLL].angle.soft_min = -100.01f;
    motor_policy_init(&policy, &p);
    assert(policy.mapped && !policy.verified);

    p.joint[FR_ROLL].angle.soft_min = -100.0f;
    p.joint[FR_ROLL].angle.hard_max = 105.01f;
    motor_policy_init(&policy, &p);
    assert(policy.mapped && !policy.verified);

    p.joint[FR_ROLL].angle.hard_max = 105.0f;
    p.joint[FR_ROLL].angle.hard_min = -105.01f;
    motor_policy_init(&policy, &p);
    assert(policy.mapped && !policy.verified);
}
#endif

int main(int argc, char *argv[])
{
    assert(argc == 2);
    protocol_test();
    policy_test();
    continuity_test();
    command_age_test();
    integer_limit_test();
#ifdef G2_SELF_TEST
    bench_test();
#endif
    FILE *stream = fopen(argv[1], "wb");
    assert(stream != NULL);
    integration(stream);
    assert(fclose(stream) == 0);
    puts("PASS: SDK vectors, 12-joint mapping, fold, torque, travel, saturation, fault/re-arm and complete mock-to-O01 integration");
}
