#define G4_TEST_FIXTURE
#define main g3_fixture_main
#include "g3_motor_app.c"
#undef main
#include "app_network.c"

static usb_ecm_status_t usb_mock;
static motor_profile_t g4_profile;
static uint32_t observed_stop;
static bool congested, imu_valid, follow_reference;
static uint8_t received_state[MCU_UDP_STATE_SIZE];
static uint32_t sends;
static float simulated_q[MOTOR_COUNT];
static FILE *curve;

int rt_thread_delay(rt_tick_t wait) { tick += wait; return 0; }

static uint32_t decode_word(const uint8_t *data)
{
    return data[0] | (uint32_t)data[1] << 8 | (uint32_t)data[2] << 16 | (uint32_t)data[3] << 24;
}

static bool send_mock(const uint8_t *data)
{
    if (congested) return false;
    assert(data[4] == 2 && data[6] == 149 && data[7] == 0 && usb_mock.link_up);
    memcpy(received_state, data, sizeof(received_state));
    ++sends;
    return true;
}

static int imu_mock(void *buf, size_t size)
{
    assert(size == sizeof(app_attitude_snapshot_t));
    app_attitude_snapshot_t *imu = buf;
    *imu = (app_attitude_snapshot_t){
        .mount_verified = true, .eskf_valid = imu_valid, .gyro_valid = imu_valid, .accel_valid = imu_valid,
        .gyro = {.2f,.3f,.4f}, .bias = {.1f,.2f,.3f}, .gravity_body = {0,0,-1},
        .gyro_age_ms = 2, .accel_age_ms = 3,
    };
    return (int)size;
}

static int remote_mock(void *buf, size_t size)
{
    assert(size == sizeof(app_remote_snapshot_t));
    app_remote_snapshot_t *remote = buf;
    *remote = (app_remote_snapshot_t){
        .valid = motor.manager.local.remote_valid, .verified = true, .mode = motor.manager.local.remote_mode,
        .vx_ref = -.25f,
    };
    return (int)size;
}

static bool start_mock(void) { return true; }
static void worker_mock(void) {}
static void ip_mock(uint32_t generation) { (void)generation; }
static uint32_t nonce_mock(void) { return UINT32_C(0x11223344); }
static usb_ecm_status_t status_mock(void) { return usb_mock; }

static void link_mock(uint32_t gen, uint32_t reason)
{
    if (usb_mock.link_up && !gen) {
        ++usb_mock.disconnects;
        usb_mock.last_loss = reason;
        usb_mock.last_loss_ms = tick;
    }
    usb_mock.link_up = usb_mock.connected = usb_mock.configured = gen != 0;
    if (gen) usb_mock.generation = gen;
    app_motor_network_link(gen);
}

static void update(unsigned remote)
{
    app_motor_remote((uint8_t)remote, tick, true, false);
    app_motor_attitude(tick, imu_valid);
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        if (follow_reference && motor.manager.published.mode != MOTOR_DISABLE) {
            simulated_q[i] = motor.manager.published.target[i];
        }
        const motor_joint_config_t *joint = &g4_profile.joint[i];
        im6014_feedback_t feedback = {
            .mode = motor.manager.published.mode == MOTOR_DISABLE ? IM6014_STOP : IM6014_FOC,
            .voltage = 48, .driver_c = 20, .winding_c = 30,
            .position = joint->sign * joint->ratio * simulated_q[i],
        };
        motor_bus_t transaction = {
            .sent_stop = feedback.mode == IM6014_STOP,
            .sent_entry = motor.manager.published.state == MOTOR_ENTER_FOC,
            .tx_epoch = motor.runtime.stop_epoch,
        };
        apply_feedback(i, &feedback, tick, &transaction);
    }
    control_step(&observed_stop);
    step(&network);
    const motor_output_t *m = &motor.manager.published;
    if (curve != NULL) {
        fprintf(curve,"%llu,%u,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%u,%u,%u\n",
                (unsigned long long)network.runtime.time_ms, m->trajectory.kind, m->trajectory.goal[0],
                m->trajectory.interpolated[0], m->target[0], m->q[0], m->trajectory.goal[0]-m->q[0],
                m->trajectory.velocity[0], m->trajectory.done, motor.runtime.stop_epoch, m->mode);
    }
}

static void setup(uint32_t start)
{
    memset(&network, 0, sizeof(network));
    memset(&motor, 0, sizeof(motor));
    memset(simulated_q, 0, sizeof(simulated_q));
    usb_mock = (usb_ecm_status_t){0};
    congested = false;
    imu_valid = true;
    follow_reference = true;
    observed_stop = 0;
    sends = 0;
    prime(start);
    g4_profile = fixture_profile;
    g4_profile.stand_ms = 200;
    g4_profile.crouch_ms = 260;
    g4_profile.settle_ms = 20;
    g4_profile.travel_grace_ms = 250;
    motor_policy_init(&motor.manager.policy, &g4_profile);
    motor.manager.policy.output.calibrated = true;
    motor.manager.policy.output.calibration_count = 1;
    motor.manager.policy.healthy = true;
    motor.manager.policy.healthy_since = tick - 12;
    assert(app_network_register(app_motor_read, imu_mock, remote_mock, app_motor_write,
                                app_motor_network_revoke, start_mock, worker_mock, status_mock,
                                nonce_mock, ip_mock, send_mock));
    network.runtime.last_tick = tick;
    network.runtime.time_ms = tick;
    network.runtime.deadline = tick;
    link_mock(1, 0);
    update(MOTOR_STAND);
    assert(received_state[43] == MCU_DISABLED && received_state[40] == 255 && received_state[41] == 15);
}

static void put_word(uint8_t *p, uint32_t value)
{
    for (unsigned i = 0; i < 4; ++i) p[i] = (uint8_t)(value >> (8 * i));
}

static void target(uint32_t boot, uint32_t sid, uint32_t seq, uint32_t reference, uint8_t mode, float x)
{
    uint8_t data[MCU_UDP_TARGET_SIZE] = {'S','M','C','1',2,2,56,0};
    put_word(data+8, seq);
    put_word(data+12, boot);
    put_word(data+16, sid);
    put_word(data+20, reference);
    data[24] = mode;
    uint32_t f;
    memcpy(&f, &x, 4);
    put_word(data+28, f);
    if (x != 0.0f) {
        float y = -x * .5f;
        memcpy(&f, &y, 4);
        put_word(data+28+6*4, f);
    }
    app_network_receive(data, sizeof(data));
}

static void command(uint32_t session, uint32_t seq, uint8_t mode, float q)
{
    target(nonce_mock(), session, seq, decode_word(received_state+8), mode, q);
}

static void advance(unsigned ms, unsigned remote)
{
    assert(ms % 2 == 0);
    for (unsigned i = 0; i < ms; i += 2) {
        tick += 2;
        update(remote);
    }
}

static void stand(uint32_t sid)
{
    command(sid, 1, MCU_REQ_STAND, .14f);
    assert(network.manager.stats.ack_target_seq == 1);
    for (unsigned i = 2; i <= 13; ++i) {
        advance(20, MOTOR_STAND);
        assert(motor.manager.published.trajectory.start_ms == motor.manager.policy.output.trajectory.start_ms);
        uint32_t start = motor.manager.published.trajectory.start_ms;
        command(sid, i, MCU_REQ_STAND, .14f);
        assert(network.manager.stats.ack_target_seq == i);
        if (i == 2) {
            assert(received_state[43] == MCU_RISING);
            command(sid, i+1, MCU_REQ_STAND, .15f);
            assert(network.manager.stats.ack_target_seq == i);
        }
        advance(0, MOTOR_STAND);
        assert(motor.manager.published.trajectory.start_ms == start);
    }
    advance(4, MOTOR_STAND);
    assert(received_state[43] == MCU_READY && motor.manager.published.trajectory.done);
}

static void normal_flow(void)
{
    setup(UINT32_MAX-90);
    stand(55);
    assert(network.runtime.time_ms > UINT32_MAX);
    assert(decode_word(received_state + 24) != 0);
    uint32_t epoch = motor.runtime.stop_epoch;
    advance(4, MOTOR_MOTION);
    assert(received_state[43] == MCU_READY && motor.runtime.stop_epoch == epoch);
    imu_valid = false;
    advance(4, MOTOR_MOTION);
    command(55, 14, MCU_REQ_POLICY, -.12f);
    assert(network.manager.stats.ack_target_seq == 13 && received_state[42] == 0);
    imu_valid = true;
    advance(4, MOTOR_MOTION);
    command(55, 14, MCU_REQ_POLICY, -.12f);
    assert(network.manager.stats.ack_target_seq == 14);
    advance(20, MOTOR_MOTION);
    assert(received_state[43] == MCU_POLICY && motor.manager.published.trajectory.velocity[0] < 0);
    float start_velocity = motor.manager.published.trajectory.velocity[0];
    advance(2, MOTOR_DISABLE);
    assert(motor.manager.published.mode == MOTOR_CROUCH && motor.manager.published.crouch_needs_attitude);
    assert(motor.manager.policy.trajectory.start_velocity[0] == start_velocity);
    assert(motor.manager.published.trajectory.velocity[0] < -.95f * fabsf(start_velocity));
    uint32_t crouched = motor.manager.published.trajectory.start_ms;
    for (unsigned i = 15; i <= 29; ++i) {
        command(55, i, MCU_REQ_CROUCH, 0);
        advance(20, MOTOR_DISABLE);
        assert(motor.manager.published.trajectory.start_ms == crouched);
    }
    assert(motor.manager.published.state == MOTOR_HOLD_FOLD && received_state[43] == MCU_STOPPING);
    command(55, 30, MCU_REQ_DISABLE, 0);
    assert(motor.runtime.stop_epoch == epoch + 1);
    assert(service_bus(0, 1, true, true) && service_bus(1, 1, true, true));
    assert_stop(&ports[0]); assert_stop(&ports[1]);
    advance(4, MOTOR_DISABLE);
    assert(received_state[43] == MCU_DISABLED && decode_word(received_state+32) == 30);
    assert(!network.manager.stats.host_session_id && !motor.manager.network_owned);
    assert(motor.runtime.stop_epoch == epoch + 1 && network.manager.stats.last_stop_epoch == epoch + 1);
    advance(4, MOTOR_STAND);
    command(55, 31, MCU_REQ_STAND, .14f);
    assert(network.manager.stats.last_reject == NETWORK_REJECT_SESSION);
    puts("PASS V2: RT Tick wrap, complete session, real Stand to Policy handover, Motion to Crouch tangent, fold hold, STOP and final ACK");
}

static void revocation(uint32_t reason, bool moving, bool queued_only, bool after_arrival)
{
    setup(1000);
    if (moving) {
        stand(72);
        advance(4, MOTOR_MOTION);
        command(72, 14, MCU_REQ_POLICY, -.1f);
        advance(4, MOTOR_MOTION);
        advance(4, MOTOR_DISABLE);
        assert(motor.manager.published.mode == MOTOR_CROUCH);
        if (after_arrival) {
            for (unsigned i = 15; i < 31; ++i) {
                command(72, i, MCU_REQ_CROUCH, 0);
                advance(20, MOTOR_DISABLE);
            }
            assert(motor.manager.published.state == MOTOR_HOLD_FOLD);
        }
    } else {
        command(72, 1, MCU_REQ_STAND, .14f);
        advance(4, MOTOR_STAND);
    }
    uint32_t epoch = motor.runtime.stop_epoch;
    if (queued_only) {
        usb_loss_race = true;
        assert(service_bus(0, 1, false, false));
        assert(!ports[0].started);
        link_mock(0, reason);
    } else {
        assert(service_bus(0, 1, false, false));
        assert(frame_mode(&ports[0]) == IM6014_FOC);
        ports[0].locked = true;
        link_mock(0, reason);
        assert(!service_bus(0, 2, true, true));
        assert(ports[0].cancels == 1);
    }
    assert(motor.runtime.stop_epoch == epoch + 1 && !motor.manager.pending_target);
    assert(service_bus(1, 2, true, true));
    assert_stop(&ports[1]);
    advance(4, MOTOR_STAND);
    assert(motor.manager.published.mode == MOTOR_DISABLE && network.manager.stats.network_stop_count == 1);
    assert(network.manager.stats.usb_disconnect_count == 1);
    link_mock(2, 0);
    advance(4, MOTOR_STAND);
    command(72, 123, MCU_REQ_STAND, .1f);
    assert(network.manager.stats.last_reject == NETWORK_REJECT_SESSION && !motor.manager.network_owned);
}

static void reject_and_timeout(void)
{
    setup(20);
    uint32_t ref = decode_word(received_state+8);
    target(1, 77, 1, ref, MCU_REQ_STAND, .1f);
    assert(network.manager.stats.last_reject == NETWORK_REJECT_BOOT);
    command(77, 1, MCU_REQ_POLICY, .1f);
    assert(network.manager.stats.last_reject == NETWORK_REJECT_SESSION);
    target(nonce_mock(), 77, 1, mcu_udp_next(ref), MCU_REQ_STAND, .1f);
    assert(network.manager.stats.last_reject == NETWORK_REJECT_REFERENCE);
    assert(reference_age(&network.manager, ref, tick+40, false) == 40 &&
           reference_age(&network.manager, ref, tick+41, false) == UINT32_MAX);
    command(77, UINT32_MAX, MCU_REQ_STAND, .1f);
    advance(4, MOTOR_STAND);
    command(77, 1, MCU_REQ_STAND, .1f);
    assert(network.manager.stats.ack_target_seq == 1);
    command(77, UINT32_MAX, MCU_REQ_STAND, .1f);
    assert(network.manager.stats.last_reject == NETWORK_REJECT_SEQUENCE);
    command(78, 2, MCU_REQ_STAND, .1f);
    assert(network.manager.stats.last_reject == NETWORK_REJECT_SESSION);
    uint32_t stamp = motor.manager.network_last_ms;
    uint32_t before = sends;
    congested = true;
    for (unsigned i=0; i<30; ++i) {
        for (unsigned j=0; j<60; ++j) command(77, 1, MCU_REQ_STAND, .1f);
        advance(2, MOTOR_STAND);
    }
    assert(motor.manager.network_owned && motor.manager.network_last_ms == stamp);
    advance(2, MOTOR_STAND);
    assert(!motor.manager.network_owned && network.manager.stats.target_timeout_count == 1 &&
           sends == before && network.manager.stats.udp_tx_drop > 0 && motor.manager.published.state == MOTOR_FAULT);
    assert(received_state[43] != MCU_FAULT); /* 没有成功发送背压期间的 STATE。 */
    congested = false;
    advance(6, MOTOR_STAND);
    assert(received_state[43] == MCU_DISABLED);
    network.manager.session_count = NETWORK_SESSIONS_PER_BOOT;
    command(79,1,MCU_REQ_STAND,.1f);
    assert(network.manager.stats.last_reject == NETWORK_REJECT_SESSION && !motor.manager.network_owned);
    puts("PASS V2: invalid boot/session/reference/ordering, 40 ms, 60 ms, flood/backpressure and retired-session capacity");
}

static void arrival_and_stop(void)
{
    setup(2000);
    command(120, 1, MCU_REQ_STAND, .14f);
    follow_reference = false;
    for (unsigned i=2; i<15; ++i) {
        advance(20, MOTOR_STAND);
        command(120, i, MCU_REQ_STAND, .14f);
    }
    assert(motor.manager.published.trajectory.progress == 1.0f && received_state[43] == MCU_RISING &&
           !motor.manager.published.trajectory.done);
    app_motor_emergency(true);
    advance(4, MOTOR_STAND);
    assert(received_state[43] == MCU_FAULT && (decode_word(received_state+36)&1));
    assert(service_bus(0, 1, true, true));
    assert_stop(&ports[0]);
    app_motor_emergency(false);
    advance(4, MOTOR_STAND);
    assert(!motor.manager.network_owned && motor.manager.published.mode == MOTOR_DISABLE);

    setup(3000);
    app_motor_request_t unsafe = {
        .mode=MOTOR_STAND, .enable=true, .network_generation=1, .reference_ms=tick,
        .q={0,.3f,.3f}
    };
    assert(app_motor_write(&unsafe,sizeof(unsafe)) == -EACCES && !motor.manager.network_owned);
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) g4_profile.joint[i].target_rate = .05f;
    command(121, 1, MCU_REQ_STAND, .14f);
    for (unsigned i=2; i<24; ++i) {
        advance(20, MOTOR_STAND);
        command(121, i, MCU_REQ_STAND, .14f);
    }
    assert(motor.manager.published.trajectory.progress == 1.0f &&
           motor.manager.published.target[0] < .03f && received_state[43] == MCU_RISING);
    for (unsigned i = 0; i < 8 && motor.manager.network_owned; ++i) advance(2, MOTOR_STAND);
    assert(!motor.manager.network_owned && motor.manager.published.state == MOTOR_FAULT &&
           (motor.manager.published.reason & MOTOR_LIMIT_TRAJECTORY));
    puts("PASS trajectory: no false arrival, rate-limited lag, terminal deadline and emergency");
}

#ifdef G4_PRODUCTION_FIXTURE
#define main g4_fixture_main
#endif
int main(int argc,char **argv)
{
    assert(argc == 2);
    curve = fopen(argv[1], "w");
    assert(curve != NULL);
    fputs("time_ms,kind,goal_rad,quintic_rad,reference_rad,feedback_rad,error_rad,reference_rad_s,ready,stop_epoch,mode\n",curve);
    normal_flow();
    fclose(curve);
    curve = NULL;
    revocation(USB_LOSS_SUSPEND, false, true, false);
    revocation(USB_LOSS_UNPLUG, true, false, false);
    revocation(USB_LOSS_ALT, false, false, false);
    revocation(USB_LOSS_RESET, true, false, true);
    puts("PASS network revocation: suspend/alt/unplug/reset, pre-DMA veto, Crouch and hold, healthy-bus STOP and reconnect");
    reject_and_timeout();
    arrival_and_stop();
    setup(4000);
    assert(app_motor_target(MOTOR_STAND, (float[MOTOR_COUNT]){.03f},0,true));
    advance(2,MOTOR_STAND);
    uint32_t epoch=motor.runtime.stop_epoch;
    link_mock(0, USB_LOSS_UNPLUG);
    assert(motor.runtime.stop_epoch == epoch && motor.manager.published.mode==MOTOR_STAND);
    puts("PASS idle network loss leaves independent local authority unchanged");
    return 0;
}
#ifdef G4_PRODUCTION_FIXTURE
#undef main
#endif
