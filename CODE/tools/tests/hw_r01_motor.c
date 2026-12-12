/* 十二轴通过 Motor、真实编解码器和两路异步传输替身完成。 */
#define G4_PRODUCTION_FIXTURE
#include "g4_integration.c"

static uint32_t scan;
static unsigned zero_foc_frames, nonzero_foc_frames, stop_frames;
static uint32_t expected_nonce;
static uint32_t fixture_nonce(void) { return expected_nonce; }

static void trace_frame(unsigned channel, unsigned mode)
{
    printf("wire channel=%u phase=%u mode=%u torque=%d", channel, motor.manager.published.state,
           mode, frame_torque(&ports[channel]));
    for (unsigned i=0; i<IM6014_REQUEST_SIZE; ++i) printf(" %02x", ports[channel].frame[i]);
    puts("");
}

static void scan_bus(unsigned channel, bool stop_reply, int bad_axis, bool timeout)
{
    fake_bus_t *wire = &ports[channel];
    bool stop_required = motor.manager.published.mode == MOTOR_DISABLE ||
                         motor.runtime.stop_epoch != motor.runtime.published_stop;
    unsigned prior = wire->started;
    service_bus(channel, scan, stop_required, false);
    while (wire->started > prior) {
        prior = wire->started;
        unsigned joint = motor.runtime.buses[channel].in_flight;
        assert(joint < MOTOR_COUNT && g4_profile.joint[joint].bus == channel);
        unsigned mode = frame_mode(wire);
        if (mode == IM6014_STOP) {
            assert(frame_torque(wire) == 0);
            if (++stop_frames <= 2) trace_frame(channel, mode);
        } else {
            assert(!stop_required);
            if (motor.manager.published.state == MOTOR_ENTER_FOC) {
                assert(frame_torque(wire) == 0 && !motor.manager.published.trajectory.kind);
                if (++zero_foc_frames <= 2) trace_frame(channel, mode);
            } else if (frame_torque(wire)) {
                if (++nonzero_foc_frames <= 2) trace_frame(channel, mode);
            }
        }
        wire->reply_stop = mode == IM6014_FOC && stop_reply;
        wire->reply_fault = (int)joint == bad_axis ? 4 : 0;
        wire->reply_position = (uint16_t)(600 + joint);
        wire->complete = true;
        if (timeout && (int)joint == bad_axis) {
            /* 链路超时由生产 receive 的 WIRE_TIMEOUT 分支处理。 */
            wire->force_timeout = true;
        }
        service_bus(channel, scan, stop_required, false);
    }
}

static void run_tick(unsigned remote_mode, bool stop0, bool stop1, int bad_axis, bool timeout,
                     bool skip_bus1)
{
    tick += MOTOR_PERIOD_MS;
    app_motor_remote((uint8_t)remote_mode, tick, true, false);
    app_motor_attitude(tick, true);
    ++scan;
    scan_bus(0, stop0, bad_axis, timeout);
    if (!skip_bus1) scan_bus(1, stop1, bad_axis, timeout);
    control_step(&observed_stop);
    network.runtime.deadline = tick;
    step(&network);
}

static void boot(uint32_t start)
{
    memset(&motor, 0, sizeof(motor));
    memset(&network, 0, sizeof(network));
    memset(ports, 0, sizeof(ports));
    memset(received_state, 0, sizeof(received_state));
    usb_mock = (usb_ecm_status_t){0};
    congested = false;
    imu_valid = true;
    sends = scan = observed_stop = 0;
    tick = start;
    g4_profile = fixture_profile;
    g4_profile.stand_ms = 24;
    g4_profile.crouch_ms = 24;
    g4_profile.settle_ms = 4;
    g4_profile.travel_grace_ms = 100;
    assert(im6014_register(rs485_begin,rs485_take,rs485_cancel,rs485_reject_response,
                           rs485_ready,rs485_status,rs485_rx_ms));
    assert(app_motor_register(im6014_begin,im6014_take,im6014_cancel,im6014_status,
                              HAL_GetTick,dwt_get_cycles,dwt_cycles_to_us));
    motor_policy_init(&motor.manager.policy,&g4_profile);
    assert(app_network_register(app_motor_read,imu_mock,remote_mock,app_motor_write,
                                app_motor_network_revoke,start_mock,worker_mock,status_mock,
                                fixture_nonce,ip_mock,send_mock));
    network.runtime.last_tick = start;
    network.runtime.time_ms = start;
    network.runtime.deadline = start;
    link_mock(1,0);
    for (unsigned i=0; i<8; ++i) run_tick(MOTOR_STAND,false,false,-1,false,false);
    assert(motor.manager.published.state == MOTOR_READY && motor.manager.published.calibration_count == 1 &&
           motor.manager.policy.zero[0] != 0 && motor.manager.stop_confirmed == 0xfff);
}

static void request(uint32_t session, uint32_t seq, unsigned mode, float q)
{
    target(expected_nonce,session,seq,decode_word(received_state+8),(uint8_t)mode,q);
}

static void start_entry(uint32_t session, float q)
{
    request(session,1,MCU_REQ_STAND,q);
    request(session,2,MCU_REQ_STAND,q);
    assert(network.manager.stats.ack_target_seq == 2);
    run_tick(MOTOR_STAND,false,false,-1,false,false);
    assert(motor.manager.published.state == MOTOR_ENTER_FOC && received_state[43] == MCU_RISING);
    assert(!motor.manager.published.trajectory.kind && motor.manager.published.foc_waiting == 0xfff);
}

static void complete_flow(void)
{
    expected_nonce = 0x11223344;
    boot(UINT32_MAX-24);
    start_entry(21,.001f);
    uint32_t start = motor.manager.published.foc_since;
    uint32_t control_before = motor.manager.feedback[FR_ROLL].control_ms;
    for (unsigned i=0; i<4; ++i) {
        run_tick(MOTOR_STAND,true,true,-1,false,false);
        assert(motor.manager.feedback[FR_ROLL].decoded && !motor.manager.feedback[FR_ROLL].valid &&
               motor.manager.feedback[FR_ROLL].position_usable &&
               motor.manager.feedback[FR_ROLL].control_ms == control_before);
        assert(motor.manager.published.feedback_age_ms[FR_ROLL] == tick - control_before &&
               motor.manager.published.entry_position_age_ms[FR_ROLL] == 0);
        request(21,3+i,MCU_REQ_STAND,.001f);
        assert(network.manager.stats.ack_target_seq == 3+i && motor.manager.published.foc_since == start);
    }
    for (unsigned i=0; i<2; ++i) {
        run_tick(MOTOR_STAND,false,true,-1,false,false);
        assert(motor.manager.published.state == MOTOR_ENTER_FOC &&
               motor.manager.published.foc_confirmed == 0x03f && motor.manager.published.foc_waiting == 0xfc0);
    }
    run_tick(MOTOR_STAND,false,false,-1,false,false);
    assert(motor.manager.published.state == MOTOR_ACTIVE &&
           motor.manager.published.trajectory.start_ms == tick && tick != start);
    for (unsigned i=0; i<16; ++i) run_tick(MOTOR_STAND,false,false,-1,false,false);
    assert(received_state[43] == MCU_READY && nonzero_foc_frames > 0);
    run_tick(MOTOR_MOTION,false,false,-1,false,false);
    request(21,7,MCU_REQ_POLICY,.035f);
    run_tick(MOTOR_MOTION,false,false,-1,false,false);
    assert(received_state[43] == MCU_POLICY);
    request(21,8,MCU_REQ_POLICY,.01f);
    run_tick(MOTOR_MOTION,false,false,-1,false,false);
    assert(motor.manager.policy.desired[0] == .01f);
    run_tick(0,false,false,-1,false,false);
    request(21,9,MCU_REQ_CROUCH,0);
    for (unsigned i=0; i<15; ++i) run_tick(0,false,false,-1,false,false);
    assert(motor.manager.published.state == MOTOR_HOLD_FOLD);
    request(21,10,MCU_REQ_DISABLE,0);
    for (unsigned i=0; i<8; ++i) run_tick(MOTOR_STAND,false,false,-1,false,false);
    assert(received_state[43] == MCU_DISABLED && motor.manager.published.calibration_count == 1);
    request(21,11,MCU_REQ_STAND,.001f);
    assert(!motor.manager.network_owned);
    start_entry(22,.001f);
    puts("PASS calibrated real-wire STOP → entry → rising → ready → changing Motion → fold → STOP → new session");
}

static void fail_entry(void)
{
    static const uint8_t results[] = {
        MOTOR_FOC_TIMED_OUT, MOTOR_FOC_FAILED, MOTOR_FOC_FAILED, MOTOR_FOC_STOPPED,
        MOTOR_FOC_STOPPED, MOTOR_FOC_STOPPED, MOTOR_FOC_FAILED, MOTOR_FOC_FAILED,
    };
    static const uint32_t reasons[] = {
        MOTOR_LIMIT_FOC_TIMEOUT, MOTOR_LIMIT_DRIVE, MOTOR_LIMIT_LINK, MOTOR_LIMIT_NETWORK,
        MOTOR_LIMIT_ESTOP, MOTOR_LIMIT_REMOTE, MOTOR_LIMIT_LINK, MOTOR_LIMIT_LINK,
    };
    /* 超时、实际电机故障、链路失效、USB、急停、遥控、过期确认和异常回 STOP。 */
    for (unsigned scenario=0; scenario<8; ++scenario) {
        boot(1000);
        start_entry(41,.001f);
        uint32_t epoch = motor.runtime.stop_epoch;
        run_tick(MOTOR_STAND,false,true,-1,false,false);
        switch (scenario) {
        case 0:
            for (unsigned i=0; i<20; ++i) run_tick(MOTOR_STAND,false,true,-1,false,false);
            assert(motor.manager.published.reason & MOTOR_LIMIT_FOC_TIMEOUT);
            break;
        case 1: run_tick(MOTOR_STAND,false,true,6,false,false); break;
        case 2: run_tick(MOTOR_STAND,false,true,6,true,false); break;
        case 3: link_mock(0,USB_LOSS_UNPLUG); break;
        case 4: app_motor_emergency(true); break;
        case 5: app_motor_remote(MOTOR_STAND,tick,false,false); break;
        case 6:
            for (unsigned i=0; i<4; ++i) run_tick(MOTOR_STAND,false,true,-1,false,true);
            break;
        case 7: run_tick(MOTOR_STAND,true,true,-1,false,false); break;
        }
        assert(motor.runtime.stop_epoch != epoch && !motor.manager.network_owned && !motor.manager.foc_seen);
        if (scenario == 3) {
            motor_bus_t old = {.sent_entry=true,.tx_epoch=epoch};
            im6014_feedback_t reply = {.mode=IM6014_FOC,.voltage=48,.driver_c=20};
            apply_feedback(0,&reply,tick,&old);
            assert(!motor.manager.foc_seen);
        }
        ++scan;
        scan_bus(0,false,-1,false);
        scan_bus(1,false,-1,false);
        assert_stop(&ports[0]);
        assert_stop(&ports[1]);
        control_step(&observed_stop);
        app_motor_observation_t observation;
        assert(app_motor_read(&observation, sizeof(observation)) == sizeof(observation));
        const motor_foc_diagnostic_t event = observation.foc_diagnostic;
        assert(event.result == results[scenario] && (event.reason & reasons[scenario]));
        assert(event.attempts == 1 && event.timeouts == (scenario == 0));
        control_step(&observed_stop);
        assert(app_motor_read(&observation, sizeof(observation)) == sizeof(observation));
        assert(observation.foc_diagnostic.result == event.result &&
               observation.foc_diagnostic.reason == event.reason &&
               observation.foc_diagnostic.attempts == event.attempts &&
               observation.foc_diagnostic.timeouts == event.timeouts);
    }
    boot(1800);
    start_entry(50,.001f);
    uint32_t started = ports[0].started;
    ++scan;
    usb_loss_race = true;
    assert(service_bus(0,scan,false,false) && ports[0].started == started);
    assert(motor.runtime.stop_epoch != motor.runtime.published_stop);
    scan_bus(1,false,-1,false);
    assert_stop(&ports[1]);
    boot(2000);
    g4_profile.foc_enter_ms = 80; /* 隔离验证 60 ms 网络租约优先于进入期限。 */
    start_entry(51,.001f);
    for (unsigned i=0; i<30; ++i) run_tick(MOTOR_STAND,true,true,-1,false,false);
    assert(!motor.manager.network_owned && motor.manager.network_loss == MOTOR_NET_TIMEOUT);
    boot(3000);
    start_entry(52,.001f);
    run_tick(MOTOR_STAND,false,false,-1,false,false);
    assert(motor.manager.published.state == MOTOR_ACTIVE);
    assert(motor.manager.foc_diagnostic.result == MOTOR_FOC_ACTIVE &&
           !motor.manager.foc_diagnostic.reason && motor.manager.foc_diagnostic.attempts == 1);
    run_tick(MOTOR_STAND,true,true,-1,false,false);
    assert(motor.manager.published.mode == MOTOR_DISABLE && (motor.manager.published.reason & MOTOR_LIMIT_LINK));
    puts("PASS entry timeout, device/link failure, USB, estop, remote, stale reply, ACTIVE strict STOP and lease");
}

static void publish_state(void)
{
    network.runtime.deadline = tick;
    step(&network);
    assert(received_state[43] == MCU_RISING);
}

static void entry_age(void)
{
    expected_nonce = 0x11223344;
    boot(100);
    request(71,1,MCU_REQ_STAND,.001f);
    assert(network.manager.stats.ack_target_seq == 1 && tick == 116);
    tick += 5;
    control_step(&observed_stop);
    publish_state();
    assert(decode_word(received_state + 28) == 5000 &&
           received_state[40] == 255 && received_state[41] == 15);
    ++tick;
    publish_state();
    assert(decode_word(received_state + 28) == 6000);
    request(71,2,MCU_REQ_STAND,.001f);
    assert(network.manager.stats.ack_target_seq == 2 && motor.manager.network_last_ms == tick);
    uint32_t last_good = decode_word(received_state + 8);
    uint32_t lease = motor.manager.network_last_ms;
    ++tick;
    publish_state();
    assert(!received_state[40] && !received_state[41] &&
           decode_word(received_state + 28) == UINT32_MAX);
    request(71,3,MCU_REQ_STAND,.001f);
    assert(network.manager.stats.last_reject == NETWORK_REJECT_REFERENCE);
    target(expected_nonce,71,4,last_good,MCU_REQ_STAND,.001f);
    assert(network.manager.stats.last_reject == NETWORK_REJECT_MOTOR);
    assert(network.manager.stats.ack_target_seq == 2 &&
           network.manager.last_target_ms == lease && motor.manager.network_last_ms == lease);

    /* 先 STOP、重新取得许可，再令第一拍跨回绕，只有单轴下一毫秒失效。 */
    boot(UINT32_MAX - 39);
    start_entry(72,.001f);
    request(72,3,MCU_REQ_DISABLE,0);
    for (unsigned i=0; i<9; ++i) run_tick(MOTOR_STAND,false,false,-1,false,false);
    assert(!network.manager.stats.host_session_id && motor.manager.foc_diagnostic.attempts == 1);
    request(73,1,MCU_REQ_STAND,.001f);
    motor.manager.policy.output.entry_position_age_ms[0] = 42; /* 旧发布残值。 */
    tick += 6;
    /* 模拟其余轴的回包比第一轴晚一毫秒。 */
    for (unsigned i=1; i<MOTOR_COUNT; ++i) motor.manager.feedback[i].position_ms += 1;
    control_step(&observed_stop);
    publish_state();
    assert(motor.manager.foc_diagnostic.attempts == 2 && tick < 8 &&
           motor.manager.published.entry_position_age_ms[0] == 6);
    ++tick;
    publish_state();
    assert(received_state[40] == 254 && received_state[41] == 15 &&
           decode_word(received_state + 28) == UINT32_MAX);
    request(73,2,MCU_REQ_STAND,.001f);
    assert(network.manager.stats.ack_target_seq == 1);
    motor.manager.feedback[0].position_received = false;
    control_step(&observed_stop);
    assert(motor.manager.published.entry_position_age_ms[0] == UINT32_MAX &&
           !(motor.manager.published.joint_mask & 1) && !motor.manager.network_owned);
    puts("PASS 5/6/7 ms position age, serialized masks, stale references and Motor lease, re-entry, missing position and wrap");
}

static void boot_generation(void)
{
    expected_nonce = 0;
    boot(100);
    assert(!network.manager.boot_id && !sends && !motor.manager.network_owned);
    target(0x11223344, 51, 1, 1, MCU_REQ_STAND, .001f);
    assert(network.manager.stats.last_reject == NETWORK_REJECT_BOOT);
    expected_nonce = 0x11223344;
    run_tick(MOTOR_STAND,false,false,-1,false,false);
    uint32_t old = network.manager.boot_id;
    assert(old == expected_nonce);
    link_mock(0,USB_LOSS_UNPLUG);
    run_tick(MOTOR_STAND,false,false,-1,false,false);
    link_mock(2,0);
    run_tick(MOTOR_STAND,false,false,-1,false,false);
    assert(network.manager.boot_id == old);
    expected_nonce = 0x11223345;
    boot(100);
    assert(network.manager.boot_id == expected_nonce);
    target(old, 51, 1, decode_word(received_state+8), MCU_REQ_STAND, .001f);
    assert(network.manager.stats.last_reject == NETWORK_REJECT_BOOT);
    start_entry(51,.001f);
    puts("PASS boot ID pending, USB reconnect, simulated MCU reboot and previous boot rejection");
}

int main(void)
{
    complete_flow();
    fail_entry();
    entry_age();
    boot_generation();
    return 0;
}
