/* 生产路径用例，复用已有 G4 宿主传输替身。 */
#define G4_PRODUCTION_FIXTURE
#include "g4_integration.c"

static void feed_stop(unsigned count, unsigned mode, float speed, float offset)
{
    im6014_feedback_t frame = {
        .mode = mode, .velocity = speed, .voltage = 48, .driver_c = 20, .winding_c = 30,
    };
    for (unsigned i = 0; i < count; ++i) {
        frame.position = offset + (float)i * .1f;
        motor_feedback_update(&motor.manager.feedback[i], &frame, tick, true, &g4_profile, i);
    }
}

static void calibration_boot(const motor_profile_t *profile, uint32_t now)
{
    memset(&motor, 0, sizeof(motor));
    memset(ports, 0, sizeof(ports));
    tick = now;
    observed_stop = 0;
    assert(app_motor_register(im6014_begin, im6014_take, im6014_cancel, im6014_status,
                              HAL_GetTick, dwt_get_cycles, dwt_cycles_to_us));
    motor_policy_init(&motor.manager.policy, profile);
    app_motor_remote(MOTOR_STAND, tick, true, false);
    control_step(&observed_stop);
}

static void calibration(void)
{
    g4_profile = fixture_profile;
    calibration_boot(&motor_config, 0);
    feed_stop(MOTOR_COUNT, IM6014_STOP, 0, .5f);
    control_step(&observed_stop);
    assert(motor.manager.published.state == MOTOR_INHIBITED);
    assert(!motor.manager.published.calibrated && !motor.manager.published.calibration_count);
    app_motor_target(MOTOR_STAND, (float[MOTOR_COUNT]){.03f}, 0, true);
    control_step(&observed_stop);
    assert(motor.manager.published.mode == MOTOR_DISABLE);

    calibration_boot(&g4_profile, UINT32_MAX - 30);
    assert(motor.manager.published.state == MOTOR_WAIT_FEEDBACK);
    assert(im6014_register(rs485_begin,rs485_take,rs485_cancel,rs485_reject_response,
                           rs485_ready,rs485_status,rs485_rx_ms));
    bus_pass();
    assert_stop(&ports[0]);
    assert_stop(&ports[1]);
    ports[0].complete = true;
    ports[1].complete = true;
    bus_pass();

    feed_stop(MOTOR_COUNT - 1, IM6014_STOP, 0, .5f);
    control_step(&observed_stop);
    assert(!motor.manager.published.calibrated && motor.manager.published.feedback_mask != 0xfff);
    feed_stop(MOTOR_COUNT, IM6014_STOP, 0, .5f);
    tick += g4_profile.feedback_age_ms + 1;
    control_step(&observed_stop);
    assert(!motor.manager.published.calibrated && !motor.manager.published.feedback_mask);
    feed_stop(MOTOR_COUNT, IM6014_FOC, 0, .5f);
    control_step(&observed_stop);
    assert(!motor.manager.published.calibrated && !motor.manager.published.feedback_mask);
    for (unsigned i = 0; i < 10; ++i) {
        tick += 2;
        feed_stop(MOTOR_COUNT, IM6014_STOP, 1.0f, .5f);
        control_step(&observed_stop);
        assert(!motor.manager.published.calibrated && !motor.manager.policy.calibration_tracking);
    }
    for (unsigned i = 0; i <= g4_profile.stable_ms; i += 2) {
        tick += 2;
        feed_stop(MOTOR_COUNT, IM6014_STOP, 0, .5f);
        control_step(&observed_stop);
        assert(motor.manager.published.calibration_count == (i == g4_profile.stable_ms));
    }
    assert(motor.manager.published.calibrated && motor.manager.published.state == MOTOR_READY &&
           motor.manager.published.mode == MOTOR_DISABLE && !motor.manager.pending_target);
    app_motor_observation_t snapshot;
    assert(app_motor_read(&snapshot,sizeof(snapshot)) == (int)sizeof(snapshot));
    assert(snapshot.online == 0xfff && snapshot.raw_usable == 0xfff && snapshot.calibration_stable &&
           snapshot.calibration_count == 1 && snapshot.calibration_ms == tick);
    for (unsigned i = 0; i < MOTOR_COUNT; ++i)
        assert(snapshot.zero_rad[i] == .5f + (float)i * .1f);
    app_motor_emergency(true);
    control_step(&observed_stop);
    assert(motor.manager.published.state == MOTOR_ESTOP);
    app_motor_emergency(false);
    app_motor_network_link(1);
    app_motor_network_link(0);
    app_motor_network_link(2);
    control_step(&observed_stop);
    assert(motor.manager.published.calibrated && motor.manager.published.calibration_count == 1 &&
           motor.manager.published.mode == MOTOR_DISABLE);

    tick += g4_profile.feedback_age_ms + 1;
    control_step(&observed_stop);
    assert(!motor.manager.published.calibrated);
    for (unsigned i = 0; i < 30; ++i) {
        tick += 2;
        feed_stop(MOTOR_COUNT, IM6014_STOP, 0, .8f);
        control_step(&observed_stop);
        assert(!motor.manager.published.calibrated && motor.manager.published.calibration_count == 1 &&
               motor.manager.policy.zero[0] == .5f && motor.manager.published.mode == MOTOR_DISABLE);
    }
    assert(motor.manager.published.state == MOTOR_FAULT && motor.manager.published.reason == MOTOR_LIMIT_FOLD);
    calibration_boot(&g4_profile, 0);
    for (unsigned i = 0; i <= g4_profile.stable_ms; i += 2) {
        tick += 2;
        feed_stop(MOTOR_COUNT, IM6014_STOP, 0, .8f);
        control_step(&observed_stop);
    }
    assert(motor.manager.published.calibrated && motor.manager.published.calibration_count == 1 &&
           motor.manager.policy.zero[0] == .8f);
    puts("PASS G4-01 production calibration, actual STOP decode, incomplete/stale/wrong-mode/moving feedback, loss/reboot lifecycle");
}

static void check_wire_ready(uint8_t mode, uint16_t mask)
{
    network.runtime.deadline = tick;
    step(&network);
    assert(received_state[43] == mode);
    assert((received_state[40] | (uint16_t)received_state[41] << 8) == mask);
    assert(network.manager.stats.mcu_mode == mode);
    if (mask != 0xfff) assert(decode_word(received_state + 28) == UINT32_MAX);
}

static void ready_age(void)
{
    setup(UINT32_MAX - 257);
    stand(88);
    tick = UINT32_MAX - 3;
    motor.manager.published.sample_ms = tick;
    memset(motor.manager.published.feedback_age_ms, 0, sizeof(motor.manager.published.feedback_age_ms));
    check_wire_ready(MCU_READY, 0xfff);
    tick += g4_profile.feedback_age_ms;
    check_wire_ready(MCU_READY, 0xfff);
    ++motor.manager.published.feedback_age_ms[FR_ROLL];
    check_wire_ready(MCU_RISING, 0xffe);
    --motor.manager.published.feedback_age_ms[FR_ROLL];
    check_wire_ready(MCU_READY, 0xfff);
    ++tick;
    check_wire_ready(MCU_RISING, 0);
    motor.manager.published.state = MOTOR_FAULT;
    check_wire_ready(MCU_FAULT, 0);
    puts("PASS G4-02 serialized validity/READY boundary, single-axis and full staleness, recovery, rollover and fault priority");
}

static void startup_permit(void)
{
    setup(100);
    command(81, 1, MCU_REQ_STAND, .1f);
    assert(motor.manager.pending_network_start);
    for (unsigned i = 2; i <= 5; ++i) {
        command(81, i, MCU_REQ_STAND, .1f);
        assert(motor.manager.pending_network_start && network.manager.stats.ack_target_seq == i);
    }
    uint32_t accepted = motor.manager.network_last_ms;
    ++tick;
    command(81, 6, MCU_REQ_STAND, .2f);
    assert(motor.manager.network_last_ms == accepted && motor.manager.pending_network_start);
    ++tick;
    update(MOTOR_STAND);
    assert(!motor.manager.pending_network_start && motor.manager.published.mode == MOTOR_STAND);
    assert(motor.manager.published.state == MOTOR_ENTER_FOC && !motor.manager.published.trajectory.kind);
    uint32_t entry = motor.manager.published.foc_since;
    command(81, 6, MCU_REQ_STAND, .1f);
    advance(4, MOTOR_STAND);
    assert(motor.manager.published.state == MOTOR_ACTIVE && motor.manager.published.foc_since == entry);
    uint32_t start = motor.manager.published.trajectory.start_ms;
    command(81, 7, MCU_REQ_STAND, .1f);
    advance(4, MOTOR_STAND);
    assert(motor.manager.published.trajectory.start_ms == start);

    for (unsigned i = 0; i < 4; ++i) {
        setup(400);
        command(91, 1, MCU_REQ_STAND, .1f);
        command(91, 2, MCU_REQ_STAND, .1f);
        assert(motor.manager.pending_network_start);
        uint32_t epoch = motor.runtime.stop_epoch;
        if (i == 0) command(91, 3, MCU_REQ_DISABLE, 0);
        if (i == 1) link_mock(0,USB_LOSS_UNPLUG);
        if (i == 2) app_motor_emergency(true);
        if (i == 3) app_motor_remote(MOTOR_STAND,tick,false,false);
        assert(!motor.manager.pending_network_start && motor.runtime.stop_epoch == epoch + 1);
        advance(4, MOTOR_STAND);
        assert(motor.manager.published.mode == MOTOR_DISABLE && !motor.manager.network_owned);
        if (i == 1) link_mock(2,0);
        if (i == 2) app_motor_emergency(false);
        advance(4, MOTOR_STAND);
        command(91,4,MCU_REQ_STAND,.1f);
        assert(!motor.manager.network_owned && !motor.manager.pending_network_start);
        bus_pass();
        assert_stop(&ports[0]);
        assert_stop(&ports[1]);
    }
    puts("PASS G4-03 one-shot startup across queued renewals, invalid changes, STOP, unplug, emergency, permission loss and retired packets");
}

int main(void)
{
    calibration();
    ready_age();
    startup_permit();
    return 0;
}
