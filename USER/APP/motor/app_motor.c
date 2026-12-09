#include "app_motor.h"

#include "app_periodic.h"
#include "dwt.h"
#include "motor_local.h"
#include "rs485.h"
#include "main.h"
#ifdef G2_SELF_TEST
#include "g2_test.h"
#endif

#include <math.h>
#include <rthw.h>
#include <rtthread.h>
#include <string.h>

enum { BUS_WAKE = 1, NO_JOINT = UINT8_MAX };
_Static_assert((unsigned)MOTOR_BUSES == (unsigned)RS485_BUS_COUNT, "MC02 double bus");
_Static_assert(RT_TICK_PER_SECOND == 1000U, "Motor safety ages use milliseconds");

typedef struct {
    rs485_bus_t *bus;
    im6014_link_t link;
    uint32_t scan, start_cycle;
    uint8_t next, in_flight;
    bool sent_stop;
} motor_bus_t;

static struct rt_event bus_event;
static motor_policy_t policy;
static motor_feedback_t feedback[MOTOR_COUNT];
static motor_output_t published;
static motor_target_t requested;
static app_motor_bus_stats_t bus_stats[MOTOR_BUSES];
static uint32_t joint_timeout[MOTOR_COUNT], joint_crc_error[MOTOR_COUNT];
static motor_bus_t motors[MOTOR_BUSES];

static uint32_t scanned, published_stop, runs, skipped, work_cycles, period_cycles;
static uint16_t stop_sent, stop_confirmed;
static bool pending_target, pending_fold;
static volatile uint32_t stop_epoch;
static volatile bool emergency_input;
static motor_local_t local;
app_motor_observation_t app_motor_observation;

static void wake_bus(void)
{
    rt_event_send(&bus_event, BUS_WAKE);
}

static uint32_t motor_tick(void) { return rt_tick_get(); }

static bool emergency_active(void)
{
    return emergency_input || local.remote_estop;
}

static bool needs_attitude(motor_mode_t mode)
{
    return mode == MOTOR_MOTION ||
           (mode == MOTOR_CROUCH && (published.mode == MOTOR_MOTION || published.crouch_needs_attitude));
}

/* 调用者屏蔽中断，使姿态撤销与最终 DMA 提交互斥。 */
static bool stop_for_attitude(uint32_t now)
{
    if (motor_profile.bench_only || stop_epoch != published_stop || !motor_local_attitude_expired(&local, now) ||
        !(needs_attitude(published.mode) || (pending_target && needs_attitude(requested.mode)))) {
        return false;
    }
    ++stop_epoch;
    return true;
}

static uint32_t local_limit(motor_mode_t mode, uint32_t now)
{
    return motor_local_limit(&local, mode, motor_profile.bench_only, needs_attitude(mode), now);
}

static bool local_crouch(motor_mode_t mode, uint32_t now)
{
    return !motor_profile.bench_only && (mode == MOTOR_STAND || mode == MOTOR_MOTION) &&
           local_limit(MOTOR_CROUCH, now) == 0;
}

static bool begin(void *context, const uint8_t *tx, size_t tx_size, size_t rx_size)
{
    rt_base_t level = rt_hw_interrupt_disable();
    /* A stop may have arrived after the USART owner serialized the FOC packet. */
    bool stop_frame = ((tx[2] >> 4) & 7U) == IM6014_STOP;
    uint32_t now = HAL_GetTick();
    bool revoked = !stop_frame && stop_for_attitude(now);
    bool permitted = stop_frame ||
                     (stop_epoch == published_stop && !emergency_active() &&
                      local_limit(published.mode, now) == 0);
    bool started = permitted && rs485_begin(context, tx, tx_size, rx_size);
    rt_hw_interrupt_enable(level);
    if (revoked) wake_bus();
    return started;
}

static im6014_transfer_t take(void *context, uint8_t *rx, size_t size, bool *tx_complete)
{
    switch (rs485_take(context, rx, size, tx_complete)) {
    case RS485_RECEIVED: return IM6014_RECEIVED;
    case RS485_TIMEOUT: return IM6014_TIMEOUT;
    case RS485_IO: return IM6014_IO;
    case RS485_CANCELLED: return IM6014_ABORTED;
    default: return IM6014_PENDING;
    }
}

bool app_motor_init(void)
{
    motor_policy_init(&policy, &motor_profile);
#ifdef G2_SELF_TEST
    if (!g2_test_protocol()) {
        return false;
    }
#endif
    if (rt_event_init(&bus_event, "im485", RT_IPC_FLAG_PRIO) != RT_EOK) {
        return false;
    }
    for (unsigned i = 0; i < MOTOR_BUSES; ++i) {
        motor_bus_t *bus = &motors[i];
        bus->bus = rs485_bus(i);
        bus->link = (im6014_link_t){ bus->bus, begin, take };
        bus->in_flight = NO_JOINT;
    }
    rs485_init(wake_bus, motor_tick);
    return true;
}

bool app_motor_target(motor_mode_t mode, const float *q, uint32_t reference_age_ms, bool enable)
{
    uint32_t submitted = rt_tick_get();
    if (!motor_target_valid(mode, q, reference_age_ms)) {
        return false;
    }
    rt_enter_critical();
    rt_base_t level = rt_hw_interrupt_disable();
    uint32_t accepted = rt_tick_get();
    bool old_reference = (mode==MOTOR_MOTION || mode==MOTOR_STAND) &&
                         accepted-submitted > MOTOR_REFERENCE_MS-reference_age_ms;
    if (old_reference || (mode==MOTOR_CROUCH && published.mode==MOTOR_DISABLE) ||
        (mode != MOTOR_DISABLE && (emergency_active() || local_limit(mode, HAL_GetTick()) != 0))) {
        rt_hw_interrupt_enable(level);
        rt_exit_critical();
        return false;
    }
    if (mode == MOTOR_DISABLE) {
        ++stop_epoch;
    }
    rt_hw_interrupt_enable(level);
    requested = (motor_target_t){ .mode = mode, .enable = enable, .accepted_ms = accepted };
    if (mode == MOTOR_STAND || mode == MOTOR_MOTION) {
        memcpy(requested.q, q, sizeof(requested.q));
    }
    pending_target = true;
    rt_exit_critical();
    if (mode == MOTOR_DISABLE) {
        wake_bus();
    }
    return true;
}

void app_motor_confirm_folded(void)
{
    rt_enter_critical();
    pending_fold = true;
    rt_exit_critical();
}

void app_motor_emergency(bool asserted)
{
    rt_base_t level = rt_hw_interrupt_disable();
    if (asserted && !emergency_input) {
        ++stop_epoch;
    }
    emergency_input = asserted;
    rt_hw_interrupt_enable(level);
    if (asserted) {
        wake_bus();
    }
}

void app_motor_remote(uint8_t mode, uint32_t accepted_ms, bool valid, bool estop)
{
    rt_base_t level=rt_hw_interrupt_disable();
    bool new_estop=estop && !local.remote_estop;
    bool revoke_waiting=!motor_profile.bench_only && pending_target &&
                        requested.mode!=MOTOR_DISABLE &&
                        (!valid || mode!=local.remote_mode);
    local.remote_mode=mode;
    local.remote_ms=accepted_ms;
    local.remote_valid=valid;
    local.remote_estop=estop;
    uint32_t now=HAL_GetTick();
    bool revoke=local_limit(published.mode,now)!=0 && !local_crouch(published.mode,now);
    if (new_estop || ((revoke || revoke_waiting) && stop_epoch==published_stop)) ++stop_epoch;
    rt_hw_interrupt_enable(level);
    if (new_estop || revoke || revoke_waiting) wake_bus();
}

void app_motor_attitude(uint32_t sample_ms, bool valid)
{
    rt_base_t level=rt_hw_interrupt_disable();
    local.attitude_ms=sample_ms;
    local.attitude_valid=valid;
    bool revoke = stop_for_attitude(HAL_GetTick());
    rt_hw_interrupt_enable(level);
    if (revoke) wake_bus();
}

void app_motor_control_thread(void *argument)
{
    (void)argument;
    uint32_t deadline = rt_tick_get(), last_cycle = 0;
    uint32_t observed_stop = 0;
    for (;;) {
        rt_tick_t previous = deadline - MOTOR_PERIOD_MS;
        rt_thread_delay_until(&previous, MOTOR_PERIOD_MS);
        uint32_t releases = app_periodic_due(rt_tick_get(), &deadline, MOTOR_PERIOD_MS);
        if (releases == 0U) {
            continue;
        }
        uint32_t start = dwt_get_cycles();
#ifdef G2_SELF_TEST
        g2_test_poll();
#endif
        motor_feedback_t current[MOTOR_COUNT];
        motor_target_t target;

        rt_enter_critical();
        memcpy(current, feedback, sizeof(current));
        target = requested;
        target.enable = target.enable && (stop_confirmed & policy.active_mask) == policy.active_mask;
        bool use_target = pending_target;
        bool fold = pending_fold;
        pending_target = false;
        pending_fold = false;
        rt_base_t level = rt_hw_interrupt_disable();
        uint32_t stop = stop_epoch;
        bool emergency = emergency_active();
        uint32_t now = rt_tick_get(); /* After the mailbox and feedback snapshot, including across wrap. */
        uint32_t hal_now = HAL_GetTick();
        uint32_t local_fault = local_limit(published.mode,hal_now);
        bool crouch = local_crouch(published.mode,hal_now);
        bool permitted = !use_target || local_limit(target.mode,hal_now)==0;
        rt_hw_interrupt_enable(level);
        rt_exit_critical();

        if (stop != observed_stop) {
            /* An intervening disable also discards any queued enable. */
            observed_stop = stop;
            target.mode = MOTOR_DISABLE;
            use_target = true;
            fold = false;
        } else if (!emergency && crouch && !(use_target && target.mode==MOTOR_DISABLE)) {
            target=(motor_target_t){.mode=MOTOR_CROUCH,.accepted_ms=now};
            use_target=true;
            local_fault=0;
        } else if (local_fault != 0) {
            target.mode=MOTOR_DISABLE;
            use_target=true;
        } else if (!permitted) {
            use_target=false;
        }
        motor_policy_step(&policy, current, now, use_target ? &target : NULL, fold, emergency);
        if (local_fault && !emergency && policy.output.mode==MOTOR_DISABLE) {
            policy.output.reason |= local_fault;
            if (policy.output.state==MOTOR_READY) policy.output.state=MOTOR_FAULT;
        }

        rt_enter_critical();
        if (published.mode != MOTOR_DISABLE && policy.output.mode == MOTOR_DISABLE) {
            level = rt_hw_interrupt_disable();
            if (stop_epoch == observed_stop) {
                observed_stop = ++stop_epoch;
            }
            rt_hw_interrupt_enable(level);
        }
        published = policy.output;
        published_stop = observed_stop;
        ++scanned;
        period_cycles = runs ? start - last_cycle : 0U;
        last_cycle = start;
        ++runs;
        work_cycles = dwt_elapsed_cycles(start);
        skipped += releases - 1U + app_periodic_due(rt_tick_get(), &deadline, MOTOR_PERIOD_MS);
        rt_exit_critical();
        wake_bus();
    }
}

static void apply_feedback(unsigned joint, const im6014_feedback_t *value, uint32_t stamp, bool stop)
{
    motor_feedback_t next = feedback[joint];
    motor_feedback_update(&next, value, stamp, stop, &motor_profile, joint);
    bool confirmed_stop = stop && next.mode_matches;
    rt_enter_critical();
    feedback[joint] = next;
    uint16_t bit = (uint16_t)(1U << joint);
    stop_confirmed = confirmed_stop ? (stop_confirmed | bit) : (stop_confirmed & (uint16_t)~bit);
    rt_exit_critical();
}

static void receive(unsigned index, motor_bus_t *bus)
{
    uint8_t joint = bus->in_flight;
    im6014_feedback_t value;
    im6014_decode_t decode;
    bool tx_complete;
    im6014_transfer_t received = im6014_read(&bus->link, motor_profile.joint[joint].id,
                                            &value, &decode, &tx_complete);
    if (received == IM6014_PENDING) {
        return;
    }
    bus->in_flight = NO_JOINT;
    app_motor_bus_stats_t *stats = &bus_stats[index];
    uint32_t us = (uint32_t)dwt_cycles_to_us(dwt_elapsed_cycles(bus->start_cycle));
    if (us > stats->max_transaction_us) {
        stats->max_transaction_us = us;
    }
    uint16_t bit = (uint16_t)(1U << joint);
    if (bus->sent_stop && tx_complete) {
        ++stats->stop_sent;
        stop_sent |= bit;
    }

    bool valid = received == IM6014_RECEIVED && decode == IM6014_OK;
    if (valid) {
        ++stats->ok;
        /* Keep the actual status and temperature even when FOC was rejected. */
        if (value.mode != (bus->sent_stop ? IM6014_STOP : IM6014_FOC)) {
            ++stats->mode_error;
        }
        apply_feedback(joint, &value, rs485_rx_ms(bus->bus), bus->sent_stop);
        return;
    }
    if (received == IM6014_TIMEOUT) {
        ++stats->timeout;
        ++joint_timeout[joint];
    } else if (received == IM6014_ABORTED) {
        ++stats->cancelled;
    } else if (received == IM6014_IO) {
        ++stats->io_error;
    } else {
        rs485_reject_response(bus->bus);
        if (decode == IM6014_CRC) {
            ++stats->crc_error;
            ++joint_crc_error[joint];
        } else if (decode == IM6014_ID) {
            ++stats->id_error;
        } else {
            ++stats->bad_frame;
        }
    }
    apply_feedback(joint, NULL, 0, bus->sent_stop);
}

static bool service_bus(unsigned index, uint32_t epoch, bool kill, bool restart)
{
    motor_bus_t *bus = &motors[index];
    if (bus->in_flight != NO_JOINT) {
        if (kill && !bus->sent_stop) {
            rs485_cancel(bus->bus);
        }
        receive(index, bus);
    }
    if (restart || (bus->next == MOTOR_COUNT && bus->scan != epoch)) {
        bus->next = 0;
    }
    bus->scan = epoch;
    bool ready = rs485_ready(bus->bus);
    bus_stats[index].recovery = rs485_status(bus->bus);
    if (bus->in_flight != NO_JOINT || !ready) {
        return bus_stats[index].recovery != RS485_LOCKED;
    }
    while (bus->next < MOTOR_COUNT && motor_profile.joint[bus->next].bus != index) {
        ++bus->next;
    }
    if (bus->next == MOTOR_COUNT) {
        return false;
    }
    unsigned joint = bus->next;
    rt_enter_critical();
    bus->sent_stop = kill || published.mode == MOTOR_DISABLE;
    im6014_command_t cmd = {
        .id = motor_profile.joint[joint].id,
        .mode = bus->sent_stop ? IM6014_STOP : IM6014_FOC,
        .watchdog = !bus->sent_stop,
        .torque = bus->sent_stop ? 0.0f : published.rotor_tau[joint],
    };
    bus->start_cycle = dwt_get_cycles();
    if (im6014_write_limited(&bus->link, &cmd, policy.torque_counts[joint])) {
        bus->in_flight = (uint8_t)joint;
        ++bus->next;
        ++bus_stats[index].started;
        if (!bus->sent_stop) {
            uint16_t mask = (uint16_t)~(1U << joint);
            stop_confirmed &= mask;
            stop_sent &= mask;
        }
    }
    rt_exit_critical();
    return true;
}

void app_motor_bus_thread(void *argument)
{
    (void)argument;
    uint32_t prior_stop = 0, prior_scan = 0, epoch = 0;
    for (;;) {
        bool in_progress = false;
        if (policy.mapped && (scanned != 0U || stop_epoch != 0U)) {
            rt_base_t level = rt_hw_interrupt_disable();
            uint32_t now=HAL_GetTick();
            stop_for_attitude(now);
            uint32_t stop = stop_epoch;
            uint32_t scan = scanned;
            bool kill = emergency_active() || stop != published_stop || published.mode == MOTOR_DISABLE ||
                        (local_limit(published.mode,now)!=0 && !local_crouch(published.mode,now));
            rt_hw_interrupt_enable(level);
            bool restart = stop != prior_stop;
            if (scan != prior_scan || restart) {
                ++epoch;
                prior_scan = scan;
                prior_stop = stop;
            }
            for (unsigned i = 0; i < MOTOR_BUSES; ++i) {
                in_progress |= service_bus(i, epoch, kill, restart);
            }
        }

        rt_uint32_t events;
        /* IRQs drive healthy progress. A single RT tick checks hung transfers. */
        rt_event_recv(&bus_event, BUS_WAKE, RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                      in_progress ? 1 : RT_WAITING_FOREVER, &events);
    }
}

void app_motor_observe(void)
{
    app_motor_observation_t *obs = &app_motor_observation;
    motor_output_t out;
    motor_feedback_t raw[MOTOR_COUNT];
    rt_enter_critical();
    uint32_t now = rt_tick_get();
    out = published;
    memcpy(raw, feedback, sizeof(raw));
    memcpy(obs->bus, bus_stats, sizeof(bus_stats));
    memcpy(obs->joint_timeout, joint_timeout, sizeof(joint_timeout));
    memcpy(obs->joint_crc_error, joint_crc_error, sizeof(joint_crc_error));
    obs->cycles = runs;
    obs->period_cycles = period_cycles;
    obs->work_cycles = work_cycles;
    obs->skipped = skipped;
    obs->stop_sent = stop_sent;
    obs->stop_confirmed = stop_confirmed;
    obs->stand_limit = local_limit(MOTOR_STAND, HAL_GetTick());
    obs->motion_limit = local_limit(MOTOR_MOTION, HAL_GetTick());
    rt_exit_critical();
    obs->profile = policy.verified ? 2U : policy.mapped ? 1U : 0U;
    obs->reason = out.reason;
    obs->mode = out.mode;
    obs->state = out.state;
    obs->calibrated = out.calibrated;
    obs->clipped = out.clipped_mask;
    obs->limited = out.limited_mask;
    obs->control_sample_ms = out.sample_ms;
    obs->raw_observed_ms = now;
    obs->received = 0;
    obs->decoded = obs->mode_matches = obs->raw_usable = obs->position_usable = 0;
    obs->valid = out.feedback_mask;
    obs->joint_valid = out.joint_mask;
    memcpy(obs->control_age_ms, out.feedback_age_ms, sizeof(obs->control_age_ms));
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        uint16_t bit = (uint16_t)(1U << i);
        obs->age_ms[i] = raw[i].received ? now - raw[i].rx_ms : UINT32_MAX;
        obs->raw_tick[i] = raw[i].rx_ms;
        obs->position_age_ms[i] = raw[i].position_received ? now - raw[i].position_ms : UINT32_MAX;
        if (raw[i].received) {
            obs->received |= bit;
        }
        if (raw[i].decoded) obs->decoded |= bit;
        if (raw[i].mode_matches) obs->mode_matches |= bit;
        if (raw[i].valid && now - raw[i].control_ms <= motor_profile.feedback_age_ms) obs->raw_usable |= bit;
        if (raw[i].position_usable && obs->position_age_ms[i] <= motor_profile.feedback_age_ms) {
            obs->position_usable |= bit;
        }
        if (!raw[i].mode_matches || obs->age_ms[i] > motor_profile.feedback_age_ms) {
            obs->stop_confirmed &= (uint16_t)~bit;
        }
        obs->encoder[i] = raw[i].value.position;
        obs->rotor_speed[i] = raw[i].value.velocity;
        obs->rotor_torque[i] = raw[i].value.torque;
        obs->fault[i] = raw[i].value.fault;
        obs->warning[i] = raw[i].value.warning;
        obs->driver_c[i] = raw[i].value.driver_c;
        obs->winding_c[i] = raw[i].value.winding_c;
        obs->voltage[i] = raw[i].value.voltage;
        obs->drive_mode[i] = raw[i].value.mode;
    }
    memcpy(obs->q, out.q, sizeof(out.q));
    memcpy(obs->dq, out.dq, sizeof(out.dq));
    memcpy(obs->joint_torque, out.torque, sizeof(out.torque));
    memcpy(obs->target, out.target, sizeof(out.target));
    memcpy(obs->pd_tau, out.requested_tau, sizeof(out.requested_tau));
    memcpy(obs->rotor_command, out.rotor_tau, sizeof(out.rotor_tau));
}
