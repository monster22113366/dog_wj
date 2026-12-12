#include "app_network.h"

#include "app_attitude.h"
#include "app_motor.h"
#include "app_periodic.h"
#include "app_remote.h"

#include <errno.h>
#include <math.h>
#include <string.h>

_Static_assert((unsigned)MOTOR_COUNT == (unsigned)MCU_UDP_AXIS_COUNT, "V2 joint order");
_Static_assert(RT_TICK_PER_SECOND == 1000, "V2 uses a 1 ms MCU timebase");
_Static_assert((unsigned)MOTOR_REFERENCE_MS == (unsigned)MCU_UDP_REFERENCE_MS &&
               (unsigned)MOTOR_COMMAND_MS == (unsigned)MCU_UDP_COMMAND_MS, "Shared lease contract");
_Static_assert((NETWORK_STATE_HISTORY - 1) * MCU_UDP_STATE_MS > MCU_UDP_REFERENCE_MS, "STATE history");

static network_t network;
static const network_config_t network_config = { MCU_UDP_STATE_MS, MCU_UDP_REFERENCE_MS, MCU_UDP_COMMAND_MS };
static network_read_fn read_motor, read_attitude, read_remote;
static network_write_fn write_motor;
static void (*revoke_motor)(bool);
static bool (*start_transport)(void);
static void (*poll_usb)(void);
static usb_ecm_status_t (*status_usb)(void);
static uint32_t (*read_nonce)(void);
static void (*poll_ip)(uint32_t);
static bool (*send_state)(const uint8_t *);

static int read(network_t *self, void *buf, size_t size)
{
    if (!buf || size != sizeof(app_network_snapshot_t)) return -EINVAL;
    rt_enter_critical();
    memcpy(buf, &self->manager.published, size);
    rt_exit_critical();
    return (int)size;
}

static const network_ops_t network_ops = { .read = read };

bool app_network_register(network_read_fn motor, network_read_fn attitude, network_read_fn remote,
                          network_write_fn target, void (*revoke)(bool),
                          bool (*start)(void), void (*usb_poll)(void), usb_ecm_status_t (*usb_status)(void),
                          uint32_t (*boot_nonce)(void), void (*ip_poll)(uint32_t), bool (*send)(const uint8_t *))
{
    if (!motor || !attitude || !remote || !target || !revoke || !start || !usb_poll ||
        !usb_status || !boot_nonce || !ip_poll || !send) return false;
    network.ops = &network_ops;
    network.manager.config = &network_config;
    network.manager.published.last_target_age_ms = UINT32_MAX;
    read_motor = motor;
    read_attitude = attitude;
    read_remote = remote;
    write_motor = target;
    revoke_motor = revoke;
    start_transport = start;
    poll_usb = usb_poll;
    status_usb = usb_status;
    read_nonce = boot_nonce;
    poll_ip = ip_poll;
    send_state = send;
    return true;
}

int app_network_read(void *buf, size_t size) { return network.ops->read(&network, buf, size); }

static void clear_session(network_manager_t *m)
{
    m->stats.retired_session_id = m->stats.host_session_id;
    m->stats.host_session_id = 0;
    m->stats.ack_target_seq = 0;
    m->closing = false;
    memset(m->references, 0, sizeof(m->references));
}

static void record_stop(network_manager_t *m, uint32_t reason, uint32_t now,
                        const app_motor_observation_t *motor)
{
    m->stats.network_enabled = 0;
    ++m->stats.network_stop_count;
    m->stats.last_stop_reason = reason;
    m->stats.last_stop_time_ms = now;
    m->stats.last_stop_epoch = motor->stop_epoch;
    if (reason == NETWORK_STOP_TIMEOUT) ++m->stats.target_timeout_count;
}

static void maintain_session(network_manager_t *m, uint32_t now, app_motor_observation_t *motor)
{
    if (!m->stats.host_session_id) return;
    bool expired = now - m->last_target_ms > m->config->command_limit_ms;
    if (m->closing) {
        if (expired) clear_session(m);
        return;
    }
    if (!motor->network_owned || expired) {
        uint32_t reason = NETWORK_STOP_SAFETY;
        if (motor->network_loss == MOTOR_NET_LINK) reason = NETWORK_STOP_LINK;
        else if (motor->network_loss == MOTOR_NET_TIMEOUT || (motor->network_owned && expired))
            reason = NETWORK_STOP_TIMEOUT;
        else if (motor->network_loss == MOTOR_NET_RELEASE) reason = NETWORK_STOP_RELEASE;
        if (motor->network_owned) {
            revoke_motor(true);
            read_motor(motor, sizeof(*motor));
        }
        record_stop(m, reason, now, motor);
        clear_session(m);
    }
}

static uint32_t reference_age(const network_manager_t *m, uint32_t seq, uint32_t now, bool policy)
{
    for (unsigned i = 0; seq && i < NETWORK_STATE_HISTORY; ++i) {
        const network_reference_t *ref = &m->references[i];
        if (ref->seq == seq) {
            uint32_t age = policy ? ref->policy_age_ms : ref->joint_age_ms;
            uint32_t elapsed = now - ref->stamp_ms;
            if (age <= m->config->reference_limit_ms && elapsed <= m->config->reference_limit_ms - age) {
                return age + elapsed;
            }
            break;
        }
    }
    return UINT32_MAX;
}

static uint8_t accept(network_manager_t *m, const uint8_t *data, uint16_t size)
{
    mcu_udp_target_t target;
    if (!data || !mcu_udp_decode_target(data, size, &target)) return NETWORK_REJECT_FORMAT;
    if (!m->boot_id || target.header.boot_id != m->boot_id) return NETWORK_REJECT_BOOT;
    uint32_t session = target.header.session_id;
    bool acquire = m->stats.host_session_id == 0;
    if (m->closing) return NETWORK_REJECT_SESSION;
    if (acquire) {
        if (target.mode != MCU_REQ_STAND || m->session_count == NETWORK_SESSIONS_PER_BOOT)
            return NETWORK_REJECT_SESSION;
        for (unsigned i = 0; i < m->session_count; ++i) {
            if (m->used_sessions[i] == session) return NETWORK_REJECT_SESSION;
        }
    } else if (session != m->stats.host_session_id) {
        return NETWORK_REJECT_SESSION;
    } else if (!mcu_udp_newer(target.header.seq, m->stats.ack_target_seq)) {
        return NETWORK_REJECT_SEQUENCE;
    }

    usb_ecm_status_t usb = status_usb();
    if (!usb.link_up || !m->generation || usb.generation != m->generation) return NETWORK_REJECT_SESSION;

    uint32_t now = rt_tick_get();
    bool policy = target.mode == MCU_REQ_POLICY;
    uint32_t age = target.mode == MCU_REQ_STAND || policy ?
                   reference_age(m, target.state_seq_used, now, policy) : 0;
    if (age > m->config->reference_limit_ms) return NETWORK_REJECT_REFERENCE;
    static const motor_mode_t request_mode[] = { MOTOR_DISABLE, MOTOR_STAND, MOTOR_MOTION, MOTOR_CROUCH };
    app_motor_request_t request = {
        .mode = request_mode[target.mode], .reference_age_ms = age,
        .reference_ms = now, .network_generation = m->generation, .enable = acquire,
    };
    memcpy(request.q, target.q, sizeof(request.q));
    if (write_motor(&request, sizeof(request)) != (int)sizeof(request)) return NETWORK_REJECT_MOTOR;

    if (acquire) {
        m->used_sessions[m->session_count++] = session;
        m->stats.host_session_id = session;
        m->stats.network_enabled = 1;
    }
    m->stats.ack_target_seq = target.header.seq;
    m->last_target_ms = now;
    if (target.mode == MCU_REQ_DISABLE) {
        /* 退出协议接收栈后读取 STOP epoch。有链路时尝试发布一次终止 ACK。 */
        m->closing = true;
    }
    return 0;
}

void app_network_receive(const uint8_t *data, uint16_t size)
{
    network_manager_t *m = &network.manager;
    ++m->stats.udp_rx_count;
    uint8_t reason = accept(m, data, size);
    if (reason) {
        ++m->stats.target_reject_count;
        m->stats.last_reject = reason;
    } else {
        ++m->stats.target_accept_count;
    }
}

static uint32_t joint_sample_age(const app_motor_observation_t *motor, unsigned joint)
{
    return motor->state == MOTOR_ENTER_FOC ? motor->entry_position_age_ms[joint] : motor->control_age_ms[joint];
}

static bool joint_age_valid(const app_motor_observation_t *motor, unsigned joint, uint32_t elapsed)
{
    return (motor->joint_valid & (1U << joint)) && elapsed <= motor->feedback_limit_ms &&
           joint_sample_age(motor, joint) <= motor->feedback_limit_ms - elapsed &&
           isfinite(motor->q[joint]) && isfinite(motor->dq[joint]);
}

static uint16_t required_joint_mask(const app_motor_observation_t *motor)
{
#ifdef G2_SELF_TEST
    uint16_t mask = motor->bench_network_mask;
    if (mask && !(mask & (mask - 1U)) &&
        (mask & MCU_UDP_JOINT_MASK) == mask) return mask;
#else
    (void)motor;
#endif
    return MCU_UDP_JOINT_MASK;
}

static uint8_t state_mode(const app_motor_observation_t *motor, bool joints_fresh)
{
    if (motor->emergency || motor->state == MOTOR_ESTOP || motor->state == MOTOR_FAULT) return MCU_FAULT;
    if (motor->state == MOTOR_ENTER_FOC) return MCU_RISING;
    switch (motor->mode) {
    case MOTOR_STAND:
        return motor->trajectory.done && joints_fresh && !motor->stand_limit && !motor->stop_pending ?
               MCU_READY : MCU_RISING;
    case MOTOR_MOTION: return MCU_POLICY;
    case MOTOR_CROUCH: return MCU_STOPPING;
    default: return MCU_DISABLED;
    }
}

static uint32_t state_faults(const app_motor_observation_t *motor)
{
    uint32_t flags = 0, reason = motor->reason;
    if (motor->emergency || (reason & MOTOR_LIMIT_ESTOP)) flags |= 1U << 0;
    if (reason & MOTOR_LIMIT_TARGET_TIMEOUT) flags |= 1U << 1;
    if (reason & MOTOR_LIMIT_LINK) flags |= 1U << 2;
    if (reason & MOTOR_LIMIT_IMU) flags |= 1U << 3;
    if (reason & MOTOR_LIMIT_DRIVE) flags |= 1U << 4;
    if (reason & MOTOR_LIMIT_VOLTAGE) flags |= 1U << 5;
    if (reason & MOTOR_LIMIT_TEMP) flags |= 1U << 6;
    if (reason & MOTOR_LIMIT_TRAVEL) flags |= 1U << 7;
    if (motor->cycle_overrun) flags |= 1U << 8;
    return flags;
}

static network_reference_t make_state(network_t *self, const app_motor_observation_t *motor,
                                      mcu_udp_state_t *state)
{
    network_manager_t *m = &self->manager;
    app_attitude_snapshot_t imu;
    app_remote_snapshot_t remote;
    uint32_t imu_read_ms = rt_tick_get();
    read_attitude(&imu, sizeof(imu));
    uint32_t remote_read_ms = rt_tick_get();
    read_remote(&remote, sizeof(remote));
    uint32_t now = rt_tick_get();
    self->runtime.time_ms += now - self->runtime.last_tick;
    self->runtime.last_tick = now;
    state->header = (mcu_udp_header_t){m->tx_seq, m->boot_id, m->stats.host_session_id};
    state->sample_time_us = self->runtime.time_ms * UINT64_C(1000);
    state->ack_target_seq = m->stats.ack_target_seq;
    state->fault_bits = state_faults(motor);
    uint32_t joint_age = 0;
    uint32_t since_control = now - motor->control_sample_ms;
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        unsigned bit = 1U << i;
        if (joint_age_valid(motor, i, since_control)) {
            state->joint_valid_mask |= (uint16_t)bit;
            state->q[i] = motor->q[i];
            state->dq[i] = motor->dq[i];
            uint32_t age = since_control + joint_sample_age(motor, i);
            if (age > joint_age) joint_age = age;
        }
    }
    if (state->joint_valid_mask != required_joint_mask(motor)) joint_age = UINT32_MAX;
    state->mode = state_mode(motor, joint_age != UINT32_MAX);

    /* HAL 域各自先求年龄，再加独立 RT Tick 测得的快照之后的耗时。 */
    uint32_t imu_age = imu.gyro_age_ms > imu.accel_age_ms ? imu.gyro_age_ms : imu.accel_age_ms;
    uint32_t imu_delay = now - imu_read_ms;
    state->imu_valid = imu.mount_verified && imu.eskf_valid && imu.gyro_valid && imu.accel_valid &&
                       imu_delay <= MOTOR_ATTITUDE_MS && imu_age <= MOTOR_ATTITUDE_MS - imu_delay;
    for (unsigned i = 0; i < 3; ++i) {
        state->omega[i] = imu.gyro[i] - imu.bias[i];
        state->gravity[i] = imu.gravity_body[i];
        state->imu_valid &= isfinite(state->omega[i]) && isfinite(state->gravity[i]);
    }
    uint32_t policy_age = UINT32_MAX;
    if (state->imu_valid &&
        state->joint_valid_mask == MCU_UDP_JOINT_MASK &&
        joint_age != UINT32_MAX) {
        imu_age += imu_delay;
        policy_age = imu_age > joint_age ? imu_age : joint_age;
    }
    state->max_sensor_age_us = policy_age != UINT32_MAX ? policy_age * 1000U : UINT32_MAX;
    uint32_t remote_delay = now - remote_read_ms;
    if (remote.valid && remote.verified && remote_delay <= MOTOR_REMOTE_MS &&
        remote.age_ms <= MOTOR_REMOTE_MS - remote_delay) {
        state->remote_mode = remote.mode;
        state->vx_ref = remote.vx_ref;
    }
#ifdef G2_SELF_TEST
    if (required_joint_mask(motor) != MCU_UDP_JOINT_MASK)
        policy_age = joint_age;
#endif
    return (network_reference_t){m->tx_seq, now, joint_age, policy_age};
}

static void publish(network_t *self)
{
    rt_enter_critical();
    self->manager.published = self->manager.stats;
    rt_exit_critical();
}

static void step(network_t *self)
{
    network_manager_t *m = &self->manager;
    uint32_t now = rt_tick_get();
    self->runtime.time_ms += now - self->runtime.last_tick;
    self->runtime.last_tick = now;
    if (!m->boot_id) m->boot_id = read_nonce();
    poll_usb();
    usb_ecm_status_t usb = status_usb();
    uint32_t generation = usb.link_up ? usb.generation : 0;
    app_motor_observation_t motor;
    read_motor(&motor, sizeof(motor));
    now = rt_tick_get();
    if (m->generation != generation) {
        if (m->stats.host_session_id) {
            if (!m->closing) record_stop(m, NETWORK_STOP_LINK, usb.last_loss_ms, &motor);
            else if (m->stats.network_enabled) record_stop(m, NETWORK_STOP_RELEASE, m->last_target_ms, &motor);
            clear_session(m);
        }
        memset(m->references, 0, sizeof(m->references));
        m->generation = generation;
    }
    bool joints_fresh = true;
    if (motor.mode == MOTOR_STAND) {
        uint16_t mask = required_joint_mask(&motor);
        for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
            if (mask & (1U << i))
                joints_fresh &= joint_age_valid(&motor, i, now - motor.control_sample_ms);
        }
    }
    m->stats.mcu_mode = state_mode(&motor, joints_fresh);
    maintain_session(m, now, &motor);
    poll_ip(generation);
    if (m->closing && m->stats.network_enabled) {
        read_motor(&motor, sizeof(motor));
        record_stop(m, NETWORK_STOP_RELEASE, m->last_target_ms, &motor);
    }
    /* 收包可能已更新邮箱，STATE 取之后发布的实际业务状态与当前会话。 */
    if (app_periodic_due(rt_tick_get(), &self->runtime.deadline, m->config->state_period_ms) && generation && m->boot_id) {
        read_motor(&motor, sizeof(motor));
        m->tx_seq = mcu_udp_next(m->tx_seq);
        mcu_udp_state_t state = {0};
        network_reference_t ref = make_state(self, &motor, &state);
        m->stats.mcu_mode = state.mode;
        uint8_t data[MCU_UDP_STATE_SIZE];
        mcu_udp_encode_state(data, &state);
        if (send_state(data)) {
            ++m->stats.udp_tx_count;
            m->references[m->reference_cursor] = ref;
            m->reference_cursor = (m->reference_cursor + 1) % NETWORK_STATE_HISTORY;
            if (m->closing && (state.mode == MCU_DISABLED || state.mode == MCU_FAULT)) clear_session(m);
        } else {
            ++m->stats.udp_tx_drop;
        }
    }
    m->stats.last_target_age_ms = m->stats.host_session_id ? rt_tick_get() - m->last_target_ms : UINT32_MAX;
    m->stats.boot_id = m->boot_id;
    m->stats.boot_source = USB_BOOT_SOURCE_RNG;
    m->stats.boot_status = usb.boot_status;
    m->stats.boot_error = usb.boot_error;
    m->stats.boot_restarts = usb.boot_restarts;
    m->stats.usb_generation = usb.generation;
    m->stats.usb_connected = usb.connected;
    m->stats.usb_configured = usb.configured;
    m->stats.link_up = usb.link_up;
    m->stats.usb_disconnect_count = usb.disconnects;
    m->stats.usb_last_loss = usb.last_loss;
    m->stats.usb_last_loss_ms = usb.last_loss_ms;
    publish(self);
}

void app_network_thread(void *argument)
{
    (void)argument;
    if (!start_transport()) {
        network.manager.stats.startup_failed = 1;
        publish(&network);
        return;
    }
    network.runtime.last_tick = rt_tick_get();
    network.runtime.time_ms = network.runtime.last_tick;
    network.runtime.deadline = network.runtime.last_tick;
    for (;;) {
        step(&network);
        /* 每次最多消费 TinyUSB 四个事件和一帧 Ethernet。 */
        rt_thread_delay(1);
    }
}
