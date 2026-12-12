#include "app_motor.h"

#include "app_periodic.h"
#include "pd.h"
#ifdef G2_SELF_TEST
#include "g2_test.h"
#endif

#include <errno.h>
#include <math.h>
#include <rthw.h>
#include <string.h>

enum { BUS_WAKE = 1, NO_JOINT = UINT8_MAX };
_Static_assert(RT_TICK_PER_SECOND == 1000U, "Motor safety ages use milliseconds");

/* 减速比按 N6014B-12.6，接线和行程保留待校准。 */
#define UNVERIFIED_JOINT { .bus = MOTOR_UNMAPPED, .id = MOTOR_UNMAPPED, .ratio = 38.0f / 3.0f }
static const motor_profile_t motor_config = {
    .rs485_verified = true,
    .control_verified = true,
    .bench_only = true,
    .bench_joint = FR_ROLL,
    .stable_ms = 500,
    .fold_timeout_ms = 5000,
    .crouch_ms = 2000,
    .fold_speed = 0.05f,
    .fold_motion = 0.02f,
    .driver_max_c = 50.0f,
    .winding_max_c = 50.0f,
    .voltage_min = 24.0f,
    .voltage_max = 26.0f,
    /* 候选轨迹时序仅作为离线设计初值。主动输出仍依赖实机标定配置。 */
    .stand_ms = 2000, .settle_ms = 100, .travel_grace_ms = 1000,
    .foc_enter_ms = 40, /* 十二轴候选窗口，待实机测量。 */
    .feedback_age_ms = 6, /* 诊断暂用反馈时效，包含仅 STOP 固件。 */
    .joint = {
        [FR_ROLL] = {
            .bus = 1,
            .id = 0,
            .sign = 1,
            .ratio = 38.0f / 3.0f,
            .fold_q = 0.0f,
            .kp = 50.0f,
            .kd = 0.35f,
            .torque_limit = 5.0f,
            .speed_limit = 5.0f,
            .target_rate = 2.0f,
            .angle = {
                .soft_min = -100.0f,
                .soft_max =  100.0f,
                .hard_min = -105.0f,
                .hard_max =  105.0f,
            },
        }, [FR_HIP] = UNVERIFIED_JOINT, [FR_KNEE_MOTOR] = UNVERIFIED_JOINT,
        [RR_ROLL] = UNVERIFIED_JOINT, [RR_HIP] = UNVERIFIED_JOINT, [RR_KNEE_MOTOR] = UNVERIFIED_JOINT,
        [RL_ROLL] = UNVERIFIED_JOINT, [RL_HIP] = UNVERIFIED_JOINT, [RL_KNEE_MOTOR] = UNVERIFIED_JOINT,
        [FL_ROLL] = UNVERIFIED_JOINT, [FL_HIP] = UNVERIFIED_JOINT, [FL_KNEE_MOTOR] = UNVERIFIED_JOINT,
    },
};

#define ARRAY_BYTES (MOTOR_COUNT * sizeof(float))

static bool valid_range(motor_range_t a)
{
    return isfinite(a.hard_min) && isfinite(a.hard_max) &&
           a.hard_min < a.soft_min && a.soft_min < a.soft_max && a.soft_max < a.hard_max;
}

static bool soft_inside(float q, motor_range_t a)
{
    return q >= a.soft_min && q <= a.soft_max;
}

static bool hard_inside(float q, motor_range_t a)
{
    return q >= a.hard_min && q <= a.hard_max;
}

static bool positive(float x)
{
    return isfinite(x) && x > 0.0f;
}

static bool active(const motor_policy_t *p, unsigned joint)
{
    return (p->active_mask & (1U << joint)) != 0U;
}

static float combination(const motor_coupling_t *c, const float *q, unsigned leg)
{
    return c->hip_weight * q[3U * leg + 1U] + c->knee_weight * q[3U * leg + 2U];
}

static uint16_t motor_torque_bound(float torque_limit, float ratio)
{
    double scaled = (double)torque_limit * IM6014_TORQUE_COUNTS_PER_NM;
    double bound = scaled / (double)ratio;
    if (!(bound > 0.0)) {
        return 0;
    }
    uint16_t counts = bound >= 32768.0 ? 32768U : (uint16_t)bound;
    return (double)counts * ratio > scaled ? counts - 1U : counts;
}

static void motor_policy_init(motor_policy_t *p, const motor_profile_t *profile)
{
    memset(p, 0, sizeof(*p));
    p->profile = profile;
    p->output.state = MOTOR_INHIBITED;
    uint16_t ids[MOTOR_BUSES] = {0};
    unsigned counts[MOTOR_BUSES] = {0};
    bool valid = profile->control_verified;
    float fold[MOTOR_COUNT];
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        p->output.feedback_age_ms[i] = UINT32_MAX;
        const motor_joint_config_t *j = &profile->joint[i];
        if (j->bus == MOTOR_UNMAPPED && j->id == MOTOR_UNMAPPED) {
            continue;
        }
        if (j->bus >= MOTOR_BUSES || j->id > IM6014_MAX_ID || (ids[j->bus] & (1U << j->id))) {
            return;
        }
        ids[j->bus] |= (uint16_t)(1U << j->id);
        ++counts[j->bus];
        p->active_mask |= (uint16_t)(1U << i);
        if (positive(j->torque_limit) && positive(j->ratio)) {
            p->torque_counts[i] = motor_torque_bound(j->torque_limit, j->ratio);
        }
        fold[i] = j->fold_q;
        valid = valid && (j->sign == -1 || j->sign == 1) &&
                positive(j->ratio) && positive(j->kp) && isfinite(j->kd) && j->kd >= 0.0f &&
                positive(j->target_rate) && j->target_rate <= j->speed_limit &&
                positive(j->speed_limit) && positive(j->torque_limit) &&
                j->torque_limit / j->ratio <= 32767.0f / 2560.0f &&
                valid_range(j->angle) && soft_inside(j->fold_q, j->angle);
    }
    p->mapped = profile->rs485_verified && (counts[0] + counts[1] != 0U);
    if (!p->mapped || !valid) {
        return;
    }
    if (profile->bench_only) {
#ifdef G2_SELF_TEST
        if (profile->bench_joint >= MOTOR_COUNT || counts[0] + counts[1] != 1U ||
            !active(p, profile->bench_joint)) {
            return;
        }
        const motor_joint_config_t *bench = &profile->joint[profile->bench_joint];
        if (bench->torque_limit > 10.0f || bench->speed_limit > 5.0f ||
            bench->fold_q - bench->angle.soft_min > 100.0f ||
            bench->angle.soft_max - bench->fold_q > 100.0f ||
            bench->fold_q - bench->angle.hard_min > 105.0f ||
            bench->angle.hard_max - bench->fold_q > 105.0f) {
            return;
        }
#else
        return;
#endif
    } else {
        if (counts[0] + counts[1] != MOTOR_COUNT || counts[0] == 0U || counts[1] == 0U) {
            return;
        }
        for (unsigned i = 0; i < MOTOR_LEGS; ++i) {
            const motor_coupling_t *c = &profile->leg[i];
            if (!isfinite(c->hip_weight) || !positive(fabsf(c->knee_weight)) ||
                !valid_range(c->interval) || !soft_inside(combination(c, fold, i), c->interval)) {
                return;
            }
        }
    }
    p->verified = profile->feedback_age_ms >= MOTOR_PERIOD_MS &&
                  profile->feedback_age_ms < MOTOR_COMMAND_MS &&
                  profile->stable_ms > profile->feedback_age_ms &&
                  profile->fold_timeout_ms > profile->stable_ms &&
                  profile->crouch_ms >= MOTOR_PERIOD_MS &&
                  profile->foc_enter_ms >= MOTOR_PERIOD_MS &&
                  positive(profile->fold_speed) && positive(profile->fold_motion) &&
                  positive(profile->driver_max_c) && positive(profile->winding_max_c) &&
                  positive(profile->voltage_min) && positive(profile->voltage_max) &&
                  profile->voltage_min < profile->voltage_max;
}

static void motor_feedback_update(motor_feedback_t *state, const im6014_feedback_t *value,
                           uint32_t tick, motor_wire_mode_t request, const motor_profile_t *cfg, unsigned joint)
{
    state->decoded = value != NULL;
    state->mode_matches = false;
    state->valid = false;
    state->position_usable = false;
    state->entry_reply = false;
    if (value == NULL) {
        return;
    }
    state->received = true;
    state->rx_ms = tick;
    state->value = *value;
    state->mode_matches = value->mode == (request == MOTOR_WIRE_STOP ? IM6014_STOP : IM6014_FOC);
    const uint32_t encoder_fault = (1U << 10) | (1U << 11) | (1U << 12) | (1U << 14) | (1U << 21);
    if ((value->fault & encoder_fault) != 0U) {
        ++state->reference_events;
    }
    bool healthy = !value->watchdog && value->fault == 0U &&
                   isfinite(value->position) && isfinite(value->velocity) &&
                   value->driver_c >= -100 && (value->warning & ~1U) == 0U;
    state->valid = state->mode_matches && healthy;
    if (!healthy || (!state->mode_matches &&
                    !(request == MOTOR_WIRE_ENTER_FOC && value->mode == IM6014_STOP))) {
        return;
    }
    const motor_joint_config_t *j = &cfg->joint[joint];
    if (state->position_received) {
        uint32_t interval = tick - state->position_ms;
        bool jump = cfg->control_verified && interval <= cfg->feedback_age_ms &&
                    fabsf(state->last_position - value->position) / j->ratio >
                    cfg->fold_motion + j->speed_limit * ((interval + 1U) * 0.001f);
        if (interval > cfg->feedback_age_ms || jump) {
            ++state->reference_events;
        }
    }
    state->position_ms = tick;
    state->last_position = value->position;
    state->position_received = true;
    state->position_usable = true;
    if (state->valid) {
        state->control_ms = tick;
        state->control_received = true;
        state->entry_reply = request == MOTOR_WIRE_ENTER_FOC;
    }
}

static bool motor_target_valid(motor_mode_t mode, const float *q, uint32_t reference_age_ms)
{
    if (mode == MOTOR_DISABLE || mode == MOTOR_CROUCH) {
        return true;
    }
    if ((mode != MOTOR_STAND && mode != MOTOR_MOTION) || q == NULL ||
        reference_age_ms > MOTOR_REFERENCE_MS) {
        return false;
    }
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        if (!isfinite(q[i])) {
            return false;
        }
    }
    return true;
}

static void stop(motor_output_t *out, motor_state_t state, uint32_t reason)
{
    out->state = state;
    out->foc_waiting = out->foc_confirmed = 0;
    out->mode = MOTOR_DISABLE;
    out->crouch_needs_attitude = false;
    out->reason = reason;
    out->clipped_mask = 0;
    out->limited_mask = 0;
    out->trajectory = (motor_trajectory_snapshot_t){0};
    memset(out->target, 0, ARRAY_BYTES);
    memset(out->requested_tau, 0, ARRAY_BYTES);
    memset(out->rotor_tau, 0, ARRAY_BYTES);
}

static float clamp(float value, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, value));
}

static uint32_t feedback_check(motor_policy_t *p, const motor_feedback_t *f, uint32_t now)
{
    const motor_profile_t *cfg = p->profile;
    motor_output_t *out = &p->output;
    uint32_t reason = 0;
    bool reference_lost = false;
    out->feedback_mask = 0;
    out->joint_mask = 0;
    bool entering = out->state == MOTOR_ENTER_FOC;
    if (entering) out->foc_confirmed = 0;
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        /* 反馈与发布的关节角使用同一控制拍，含进入 FOC 的首拍。 */
        out->entry_position_age_ms[i] = f[i].position_received ? now - f[i].position_ms : UINT32_MAX;
        if (!active(p, i)) {
            continue;
        }
        const motor_joint_config_t *j = &cfg->joint[i];
        const im6014_feedback_t *v = &f[i].value;
        if (p->reference_events[i] != f[i].reference_events) {
            p->reference_events[i] = f[i].reference_events;
            reference_lost = true;
            reason |= MOTOR_LIMIT_DRIVE;
        }
        reference_lost |= out->calibrated && out->entry_position_age_ms[i] > cfg->feedback_age_ms;
        out->feedback_age_ms[i] = f[i].control_received ? now - f[i].control_ms : UINT32_MAX;
        uint32_t age = entering ? out->entry_position_age_ms[i] : out->feedback_age_ms[i];
        if (f[i].decoded && (v->fault || v->watchdog || v->driver_c < -100 || (v->warning & ~1U))) {
            reason |= MOTOR_LIMIT_DRIVE;
            continue;
        }
        if (!(entering ? f[i].position_usable : f[i].valid) || age > cfg->feedback_age_ms) {
            reason |= MOTOR_LIMIT_LINK;
            continue;
        }
        if (f[i].valid) out->feedback_mask |= (uint16_t)(1U << i);
        if (entering && f[i].entry_reply) out->foc_confirmed |= (uint16_t)(1U << i);
        if ((float)v->driver_c > cfg->driver_max_c || (float)v->winding_c > cfg->winding_max_c) {
            reason |= MOTOR_LIMIT_TEMP;
        }
        if (v->voltage < cfg->voltage_min || v->voltage > cfg->voltage_max || (v->warning & 1U)) {
            reason |= MOTOR_LIMIT_VOLTAGE;
        }
        out->dq[i] = j->sign * v->velocity / j->ratio;
        out->torque[i] = j->sign * v->torque * j->ratio;
        if (fabsf(out->dq[i]) > j->speed_limit) {
            reason |= MOTOR_LIMIT_SPEED;
        }
        if (out->calibrated) {
            out->q[i] = j->sign * (v->position - p->zero[i]) / j->ratio + j->fold_q;
            out->joint_mask |= (uint16_t)(1U << i);
            if (!hard_inside(out->q[i], j->angle)) {
                reason |= MOTOR_LIMIT_TRAVEL;
            }
        }
    }
    if (reference_lost) {
        out->calibrated = false;
        out->joint_mask = 0;
    }
    if (entering) out->foc_waiting = p->active_mask & (uint16_t)~out->foc_confirmed;
    if (!cfg->bench_only && out->calibrated && out->joint_mask == p->active_mask) {
        for (unsigned leg = 0; leg < MOTOR_LEGS; ++leg) {
            if (!hard_inside(combination(&cfg->leg[leg], out->q, leg), cfg->leg[leg].interval)) {
                reason |= MOTOR_LIMIT_TRAVEL;
            }
        }
    }
    return reason;
}

static bool calibrate(motor_policy_t *p, const motor_feedback_t *f, uint32_t now)
{
    const motor_profile_t *cfg = p->profile;
    bool stable = true;
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        if (!active(p, i)) {
            continue;
        }
        const motor_joint_config_t *j = &cfg->joint[i];
        if (!f[i].received || !f[i].position_usable || f[i].value.mode != IM6014_STOP ||
            fabsf(f[i].value.velocity) / j->ratio > cfg->fold_speed ||
            (p->calibration_tracking &&
             fabsf(f[i].value.position - p->fold_start[i]) / j->ratio > cfg->fold_motion)) {
            stable = false;
        }
    }
    if (!stable || !p->calibration_tracking) {
        p->stable_since = now;
        for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
            p->fold_start[i] = f[i].value.position;
        }
        p->calibration_tracking = stable;
        return false;
    }
    if (now - p->stable_since < cfg->stable_ms) {
        return false;
    }
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        p->zero[i] = f[i].value.position;
        p->output.q[i] = cfg->joint[i].fold_q;
    }
    return true;
}

/* 按已标定的凸包裁剪从上一指令姿态出发的线段。 */
static float allowed_step(float from, float to, float lo, float hi)
{
    if (to < lo && to < from) {
        return (lo - from) / (to - from);
    }
    if (to > hi && to > from) {
        return (hi - from) / (to - from);
    }
    return 1.0f;
}

/* 相同五次边界基函数用于起立和趴下。终点速度、加速度为零。
 * 运动中切换携带实际限速参考的速度，初始加速度指定为零。 */
static void start_trajectory(motor_policy_t *p, motor_mode_t kind, uint32_t now, const float *goal)
{
    motor_trajectory_snapshot_t *t = &p->output.trajectory;
    memcpy(p->trajectory.start, p->output.target, ARRAY_BYTES);
    bool continuous = p->trajectory.have_reference &&
                      now - p->trajectory.reference_ms <= p->profile->feedback_age_ms;
    if (continuous) memcpy(p->trajectory.start_velocity, t->velocity, ARRAY_BYTES);
    else memset(p->trajectory.start_velocity, 0, ARRAY_BYTES);
    t->kind = kind;
    /* 已生效的上一拍就是运动切换起点。本拍继续推进其速度边界。 */
    t->start_ms = continuous ? p->trajectory.reference_ms : now;
    t->duration_ms = kind == MOTOR_STAND ? p->profile->stand_ms : p->profile->crouch_ms;
    t->done = 0;
    p->trajectory.settling = false;
    p->trajectory.reached_once = false;
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        t->goal[i] = goal ? goal[i] : p->profile->joint[i].fold_q;
    }
}

static void update_arrival(motor_policy_t *p, uint32_t now, uint32_t interval)
{
    motor_output_t *out = &p->output;
    motor_trajectory_snapshot_t *t = &out->trajectory;
    const motor_profile_t *cfg = p->profile;
    t->arrived = 0;
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        uint16_t bit = (uint16_t)(1U << i);
        if ((out->joint_mask & bit) && fabsf(out->target[i] - t->goal[i]) <= 1e-6f &&
            fabsf(out->q[i] - t->goal[i]) <= cfg->fold_motion &&
            fabsf(out->dq[i]) <= cfg->fold_speed) {
            t->arrived |= bit;
        }
    }
    bool at_goal = t->progress == 1.0f && t->arrived == p->active_mask;
    if (at_goal && (!p->trajectory.settling || interval > cfg->feedback_age_ms)) {
        p->trajectory.settled_since = now;
    }
    p->trajectory.settling = at_goal;
    t->settled_ms = at_goal ? now - p->trajectory.settled_since : 0;
    t->done = at_goal && t->settled_ms >= cfg->settle_ms;
    p->trajectory.reached_once |= t->done != 0;
    if (t->done && out->state == MOTOR_CROUCHING) {
        out->state = MOTOR_HOLD_FOLD;
    }
    uint32_t elapsed = now - t->start_ms;
    uint32_t grace = cfg->travel_grace_ms ? cfg->travel_grace_ms : cfg->fold_timeout_ms;
    if (!p->trajectory.reached_once && elapsed > t->duration_ms && elapsed - t->duration_ms > grace) {
        p->healthy = false;
        p->stable = false;
        stop(out, MOTOR_FAULT, MOTOR_LIMIT_TRAJECTORY);
    }
}

static void calculate_output(motor_policy_t *p, uint32_t now)
{
    const motor_profile_t *cfg = p->profile;
    motor_output_t *out = &p->output;
    float desired[MOTOR_COUNT], next[MOTOR_COUNT];
    float scale = 1.0f;
    motor_trajectory_snapshot_t *t = &out->trajectory;
    float blend = 1.0f, velocity_weight = 0.0f;
    if (t->kind) {
        float x = fminf(1.0f, (float)(now - t->start_ms) / (float)t->duration_ms);
        float remaining = 1.0f - x;
        t->progress = x;
        blend = x * x * x * (10.0f + x * (-15.0f + x * 6.0f));
        velocity_weight = x * remaining * remaining * remaining * (1.0f + 3.0f * x)
                          * ((float)t->duration_ms / 1000.0f);
    }
    out->clipped_mask = 0;
    out->limited_mask = 0;
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        if (!active(p, i)) {
            desired[i] = next[i] = 0.0f;
            continue;
        }
        const motor_joint_config_t *j = &cfg->joint[i];
        float q = p->desired[i];
        if (t->kind) {
            q = t->progress == 1.0f ? t->goal[i] :
                p->trajectory.start[i] + (t->goal[i] - p->trajectory.start[i]) * blend +
                p->trajectory.start_velocity[i] * velocity_weight;
        }
        t->interpolated[i] = q;
        desired[i] = clamp(q, j->angle.soft_min, j->angle.soft_max);
        if (desired[i] != q) {
            out->clipped_mask |= (uint16_t)(1U << i);
        }
    }

    /* 共用步长比例，保持多轴轨迹同步。 */
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        if (!active(p, i)) {
            continue;
        }
        float delta = fabsf(desired[i] - out->target[i]);
        float limit = cfg->joint[i].target_rate * (MOTOR_PERIOD_MS / 1000.0f);
        if (delta > limit) {
            scale = fminf(scale, limit / delta);
        }
    }
    for (unsigned leg = 0; !cfg->bench_only && leg < MOTOR_LEGS; ++leg) {
        const motor_coupling_t *c = &cfg->leg[leg];
        float fraction = allowed_step(combination(c, out->target, leg), combination(c, desired, leg),
                                      c->interval.soft_min, c->interval.soft_max);
        if (fraction < 1.0f) {
            out->clipped_mask |= (uint16_t)(6U << (3U * leg));
        }
        scale = fminf(scale, fmaxf(0.0f, fraction));
    }
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        if (!active(p, i)) {
            continue;
        }
        const motor_joint_config_t *j = &cfg->joint[i];
        next[i] = out->target[i] + (desired[i] - out->target[i]) * scale;
        float torque = pd_torque(j->kp, j->kd, next[i] - out->q[i], -out->dq[i], 0.0f);
        if (!isfinite(torque)) {
            stop(out, MOTOR_FAULT, MOTOR_LIMIT_PROFILE);
            return;
        }
        float limited = clamp(torque, -j->torque_limit, j->torque_limit);
        if (limited != torque) {
            out->limited_mask |= (uint16_t)(1U << i);
        }
        out->requested_tau[i] = torque;
        out->rotor_tau[i] = j->sign * limited / j->ratio;
    }
    uint32_t elapsed = p->trajectory.have_reference ? now - p->trajectory.reference_ms : 0;
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        t->velocity[i] = elapsed ? (next[i] - out->target[i]) * (1000.0f / (float)elapsed) : 0.0f;
    }
    p->trajectory.reference_ms = now;
    p->trajectory.have_reference = true;
    memcpy(out->target, next, sizeof(next));
    if (t->kind) {
        update_arrival(p, now, elapsed);
    }
}

static bool pose_within_soft_limits(const motor_policy_t *p)
{
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        if (active(p, i) && !soft_inside(p->output.q[i], p->profile->joint[i].angle)) {
            return false;
        }
    }
    for (unsigned leg = 0; !p->profile->bench_only && leg < MOTOR_LEGS; ++leg) {
        const motor_coupling_t *c = &p->profile->leg[leg];
        if (!soft_inside(combination(c, p->output.q, leg), c->interval)) {
            return false;
        }
    }
    return true;
}

static bool drives_stopped(const motor_policy_t *p, const motor_feedback_t *feedback)
{
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        if (active(p, i) && feedback[i].value.mode != IM6014_STOP) {
            return false;
        }
    }
    return true;
}

static void motor_policy_step(motor_policy_t *p, const motor_feedback_t feedback[MOTOR_COUNT], uint32_t now,
                       const motor_target_t *target, bool fold_request, bool emergency)
{
    motor_output_t *out = &p->output;
    out->sample_ms = now;
    const motor_profile_t *cfg = p->profile;
    uint32_t reason = p->verified ? feedback_check(p, feedback, now) : MOTOR_LIMIT_PROFILE;
    if (out->calibration_count && !out->calibrated && !reason) reason = MOTOR_LIMIT_FOLD;
    if (out->state == MOTOR_ENTER_FOC) {
        out->foc_elapsed = now - out->foc_since;
        if (out->foc_elapsed >= cfg->foc_enter_ms) reason |= MOTOR_LIMIT_FOC_TIMEOUT;
    }
    if (emergency || reason || (target != NULL && target->mode == MOTOR_DISABLE)) {
        bool was_folding = p->folding;
        if (emergency || reason) {
            p->healthy = false;
            p->stable = false;
        }
        p->folding = false;
        p->calibration_tracking = false;
        if (emergency) {
            stop(out, MOTOR_ESTOP, MOTOR_LIMIT_ESTOP);
        } else if (!p->verified) {
            stop(out, MOTOR_INHIBITED, reason);
        } else if (reason && (out->mode != MOTOR_DISABLE || out->state == MOTOR_FAULT ||
                             (reason & ~MOTOR_LIMIT_LINK) != 0U || was_folding)) {
            stop(out, MOTOR_FAULT, reason);
        } else {
            stop(out, reason ? MOTOR_WAIT_FEEDBACK : (out->calibrated ? MOTOR_READY : MOTOR_WAIT_FOLD), reason);
        }
        return;
    }

    if (!p->healthy) {
        p->healthy = true;
        p->healthy_since = now;
    }
    p->stable = now - p->healthy_since >= cfg->stable_ms;

    if (!out->calibrated) {
        /* 已核准整机在开机折叠姿态下校零。只在首次成功之前打开窗口。 */
        if (!p->folding && (!cfg->bench_only || fold_request)) {
            p->fold_since = now;
            p->folding = true;
            p->calibration_tracking = false;
        }
        if (!p->folding) {
            stop(out, MOTOR_WAIT_FOLD, out->reason & MOTOR_LIMIT_FOLD);
        } else if (now - p->fold_since >= cfg->fold_timeout_ms) {
            p->folding = false;
            p->calibration_tracking = false;
            stop(out, MOTOR_WAIT_FOLD, MOTOR_LIMIT_FOLD);
        } else if (calibrate(p, feedback, now)) {
            p->folding = false;
            out->calibrated = true;
            out->calibration_count = 1;
            out->calibration_ms = now;
            stop(out, MOTOR_READY, 0);
        } else {
            stop(out, MOTOR_CALIBRATING, 0);
        }
        return;
    }

    if ((out->mode == MOTOR_STAND || out->mode == MOTOR_MOTION) &&
        now - p->command_ms > MOTOR_COMMAND_MS) {
        stop(out, MOTOR_FAULT, MOTOR_LIMIT_TARGET_TIMEOUT);
        return;
    }
    bool fresh_target = target && now - target->accepted_ms <= MOTOR_COMMAND_MS;
    if (out->state == MOTOR_ENTER_FOC) {
        if (fresh_target && target->mode == out->mode) p->command_ms = target->accepted_ms;
        if (out->foc_waiting != 0) return;
        if (!pose_within_soft_limits(p)) {
            stop(out, MOTOR_FAULT, MOTOR_LIMIT_TRAVEL);
            return;
        }

        /* 以最后一份一致且全轴已确认的反馈建立主动控制参考。 */
        memcpy(out->target, out->q, ARRAY_BYTES);
        p->trajectory.have_reference = false;
        out->state = MOTOR_ACTIVE;
        if (out->mode == MOTOR_STAND && p->network_entry) {
            start_trajectory(p, MOTOR_STAND, now, p->desired);
        }
        calculate_output(p, now);
        return;
    }

    if (fresh_target) {
        if (out->mode == MOTOR_DISABLE && target->enable && p->stable &&
            drives_stopped(p, feedback) && pose_within_soft_limits(p) &&
            (target->mode == MOTOR_STAND || target->mode == MOTOR_MOTION)) {
            out->mode = target->mode;
            out->state = MOTOR_ENTER_FOC;
            out->reason = 0;
            out->foc_since = now;
            out->foc_elapsed = 0;
            out->foc_confirmed = 0;
            out->foc_waiting = p->active_mask;
            p->command_ms = target->accepted_ms;
            p->network_entry = target->network;
            memcpy(p->desired, target->q, ARRAY_BYTES);
            memcpy(out->trajectory.goal, target->q, ARRAY_BYTES);
            return;
        }
        if (out->mode != MOTOR_DISABLE) {
            if (target->mode == MOTOR_CROUCH && out->mode != MOTOR_CROUCH) {
                /* 运动发起的下蹲及其保持阶段沿用运动姿态许可。 */
                out->crouch_needs_attitude = out->mode == MOTOR_MOTION;
                start_trajectory(p, MOTOR_CROUCH, now, NULL);
                out->state = MOTOR_CROUCHING;
            }
            if (target->mode != MOTOR_CROUCH) {
                out->crouch_needs_attitude = false;
                if (out->mode != target->mode) {
                    out->trajectory.kind = 0;
                    out->trajectory.done = 0;
                }
                memcpy(p->desired, target->q, ARRAY_BYTES);
                p->command_ms = target->accepted_ms;
                out->state = MOTOR_ACTIVE;
            }
            out->mode = target->mode;
            out->reason = 0;
        }
    }
    if (out->mode != MOTOR_DISABLE) {
        calculate_output(p, now);
    } else if (out->state != MOTOR_FAULT || p->stable) {
        stop(out, MOTOR_READY, 0);
    }
}

static bool motor_local_attitude_expired(const motor_local_t *l, uint32_t now)
{
    return !l->attitude_valid || now - l->attitude_ms > MOTOR_ATTITUDE_MS;
}

static uint32_t motor_local_limit(const motor_local_t *l, motor_mode_t mode, bool bench,
                           bool needs_attitude, uint32_t now)
{
    if (mode == MOTOR_DISABLE) return 0;
    if (l->remote_estop) return MOTOR_LIMIT_ESTOP;
    if (bench) return 0;
    if (!l->remote_valid || now - l->remote_ms > MOTOR_REMOTE_MS ||
        (mode == MOTOR_CROUCH ? l->remote_mode != 0 : l->remote_mode != (unsigned)mode)) {
        return MOTOR_LIMIT_REMOTE;
    }
    if (needs_attitude && motor_local_attitude_expired(l, now)) {
        return MOTOR_LIMIT_IMU;
    }
    return 0;
}

static int motor_read(motor_t *self, void *buf, size_t size);
static int motor_write(motor_t *self, const void *buf, size_t size);
static const motor_ops_t motor_ops = { .read = motor_read, .write = motor_write };
static motor_t motor;

static motor_begin_fn lower_begin;
static motor_take_fn lower_take;
static motor_cancel_fn lower_cancel;
static motor_status_fn lower_status;
static uint32_t (*lower_clock_ms)(void);
static uint32_t (*lower_cycles)(void);
static float (*lower_cycles_to_us)(uint32_t);

void app_motor_bus_notify(void)
{
    rt_event_send(&motor.runtime.bus_event, BUS_WAKE);
}

static bool emergency_active(const motor_t *self)
{
    return self->runtime.emergency_input || self->manager.local.remote_estop;
}

static bool needs_attitude(const motor_t *self, motor_mode_t mode)
{
    return mode == MOTOR_MOTION ||
           (mode == MOTOR_CROUCH &&
            (self->manager.published.mode == MOTOR_MOTION || self->manager.published.crouch_needs_attitude));
}

/* 所有 STOP 入口都在同一中断保护区作废一次性网络启动许可。 */
static uint32_t advance_stop_epoch(motor_t *self)
{
    self->manager.pending_network_start = false;
    self->manager.foc_seen = 0;
    return ++self->runtime.stop_epoch;
}

/* 调用者屏蔽中断，使姿态撤销与最终 DMA 提交互斥。 */
static bool stop_for_attitude(uint32_t now)
{
    if (motor.manager.policy.profile->bench_only || motor.runtime.stop_epoch != motor.runtime.published_stop || !motor_local_attitude_expired(&motor.manager.local, now) ||
        !(needs_attitude(&motor, motor.manager.published.mode) || (motor.manager.pending_target && needs_attitude(&motor, motor.manager.requested.mode)))) {
        return false;
    }
    advance_stop_epoch(&motor);
    return true;
}

/* 在与最终 DMA 提交相同的中断保护区内撤销，只影响网络持有的输出。 */
static bool revoke_network(motor_t *self, uint32_t reason)
{
    if (!self->manager.network_owned) return false;
    self->manager.network_owned = false;
    self->manager.network_loss = reason;
    self->manager.pending_target = false;
    self->manager.network_stop_epoch = advance_stop_epoch(self);
    return true;
}

static bool expire_network(motor_t *self, uint32_t now)
{
    return now - self->manager.network_last_ms > MOTOR_COMMAND_MS &&
           revoke_network(self, MOTOR_NET_TIMEOUT);
}

void app_motor_network_link(uint32_t generation)
{
    rt_base_t level = rt_hw_interrupt_disable();
    bool stopped = generation != motor.manager.network_generation &&
                   revoke_network(&motor, MOTOR_NET_LINK);
    motor.manager.network_generation = generation;
    rt_hw_interrupt_enable(level);
    if (stopped) app_motor_bus_notify();
}

void app_motor_network_revoke(bool timeout)
{
    rt_base_t level = rt_hw_interrupt_disable();
    bool stopped = revoke_network(&motor, timeout ? MOTOR_NET_TIMEOUT : MOTOR_NET_RELEASE);
    rt_hw_interrupt_enable(level);
    if (stopped) app_motor_bus_notify();
}

static uint32_t local_limit(const motor_t *self, motor_mode_t mode, uint32_t now)
{
    const motor_manager_t *m = &self->manager;
    uint32_t limit = motor_local_limit(&m->local, mode, m->policy.profile->bench_only,
                                       needs_attitude(self, mode), now);
    /* 只承接已经到位的网络 Stand。等待新鲜 Mode 2，保持原命令超时。 */
    if (limit == MOTOR_LIMIT_REMOTE && mode == MOTOR_STAND && m->network_owned &&
        m->published.mode == MOTOR_STAND && m->published.trajectory.done &&
        m->local.remote_mode == MOTOR_MOTION && m->local.remote_valid &&
        now - m->local.remote_ms <= MOTOR_REMOTE_MS &&
        now - m->policy_switch_ms <= MOTOR_COMMAND_MS) {
        return 0;
    }
    return limit;
}

static bool local_crouch(motor_mode_t mode, uint32_t now)
{
    return motor.manager.published.state != MOTOR_ENTER_FOC &&
           !motor.manager.policy.profile->bench_only && (mode == MOTOR_STAND || mode == MOTOR_MOTION) &&
           local_limit(&motor, MOTOR_CROUCH, now) == 0;
}

static bool submit_frame(unsigned channel, const uint8_t frame[IM6014_REQUEST_SIZE], bool stop_frame)
{
    rt_base_t level = rt_hw_interrupt_disable();
    /* FOC 编码后在同一中断保护区内复查授权并提交。 */
    uint32_t now = lower_clock_ms();
    bool expired = expire_network(&motor, rt_tick_get());
    bool revoked = !stop_frame && stop_for_attitude(now);
    const motor_output_t *out = &motor.manager.published;
    bool entry_expired = out->state == MOTOR_ENTER_FOC &&
        rt_tick_get() - out->foc_since >= motor.manager.policy.profile->foc_enter_ms;
    bool permitted = stop_frame ||
                     (!entry_expired && motor.runtime.stop_epoch == motor.runtime.published_stop && !emergency_active(&motor) &&
                      local_limit(&motor, motor.manager.published.mode, now) == 0);
    bool started = permitted && lower_begin(channel, frame);
    rt_hw_interrupt_enable(level);
    if (revoked || expired) app_motor_bus_notify();
    return started;
}

bool app_motor_register(motor_begin_fn begin, motor_take_fn take, motor_cancel_fn cancel,
                        motor_status_fn status, uint32_t (*clock_ms)(void),
                        uint32_t (*cycles)(void), float (*cycles_to_us)(uint32_t))
{
    if (!begin || !take || !cancel || !status || !clock_ms || !cycles || !cycles_to_us) return false;
    motor.ops = &motor_ops;
    lower_begin = begin;
    lower_take = take;
    lower_cancel = cancel;
    lower_status = status;
    lower_clock_ms = clock_ms;
    lower_cycles = cycles;
    lower_cycles_to_us = cycles_to_us;
    motor_policy_init(&motor.manager.policy, &motor_config);
#ifdef G2_SELF_TEST
    if (!g2_test_protocol()) {
        return false;
    }
#endif
    if (rt_event_init(&motor.runtime.bus_event, "im485", RT_IPC_FLAG_PRIO) != RT_EOK) {
        return false;
    }
    for (unsigned i = 0; i < MOTOR_BUSES; ++i) {
        motor_bus_t *bus = &motor.runtime.buses[i];
        bus->in_flight = NO_JOINT;
    }
    return true;
}

static bool network_target_allowed(const motor_t *self, const app_motor_request_t *r, uint32_t now)
{
    const motor_manager_t *m = &self->manager;
    const motor_policy_t *p = &m->policy;
    const motor_output_t *out = &m->published;
    if (m->network_generation != r->network_generation) return false;
    if (r->mode == MOTOR_DISABLE) return m->network_owned;
    if (self->runtime.stop_epoch != self->runtime.published_stop) return false;
    const bool bench = p->profile->bench_only;
#ifndef G2_SELF_TEST
    if (bench) return false;
#else
    if (bench) {
        /* 仅允许明确配置且只有一个活动轴的自测台架。 */
        if (!p->active_mask ||
            (p->active_mask & (p->active_mask - 1U))) return false;
        if (r->mode == MOTOR_CROUCH) return false;
        for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
            if (!active(p, i) && r->q[i] != 0.0f) return false;
        }
    }
#endif
    if (!p->verified || !out->calibrated ||
        !p->stable || out->joint_mask != p->active_mask || out->state == MOTOR_FAULT ||
        now - out->sample_ms > p->profile->feedback_age_ms) return false;
    const uint32_t *ages = out->state == MOTOR_ENTER_FOC ? out->entry_position_age_ms : out->feedback_age_ms;
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        if ((!bench || active(p, i)) &&
            ages[i] > p->profile->feedback_age_ms - (now - out->sample_ms)) return false;
    }
    if (r->mode == MOTOR_STAND) {
        if (m->network_owned) {
            const float *goal = out->mode == MOTOR_STAND ? out->trajectory.goal : m->requested.q;
            if (m->pending_target && m->requested.mode != MOTOR_STAND) return false;
            if ((out->mode != MOTOR_STAND && !(out->mode == MOTOR_DISABLE && m->pending_network_start && m->pending_target)) ||
                (!bench && m->local.remote_mode != MOTOR_STAND)) return false;
            for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
                if (r->q[i] != goal[i]) return false;
            }
            return true;
        }
        if (out->mode != MOTOR_DISABLE || out->state != MOTOR_READY || !r->enable ||
            !pose_within_soft_limits(p) || (m->stop_confirmed & p->active_mask) != p->active_mask ||
            p->profile->stand_ms < MOTOR_PERIOD_MS || p->profile->settle_ms == 0 ||
            p->profile->travel_grace_ms == 0) return false;
        for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
            if (bench && !active(p, i)) continue;
            if (p->profile->joint[i].fold_q != 0.0f || fabsf(out->dq[i]) > p->profile->fold_speed ||
                !soft_inside(r->q[i], p->profile->joint[i].angle)) return false;
        }
        for (unsigned i = 0; !bench && i < MOTOR_LEGS; ++i) {
            const motor_coupling_t *c = &p->profile->leg[i];
            if (!soft_inside(combination(c, r->q, i), c->interval)) return false;
        }
        return true;
    }
    if (!m->network_owned || out->state == MOTOR_ENTER_FOC) return false;
    if (r->mode == MOTOR_MOTION) {
        return out->mode == MOTOR_MOTION ||
               (out->mode == MOTOR_STAND && out->trajectory.done &&
                (!m->pending_target || m->requested.mode != MOTOR_CROUCH));
    }
    return out->mode == MOTOR_STAND || out->mode == MOTOR_MOTION || out->mode == MOTOR_CROUCH;
}

static int motor_write(motor_t *self, const void *buf, size_t size)
{
    if (!buf || size != sizeof(app_motor_request_t)) return -EINVAL;
    app_motor_request_t request;
    memcpy(&request, buf, sizeof(request));
    motor_mode_t mode = request.mode;
    bool network = request.network_generation != 0;
    uint32_t submitted = network ? request.reference_ms : rt_tick_get();
    if (!motor_target_valid(mode, request.q, request.reference_age_ms)) return -EINVAL;

    rt_enter_critical();
    rt_base_t level = rt_hw_interrupt_disable();
    uint32_t accepted = rt_tick_get();
    bool expired = expire_network(self, accepted);
    bool old_reference = (mode == MOTOR_MOTION || mode == MOTOR_STAND) &&
                         accepted - submitted > MOTOR_REFERENCE_MS - request.reference_age_ms;
    bool allowed = !old_reference && (mode != MOTOR_CROUCH || self->manager.published.mode != MOTOR_DISABLE) &&
                   (mode == MOTOR_DISABLE || (!emergency_active(self) && local_limit(self, mode, lower_clock_ms()) == 0)) &&
                   (network ? !expired && network_target_allowed(self, &request, accepted) :
                    mode == MOTOR_DISABLE || !self->manager.network_owned);
    bool notify = expired;
    if (allowed && mode == MOTOR_DISABLE) {
        if (!revoke_network(self, MOTOR_NET_RELEASE)) advance_stop_epoch(self);
        notify = true;
    }
    if (allowed) {
        if (network && mode != MOTOR_DISABLE) {
            /* Network 只向 Motor 提交已匹配当前会话及代际的续租。 */
            if (!self->manager.network_owned) self->manager.pending_network_start = true;
            self->manager.network_owned = true;
            self->manager.network_last_ms = accepted;
            self->manager.network_loss = 0;
        }
        self->manager.requested = (motor_target_t){
            .mode = mode, .enable = !network && request.enable, .accepted_ms = accepted, .network = network,
        };
        if (mode == MOTOR_STAND || mode == MOTOR_MOTION) {
            memcpy(self->manager.requested.q, request.q, ARRAY_BYTES);
        }
        self->manager.pending_target = true;
    }
    rt_hw_interrupt_enable(level);
    rt_exit_critical();
    if (notify) app_motor_bus_notify();
    return allowed ? (int)size : -EACCES;
}

#ifdef G2_SELF_TEST
void app_motor_confirm_folded(void)
{
    rt_enter_critical();
    if (motor.manager.policy.profile->bench_only) motor.manager.pending_fold = true;
    rt_exit_critical();
}
#endif

void app_motor_emergency(bool asserted)
{
    rt_base_t level = rt_hw_interrupt_disable();
    if (asserted && !motor.runtime.emergency_input && !revoke_network(&motor, MOTOR_NET_SAFETY)) {
        advance_stop_epoch(&motor);
    }
    motor.runtime.emergency_input = asserted;
    rt_hw_interrupt_enable(level);
    if (asserted) {
        app_motor_bus_notify();
    }
}

void app_motor_remote(uint8_t mode, uint32_t accepted_ms, bool valid, bool estop)
{
    rt_base_t level=rt_hw_interrupt_disable();
    bool new_estop=estop && !motor.manager.local.remote_estop;
    bool changed = motor.manager.local.remote_mode != mode;
    motor.manager.local.remote_mode=mode;
    motor.manager.local.remote_ms=accepted_ms;
    motor.manager.local.remote_valid=valid;
    motor.manager.local.remote_estop=estop;
    uint32_t now=lower_clock_ms();
    if (changed && mode == MOTOR_MOTION) motor.manager.policy_switch_ms = now;
    bool revoke_waiting = !motor.manager.policy.profile->bench_only && motor.manager.pending_target &&
                          motor.manager.requested.mode != MOTOR_DISABLE &&
                          (local_limit(&motor, motor.manager.requested.mode, now) != 0);
    bool revoke=local_limit(&motor, motor.manager.published.mode,now)!=0 && !local_crouch(motor.manager.published.mode,now);
    if (new_estop || ((revoke || revoke_waiting) && motor.runtime.stop_epoch == motor.runtime.published_stop)) {
        if (!revoke_network(&motor, MOTOR_NET_SAFETY)) advance_stop_epoch(&motor);
    }
    rt_hw_interrupt_enable(level);
    if (new_estop || revoke || revoke_waiting) app_motor_bus_notify();
}

void app_motor_attitude(uint32_t sample_ms, bool valid)
{
    rt_base_t level=rt_hw_interrupt_disable();
    motor.manager.local.attitude_ms=sample_ms;
    motor.manager.local.attitude_valid=valid;
    bool revoke = stop_for_attitude(lower_clock_ms());
    rt_hw_interrupt_enable(level);
    if (revoke) app_motor_bus_notify();
}

/* 在发布代际生效时锁存，普通 STOP 反馈不会覆盖历史结果。 */
static void record_foc_transition(motor_t *self, motor_state_t previous, bool stopped)
{
    motor_manager_t *m = &self->manager;
    const motor_output_t *next = &m->published;
    motor_foc_diagnostic_t *diagnostic = &m->foc_diagnostic;
    if (next->state == MOTOR_ENTER_FOC) {
        if (previous != MOTOR_ENTER_FOC) ++diagnostic->attempts;
        return;
    }
    if (previous != MOTOR_ENTER_FOC) return;

    uint32_t reason = next->reason;
    uint32_t epoch = self->runtime.stop_epoch;
    if (emergency_active(self)) reason |= MOTOR_LIMIT_ESTOP;
    if (stopped && m->network_stop_epoch == epoch && m->network_loss == MOTOR_NET_LINK) {
        reason |= MOTOR_LIMIT_NETWORK;
    } else if (stopped && m->network_stop_epoch == epoch && m->network_loss == MOTOR_NET_TIMEOUT) {
        reason |= MOTOR_LIMIT_TARGET_TIMEOUT;
    }
    if (stopped || (reason & (MOTOR_LIMIT_ESTOP | MOTOR_LIMIT_REMOTE | MOTOR_LIMIT_IMU |
                             MOTOR_LIMIT_TARGET_TIMEOUT)) || (next->mode == MOTOR_DISABLE && !reason)) {
        diagnostic->result = MOTOR_FOC_STOPPED;
    } else if (reason & MOTOR_LIMIT_FOC_TIMEOUT) {
        diagnostic->result = MOTOR_FOC_TIMED_OUT;
        ++diagnostic->timeouts;
    } else {
        diagnostic->result = next->state == MOTOR_ACTIVE ? MOTOR_FOC_ACTIVE : MOTOR_FOC_FAILED;
    }
    diagnostic->reason = reason;
}

static void control_step(uint32_t *observed_stop)
{
    motor_manager_t *manager = &motor.manager;
    motor_runtime_t *runtime = &motor.runtime;
#ifdef G2_SELF_TEST
    g2_test_poll();
#endif
    motor_feedback_t current[MOTOR_COUNT];
    motor_target_t target;

    rt_enter_critical();
    memcpy(current, manager->feedback, sizeof(current));
    rt_base_t level = rt_hw_interrupt_disable();
    bool emergency = emergency_active(&motor);
    uint32_t now = rt_tick_get(); /* 复制邮箱及反馈后取时，允许 Tick 回绕。 */
    expire_network(&motor, now);
    uint32_t stop = runtime->stop_epoch;
    target = manager->requested;
    bool use_target = manager->pending_target;
    bool fold = manager->pending_fold;
    if (target.network) {
        target.enable = target.mode == MOTOR_STAND && manager->network_owned &&
                        manager->pending_network_start && stop == runtime->published_stop;
    }
    target.enable = target.enable &&
                    (manager->stop_confirmed & manager->policy.active_mask) == manager->policy.active_mask;
    manager->pending_target = false;
    manager->pending_fold = false;
    manager->pending_network_start = false;
    bool network_timeout = stop != *observed_stop && manager->network_loss == MOTOR_NET_TIMEOUT;
    uint32_t hal_now = lower_clock_ms();
    uint32_t local_fault = local_limit(&motor, manager->published.mode,hal_now);
    bool crouch = local_crouch(manager->published.mode,hal_now);
    bool permitted = !use_target || local_limit(&motor, target.mode,hal_now)==0;
    rt_hw_interrupt_enable(level);
    rt_exit_critical();

    if (stop != *observed_stop) {
        /* 期间发生禁能时，一并丢弃待处理使能。 */
        *observed_stop = stop;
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
    if (manager->published.state == MOTOR_ENTER_FOC) {
        for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
            current[i].entry_reply &= current[i].foc_epoch == stop;
        }
    }
    motor_policy_step(&manager->policy, current, now, use_target ? &target : NULL, fold, emergency);
    if (network_timeout && manager->policy.output.mode == MOTOR_DISABLE && !emergency) {
        local_fault |= MOTOR_LIMIT_TARGET_TIMEOUT;
    }
    if (local_fault && !emergency && manager->policy.output.mode==MOTOR_DISABLE) {
        manager->policy.output.reason |= local_fault;
        if (manager->policy.output.state==MOTOR_READY) manager->policy.output.state=MOTOR_FAULT;
    }

    rt_enter_critical();
    motor_state_t previous = manager->published.state;
    level = rt_hw_interrupt_disable();
    bool stopped = runtime->stop_epoch != stop || stop != runtime->published_stop;
    if (manager->policy.output.mode == MOTOR_DISABLE &&
        (manager->published.mode != MOTOR_DISABLE || manager->network_owned)) {
        if (runtime->stop_epoch == *observed_stop) {
            bool network_already_revoked = manager->network_loss != 0 &&
                                           manager->network_stop_epoch == *observed_stop &&
                                           runtime->published_stop != *observed_stop;
            if (revoke_network(&motor, MOTOR_NET_SAFETY)) *observed_stop = runtime->stop_epoch;
            else if (!network_already_revoked) *observed_stop = advance_stop_epoch(&motor);
        } else if (manager->network_owned) {
            revoke_network(&motor, MOTOR_NET_SAFETY);
            *observed_stop = runtime->stop_epoch;
        }
    }
    /* 记下本拍自身发起 STOP 后的代际，只追踪复制期间的额外撤权。 */
    uint32_t stop_before_copy = runtime->stop_epoch;
    rt_hw_interrupt_enable(level);
    /* 输入在计算期间撤权时，旧快照仍带旧 epoch，不能提交 FOC。 */
    manager->published = manager->policy.output;
    level = rt_hw_interrupt_disable();
    record_foc_transition(&motor, previous, stopped || runtime->stop_epoch != stop_before_copy);
    runtime->published_stop = *observed_stop;
    ++runtime->scanned;
    rt_hw_interrupt_enable(level);
    rt_exit_critical();
}

void app_motor_control_thread(void *argument)
{
    (void)argument;
    motor_runtime_t *runtime = &motor.runtime;
    uint32_t deadline = rt_tick_get(), last_cycle = 0;
    uint32_t observed_stop = 0;
    for (;;) {
        rt_tick_t previous = deadline - MOTOR_PERIOD_MS;
        rt_thread_delay_until(&previous, MOTOR_PERIOD_MS);
        uint32_t releases = app_periodic_due(rt_tick_get(), &deadline, MOTOR_PERIOD_MS);
        if (releases == 0U) {
            continue;
        }
        uint32_t start = lower_cycles();
        control_step(&observed_stop);
        rt_enter_critical();
        runtime->period_cycles = runtime->runs ? start - last_cycle : 0U;
        last_cycle = start;
        ++runtime->runs;
        runtime->work_cycles = lower_cycles()-start;
        uint32_t missed = releases - 1U + app_periodic_due(rt_tick_get(), &deadline, MOTOR_PERIOD_MS);
        runtime->cycle_overrun = missed != 0;
        runtime->skipped += missed;
        rt_exit_critical();
        app_motor_bus_notify();
    }
}

static void apply_feedback(unsigned joint, const im6014_feedback_t *value, uint32_t stamp,
                           const motor_bus_t *bus)
{
    motor_manager_t *m = &motor.manager;
    motor_feedback_t next = m->feedback[joint];
    uint16_t bit = (uint16_t)(1U << joint);
    motor_wire_mode_t request = bus->sent_stop ? MOTOR_WIRE_STOP :
                                 bus->sent_entry ? MOTOR_WIRE_ENTER_FOC : MOTOR_WIRE_FOC;
    /* 已确认过的轴再报 STOP，走严格失配路径。 */
    if (request == MOTOR_WIRE_ENTER_FOC && value && value->mode == IM6014_STOP &&
        (m->foc_seen & bit)) request = MOTOR_WIRE_FOC;
    motor_feedback_update(&next, value, stamp, request, m->policy.profile, joint);
    next.foc_epoch = bus->tx_epoch;

    rt_enter_critical();
    rt_base_t level = rt_hw_interrupt_disable();
    if (bus->sent_stop || bus->tx_epoch == motor.runtime.stop_epoch) {
        m->feedback[joint] = next;
        if (next.entry_reply) m->foc_seen |= bit;
        if (bus->sent_stop && next.valid) m->stop_confirmed |= bit;
        else m->stop_confirmed &= (uint16_t)~bit;
    }
    rt_hw_interrupt_enable(level);
    rt_exit_critical();
}

static void receive(unsigned index, motor_bus_t *bus)
{
    uint8_t joint = bus->in_flight;
    im6014_feedback_t value;
    im6014_decode_t decode;
    bool tx_complete;
    uint32_t rx_ms;
    wire_result_t received = lower_take(index, motor.manager.policy.profile->joint[joint].id,
                                        &value, &decode, &tx_complete, &rx_ms);
    if (received == WIRE_PENDING) {
        return;
    }
    bus->in_flight = NO_JOINT;
    app_motor_bus_stats_t *stats = &motor.runtime.bus_stats[index];
    uint32_t us = (uint32_t)lower_cycles_to_us(lower_cycles()-bus->start_cycle);
    if (us > stats->max_transaction_us) {
        stats->max_transaction_us = us;
    }
    uint16_t bit = (uint16_t)(1U << joint);
    if (bus->sent_stop && tx_complete) {
        ++stats->stop_sent;
        motor.manager.stop_sent |= bit;
    }

    bool valid = received == WIRE_RECEIVED && decode == IM6014_OK;
    if (valid) {
        ++stats->ok;
        /* 即使驱动拒绝 FOC，也保留真实状态和温度。 */
        if (value.mode != (bus->sent_stop ? IM6014_STOP : IM6014_FOC) &&
            !(bus->sent_entry && value.mode == IM6014_STOP && !(motor.manager.foc_seen & bit))) {
            ++stats->mode_error;
        }
        apply_feedback(joint, &value, rx_ms, bus);
        return;
    }
    if (received == WIRE_TIMEOUT) {
        ++stats->timeout;
        ++motor.runtime.joint_timeout[joint];
    } else if (received == WIRE_CANCELLED) {
        ++stats->cancelled;
    } else if (received == WIRE_IO) {
        ++stats->io_error;
    } else {
        if (decode == IM6014_CRC) {
            ++stats->crc_error;
            ++motor.runtime.joint_crc_error[joint];
        } else if (decode == IM6014_ID) {
            ++stats->id_error;
        } else {
            ++stats->bad_frame;
        }
    }
    apply_feedback(joint, NULL, 0, bus);
}

static bool service_bus(unsigned index, uint32_t epoch, bool kill, bool restart)
{
    motor_bus_t *bus = &motor.runtime.buses[index];
    if (bus->in_flight != NO_JOINT) {
        if (kill && !bus->sent_stop) {
            lower_cancel(index);
        }
        receive(index, bus);
    }
    if (restart || (bus->next == MOTOR_COUNT && bus->scan != epoch)) {
        bus->next = 0;
    }
    bus->scan = epoch;
    bool ready;
    motor.runtime.bus_stats[index].recovery = lower_status(index, &ready);
    if (bus->in_flight != NO_JOINT || !ready) {
        return motor.runtime.bus_stats[index].recovery != WIRE_LOCKED;
    }
    while (bus->next < MOTOR_COUNT && motor.manager.policy.profile->joint[bus->next].bus != index) {
        ++bus->next;
    }
    if (bus->next == MOTOR_COUNT) {
        return false;
    }
    unsigned joint = bus->next;
    rt_enter_critical();
    bus->sent_stop = kill || motor.manager.published.mode == MOTOR_DISABLE;
    bus->sent_entry = !bus->sent_stop && motor.manager.published.state == MOTOR_ENTER_FOC;
    bus->tx_epoch = motor.runtime.published_stop;
    im6014_command_t cmd = {
        .id = motor.manager.policy.profile->joint[joint].id,
        .mode = bus->sent_stop ? IM6014_STOP : IM6014_FOC,
        .watchdog = !bus->sent_stop,
        .torque = (bus->sent_stop || bus->sent_entry) ? 0.0f : motor.manager.published.rotor_tau[joint],
    };
    bus->start_cycle = lower_cycles();
    uint8_t frame[IM6014_REQUEST_SIZE];
    if (im6014_encode_limited(&cmd, frame, motor.manager.policy.torque_counts[joint]) &&
        submit_frame(index, frame, bus->sent_stop)) {
        bus->in_flight = (uint8_t)joint;
        ++bus->next;
        ++motor.runtime.bus_stats[index].started;
        motor.runtime.request_mode[joint] = (uint8_t)cmd.mode;
        uint16_t counts = (uint16_t)(frame[4] | (uint16_t)frame[5] << 8);
        motor.runtime.sent_torque_counts[joint] = (int16_t)(counts <= INT16_MAX ? counts : (int32_t)counts - 65536);
        if (!bus->sent_stop) {
            uint16_t mask = (uint16_t)~(1U << joint);
            motor.manager.stop_confirmed &= mask;
            motor.manager.stop_sent &= mask;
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
        if (motor.manager.policy.mapped && (motor.runtime.scanned != 0U || motor.runtime.stop_epoch != 0U)) {
            rt_base_t level = rt_hw_interrupt_disable();
            uint32_t now=lower_clock_ms();
            stop_for_attitude(now);
            expire_network(&motor, rt_tick_get());
            uint32_t stop = motor.runtime.stop_epoch;
            uint32_t scan = motor.runtime.scanned;
            bool kill = emergency_active(&motor) || stop != motor.runtime.published_stop || motor.manager.published.mode == MOTOR_DISABLE ||
                        (local_limit(&motor, motor.manager.published.mode,now)!=0 && !local_crouch(motor.manager.published.mode,now));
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
        /* 正常进度由中断推进。用一个 RT Tick 的等待检查在途超时。 */
        rt_event_recv(&motor.runtime.bus_event, BUS_WAKE, RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                      in_progress ? 1 : RT_WAITING_FOREVER, &events);
    }
}

static int motor_read(motor_t *self, void *buf, size_t size)
{
    if (!buf || size != sizeof(app_motor_observation_t)) return -EINVAL;
    app_motor_observation_t *obs = buf;
    const motor_manager_t *manager = &self->manager;
    const motor_runtime_t *runtime = &self->runtime;
    const uint32_t feedback_age_ms = manager->policy.profile->feedback_age_ms;
    motor_output_t out;
    motor_feedback_t raw[MOTOR_COUNT];
    rt_enter_critical();
    uint32_t now = rt_tick_get();
    out = manager->published;
    memcpy(raw, manager->feedback, sizeof(raw));
    memcpy(obs->bus, runtime->bus_stats, sizeof(runtime->bus_stats));
    memcpy(obs->joint_timeout, runtime->joint_timeout, sizeof(runtime->joint_timeout));
    memcpy(obs->joint_crc_error, runtime->joint_crc_error, sizeof(runtime->joint_crc_error));
    obs->cycles = runtime->runs;
    obs->period_cycles = runtime->period_cycles;
    obs->work_cycles = runtime->work_cycles;
    obs->skipped = runtime->skipped;
    obs->stop_sent = manager->stop_sent;
    obs->stop_confirmed = manager->stop_confirmed;
    memcpy(obs->zero_rad, manager->policy.zero, sizeof(obs->zero_rad));
    obs->calibration_stable = manager->policy.calibration_tracking;
    obs->foc_diagnostic = manager->foc_diagnostic;
    memcpy(obs->request_mode, runtime->request_mode, sizeof(obs->request_mode));
    memcpy(obs->sent_torque_counts, runtime->sent_torque_counts, sizeof(obs->sent_torque_counts));
    rt_base_t level = rt_hw_interrupt_disable();
    uint32_t hal_now = lower_clock_ms();
    obs->stand_limit = local_limit(self, MOTOR_STAND, hal_now);
    obs->motion_limit = local_limit(self, MOTOR_MOTION, hal_now);
    obs->feedback_limit_ms = feedback_age_ms;
    obs->stop_epoch = runtime->stop_epoch;
    obs->stop_pending = runtime->stop_epoch != runtime->published_stop;
    obs->network_owned = manager->network_owned;
    obs->network_last_ms = manager->network_last_ms;
    obs->network_loss = manager->network_loss;
    obs->emergency = emergency_active(self);
    obs->cycle_overrun = runtime->cycle_overrun;
    rt_hw_interrupt_enable(level);
    rt_exit_critical();
    obs->trajectory = out.trajectory;
    memcpy(obs->entry_position_age_ms, out.entry_position_age_ms, sizeof(obs->entry_position_age_ms));
    obs->foc_since = out.foc_since;
    obs->foc_elapsed = out.foc_elapsed;
    obs->foc_waiting = obs->stop_pending ? 0 : out.foc_waiting;
    obs->foc_confirmed = obs->stop_pending ? 0 : out.foc_confirmed;
    obs->profile = manager->policy.verified ? 2U : manager->policy.mapped ? 1U : 0U;
#ifdef G2_SELF_TEST
    obs->bench_network_mask =
        manager->policy.verified && manager->policy.profile->bench_only ?
        manager->policy.active_mask : 0U;
#endif
    obs->reason = out.reason;
    obs->mode = out.mode;
    obs->state = out.state;
    obs->calibrated = out.calibrated;
    obs->calibration_count = out.calibration_count;
    obs->calibration_ms = out.calibration_ms;
    obs->clipped = out.clipped_mask;
    obs->limited = out.limited_mask;
    obs->control_sample_ms = out.sample_ms;
    obs->raw_observed_ms = now;
    obs->received = obs->online = 0;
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
            if (obs->age_ms[i] <= feedback_age_ms) obs->online |= bit;
        }
        if (raw[i].decoded) obs->decoded |= bit;
        if (raw[i].mode_matches) obs->mode_matches |= bit;
        if (raw[i].valid && now - raw[i].control_ms <= feedback_age_ms) obs->raw_usable |= bit;
        if (raw[i].position_usable && obs->position_age_ms[i] <= feedback_age_ms) {
            obs->position_usable |= bit;
        }
        if (!raw[i].mode_matches || obs->age_ms[i] > feedback_age_ms) {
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
    return (int)size;
}

int app_motor_read(void *buf, size_t size)
{
    return motor.ops->read(&motor, buf, size);
}

int app_motor_write(const void *buf, size_t size)
{
    return motor.ops->write(&motor, buf, size);
}

#ifdef G2_SELF_TEST
bool app_motor_bench_only(void)
{
    return motor.manager.policy.profile->bench_only;
}
#endif
