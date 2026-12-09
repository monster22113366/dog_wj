#ifndef MOTOR_POLICY_H
#define MOTOR_POLICY_H

#include "im6014.h"

typedef enum {
    FR_ROLL, FR_HIP, FR_KNEE_MOTOR, RR_ROLL, RR_HIP, RR_KNEE_MOTOR,
    RL_ROLL, RL_HIP, RL_KNEE_MOTOR, FL_ROLL, FL_HIP, FL_KNEE_MOTOR,
    MOTOR_COUNT
} motor_joint_t;
enum { MOTOR_BUSES = 2, MOTOR_LEGS = 4, MOTOR_UNMAPPED = UINT8_MAX };
enum { MOTOR_PERIOD_MS = 2, MOTOR_REFERENCE_MS = 40, MOTOR_COMMAND_MS = 60 };

typedef enum { MOTOR_DISABLE, MOTOR_STAND, MOTOR_MOTION, MOTOR_CROUCH } motor_mode_t;
typedef enum {
    MOTOR_INHIBITED, MOTOR_WAIT_FEEDBACK, MOTOR_WAIT_FOLD, MOTOR_CALIBRATING,
    MOTOR_READY, MOTOR_ACTIVE, MOTOR_CROUCHING, MOTOR_HOLD_FOLD, MOTOR_FAULT, MOTOR_ESTOP
} motor_state_t;
enum {
    MOTOR_LIMIT_PROFILE = 1U, MOTOR_LIMIT_LINK = 2U, MOTOR_LIMIT_DRIVE = 4U,
    MOTOR_LIMIT_TEMP = 8U, MOTOR_LIMIT_VOLTAGE = 16U, MOTOR_LIMIT_TRAVEL = 32U,
    MOTOR_LIMIT_SPEED = 64U, MOTOR_LIMIT_TARGET_TIMEOUT = 128U, MOTOR_LIMIT_ESTOP = 256U,
    MOTOR_LIMIT_FOLD = 512U, MOTOR_LIMIT_REMOTE = 1024U, MOTOR_LIMIT_IMU = 2048U,
};

typedef struct {
    float soft_min, soft_max, hard_min, hard_max;
} motor_range_t;

typedef struct {
    uint8_t bus, id;
    int8_t sign;
    float ratio, fold_q;
    float kp, kd, torque_limit, speed_limit, target_rate;
    motor_range_t angle;
} motor_joint_config_t;

typedef struct {
    /* Calibrated, conservative envelope for a leg's physical hip/knee linkage. */
    float hip_weight, knee_weight;
    motor_range_t interval;
} motor_coupling_t;

typedef struct {
    bool rs485_verified, control_verified;
    bool bench_only;
    uint8_t bench_joint;
    motor_joint_config_t joint[MOTOR_COUNT];
    motor_coupling_t leg[MOTOR_LEGS];
    uint32_t feedback_age_ms, stable_ms, fold_timeout_ms, crouch_ms;
    float fold_speed, fold_motion, driver_max_c, winding_max_c, voltage_min, voltage_max;
} motor_profile_t;

typedef struct {
    im6014_feedback_t value;
    uint32_t rx_ms, control_ms, position_ms;
    float last_position;
    uint32_t reference_events;
    bool received, decoded, mode_matches, valid, position_received, control_received, position_usable;
} motor_feedback_t;

typedef struct {
    motor_mode_t mode;
    bool enable;
    uint32_t accepted_ms;
    float q[MOTOR_COUNT];
} motor_target_t;

typedef struct {
    motor_state_t state;
    motor_mode_t mode;
    uint32_t reason, sample_ms;
    uint32_t feedback_age_ms[MOTOR_COUNT];
    uint16_t feedback_mask, joint_mask, clipped_mask, limited_mask;
    bool calibrated, crouch_needs_attitude;
    float q[MOTOR_COUNT], dq[MOTOR_COUNT], torque[MOTOR_COUNT];
    float target[MOTOR_COUNT], requested_tau[MOTOR_COUNT], rotor_tau[MOTOR_COUNT];
} motor_output_t;

typedef struct {
    const motor_profile_t *profile;
    bool mapped, verified, healthy, folding, stable, calibration_tracking;
    uint32_t healthy_since, fold_since, stable_since, crouch_since, command_ms;
    uint32_t reference_events[MOTOR_COUNT];
    uint16_t torque_counts[MOTOR_COUNT];
    uint16_t active_mask;
    float zero[MOTOR_COUNT], fold_start[MOTOR_COUNT], crouch_start[MOTOR_COUNT];
    float desired[MOTOR_COUNT];
    motor_output_t output;
} motor_policy_t;

extern const motor_profile_t motor_profile;

void motor_policy_init(motor_policy_t *policy, const motor_profile_t *profile);
uint16_t motor_torque_bound(float torque_limit, float ratio);
void motor_feedback_update(motor_feedback_t *state, const im6014_feedback_t *value,
                           uint32_t tick, bool stop, const motor_profile_t *profile, unsigned joint);
bool motor_target_valid(motor_mode_t mode, const float *q, uint32_t reference_age_ms);
void motor_policy_step(motor_policy_t *p, const motor_feedback_t feedback[MOTOR_COUNT], uint32_t now,
                       const motor_target_t *new_target, bool fold_request, bool emergency);

#endif
