#ifndef APP_MOTOR_H
#define APP_MOTOR_H

#include "motor_policy.h"

typedef struct {
    uint32_t started, ok, timeout, io_error, crc_error, id_error, bad_frame, cancelled;
    uint32_t stop_sent, max_transaction_us, mode_error;
    uint8_t recovery;
} app_motor_bus_stats_t;

typedef struct {
    uint32_t cycles, skipped, work_cycles, period_cycles, reason, control_sample_ms, raw_observed_ms;
    uint32_t stand_limit, motion_limit;
    uint16_t received, valid, joint_valid, decoded, mode_matches, raw_usable, position_usable;
    uint16_t calibrated, clipped, limited, stop_sent, stop_confirmed;
    uint8_t state, mode, profile;
    uint8_t drive_mode[MOTOR_COUNT], warning[MOTOR_COUNT];
    int16_t driver_c[MOTOR_COUNT], winding_c[MOTOR_COUNT];
    uint32_t age_ms[MOTOR_COUNT], fault[MOTOR_COUNT];
    uint32_t raw_tick[MOTOR_COUNT], position_age_ms[MOTOR_COUNT], control_age_ms[MOTOR_COUNT];
    uint32_t joint_timeout[MOTOR_COUNT], joint_crc_error[MOTOR_COUNT];
    float encoder[MOTOR_COUNT], rotor_speed[MOTOR_COUNT], rotor_torque[MOTOR_COUNT];
    float voltage[MOTOR_COUNT], q[MOTOR_COUNT], dq[MOTOR_COUNT], joint_torque[MOTOR_COUNT];
    float target[MOTOR_COUNT], pd_tau[MOTOR_COUNT], rotor_command[MOTOR_COUNT];
    app_motor_bus_stats_t bus[MOTOR_BUSES];
} app_motor_observation_t;

extern app_motor_observation_t app_motor_observation;

bool app_motor_init(void);
void app_motor_control_thread(void *argument);
void app_motor_bus_thread(void *argument);
void app_motor_observe(void);

/* Thread context. All normal targets use absolute robot joint radians.
 * Acceptance means the request was queued, not that the robot was armed. */
bool app_motor_target(motor_mode_t mode, const float *q, uint32_t reference_age_ms, bool enable);
void app_motor_confirm_folded(void);

/* Thread or RT-Thread-aware ISR. Clearing the input never re-arms the drive. */
void app_motor_emergency(bool asserted);
/* HAL Tick domain. A remote or attitude update may revoke output immediately. */
void app_motor_remote(uint8_t mode, uint32_t accepted_ms, bool valid, bool estop);
void app_motor_attitude(uint32_t sample_ms, bool valid);

#endif
