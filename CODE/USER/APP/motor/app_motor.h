#ifndef APP_MOTOR_H
#define APP_MOTOR_H

#include "im6014.h"
#include <rtthread.h>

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
    MOTOR_READY, MOTOR_ACTIVE, MOTOR_CROUCHING, MOTOR_HOLD_FOLD, MOTOR_FAULT, MOTOR_ESTOP, MOTOR_ENTER_FOC
} motor_state_t;
typedef enum {
    MOTOR_FOC_NONE, MOTOR_FOC_ACTIVE, MOTOR_FOC_TIMED_OUT, MOTOR_FOC_FAILED, MOTOR_FOC_STOPPED
} motor_foc_result_t;
typedef struct {
    uint32_t attempts, timeouts, reason;
    uint8_t result;
} motor_foc_diagnostic_t;
enum {
    MOTOR_LIMIT_PROFILE = 1U, MOTOR_LIMIT_LINK = 2U, MOTOR_LIMIT_DRIVE = 4U,
    MOTOR_LIMIT_TEMP = 8U, MOTOR_LIMIT_VOLTAGE = 16U, MOTOR_LIMIT_TRAVEL = 32U,
    MOTOR_LIMIT_SPEED = 64U, MOTOR_LIMIT_TARGET_TIMEOUT = 128U, MOTOR_LIMIT_ESTOP = 256U,
    MOTOR_LIMIT_FOLD = 512U, MOTOR_LIMIT_REMOTE = 1024U, MOTOR_LIMIT_IMU = 2048U,
    MOTOR_LIMIT_TRAJECTORY = 4096U, MOTOR_LIMIT_NETWORK = 8192U, MOTOR_LIMIT_FOC_TIMEOUT = 16384U,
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
    /* 已标定的髋膝机械联动保守边界。 */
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
    uint32_t stand_ms, settle_ms, travel_grace_ms, foc_enter_ms;
    float fold_speed, fold_motion, driver_max_c, winding_max_c, voltage_min, voltage_max;
} motor_profile_t;

typedef enum {
    MOTOR_WIRE_FOC, MOTOR_WIRE_STOP, MOTOR_WIRE_ENTER_FOC
} motor_wire_mode_t;

typedef struct {
    im6014_feedback_t value;
    uint32_t rx_ms, control_ms, position_ms;
    float last_position;
    uint32_t reference_events, foc_epoch;
    bool entry_reply;
    bool received, decoded, mode_matches, valid, position_received, control_received, position_usable;
} motor_feedback_t;

typedef struct {
    motor_mode_t mode;
    bool enable;
    uint32_t accepted_ms;
    bool network;
    float q[MOTOR_COUNT];
} motor_target_t;

typedef struct {
    float goal[MOTOR_COUNT], interpolated[MOTOR_COUNT], velocity[MOTOR_COUNT];
    uint32_t start_ms, duration_ms, settled_ms;
    float progress;
    uint16_t arrived;
    uint8_t kind, done; /* kind 复用 STAND/CROUCH，零表示无轨迹。 */
} motor_trajectory_snapshot_t;

typedef struct {
    float start[MOTOR_COUNT], start_velocity[MOTOR_COUNT];
    uint32_t settled_since, reference_ms;
    bool settling, reached_once, have_reference;
} motor_trajectory_t;

typedef struct {
    motor_state_t state;
    motor_mode_t mode;
    uint32_t reason, sample_ms, calibration_ms, foc_since, foc_elapsed;
    uint16_t foc_confirmed, foc_waiting;
    uint32_t feedback_age_ms[MOTOR_COUNT], entry_position_age_ms[MOTOR_COUNT];
    uint16_t feedback_mask, joint_mask, clipped_mask, limited_mask;
    bool calibrated, crouch_needs_attitude;
    uint8_t calibration_count;
    float q[MOTOR_COUNT], dq[MOTOR_COUNT], torque[MOTOR_COUNT];
    float target[MOTOR_COUNT], requested_tau[MOTOR_COUNT], rotor_tau[MOTOR_COUNT];
    motor_trajectory_snapshot_t trajectory;
} motor_output_t;

typedef struct {
    const motor_profile_t *profile;
    bool mapped, verified, healthy, folding, stable, calibration_tracking, network_entry;
    uint32_t healthy_since, fold_since, stable_since, command_ms;
    uint32_t reference_events[MOTOR_COUNT];
    uint16_t torque_counts[MOTOR_COUNT];
    uint16_t active_mask;
    float zero[MOTOR_COUNT], fold_start[MOTOR_COUNT];
    float desired[MOTOR_COUNT];
    motor_trajectory_t trajectory;
    motor_output_t output;
} motor_policy_t;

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
    motor_trajectory_snapshot_t trajectory;
    uint32_t feedback_limit_ms, stop_epoch, network_last_ms, network_loss;
    uint8_t network_owned, emergency, cycle_overrun, stop_pending;
    uint32_t foc_since, foc_elapsed, entry_position_age_ms[MOTOR_COUNT];
    uint16_t foc_confirmed, foc_waiting;
    motor_foc_diagnostic_t foc_diagnostic;
    uint8_t request_mode[MOTOR_COUNT];
    int16_t sent_torque_counts[MOTOR_COUNT];
    uint32_t calibration_ms;
    uint16_t online;
    uint8_t calibration_count, calibration_stable;
    float zero_rad[MOTOR_COUNT];
#ifdef G2_SELF_TEST
    /* 已核准的单电机网络台架掩码，零表示不启用。 */
    uint16_t bench_network_mask;
#endif
} app_motor_observation_t;

typedef struct {
    motor_mode_t mode;
    uint32_t reference_age_ms;
    /* 网络消费者传实际链路代际及测龄 Tick。零代际保留原本地调用语义。 */
    uint32_t network_generation, reference_ms;
    bool enable;
    float q[MOTOR_COUNT];
} app_motor_request_t;

enum { MOTOR_REMOTE_MS=100, MOTOR_ATTITUDE_MS=8 };
enum { MOTOR_NET_LINK=1, MOTOR_NET_TIMEOUT, MOTOR_NET_RELEASE, MOTOR_NET_SAFETY };
typedef struct {
    uint32_t remote_ms, attitude_ms;
    uint8_t remote_mode;
    bool remote_valid, remote_estop, attitude_valid;
} motor_local_t;

typedef struct {
    uint32_t scan, start_cycle, tx_epoch;
    uint8_t next, in_flight;
    bool sent_stop, sent_entry;
} motor_bus_t;

typedef struct {
    motor_policy_t policy;
    motor_feedback_t feedback[MOTOR_COUNT];
    motor_output_t published;
    motor_foc_diagnostic_t foc_diagnostic;
    motor_target_t requested;
    motor_local_t local;
    bool pending_target, pending_fold, pending_network_start;
    uint16_t stop_sent, stop_confirmed, foc_seen;
    uint32_t network_generation, network_last_ms, network_loss, network_stop_epoch, policy_switch_ms;
    bool network_owned;
} motor_manager_t;

typedef struct {
    struct rt_event bus_event;
    motor_bus_t buses[MOTOR_BUSES];
    app_motor_bus_stats_t bus_stats[MOTOR_BUSES];
    uint32_t joint_timeout[MOTOR_COUNT], joint_crc_error[MOTOR_COUNT];
    uint32_t scanned, published_stop, runs, skipped, work_cycles, period_cycles;
    uint8_t request_mode[MOTOR_COUNT];
    int16_t sent_torque_counts[MOTOR_COUNT];
    volatile uint32_t stop_epoch;
    volatile bool emergency_input;
    bool cycle_overrun;
} motor_runtime_t;

typedef struct motor motor_t;
typedef struct {
    int (*read)(motor_t *self, void *buf, size_t size);
    int (*write)(motor_t *self, const void *buf, size_t size);
} motor_ops_t;

struct motor {
    const motor_ops_t *ops;
    motor_manager_t manager;
    motor_runtime_t runtime;
};

typedef bool (*motor_begin_fn)(unsigned, const uint8_t *);
typedef wire_result_t (*motor_take_fn)(unsigned, uint8_t, im6014_feedback_t *,
                                      im6014_decode_t *, bool *, uint32_t *);
typedef void (*motor_cancel_fn)(unsigned);
typedef wire_status_t (*motor_status_fn)(unsigned, bool *);

bool app_motor_register(motor_begin_fn begin, motor_take_fn take, motor_cancel_fn cancel,
                        motor_status_fn status, uint32_t (*clock_ms)(void),
                        uint32_t (*cycles)(void), float (*cycles_to_us)(uint32_t));
void app_motor_bus_notify(void);
void app_motor_control_thread(void *argument);
void app_motor_bus_thread(void *argument);

/* buf 指向对应类型且按该类型对齐，size 必须等于完整结构体的 sizeof。
 * 读入 app_motor_observation_t，写出请求由 app_motor_request_t 提供。
 * 返回整长或负错误码，写入成功仅表示目标已被邮箱接收。 */
int app_motor_read(void *buf, size_t size);
int app_motor_write(const void *buf, size_t size);
#ifdef G2_SELF_TEST
void app_motor_confirm_folded(void);
#endif

/* 链路代际为零时立即撤销网络授权。可在 RT-Thread 感知中断调用。
 * 用非零代际恢复通信需要线程调用，恢复通信不会使能电机。 */
void app_motor_network_link(uint32_t generation);
void app_motor_network_revoke(bool timeout);
#ifdef G2_SELF_TEST
bool app_motor_bench_only(void);
#endif

/* 线程或 RT-Thread 感知中断。清除输入不会恢复使能。 */
void app_motor_emergency(bool asserted);
/* HAL Tick 时域。遥控及姿态更新可立即撤销输出。 */
void app_motor_remote(uint8_t mode, uint32_t accepted_ms, bool valid, bool estop);
void app_motor_attitude(uint32_t sample_ms, bool valid);

#endif
