#ifndef DW_CTRL_H
#define DW_CTRL_H
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
enum {
  DW_ABI = 1,
  DW_DOMAIN_REV = 1,
  DW_DIAG_REV = 3,
  DW_AXES = 12,
  DW_LEGS = 4,
  DW_NOMINAL_DT_US = 2000
};
typedef enum { DW_DISABLED, DW_STAND, DW_TROT } dw_mode;
typedef enum { DW_NORMAL, DW_DEGRADED, DW_FAULT } dw_health;
typedef enum {
  DW_OFF,
  DW_RISE,
  DW_SUPPORT,
  DW_WALK,
  DW_GATHER,
  DW_LOWER
} dw_stage;
typedef enum { DW_STANCE, DW_SWING, DW_LOADING } dw_phase;
enum {
  DW_COMMAND = 1,
  DW_ATTITUDE = 2,
  DW_JOINT = 4,
  DW_TIME = 8,
  DW_CONTACT = 16,
  DW_QP = 32,
  DW_STOP = 64,
  DW_PERMISSION = 128,
  DW_NUMERIC = 256,
  DW_REARM = 512,
  DW_TRACKING = 1024
};
typedef struct {
  uint64_t sampled_us;
  bool valid;
} dw_tag;
typedef struct {
  dw_tag tag;
  dw_mode mode;
  float target_vx, target_height, target_yaw_rate;
  bool estop;
} dw_command;
typedef struct {
  uint64_t tick, now_us;
  uint32_t dt_us, epoch;
  bool permitted;
  dw_command command;
  dw_tag attitude, gyro, accel, joint[12], feedback[12], submitted;
  float q_WB[4], omega_B[3], specific_force_B[3], q[12], dq[12],
      tau_feedback[12], tau_submitted[12];
  uint32_t submitted_epoch;
} dw_input;
typedef struct {
  uint64_t tick;
  uint32_t epoch, reason;
  dw_mode mode;
  dw_health health;
  bool torque_valid, request_stop;
  float tau_joint[12];
} dw_output;
typedef struct {
  dw_tag tag;
  float confidence;
  bool value;
  uint8_t sources;
} dw_evidence;
enum {
  DW_EFFORT = 1,
  DW_KINEMATIC = 2,
  DW_PRIOR = 4,
  DW_RATE_UNCERTAIN = 8,
  DW_ANCHOR_UNCERTAIN = 16
};
typedef struct {
  dw_evidence touch, load, stationary;
  float normal_N;
} dw_contact;
typedef struct {
  uint64_t tick, now_us;
  uint32_t epoch, valid_stages;
  float ik_residual[4], ik_velocity_residual[4], innovation[3], covariance[6];
  uint32_t ik_velocity_status[4], ik_status[4], observations, reacquiring,
      recovery, retries;
  float support_ratio, support_outage, transfer, torque_usage;
  float explore_candidate, explore_verified;
  uint32_t explore_mode, explore_evidence;
  float rise_load_error, rise_error, rise_speed, rise_height_error,
      guard_distance, guard_arm;
  uint32_t guard_reason;
  float joint_ref[12], joint_speed_ref[12];
  dw_stage stage;
  dw_phase phase[4];
  dw_contact foot[4];
  float foot_W[4][3];
  float base_pos_W[3], base_vel_W[3], height, foot_B[4][3], foot_goal_W[4][3],
      foot_speed_W[4][3], force_W[4][3];
  float cadence_hz, duty, clearance, accepted_vx, yaw_rate, height_ref,
      weight[4];
  float desired_wrench[6], allocated_wrench[6], residual_wrench[6], gap,
      constraint_violation;
  int qp_status;
  uint16_t sweeps;
  uint32_t reason;
} dw_diag;
typedef struct {
  float first_moment[4][6];
  float branch_margin;
  float mass, com_B[3], inertia[3], imu_B[3], mount[4][3], thigh, shank_x,
      shank_z, lateral, pad;
  float q_min[3], q_max[3], stand[3], fold[3], park[12], peak;
} dw_robot_params;
typedef struct {
  float tau_limit[12], mu, height_min, height_max, max_speed, max_yaw, rise_s,
      lower_s, kp, kd, damping;
  float cadence, duty, clearance, load_s, lambda, position_gain[3],
      velocity_gain[3], angle_gain[3], rate_gain[3];
  float accel_noise, foot_noise, position_noise, velocity_noise, slip_speed,
      coast_s;
  bool scheme_a_explore;
  float arrival_error, arrival_speed, settle_s, transfer_s,
      transition_timeout_s;
  uint32_t imu_us, joint_us, command_us;
} dw_control_params;
typedef struct {
  dw_robot_params robot;
  dw_control_params control;
} dw_params;
extern const dw_params dw_default_params;
typedef struct {
  const dw_params *params;
  dw_diag diag;
  float x[18], P[18][18], R[3][3], J[4][3][3], v[4][3], omega[3], start[12],
      start_dq[12], anchor[4][3], landing[4][3], elapsed, blind, yaw,
      phase_s[4], since_lift, blend[12], q_ref[12], dq_ref[12], height_start;
  uint64_t now, tick, observed[4], imu_stamp;
  uint32_t epoch;
  int pair;
  float filtered_vx, ready, body_ref[2], evidence[4], last_commit;
  bool released[4], late, scuff;
  uint64_t feedback_stamp[4], recovery_stamp[4];
  double scheme_state[400];
  float capture_distance;
  // Context revision 2. All callers must rebuild, wire diagnostics unchanged.
  float rise_rate[12], lost_s, loaded_s, phase_delay, phase_rate, end_s;
  uint64_t load_stamp, leg_stamp[4], effort_stamp[12], travel_us;
  uint32_t sample_span[12];
  float shape_ref, flex[4], flex_rate[4], seek_s[4], uncertain_s, release_s,
      passive_s, separation[6], pd_part[12], compliance, stance_xy[4][2];
  bool acquired;
  float reacquire_s[4], transfer, capacity_s, recover_s;
  bool recovery_blocked;
  unsigned retries;
  bool initialized, armed, active;
  uint8_t disputed; // unresolved common motion, one bit per leg
  void (*profile)(unsigned stage);
  // Per-axis acquisition history, independent of feedback/IMU cadence.
  float previous_q[12], rate_error[12];
  uint64_t joint_stamp[12], anchor_stamp[4];
  // Short horizontal inertial witness (W, m/s) and recovery cohort.
  float inertial_xy[2], inertial_s;
  uint8_t recovery_group[4];
} dw_context;
bool ctrl_init(dw_context *, const dw_params *);
void ctrl_reset(dw_context *);
void ctrl_step(dw_context *, const dw_input *, dw_output *);
const dw_diag *ctrl_get_diag(const dw_context *);
bool dw_control_q(const dw_robot_params *, const float q[3]);
bool dw_fk(const dw_robot_params *, unsigned leg, const float q[3],
           float foot_B[3], float J[3][3]);
bool dw_ik(const dw_robot_params *, unsigned leg, const float foot_B[3],
           const float seed[3], float q[3]);
#ifdef __cplusplus
}
#endif
#endif
