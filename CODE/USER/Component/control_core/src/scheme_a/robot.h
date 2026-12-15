#ifndef GO2_ROBOT_H
#define GO2_ROBOT_H
typedef struct mjModel_ mjModel; typedef struct mjData_ mjData;
#include <stdio.h>
#include "motion_capacity.h"
#define LEGS 4
#define JOINTS 12
/* 腿顺序：左前、右前、左后、右后；每腿髋外展、大腿、小腿 */
typedef enum { TASK_STAND, TASK_WALK, TASK_TROT, TASK_JUMP } Task;
typedef struct {
  int joint[JOINTS], actuator[JOINTS], site[LEGS], foot_body[LEGS];
  int qadr[JOINTS], vadr[JOINTS];
  int foot_geom[LEGS];
  int base_body;
  double mass;
} RobotModel;
typedef struct {
  double t, pos[3], vel[3], quat[4], omega[3];
  double q[JOINTS], dq[JOINTS], feet[LEGS][3], feetvel[LEGS][3];
  int contact[LEGS];
  double frame[LEGS][9], friction[LEGS];
  double normal[LEGS], com[3], hip[LEGS][3];
} RobotState;
enum { CADENCE=1, DUTY=2, FOOTHOLD=4, CLEARANCE=8, PROTECT=16 };
typedef enum { NORMAL, LIMITED, HOLD, RESTORE, HALTED } SpeedState;
typedef enum { CLEAR, PITCH, RATE, CONTACT_DELAY, LOW_BODY, INVALID, GAIT_STOP, SUPPORT_WAIT } Risk;
typedef struct {
  double ref, cap, evidence, quiet;
  SpeedState state;
  Risk reason;
} SpeedProtection;
typedef struct {
  double pos[3], vel[3], rpy[3], omega[3];
  double feet[LEGS][3], feetvel[LEGS][3]; /* 世界坐标下的期望足端 */
  int stance[LEGS], feedback, paused, mode[LEGS], eligible[LEGS], trusted[LEGS];
  double weight[LEGS], margin;
  int phase, target, reject;
  double gait_hz, duty, height, correction[LEGS], speed_cmd, speed_ref, speed_cap;
  SpeedState safety;
  Risk risk;
  int late, scuff, recovering, stop_cause, v2_commit;
  double cycle_error;
  double candidate, verified, actual_period, planner_us, launch_reserve, refused_speed, retry_after;
  int exploration_mode, motion_reasons;
  int gait_commit; /* accepted adaptive pair launch */
  int jump_phase; /* 0 非跳跃，1 准备，2 蹬地，3 腾空，4 落地 */
} Plan;
typedef struct {
  double q[JOINTS], dq[JOINTS], tau[JOINTS]; /* tau 是最终力矩，而非前馈项 */
  double force[4][3], qp_us, gap, violation;
  int qp_status, iterations;
  SupportObservation support;
  double desired[6], allocated[6];
} JointCommand;
typedef struct {
  Task task;
  int use_minimum_shift, adaptive_trot, features;
  double ctrl_dt, duration, stand_height, nominal_speed, gait_freq, duty, stride, swing_height;
  double body_kp[3], body_kd[3], rot_kp[3], rot_kd[3];
  int explore, gait_sample; /* 0 online, positive offline calibration profile */
  int swing_c1, policy_v2, qp, block_launch, fail_qp;
  double swing_damping, swing_dq_limit;
  double joint_kp, joint_kd, stance_joint_kp, stance_joint_kd;
  double jump_impulse, jump_push_time, landing_height;
  double mu;
} Config;
typedef enum { STANCE, SWING, TOUCHDOWN_SEARCH, LOADING, FAULT } LegMode;
typedef struct {
  LegMode mode;
  int trusted, released;
  double evidence, since, start[3], end[3], hold[3], velocity[3];
} LegRuntime;
typedef enum { SETTLE, PREPARE, STEP, RECOVER, STOP } WalkPhase;
typedef struct {
  double hz, duty, height, filtered_vx;
  int delayed_contact, scuff;
  double last_commit, correction[LEGS];
  SpeedProtection speed;
} AdaptiveTrot;
/* Previous control tick, world y moment residual in Nm, foot error in m. */
typedef struct {
  double time, moment_error, tracking_error, torque_usage;
  int support_failed;
  SupportObservation support;
} ControlFeedback;
typedef struct {
  ControlFeedback feedback;
  Explorer explorer;
  double capacity, cycle_error, recover_until, support_outage;
  int stop_cause;
  AdaptiveTrot adaptive;
  LegRuntime leg[LEGS];
  WalkPhase phase;
  int index, retries;
  double since, ready, ref[2], speed[2], home_offset[LEGS][2];
  double previous_wrench[6]; // previous VMC request, world frame about COM
  int held_leg;
  double held_goal[2];
} GaitRuntime;
int minimum_shift(GaitRuntime*,const RobotState*,int,double[2]);
void filter_contacts(GaitRuntime*,const Config*,const RobotState*,Plan*);
void track_leg(LegRuntime*,const Config*,const RobotState*,Plan*,int);
int adaptive_observe(GaitRuntime*,const Config*,const RobotState*);
void observe_support(const mjModel*,const RobotModel*,const Config*,const RobotState*,const Plan*,JointCommand*);
double explore_speed(GaitRuntime*,const Config*,const RobotState*,Risk);
void explore_finish_cycle(Explorer*,const Config*,double now);
int exploration_samples(void);
void explore_commit(GaitRuntime*,const Config*,const RobotState*,double);
void explore_landing(const GaitRuntime*,const Config*,const RobotState*,int,double,double[3]);
double trot_capacity(GaitRuntime*,const RobotState*,const Config*);
void trot_schedule(GaitRuntime*,const Config*,const RobotState*,double);
void adaptive_commit(AdaptiveTrot*,const Config*,double speed_ref,double time);
double foothold_feedback(const RobotState*,int leg,const int support[2],double home_x,
                         double endpoint,double speed_ref);
Risk trot_risk(const GaitRuntime*,const RobotState*);
void assess_speed(SpeedProtection*,Risk,double request,double dt);
double stepped_speed_request(double time);
double slew_speed(double previous,double request,double cap,double dt,int stop,double up,double down);
double speed_reference(double previous,double request,double cap,double dt,int stop);
const char *speed_state_name(SpeedState);
void trot_events(const Plan*,const Plan*,double);
void contact_trot(GaitRuntime*,const Config*,const RobotState*,Plan*);
void contact_walk(GaitRuntime*, const Config*, const RobotState*, Plan*);
void raibert_target(const Config*,const RobotState*,const Plan*,int,double[3]);
void config_defaults(Config *c, Task task);
int model_bind(const mjModel *m, RobotModel *r);
void state_read(const mjModel *m, mjData *d,const RobotModel *r,RobotState *s);
void task_reference(const Config *c,const RobotState *s,Plan *p);
void gait_and_footholds(const Config *c,const RobotState *s, const RobotModel *r, const mjModel *m, const mjData *d,Plan *p);
void body_reference(const Config *c,const RobotState *s,Plan *p);
void polynomial_swing(double start[3],double end[3],double phase,double height,double out[3],double vel[3],double duration);
void swing_velocity(const Config *c, const RobotState *s, const Plan *p, int leg,
                    double J[3][3], double dqdes[3]);
void compute_control(const mjModel *m,mjData *d,const RobotModel *r,const Config *c,const RobotState *s,const Plan *p,JointCommand *cmd);
void compute_control_with_history(const mjModel *m,mjData *d,const RobotModel *r,const Config *c,const RobotState *s,const Plan *p,double previous_force[4][3],JointCommand *cmd);
void actuator_apply(const mjModel *m,mjData *d,const RobotModel *r,JointCommand *cmd);
int log_open(FILE **f,const char *path);
void log_row(FILE *f,const mjModel *m,const mjData *d,const RobotModel *r,const RobotState *s,const Plan *p,const JointCommand *cmd);
#endif
