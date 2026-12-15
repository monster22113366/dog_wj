#ifndef GO2_MOTION_CAPACITY_H
#define GO2_MOTION_CAPACITY_H

/* World-frame forces in N, moments about COM in Nm. */
typedef struct {
    double axis_moment, controllable_force, friction_usage;
    double reach_margin; /* metres to full hip-foot extension */
    double joint_margin, joint_rate, slip; /* radians, rad/s, m/s */
    int quality_limited;
} SupportObservation;

typedef enum { PROBING, TRACKING, BACKOFF } ExplorationMode;
enum { MOTION_POSE=1, MOTION_SUPPORT=2, MOTION_KINEMATICS=4,
       MOTION_TRACKING=8, MOTION_WAIT=16 };
typedef struct {
    double candidate, verified, period, cycle_start, cooldown, last_backoff, risk_time;
    double distance, reference_distance, impaired_time, peak_wait;
    double last_request, body_height, qualifying_vx;
    double launch_distance, capture_time, launch_reserve;
    double refused_speed, retry_after, refusal_start;
    int refusals;
    int healthy_cycles, evidence, cycle_reasons;
    ExplorationMode mode;
} Explorer;

typedef struct {
    double roll, pitch, wx, wy, height, vz;
    double torque_usage, foot_error, rate_limit, transfer_wait;
    int support_valid, contact_late;
    SupportObservation support;
} MotionObservation;

/* No simulator, gait state machine or solver dependencies. */
int motion_evaluate(const MotionObservation*);
/* Decompose a wrench tracking error in the metric ||F||² + ||M/L||².
   Only two distinct point contacts impose the extra line-moment identity. */
void wrench_components(int count, const double arms[4][3], const double desired[6],
                       const double allocated[6], double *axis_nm, double *controllable_n);
#endif
