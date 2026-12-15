#include "motion_capacity.h"
#include <math.h>

int motion_evaluate(const MotionObservation *m){
    const SupportObservation *o=&m->support;
    /* 60 ms forecast bridges two-foot and loading phases. Evaluate unavoidable
       moment jointly with body response, and solver budget with physical residual. */
    double tilt=hypot(m->roll+0.06*m->wx,m->pitch+0.06*m->wy);
    int bits=0;
    if(!isfinite(m->height) || !isfinite(m->vz) || !isfinite(o->axis_moment) ||
       !isfinite(m->torque_usage) || !isfinite(m->foot_error) || !isfinite(o->joint_margin) ||
       !isfinite(o->reach_margin) || !isfinite(o->joint_rate) || !isfinite(o->slip) || !isfinite(o->friction_usage))
        return MOTION_SUPPORT|MOTION_POSE;
    if(!isfinite(tilt) || tilt>0.18 || (fabs(o->axis_moment)>25 && tilt>0.14) ||
       m->height+0.06*m->vz<0.245)bits|=MOTION_POSE;
    if(!m->support_valid || m->contact_late || m->torque_usage>0.88 ||
       !isfinite(o->controllable_force) || o->friction_usage>0.86 || o->slip>0.20 ||
       (o->controllable_force>(o->quality_limited?28:35) &&
        (tilt>0.12 || m->torque_usage>0.72)))bits|=MOTION_SUPPORT;
    if((o->reach_margin<0.016 && m->foot_error>0.045) || o->joint_margin<0.065 || o->joint_rate>m->rate_limit || m->foot_error>0.085)
        bits|=MOTION_KINEMATICS;
    if(m->transfer_wait>0.12)bits|=MOTION_WAIT;
    return bits;
}
