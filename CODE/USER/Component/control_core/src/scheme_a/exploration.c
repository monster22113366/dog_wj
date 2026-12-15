#include "robot.h"
#include <math.h>

/* Advance a probe only after two complete left/right gait cycles. All speeds
   are m/s. verified is observed mean forward speed, never the user request. */
static double clip(double x,double lo,double hi){return fmax(lo,fmin(hi,x));}

static int motion_risk(const GaitRuntime *g,const Config *c,const RobotState *s,Risk risk)
{
    const ControlFeedback *f=&g->feedback;
    const SupportObservation *o=&f->support;
    double roll=atan2(2*(s->quat[0]*s->quat[1]+s->quat[2]*s->quat[3]),
                      1-2*(s->quat[1]*s->quat[1]+s->quat[2]*s->quat[2]));
    double pitch=asin(clip(2*(s->quat[0]*s->quat[2]-s->quat[3]*s->quat[1]),-1,1));
    MotionObservation observation={
        .roll=roll,.pitch=pitch,.wx=s->omega[0],.wy=s->omega[1],
        .height=s->pos[2],.vz=s->vel[2],.torque_usage=f->torque_usage,
        .foot_error=f->tracking_error,.rate_limit=c->swing_dq_limit,
        .transfer_wait=g->phase==PREPARE?s->t-g->since:0,
        .support_valid=!f->support_failed && s->t>=f->time && s->t-f->time<=2*c->ctrl_dt,
        .contact_late=risk==CONTACT_DELAY,.support=*o
    };
    int bits=motion_evaluate(&observation);
    if(risk==PITCH || risk==RATE || risk==LOW_BODY)bits|=MOTION_POSE;
    return bits;
}

double explore_speed(GaitRuntime *g,const Config *c,const RobotState *s,Risk risk)
{
    Explorer *x=&g->explorer;
    if(!x->body_height){x->body_height=c->stand_height;x->candidate=0.30;}
    if(c->nominal_speed<x->last_request){
        /* A voluntary slowdown changes the commanded reference immediately.
           Retain only the already demonstrated part of the current frontier;
           a backoff can still lower it on this or any following tick. */
        double retained=fmax(0.30,fmax(c->nominal_speed,x->verified));
        x->candidate=fmin(x->candidate,retained);
        x->healthy_cycles=0;
    }
    x->last_request=c->nominal_speed;
    if(g->phase==PREPARE && c->nominal_speed==0 && g->adaptive.speed.ref<0.005 &&
       fabs(s->vel[0])<0.06){
        /* A new contact sequence must qualify again after standing still. */
        x->candidate=fmin(0.30,x->candidate);
        x->cycle_start=x->period=x->distance=x->reference_distance=x->impaired_time=0;
        x->healthy_cycles=0;x->launch_distance=x->peak_wait=x->risk_time=0;
        x->cycle_reasons=x->evidence=0;x->mode=TRACKING;
        return 0;
    }
    int bits=motion_risk(g,c,s,risk);
    if(g->phase==STEP || g->phase==PREPARE){
        x->distance+=s->vel[0]*c->ctrl_dt;
        x->reference_distance+=g->adaptive.speed.ref*c->ctrl_dt;
        if(bits){x->impaired_time+=c->ctrl_dt;x->cycle_reasons|=bits;}
        if(g->phase==PREPARE)x->peak_wait=fmax(x->peak_wait,s->t-g->since);
        x->risk_time=bits?x->risk_time+c->ctrl_dt:0;
        /* Remember the applied reference on the first rejected transfer at a
           frontier. Consecutive waits while already braking are one incident. */
        if((bits&MOTION_WAIT) && g->since!=x->refusal_start &&
           x->mode!=BACKOFF && g->adaptive.speed.ref>0.2){
            x->refusal_start=g->since;
            x->refused_speed=g->adaptive.speed.ref;
            if(x->refusals<4)x->refusals++;
            x->retry_after=s->t+4*(1<<x->refusals);
        }
        if((bits&MOTION_WAIT) || x->risk_time>=0.060){
            if(x->mode!=BACKOFF || s->t-x->last_backoff>=0.25){
                x->last_backoff=s->t;
                x->candidate=fmax(0.16,fmin(x->candidate-0.05,0.94*fmax(0.22,x->verified)));
                x->healthy_cycles=0;
            }
            x->mode=BACKOFF;x->cooldown=s->t+0.8;
            if(bits&MOTION_WAIT)g->recover_until=s->t+0.18;
        }
    }
    if(g->phase==RECOVER){x->mode=BACKOFF;x->cooldown=s->t+0.8;x->healthy_cycles=0;}
    return fmin(c->nominal_speed,x->candidate);
}

void explore_finish_cycle(Explorer *x,const Config *c,double now)
{
    if(x->cycle_start>0){
        double period=now-x->cycle_start;
        double vx=x->distance/period,ref=x->reference_distance/period;
        x->period=period;
        x->evidence=x->cycle_reasons;
        if((ref-vx)*period>0.012)x->evidence|=MOTION_TRACKING;
        /* Budget one half of the smaller diagonal's capture margin for
           increasing velocity. Reserve observed displacement over the 40 ms
           loading interval plus 2 mm for the foot/contact-point model. */
        x->launch_reserve=0.045-x->launch_distance-0.002-0.04*fabs(ref-vx);
        double increment=clip(0.5*x->launch_reserve/fmax(0.1,x->capture_time),0,0.035);
        int slow=(x->evidence&MOTION_TRACKING)!=0;
        int good=x->impaired_time<0.10*period && x->peak_wait<0.115 &&
                 (ref-vx)*period<0.024 && now>=x->cooldown;
        if(x->launch_reserve<0 && now>=x->cooldown && vx>0.16){
            x->candidate=fmax(0.16,fmin(x->candidate-0.02,0.96*vx));
            x->mode=BACKOFF;x->last_backoff=now;x->cooldown=now+0.8;
            x->healthy_cycles=0;
        }else if(good && ref>=fmin(x->candidate,c->nominal_speed)-0.02){
            if(!x->healthy_cycles)x->qualifying_vx=vx;
            x->qualifying_vx=fmin(x->qualifying_vx,vx);
            if(++x->healthy_cycles>=(slow?4:2)){
                x->verified=fmax(x->verified,fmax(0,x->qualifying_vx));
                if(slow)increment*=0.5;
                if(x->refusals){
                    if(now<x->retry_after){
                        /* Measured failing command less one normal probe. */
                        increment=fmin(increment,x->refused_speed-0.035-x->candidate);
                    }else if(x->candidate>=x->refused_speed-0.035){
                        increment=fmin(increment,0.006);
                        if(vx>x->refused_speed && x->peak_wait<0.08)x->refusals=0;
                    }
                }
                x->mode=TRACKING;
                if(increment>=0.002 && x->candidate<c->nominal_speed){
                    x->candidate=fmin(c->nominal_speed,x->candidate+increment);
                    x->mode=PROBING;
                }
                x->healthy_cycles=0;
            }
        }else{
            x->healthy_cycles=0;
            if(now>=x->cooldown && (x->impaired_time>0.22*period || ref-vx>0.09)){
                x->candidate=fmax(0.16,fmin(x->candidate-0.035,fmax(0.22,vx)));
                x->mode=BACKOFF;x->last_backoff=now;x->cooldown=now+0.8;
            }else if(now>=x->cooldown)x->mode=TRACKING;
        }
    }
    x->cycle_start=now;x->distance=x->reference_distance=x->impaired_time=x->peak_wait=0;
    x->launch_distance=0;
    x->cycle_reasons=0;
}

