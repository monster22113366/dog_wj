#include "robot.h"
#include <math.h>

void assess_speed(SpeedProtection *p,Risk risk,double request,double dt){
    if(p->state==HALTED || risk==INVALID || risk==GAIT_STOP){
        p->state=HALTED;p->cap=0;p->reason=risk;return;
    }
    p->evidence=risk==CLEAR?0:p->evidence+dt;
    p->quiet=risk==CLEAR?p->quiet+dt:0;
    if(p->state==NORMAL)p->cap=request;
    if(p->evidence>=0.050 && (p->state==NORMAL || p->state==RESTORE)){
        p->cap=fmax(0,fmin(request,p->ref)-0.06);
        p->state=LIMITED;p->reason=risk;
    }else if(p->state==LIMITED && p->ref<=p->cap+0.001){
        p->state=HOLD;p->quiet=0;
    }else if(p->state==HOLD && p->quiet>=0.8){
        p->state=RESTORE;p->reason=CLEAR;
    }else if(p->state==RESTORE){
        p->cap=fmin(request,p->cap+0.12*dt);
        if(p->cap>=request)p->state=NORMAL;
    }
}

Risk trot_risk(const GaitRuntime *g,const RobotState *s){
    Risk risk=CLEAR;
    double pitch_sine=2*(s->quat[0]*s->quat[2]-s->quat[3]*s->quat[1]);
    if(fabs(pitch_sine)>0.12)risk=PITCH;
    else if(fabs(pitch_sine)>0.09 && hypot(s->omega[0],s->omega[1])>1.7)risk=RATE;
    else if(s->pos[2]<0.25)risk=LOW_BODY;
    else if(g->phase==PREPARE && s->t-g->since>0.30 &&
            g->adaptive.speed.ref-g->adaptive.filtered_vx>0.15)risk=SUPPORT_WAIT;
    else for(int i=0;i<LEGS;i++)
        if(g->leg[i].mode==TOUCHDOWN_SEARCH && s->t-g->leg[i].since>0.07)
            risk=CONTACT_DELAY;
    return risk;
}
