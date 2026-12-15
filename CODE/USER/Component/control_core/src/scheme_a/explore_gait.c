#include "robot.h"
#include <math.h>

static double clip(double x,double lo,double hi){return fmax(lo,fmin(hi,x));}

/* Index 0 interpolates between the start and cruise profiles. Positive
   indices select a fixed gait for offline identification with live guards. */
typedef struct {double hz,duty,z,height,placement;} GaitShape;
static const GaitShape samples[]={
    {2.15,0.56,0.29,0.070,1.0}, {2.35,0.55,0.29,0.065,1.0},
    {2.55,0.55,0.29,0.060,1.0}, {2.55,0.58,0.28,0.055,1.0},
    {2.75,0.56,0.28,0.055,1.0}, {2.35,0.55,0.30,0.060,0.90},
    {2.55,0.55,0.28,0.065,1.08}, {2.40,0.58,0.275,0.058,0.94},
    {2.65,0.56,0.28,0.056,1.0}, {2.85,0.56,0.28,0.054,1.0},
    {3.00,0.55,0.28,0.052,1.0}, {2.75,0.56,0.28,0.055,0.94}
};
int exploration_samples(void){return (int)(sizeof(samples)/sizeof(samples[0]));}

static GaitShape shape(const Config *c,double ref){
    if(c->gait_sample>0 && c->gait_sample<=exploration_samples())return samples[c->gait_sample-1];
    GaitShape a=samples[8],b=samples[5];
    double w=clip((ref-0.28)/0.27,0,1);
    return (GaitShape){a.hz+w*(b.hz-a.hz),a.duty+w*(b.duty-a.duty),
                       a.z+w*(b.z-a.z),a.height+w*(b.height-a.height),
                       a.placement+w*(b.placement-a.placement)};
}

void explore_commit(GaitRuntime *g,const Config *c,const RobotState *s,double ref)
{
    Explorer *x=&g->explorer;
    if(g->index==0)explore_finish_cycle(x,c,s->t);
    GaitShape goal=shape(c,ref);
    AdaptiveTrot *a=&g->adaptive;
    if(c->features&CADENCE)a->hz=goal.hz;
    if(c->features&DUTY)a->duty=goal.duty;
    double swing=(1-a->duty)/a->hz;
    if(c->features&CLEARANCE){
        double max_height=1.55*swing/3.75; /* peak vertical foot speed */
        a->height=clip(goal.height+(a->scuff?0.004:0),0.045,max_height);
    }
    if(a->delayed_contact && (c->features&DUTY))a->duty=fmax(0.50,a->duty-0.015);
    x->body_height+=clip(goal.z-x->body_height,-0.003,0.003);
    a->scuff=a->delayed_contact=0;a->last_commit=s->t;
}

void explore_landing(const GaitRuntime *g,const Config *c,const RobotState *s,
                     int leg,double ref,double end[3])
{
    const AdaptiveTrot *a=&g->adaptive;
    double swing=(1-a->duty)/a->hz;
    /* Exclude a blocked transfer from the next nominal stance prediction. */
    double period=g->explorer.period>0?g->explorer.period:1/a->hz;
    double stance=clip(period-swing,a->duty/a->hz,2*swing+0.04);
    double horizon=swing+0.5*stance*shape(c,ref).placement;
    double correction=0.08*(s->vel[0]-ref);
    double z=s->hip[leg][2]-0.004;
    double dy=end[1]-s->hip[leg][1]-s->vel[1]*swing;
    /* 2 x 0.213 m thigh/calf minus 16 mm extension reserve at touchdown. */
    double reach=sqrt(fmax(0,0.410*0.410-z*z-dy*dy));
    double hip=s->hip[leg][0]+s->vel[0]*swing;
    end[0]=clip(s->pos[0]+g->home_offset[leg][0]+s->vel[0]*horizon+correction,
                hip-reach,hip+reach);
}
