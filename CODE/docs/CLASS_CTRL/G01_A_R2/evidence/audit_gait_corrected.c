#include "internal.h"
#include "scheme_a/robot.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static void init(dw_context *c,dw_input*i) {
 assert(ctrl_init(c,&dw_default_params));
 *i=(dw_input){.dt_us=2000,.q_WB={1},.command={.mode=DW_TROT,.target_height=.42f}};
 c->R[0][0]=c->R[1][1]=c->R[2][2]=1;
 c->diag.stage=DW_WALK; c->x[2]=c->diag.height=.4202756f; c->diag.height_ref=.42;
 c->diag.cadence_hz=2; c->diag.duty=.57; c->diag.clearance=.07;
 c->diag.support_ratio=1; c->diag.desired_wrench[2]=c->diag.allocated_wrench[2]=126;
 for (int l=0;l<4;l++){
  memcpy(i->q+l*3,c->params->robot.stand,12);
  assert(dw_fk(&c->params->robot,l,i->q+l*3,c->diag.foot_B[l],c->J[l]));
  c->diag.foot[l].touch.value=c->diag.foot[l].load.value=c->diag.foot[l].stationary.value=1;
  c->diag.foot[l].touch.tag.valid=true;
  c->diag.foot[l].normal_N=32; c->diag.force_W[l][2]=31.5f; c->diag.weight[l]=1;
 }
}
static void bridge(int pulse) {
 dw_context c;dw_input i;GaitRuntime g;
 init(&c,&i);i.command.target_vx=.3f;c.x[3]=.25f;c.diag.accepted_vx=.25f;
 for(int l=0;l<4;l++)c.v[l][0]=-.25f;
 for(int n=1;n<=501;n++){
  i.now_us=n*2000;c.since_lift=.05f;
  i.dq[0]=pulse==1&&n==1 ? 14 : 0;
  c.v[0][0]=pulse==2&&n==1 ? 0 : -.25f;
  float cap=scheme_speed(&c,&i);
  if(n>1){memcpy(&g,c.scheme_state,sizeof g);assert(g.feedback.support.joint_rate==0 && g.feedback.support.slip==0);assert(cap>.299f);}
  if(n==1||n==2||n==40||n==501){
   memcpy(&g,c.scheme_state,sizeof g);
   printf("bridge,%d,%d,%g,%g,%g,%g,%g,%u\n",pulse,n,i.dq[0],c.x[3]+c.v[0][0],g.feedback.support.joint_rate,g.feedback.support.slip,cap,c.diag.explore_mode);
  }
 }
}
static void permanent(void) {
 dw_context c;dw_input i;init(&c,&i);c.diag.desired_wrench[2]=0;
 int leave=0,reenter=0;
 for(int n=1;n<=4000;n++){
  dw_stage before=c.diag.stage; i.now_us=n*2000;
  assert(plan(&c,&i,.002f,false));
  leave+=before==DW_WALK&&c.diag.stage==DW_GATHER;
  reenter+=before==DW_GATHER&&c.diag.stage==DW_WALK;
 }
 printf("permanent,%d,%d,%u\n",leave,reenter,c.retries);
 assert(leave==1 && !reenter);
}
static void multiple(void) {
 dw_context c;dw_input i;init(&c,&i);c.diag.desired_wrench[2]=0;
 unsigned wakes=0,launches=0,complete=0,active_prev=0;
 for(int n=1;n<=3900;n++){
  i.now_us=n*2000;
  /* First denial. After one full second of restored observations, repeat
     across the next diagonal. Touch arrives after a real released interval. */
  c.diag.desired_wrench[2]=n<700 || (n>=1550 && n<2400)?0:126;
  for(int l=0;l<4;l++){
   bool free=c.diag.phase[l]==DW_SWING&&c.phase_s[l]<.72f*(1-c.diag.duty)/c.diag.cadence_hz;
   c.diag.foot[l].touch.value=c.diag.foot[l].load.value=c.diag.foot[l].stationary.value=!free;
   c.diag.foot[l].normal_N=free?0:32;
  }
  dw_stage before=c.diag.stage;
  assert(plan(&c,&i,.002f,false));
  unsigned active=0;for(int l=0;l<4;l++)if(c.diag.phase[l]!=DW_STANCE)active|=1u<<l;
  if(before!=c.diag.stage){
   printf("stage,%d,%u,%u,%g,%u,%u\n",n,before,c.diag.stage,c.recover_s,c.retries,c.diag.guard_reason);
   if(before==DW_GATHER&&c.diag.stage==DW_WALK)wakes++;
  }
  if(active&&!active_prev){assert(active==5||active==10);launches++;printf("launch,%d,%u,%u\n",n,active,c.retries);}
  if(!active&&active_prev){complete++;printf("complete,%d,%u,%u\n",n,active_prev,c.retries);}
  active_prev=active;
 }
 printf("multiple,%u,%u,%u\n",wakes,launches,complete);
 assert(wakes>=2&&complete>=2);
}
static void pulse_recovery(void) {
 dw_context c;dw_input i;init(&c,&i);
 c.diag.stage=DW_GATHER;c.recovery_blocked=true;c.retries=1;c.recover_s=0;
 c.diag.desired_wrench[2]=126;
 for(int n=0;n<250;n++){
  i.now_us+=2000;assert(plan(&c,&i,.002f,false));
  assert(c.diag.stage==DW_GATHER); /* retry budget consumed with no success */
 }
 i.command.mode=DW_STAND;i.now_us+=2000;
 assert(plan(&c,&i,.002f,false));assert(c.diag.stage==DW_SUPPORT && c.retries==0);
 puts("retry_exhaustion_one_stand_exit_PASS");
}
static void second_degrade_during_flight(void) {
 dw_context c;dw_input i;init(&c,&i);
 unsigned entered=0,ended=0,woke=0;
 for(int n=1;n<=1350;n++){
  i.now_us=n*2000;
  c.diag.desired_wrench[2]=n<700?0:126;
  bool was_busy=false;
  for(int l=0;l<4;l++){
   was_busy|=c.diag.phase[l]!=DW_STANCE;
   bool free=c.diag.phase[l]==DW_SWING&&c.phase_s[l]<.72f*(1-c.diag.duty)/c.diag.cadence_hz;
   c.diag.foot[l].touch.value=c.diag.foot[l].load.value=c.diag.foot[l].stationary.value=!free;
   c.diag.foot[l].normal_N=free?0:32;
  }
  dw_stage before=c.diag.stage;
  bool degraded=n==945;
  if(degraded)assert(was_busy&&before==DW_WALK);
  assert(plan(&c,&i,.002f,degraded));
  if(degraded) {
   assert(c.diag.stage==DW_GATHER);
   entered=n;
   printf("gather_degraded_during_swing,%d,%g,%u\n",n,c.recover_s,c.retries);
  }
  if(entered&&was_busy&&c.diag.phase[0]==DW_STANCE&&c.diag.phase[1]==DW_STANCE&&c.diag.phase[2]==DW_STANCE&&c.diag.phase[3]==DW_STANCE&&!ended) {
   ended=n;
   printf("gather_all_feet_down,%d,%g,%u\n",n,c.recover_s,c.retries);
  }
  if(entered&&before==DW_GATHER&&c.diag.stage==DW_WALK) {
   woke=n;
   printf("gather_auto_retry_after_recent_degrade,%d,%g,%u,%u\n",n,c.recover_s,c.retries,woke-ended);
   break;
  }
 }
 assert(entered && ended && woke && woke-ended>=100);
}
int main(void){
 setvbuf(stdout,NULL,_IOLBF,0);
 puts("bridge_schema,case,tick,latest_joint_rate,latest_slip,retained_joint_rate,retained_slip,cap,explore_mode");
 for(int p=0;p<3;p++)bridge(p);
 permanent();multiple();pulse_recovery();second_degrade_during_flight();
 return 0;
}
