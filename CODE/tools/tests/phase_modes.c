#include "dw_ctrl.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static dw_context c;
static dw_input i;
static dw_output o;
static bool loaded;
static void step(void) {
  i.tick++;i.now_us+=i.dt_us;
  dw_tag t={i.now_us,true};
  i.attitude=i.gyro=i.accel=t;
  for(int a=0;a<12;a++){i.joint[a]=t;i.feedback[a]=(dw_tag){i.now_us,loaded};}
  i.command.tag=t;
  ctrl_step(&c,&i,&o);
}
static void init(void) {
  loaded=false;
  assert(ctrl_init(&c,&dw_default_params));
  i=(dw_input){.epoch=9,.dt_us=2000,.permitted=true,.q_WB={1},.specific_force_B={0,0,9.81f},.command.target_height=.36f};
  for(int l=0;l<4;l++){i.q[l*3]=.11f;i.q[1+l*3]=-.2f;i.q[2+l*3]=.3f;i.dq[1+l*3]=-.35f;}
  step();
  assert(!o.torque_valid&&o.request_stop);
}
static void record(const char *name) {
  printf("%s,%llu,%u,%d,%d,%d,%d,%d,%u,%.9g,%.9g,%.9g,%.9g\n",name,(unsigned long long)i.tick,i.epoch,c.diag.stage,o.mode,o.health,o.torque_valid,o.request_stop,o.reason,i.q[1],c.q_ref[1],c.dq_ref[1],o.tau_joint[1]);
}
int main(void) {
  const struct {float u;} p[]={{0},{.125},{.25},{.5},{.75},{.99}};
  puts("test,tick,epoch,stage,mode,health,valid,stop,reason,hip_measured,hip_ref,hip_ref_vel,hip_torque");
  init();
  i.command.mode=DW_STAND;step();record("rise_begin");
  assert(c.diag.stage==DW_RISE&&fabs(c.q_ref[1]-i.q[1])<1e-7&&fabs(c.dq_ref[1]-i.dq[1])<1e-7);
  unsigned total=0;
  for(size_t k=0;k<sizeof p/sizeof p[0];k++){
    unsigned goal=(unsigned)(p[k].u*1000+.5f);
    while(total<goal){step();total++;if(o.request_stop)break;}
    if(o.request_stop){assert(o.reason==DW_TRACKING);break;}
    double u=((double)total*.002-c.phase_delay)/2,t=u*2, v=-.35,T=2,dq=-1.+.2;
    const double a3=(10*dq-6*v*T)/(T*T*T),a4=(-15*dq+8*v*T)/pow(T,4),a5=(6*dq-3*v*T)/pow(T,5);
    double ref=-.2+v*t+a3*pow(t,3)+a4*pow(t,4)+a5*pow(t,5);
    double vel=v+3*a3*t*t+4*a4*t*t*t+5*a5*t*t*t*t;
    assert(fabs(c.q_ref[1]-ref)<4e-5 && fabs(c.dq_ref[1]-vel*c.phase_rate)<4e-5);
    record("independent_quintic");
  }
  for(int k=0;k<30&&!o.request_stop;k++)step();
  assert(o.request_stop && o.reason==DW_TRACKING && !o.torque_valid);
  assert(c.phase_rate==0 && c.elapsed < 1.01 && c.phase_delay>.1f);
  record("unsupported_pauses_then_revokes");
  init();
  i.command.mode=DW_TROT;step();record("disabled_to_trot_starts_rise");
  assert(c.diag.stage==DW_RISE&&o.mode==DW_STAND&&o.torque_valid);
  i.command.estop=true;step();record("estop");assert(o.request_stop&&o.reason==DW_STOP);
  i.command.estop=false;step();record("released_estop_held_trot");assert(o.request_stop&&o.reason==DW_REARM);
  i.command.mode=DW_DISABLED;step(); i.command.mode=DW_STAND;step();
  assert(o.torque_valid);record("explicit_disabled_rearm");
  i.epoch++;step();record("epoch_revoke");assert(o.request_stop&&o.reason==DW_PERMISSION);
  step(); assert(o.request_stop&&o.reason==DW_REARM);
  init();
  i.command.mode=DW_STAND;step();
  for(int n=0;n<200;n++)step();
  i.command.mode=DW_DISABLED;step();record("interrupt_rise_lower"); assert(c.diag.stage==DW_LOWER&&o.torque_valid);
  i.command.mode=DW_STAND;
  int n=0;
  for(; n<2000&&!o.request_stop;n++){
    memcpy(i.q,c.q_ref,sizeof i.q);memcpy(i.dq,c.dq_ref,sizeof i.dq);step();
  }
  assert(n<2000&&c.diag.stage==DW_OFF&&o.request_stop&&!c.armed);
  record("lower_completes_despite_new_stand");
  step();record("lower_requires_disabled_rearm");assert(o.request_stop&&o.reason==DW_REARM);
  init();
  loaded=true;
  memset(i.dq,0,sizeof i.dq);
  for (int l=0;l<4;l++) {
    float x[3],J[3][3];
    memcpy(i.q+l*3,dw_default_params.robot.stand,3*sizeof(float));
    assert(dw_fk(&dw_default_params.robot,l,i.q+l*3,x,J));
    for(int k=0;k<3;k++)i.tau_feedback[l*3+k]=-45*J[2][k];
  }
  i.command.mode=DW_STAND;
  i.command.target_height=.42f;
  // Wait for the loaded compliance observation before comparing wrenches.
  for(int k=0;k<1700;k++)step();
  assert(c.diag.stage==DW_SUPPORT&&o.torque_valid&&o.health==DW_NORMAL);
  const float fup=c.diag.desired_wrench[2],href=c.diag.height_ref;
  i.command.target_height=.30f;
  for(int k=0;k<130;k++)step();
  assert(c.diag.height_ref<href-.02f && c.diag.desired_wrench[2]<fup-10 && o.torque_valid);
  record("stand_reduce_height");
  i.command.target_height=.42f;
  for(int k=0;k<130;k++)step();
  assert(c.diag.height_ref>href-.001f && fabsf(c.diag.desired_wrench[2]-fup)<.1f && o.torque_valid);
  record("stand_increase_height");
  i.command.mode=DW_TROT;step();
  assert(c.diag.stage==DW_WALK&&o.mode==DW_TROT && c.diag.accepted_vx==0 && c.diag.yaw_rate==0);
  record("zero_speed_stand_to_trot");
  for(int k=0;k<75;k++){step();assert(o.mode==DW_TROT);}
  i.command.mode=DW_STAND;step();
  assert(c.diag.stage==DW_SUPPORT&&o.mode==DW_STAND);
  record("trot_to_stand_before_swing");
  i.command.mode=DW_TROT;i.command.target_vx=-.18f;i.command.target_yaw_rate=.45f;i.command.target_height=.34f;
  for(int k=0;k<45;k++)step();
  assert(c.diag.stage==DW_WALK && c.diag.accepted_vx<0 && c.diag.yaw_rate>0 && c.diag.height_ref<.42f);
  record("combined_velocity_yaw_height");
  i.command.mode=DW_DISABLED;step();
  assert(c.diag.stage==DW_GATHER&&o.torque_valid);
  for(int k=0;k<220 && c.diag.stage!=DW_LOWER;k++)step();
  assert(c.diag.stage==DW_LOWER&&o.torque_valid);
  record("trot_gather_to_lower");
  return 0;
}
