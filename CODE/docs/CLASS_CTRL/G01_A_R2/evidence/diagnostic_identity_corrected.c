#include <stdio.h>
#include <assert.h>
#include "dw_ctrl.h"
static dw_context c;
static dw_input i;
static dw_output o;
static void run(unsigned k,dw_mode mode,int estop,int permission) {
  i.tick=k; i.now_us=k*2000; i.dt_us=2000; i.epoch=23; i.permitted=permission;
  const dw_tag tag={i.now_us,true};
  i.command=(dw_command){.tag=tag,.mode=mode,.target_height=.36,.estop=estop};
  i.attitude=i.accel=i.gyro=tag;i.q_WB[0]=1;i.specific_force_B[2]=9.80665;
  for(int j=0;j<12;j++)i.joint[j]=tag;
  ctrl_step(&c,&i,&o);const dw_diag*d=ctrl_get_diag(&c);
  assert(o.tick==i.tick && o.epoch==i.epoch);assert(d->tick==i.tick && d->epoch==i.epoch && d->now_us==i.now_us);
  printf("in=%llu,%llu,%u out=%llu,%u,%u diag=%llu,%llu,%u,%u,%u\n",
    (unsigned long long)i.tick,(unsigned long long)i.now_us,i.epoch,
    (unsigned long long)o.tick,o.epoch,o.reason,(unsigned long long)d->tick,
    (unsigned long long)d->now_us,d->epoch,d->valid_stages,d->reason);
  if(mode==DW_DISABLED) assert(!o.torque_valid&&o.request_stop&&!d->valid_stages);
}
int main(void){
  assert(ctrl_init(&c,&dw_default_params));run(9,DW_DISABLED,0,0);
  run(10,DW_STAND,0,1);run(11,DW_STAND,1,1);run(12,DW_DISABLED,0,0);
}
