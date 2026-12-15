#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "telemetry.c"
#include "app_observer.h"
#include "app_control.h"
#include <rthw.h>
app_control_snapshot_t app_control_o01;
app_motor_observation_t app_motor_observation;
app_attitude_snapshot_t app_attitude_o01;
app_remote_snapshot_t app_remote_o01;
volatile app_runtime_stats_t app_runtime_stats;
static uint32_t ms, cyc;
uint32_t rt_tick_get(void){return ms;}
void rt_enter_critical(void){}
void rt_exit_critical(void){}
rt_base_t rt_hw_interrupt_disable(void){return 0;}
void rt_hw_interrupt_enable(rt_base_t level){(void)level;}
static uint32_t millis(void){return ms;}
static uint32_t cycles(void){return cyc;}
static int imu_read(void* b,size_t n) {
 app_attitude_snapshot_t a={.quaternion={1},.accel={0,0,9.80665f},.eskf_valid=true,.gyro_valid=true,.accel_valid=true,.mount_verified=true,.gyro_ms=ms,.accel_ms=ms}; assert(n==sizeof a);memcpy(b,&a,n);return n;
}
static int rc_read(void* b,size_t n) {
 app_remote_snapshot_t a={.mode=(ms<20||ms>=200)?DW_DISABLED:DW_STAND,.sample_ms=ms,.valid=true,.verified=true,.estop=(ms>=100&&ms<200)}; assert(n==sizeof a);memcpy(b,&a,n);return n;
}
__asm__(".pushsection .rodata.r1_wire,\"a\"\n"
        ".global g_pfnVectors, __flash_resident_end__, _sidata, dw_data_end, dw_data_start\n"
        "g_pfnVectors: .byte 0x5a\n"
        "__flash_resident_end__: .byte 0xff\n"
        "_sidata: dw_data_start: .byte 0xa5\n"
        "dw_data_end:\n.popsection\n");
static bool sink(void *arg,const uint8_t *frame,size_t n){(void)arg; return fwrite(frame,1,n,stdout)==n;}
int main(void){
 assert(app_control_register(imu_read,rc_read,millis,cycles));
 assert(telemetry_register(sink,NULL,cycles,550000000U));
 for(ms=0;ms<310;ms+=2) {
  cyc=550000*ms;
  motor_output_t in={.sample_ms=ms,.joint_mask=0xfff,.feedback_mask=0xfff};
  motor_target_t out={0};
  app_control_step(&in,7,ms>=20,&out);
  if(ms%10==0) {
    assert(app_control_read(&app_control_o01,sizeof app_control_o01)==sizeof app_control_o01);
    assert(app_control_o01.diag.tick==app_control_o01.tick);
    assert(app_control_o01.diag.epoch==7 && app_control_o01.diag.now_us==app_control_o01.now_us);
    if(ms>=200)assert(app_control_o01.diag.valid_stages==0 && app_control_o01.diag.observations==0);
    telemetry_poll(1,8191,ms);
  }
 }
}
