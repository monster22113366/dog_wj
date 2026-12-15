#include "internal.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
static dw_context c;
static dw_input i;
static dw_params p;
static int count;

static void start(void) {
  p=dw_default_params;
  assert(ctrl_init(&c,&p));
  memset(&i,0,sizeof i);
  i.q_WB[0]=1;
  i.specific_force_B[2]=9.81f;
  for(int l=0;l<4;l++) {
    memcpy(i.q+3*l,p.robot.stand,3*sizeof(float));
  }
}
static void tick(unsigned dt, int mask, float N, int fresh_samples) {
  i.now_us+=dt;
  for(int l=0;l<4;l++) {
    float x[3],J[3][3],g[3]; const float up[3]={0,0,1};
    assert(dw_fk(&p.robot,l,i.q+3*l,x,J));
    dw_gravity(i.q+3*l,l,up,g);
    for(int j=0;j<3;j++) {
      int a=3*l+j;
      i.joint[a]=(dw_tag){i.now_us,true};
      if(fresh_samples) i.feedback[a]=(dw_tag){i.now_us,!!(mask&(1<<l))};
      i.tau_feedback[a]= mask&(1<<l) ? g[j]-J[2][j]*N : 0;
    }
  }
  i.gyro=(dw_tag){i.now_us,true};
  i.accel=(dw_tag){i.now_us,true};
  count=estimate(&c,&i,dt*1e-6f);
  assert(count>=0);
}
static void show(const char *name) {
  printf("%s,%llu,%d,%d,%d,%d,%g,%g,%g,%g,%g,%g,%g\n",name,
    (unsigned long long)i.now_us,count,c.diag.foot[0].touch.value,
    c.diag.foot[0].load.value,c.diag.foot[0].stationary.value,c.diag.foot[0].normal_N,
    c.diag.foot[0].touch.confidence,c.diag.foot[0].load.confidence,
    c.diag.foot[0].stationary.confidence,c.x[0],c.x[3],c.x[2]);
}
static void save(const char *name) {
  FILE *f=fopen(name,"w"); assert(f);
  for(int j=0;j<18;j++){fprintf(f,"%.9g",c.x[j]);for(int k=0;k<18;k++)fprintf(f,",%.9g",c.P[j][k]);fputc('\n',f);}
  fclose(f);
}
int main(void) {
  puts("scenario,time_us,stationary_count,touch,load,stationary,proxy_N,touch_conf,load_conf,static_conf,x_m,vx_mps,z_m");
  start();
  for(int k=0;k<3;k++) tick(2000,15,35,1);
  show("first_batch_correction");
  save("first_correction.csv");
  start();
  for(int k=0;k<12;k++) tick(2000,0,0,1);
  show("airborne_zero_effort");
  for(int k=0;k<12;k++) tick(2000,15,0,1);
  show("no_vertical_effort_beyond_gravity");
  for(int k=0;k<3;k++) tick(2000,15,4,1);
  show("light_touch_without_load");
  for(int k=0;k<12;k++) tick(2000,15,35,1);
  show("four_stationary_loaded");
  tick(2000,15,35,0);
  show("duplicate_torque_sample");
  assert(c.observed[0]==i.now_us-2000);
  for(int k=0;k<11;k++) tick(2000,15,35,0);
  show("stale_effort");
  assert(count==0);
  c.diag.phase[0]=DW_SWING;
  for(int k=0;k<16;k++) tick(2000,15,35,1);
  show("swing_early_touch");
  // Tangential foot slip independent of the intended gait phase.
  i.dq[1]=2;
  tick(2000,15,35,1);
  show("one_foot_moving");
  assert(count==3);
  i.dq[1]=0;
  for(int k=0;k<3;k++) tick(2000,14,35,1);
  show("one_effort_invalid");
  for(int k=0;k<3;k++) tick(2000,5,35,1);
  show("diagonal_a");
  for(int k=0;k<4;k++) tick(2000,10,35,1);
  show("diagonal_b");
  for(int k=0;k<60000;k++) tick(k%2 ? 3000:1000,15,35,1);
  show("long_static_after_alternating_support");
  save("long.csv");
  start();
  tick(2000,0,0,1);
  i.specific_force_B[0]=2.0f;
  for(int k=0;k<50;k++) tick(k%2 ? 3000:1000,0,0,1);
  show("unobserved_2ms2_for_100ms");
  save("prediction.csv");
  assert(fabs(c.x[0]-.01)<1e-6 && fabs(c.x[3]-.2)<1e-6);
  i.specific_force_B[0]=0;
  // Known +0.30 m/s error (e.g. bias during loss), robot now physically stationary.
  // Loaded contacts all valid and physically stationary; dq=gyro=0.
  c.x[3]=.3f;
  for(int k=0;k<150;k++) tick(2000,15,35,1);
  show("reacquire_with_0p30mps_error");
  assert(count>=2 && fabsf(c.x[3])<.01f && fabsf(c.x[0])<.02f);
  start();
  float goal[4][3], prev[12];
  for(int l=0;l<4;l++){float J[3][3]; assert(dw_fk(&p.robot,l,i.q+3*l,goal[l],J));}
  for(int k=0;k<140;k++) {
    memcpy(prev,i.q,sizeof prev);
    for(int l=0;l<4;l++){
      float pos[3]; memcpy(pos,goal[l],sizeof pos); pos[0]-=.0002f*k;
      assert(dw_ik(&p.robot,l,pos,prev+3*l,i.q+3*l));
      for(int a=0;a<3;a++) i.dq[3*l+a]=(i.q[3*l+a]-prev[3*l+a])/.002f;
    }
    tick(2000,15,35,1);
  }
  show("planted_feet_known_horizontal_speed");
  assert(fabs(c.x[3]-.1f)<.005f && count==4);
  // IMU acceleration one packet ago, identical held values; constant yaw rate
  // and known IMU lever-arm, centered base is stationary.
  start();
  p.robot.imu_B[0]=.1f;
  i.omega_B[2]=2;
  i.specific_force_B[0]=-.4f;
  for(int k=0;k<50;k++) {
    float a=.004f*k; i.q_WB[0]=cosf(a*.5f); i.q_WB[3]=sinf(a*.5f);
    tick(2000,0,0,1);
  }
  show("imu_lever_arm_pure_yaw");
  assert(hypotf(c.x[3],c.x[4])<1e-6);
  return 0;
}
