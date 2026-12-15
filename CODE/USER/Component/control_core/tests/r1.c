#include "../src/actuate.c"
#include <assert.h>
#include <stdio.h>
static void nominal(dw_context *c, dw_input *i) {
  assert(ctrl_init(c, &dw_default_params));
  *i = (dw_input){.dt_us = 2000};
  c->R[0][0] = c->R[1][1] = c->R[2][2] = 1;
  c->diag.stage = DW_SUPPORT;
  c->x[2] = c->diag.height = .4202756f;
  c->diag.height_ref = .42f;
  for (int l = 0; l < 4; l++) {
    memcpy(i->q + 3 * l, c->params->robot.stand, 12);
    dw_fk(&c->params->robot, l, i->q + 3 * l, c->diag.foot_B[l], c->J[l]);
    c->diag.foot[l].load.value = c->diag.foot[l].stationary.value =
        c->diag.foot[l].touch.value = true;
    c->diag.foot[l].normal_N = 35;
    c->diag.weight[l] = 1;
  }
}
static void vmc(void) {
  for (int n = 0; n < 17; n++)
    for (int a = 0; a < 3; a++) {
      dw_context c;
      dw_input i;
      nominal(&c, &i);
      float yaw = (n - 8) * .4f, ang = .1f, co = cosf(yaw), si = sinf(yaw);
      float local[3][3] = {
          {1, 0, 0}, {0, cosf(ang), -sinf(ang)}, {0, sinf(ang), cosf(ang)}};
      if (a == 1) {
        float t[3][3] = {
            {cosf(ang), 0, sinf(ang)}, {0, 1, 0}, {-sinf(ang), 0, cosf(ang)}};
        memcpy(local, t, sizeof t);
      }
      if (a == 2) {
        float t[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
        memcpy(local, t, sizeof t);
      }
      for (int k = 0; k < 3; k++) {
        c.R[0][k] = co * local[0][k] - si * local[1][k];
        c.R[1][k] = si * local[0][k] + co * local[1][k];
        c.R[2][k] = local[2][k];
      }
      c.yaw = yaw + (a == 2 ? ang : 0);
      wrench(&c);
      float moment = -dw_default_params.control.angle_gain[a] * ang;
      if (a == 2)
        moment = -moment;
      float expected[3] = {a == 0   ? co * moment
                           : a == 1 ? -si * moment
                                    : 0,
                           a == 0   ? si * moment
                           : a == 1 ? co * moment
                                    : 0,
                           a == 2 ? moment : 0};
      for (int k = 0; k < 3; k++)
        assert(fabsf(c.diag.desired_wrench[3 + k] - expected[k]) < 1e-4f);
    }
  puts("PASS VMC headings and independent roll pitch yaw including wrap");
}
static void combined_vmc(void){
 for(int n=0;n<9;n++){
  dw_context c;dw_input i;nominal(&c,&i);
  float y=(n-4)*.8f,r=.07f,p=-.05f,cy=cosf(y),sy=sinf(y),cr=cosf(r),sr=sinf(r),cp=cosf(p),sp=sinf(p);
  float R[3][3]={{cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr},{sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr},{-sp,cp*sr,cp*cr}};
  memcpy(c.R,R,sizeof R);c.yaw=y+.09f;c.diag.yaw_rate=.15f;
  float wW[3]={cy*.1f+sy*.2f,sy*.1f-cy*.2f,.3f};
  for(int k=0;k<3;k++){c.omega[k]=0;for(int a=0;a<3;a++)c.omega[k]+=R[a][k]*wW[a];}
  wrench(&c);float h[3]={-120*.07f-18*.1f,125*.05f+20*.2f,65*.09f+12*(.15f-.3f)};
  assert(fabsf(c.diag.desired_wrench[3]-(cy*h[0]-sy*h[1]))<1e-4f);
  assert(fabsf(c.diag.desired_wrench[4]-(sy*h[0]+cy*h[1]))<1e-4f);
  assert(fabsf(c.diag.desired_wrench[5]-h[2])<1e-4f);
 }
 puts("PASS combined roll pitch yaw and three-axis angular damping");
}
static void kinematics(void) {
  const dw_robot_params *p = &dw_default_params.robot;
  for (int l = 0; l < 4; l++) {
    for (int j = 0; j <= 100; j++) {
      float q[3] = {0, -j * .01f, j * .006f};
      assert(dw_control_q(p, q));
    }
    for (int side = -1; side <= 1; side += 2) {
      float root = side < 0 ? atan2f(.009576564f, -.026311393f) - 3.14159265f
                            : atan2f(.009576564f, -.026311393f);
      for (int j = -2; j <= 2; j++) {
        float q[3] = {0, side < 0 ? 0 : -1.4f,
                      (side < 0 ? 0 : -1.4f) + root + .01f * j};
        assert(!dw_control_q(p, q));
      }
    }
  }
  dw_context c;
  dw_input i;
  nominal(&c, &i);
  c.diag.foot_goal_W[0][0] = 2;
  c.diag.foot_goal_W[0][1] = -.17f;
  assert(!swing(&c, &i, 0));
  assert(c.diag.ik_status[0] != 1);
  puts("PASS KIN connected branch and IK unreachable rejection");
}
static bool sample_plan(dw_context *c,dw_input *i) {
  i->now_us+=2000;
  for(int l=0;l<4;l++)c->diag.foot[l].load.tag=(dw_tag){i->now_us,true};
  return plan(c,i,.002f,false);
}
static void feedback(void) {
  dw_context c;
  dw_input i;
  nominal(&c, &i);
  c.diag.stage = DW_RISE;
  c.elapsed = 2.001f;c.phase_rate=1;
  c.diag.cadence_hz = 2;
  c.diag.duty = .57f;
  i.command.mode = DW_STAND;
  i.command.target_height = .42f;
  i.q[1] = -.2f;c.diag.foot[0].load.value=false;
  for (int n = 0; n < 50; n++) {
    assert(sample_plan(&c,&i));
    assert(c.diag.stage == DW_RISE && c.transfer == 0);
  }
  i.q[1] = -1;c.diag.foot[0].load.value=true;
  c.diag.support_ratio = 1;
  for (int n = 0; n < 180; n++) {
    assert(sample_plan(&c,&i));
    c.diag.support_ratio = 1;
  }
  assert(c.diag.stage == DW_SUPPORT);
  dw_params p = dw_default_params;
  for (int a = 0; a < 12; a++)
    p.control.tau_limit[a] = .02f;
  c.params = &p;
  c.diag.stage = DW_SUPPORT;
  i.dt_us = 2000;
  dw_output o = {0};
  for (int n = 0; n < 30; n++)
    assert(actuate(&c, &i, &o));
  assert(c.diag.support_ratio < .05f && (c.diag.reason & DW_QP));
  puts("PASS MODE delayed feedback handoff and QP capacity degradation");
}
static void loaded_handoff(void){
 dw_context c;dw_input i;nominal(&c,&i);c.diag.stage=DW_RISE;c.elapsed=2.001f;c.phase_rate=1;c.loaded_s=0;c.diag.cadence_hz=2;c.diag.duty=.57f;
 i.command.mode=DW_STAND;i.command.target_height=.42f;
 for(int l=0;l<4;l++){i.q[3*l+1]=-.85f;i.tau_feedback[3*l+1]=48*(-1-i.q[3*l+1]);}
 for(int n=0;n<80;n++){c.diag.support_ratio=1;assert(sample_plan(&c,&i));}
 assert(c.transfer>0&&c.diag.rise_error>.14f&&c.diag.rise_load_error<.001f);
 float hold=c.transfer;c.diag.foot[0].load.value=false;
 for(int n=0;n<20;n++)assert(sample_plan(&c,&i));
 assert(c.transfer<hold && c.transfer==0);c.diag.foot[0].load.value=true;
 for(int n=0;n<180;n++){c.diag.support_ratio=1;assert(sample_plan(&c,&i));}
 assert(c.diag.stage==DW_SUPPORT&&c.transfer==1);
 puts("PASS loaded 0.15-rad elastic PD offset hands off; temporary loss withdraws transfer");
}
static void parameters(void) {
  dw_context c;
  dw_input i;
  nominal(&c, &i);
  dw_params p = dw_default_params;
  c.params = &p;
  c.body_ref[0] = .02f;
  c.body_ref[1] = .03f;
  wrench(&c);
  float old[6];
  memcpy(old, c.diag.desired_wrench, sizeof old);
  p.control.position_gain[0] *= 2;
  wrench(&c);
  assert(fabsf(c.diag.desired_wrench[0] - old[0] * 2) < 1e-4f &&
         c.diag.desired_wrench[1] == old[1]);
  puts("PASS PARAM isolated X gain response");
}
static void exploration(void) {
  for (int sign = -1; sign <= 1; sign++) {
    dw_context c;
    dw_input i;
    nominal(&c, &i);
    i.command.mode = DW_TROT;
    i.command.target_vx = sign * .3f;
    i.command.target_yaw_rate = .2f;
    c.diag.stage = DW_WALK;
    c.diag.cadence_hz = 2;
    c.diag.duty = .57f;
    c.diag.clearance = .07f;
    c.diag.support_ratio = 1;
    for (int n = 0; n < 2000; n++) {
      i.now_us += 2000;
      float cap = scheme_speed(&c, &i);
      assert(isfinite(cap) && cap >= 0 && cap <= .3f + .00001f);
      c.diag.accepted_vx = sign * cap;
      c.x[3] = sign * cap;
      if (n % 125 == 0) {
        scheme_commit(&c, &i);
        assert(c.diag.cadence_hz > 2 && c.diag.cadence_hz < 3);
      }
    }
    c.diag.support_ratio = 0;
    c.diag.torque_usage = 1;
    for (int n = 0; n < 100; n++) {
      i.now_us += 2000;
      scheme_speed(&c, &i);
    }
    if (sign)
      assert(c.diag.explore_mode == 2);
  }
  puts("PASS PORT 6000 exploration ticks, signed requests and support backoff");
}
static void recovery(void) {
  dw_context c;
  dw_input i;
  nominal(&c, &i);
  c.diag.stage = DW_WALK;
  c.diag.cadence_hz = 2;
  c.diag.duty = .57f;
  c.diag.desired_wrench[2] = 0;
  i.command.mode = DW_TROT;
  int retries = 0;
  for (int n = 0; n < 2500; n++) {
    dw_stage before = c.diag.stage;
    assert(sample_plan(&c,&i));
    if (before == DW_GATHER && c.diag.stage == DW_WALK)
      retries++;
  }
  assert(c.diag.stage == DW_GATHER && retries == 0);
  c.diag.desired_wrench[2] = 126;
  for (int n = 0; n < 120; n++)
    assert(sample_plan(&c,&i));
  assert(c.diag.stage == DW_WALK);
  puts("PASS GAIT permanent block has no repeated launches, stable recovery "
       "permits retry");
}
int main(void) {
  recovery();
  exploration();
  vmc();combined_vmc();
  kinematics();
  feedback();
  loaded_handoff();parameters();
}
