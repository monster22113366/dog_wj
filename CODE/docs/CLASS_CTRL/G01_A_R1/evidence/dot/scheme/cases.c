/* Independent G01-A checks. Include unchanged TU for static wrench/swing;
   link production objects for planner, QP, FK, controller and estimator. */
#include "actuate.c"
#include <assert.h>
#include <stdio.h>
static void nominal(dw_context *c, dw_input *in) {
  assert(ctrl_init(c,&dw_default_params));
  c->R[0][0]=c->R[1][1]=c->R[2][2]=1;
  c->x[2]=c->diag.height=c->diag.height_ref=.36f;
  for(int l=0;l<4;l++){
    memcpy(in->q+3*l,c->params->robot.stand,3*sizeof(float));
    assert(dw_fk(&c->params->robot,l,in->q+3*l,c->diag.foot_B[l],c->J[l]));
    c->diag.foot[l].touch.value=c->diag.foot[l].stationary.value=true;
    c->diag.foot[l].touch.tag.valid=c->diag.foot[l].stationary.tag.valid=true;
    c->diag.foot[l].normal_N=32;
    c->diag.weight[l]=1;
  }
  in->command.mode=DW_TROT;
  in->command.target_height=.36f;
  c->diag.stage=DW_WALK;
  c->diag.cadence_hz=2;
  c->diag.duty=.57f;
  c->diag.clearance=.07f;
}
static void check_wrench(void){
  dw_context c;
  dw_input in={0};
  nominal(&c,&in);
  float a=.10f, co=cosf(a),si=sinf(a);
  // yaw pi/2 followed by local roll 0.1rad. World rotation axis +Y.
  const float R[3][3]={{0,-co,si},{1,0,0},{0,si,co}};
  memcpy(c.R,R,sizeof R);
  c.yaw=atan2f(1,0);
  wrench(&c);
  printf("roll_0.1_yaw_90 world_proportional_Nm %.8g %.8g %.8g physical_expected 0 -12 0\n",c.diag.desired_wrench[3],c.diag.desired_wrench[4],c.diag.desired_wrench[5]);
  assert(fabsf(c.diag.desired_wrench[3]+12)<.001f && fabsf(c.diag.desired_wrench[4])<.001f);
}
static void check_swing(void){
  dw_context c; dw_input in={0};
  nominal(&c,&in);
  for(int l=0;l<4;l++){
    c.diag.foot_goal_W[l][0]=2;
    c.diag.foot_goal_W[l][1]=c.diag.foot_B[l][1];
    c.diag.foot_goal_W[l][2]=c.x[2]+c.diag.foot_B[l][2];
  }
  bool ok=swing(&c,&in,0);
  float e[3],J[3][3];
  bool legal=dw_fk(&c.params->robot,0,c.q_ref,e,J);
  float err=hypotf(hypotf(e[0]-c.diag.foot_goal_W[0][0],e[1]-c.diag.foot_goal_W[0][1]),e[2]+c.x[2]-c.diag.foot_goal_W[0][2]);
  printf("unreachable_swing accepted=%d valid_final_FK=%d residual_m=%.8g q_ref_rad=%g,%g,%g\n",ok,legal,err,c.q_ref[0],c.q_ref[1],c.q_ref[2]);
  assert(ok && legal && err>1);
}
static void check_retry(void){
  dw_context c; dw_input in={0};
  nominal(&c,&in);
  c.diag.desired_wrench[2]=0; // permanently blocked by prior-wrench guard.
  int gather=0,restart=0,launch=0;
  for(int t=0;t<2500;t++){
    dw_stage prev=c.diag.stage;
    assert(plan(&c,&in,.002f,false));
    if(prev!=DW_GATHER && c.diag.stage==DW_GATHER){
      gather++; printf("timeout_at_s=%.3f reason=%u\n",(t+1)*.002,c.diag.reason);
    }
    if(prev==DW_GATHER && c.diag.stage==DW_WALK){
      restart++; printf("auto_walk_retry_at_s=%.3f\n",(t+1)*.002);
    }
    for(int l=0;l<4;l++) launch+=c.diag.phase[l]==DW_SWING;
  }
  assert(gather>=4 && restart>=4 && !launch);
}
static void check_blend(void){
  dw_context c; dw_input in={0}; dw_output a={0}, b={0};
  nominal(&c,&in);
  c.diag.stage=DW_RISE; c.elapsed=1.997f;
  memcpy(c.start,in.q,sizeof c.start);
  c.diag.foot[0].touch.value=false; c.diag.foot[0].normal_N=0;
  in.q[1]-=.20f; // leg remains physically behind its terminal rise target
  in.command.mode=DW_STAND;
  assert(plan(&c,&in,.002f,false) && c.diag.stage==DW_RISE);
  assert(actuate(&c,&in,&a));
  assert(plan(&c,&in,.002f,false) && c.diag.stage==DW_SUPPORT);
  assert(actuate(&c,&in,&b));
  printf("unsupported_leg_rise_handoff_before_after_Nm %g %g; prior_qref_rad=%g measured_rad=%g\n",a.tau_joint[1],b.tau_joint[1],c.q_ref[1],in.q[1]);
  assert(fabsf(a.tau_joint[1]-b.tau_joint[1])>5);
}
static unsigned rng=0x683a8425u;
static double random01(void){
  rng^=rng<<13; rng^=rng>>17; rng^=rng<<5;
  return (rng>>8)/16777216.;
}
static double absolute_max(double a,double b){return fmax(fabs(a),fabs(b));}
static void check_qp(void){
  int statuses[3]={0};double max_violation=0,max_mismatch=0;
  for(int n=0;n<2000;n++){
    ContactQP q={0};JointCommand r={0};
    int mask=n%15+1;
    for(int k=0;k<6;k++)q.goal[k]=k==2?30+160*random01():40*(random01()-.5);
    double frame_angle=2*3.141592653589793*random01();
    double co=cos(frame_angle),si=sin(frame_angle),t=.25,s=sqrt(1-t*t);
    for(int l=0;l<4;l++){
      q.active[l]=!!(mask&(1<<l));
      double frame[]={t*co,t*si,s, -si,co,0, -s*co,-s*si,t};
      memcpy(q.frame[l],frame,sizeof frame);
      q.mu[l]=.3+.55*random01();q.max_normal[l]=8+160*random01();
      for(int a=0;a<3;a++){
        q.prev[l][a]=30*(random01()-.4);
        q.lo[l][a]=-20*random01();q.hi[l][a]=20*random01();
        q.arm[l][a]=.6*(random01()-.5);
        for(int b=0;b<3;b++)q.jac[l][a][b]=.5*(random01()-.5);
      }
    }
    contact_qp(&q,&r);assert(r.qp_status==1||r.qp_status==2);
    statuses[r.qp_status]++;
    double w[6]={0};
    for(int l=0;l<4;l++){
      double *f=r.force[l],fn=0,fu=0,fv=0;
      for(int a=0;a<3;a++){
        assert(isfinite(f[a]));if(!q.active[l])assert(!f[a]);
        fn+=f[a]*q.frame[l][a];fu+=f[a]*q.frame[l][3+a];fv+=f[a]*q.frame[l][6+a];
        w[a]+=f[a];
        w[3+a]+=q.arm[l][(a+1)%3]*f[(a+2)%3]-q.arm[l][(a+2)%3]*f[(a+1)%3];
      }
      max_violation=fmax(max_violation,fmax(-fn,fmax(fn-q.max_normal[l],hypot(fu,fv)-q.mu[l]*fn)));
      for(int a=0;a<3;a++){
        double tau=0;for(int j=0;j<3;j++)tau-=q.jac[l][j][a]*f[j];
        max_violation=fmax(max_violation,fmax(q.lo[l][a]-tau,tau-q.hi[l][a]));
      }
    }
    for(int k=0;k<6;k++)max_mismatch=fmax(max_mismatch,absolute_max(w[k]-r.allocated[k],0));
  }
  printf("qp_independent_seed_0x683a8425_samples=2000 converged=%d cap_feasible=%d max_violation=%g max_wrench_disagreement=%g\n",statuses[1],statuses[2],max_violation,max_mismatch);
  assert(max_violation<1e-7&&max_mismatch<1e-8);
  ContactQP empty={0}; JointCommand result={0};contact_qp(&empty,&result);assert(result.qp_status<0);
}

static void check_refs(void){
  const float vx[]={0,.3f,-.3f,0,0,.3f,-.3f};
  const float yaw[]={0,0,0,.5f,-.5f,.5f,-.5f};
  for(int m=0;m<7;m++){
    dw_context c;dw_input in={0};
    nominal(&c,&in);
    // Adequately prepared geometry and pre-existing four contact observations.
    c.diag.desired_wrench[2]=126;
    c.since_lift=.25f;
    in.command.target_vx=vx[m]; in.command.target_yaw_rate=yaw[m];
    in.command.target_height=.42f;
    for(int j=0;j<8;j++)assert(plan(&c,&in,.002f,false));
    assert(c.diag.phase[0]==DW_SWING&&c.diag.phase[2]==DW_SWING);
    assert(c.diag.phase[1]==DW_STANCE&&c.diag.phase[3]==DW_STANCE);
    assert((vx[m]>0)==(c.diag.accepted_vx>0)&&(vx[m]<0)==(c.diag.accepted_vx<0));
    assert((yaw[m]>0)==(c.diag.yaw_rate>0)&&(yaw[m]<0)==(c.diag.yaw_rate<0));
    assert(c.diag.height_ref>.36f);
    printf("ref vx_cmd=%g yaw_cmd=%g vx_ref=%g yaw_ref=%g ref_h=%g pair=FR+RL first_landing_Wxy=%g,%g\n",
      vx[m],yaw[m],c.diag.accepted_vx,c.diag.yaw_rate,c.diag.height_ref,c.landing[0][0],c.landing[0][1]);
    // Lose both moving feet in observation, then re-acquire after half swing.
    for(int j=0;j<2;j++) c.diag.foot[2*j].touch.value=false;
    for(int j=0;j<65;j++) assert(plan(&c,&in,.002f,true));
    assert(c.diag.stage==DW_GATHER&&c.diag.phase[0]==DW_SWING);
    for(int j=0;j<2;j++) c.diag.foot[2*j].touch.value=true;
    assert(plan(&c,&in,.002f,true));
    assert(c.diag.phase[0]==DW_LOADING&&c.diag.phase[2]==DW_LOADING);
    for(int j=0;j<21;j++) assert(plan(&c,&in,.002f,true));
    assert(c.diag.phase[0]==DW_STANCE&&c.diag.phase[2]==DW_STANCE);
  }
}
static void check_shortfall(void){
  dw_context c; dw_input in={0}; dw_output out={0}; dw_params p=dw_default_params;
  nominal(&c,&in);c.params=&p;
  for(int a=0;a<12;a++)p.control.tau_limit[a]=.02f;
  c.diag.stage=DW_SUPPORT;
  assert(actuate(&c,&in,&out));
  printf("insufficient_support_qp status=%d residual_Z=%g desired_Z=%g allocated_Z=%g health_reason=%u\n",
         c.diag.qp_status,c.diag.residual_wrench[2],c.diag.desired_wrench[2],c.diag.allocated_wrench[2],c.diag.reason);
  assert(c.diag.residual_wrench[2]>120&&c.diag.reason==0);
}
static void check_realistic_swing(void){
  dw_context c; dw_input in={0};
  nominal(&c,&in); c.x[2]=.42f;
  c.diag.accepted_vx=.5f; c.x[3]=.5f;
  c.diag.yaw_rate=.6f;
  // Launch uses the production planner, called in a legal observed support pose.
  c.since_lift=.25f; c.ready=.016f;
  // Derive reachable support pose near centered diagonal for the selected pair.
  c.x[3]=0; c.diag.desired_wrench[2]=126;
  in.command.target_vx=.5f; in.command.target_yaw_rate=.6f;
  assert(plan(&c,&in,.002f,false));
  assert(c.diag.phase[0]==DW_SWING);
  memcpy(c.diag.foot_goal_W[0],c.landing[0],3*sizeof(float));
  bool ok=swing(&c,&in,0); float e[3],J[3][3];
  assert(dw_fk(&c.params->robot,0,c.q_ref,e,J));
  float err=hypotf(hypotf(e[0]-c.landing[0][0],e[1]-c.landing[0][1]),e[2]+c.x[2]-c.landing[0][2]);
  printf("nominal_planned_landing high_body yaw_command accepted=%d residual_m=%g target_W=(%g,%g,%g)\n",ok,err,c.landing[0][0],c.landing[0][1],c.landing[0][2]);
}

static void check_revalidate(void){
  ContactQP q={0}; JointCommand r={0};
  q.active[0]=1;q.mu[0]=.7;q.max_normal[0]=100;
  q.frame[0][2]=q.frame[0][3]=q.frame[0][7]=1;
  q.goal[2]=90;q.jac[0][2][2]=.5;
  for(int j=0;j<3;j++){q.lo[0][j]=-100;q.hi[0][j]=100;}
  contact_qp(&q,&r);
  double initial=r.force[0][2];
  assert(initial>80);
  memcpy(q.prev,r.force,sizeof q.prev);
  q.lo[0][2]=-1;
  contact_qp(&q,&r);
  assert(r.qp_status>0 && r.force[0][2]<=2.00001);
  printf("qp_old_fz=%g current_constraint_requires_fz_le_2 new_fz=%g\n",initial,r.force[0][2]);
  q.goal[2]=NAN;contact_qp(&q,&r);assert(r.qp_status<0&&!r.force[0][2]);
  q.goal[2]=90;q.mu[0]=INFINITY;contact_qp(&q,&r);assert(r.qp_status<0&&!r.force[0][2]);
  q.mu[0]=.7;q.lo[0][2]=1;contact_qp(&q,&r);assert(r.qp_status<0&&!r.force[0][2]);
  q.lo[0][2]=-1;q.jac[0][0][0]=NAN;contact_qp(&q,&r);assert(r.qp_status<0&&!r.force[0][2]);
  puts("qp_NaN_wrench_Inf_mu_NaN_J_excluded_zero_budget rejected_and_zero_result");
}
int main(void){check_wrench();check_swing();check_retry();check_blend();check_refs();check_realistic_swing();check_qp();check_shortfall();check_revalidate();return 0;}
