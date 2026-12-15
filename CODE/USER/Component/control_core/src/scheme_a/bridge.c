#include "../internal.h"
#include "robot.h"
_Static_assert(sizeof(GaitRuntime) <= sizeof(((dw_context *)0)->scheme_state),
               "scheme storage");
static void snapshot(dw_context *c, const dw_input *i, GaitRuntime *g,
                     Config *p, RobotState *s) {
  memcpy(g, c->scheme_state, sizeof *g);
  // Restore gait/Explorer history, but never restore an instantaneous risk
  // observation. The strategy owns persistence, debounce and recovery.
  g->feedback = (ControlFeedback){0};
  *p = (Config){.task = TASK_TROT,
                .features = 31,
                .explore = 1,
                .policy_v2 = 1,
                .ctrl_dt = i->dt_us * 1e-6,
                .nominal_speed = fabs(i->command.target_vx),
                .stand_height = c->diag.height_ref,
                .swing_dq_limit = 12,
                .mu = c->params->control.mu};
  *s = (RobotState){.t = i->now_us * 1e-6};
  float sign = i->command.target_vx < 0 ? -1 : 1, co = cosf(c->yaw),
        si = sinf(c->yaw);
  for (int k = 0; k < 4; k++)
    s->quat[k] = i->q_WB[k];
  for (int k = 0; k < 3; k++) {
    s->pos[k] = c->x[k];
    s->vel[k] = c->x[k + 3];
    s->omega[k] = i->omega_B[k];
    s->com[k] = c->x[k] + dot3(c->R[k], c->params->robot.com_B);
  }
  s->vel[0] = sign * (co * c->x[3] + si * c->x[4]);
  g->phase = c->diag.stage == DW_GATHER ? RECOVER : PREPARE;
  for (int l = 0; l < 4; l++)
    if (c->diag.phase[l] != DW_STANCE)
      g->phase = STEP;
  g->explorer.launch_distance =
      fmax(g->explorer.launch_distance, c->capture_distance);
  g->index = c->pair;
  // Only lateness beyond the scheduled diagonal interval is transfer wait.
  g->since = s->t - fmax(0., c->since_lift - .5 / fmax(.1, c->diag.cadence_hz));
  g->feedback.time = s->t - i->dt_us * 1e-6;
  g->feedback.support_failed = c->diag.support_ratio < .5f;
  g->feedback.torque_usage = c->diag.torque_usage;
  g->feedback.tracking_error = 0;
  double arms[4][3];
  int count = 0;
  for (int l = 0; l < 4; l++) {
    if (c->diag.foot[l].load.value) {
      for (int k = 0; k < 3; k++)
        arms[count][k] = dot3(c->R[k], c->diag.foot_B[l]) -
                         dot3(c->R[k], c->params->robot.com_B);
      count++;
    }
    g->feedback.tracking_error =
        fmax(g->feedback.tracking_error, c->diag.ik_residual[l]);
  }
  double desired[6], allocated[6];
  for (int k = 0; k < 6; k++) {
    desired[k] = c->diag.desired_wrench[k];
    allocated[k] = c->diag.allocated_wrench[k];
  }
  wrench_components(count, (const double(*)[3])arms, desired, allocated,
                    &g->feedback.support.axis_moment,
                    &g->feedback.support.controllable_force);
  double used = 0, available = 0;
  for (int l = 0; l < 4; l++)
    if (c->diag.foot[l].load.value) {
      used += hypot(c->diag.force_W[l][0], c->diag.force_W[l][1]);
      available += p->mu * fmax(0, c->diag.force_W[l][2]);
      float vx = c->x[3] + c->v[l][0], vy = c->x[4] + c->v[l][1];
      g->feedback.support.slip = fmax(g->feedback.support.slip, hypot(vx, vy));
    }
  g->feedback.support.friction_usage = available > 1 ? used / available : 1;
  g->feedback.support.quality_limited = c->diag.qp_status == 2;
  g->feedback.support.reach_margin = INFINITY;
  const dw_robot_params *r = &c->params->robot;
  for (int l = 0; l < 4; l++) {
    float rel[3];
    for (int k = 0; k < 3; k++)
      rel[k] = c->diag.foot_B[l][k] - r->mount[l][k];
    double extension = r->thigh + hypot(r->shank_x, r->shank_z);
    g->feedback.support.reach_margin = fmin(g->feedback.support.reach_margin,
                                            extension - sqrt(dot3(rel, rel)));
  }
  g->feedback.support.joint_margin = INFINITY;
  for (int a = 0; a < 12; a++) {
    g->feedback.support.joint_margin =
        fmin(g->feedback.support.joint_margin,
             fmin(i->q[a] - c->params->robot.q_min[a % 3],
                  c->params->robot.q_max[a % 3] - i->q[a]));
    g->feedback.support.joint_rate =
        fmax(g->feedback.support.joint_rate, fabs(i->dq[a]));
  }
  g->adaptive.scuff = c->scuff;
  g->adaptive.delayed_contact = c->late;
  if (!g->adaptive.hz) {
    g->adaptive.hz = c->diag.cadence_hz;
    g->adaptive.duty = c->diag.duty;
    g->adaptive.height = c->diag.clearance;
  }
}
float scheme_speed(dw_context *c, const dw_input *i) {
  GaitRuntime g;
  Config p;
  RobotState s;
  snapshot(c, i, &g, &p, &s);
  Risk r = c->late ? CONTACT_DELAY : CLEAR;
  double limit = explore_speed(&g, &p, &s, r);
  assess_speed(&g.adaptive.speed, r, limit, p.ctrl_dt);
  c->diag.explore_candidate = g.explorer.candidate;
  c->diag.explore_verified = g.explorer.verified;
  c->diag.explore_mode = g.explorer.mode;
  c->diag.explore_evidence = g.explorer.evidence;
  g.adaptive.speed.ref = fabs(c->diag.accepted_vx);
  memcpy(c->scheme_state, &g, sizeof g);
  return (float)fmin(limit, g.adaptive.speed.cap);
}
void scheme_commit(dw_context *c, const dw_input *i) {
  GaitRuntime g;
  Config p;
  RobotState s;
  snapshot(c, i, &g, &p, &s);
  g.explorer.capture_time = sqrt(fmax(.1, c->diag.height) / 9.81);
  explore_commit(&g, &p, &s, fabs(c->diag.accepted_vx));
  c->diag.cadence_hz = g.adaptive.hz * c->params->control.cadence / 2.f;
  c->diag.duty =
      bound(g.adaptive.duty + c->params->control.duty - .57f, .5f, .8f);
  c->diag.clearance = g.adaptive.height * c->params->control.clearance / .07f;
  // Target robot height remains the user's absolute reference. Go2 z profiles
  // are morphology-specific and are deliberately not copied to this robot.
  memcpy(c->scheme_state, &g, sizeof g);
  c->late = c->scuff = false;
}

float scheme_horizon(const dw_context *c) {
  GaitRuntime g;
  memcpy(&g, c->scheme_state, sizeof g);
  float swing = (1 - c->diag.duty) / c->diag.cadence_hz;
  float period =
      g.explorer.period > 0 ? g.explorer.period : 1 / c->diag.cadence_hz;
  float stance = bound(period - swing, c->diag.duty / c->diag.cadence_hz,
                       2 * swing + .04f);
  float w = bound((fabsf(c->diag.accepted_vx) - .28f) / .27f, 0, 1);
  float placement = 1 - .1f * w;
  return swing + .5f * stance * placement;
}
