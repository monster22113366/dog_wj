#include "contact_qp.h"
#include "internal.h"
// Solve (J'J + regularization I) x = J'e via SPD elimination.
static void dls(float J[3][3], float e[3], float reg, float *x) {
  float A[3][4] = {0};
  for (int j = 0; j < 3; j++) {
    A[j][j] = reg;
    for (int u = 0; u < 3; u++) {
      for (int k = 0; k < 3; k++)
        A[j][k] += J[u][j] * J[u][k];
      A[j][3] += J[u][j] * e[u];
    }
  }
  for (int j = 0; j < 3; j++) {
    for (int k = 0; k < 3; k++)
      if (k != j) {
        float ratio = A[k][j] / A[j][j];
        for (int a = j; a < 4; a++)
          A[k][a] -= ratio * A[j][a];
      }
  }
  for (int j = 0; j < 3; j++)
    x[j] = A[j][3] / A[j][j];
}
static bool swing(dw_context *c, const dw_input *i, int l) {
  const dw_robot_params *r = &c->params->robot;
  float *x = c->q_ref + 3 * l, *v = c->dq_ref + 3 * l, goal[3] = {0},
        speed[3] = {0}, rot[3];

  for (int k = 0; k < 3; k++) {
    x[k] = i->q[3 * l + k];
    for (int j = 0; j < 3; j++) {
      goal[k] += c->R[j][k] * (c->diag.foot_goal_W[l][j] - c->x[j]);
      speed[k] += c->R[j][k] * (c->diag.foot_speed_W[l][j] - c->x[3 + j]);
    }
  }
  cross(rot, c->omega, goal);
  for (int k = 0; k < 3; k++)
    speed[k] -= rot[k];
  for (int n = 0; n < 25; n++) {
    float J[3][3], e[3], step[3];
    if (!dw_fk(r, l, x, e, J))
      return false;
    for (int k = 0; k < 3; k++)
      e[k] = goal[k] - e[k];
    if (dot3(e, e) < 1e-7f)
      break;
    dls(J, e, .002f, step);
    for (int k = 0; k < 3; k++)
      x[k] = bound(x[k] + bound(step[k], -.12f, .12f), r->q_min[k] + .02f,
                   r->q_max[k] - .02f);
    if (!dw_control_q(r, x)) {
      c->diag.ik_status[l] = 3;
      return false;
    }
  }
  float final[3], fj[3][3];
  if (!dw_fk(r, l, x, final, fj) || !dw_control_q(r, x))
    return false;
  for (int k = 0; k < 3; k++)
    final[k] -= goal[k];
  c->diag.ik_residual[l] = sqrtf(dot3(final, final));
  c->diag.ik_status[l] = c->diag.ik_residual[l] <= sqrtf(1e-7f) ? 1 : 2;
  if (c->diag.ik_status[l] != 1)
    return false;
  float lambda = c->params->control.lambda;
  dls(fj, speed, lambda * lambda, v);
  for (int k = 0; k < 3; k++)
    v[k] = bound(v[k], -12, 12);
  float ev[3];
  for (int k = 0; k < 3; k++)
    ev[k] = dot3(fj[k], v) - speed[k];
  c->diag.ik_velocity_residual[l] = sqrtf(dot3(ev, ev));
  c->diag.ik_velocity_status[l] =
      c->diag.ik_velocity_residual[l] <= c->params->control.velocity_noise ? 1
                                                                           : 2;
  return isfinite(c->diag.ik_velocity_residual[l]);
}
static void wrench(dw_context *c) {
  const dw_control_params *p = &c->params->control;
  dw_diag *d = &c->diag;
  float yaw = atan2f(c->R[1][0], c->R[0][0]);
  float error[3] = {-atan2f(c->R[2][1], c->R[2][2]),
                    asinf(bound(c->R[2][0], -1, 1)),
                    remainderf(c->yaw - yaw, 6.283185307f)};
  float m = c->params->robot.mass;
  float co = cosf(yaw), si = sinf(yaw), omega_W[3], omega_H[3], moment_H[3];
  for (int k = 0; k < 3; k++)
    omega_W[k] = dot3(c->R[k], c->omega);
  omega_H[0] = co * omega_W[0] + si * omega_W[1];
  omega_H[1] = -si * omega_W[0] + co * omega_W[1];
  omega_H[2] = omega_W[2];
  for (int k = 0; k < 3; k++) {
    moment_H[k] = p->angle_gain[k] * error[k] +
                  p->rate_gain[k] * ((k == 2 ? d->yaw_rate : 0) - omega_H[k]);
    float dp = k == 2 ? d->height_ref - d->height : c->body_ref[k] - c->x[k];
    float dv =
        (k == 2 ? 0 : d->accepted_vx * (k ? sinf(c->yaw) : cosf(c->yaw))) -
        c->x[k + 3];
    d->desired_wrench[k] = (k == 2 ? m * 9.81f : 0) + p->position_gain[k] * dp +
                           p->velocity_gain[k] * dv;
  }
  // Residual vertical force of the rigid quasi-static mapping (N).
  d->desired_wrench[2] += bound(c->compliance / .012f, 0, 1) *
                          (3.8f + 45 * bound(.37f - d->height, 0, .10f));
  d->desired_wrench[3] = co * moment_H[0] - si * moment_H[1];
  d->desired_wrench[4] = si * moment_H[0] + co * moment_H[1];
  d->desired_wrench[5] = moment_H[2];
}
bool actuate(dw_context *c, const dw_input *i, dw_output *o) {
  const dw_control_params *p = &c->params->control;
  dw_diag *d = &c->diag;
  ContactQP q = {0};
  JointCommand result = {0};
  wrench(c);

  bool rise = d->stage == DW_RISE, lower = d->stage == DW_LOWER;
  float support =
      rise ? c->transfer
      : lower
          ? c->transfer * (1 - smooth(bound(2 * c->elapsed / p->lower_s, 0, 1)))
          : 1;
  for (int k = 0; k < 6; k++)
    q.goal[k] = support * d->desired_wrench[k];
  // Relative horizontal shape spring. Leave translation to VMC.
  float err[4][2] = {0}, avg[2] = {0};
  if (d->stage == DW_SUPPORT) {
    // Store shape in the level heading frame. Absolute yaw is unobservable.
    float psi = atan2f(c->R[1][0], c->R[0][0]), co = cosf(psi), si = sinf(psi);
    for (int l = 0; l < 4; l++) {
      float x = dot3(c->R[0], d->foot_B[l]), y = dot3(c->R[1], d->foot_B[l]);
      float *home = c->stance_xy[l];
      if (c->elapsed == 0) {
        home[0] = co * x + si * y;
        home[1] = -si * x + co * y;
      }
      err[l][0] = x - (co * home[0] - si * home[1]);
      err[l][1] = y - (si * home[0] + co * home[1]);
      for (int j = 0; j < 2; j++)
        avg[j] += .25f * err[l][j];
    }
  }
  // For a stationary support polygon the centroid is a local horizontal
  // reference. Blend out inertial position before gyro drift accumulates.
  if (d->stage == DW_SUPPORT) {
    float w = smooth(bound(c->elapsed / .5f, 0, 1));
    for (int j = 0; j < 2; j++) {
      d->desired_wrench[j] +=
          w * p->position_gain[j] * (avg[j] - (c->body_ref[j] - c->x[j]));
      q.goal[j] = d->desired_wrench[j];
    }
  }
  int count = 0;
  for (int l = 0; l < 4; l++) {
    if (!dw_control_q(&c->params->robot, i->q + 3 * l))
      return false;
    if (d->phase[l] != DW_STANCE && !swing(c, i, l)) {
      d->reason |= DW_TRACKING;
      return false;
    }
    float weight = d->weight[l] * support;
    q.active[l] =
        weight > 0 && d->foot[l].touch.value && d->foot[l].normal_N > 0;
    count += q.active[l];
    // Untrusted legs retain joint PD during a rise until support is observed.
    if (rise && !q.active[l])
      weight = 0;
    q.frame[l][2] = q.frame[l][3] = q.frame[l][7] = 1;
    q.mu[l] = p->mu;
    q.max_normal[l] = 160 * weight;
    // 2 ms ZOH envelope, indexed by the measured four-bar opening.
    // Damping caps in output N m s/rad. Keep the support allocator separate.
    float g[3];
    dw_leg_gravity(&c->params->robot, i->q + 3 * l, l, c->R[2], g);
    for (int k = 0; k < 3; k++)
      for (int j = 0; j < 2; j++)
        g[k] -= jac(c, l, j, k) * 350 * (err[l][j] - avg[j]);
    float open = pd_opening(i->q + 3 * l);
    float kd_cap[3] = {.8f + 1.2f * open, 1.2f + .8f * open,
                       .07f + .25f * open};
    float folded =
        smooth(bound((i->q[3 * l + 1] - i->q[3 * l + 2]) / .14f, 0, 1));
    kd_cap[2] *= 1 - .5f * folded;
    for (int k = 0; k < 3; k++) {
      int a = l * 3 + k;
      float limit = p->tau_limit[a];
      float pd = pd_stiffness(p, k, open) * (c->q_ref[a] - i->q[a]) +
                 fminf(p->kd, kd_cap[k]) * (c->dq_ref[a] - i->dq[a]);
      if (rise && k) {
        // Low-pass the velocity before damping elastic release. The near-stand
        // endpoint retains the original sampled PD envelope.
        float tau_s =
            .020f * (1 + (k == 2 ? 1 - pd_opening(c->start + 3 * l) : 0));
        float alpha = (i->dt_us * 1e-6f) / (tau_s + i->dt_us * 1e-6f);
        c->rise_rate[a] += alpha * (i->dq[a] - c->rise_rate[a]);
        float clock = c->elapsed - c->phase_delay;
        float opening = bound(
            (c->start[3 * l + 2] - c->start[3 * l + 1] - .8f) / .8f, 0, 1);
        float enable =
            (1 - opening) *
            smooth(bound((clock - .4f * (1 - pd_opening(c->start + 3 * l))) /
                             (.4f - .28f * pd_opening(c->start + 3 * l)),
                         0, 1));
        float preload = smooth(pd_opening(c->start + 3 * l)) * (1 - opening) *
                        smooth(bound(clock / .02f, 0, 1)) *
                        (1 - smooth(bound(clock / p->rise_s, 0, 1)));
        pd -= 1.25f * preload * jac(c, l, 2, k) * c->params->robot.mass *
              9.81f / 4;
        float dissipate =
            enable * (1 - smooth(bound((clock - p->rise_s) / .6f, 0, 1)));
        enable *= 1 - smooth(bound((clock - .85f * p->rise_s) / .4f, 0, 1));
        float damping = (7 + 3 * pd_opening(c->start + 3 * l) +
                         7 * (1 - pd_opening(c->start + 3 * l)) *
                             smooth(bound((clock - .9f) / .3f, 0, 1))) *
                        dissipate;
        float pitch = (p->angle_gain[1] * asinf(bound(-c->R[2][0], -1, 1)) +
                       p->rate_gain[1] * c->omega[1]) /
                      (4 * c->params->robot.mount[0][0]);
        pd -= enable * jac(c, l, 2, k) * (l == 0 || l == 3 ? 1 : -1) *
              bound(pitch, -18, 18);
        pd -= damping * c->rise_rate[a];
      }
      float damp = p->damping;
      if (k == 2 && c->sample_span[a] > DW_NOMINAL_DT_US)
        damp = .1f;
      if (d->phase[l] != DW_STANCE)
        pd += g[k];
      c->pd_part[a] = (1 - weight) * pd;
      float tau = (1 - weight) * pd + weight * (g[k] - damp * i->dq[a]);
      if (!isfinite(tau))
        return false;
      o->tau_joint[a] = bound(tau, -limit, limit);
      q.lo[l][k] = -limit - o->tau_joint[a];
      q.hi[l][k] = limit - o->tau_joint[a];
      q.prev[l][k] = d->force_W[l][k];
      q.arm[l][k] =
          dot3(c->R[k], d->foot_B[l]) - dot3(c->R[k], c->params->robot.com_B);
      for (int j = 0; j < 3; j++)
        q.jac[l][k][j] = jac(c, l, k, j);
    }
  }
  if (count)
    contact_qp(&q, &result);
  d->qp_status = result.qp_status;
  d->gap = result.gap;
  d->sweeps = result.iterations;
  d->constraint_violation = result.violation;
  if (result.qp_status < 0)
    return false;
  if (!count && support > 0)
    d->reason |= DW_CONTACT;
  for (int k = 0; k < 6; k++) {
    d->allocated_wrench[k] = result.allocated[k];
    d->residual_wrench[k] = d->desired_wrench[k] - d->allocated_wrench[k];
  }
  for (int l = 0; l < 4; l++)
    for (int k = 0; k < 3; k++) {
      int a = l * 3 + k;
      double tau = o->tau_joint[a];
      d->force_W[l][k] = result.force[l][k];
      for (int j = 0; j < 3; j++)
        tau -= q.jac[l][j][k] * result.force[l][j];
      if (!isfinite(tau) || fabs(tau) > p->tau_limit[a] + 1e-6)
        return false;
      if (lower)
        tau *= 1 - smooth(bound(c->release_s / p->transfer_s, 0, 1));
      if ((rise || d->stage == DW_SUPPORT) && support > 0 &&
          c->sample_span[a] > DW_NOMINAL_DT_US)
        tau = c->blend[a] + .35 * (tau - c->blend[a]);
      o->tau_joint[a] = bound(tau, -p->tau_limit[a], p->tau_limit[a]);
    }
  float demand = fmaxf(0, (float)q.goal[2]);
  d->support_ratio =
      demand > 1 ? bound(d->allocated_wrench[2] / demand, 0, 1) : 1;
  c->capacity_s = (support > .5f && d->support_ratio < .5f)
                      ? c->capacity_s + i->dt_us * 1e-6f
                      : 0;
  if (c->capacity_s >= .05f)
    d->reason |= DW_QP;
  d->support_outage = c->capacity_s;
  d->torque_usage = 0;
  for (int a = 0; a < 12; a++)
    d->torque_usage =
        fmaxf(d->torque_usage, fabsf(o->tau_joint[a]) / p->tau_limit[a]);
  memcpy(d->joint_ref, c->q_ref, sizeof d->joint_ref);
  memcpy(d->joint_speed_ref, c->dq_ref, sizeof d->joint_speed_ref);
  stamp(c, 6);
  return true;
}
