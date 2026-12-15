#include "contact_qp.h"
#include "dw_ctrl.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static dw_input i;
static dw_output o;
static dw_context c;
static dw_params p;
static void sample(void) {
  i.tick++;
  i.now_us += i.dt_us;
  dw_tag t = {i.now_us, true};
  i.command.tag = i.attitude = i.gyro = i.accel = t;
  for (int a = 0; a < 12; a++)
    i.joint[a] = i.feedback[a] = t;
}
static void step(void) {
  ctrl_step(&c, &i, &o);
  assert(o.tick == i.tick && o.epoch == i.epoch);
  for (int a = 0; a < 12; a++) {
    assert(isfinite(o.tau_joint[a]) &&
           fabsf(o.tau_joint[a]) <= p.control.tau_limit[a]);
    if (!o.torque_valid)
      assert(o.tau_joint[a] == 0);
  }
}
static void next(void) {
  sample();
  step();
}
static void init(void) {
  p = dw_default_params;
  p.control.scheme_a_explore = false;
  assert(ctrl_init(&c, &p));
  i = (dw_input){.now_us = UINT32_MAX - 10000ULL,
                 .epoch = 4,
                 .permitted = true,
                 .dt_us = 2000,
                 .q_WB = {1},
                 .specific_force_B = {0, 0, 9.81f},
                 .command.target_height = .42f};
  for (int l = 0; l < 4; l++) {
    float x[3], J[3][3];
    memcpy(i.q + l * 3, p.robot.stand, 12);
    assert(dw_fk(&p.robot, l, p.robot.stand, x, J));
    for (int k = 0; k < 3; k++)
      i.tau_feedback[3 * l + k] = -J[2][k] * p.robot.mass * 9.81f / 4;
  }
  next();
  assert(o.request_stop && c.armed);
  i.command.mode = DW_STAND;
}
static void stand(void) {
  init();
  for (int n = 0; n < 1700; n++) {
    next();
    assert(o.torque_valid);
  }
  assert(c.diag.stage == DW_SUPPORT && o.health == DW_NORMAL);
  assert(fabsf(c.compliance-.011f)<1e-6f);
  assert(fabsf(c.diag.height + .011f - .4202756f) < 1e-5f && fabsf(c.x[5]) < 1e-5f);
  assert(c.diag.qp_status > 0 && c.diag.sweeps > 0 &&
         c.diag.constraint_violation < 1e-6f);
  for (int l = 0; l < 4; l++)
    assert(c.diag.foot[l].stationary.value && c.diag.foot[l].load.value &&
           c.diag.foot[l].touch.value);
}
static void gait(void) {
  stand();
  i.command.mode = DW_TROT;
  unsigned mask = 0, load = 0;
  for (int n = 0; n < 680; n++) {
    // Synthetic unloading followed by independent effort pulses.
    for (int l = 0; l < 4; l++) {
      bool unloaded =
          c.diag.phase[l] == DW_SWING &&
          c.phase_s[l] < .8f * (1 - c.diag.duty) / c.diag.cadence_hz;
      for (int k = 0; k < 3; k++)
        i.tau_feedback[l * 3 + k] = unloaded ? 0 : -c.J[l][2][k] * 32;
    }
    next();
    if (!o.torque_valid)
      fprintf(stderr,
              "gait step %d reason %u res %g %g %g %g status %u %u %u %u\n", n,
              o.reason, c.diag.ik_residual[0], c.diag.ik_residual[1],
              c.diag.ik_residual[2], c.diag.ik_residual[3], c.diag.ik_status[0],
              c.diag.ik_status[1], c.diag.ik_status[2], c.diag.ik_status[3]);
    assert(o.torque_valid && o.mode == DW_TROT);
    for (int l = 0; l < 4; l++) {
      if (c.diag.phase[l] == DW_SWING) {
        mask |= 1 << l;
        assert(c.diag.force_W[l][2] == 0);
      }
      if (c.diag.phase[l] == DW_LOADING)
        load |= 1 << l;
    }
    if (n == 651)
      i.command.mode = DW_DISABLED;
  }
  assert(mask == 15 && load == 15);
  for (int n = 0; n < 1300 && !o.request_stop; n++) {
    for (int l = 0; l < 4; l++)
      for (int k = 0; k < 3; k++)
        i.tau_feedback[l * 3 + k] = -c.J[l][2][k] * 32;
    next();
    if (c.diag.stage == DW_LOWER)
      memcpy(i.q, c.q_ref, sizeof i.q);
  }
  assert(o.request_stop && o.health == DW_NORMAL && c.diag.stage == DW_OFF);
  for (int sign = -1; sign <= 1; sign += 2) {
    stand();
    i.command.mode = DW_TROT;
    i.command.target_yaw_rate = sign * .5f;
    i.command.target_vx = sign * .3f;
    i.command.target_height = .3f;
    for (int n = 0; n < 70; n++)
      next();
    assert(c.diag.accepted_vx * sign > 0 && c.diag.yaw_rate * sign > 0 &&
           c.diag.height_ref < .42f);
  }
}
static void faults(void) {
  for (int n = 0; n < 10; n++) {
    init();
    next();
    sample();
    switch (n) {
    case 0:
      i.command.estop = true;
      break;
    case 1:
      i.epoch++;
      break;
    case 2:
      i.joint[2].sampled_us -= 21000;
      break;
    case 3:
      i.q[3] = NAN;
      break;
    case 4:
      i.q_WB[0] = INFINITY;
      break;
    case 5:
      i.accel.valid = false;
      break;
    case 6:
      i.gyro.sampled_us++;
      break;
    case 7:
      i.permitted = false;
      break;
    case 8:
      i.command.tag.valid = false;
      break;
    case 9:
      i.tick--;
      break;
    }
    step();
    assert(o.health == DW_FAULT && o.request_stop);
    i.command.estop = false;
    i.permitted = true;
    i.q[3] = 0;
    i.q_WB[0] = 1;
    next();
    assert(o.reason == DW_REARM && !o.torque_valid);
    i.command.mode = DW_DISABLED;
    next();
    i.command.mode = DW_STAND;
    next();
    assert(o.torque_valid);
  }
  stand();
  uint64_t old = c.observed[0];
  sample();
  for (int a = 0; a < 3; a++)
    i.joint[a].sampled_us = old;
  step();
  assert(c.observed[0] == old);
  i.dq[0] = 2;
  next();
  assert(!c.diag.foot[0].stationary.value && o.health == DW_DEGRADED &&
         o.torque_valid);
  i.dq[0] = 0;
  for (int n = 0; n < 105 && !o.request_stop; n++) {
    sample();
    for (int a = 0; a < 12; a++)
      i.feedback[a].valid = false;
    step();
    if (n == 0)
      assert(o.health == DW_DEGRADED && o.torque_valid);
  }
  assert(o.request_stop && o.reason == DW_CONTACT);
}
static void qp(void) {
  ContactQP q = {0};
  JointCommand r;
  contact_qp(&q, &r);
  assert(r.qp_status == -2);
  q.active[0] = 1;
  q.mu[0] = .5;
  q.max_normal[0] = 100;
  q.frame[0][2] = q.frame[0][3] = q.frame[0][7] = 1;
  q.goal[0] = 500;
  q.goal[2] = 1000;
  q.prev[0][2] = 1e4;
  for (int k = 0; k < 3; k++) {
    q.jac[0][k][k] = 1;
    q.lo[0][k] = -4;
    q.hi[0][k] = 4;
  }
  contact_qp(&q, &r);
  assert(r.qp_status > 0 && r.force[0][2] <= 4.000001 &&
         fabs(r.force[0][0]) <= .5 * r.force[0][2] + 1e-6);
  q.mu[0] = -1;
  contact_qp(&q, &r);
  assert(r.qp_status < 0 && r.force[0][2] == 0);
}
static void timing_and_estimation(void) {
  init();
  // Keep a yawed body level with an offset IMU. No ground truth enters the
  // core.
  p.robot.imu_B[0] = .1f;
  i.q_WB[0] = i.q_WB[3] = sqrtf(.5f);
  i.omega_B[2] = 2;
  i.specific_force_B[0] = -.4f;
  for (int n = 0; n < 40; n++) {
    i.dt_us = n % 2 ? 3000 : 1000;
    sample();
    for (int j = 0; j < 12; j++)
      i.feedback[j].valid = false;
    step();
    assert(o.torque_valid && fabsf(c.x[3]) + fabsf(c.x[4]) < 1e-5f);
  }
  i.specific_force_B[0] += .5f;
  for (int n = 0; n < 10; n++) {
    i.dt_us = 2000;
    sample();
    for (int a = 0; a < 12; a++)
      i.feedback[a].valid = false;
    step();
  }
  assert(fabsf(c.x[4] - .01f) < 1e-6f && fabsf(c.x[3]) < 1e-6f);
  init();
  i.epoch++;
  next();
  assert(o.reason == DW_PERMISSION);
  stand();
  i.submitted = (dw_tag){i.now_us, true};
  i.submitted_epoch = i.epoch - 1;
  i.tau_submitted[0] = NAN;
  next();
  assert(o.health == DW_NORMAL);
  i.submitted.sampled_us = i.now_us;
  i.submitted_epoch = i.epoch;
  next();
  assert(o.reason == DW_TRACKING && o.torque_valid);
  stand();
  i.command.mode = DW_DISABLED;
  for (int n = 0; n < 1550 && !o.request_stop; n++)
    next();
  assert(o.request_stop && o.reason == DW_TRACKING);
  init();
  i.command.mode = DW_TROT;
  next();
  assert(o.mode == DW_STAND && c.diag.stage == DW_RISE);
  i.command.estop = true;
  next();
  assert(o.request_stop && !o.torque_valid);
  ctrl_reset(&c);
  assert(!c.epoch && !c.active && !c.armed && !c.initialized && !c.observed[0]);
}
int main(void) {
  timing_and_estimation();
  gait();
  faults();
  qp();
  printf("PASS pipeline, context=%zu bytes\n", sizeof c);
}
