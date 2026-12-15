#include "app_control.h"
#include "app_attitude.h"
#include "app_remote.h"
#include "dw_ctrl.h"
#include <errno.h>
#include <rthw.h>
#include <string.h>
static int control_read(control_t *, void *, size_t);
static void run(control_t *, const motor_output_t *, uint32_t, bool,
                motor_target_t *);
static const control_ops_t ops = {control_read, run};
static control_t control;
static control_read_fn read_attitude, read_remote;
static uint32_t (*clock_ms)(void), (*cycles_now)(void);
static void profile(unsigned n) {
  uint32_t now = cycles_now();
  control.manager.current.cycles[n] = now - control.runtime.mark;
  control.runtime.mark = now;
}
static dw_tag tag(uint32_t age, bool valid) {
  uint64_t elapsed = (uint64_t)age * 1000;
  return (dw_tag){control.runtime.us - elapsed,
                  valid && elapsed <= control.runtime.us};
}
static void run(control_t *self, const motor_output_t *m, uint32_t epoch,
                bool permitted, motor_target_t *t) {
  (void)self;
  control_runtime_t *r = &control.runtime;
  app_control_snapshot_t *s = &control.manager.current;
  r->mark = cycles_now();
  uint32_t peaks[7];
  memcpy(peaks, s->peak_cycles, sizeof peaks);
  uint32_t runs = s->runs;
  memset(s, 0, sizeof *s);
  memcpy(s->peak_cycles, peaks, sizeof peaks);
  s->runs = runs + 1;
  app_remote_snapshot_t rc = {0};
  app_attitude_snapshot_t imu = {0};
  rt_enter_critical();
  bool have_rc = read_remote(&rc, sizeof rc) == sizeof rc;
  bool have_imu = read_attitude(&imu, sizeof imu) == sizeof imu;
  // Establish a HAL anchor for this Motor RT tick at one physical instant.
  rt_base_t level = rt_hw_interrupt_disable();
  uint32_t rt_now = rt_tick_get(), hal_now = clock_ms();
  rt_hw_interrupt_enable(level);
  if (!r->anchored) {
    r->hal_anchor = hal_now - (rt_now - m->sample_ms);
    r->anchored = true;
  } else
    r->hal_anchor += m->sample_ms - r->last_ms;
  uint32_t now = r->hal_anchor;
  rt_exit_critical();
  uint32_t dt = r->tick ? (m->sample_ms - r->last_ms) * 1000 : DW_NOMINAL_DT_US;
  r->us += dt;
  r->last_ms = m->sample_ms;
  const dw_control_params *p = &dw_default_params.control;
  dw_input i = {
      .tick = ++r->tick,
      .epoch = epoch,
      .now_us = r->us,
      .dt_us = dt,
      .permitted = permitted,
      .command = {.mode = (dw_mode)rc.mode,
                  .tag = tag(now - rc.sample_ms,
                             have_rc && rc.valid && rc.verified),
                  .estop = rc.estop,
                  .target_vx = rc.vx_ref,
                  .target_height =
                      p->height_min + .5f * (1 + rc.height_axis) *
                                          (p->height_max - p->height_min),
                  .target_yaw_rate = rc.yaw_axis * p->max_yaw},
      .attitude =
          tag(now - imu.gyro_ms, have_imu && imu.eskf_valid &&
                                     imu.mount_verified && !imu.tilt_fault),
      .gyro = tag(now - imu.gyro_ms, imu.gyro_valid),
      .accel = tag(now - imu.accel_ms, imu.accel_valid),
      .submitted = tag(m->sample_ms - m->submitted_ms, m->submitted_valid),
      .submitted_epoch = m->submitted_epoch};
  memcpy(i.q_WB, imu.quaternion, sizeof i.q_WB);
  for (int k = 0; k < 3; k++) {
    i.omega_B[k] = imu.gyro[k] - imu.bias[k];
    i.specific_force_B[k] = imu.accel[k];
  }
  for (int a = 0; a < 12; a++) {
    i.joint[a] = tag(m->entry_position_age_ms[a], m->joint_mask & (1u << a));
    i.feedback[a] = tag(m->feedback_age_ms[a], m->feedback_mask & (1u << a));
    i.q[a] = m->q[a];
    i.dq[a] = m->dq[a];
    i.tau_feedback[a] = m->torque[a];
    i.tau_submitted[a] = m->submitted[a];
  }
  profile(0);
  dw_output o;
  ctrl_step(&control.manager.core, &i, &o);
  const dw_diag *d = ctrl_get_diag(&control.manager.core);
  *t = (motor_target_t){.accepted_ms = m->sample_ms};
  if (permitted && o.torque_valid && !o.request_stop && o.epoch == epoch &&
      o.tick == i.tick) {
    t->enable = true;
    t->mode = o.mode == DW_TROT ? MOTOR_MOTION : MOTOR_STAND;
    memcpy(t->tau, o.tau_joint, sizeof t->tau);
  }
  s->tick = i.tick;
  s->now_us = i.now_us;
  s->epoch = epoch;
  s->valid_stages = d->valid_stages;
  s->diag = *d;
  for (int n = 0; n < 7; n++)
    if (s->cycles[n] > s->peak_cycles[n])
      s->peak_cycles[n] = s->cycles[n];
  s->sample_ms = m->sample_ms;
  s->submitted_epoch = i.submitted_epoch;
  memcpy(s->submitted, i.tau_submitted, sizeof s->submitted);
  memcpy(s->feedback, i.tau_feedback, sizeof s->feedback);
  s->source_us[0] = i.gyro.sampled_us;
  s->source_us[1] = i.joint[0].sampled_us;
  s->source_us[2] = i.feedback[0].sampled_us;
  s->source_us[3] = i.submitted.sampled_us;
  bool jvalid = true, fvalid = true;
  for (int a = 0; a < 12; a++) {
    jvalid &= i.joint[a].valid;
    fvalid &= i.feedback[a].valid;
    s->source_us[1] = s->source_us[1] < i.joint[a].sampled_us
                          ? s->source_us[1]
                          : i.joint[a].sampled_us;
    s->source_us[2] = s->source_us[2] < i.feedback[a].sampled_us
                          ? s->source_us[2]
                          : i.feedback[a].sampled_us;
  }
  s->sample_valid =
      i.gyro.valid | jvalid << 1 | fvalid << 2 | i.submitted.valid << 3;
  s->mode = o.mode;
  s->stage = d->stage;
  s->health = o.health;
  s->reason = o.reason;
  s->dt_us = dt;
  s->target_height = i.command.target_height;
  s->target_yaw_rate = i.command.target_yaw_rate;
  s->height = d->height;
  s->cadence = d->cadence_hz;
  s->duty = d->duty;
  s->clearance = d->clearance;
  s->vx = d->accepted_vx;
  s->yaw = d->yaw_rate;
  s->height_ref = d->height_ref;
  s->sweeps = d->sweeps;
  s->qp_status = d->qp_status;
  s->gap = d->gap;
  s->violation = d->constraint_violation;
  memcpy(s->request, o.tau_joint, sizeof s->request);
  memcpy(s->residual, d->residual_wrench, sizeof s->residual);
  memcpy(s->pos, d->base_pos_W, sizeof s->pos);
  memcpy(s->vel, d->base_vel_W, sizeof s->vel);
  memcpy(s->goal, d->foot_goal_W, sizeof s->goal);
  for (int l = 0; l < 4; l++) {
    const dw_contact *f = &d->foot[l];
    s->phase[l] = d->phase[l];
    s->touch[l] = f->touch.confidence;
    s->load[l] = f->load.confidence;
    s->stationary[l] = f->stationary.confidence;
    s->contact_bits[l] = f->touch.value | f->load.value << 1 |
                         f->stationary.value << 2 | f->touch.tag.valid << 3 |
                         f->load.tag.valid << 4 | f->stationary.tag.valid << 5;
  }
  rt_enter_critical();
  control.manager.published = *s;
  rt_exit_critical();
}
static int control_read(control_t *self, void *buf, size_t size) {
  if (!buf || size != sizeof(app_control_snapshot_t))
    return -EINVAL;
  rt_enter_critical();
  memcpy(buf, &self->manager.published, size);
  rt_exit_critical();
  return (int)size;
}
int app_control_read(void *buf, size_t size) {
  return control.ops ? control.ops->read(&control, buf, size) : -EINVAL;
}
void app_control_step(const motor_output_t *m, uint32_t e, bool permit,
                      motor_target_t *t) {
  control.ops->step(&control, m, e, permit, t);
}
bool app_control_register(control_read_fn attitude, control_read_fn remote,
                          uint32_t (*ms)(void), uint32_t (*cycles)(void)) {
  if (!attitude || !remote || !ms || !cycles ||
      !ctrl_init(&control.manager.core, &dw_default_params))
    return false;
  control.runtime = (control_runtime_t){0};
  control.ops = &ops;
  read_attitude = attitude;
  read_remote = remote;
  clock_ms = ms;
  cycles_now = cycles;
  control.manager.core.profile = profile;

  return true;
}
