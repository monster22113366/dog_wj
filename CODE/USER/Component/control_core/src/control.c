#include "internal.h"

// Reduced CAD first moments [carrier y,z, proximal x,z, distal x,z], kg m.
// The rod rotates with h and its pivot rotates with k.
const dw_params dw_default_params = {
    .robot = {.first_moment = {{-.11833775f, -.00053428f, -.10321382f,
                                .00408925f, .03697451f, -.00967527f},
                               {-.10948020f, -.00001282f, -.10282501f,
                                .00415144f, .03697451f, -.00967527f},
                               {.10939687f, .00001362f, -.10282501f, .00415144f,
                                .03696709f, -.00970472f},
                               {.10948315f, -.00052116f, -.10282501f,
                                .00415144f, .03696411f, -.00970386f}},
              .branch_margin = .05f,
              .mass = 12.93352436f,
              .com_B = {.00060401f, -.00127671f, -.03170326f},
              .inertia = {.28217f, .5977255f, .639868f},
              .pad = .01936882f,
              .mount = {{.2113f, -.0675f, 0},
                        {-.2113f, -.0675f, 0},
                        {-.2113f, .0675f, 0},
                        {.2113f, .0675f, 0}},
              .thigh = .23f,
              .shank_x = .2308670771f,
              .shank_z = -.09330882611f,
              .lateral = .10305f,
              .q_min = {-.45f, -1.8f, -.7f},
              .q_max = {.45f, .45f, 1.5f},
              .park = {-0.0063445579f, -0.2261895176f, -0.3906560124f,
                       -0.0066400258f, -0.2263866649f, -0.3908040832f,
                       0.0066398466f, -0.2263879273f, -0.3907913616f,
                       0.0066955053f, -0.2263808973f, -0.3907414399f},
              .stand = {0, -1, .6f},
              .peak = 31.7f},
    .control = {.tau_limit = {20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20},
                .height_min = .30f,
                .height_max = .42f,
                .max_speed = .5f,
                .max_yaw = 1,
                .rise_s = 2,
                .lower_s = 2,
                .kp = 48,
                .kd = 2,
                .damping = .7f,
                .mu = .65f,
                .cadence = 2,
                .duty = .57f,
                .clearance = .028f,
                .load_s = .04f,
                .lambda = .03f,
                .position_gain = {827.74555904f, 827.74555904f, 650},
                .velocity_gain = {206.93638976f, 206.93638976f, 105},
                .angle_gain = {120, 125, 65},
                .rate_gain = {18, 20, 12},
                .accel_noise = .5f,
                .foot_noise = .01f,
                .position_noise = .002f,
                .velocity_noise = .05f,
                .slip_speed = .2f,
                .coast_s = .2f,
                .scheme_a_explore = true,
                .arrival_error = .02f,
                .arrival_speed = .05f,
                .settle_s = .1f,
                .transfer_s = .2f,
                .transition_timeout_s = 1,
                .imu_us = 10000,
                .joint_us = 20000,
                .command_us = 100000}};
void ctrl_reset(dw_context *c) {
  const dw_params *p = c->params;
  void (*profile)(unsigned) = c->profile;
  memset(c, 0, sizeof *c);
  c->params = p;
  c->profile = profile;
}
bool ctrl_init(dw_context *c, const dw_params *p) {
  if (!c || !p)
    return false;
  const dw_control_params *g = &p->control;
  if (!(p->robot.mass > 0 && g->height_min > 0 &&
        g->height_max >= g->height_min && g->cadence > 0 && g->duty > 0 &&
        g->duty < 1 && g->rise_s > 0 && g->lower_s > 0 && g->mu >= 0 &&
        g->load_s > 0 && g->lambda > 0 && g->slip_speed > 0 &&
        g->velocity_noise > 0 && g->position_noise > 0 && g->coast_s > 0 &&
        g->kp > 0 && g->settle_s > 0 && g->transfer_s > 0 &&
        g->transition_timeout_s > 0 && p->robot.branch_margin > 0 &&
        p->robot.branch_margin < .3f))
    return false;
  for (int a = 0; a < 12; a++)
    if (!(g->tau_limit[a] > 0 && g->tau_limit[a] <= p->robot.peak))
      return false;
  for (int l = 0; l < 4; l++) {
    float x[3], J[3][3];
    if (!dw_fk(&p->robot, l, p->robot.stand, x, J) ||
        !dw_control_q(&p->robot, p->robot.park + 3 * l) ||
        !dw_fk(&p->robot, l, p->robot.fold, x, J))
      return false;
  }
  memset(c, 0, sizeof *c);
  c->params = p;
  return true;
}
const dw_diag *ctrl_get_diag(const dw_context *c) { return &c->diag; }
static bool finite_vector(const float *x, int n) {
  for (int j = 0; j < n; j++)
    if (!isfinite(x[j]))
      return false;
  return true;
}
static uint32_t validate(dw_context *c, const dw_input *i) {
  const dw_control_params *p = &c->params->control;
  const dw_command *m = &i->command;
  if (m->estop)
    return DW_STOP;
  if (!fresh(m->tag, i->now_us, p->command_us) || (unsigned)m->mode > DW_TROT ||
      !isfinite(m->target_vx) || !isfinite(m->target_height) ||
      !isfinite(m->target_yaw_rate))
    return DW_COMMAND;
  if (!i->dt_us || i->dt_us > p->imu_us ||
      (c->active && (i->now_us <= c->now || i->tick <= c->tick ||
                     i->now_us - c->now != i->dt_us)))
    return DW_TIME;
  if (c->active && i->gyro.sampled_us < c->imu_stamp)
    return DW_ATTITUDE;
  if (!i->permitted || (c->armed && i->epoch != c->epoch))
    return DW_PERMISSION;
  float norm = dot3(i->q_WB + 1, i->q_WB + 1) + i->q_WB[0] * i->q_WB[0];
  if (!fresh(i->attitude, i->now_us, p->imu_us) ||
      !fresh(i->gyro, i->now_us, p->imu_us) ||
      !fresh(i->accel, i->now_us, p->imu_us) || !(fabsf(norm - 1) < .001f) ||
      !finite_vector(i->omega_B, 3) || !finite_vector(i->specific_force_B, 3))
    return DW_ATTITUDE;
  // A two-period pure delay is outside the sampled PD stability envelope.
  // Apply the same limit before all branches, even with a relaxed bus timeout.
  uint32_t age_limit =
      p->joint_us < DW_NOMINAL_DT_US ? p->joint_us : DW_NOMINAL_DT_US;
  for (int a = 0; a < 12; a++)
    if (!fresh(i->joint[a], i->now_us, age_limit) || !isfinite(i->q[a]) ||
        !isfinite(i->dq[a]))
      return DW_JOINT;
  return 0;
}
static void reset_off(dw_context *c, const dw_input *i) {
  ctrl_reset(c);
  // Algorithm history is empty. Identity still belongs to this real call.
  c->diag.tick = i->tick;
  c->diag.now_us = i->now_us;
  c->diag.epoch = i->epoch;
}
void ctrl_step(dw_context *c, const dw_input *i, dw_output *o) {
  *o = (dw_output){.tick = i->tick, .epoch = i->epoch, .request_stop = true};
  c->diag.valid_stages = 0;
  c->diag.tick = i->tick;
  c->diag.now_us = i->now_us;
  c->diag.epoch = i->epoch;
  uint32_t reason = validate(c, i);
  if (!c->active && i->command.mode == DW_DISABLED &&
      !(reason & (DW_STOP | DW_COMMAND | DW_TIME))) {
    reset_off(c, i);
    c->epoch = i->epoch;
    c->armed = true;
    return;
  }
  if (reason)
    goto fault;
  if (!c->armed) {
    reason = DW_REARM;
    goto fault;
  }
  c->tick = i->tick;
  c->now = i->now_us;
  c->epoch = i->epoch;
  c->active = true;
  c->diag.reason = 0;
  c->diag.valid_stages = 0;
  c->diag.tick = i->tick;
  c->diag.now_us = i->now_us;
  c->diag.epoch = i->epoch;
  float dt = i->dt_us * 1e-6f;
  int n = estimate(c, i, dt);
  if (n < 0) {
    reason = DW_JOINT;
    goto fault;
  }
  if (!finite_vector(c->x, 18)) {
    reason = DW_NUMERIC;
    goto fault;
  }
  int support = 0, expected = 0;
  for (int l = 0; l < 4; l++)
    if (c->diag.phase[l] == DW_STANCE) {
      expected++;
      support += c->diag.foot[l].stationary.value;
    }
  bool in_motion = c->diag.stage >= DW_SUPPORT && c->diag.stage != DW_LOWER;
  c->blind = in_motion && n < 2 ? c->blind + dt : 0;
  if (c->capacity_s > c->params->control.coast_s) {
    reason = DW_QP;
    goto fault;
  }
  if (c->blind > c->params->control.coast_s) {
    reason = DW_CONTACT;
    goto fault;
  }
  if (c->R[2][2] < 1 - 2 * .15f * .15f) {
    reason = DW_ATTITUDE;
    goto fault;
  }
  // Compare same-epoch DMA submissions only. This is a tracking
  // check, never an observation of contact or of motor feedback torque.
  if (in_motion && i->submitted_epoch == i->epoch &&
      fresh(i->submitted, i->now_us, i->dt_us)) {
    for (int a = 0; a < 12; a++) {
      float submitted = i->tau_submitted[a];
      if (!isfinite(submitted) ||
          fabsf(submitted - c->blend[a]) > c->params->control.tau_limit[a])
        c->diag.reason |= DW_TRACKING;
    }
  }
  if (c->capacity_s >= .05f)
    c->diag.reason |= DW_QP;
  if (in_motion && support < expected)
    c->diag.reason |= DW_CONTACT;
  if (in_motion &&
      (fabsf(c->R[2][0]) > .12f || hypotf(c->omega[0], c->omega[1]) > 3))
    c->diag.reason |= DW_TRACKING;
  if (!plan(c, i, dt, c->diag.reason != 0)) {
    reason = DW_TRACKING;
    goto fault;
  }
  if (c->diag.stage == DW_OFF) {
    reset_off(c, i);
    c->epoch = i->epoch;
    c->armed = i->command.mode == DW_DISABLED;
    return;
  }
  if (!actuate(c, i, o)) {
    reason = c->diag.reason ? c->diag.reason : DW_QP;
    goto fault;
  }
  o->mode = c->diag.stage == DW_WALK || c->diag.stage == DW_GATHER ? DW_TROT
                                                                   : DW_STAND;
  o->health = c->diag.reason ? DW_DEGRADED : DW_NORMAL;
  o->reason = c->diag.reason;
  memcpy(c->blend, o->tau_joint, sizeof c->blend);
  o->torque_valid = true;
  o->request_stop = false;
  return;
fault:
  memset(o->tau_joint, 0, sizeof o->tau_joint);
  c->armed = c->active = false;
  o->health = DW_FAULT;
  o->reason = c->diag.reason = reason;
}
