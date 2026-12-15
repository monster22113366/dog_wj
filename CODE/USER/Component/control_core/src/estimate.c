#include "internal.h"
// Scalar observation h=x[a]-x[b] (b<0 means absolute).
static void correct(dw_context *c, int a, int b, float y, float variance) {
  float ph[18];
  for (int j = 0; j < 18; j++)
    ph[j] = c->P[j][a] - (b < 0 ? 0 : c->P[j][b]);
  float inv = 1 / (variance + ph[a] - (b < 0 ? 0 : ph[b]));
  float e = y - c->x[a] + (b < 0 ? 0 : c->x[b]);
  for (int j = 0; j < 18; j++) {
    c->x[j] += ph[j] * inv * e;
    for (int k = 0; k <= j; k++) {
      float val = c->P[j][k] - ph[j] * inv * ph[k];
      c->P[k][j] = val;
      c->P[j][k] = val;
    }
  }
}
static bool predict(dw_context *c, const dw_input *i, float dt) {
  const dw_control_params *p = &c->params->control;
  float w_r[3], centripetal[3], alpha[3] = {0}, tan[3], f[3];
  if (c->imu_stamp && i->gyro.sampled_us > c->imu_stamp)
    for (int k = 0; k < 3; k++)
      alpha[k] = (i->omega_B[k] - c->omega[k]) * 1e6f /
                 (i->gyro.sampled_us - c->imu_stamp);
  memcpy(c->omega, i->omega_B, sizeof c->omega);
  c->imu_stamp = i->gyro.sampled_us;
  cross(w_r, c->omega, c->params->robot.imu_B);
  cross(centripetal, c->omega, w_r);
  cross(tan, alpha, c->params->robot.imu_B);
  for (int k = 0; k < 3; k++)
    f[k] = i->specific_force_B[k] - centripetal[k] - tan[k];
  // During a horizontal impulse, retain a short prediction independent of
  // subsequent foot corrections. Never feed it into the KF as a measurement.
  float ax = dot3(c->R[0], f), ay = dot3(c->R[1], f);
  bool dynamic = ax * ax + ay * ay > 9 * p->accel_noise * p->accel_noise;
  // Initialize only from a recent strict majority of loaded anchors;
  // during startup / a split vote the initial velocity is not credible.
  int recent = 0;
  for (int l = 0; l < 4; ++l)
    recent += c->anchor_stamp[l] &&
              i->now_us - c->anchor_stamp[l] <= 2 * DW_NOMINAL_DT_US;
  if ((dynamic && recent >= 3) || c->inertial_s > 0) {
    if (c->inertial_s == 0)
      memcpy(c->inertial_xy, c->x + 3, sizeof c->inertial_xy);
    c->inertial_xy[0] += dt * ax;
    c->inertial_xy[1] += dt * ay;
    c->inertial_s += dt;
    if (c->inertial_s > p->coast_s)
      c->inertial_s = 0;
  }
  for (int k = 0; k < 3; k++) {
    float a = dot3(c->R[k], f) - (k == 2 ? 9.81f : 0);
    c->x[k] += dt * (c->x[3 + k] + .5f * dt * a);
    c->x[3 + k] += dt * a;
    for (int j = 0; j < 18; j++)
      c->P[k][j] += dt * c->P[k + 3][j];
  }
  for (int k = 0; k < 3; k++) {
    for (int j = 0; j < 18; j++)
      c->P[j][k] += dt * c->P[j][k + 3];
    c->P[k + 3][k + 3] += dt * p->accel_noise * p->accel_noise;
  }
  return dynamic;
}
static void predict_feet(dw_context *c, float dt) {
  const dw_control_params *p = &c->params->control;
  for (int j = 6; j < 18; j++)
    c->P[j][j] += dt * p->foot_noise * p->foot_noise *
                  (c->diag.foot[(j - 6) / 3].stationary.value ? 1 : 1000);
}
static dw_evidence evidence(uint64_t time, bool valid, float value,
                            unsigned sources) {
  return (dw_evidence){
      {time, valid}, valid ? value : 0, valid && value >= .5f, sources};
}
// Gradient of the gravitational potential in the closed-chain coordinates.
void dw_leg_gravity(const dw_robot_params *p, const float *q, int l,
                    const float up[3], float tau[3]) {
  const float *m = p->first_moment[l];
  float s = sinf(q[0]), co = cosf(q[0]), z = m[1], uz = co * up[2] - s * up[1];
  for (int k = 1; k <= 2; k++) {
    float a = cosf(q[k]), b = sinf(q[k]);
    float xk = m[2 * k] * a + m[2 * k + 1] * b,
          zk = m[2 * k + 1] * a - m[2 * k] * b;
    z += zk;
    tau[k] = 9.81f * (up[0] * zk - uz * xk);
  }
  tau[0] = 9.81f * (uz * m[0] - (co * up[1] + s * up[2]) * z);
}
void dw_gravity(const float *q, int l, const float up[3], float tau[3]) {
  dw_leg_gravity(&dw_default_params.robot, q, l, up, tau);
}
// Least squares vertical reaction proxy: project measured effort on -Jz.
// The phase prior can attenuate, never create, evidence.
static void contact(dw_context *c, const dw_input *i, int l) {
  const dw_control_params *p = &c->params->control;
  dw_diag *d = &c->diag;
  dw_contact *f = &d->foot[l];
  float rel[3], n = 0, den = 0, speed2 = 0;
  cross(rel, i->omega_B, d->foot_B[l]);
  float g[3], effort2 = 0;
  bool gait = d->stage == DW_WALK || d->stage == DW_GATHER;
  dw_leg_gravity(&c->params->robot, i->q + 3 * l, l, c->R[2], g);
  bool ok = true;
  uint64_t t = i->now_us;
  for (int k = 0; k < 3; k++) {
    int a = 3 * l + k;
    float j = jac(c, l, 2, k);
    ok &= i->feedback[a].sampled_us >= c->effort_stamp[a] &&
          i->joint[a].sampled_us >= c->joint_stamp[a] &&
          i->feedback[a].sampled_us + DW_NOMINAL_DT_US >= i->now_us &&
          fresh(i->feedback[a], i->now_us, p->joint_us) &&
          isfinite(i->tau_feedback[a]);
    if (ok)
      c->effort_stamp[a] = i->feedback[a].sampled_us;
    if (i->feedback[a].sampled_us < t)
      t = i->feedback[a].sampled_us;
    if (i->joint[a].sampled_us < t)
      t = i->joint[a].sampled_us;
    if (ok) {
      effort2 += i->tau_feedback[a] * i->tau_feedback[a];
      n += j * (g[k] - i->tau_feedback[a]);
    }
    den += j * j;
    rel[k] += dot3(c->J[l][k], i->dq + 3 * l);
  }
  // Estimate elastic knee deflection from measured output effort.
  // Retain rigid FK and torque mapping. Correct the contact velocity only.
  if (ok && t > c->feedback_stamp[l]) {
    uint64_t span = t - c->feedback_stamp[l];
    float target = .00923f * i->tau_feedback[3 * l + 2];
    if (span == DW_NOMINAL_DT_US) {
      float err = target - c->flex[l], rate = c->flex_rate[l];
      c->flex[l] += .092f * err + .001374f * rate;
      c->flex_rate[l] = 64 * err + .404f * rate;
    } else {
      c->flex[l] = target;
      c->flex_rate[l] = 0;
    }
  }
  if (gait && ok) {
    float q[3], x[3], jacobian[3][3];
    memcpy(q, i->q + 3 * l, sizeof q);
    q[2] -= c->flex[l];
    if (dw_fk(&c->params->robot, l, q, x, jacobian)) {
      cross(rel, i->omega_B, x);
      for (int k = 0; k < 3; k++)
        rel[k] +=
            dot3(jacobian[k], i->dq + 3 * l) - jacobian[k][2] * c->flex_rate[l];
    }
  }
  for (int k = 0; k < 3; k++) {
    c->v[l][k] = dot3(c->R[k], rel);
    float u = c->v[l][k] + c->x[k + 3];
    // Horizontal ground motion has a separate two-noise-scale budget.
    // Keep the vertical compliance and touchdown budget unchanged.
    float gate = p->slip_speed;
    if (k < 2)
      gate = fminf(gate, 2 * p->velocity_noise);
    speed2 += u * u / (gate * gate);
  }
  ok &= den > p->lambda * p->lambda && isfinite(n);
  // Gravity compensation cannot by itself assert contact at zero effort.
  f->normal_N = ok && effort2 > 1e-4f ? fmaxf(0, n / den) : 0;
  float above = foot(c, l, 2) - c->params->robot.pad;
  float near = bound(1 - (above - p->position_noise * 3) /
                             fmaxf(c->params->robot.pad, p->position_noise),
                     0, 1);
  float evidence_N = f->normal_N * near;
  // A moving, elevated, unloaded linkage can generate inertial effort.
  // Treat this as negative evidence for the touch hysteresis only.
  if (d->phase[l] == DW_SWING && above > 3 * p->position_noise &&
      f->normal_N < c->params->robot.mass * 9.81f / 16)
    evidence_N = 0;
  float load = bound(f->normal_N * 4 / (9.81f * c->params->robot.mass), 0, 1);
  float touch =
      bound((evidence_N - 1) / 2, 0, 1) * (d->phase[l] == DW_SWING ? .85f : 1);
  bool trusted = f->touch.value;
  if (ok && t > c->feedback_stamp[l]) {
    float delta = c->feedback_stamp[l]
                      ? fminf(.006f, (t - c->feedback_stamp[l]) * 1e-6f)
                      : .002f;
    c->feedback_stamp[l] = t;
    c->evidence[l] = (trusted ? evidence_N < 1 : evidence_N > 3)
                         ? c->evidence[l] + delta
                         : 0;
    if (c->evidence[l] >= .006f) {
      trusted = !trusted;
      c->evidence[l] = 0;
    }
  }
  f->touch = evidence(t, ok, touch, DW_EFFORT | DW_PRIOR | DW_KINEMATIC);
  f->touch.value = ok && trusted;
  f->load = evidence(t, ok, load * near, DW_EFFORT | DW_KINEMATIC);
  // Compare endpoint rate with the secant over actual joint sample times.
  // A discrepancy also occurs under acceleration: mark uncertainty, not slip.
  bool ordered = true;
  for (int k = 0; k < 3; ++k) {
    int a = 3 * l + k;
    uint64_t now = i->joint[a].sampled_us, prev = c->joint_stamp[a];
    if (now < prev) {
      ordered = false;
    } else if (now > prev) {
      c->sample_span[a] = prev ? (uint32_t)(now - prev) : DW_NOMINAL_DT_US;
      c->rate_error[a] =
          prev && now - prev <= p->joint_us
              ? i->dq[a] - (i->q[a] - c->previous_q[a]) * 1e6f / (now - prev)
              : 0;
      c->previous_q[a] = i->q[a];
      c->joint_stamp[a] = now;
    }
  }
  float discrepancy[3];
  for (int k = 0; k < 3; ++k)
    discrepancy[k] = dot3(c->J[l][k], c->rate_error + 3 * l);
  bool consistent = ordered && dot3(discrepancy, discrepancy) <=
                                   9 * p->velocity_noise * p->velocity_noise;
  f->stationary = evidence(t, ok && consistent, touch / (1 + speed2),
                           DW_EFFORT | DW_KINEMATIC | DW_PRIOR);
  if (!consistent)
    f->stationary.sources |= DW_RATE_UNCERTAIN;
  f->stationary.value &= f->touch.value;
  // A planned flight or loading transient cannot anchor the static plane.
  if (d->phase[l] != DW_STANCE)
    f->stationary =
        evidence(t, false, 0, f->stationary.sources | DW_ANCHOR_UNCERTAIN);
  // A lightly touching compliant linkage cannot anchor a falling base.
  if (d->stage == DW_RISE && !f->load.value &&
      dot3(c->R[2], i->specific_force_B) < 4.905f)
    f->stationary =
        evidence(t, false, 0, f->stationary.sources | DW_ANCHOR_UNCERTAIN);
}
int estimate(dw_context *c, const dw_input *i, float dt) {
  const dw_control_params *p = &c->params->control;
  const float *q = i->q_WB;
  float w = q[0], x = q[1], y = q[2], z = q[3];
  float R[3][3] = {
      {1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)},
      {2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)},
      {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}};
  memcpy(c->R, R, sizeof R);
  for (int l = 0; l < 4; l++)
    if (!dw_fk(&c->params->robot, l, i->q + 3 * l, c->diag.foot_B[l], c->J[l]))
      return -1;
  stamp(c, 1);
  if (!c->initialized) {
    for (int a = 0; a < 18; a++)
      c->P[a][a] = .1f;
    for (int l = 0; l < 4; l++)
      c->x[2] += .25f * (c->params->robot.pad - dot3(R[2], c->diag.foot_B[l]));
    for (int l = 0; l < 4; l++)
      for (int k = 0; k < 3; k++)
        c->x[6 + 3 * l + k] = foot(c, l, k);
    c->initialized = true;
  }
  c->diag.observations = c->diag.reacquiring = 0;
  const float var = p->velocity_noise * p->velocity_noise;
  unsigned onset = 0;
  float previous[4][2];
  for (int l = 0; l < 4; l++) {
    if (!dw_control_q(&c->params->robot, i->q + 3 * l))
      return -1;
    // A previously quiet loaded foot suddenly moving relative to B needs
    // independent evidence before it can serve as a ground reference.
    bool rested = c->anchor_stamp[l] &&
                  i->now_us - c->anchor_stamp[l] <= 2 * DW_NOMINAL_DT_US &&
                  dot3(c->v[l], c->v[l]) < var;
    memcpy(previous[l], c->v[l], sizeof previous[l]);
    contact(c, i, l);
    float horizontal = c->v[l][0] * c->v[l][0] + c->v[l][1] * c->v[l][1];
    if (rested && c->diag.foot[l].load.value && horizontal > 4 * var)
      onset |= 1u << l;
  }
  stamp(c, 2);
  float before[2] = {c->x[3], c->x[4]};
  bool dynamic = predict(c, i, dt);
  // Multi-foot relative velocity consensus does not depend on v_hat.
  // A split vote (including two sliding against two fixed feet) cannot
  // resolve a velocity prior. Do not turn a recovery hypothesis into Static.
  bool anchor[4], candidate[4];
  int loaded = 0, plausible = 0;
  for (int l = 0; l < 4; ++l) {
    const dw_contact *f = &c->diag.foot[l];
    anchor[l] = f->load.value && f->touch.value;
    loaded += anchor[l];
    // Estimated height itself can suppress touch after inertial coasting.
    // Only consider a recently anchored, loaded stance within the predicted
    // plane uncertainty. Never publish this hypothesis as measured contact.
    float dz = foot(c, l, 2) - c->params->robot.pad;
    candidate[l] =
        c->anchor_stamp[l] && i->now_us >= c->anchor_stamp[l] &&
        (i->now_us - c->anchor_stamp[l]) * 1e-6f <= p->coast_s &&
        c->diag.phase[l] == DW_STANCE && f->stationary.tag.valid &&
        f->normal_N >= c->params->robot.mass * 9.81f / 8 &&
        dz * dz <= 9 * (c->P[2][2] + p->position_noise * p->position_noise);
    plausible += candidate[l];
  }
  bool plane_lost = !loaded && plausible >= 3;
  const bool *use = plane_lost ? candidate : anchor;
  // A simultaneous unexplained step in two or more legs contradicts a
  // prior which exactly cancels the new motion. No expiry by elapsed time.
  if (onset & (onset - 1u)) {
    // A pulse alone cannot explain an abrupt common velocity change.
    // Compare increments before any foot correction. Absolute v cancels.
    for (int l = 0; l < 4; l++)
      if (onset & (1u << l)) {
        float dx = (c->x[3] - before[0]) + (c->v[l][0] - previous[l][0]);
        float dy = (c->x[4] - before[1]) + (c->v[l][1] - previous[l][1]);
        if ((!dynamic && !c->inertial_s) || dx * dx + dy * dy > 4 * var)
          c->disputed |= 1u << l;
      }
  }
  unsigned uncertain = 0;
  // Integrate differential travel in settled stand. Split votes cannot
  // identify the moving pair. Agreement does not prove static contact.
  uint64_t frontier = i->now_us;
  for (int l = 0; l < 4; l++) {
    uint64_t t = c->diag.foot[l].load.tag.sampled_us;
    if (t < frontier)
      frontier = t;
  }
  // Use changes of pair distances: invariant under body rotation and
  // translation, unlike the integral of sampled flexible-link velocities.
  bool reset_shape = c->diag.stage != DW_SUPPORT || loaded != 4 ||
                     c->diag.height_ref != c->shape_ref ||
                     frontier < c->travel_us ||
                     frontier - c->travel_us > 2 * DW_NOMINAL_DT_US;
  int peers[4] = {1, 1, 1, 1}, pair = 0;
  for (int l = 0; l < 4; l++)
    for (int j = l + 1; j < 4; j++) {
      float delta[3];
      for (int k = 0; k < 3; k++)
        delta[k] = c->diag.foot_B[l][k] - c->diag.foot_B[j][k];
      float len = sqrtf(dot3(delta, delta));
      float *base = &c->separation[pair++];
      if (reset_shape || *base == 0)
        *base = len;
      if (fabsf(len - *base) < 3 * p->position_noise) {
        peers[l]++;
        peers[j]++;
      }
      // A slow reference separates persistent travel from sample jitter.
      if (frontier > c->travel_us && !reset_shape)
        *base += (len - *base) * ((frontier - c->travel_us) * 1e-6f / 3);
    }
  for (int l = 0; l < 4; l++)
    if (peers[l] < 3)
      uncertain |= 1u << l;
  c->travel_us = frontier;
  c->shape_ref = c->diag.height_ref;
  for (int l = 0; l < 4; l++) {
    dw_contact *f = &c->diag.foot[l];
    dw_evidence *e = &f->stationary;
    unsigned group = 0;
    int agree = 0;
    uint64_t stamp_us = e->tag.sampled_us;
    if (e->tag.valid && use[l])
      for (int j = 0; j < 4; j++) {
        const dw_evidence *other = &c->diag.foot[j].stationary;
        float delta[3];
        for (int k = 0; k < 3; k++)
          delta[k] = c->v[l][k] - c->v[j][k];
        if (other->tag.valid && use[j] && dot3(delta, delta) < var) {
          ++agree;
          group |= 1u << j;
          if (other->tag.sampled_us < stamp_us)
            stamp_us = other->tag.sampled_us;
        }
      }
    float vx = c->v[l][0] + c->inertial_xy[0];
    float vy = c->v[l][1] + c->inertial_xy[1];
    bool conflict = c->inertial_s > 0 && vx * vx + vy * vy > 4 * var;
    bool quiet = dot3(c->v[l], c->v[l]) < var;
    if (e->tag.valid && (quiet || (!f->touch.value && f->normal_N < 1)))
      c->disputed &= ~(1u << l);
    if (e->tag.valid && (c->disputed & (1u << l)))
      uncertain |= 1u << l;
    // Distinguish a relative outlier from a common motion with no ground
    // reference. Evaluate all peers before invalidating any source tag.
    if (e->tag.valid &&
        ((conflict && e->value) || (!conflict && !e->value && !quiet &&
                                    agree >= 2 && 2 * agree > loaded)))
      uncertain |= 1u << l;
    // Recovery is a new, quiescent hypothesis. No credit from ordinary
    // tracking, a different group, or a held / interrupted sample stream.
    if (plane_lost)
      group |= 16u;
    bool eligible = !e->value && !dynamic && !conflict && quiet &&
                    agree >= (plane_lost ? 3 : 2) && 2 * agree > loaded;
    if (!eligible || c->recovery_group[l] != group ||
        stamp_us < c->recovery_stamp[l] ||
        stamp_us - c->recovery_stamp[l] > 3 * DW_NOMINAL_DT_US)
      c->reacquire_s[l] = 0;
    c->recovery_group[l] = eligible ? group : 0;
    if (eligible && stamp_us > c->recovery_stamp[l]) {
      float elapsed = c->reacquire_s[l] > 0
                          ? (stamp_us - c->recovery_stamp[l]) * 1e-6f
                          : fminf(dt, .002f);
      c->reacquire_s[l] = fminf(.1f, c->reacquire_s[l] + elapsed);
      if (c->reacquire_s[l] >= .016f)
        c->diag.reacquiring |= 1u << l;
    }
    c->recovery_stamp[l] = stamp_us;
  }
  for (int l = 0; l < 4; ++l)
    if (uncertain & (1u << l)) {
      c->diag.reacquiring &= ~(1u << l);
      dw_evidence *e = &c->diag.foot[l].stationary;
      *e = evidence(e->tag.sampled_us, false, 0,
                    e->sources | DW_ANCHOR_UNCERTAIN);
    }
  // Effective height of the rigid tip at distributed load on flat ground.
  if (c->diag.stage == DW_SUPPORT && loaded == 4) {
    float rigid = c->params->robot.pad;
    for (int l = 0; l < 4; l++)
      rigid -= .25f * dot3(R[2], c->diag.foot_B[l]);
    float offset = bound(.01465f + .080f * (.353f - rigid), .011f, .021f);
    c->compliance += bound(offset - c->compliance, -.05f * dt, .05f * dt);
  }
  predict_feet(c, dt);
  int count = 0;
  for (int l = 0; l < 4; l++) {
    dw_evidence e = c->diag.foot[l].stationary;
    bool recovery = (c->diag.reacquiring & (1u << l)) != 0;
    if (!e.value && !recovery)
      continue;
    count += e.value;
    if (e.tag.sampled_us <= c->observed[l])
      continue;
    c->observed[l] = e.tag.sampled_us;
    c->diag.observations++;
    for (int k = 0; k < 3; k++)
      c->diag.innovation[k] = -c->v[l][k] - c->x[3 + k];
    if (recovery) {
      // Provisional velocity only. No plane or foot anchor, no gait permit.
      // Bound each scalar gain to 1/8 even after an unobserved interval.
      for (int k = 0; k < 3; ++k)
        correct(c, 3 + k, -1, -c->v[l][k],
                fmaxf(7 * c->P[3 + k][3 + k],
                      4 * p->velocity_noise * p->velocity_noise));
      continue;
    }
    if (anchor[l])
      c->anchor_stamp[l] = e.tag.sampled_us;
    float scale = 1 / (e.confidence * e.confidence);
    for (int k = 0; k < 3; k++) {
      correct(c, 6 + 3 * l + k, k, dot3(R[k], c->diag.foot_B[l]),
              scale * p->position_noise * p->position_noise);
      correct(c, 3 + k, -1, -c->v[l][k],
              scale * p->velocity_noise * p->velocity_noise);
    }
    correct(c, 8 + 3 * l, -1, c->params->robot.pad - c->compliance,
            scale * p->position_noise * p->position_noise);
  }
  memcpy(c->diag.base_pos_W, c->x, 12);
  memcpy(c->diag.base_vel_W, c->x + 3, 12);
  for (int l = 0; l < 4; l++)
    for (int k = 0; k < 3; k++)
      c->diag.foot_W[l][k] = foot(c, l, k);
  c->diag.height = c->x[2];
  for (int k = 0; k < 6; k++)
    c->diag.covariance[k] = c->P[k][k];
  stamp(c, 3);
  return count;
}
