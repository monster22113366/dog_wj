#include "internal.h"
static float approach(float x, float target, float band, float step) {
  float e = target - x;
  return fabsf(e) <= band + 1e-7f
             ? x
             : x + copysignf(fminf(step, fabsf(e) - band), e);
}
// adaptive_trot.c: commit only at launch. Reverse uses signed progress.
void dw_legacy_commit(dw_context *c) {
  dw_diag *d = &c->diag;
  const dw_control_params *p = &c->params->control;
  float speed = bound(fminf(fabsf(d->accepted_vx),
                            c->filtered_vx * (d->accepted_vx < 0 ? -1 : 1)) /
                          .5f,
                      0, 1);
  float target =
      p->cadence + (c->late ? 0 : .2f * speed * speed * (3 - 2 * speed));
  d->cadence_hz =
      approach(d->cadence_hz, target, .006f, .2f * fminf(.5f, c->since_lift));
  target = p->duty - .015f * speed - (c->late ? .015f : 0);
  d->duty = approach(d->duty, bound(target, .54f, 1 - .195f * d->cadence_hz),
                     .002f, .008f);
  float ceiling = fminf(.08f, 1.4f * (1 - d->duty) / d->cadence_hz / 3.75f);
  d->clearance = bound(
      d->clearance + bound((c->scuff ? ceiling : p->clearance) - d->clearance,
                           -.002f, .004f),
      p->clearance, ceiling);
  c->late = c->scuff = false;
}
static bool guard(dw_context *c) {
  int a = 1 - c->pair, b = a + 2;
  float axis[3], arm[3], m[3], *w = c->diag.desired_wrench;
  for (int k = 0; k < 3; k++) {
    axis[k] = foot(c, b, k) - foot(c, a, k);
    arm[k] = dot3(c->R[k], c->params->robot.com_B) -
             dot3(c->R[k], c->diag.foot_B[a]);
  }
  float t =
      sqrtf(fmaxf(0, c->x[2] + dot3(c->R[2], c->params->robot.com_B)) / 9.81f);
  float x = arm[0] + t * c->x[3], y = arm[1] + t * c->x[4],
        len = hypotf(axis[0], axis[1]);
  if (len < .1f) {
    c->diag.guard_reason = 32;
    return false;
  }
  c->capture_distance = fabsf(x * axis[1] - y * axis[0]) / len;
  float fraction = (x * axis[0] + y * axis[1]) / (len * len);
  cross(m, arm, w);
  c->diag.guard_distance = c->capture_distance;
  c->diag.guard_arm = w[2] > 0 ? fabsf(dot3(axis, m) + dot3(axis, w + 3)) /
                                     (w[2] * sqrtf(dot3(axis, axis)))
                               : INFINITY;
  c->diag.guard_reason =
      (fraction < .12f || fraction > .88f ? 1u : 0u) |
      (c->capture_distance > .045f ? 2u : 0u) |
      (c->diag.guard_arm > .045f ? 4u : 0u) |
      (w[2] <= 0 || w[2] > 320 ? 8u : 0u) |
      (hypotf(w[0], w[1]) > c->params->control.mu * w[2] ? 16u : 0u);
  return fraction >= .12f && fraction <= .88f &&
         fabsf(x * axis[1] - y * axis[0]) <= .045f * len && w[2] > 0 &&
         w[2] <= 320 && hypotf(w[0], w[1]) <= c->params->control.mu * w[2] &&
         fabsf(dot3(axis, m) + dot3(axis, w + 3)) <=
             .045f * w[2] * sqrtf(dot3(axis, axis));
}
static bool launch(dw_context *c, int l) {
  dw_diag *d = &c->diag;
  float home[3], J[3][3];
  const dw_robot_params *r = &c->params->robot;
  dw_fk(r, l, r->stand, home, J);
  float co = cosf(c->yaw), si = sinf(c->yaw), x = co * home[0] - si * home[1],
        y = si * home[0] + co * home[1];
  float vx = d->accepted_vx * co, vy = d->accepted_vx * si;
  float horizon = c->params->control.scheme_a_explore
                      ? scheme_horizon(c)
                      : (1 - .5f * d->duty) / d->cadence_hz;
  float midpoint = 0;
  for (int j = 1 - c->pair; j < 4; j += 2)
    midpoint +=
        .5f * (co * (foot(c, j, 0) - c->x[0]) + si * (foot(c, j, 1) - c->x[1]));
  float dx = .025f * (co * c->x[3] + si * c->x[4] - d->accepted_vx -
                      asinf(bound(c->R[2][0], -1, 1))) +
             .002f * c->omega[1] + .025f * (r->com_B[0] - midpoint);
  dx = bound(.25f * dx, -.012f, .012f);
  for (int k = 0; k < 3; k++) {
    c->anchor[l][k] = foot(c, l, k);
    float ref = k ? vy : vx;
    c->landing[l][k] =
        k == 2 ? r->pad - c->compliance
               : c->x[k] + (k ? y : x) +
                     (c->params->control.scheme_a_explore
                          ? c->x[k + 3] * horizon
                          : ((1 - d->duty) * c->x[k + 3] + .5f * ref) /
                                d->cadence_hz) +
                     .08f * (c->x[k + 3] - ref) +
                     horizon * d->yaw_rate * (k ? x : -y) + (k ? si : co) * dx;
  }
  float seed[3];
  memcpy(seed, c->q_ref + 3 * l, sizeof seed);
  if (!dw_control_q(r, seed))
    memcpy(seed, r->stand, sizeof seed);
  for (int j = 0; j <= 16; j++) {
    float u = j / 16.f, v = u < .5f ? u * 2 : 2 * (1 - u), world[3],
          body[3] = {0}, solution[3];
    for (int k = 0; k < 3; k++)
      world[k] =
          c->anchor[l][k] + smooth(u) * (c->landing[l][k] - c->anchor[l][k]);
    world[2] += d->clearance * smooth(v);
    for (int k = 0; k < 3; k++)
      for (int a = 0; a < 3; a++)
        body[k] += c->R[a][k] * (world[a] - c->x[a]);
    if (!dw_ik(r, l, body, seed, solution))
      return false;
    memcpy(seed, solution, sizeof seed);
  }
  c->phase_s[l] = 0;
  c->released[l] = false;
  c->seek_s[l] = 0;
  d->phase[l] = DW_SWING;
  return true;
}
static bool track(dw_context *c, int l, float dt) {
  dw_diag *d = &c->diag;
  float *goal = d->foot_goal_W[l], *speed = d->foot_speed_W[l];
  float T = (1 - d->duty) / d->cadence_hz, L = c->params->control.load_s;
  bool touch = d->foot[l].touch.value;
  float t = c->phase_s[l];
  if (d->phase[l] == DW_SWING) {
    d->weight[l] = 0;
    float u = bound(t / T, 0, 1), v = u < .5f ? 2 * u : 2 * (1 - u);
    for (int k = 0; k < 3; k++) {
      float delta = c->landing[l][k] - c->anchor[l][k];
      goal[k] = c->anchor[l][k] + smooth(u) * delta;
      speed[k] = slope(u) * delta / T;
    }
    goal[2] += d->clearance * smooth(v);
    speed[2] += d->clearance * slope(v) * (u < .5f ? 2 : -2) / T;
    if (d->foot[l].touch.tag.valid && !touch)
      c->released[l] = true;
    if (c->released[l] && u > .25f && u < .75f && touch)
      c->scuff = true;
    if (t >= T) {
      float s = bound((t - T) / .2f, 0, 1);
      goal[2] -= .02f * s * s * (3 - 2 * s);
      speed[2] = -.6f * s * (1 - s);
      if (s >= .2f)
        c->late = true;
      if (s >= 1)
        return false;
    }
    if (t >= T / 2 && touch && c->released[l] &&
        (d->foot[l].load.value ||
         foot(c, l, 2) <=
             c->params->robot.pad + 2 * c->params->control.position_noise)) {
      d->phase[l] = DW_LOADING;
      t = c->phase_s[l] = 0;
      memcpy(c->anchor[l], goal, 12);
      memcpy(c->landing[l], speed, 12);
    }
  }
  if (d->phase[l] == DW_LOADING) {
    float u = bound(t / L, 0, 1);
    d->weight[l] = u * u * (3 - 2 * u);
    for (int k = 0; k < 3; k++) {
      goal[k] = c->anchor[l][k] + L * c->landing[l][k] * (u - u * u / 2);
      speed[k] = c->landing[l][k] * (1 - u);
    }
    // A brief Touch pulse is not a load-bearing foot. Retain the endpoint
    // impedance and seek below the predicted plane until contact returns.
    if (!touch)
      c->seek_s[l] += dt;
    float seek = bound(c->seek_s[l] / .10f, 0, 1);
    goal[2] -= .014f * smooth(seek);
    if (!touch) {
      speed[2] -= .14f * slope(seek);
      d->weight[l] = 0;
      if (seek >= 1)
        return false;
    }
    if (u >= 1 && touch) {
      d->phase[l] = DW_STANCE;
    }
  }
  if (d->phase[l] == DW_STANCE) {
    d->weight[l] = 1;
    for (int k = 0; k < 3; k++) {
      goal[k] = foot(c, l, k);
      speed[k] = 0;
    }
  }
  c->phase_s[l] += dt;
  return true;
}
static void transition(dw_context *c, const dw_input *i, dw_stage stage) {
  c->diag.stage = stage;
  c->elapsed = 0;
  c->ready = 0;
  c->phase_rate = 1;
  c->height_start = c->diag.height;
  memcpy(c->start, i->q, sizeof c->start);
  memcpy(c->start_dq, i->dq, sizeof c->start_dq);
}
static void enter_gather(dw_context *c) {
  if (c->diag.stage != DW_GATHER)
    c->recover_s = 0;
  c->diag.stage = DW_GATHER;
}
bool plan(dw_context *c, const dw_input *i, float dt, bool degraded) {
  const dw_control_params *p = &c->params->control;
  const dw_robot_params *r = &c->params->robot;
  dw_diag *d = &c->diag;
  dw_mode mode = i->command.mode;
  bool busy = false;
  for (int l = 0; l < 4; l++)
    busy |= d->phase[l] != DW_STANCE;
  c->elapsed += dt;
  c->since_lift += dt;
  if (d->stage == DW_OFF) {
    transition(c, i, DW_RISE);
    c->yaw = atan2f(c->R[1][0], c->R[0][0]);
    memcpy(c->body_ref, c->x, sizeof c->body_ref);
    d->cadence_hz = p->cadence;
    d->duty = p->duty;
    d->clearance = p->clearance;
    d->height_ref = d->height;
  }
  float evidence_dt = 0;
  if (d->stage == DW_RISE) {
    unsigned mask = 0;
    uint64_t oldest = i->now_us;
    for (int l = 0; l < 4; l++) {
      const dw_contact *f = &d->foot[l];
      uint64_t stamp = f->load.tag.sampled_us;
      bool valid = fresh(f->load.tag, i->now_us, DW_NOMINAL_DT_US);
      if (valid && stamp >= c->leg_stamp[l] && f->touch.value &&
          f->load.value) {
        mask |= 1u << l;
        if (stamp < oldest)
          oldest = stamp;
      }
      if (valid && stamp > c->leg_stamp[l])
        c->leg_stamp[l] = stamp;
    }
    bool bearing =
        mask == 15 || mask == 7 || mask == 11 || mask == 13 || mask == 14;
    // A repeated frontier holds the window. The watchdog still uses wall time.
    if (!bearing || oldest < c->load_stamp) {
      c->loaded_s = 0;
      c->load_stamp = 0;
    } else if (oldest > c->load_stamp) {
      uint64_t gap = oldest - c->load_stamp;
      if (!c->load_stamp || gap > 2 * DW_NOMINAL_DT_US)
        c->loaded_s = 0;
      else
        evidence_dt = gap * 1e-6f;
      c->loaded_s += evidence_dt;
      c->load_stamp = oldest;
    }
    if (c->loaded_s >= p->load_s)
      c->acquired = true;
    if (c->loaded_s >= p->load_s)
      c->lost_s = 0;
    else
      c->lost_s += dt;
    // Permit initial seating, then coast only briefly during elastic unloading.
    bool pause = c->lost_s > (c->acquired ? .32f : .8f);
    if (c->lost_s > (c->acquired ? .62f : p->transition_timeout_s) ||
        c->elapsed > p->rise_s + 2 * p->transition_timeout_s + p->settle_s +
                         p->transfer_s)
      return false;
    if (c->elapsed - c->phase_delay < p->rise_s)
      c->transfer = 0;
    float old = c->phase_rate;
    c->phase_rate = approach(old, pause ? 0 : 1, 0, dt / p->settle_s);
    c->phase_delay += dt * (1 - .5f * (old + c->phase_rate));
  }
  if (d->stage == DW_RISE && c->elapsed - c->phase_delay >= p->rise_s) {
    c->end_s += dt;
    d->rise_load_error = d->rise_error = d->rise_speed = 0;
    for (int a = 0; a < 12; a++) {
      d->rise_error = fmaxf(d->rise_error, fabsf(i->q[a] - r->stand[a % 3]));
      d->rise_load_error = fmaxf(
          d->rise_load_error,
          fabsf(r->stand[a % 3] - i->q[a] -
                i->tau_feedback[a] /
                    pd_stiffness(p, a % 3, pd_opening(i->q + a - a % 3))));
      d->rise_speed = fmaxf(d->rise_speed, fabsf(i->dq[a]));
    }
    d->rise_height_error = d->height_ref - d->height;
    float measured_load = 0;
    bool loaded = true;
    for (int l = 0; l < 4; l++) {
      loaded &= d->foot[l].load.tag.sampled_us == c->leg_stamp[l] &&
                c->loaded_s >= p->load_s && d->foot[l].load.value &&
                d->foot[l].touch.value &&
                fresh(d->foot[l].load.tag, i->now_us, DW_NOMINAL_DT_US) &&
                d->foot[l].stationary.value;
      measured_load += d->foot[l].normal_N;
    }
    // Supporting a real load requires PD error. Load qualification, geometry
    // and attainable task height are separate from the unloaded angle target.
    bool stable = loaded && measured_load >= .5f * r->mass * 9.81f &&
                  c->R[2][2] > .98f && d->height >= p->height_min;
    bool quiet =
        d->rise_speed <= p->arrival_speed && fabsf(c->x[5]) <= p->arrival_speed;
    bool capacity = c->transfer < .1f || d->support_ratio >= .8f;
    bool balanced = d->rise_error <= p->arrival_error ||
                    d->rise_load_error <= p->arrival_error;
    c->ready =
        stable && capacity && quiet && balanced ? c->ready + evidence_dt : 0;
    if (stable && capacity && (c->transfer > 0 || c->ready >= p->settle_s))
      c->transfer = fminf(1, c->transfer + dt / p->transfer_s);
    if (!stable || !capacity)
      c->transfer = fmaxf(0, c->transfer - dt / p->transfer_s);
    // Lost support does not advance the handoff. A sustained loss or an
    // unreachable final task still exits through the bounded safety path.
    bool geometry = d->height >= p->height_min &&
                    d->height <= p->height_max + 3 * p->position_noise;
    if (c->transfer >= 1 && stable && quiet && capacity && geometry) {
      d->stage = DW_SUPPORT;
      c->elapsed = 0;
      c->ready = 0;
    } else if (c->end_s > p->transition_timeout_s + p->settle_s +
                              p->transfer_s + p->transition_timeout_s)
      return false;
  }
  // Elastic load transfer can invalidate Static before Touch/Load.
  // Do not advance another pair while the observation is uncertain.
  if (d->stage == DW_WALK && degraded && d->reason == DW_CONTACT) {
    int loaded = 0;
    for (int l = 0; l < 4; l++)
      loaded += d->phase[l] == DW_STANCE && d->foot[l].touch.value &&
                d->foot[l].load.value;
    c->uncertain_s += dt;
    if (loaded >= 2 && c->uncertain_s <= 2 * p->load_s)
      degraded = false;
  } else
    c->uncertain_s = 0;
  if (d->stage == DW_WALK && (mode != DW_TROT || degraded))
    enter_gather(c);
  if (d->stage == DW_GATHER && !busy && fabsf(d->accepted_vx) < .002f &&
      fabsf(d->yaw_rate) < .004f) {
    bool restored = !degraded && (mode != DW_TROT || guard(c)) &&
                    hypotf(c->x[3], c->x[4]) < .08f &&
                    hypotf(c->omega[0], c->omega[1]) < .5f;
    for (int l = 0; l < 4; l++)
      restored &= d->foot[l].load.value && d->foot[l].stationary.value;
    c->recover_s = restored ? c->recover_s + dt : 0;
    if (mode != DW_TROT && restored) {
      c->elapsed = 0;
      d->stage = DW_SUPPORT;
      c->recover_s = 0;
      c->recovery_blocked = false;
      c->retries = 0;
    } else if (mode == DW_TROT && c->recover_s >= .2f && c->retries < 1) {
      d->stage = DW_WALK;
      c->recover_s = 0;
      c->since_lift = 0;
      c->retries++;
      c->recovery_blocked = false;
    } else {
      d->reason |= DW_TRACKING;
      c->recovery_blocked = true;
    }
  }
  // Flight and unfinished braking do not provide stable recovery evidence.
  if (d->stage == DW_GATHER &&
      (busy || fabsf(d->accepted_vx) >= .002f || fabsf(d->yaw_rate) >= .004f))
    c->recover_s = 0;
  d->recovery = c->recovery_blocked;
  d->retries = c->retries;
  if (mode == DW_DISABLED && (d->stage == DW_SUPPORT || d->stage == DW_RISE))
    transition(c, i, DW_LOWER);
  if (d->stage == DW_SUPPORT && mode == DW_TROT && !degraded &&
      !c->recovery_blocked) {
    d->stage = DW_WALK;
    c->since_lift = 0;
    c->ready = 0;
  }
  bool walk = d->stage == DW_WALK;
  float cap = walk && p->scheme_a_explore ? scheme_speed(c, i) : p->max_speed;
  d->accepted_vx = approach(
      d->accepted_vx, walk ? bound(i->command.target_vx, -cap, cap) : 0, 0,
      dt * (d->accepted_vx * i->command.target_vx >= 0 &&
                    fabsf(d->accepted_vx) < fabsf(i->command.target_vx) && walk
                ? .5f
                : .8f));
  d->yaw_rate = approach(
      d->yaw_rate,
      walk ? bound(i->command.target_yaw_rate, -p->max_yaw, p->max_yaw) : 0, 0,
      dt);
  if (d->stage == DW_RISE && c->transfer == 0) {
    c->yaw = atan2f(c->R[1][0], c->R[0][0]);
    memcpy(c->body_ref, c->x, sizeof c->body_ref);
  }
  if (d->stage == DW_SUPPORT && c->elapsed > .5f)
    memcpy(c->body_ref, c->x, sizeof c->body_ref);
  c->yaw += dt * d->yaw_rate;
  // Track commanded yaw rate with a short heading memory.
  if (d->stage == DW_SUPPORT || walk || d->stage == DW_GATHER)
    c->yaw += dt / (.35f + dt) *
              remainderf(atan2f(c->R[1][0], c->R[0][0]) - c->yaw, 6.283185307f);
  float co = cosf(c->yaw), si = sinf(c->yaw);
  c->filtered_vx +=
      dt / (.15f + dt) * (co * c->x[3] + si * c->x[4] - c->filtered_vx);
  for (int k = 0; k < 2; k++)
    c->body_ref[k] =
        c->x[k] +
        bound(c->body_ref[k] + dt * d->accepted_vx * (k ? si : co) - c->x[k],
              -.04f, .04f);
  d->height_ref =
      approach(d->height_ref,
               bound(i->command.target_height, p->height_min, p->height_max), 0,
               .1f * dt);
  stamp(c, 4);
  if (d->stage == DW_RISE || d->stage == DW_LOWER) {
    bool rise = d->stage == DW_RISE;
    float T = rise ? p->rise_s : p->lower_s,
          u = bound((c->elapsed - (rise ? c->phase_delay : 0)) / T, 0, 1),
          v = 1 - u;
    for (int a = 0; a < 12; a++) {
      float delta = (rise ? r->stand[a % 3] : r->park[a]) - c->start[a];
      c->q_ref[a] = c->start[a] + delta * smooth(u) +
                    c->start_dq[a] * T * u * v * v * v * (1 + 3 * u);
      c->dq_ref[a] = delta * slope(u) / T +
                     c->start_dq[a] * v * v * (1 + 2 * u - 15 * u * u);
    }
    if (rise) {
      // Open the parked linkage progressively before the lifting segment.
      for (int l = 0; l < 4; l++) {
        float b = smooth(bound((-c->start[3 * l + 2] - .2f) / .16f, 0, 1));
        float w = bound(u / .35f, 0, 1);
        for (int k = 0; k < 3; k++) {
          int axis = 3 * l + k;
          float delta = b * (r->fold[k] - c->start[axis]);
          c->q_ref[axis] += delta * smooth(w) * (1 - smooth(u));
          c->dq_ref[axis] +=
              delta *
              (slope(w) * (1 - smooth(u)) / .35f - smooth(w) * slope(u)) / T;
        }
      }
    }
    if (rise)
      for (int a = 0; a < 12; a++)
        c->dq_ref[a] *= c->phase_rate;
    if (!dw_control_q(r, c->q_ref))
      return false;
    for (int l = 1; l < 4; l++)
      if (!dw_control_q(r, c->q_ref + 3 * l))
        return false;
    if (!rise && u >= 1) {
      // Baseline fold_motion/fold_speed and settle/travel grace, in SI.
      bool arrived = true;
      for (int a = 0; a < 12; a++)
        arrived &= fabsf(i->q[a] - r->park[a]) <= p->arrival_error &&
                   fabsf(i->dq[a]) <= p->arrival_speed;
      c->ready = arrived ? c->ready + dt : 0;
      if (c->ready >= p->settle_s)
        c->release_s = fminf(p->transfer_s, c->release_s + dt);
      else if (!arrived && c->release_s > 0)
        return false;
      c->passive_s =
          c->release_s >= p->transfer_s && arrived ? c->passive_s + dt : 0;
      if (c->passive_s >= p->settle_s)
        d->stage = DW_OFF;
      else if (c->elapsed > T + p->transition_timeout_s)
        return false;
    }
  }
  if (walk && !busy) {
    bool ok = guard(c) && !d->reason;
    // Require independent load on the pair that will remain on the floor.
    for (int l = 1 - c->pair; l < 4; l += 2)
      ok &= d->foot[l].load.value;
    for (int l = 0; l < 4; l++)
      ok &= d->foot[l].touch.value && d->foot[l].normal_N > 2;
    c->ready = ok ? c->ready + dt : 0;
    if (!ok && c->since_lift >= .5f / d->cadence_hz) {
      int aa = 1 - c->pair, bb = aa + 2;
      float dx = foot(c, bb, 0) - foot(c, aa, 0),
            dy = foot(c, bb, 1) - foot(c, aa, 1), norm = dx * dx + dy * dy;
      if (norm > .01f) {
        float T = sqrtf(fmaxf(.1f, d->height) / 9.81f);
        float cx = c->x[0] + dot3(c->R[0], r->com_B) + T * c->x[3],
              cy = c->x[1] + dot3(c->R[1], r->com_B) + T * c->x[4];
        float t = bound(
            ((cx - foot(c, aa, 0)) * dx + (cy - foot(c, aa, 1)) * dy) / norm,
            .12f, .88f);
        float target[2] = {foot(c, aa, 0) + t * dx, foot(c, aa, 1) + t * dy};
        for (int k = 0; k < 2; k++)
          c->body_ref[k] +=
              dt * bound(2 * (target[k] - (k ? cy : cx)), -.12f, .12f);
      }

      int a = 1 - c->pair;
      float x = .5f * (foot(c, a, 0) + foot(c, a + 2, 0)) - c->x[0];
      float y = .5f * (foot(c, a, 1) + foot(c, a + 2, 1)) - c->x[1];
      float correction =
          bound(2 * (co * x + si * y - r->com_B[0]), -.12f, .12f);
      d->accepted_vx = approach(d->accepted_vx, correction, 0, dt);
    }
    if (c->ready >= .016f && c->since_lift >= .5f / d->cadence_hz) {
      if (p->scheme_a_explore)
        scheme_commit(c, i);
      else
        dw_legacy_commit(c);
      if (!launch(c, c->pair) || !launch(c, c->pair + 2)) {
        d->phase[c->pair] = d->phase[c->pair + 2] = DW_STANCE;
        enter_gather(c);
        d->reason |= DW_TRACKING;
        c->recovery_blocked = true;
      }
      c->pair = 1 - c->pair;
      c->since_lift = c->ready = 0;
    }
    if (c->since_lift > 1) {
      c->recovery_blocked = true;
      c->recover_s = 0;
      enter_gather(c);
      d->reason |= DW_TRACKING;
    }
  }
  for (int l = 0; l < 4; l++) {
    if (track(c, l, dt))
      continue;
    // A missed touchdown can be isolated only with three independent supports.
    int reliable = 0;
    for (int j = 0; j < 4; j++)
      if (j != l && d->phase[j] == DW_STANCE && d->foot[j].stationary.value)
        reliable++;
    if (reliable < 3)
      return false;
    d->phase[l] = DW_STANCE;
    d->weight[l] = 0;
    d->reason |= DW_CONTACT;
    enter_gather(c);
  }
  memcpy(d->joint_ref, c->q_ref, sizeof d->joint_ref);
  memcpy(d->joint_speed_ref, c->dq_ref, sizeof d->joint_speed_ref);
  d->transfer = c->transfer;
  stamp(c, 5);
  return true;
}
