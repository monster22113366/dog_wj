#ifndef DW_INTERNAL_H
#define DW_INTERNAL_H
#include "dw_ctrl.h"
#include <math.h>
#include <string.h>
static inline float bound(float x, float a, float b) {
  return x < a ? a : x > b ? b : x;
}
// 2 ms sampled PD envelope. Opening is k-h (rad), not a passive sensor.
static inline float pd_opening(const float q[3]) {
  return bound((q[2] - q[1] - .2f) / .6f, 0, 1);
}
static inline float pd_stiffness(const dw_control_params *p, int axis,
                                 float opening) {
  return axis == 2 ? fminf(p->kp, 24 + 24 * opening) : p->kp;
}
static inline float dot3(const float *a, const float *b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
static inline void cross(float *r, const float *a, const float *b) {
  for (int k = 0; k < 3; k++) {
    int u = (k + 1) % 3, v = (k + 2) % 3;
    r[k] = a[u] * b[v] - a[v] * b[u];
  }
}
static inline float smooth(float x) {
  return x * x * x * (10 + x * (-15 + 6 * x));
}
static inline float slope(float x) { return 30 * x * x * (1 - x) * (1 - x); }
static inline bool fresh(dw_tag t, uint64_t now, uint32_t limit) {
  return t.valid && now >= t.sampled_us && now - t.sampled_us <= limit;
}
static inline void stamp(dw_context *c, unsigned n) {
  c->diag.valid_stages |= 1u << n;
  if (c->profile)
    c->profile(n);
}
static inline float foot(dw_context *c, int l, int k) {
  return c->x[k] + dot3(c->R[k], c->diag.foot_B[l]);
}
static inline float jac(dw_context *c, int l, int k, int a) {
  float r = 0;
  for (int u = 0; u < 3; u++)
    r += c->R[k][u] * c->J[l][u][a];
  return r;
}

void dw_leg_gravity(const dw_robot_params *, const float *, int, const float[3],
                    float[3]);
void dw_gravity(const float *q, int leg, const float up[3], float tau[3]);
float scheme_horizon(const dw_context *);
float scheme_speed(dw_context *, const dw_input *);
void scheme_commit(dw_context *, const dw_input *);
int estimate(dw_context *c, const dw_input *i, float dt);
bool plan(dw_context *c, const dw_input *i, float dt, bool degraded);
bool actuate(dw_context *c, const dw_input *i, dw_output *o);
#endif
