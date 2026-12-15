// Port of 65859eba src/layer3_control/contact_qp.c. Timing is caller-owned.
#include <math.h>
static void cross3(double *v, const double *a, const double *b) {
  for (int k = 0; k < 3; k++)
    v[k] = a[(k + 1) % 3] * b[(k + 2) % 3] - a[(k + 2) % 3] * b[(k + 1) % 3];
}
// Match mju_dot four-term reduction order in the Cholesky seed.
static double inner(const double *a, const double *b, int n) {
  double t = 0;
  int j = 0;
  if (n >= 4) {
    t = (a[0] * b[0] + a[2] * b[2]) + (a[1] * b[1] + a[3] * b[3]);
    j = 4;
  }
  for (; j < n; j++)
    t += a[j] * b[j];
  return t;
}
static void solve6(double *x, double *A, const double *b) {
  for (int i = 0; i < 6; i++) {
    double *row = A + 6 * i;
    row[i] = sqrt(fmax(1e-12, row[i] - inner(row, row, i)));
    double inv = 1 / row[i];
    for (int j = i + 1; j < 6; j++) {
      double *other = A + 6 * j;
      other[i] = (other[i] - inner(row, other, i)) * inv;
    }
    x[i] = (b[i] - inner(row, x, i)) / row[i];
  }
  for (int i = 5; i >= 0; i--) {
    for (int j = i + 1; j < 6; j++)
      x[i] -= A[j * 6 + i] * x[j];
    x[i] /= A[i * 6 + i];
  }
}
#include "contact_qp.h"
#include <math.h>
#include <string.h>

/* Each foot chooses barycentric weights over zero and five admissible
   forces. Pairwise simplex descent exactly minimizes along each exchange. */
enum { VERTICES = 7, SWEEPS = 32 };
typedef struct {
  double f[3], w[6];
} Vertex;
static const double q[6] = {1, 1, 1, 1, 1, 1};
static double dot(const double *a, const double *b, int n) {
  double sum = 0;
  for (int k = 0; k < n; k++)
    sum += a[k] * b[k];
  return sum;
}
static int vertices(const ContactQP *p, int l, Vertex v[VERTICES]) {
  const double *n = p->frame[l];
  if (!(fabs(dot(n, n, 3) - 1) < 1e-5 && p->mu[l] >= 0 &&
        p->max_normal[l] >= 0))
    return 0;
  if (!isfinite(p->mu[l]) || !isfinite(p->max_normal[l]))
    return 0;
  for (int k = 0; k < 3; k++) {
    if (!isfinite(p->prev[l][k]) || !isfinite(p->lo[l][k]) ||
        !isfinite(p->hi[l][k]))
      return 0;
    for (int j = 0; j <= k; j++) {
      double metric = dot(n + 3 * k, n + 3 * j, 3);
      if (!(fabs(metric - (j == k)) < 1e-5))
        return 0;
    }
  }
  for (int j = 1; j < VERTICES - 1; j++) {
    double dir[3], cap = p->max_normal[l];
    for (int k = 0; k < 3; k++) {
      dir[k] = n[k];
      if (j > 1)
        dir[k] += (j % 2 ? -1 : 1) * p->mu[l] * n[(j < 4 ? 3 : 6) + k];
    }
    for (int k = 0; k < 3; k++) {
      double torque = 0;
      for (int a = 0; a < 3; a++)
        torque -= p->jac[l][a][k] * dir[a];
      if (!isfinite(torque) || !(p->lo[l][k] <= 0 && p->hi[l][k] >= 0))
        return 0;
      if (torque > 0)
        cap = fmin(cap, p->hi[l][k] / torque);
      if (torque < 0)
        cap = fmin(cap, p->lo[l][k] / torque);
    }
    for (int k = 0; k < 3; k++)
      v[j].w[k] = v[j].f[k] = cap * dir[k];
    cross3(v[j].w + 3, p->arm[l], v[j].f);
    for (int k = 0; k < 6; k++)
      if (!isfinite(v[j].w[k]))
        return 0;
  }
  return 1;
}
/* Regularized unconstrained optimum in six-dimensional wrench space.
   Its feasible radial projection is an additional vertex and warm start. */
static void seed(const ContactQP *p, Vertex v[4][VERTICES],
                 double weights[4][VERTICES], JointCommand *r) {
  double A[4][3][6] = {0}, H[36] = {0}, b[6], y[6];
  memcpy(b, p->goal, sizeof(b));
  for (int k = 0; k < 6; k++)
    H[6 * k + k] = 0.016 / q[k];
  for (int l = 0; l < 4; l++)
    if (p->active[l])
      for (int j = 0; j < 3; j++) {
        double *a = A[l][j];
        a[j] = 1;
        cross3(a + 3, p->arm[l], a);
        for (int k = 0; k < 6; k++) {
          b[k] -= a[k] * 0.375 * p->prev[l][j];
          for (int h = 0; h < 6; h++)
            H[6 * k + h] += a[k] * a[h];
        }
      }
  solve6(y, H, b);
  for (int l = 0; l < 4; l++)
    if (p->active[l]) {
      Vertex *x = &v[l][VERTICES - 1];
      double f[3], t[3];
      for (int k = 0; k < 3; k++)
        f[k] = dot(A[l][k], y, 6) + 0.375 * p->prev[l][k];
      const double *n = p->frame[l];
      double normal = dot(f, n, 3);
      for (int k = 0; k < 3; k++)
        t[k] = f[k] - normal * n[k];
      normal = fmax(0, fmin(normal, p->max_normal[l]));
      double scale =
          fmin(1, p->mu[l] * normal / fmax(1e-14, sqrt(dot(t, t, 3))));
      for (int k = 0; k < 3; k++)
        x->f[k] = normal * n[k] + scale * t[k];
      scale = 1;
      for (int k = 0; k < 3; k++) {
        double tau = 0;
        for (int j = 0; j < 3; j++)
          tau -= p->jac[l][j][k] * x->f[j];
        if (tau > 0)
          scale = fmin(scale, p->hi[l][k] / tau);
        if (tau < 0)
          scale = fmin(scale, p->lo[l][k] / tau);
      }
      for (int k = 0; k < 3; k++)
        r->force[l][k] = x->w[k] = x->f[k] *= scale;
      cross3(x->w + 3, p->arm[l], x->f);
      for (int k = 0; k < 6; k++)
        r->allocated[k] += x->w[k];
      weights[l][0] = 0;
      weights[l][VERTICES - 1] = 1;
    }
}
void contact_qp(const ContactQP *p, JointCommand *r) {
  Vertex v[4][VERTICES] = {0};
  double weight[4][VERTICES] = {{0}};
  memset(r->force, 0, sizeof(r->force));
  memset(r->allocated, 0, sizeof(r->allocated));
  r->iterations = 0;
  r->qp_status = -1;
  r->violation = 0;
  r->gap = 0;
  int contacts = 0;
  for (int k = 0; k < 6; k++)
    if (!isfinite(p->goal[k]))
      goto finish;
  for (int l = 0; l < 4; l++)
    if (p->active[l]) {
      if (!vertices(p, l, v[l]))
        goto finish;
      weight[l][0] = 1;
      contacts++;
    }
  if (!contacts) {
    r->qp_status = -2;
    goto finish;
  }
  seed(p, v, weight, r);
  r->qp_status = 2;
  for (int it = 0; it < SWEEPS; it++) {
    double gap = 0;
    for (int l = 0; l < 4; l++)
      if (p->active[l]) {
        double grad[VERTICES];
        int low = 0, high = -1;
        for (int j = 0; j < VERTICES; j++) {
          Vertex *x = &v[l][j];
          grad[j] = 0;
          for (int k = 0; k < 6; k++)
            grad[j] += x->w[k] * q[k] * (r->allocated[k] - p->goal[k]);
          for (int k = 0; k < 3; k++)
            grad[j] +=
                x->f[k] * (0.016 * r->force[l][k] - 0.006 * p->prev[l][k]);
          if (grad[j] < grad[low])
            low = j;
          if (weight[l][j] > 0 && (high < 0 || grad[j] > grad[high]))
            high = j;
        }
        double diff = grad[high] - grad[low];
        gap = fmax(gap, diff);
        if (diff <= 1e-7)
          continue;
        double dw[6], df[3], curvature = 0;
        for (int k = 0; k < 6; k++) {
          dw[k] = v[l][low].w[k] - v[l][high].w[k];
          curvature += q[k] * dw[k] * dw[k];
        }
        for (int k = 0; k < 3; k++)
          df[k] = dw[k];
        double step =
            fmin(weight[l][high], diff / (curvature + 0.016 * dot(df, df, 3)));
        weight[l][low] += step;
        weight[l][high] -= step;
        for (int k = 0; k < 6; k++)
          r->allocated[k] += step * dw[k];
        for (int k = 0; k < 3; k++)
          r->force[l][k] += step * df[k];
      }
    r->iterations = it + 1;
    r->gap = gap;
    if (gap < 0.1) {
      r->qp_status = 1;
      break;
    }
  }
  for (int l = 0; l < 4; l++)
    if (p->active[l]) {
      double *f = r->force[l], fn = dot(f, p->frame[l], 3);
      double ft = hypot(dot(f, p->frame[l] + 3, 3), dot(f, p->frame[l] + 6, 3));
      r->violation =
          fmax(r->violation,
               fmax(-fn, fmax(fn - p->max_normal[l], ft - p->mu[l] * fn)));
      for (int k = 0; k < 3; k++) {
        double t = 0;
        for (int j = 0; j < 3; j++)
          t -= p->jac[l][j][k] * f[j];
        r->violation =
            fmax(r->violation, fmax(t - p->hi[l][k], p->lo[l][k] - t));
      }
    }
  if (r->violation > 1e-7 || !isfinite(r->gap))
    r->qp_status = -3;
  for (int l = 0; l < 4; l++)
    for (int k = 0; k < 3; k++)
      if (!isfinite(r->force[l][k]))
        r->qp_status = -3;
  if (r->qp_status < 0) {
    memset(r->force, 0, sizeof(r->force));
    memset(r->allocated, 0, sizeof(r->allocated));
  }
finish:
  return;
}
