#include "dw_ctrl.h"
#include <math.h>
#include <string.h>
// Eliminate passive angles before differentiation. Hip and distal link
// orientations are independent in the roll frame.
// The passive block determinant is proportional to
// sin(k-h-alpha), alpha=atan2(rod_pivot_z,rod_pivot_x).
// Fold and stand belong to the interval alpha-pi < k-h < alpha.
bool dw_control_q(const dw_robot_params *p, const float q[3]) {
  for (int a = 0; a < 3; a++)
    if (!(q[a] >= p->q_min[a] && q[a] <= p->q_max[a]))
      return false;
  float alpha = atan2f(.009576564051f, -.02631139337f), delta = q[2] - q[1];
  return delta > alpha - 3.14159265359f + p->branch_margin &&
         delta < alpha - p->branch_margin;
}
bool dw_fk(const dw_robot_params *p, unsigned l, const float q[3], float x[3],
           float J[3][3]) {
  if (l >= 4)
    return false;
  for (int a = 0; a < 3; a++)
    if (!(q[a] >= p->q_min[a] && q[a] <= p->q_max[a]))
      return false;
  if (fabsf(q[2] - q[1]) > 2.8f)
    return false;
  float s = sinf(q[0]), c = cosf(q[0]), y = (l < 2 ? -1 : 1) * p->lateral;
  float u = -p->thigh * cosf(q[1]), v = p->thigh * sinf(q[1]);
  float w = p->shank_x * cosf(q[2]) + p->shank_z * sinf(q[2]),
        t = p->shank_z * cosf(q[2]) - p->shank_x * sinf(q[2]);
  float z = v + t;
  x[0] = p->mount[l][0] + u + w;
  x[1] = p->mount[l][1] + c * y - s * z;
  x[2] = p->mount[l][2] + s * y + c * z;
  float j[3][3] = {{0, v, t},
                   {-s * y - c * z, s * u, s * w},
                   {c * y - s * z, -c * u, -c * w}};
  memcpy(J, j, sizeof j);
  return true;
}
bool dw_ik(const dw_robot_params *p, unsigned l, const float x[3],
           const float seed[3], float q[3]) {
  if (l >= 4)
    return false;
  double X = x[0] - p->mount[l][0], Y = x[1] - p->mount[l][1],
         Z = x[2] - p->mount[l][2], y = (l < 2 ? -1 : 1) * p->lateral;
  double depth = Y * Y + Z * Z - y * y, L = p->thigh,
         B = hypot(p->shank_x, p->shank_z), best = 1e9;
  if (depth < -1e-8)
    return false;
  float answer[3] = {0};
  for (int j = -1; j <= 1; j += 2) {
    double z = j * sqrt(fmax(depth, 0)),
           cs = (X * X + z * z - L * L - B * B) / (2 * L * B);
    if (fabs(cs) > 1.000002)
      continue;
    for (int k = -1; k <= 1; k += 2) {
      double delta = k * acos(fmin(1, fmax(-1, cs))),
             a = atan2(z, X) - atan2(B * sin(delta), L + B * cos(delta));
      double raw[] = {atan2(Z, Y) - atan2(z, y), acos(-1) - a,
                      atan2(p->shank_z, p->shank_x) - a - delta},
             cost = 0;
      float trial[3], pos[3], J[3][3];
      for (int m = 0; m < 3; m++) {
        trial[m] = fmin(p->q_max[m],
                        fmax(p->q_min[m], remainder(raw[m], 2 * acos(-1))));
        double d = trial[m] - seed[m];
        cost += d * d;
      }
      if (cost >= best || !dw_control_q(p, trial) ||
          !dw_fk(p, l, trial, pos, J))
        continue;
      if (hypot(hypot(pos[0] - x[0], pos[1] - x[1]), pos[2] - x[2]) < 2e-6) {
        best = cost;
        memcpy(answer, trial, sizeof answer);
      }
    }
  }
  if (best == 1e9)
    return false;
  memcpy(q, answer, sizeof answer);
  return true;
}
