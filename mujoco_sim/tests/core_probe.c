#include "dw_ctrl.h"
#include <stdio.h>
static void printv(const float *p, int n) {
  for (int i = 0; i < n; i++)
    printf(" %.10g", p[i]);
}
int main(void) {
  const dw_robot_params *p = &dw_default_params.robot;
  dw_context c;
  if (!ctrl_init(&c, &dw_default_params))
    return 1;
  printf("%.10g", p->mass);
  printv(p->com_B, 3);
  printv(p->inertia, 3);
  printv(p->imu_B, 3);
  for (int i = 0; i < 4; i++)
    printv(p->mount[i], 3);
  printf(" %.10g %.10g %.10g %.10g %.10g %.10g", p->thigh, p->shank_x,
         p->shank_z, p->lateral, p->pad, p->peak);
  printv(p->q_min, 3);
  printv(p->q_max, 3);
  printv(p->stand, 3);
  printf(" %.10g\n", p->branch_margin);
  float q[3], x[3], J[3][3], back[3];
  unsigned l;
  while (scanf("%u%f%f%f", &l, q, q + 1, q + 2) == 4) {
    if (!dw_fk(p, l, q, x, J)) {
      puts("reject");
      continue;
    }
    printv(x, 3);
    for (int i = 0; i < 3; i++)
      printv(J[i], 3);
    if (dw_ik(p, l, x, q, back))
      printv(back, 3);
    puts("");
  }
  return 0;
}
