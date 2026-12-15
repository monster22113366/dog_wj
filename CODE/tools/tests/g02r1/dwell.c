// Recovery eligibility must belong to a single, fresh, continuous cohort.
#define main old_est
#include "r1_est.c"
#undef main
static void update(unsigned mask, int fresh) {
  i.now_us += 2000;
  for (int l = 0; l < 4; l++) {
    float x[3], J[3][3], g[3], up[3] = {0, 0, 1};
    assert(dw_fk(&dw_default_params.robot, l, i.q + 3 * l, x, J));
    dw_gravity(i.q + 3 * l, l, up, g);
    for (int k = 0; k < 3; k++) {
      int a = 3 * l + k;
      if (fresh)
        i.joint[a] = i.feedback[a] = (dw_tag){i.now_us, true};
      i.tau_feedback[a] = (mask & (1u << l)) ? g[k] - 35 * J[2][k] : 0;
    }
  }
  i.gyro = i.accel = (dw_tag){i.now_us, true};
  estimate(&c, &i, .002f);
  printf("%lu,%u,%d,%u,%u,%.6g,%u,%.6g\n", (unsigned long)i.now_us, mask, fresh,
         c.recovery_group[0], c.diag.reacquiring, c.reacquire_s[0],
         c.diag.observations, c.x[3]);
}
int main(void) {
  init(false);
  puts("us,mask,fresh,group,recovery,dwell,observations,vx");
  for (int k = 0; k < 30; k++)
    update(15, 1);
  assert(c.reacquire_s[0] == 0);
  c.x[3] = .3f;
  for (int k = 0; k < 7; k++) {
    update(15, 1);
    assert(!c.diag.reacquiring);
  }
  update(7, 1);
  assert(c.recovery_group[0] == 7 && c.reacquire_s[0] < .003f);
  update(7, 0);
  assert(c.reacquire_s[0] < .003f && !c.diag.observations);
  update(0, 1);
  assert(c.reacquire_s[0] == 0);
  for (int k = 0; k < 7; k++) {
    update(15, 1);
    assert(!c.diag.reacquiring);
  }
  for (int k = 0; k < 30; k++)
    update(15, 1);
  assert(fabsf(c.x[3]) < .01f && c.diag.observations == 4 &&
         !c.diag.reacquiring);
  return 0;
}
