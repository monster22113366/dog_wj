#include "../src/internal.h"
#include <assert.h>
#include <stdio.h>
static dw_context c;
static dw_input i;
static void init(bool folded) {
  assert(ctrl_init(&c, &dw_default_params));
  i = (dw_input){.q_WB = {1}, .specific_force_B = {0, 0, 9.81f}};
  for (int l = 0; l < 4; l++)
    memcpy(i.q + 3 * l,
           folded ? dw_default_params.robot.fold
                  : dw_default_params.robot.stand,
           12);
}
static void tick(float N) {
  i.now_us += 2000;
  for (int l = 0; l < 4; l++) {
    float x[3], J[3][3], g[3], up[3] = {0, 0, 1};
    dw_fk(&dw_default_params.robot, l, i.q + 3 * l, x, J);
    dw_gravity(i.q + 3 * l, l, up, g);
    for (int k = 0; k < 3; k++) {
      int a = 3 * l + k;
      i.joint[a] = i.feedback[a] = (dw_tag){i.now_us, true};
      i.tau_feedback[a] = g[k] - J[2][k] * N;
    }
  }
  i.gyro = (dw_tag){i.now_us, true};
  estimate(&c, &i, .002f);
}
int main(void) {
  for (int folded = 0; folded < 2; folded++)
    for (int n = 0; n < 3; n++) {
      float N = n == 0 ? 0 : n == 1 ? 4 : 35;
      init(folded);
      for (int t = 0; t < 30; t++)
        tick(N);
      for (int l = 0; l < 4; l++) {
        assert(fabsf(c.diag.foot[l].normal_N - N) < 1e-4f);
        assert(c.diag.foot[l].touch.value == (N > 3));
        if (N == 4)
          assert(!c.diag.foot[l].load.value);
      }
    }
  for (int ax = 0; ax < 2; ax++)
    for (int sign = -1; sign <= 1; sign += 2) {
      init(false);
      tick(35);
      c.x[3 + ax] = sign * .3f;
      for (int t = 0; t < 100; t++)
        tick(35);
      assert(fabsf(c.x[3 + ax]) < .01f && fabsf(c.x[ax]) < .02f);
      for (int l = 0; l < 4; l++)
        assert(c.diag.foot[l].stationary.value);
    }
  puts("PASS EST weak 0/4/35 N all legs fold/stand, signed XY velocity "
       "recovery");
}
