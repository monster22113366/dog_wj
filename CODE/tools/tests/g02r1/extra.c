// Run additional synthetic cases using Dot's continuous IK trajectory
// generator.
#define main audit_kf_main
#include "kf_test.c"
#undef main
int main(void) {
  puts("case,n,n_static,static_mask,load_mask,recovery_mask,observations,vx,vz,"
       "z,Pxx_vel,Pzz_pos,min_diagonal,max_asymmetry");
  scenario("single", 1, 15, .13f, 0, 0, 0, false);
  scenario("paired", 9, 15, .13f, 0, 0, 0, false);
  scenario("paired_only", 9, 9, .13f, 0, 0, 0, false);
  scenario("common", 15, 15, .13f, 0, 0, 0, false);
  scenario("reverse", 15, 15, -.13f, 0, 0, 0, false);
  scenario("common_prior_cancelled", 15, 15, .13f, -.13f, 0, 0, false);
}
