#define main pipeline_main
#include "pipeline.c"
#undef main
int main(void) {
  const unsigned ages[] = {0, 1999, 2000, 2001, 4000, 6000};
  for (unsigned j = 0; j < sizeof ages / sizeof *ages; j++) {
    for (unsigned l = 0; l < 12; l++) {
      init();
      sample();
      i.joint[l].sampled_us -= ages[j];
      step();
      if (ages[j] <= 2000)
        assert(o.torque_valid && c.diag.stage == DW_RISE);
      else
        assert(o.request_stop && !o.torque_valid && o.reason == DW_JOINT &&
               !c.diag.valid_stages);
    }
  }
  for (unsigned phase = 0; phase < 2; phase++) {
    stand();
    i.command.mode = phase ? DW_TROT : DW_DISABLED;
    int n = 0;
    do {
      next();
      assert(++n < 500 && o.torque_valid);
    } while (phase ? c.diag.phase[0] != DW_SWING && c.diag.phase[1] != DW_SWING
                   : c.diag.stage != DW_LOWER);
    sample();
    i.joint[1].sampled_us -= 4000;
    step();
    assert(o.reason == DW_JOINT && o.request_stop && !o.torque_valid &&
           !c.diag.valid_stages);
    next();
    assert(!o.torque_valid);
  }
  printf("PASS PD age inclusive, all axes, RISE/LOWER/swing revoke, no "
         "restart. host context=%zu diag=%zu\n",
         sizeof c, sizeof c.diag);
}
