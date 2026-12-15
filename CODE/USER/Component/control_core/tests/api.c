#include "dw_ctrl.h"
static dw_context c;
int main(void) {
  dw_input i = {.tick = 7, .epoch = 9, .command.estop = true};
  dw_output o;
  if (!ctrl_init(&c, &dw_default_params))
    return 1;
  ctrl_reset(&c);
  ctrl_step(&c, &i, &o);
  return !ctrl_get_diag(&c) || o.torque_valid || !o.request_stop ||
         o.tick != 7 || o.epoch != 9;
}
