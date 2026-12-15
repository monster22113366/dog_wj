#pragma once
#include "dw_ctrl.h"
#include "input.hpp"
#include <string>
static_assert(DW_AXES == 12 && DW_NOMINAL_DT_US == 2000 && DW_ABI == 1);
struct Controller {
  bool prior_all_stance = true;
  float contact_base_velocity[3]{};
  dw_context ctx{};
  dw_output out{};
  dw_diag diag{};
  uint32_t previous_epoch = 0;
  // Diagnostic history only. Never sent into the production controller.
  uint64_t prior_observed[4]{}, rate_from[12]{};
  dw_params params = dw_default_params;
  double stages[6]{};
  Controller(double mu, double cadence, double limit, const std::string &dir);
  Axes step(const Input &);
};
