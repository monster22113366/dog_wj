#include "dw_ctrl.h"
#include <cmath>
#include <iostream>
#include <mujoco/mujoco.h>
#include <stdexcept>
void check(bool x) {
  if (!x)
    throw std::runtime_error("domain assertion");
}
int main() {
  char err[1024];
  auto *m = mj_loadXML("models/flat.xml", nullptr, err, sizeof err);
  check(m);
  auto *d = mj_makeData(m);
  const auto &p = dw_default_params.robot;
  const char *legs[] = {"fr", "rr", "rl", "fl"};
  const char *names[] = {"roll", "hip", "knee_motor", "knee_passive",
                         "rod_passive"};
  double alpha = atan2(.009576564051, -.02631139337), maxjump = 0;
  for (int l = 0; l < 4; l++) {
    float seed[3] = {0, -.62f, .35f}, sol[3];
    for (int n = 0; n < 501; n++) {
      double t = n * 2 * acos(-1) / 500;
      float q[3] = {float(.18 * sin(t)), float(-.8 + .18 * cos(t)),
                    float(.35 + .12 * sin(2 * t))};
      check(q[2] - q[1] > alpha - acos(-1) + p.branch_margin &&
            q[2] - q[1] < alpha - p.branch_margin);
      double tree[] = {q[0], q[1], q[2], q[2] - q[1], q[1] - q[2]};
      for (int j = 0; j < 5; j++) {
        std::string name = std::string(legs[l]) + "_" + names[j];
        int id = mj_name2id(m, mjOBJ_JOINT, name.c_str());
        d->qpos[m->jnt_qposadr[id]] = tree[j];
      }
      mj_forward(m, d);
      std::string site = std::string(legs[l]) + "_tip";
      int id = mj_name2id(m, mjOBJ_SITE, site.c_str());
      float target[3];
      for (int j = 0; j < 3; j++)
        target[j] = d->site_xpos[3 * id + j] - d->qpos[j];
      check(dw_ik(&p, l, target, seed, sol));
      check(dw_control_q(&p, sol));
      float pos[3], J[3][3];
      check(dw_fk(&p, l, sol, pos, J));
      double jump = 0;
      for (int j = 0; j < 3; j++) {
        check(fabs(pos[j] - target[j]) < 3e-6);
        jump += (sol[j] - seed[j]) * (sol[j] - seed[j]);
        seed[j] = sol[j];
      }
      if (n)
        maxjump = std::max(maxjump, sqrt(jump));
    }
    float impossible[3] = {2, 2, 2};
    check(!dw_ik(&p, l, impossible, seed, sol));
    for (double delta : {alpha - acos(-1) + p.branch_margin - .001,
                         alpha - p.branch_margin + .001}) {
      float q[3] = {0, -.35f, float(-.35 + delta)};
      check(!dw_control_q(&p, q));
    }
  }
  check(maxjump < .01);
  std::cout << "2004 CAD-target IK samples, four unreachable targets, branch "
               "exclusions passed; max jump "
            << maxjump << "\n";
  mj_deleteData(d);
  mj_deleteModel(m);
}
