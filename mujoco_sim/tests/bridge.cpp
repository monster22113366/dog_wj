#include "view.hpp"
#include <cmath>
#include <stdexcept>
static void check(bool condition) {
  if (!condition)
    throw std::runtime_error("bridge or keyboard assertion");
}
int main() {
  Config c = {{"step_us", 500},      {"iterations", 100}, {"friction", .8},
              {"contact_time", .02}, {"z", .4202756},     {"hip", -1},
              {"knee", .6},          {"roll", 0},         {"speed", 1},
              {"viewer", 0},         {"paused", 0}};
  Plant p(c);
  View v(p, c);
#ifdef VIEWER
  v.press(GLFW_KEY_SPACE);
  v.press(GLFW_KEY_PERIOD);
  check(v.paused && v.once);
  v.press(GLFW_KEY_2);
  v.press(GLFW_KEY_A);
  v.press(GLFW_KEY_W);
  check(v.cmd.mode == 2 && v.cmd.yaw > 0 && v.cmd.vx > 0);
  v.press(GLFW_KEY_BACKSPACE);
  v.press(GLFW_KEY_1);
  check(v.cmd.stop && v.cmd.mode == 0);
  v.press(GLFW_KEY_ENTER);
  check(!v.cmd.stop && v.cmd.mode == 0 && v.cmd.epoch == 3);
  v.press(GLFW_KEY_R);
  check(v.reset);
#endif
  Axes req{};
  req[5] = 42;
  auto sent = p.apply(req, true);
  mj_forward(p.m, p.d);
  check(sent[5] == 31.7 && p.d->qfrc_actuator[p.v[5]] == 31.7);
  p.apply(req, false);
  for (int i = 0; i < 12; i++)
    check(!p.d->ctrl[p.act[i]]);
  // Offline unit fixture: set kinematic acceleration to zero, tilt about +X.
  // No integration, no constraint or force added to any running experiment.
  auto d = p.d;
  d->qpos[p.freeq + 3] = cos(.2);
  d->qpos[p.freeq + 4] = sin(.2);
  mj_forward(p.m, d);
  mju_zero(d->qacc, p.m->nv);
  mj_rnePostConstraint(p.m, d);
  mj_sensorAcc(p.m, d);
  check(std::abs(d->sensordata[p.acc + 1] - 9.81 * sin(.4)) < 1e-8);
  check(std::abs(d->sensordata[p.acc + 2] - 9.81 * cos(.4)) < 1e-8);
  d->qvel[p.freev + 5] = 1.5;
  mj_forward(p.m, d);
  check(std::abs(d->sensordata[p.gyro + 2] - 1.5) < 1e-8);
  eskf_t f;
  eskf_reset(&f, eskf_default);
  float acc[] = {0, 0, ESKF_G}, bias[3] = {}, rate[] = {0, 0, 1};
  check(eskf_start(&f, acc, bias));
  for (int i = 0; i < 500; i++)
    check(eskf_predict(&f, rate, .002f));
  check(std::abs(f.q[3] - sin(.5)) < 1e-5);
}
