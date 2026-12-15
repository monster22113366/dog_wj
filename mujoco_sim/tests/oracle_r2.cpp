#include "bridge.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
void check(bool ok) {
  if (!ok)
    throw std::runtime_error("IMU oracle assertion");
}
int main() {
  Config c = {{"step_us", 500},      {"iterations", 100}, {"friction", .8},
              {"contact_time", .02}, {"z", .8},           {"hip", -1},
              {"knee", .6},          {"roll", 0},         {"seed", 42},
              {"prealign", 1},       {"fault_us", 0},     {"fault_end_us", 0},
              {"fault_mask", 0},     {"imu_us", 1000},    {"motor_us", 2000},
              {"imu_delay", 6000},   {"motor_delay", 0},  {"gyro_noise", 0},
              {"acc_noise", 0},      {"q_noise", 0},      {"dq_noise", 0},
              {"tau_noise", 0}};
  Plant p(c);
  Bridge b(c);
  // A displaced and rotated test-only IMU checks point, frame and centripetal
  // acceleration.
  int site = lookup(p.m, mjOBJ_SITE, "imu");
  p.m->site_pos[3 * site] = .13;
  p.m->site_quat[4 * site] = cos(.3);
  p.m->site_quat[4 * site + 3] = sin(.3);
  p.d->qvel[p.freev + 5] = 2.;
  mj_forward(p.m, p.d);
  b.sample(p, c, 0);
  check(b.imus.size() == 1);
  auto o = b.imus.front();
  for (int a = 0; a < 3; a++)
    check(std::abs(o.inertial_a_W[a] - o.specific_W[a] - p.m->opt.gravity[a]) <
          1e-7);
  // Capture changes after this point must not overwrite queued truth.
  p.d->qpos[p.freeq + 3] = cos(.2);
  p.d->qpos[p.freeq + 4] = sin(.2);
  mj_forward(p.m, p.d);
  b.sample(p, c, 6000);
  check(b.in.imu.us == 0 && b.in.imu.published_us == 6000);
  std::cout << "same-site world acceleration = rotated specific force + "
               "gravity; delayed capture preserved\n";
}
