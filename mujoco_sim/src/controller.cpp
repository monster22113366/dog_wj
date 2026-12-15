#include "controller.hpp"
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <stdexcept>
namespace {
using Clock = std::chrono::steady_clock;
thread_local Clock::time_point last;
thread_local double *durations;
void profile(unsigned n) {
  auto now = Clock::now();
  if (n >= 1 && n <= 6)
    durations[n - 1] +=
        std::chrono::duration<double, std::micro>(now - last).count();
  last = now;
}
} // namespace
Controller::Controller(double mu, double cadence, double limit,
                       const std::string &dir) {
  auto &c = params.control;
  if (mu > 0)
    c.mu = mu;
  if (cadence > 0)
    c.cadence = cadence;
  if (limit > 0)
    for (float &x : c.tau_limit)
      x = std::min(x, float(limit));
  std::ofstream f(dir + "core_params.txt");
  f.exceptions(std::ios::failbit | std::ios::badbit);
  f << std::setprecision(10);
  std::ofstream raw(dir + "core_params.bin", std::ios::binary);
  raw.write(reinterpret_cast<const char *>(&params), sizeof(params));
  auto &r = params.robot;
  auto value = [&](const char *name, auto x) { f << name << " " << x << "\n"; };
  auto array = [&](const char *name, auto &xs) {
    f << name;
    for (auto x : xs)
      f << " " << x;
    f << "\n";
  };
  value("mass", r.mass);
  value("thigh", r.thigh);
  value("shank_x", r.shank_x);
  value("shank_z", r.shank_z);
  value("lateral", r.lateral);
  value("pad", r.pad);
  value("peak", r.peak);
  value("mu", c.mu);
  value("height_min", c.height_min);
  value("height_max", c.height_max);
  value("max_speed", c.max_speed);
  value("max_yaw", c.max_yaw);
  value("rise_s", c.rise_s);
  value("lower_s", c.lower_s);
  value("kp", c.kp);
  value("kd", c.kd);
  value("damping", c.damping);
  value("cadence", c.cadence);
  value("duty", c.duty);
  value("clearance", c.clearance);
  value("load_s", c.load_s);
  value("lambda", c.lambda);
  value("accel_noise", c.accel_noise);
  value("foot_noise", c.foot_noise);
  value("position_noise", c.position_noise);
  value("velocity_noise", c.velocity_noise);
  value("slip_speed", c.slip_speed);
  value("coast_s", c.coast_s);
  value("imu_us", c.imu_us);
  value("joint_us", c.joint_us);
  value("command_us", c.command_us);
  array("com_B", r.com_B);
  array("inertia", r.inertia);
  array("imu_B", r.imu_B);
  array("q_min", r.q_min);
  array("q_max", r.q_max);
  array("stand", r.stand);
  array("fold", r.fold);
  array("tau_limit", c.tau_limit);
  array("position_gain", c.position_gain);
  array("velocity_gain", c.velocity_gain);
  array("angle_gain", c.angle_gain);
  array("rate_gain", c.rate_gain);
  for (auto &xyz : r.mount)
    array("mount", xyz);

  if (!ctrl_init(&ctx, &params))
    throw std::runtime_error("ctrl_init");
}
Axes Controller::step(const Input &i) {
  dw_input x{};
  x.tick = i.now / 2000;
  x.now_us = i.now;
  x.epoch = i.cmd.epoch;
  x.dt_us = 2000;
  x.permitted = i.permit;
  x.command = {{x.now_us, true},    dw_mode(i.cmd.mode), float(i.cmd.vx),
               float(i.cmd.height), float(i.cmd.yaw),    i.cmd.stop};
  auto tag = [](Sample s) {
    return dw_tag{uint64_t(std::max<Time>(0, s.us)), s.valid};
  };
  x.gyro = x.accel = tag(i.imu);
  x.attitude = x.gyro;
  x.attitude.valid &= i.filter.valid;
  std::copy_n(i.filter.q, 4, x.q_WB);
  for (int j = 0; j < 3; j++) {
    x.omega_B[j] = i.imu.gyro[j] - i.filter.bias[j];
    x.specific_force_B[j] = i.imu.acc[j];
  }
  x.submitted = {x.tick ? x.now_us - 2000 : 0, x.tick > 0};
  x.submitted_epoch = previous_epoch;
  for (int a = 0; a < 12; a++) {
    x.joint[a] = x.feedback[a] = tag(i.motor);
    x.q[a] = i.motor.q[a];
    x.dq[a] = i.motor.dq[a];
    x.tau_feedback[a] = i.motor.feedback[a];
    x.tau_submitted[a] = i.previous[a];
  }
  std::fill_n(stages, 6, 0.);
  durations = stages;
  ctx.profile = profile;
  last = Clock::now();
  prior_all_stance = true;
  for (auto p : ctx.diag.phase)
    prior_all_stance &= p == DW_STANCE;
  std::copy_n(ctx.x + 3, 3, contact_base_velocity);
  std::copy_n(ctx.observed, 4, prior_observed);
  uint64_t before[12];
  std::copy_n(ctx.joint_stamp, 12, before);
  ctrl_step(&ctx, &x, &out);
  for (int a = 0; a < 12; ++a) {
    auto stamp = ctx.joint_stamp[a];
    if (stamp != before[a] || !stamp || x.epoch != previous_epoch)
      rate_from[a] = before[a] && stamp > before[a] &&
                             stamp - before[a] <= params.control.joint_us &&
                             x.epoch == previous_epoch
                         ? before[a]
                         : 0;
  }
  diag = *ctrl_get_diag(&ctx);
  if (out.tick != x.tick || out.epoch != x.epoch)
    throw std::runtime_error("wrong core tick/epoch");
  previous_epoch = x.epoch;
  Axes result{};
  std::copy_n(out.tau_joint, 12, result.begin());
  return result;
}
