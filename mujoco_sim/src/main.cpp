#include "log.hpp"
#include "runtime.hpp"
#include "view.hpp"
#include <chrono>
#include <iostream>
#include <thread>
using Clock = std::chrono::steady_clock;
double elapsed(Clock::time_point start) {
  return std::chrono::duration<double, std::micro>(Clock::now() - start)
      .count();
}
struct Event {
  int mode;
  double vx, h, yaw;
  int action;
};
int main(int argc, char **argv) try {
  auto runtime = verify_mujoco_runtime();
  if (argc == 2 && std::string(argv[1]) == "--runtime-identity") {
    std::cout << runtime << "\n";
    return 0;
  }
  if (argc != 2)
    throw std::runtime_error("use tools/run.py");
  std::string dir = std::string(argv[1]) + "/";
  std::ofstream(dir + "runtime.json") << runtime << "\n";
  std::ifstream settings(dir + "settings"), script(dir + "script");
  Config c;
  std::string key;
  double value;
  while (settings >> key >> value)
    c[key] = value;
  Time step = c.at("step_us"), end = std::llround(c.at("duration") * 1e6);
  if (step <= 0 || 2000 % step || c.at("imu_us") < 1 || c.at("motor_us") < 1)
    throw std::runtime_error("invalid clocks");
  std::map<Time, Event> events;
  Time at;
  Event e;
  while (script >> at >> e.mode >> e.vx >> e.h >> e.yaw >> e.action)
    events[at] = e;
  if (mj_version() != mjVERSION_HEADER)
    throw std::runtime_error("MuJoCo ABI");
  int episode = 0;
  bool latched = false;
  int epoch = 1;
  for (;;) {
    Plant p(c);
    Bridge bridge(c);
    bridge.initialize_trace(dir + "imu" + std::to_string(episode) + ".csv");
    auto &in = bridge.in;
    View view(p, c);
    view.cmd.stop = latched;
    view.cmd.epoch = epoch;
    Log log(dir + "ticks" + std::to_string(episode++) + ".csv");
#ifdef PRODUCTION
    Controller controller(c.at("core_mu"), c.at("core_cadence"),
                          c.at("core_limit"), dir);
    log.controller = &controller;
    view.cmd.height = (dw_default_params.control.height_min +
                       dw_default_params.control.height_max) /
                      2;
#endif
    auto start = Clock::now(), frame = start, deadline = start;
    double physics = 0, sample = 0;
    std::ofstream constraint_log(dir + "constraints" +
                                 std::to_string(episode - 1) + ".csv");
    constraint_log
        << std::setprecision(16)
        << "solve_us,step_us,equality,fx,fy,fz,ix,iy,iz,solver_iterations\n";
    for (Time t = 0; t < end; t += step) {
      if (t % 2000 == 0 && view.enabled) {
        if (t == 0 || elapsed(frame) > 16000 || view.paused) {
          do {
            view.draw(p);
            frame = Clock::now();
            if (view.paused) {
              std::this_thread::sleep_for(std::chrono::milliseconds(12));
              deadline = Clock::now();
            }
          } while (view.paused && !view.once && !view.quit && !view.reset);
          view.once = false;
        }
        if (view.quit)
          return 0;
        if (view.reset)
          break;
        deadline += std::chrono::microseconds(long(2000 / view.speed));
      }
      for (int j = 0; j < 3; j++)
        p.d->xfrc_applied[6 * p.base + j] =
            (t >= c.at("push_us") && t < c.at("push_end_us"))
                ? c.at(std::string("f") + "xyz"[j])
                : 0;
      // Recompute at the integrated state with the previous command held.
      auto before = Clock::now();
      mj_forward(p.m, p.d);
      physics += elapsed(before);
      before = Clock::now();
      bridge.sample(p, c, t);
      sample += elapsed(before);
      if (t % 2000 == 0) {
        if (events.count(t)) {
          auto x = events.at(t);
          auto &cmd = view.cmd;
          cmd.mode = x.mode;
          cmd.vx = x.vx;
          cmd.height = x.h;
          cmd.yaw = x.yaw;
          emergency(cmd, x.action);
        }
        in.cmd = view.cmd;
        in.platform_reason =
            (in.cmd.stop ? 1 : 0) | (!in.imu.valid ? 2 : 0) |
            (!in.motor.valid ? 4 : 0) |
            ((t - in.imu.us > c.at("platform_imu_window")) ? 8 : 0) |
            ((t - in.motor.us > c.at("platform_motor_window")) ? 16 : 0);
        in.permit = in.platform_reason == 0;
        before = Clock::now();
        bool allow = in.permit;
#ifdef PRODUCTION
        auto request = controller.step(in);
        allow = allow && controller.out.torque_valid &&
                !controller.out.request_stop &&
                controller.out.health != DW_FAULT;
#else
        auto request =
            fixture(in, c.at("axis"), c.at("torque"), c.at("pulse_us"));
#endif
        auto cost = elapsed(before);
        auto sent = p.apply(request, allow);
        log.row(p, in, request, sent, sample, cost, physics,
                elapsed(start) * 1e-6, view.speed);
        physics = sample = 0;
        in.previous = sent;
      }
      before = Clock::now();
      mj_step(p.m, p.d);
      physics += elapsed(before);
      for (int id = 0; id < p.m->neq; id++) {
        double force[3] = {};
        int component = 0;
        for (int e = 0; e < p.d->nefc; e++)
          if (p.d->efc_type[e] == mjCNSTR_EQUALITY && p.d->efc_id[e] == id &&
              component < 3)
            force[component++] = p.d->efc_force[e];
        constraint_log << t << "," << step << ","
                       << mj_id2name(p.m, mjOBJ_EQUALITY, id);
        for (auto f : force)
          constraint_log << "," << f;
        for (auto f : force)
          constraint_log << "," << f * step * 1e-6;
        constraint_log << "," << p.d->solver_niter[0] << "\n";
      }
      for (auto &w : p.d->warning)
        if (w.number)
          throw std::runtime_error("MuJoCo warning");
      if (view.enabled && (t + step) % 2000 == 0)
        std::this_thread::sleep_until(deadline);
    }
    log.file.flush();
    if (!view.reset)
      break;
    latched = view.cmd.stop;
    epoch = view.cmd.epoch + 1;
  }
  return 0;
} catch (const std::exception &e) {
  std::cerr << e.what() << "\n";
  return 1;
}
