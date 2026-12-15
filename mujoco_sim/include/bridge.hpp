#pragma once
#include "input.hpp"
#include <deque>
#include <fstream>
#include <map>
#include <mujoco/mujoco.h>
#include <random>
#include <string>
using Config = std::map<std::string, double>;
inline const std::string legs[] = {"fr", "rr", "rl", "fl"};
inline const std::string joints[] = {"roll", "hip", "knee_motor",
                                     "knee_passive", "rod_passive"};
int lookup(const mjModel *, mjtObj, const std::string &);
struct Plant {
  mjModel *m;
  mjData *d;
  int base, freeq, freev, floor, gyro, acc, act[12], q[4][5], v[12], tip[4],
      pad[4];
  Plant(Config &);
  ~Plant();
  Axes apply(const Axes &, bool);
};
struct ImuOracle {
  Imu data;
  std::array<double, 4> q_WB{}, q_WS{};
  std::array<double, 3> pos_W{}, velocity_W{}, inertial_a_W{}, specific_W{},
      specific_S{}, gyro_S{}, gravity_W{};
};
struct Bridge {
  Input in;
  std::ofstream trace;
  std::deque<Motor> motors;
  std::deque<ImuOracle> imus;
  std::mt19937 rng;
  std::normal_distribution<double> normal;
  Time predicted = -1;
  Bridge(Config &);
  void sample(const Plant &, Config &, Time);
  void initialize_trace(const std::string &path);
  void write_trace(const ImuOracle &, Time, const std::array<double, 4> &,
                   const std::array<double, 4> &, bool,
                   bool header_only = false);
};
