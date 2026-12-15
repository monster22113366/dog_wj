#pragma once
#include <array>
#include <cstdint>
extern "C" {
#include "eskf.h"
}
using Axes = std::array<double, 12>;
using Time = int64_t;
struct Sample {
  Time us = -1;
  bool valid = false;
};
struct Imu : Sample {
  Time published_us = -1;
  float gyro[3]{}, acc[3]{};
};
struct Motor : Sample {
  Axes q{}, dq{}, feedback{};
};
struct Command {
  int mode = 0;
  double vx = 0, height = .4, yaw = 0;
  bool stop = false;
  int epoch = 1;
};
struct Input {
  unsigned platform_reason = 0;
  Time now = 0;
  Command cmd;
  bool permit = false;
  Imu imu;
  Motor motor;
  Axes previous{};
  eskf_t filter{};
  // Identity of the last attempted accelerometer correction, for logging only.
  Time correction_us = -1;
};
Axes fixture(const Input &, int axis, double torque, Time pulse);
