// Research-only offline reader. The input schema contains no plant truth.
#include "controller.hpp"
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <sstream>
int main(int argc, char** argv) {
  if (argc != 2) return 1;
  Controller c(0, 0, 0, std::string(argv[1]) + "/");
  std::string line;
  std::getline(std::cin, line);
  std::cout << std::setprecision(17);
  long tick = 0;
  while (std::getline(std::cin, line)) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream s(line);
    Input in{};
    auto &cmd = in.cmd;
    s >> in.now >> cmd.epoch >> cmd.mode >> cmd.vx >> cmd.height >> cmd.yaw
      >> cmd.stop >> in.permit >> in.imu.us >> in.imu.valid >> in.filter.valid
      >> in.motor.us >> in.motor.valid;
    auto read = [&](auto &a) { for (auto &x : a) s >> x; };
    read(in.filter.q); read(in.imu.gyro); read(in.filter.bias); read(in.imu.acc);
    read(in.motor.q); read(in.motor.dq); read(in.motor.feedback); read(in.previous);
    double extra;
    if (!s || in.now != tick++ * 2000 || s >> extra) return 2;
    c.step(in);
    std::cout << in.now << ',' << unsigned(c.diag.valid_stages);
    for (auto &f : c.diag.foot)
      std::cout << ',' << f.stationary.tag.valid << ',' << f.stationary.value
                << ',' << f.stationary.confidence << ',' << unsigned(f.stationary.sources);
    for (auto v : c.diag.base_vel_W) std::cout << ',' << v;
    std::cout << '\n';
  }
  return tick ? 0 : 3;
}
