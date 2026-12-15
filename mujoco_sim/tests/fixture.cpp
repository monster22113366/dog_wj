#include "input.hpp"
// -1 = all axes with alternating signs. No motion controller.
Axes fixture(const Input &in, int axis, double torque, Time pulse) {
  Axes out{};
  if (in.now < pulse) {
    if (axis < 0)
      for (int i = 0; i < 12; i++)
        out[i] = i % 2 ? -torque : torque;
    else
      out.at(axis) = torque;
  }
  return out;
}
