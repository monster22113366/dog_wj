#pragma once
#include "bridge.hpp"
#include <algorithm>
#include <stdexcept>
#ifdef VIEWER
#include <GLFW/glfw3.h>
#endif
inline void emergency(Command &c, int action) {
  if (action == 1 && !c.stop) {
    c.stop = true;
    c.epoch++;
  }
  if (action == 2 && c.stop) {
    c.stop = false;
    c.epoch++;
    c.mode = 0;
    c.vx = c.yaw = 0;
  }
  if (c.stop)
    c.mode = 0;
}
struct View {
  bool enabled, paused, once = false, reset = false, quit = false;
  double speed;
  Command cmd;
#ifdef VIEWER
  GLFWwindow *w = nullptr;
  mjvScene scene{};
  mjrContext context{};
  mjvCamera cam{};
  mjvOption opt{};
  static void key(GLFWwindow *w, int k, int, int action, int) {
    if (action != GLFW_PRESS)
      return;
    static_cast<View *>(glfwGetWindowUserPointer(w))->press(k);
  }
  void press(int k) {
    auto &v = *this;
    auto &c = v.cmd;
    switch (k) {
    case GLFW_KEY_ESCAPE:
      v.quit = true;
      break;
    case GLFW_KEY_SPACE:
      v.paused = !v.paused;
      break;
    case GLFW_KEY_PERIOD:
      v.once = v.paused;
      break;
    case GLFW_KEY_R:
      v.reset = true;
      break;
    case GLFW_KEY_EQUAL:
      v.speed = std::min(8., v.speed * 2);
      break;
    case GLFW_KEY_MINUS:
      v.speed = std::max(.0625, v.speed / 2);
      break;
    case GLFW_KEY_BACKSPACE:
      emergency(c, 1);
      break;
    case GLFW_KEY_ENTER:
      emergency(c, 2);
      break;
    case GLFW_KEY_0:
    case GLFW_KEY_1:
    case GLFW_KEY_2:
      if (!c.stop)
        c.mode = k - GLFW_KEY_0;
      break;
    case GLFW_KEY_W:
      c.vx += .05;
      break;
    case GLFW_KEY_S:
      c.vx -= .05;
      break;
    case GLFW_KEY_A:
      c.yaw += .1;
      break;
    case GLFW_KEY_D:
      c.yaw -= .1;
      break;
    case GLFW_KEY_X:
      c.vx = 0;
      break;
    case GLFW_KEY_Z:
      c.yaw = 0;
      break;
    case GLFW_KEY_UP:
      c.height += .005;
      break;
    case GLFW_KEY_DOWN:
      c.height -= .005;
      break;
    case GLFW_KEY_H:
#ifdef PRODUCTION
      c.height = (dw_default_params.control.height_min +
                  dw_default_params.control.height_max) /
                 2;
#else
      c.height = .4;
#endif
      break;
    case GLFW_KEY_C:
      v.opt.geomgroup[3] ^= 1;
      break;
    case GLFW_KEY_LEFT:
      v.cam.azimuth -= 10;
      break;
    case GLFW_KEY_RIGHT:
      v.cam.azimuth += 10;
      break;
    }
  }
#endif
  View(Plant &p, Config &c)
      : enabled(c.at("viewer")), paused(c.at("paused")), speed(c.at("speed")) {
    if (!enabled)
      return;
#ifdef VIEWER
    if (!glfwInit() ||
        !(w = glfwCreateWindow(1100, 760, "dog_wj", nullptr, nullptr)))
      throw std::runtime_error("GLFW display unavailable");
    glfwMakeContextCurrent(w);
    glfwSwapInterval(0);
    glfwSetWindowUserPointer(w, this);
    glfwSetKeyCallback(w, key);
    mjv_defaultCamera(&cam);
    mjv_defaultOption(&opt);
    opt.geomgroup[3] = 0;
    opt.flags[mjVIS_CONTACTPOINT] = 1;
    cam.distance = c.at("distance");
    cam.azimuth = 125;
    cam.elevation = -22;
    mjv_defaultScene(&scene);
    mjr_defaultContext(&context);
    mjv_makeScene(p.m, &scene, 2000);
    mjr_makeContext(p.m, &context, mjFONTSCALE_150);
#else
    (void)p;
    throw std::runtime_error("built without viewer");
#endif
  }
  void draw(Plant &p) {
#ifdef VIEWER
    glfwPollEvents();
    quit |= glfwWindowShouldClose(w);
    mju_copy3(cam.lookat, p.d->xpos + 3 * p.base);
    mjv_updateScene(p.m, p.d, &opt, nullptr, &cam, mjCAT_ALL, &scene);
    mjrRect box{};
    glfwGetFramebufferSize(w, &box.width, &box.height);
    mjr_render(box, &scene, &context);
    char msg[320];
    snprintf(msg, sizeof msg,
#ifdef PRODUCTION
             "CORE  "
#else
             "FIXTURE  "
#endif
             "%.3f s  %.2fx  %s  %s\nmode %d   vx %.2f   h %.3f   yaw "
             "rate %.2f   contacts %d",
             p.d->time, speed, paused ? "PAUSE" : "RUN",
             cmd.stop ? "ESTOP" : "", cmd.mode, cmd.vx, cmd.height, cmd.yaw,
             p.d->ncon);
    mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, box, msg, nullptr, &context);
    glfwSwapBuffers(w);
#else
    (void)p;
#endif
  }
  ~View() {
#ifdef VIEWER
    if (w) {
      mjr_freeContext(&context);
      mjv_freeScene(&scene);
      glfwDestroyWindow(w);
      glfwTerminate();
    }
#endif
  }
};
