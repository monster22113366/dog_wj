#pragma once
#include "bridge.hpp"
#include <fstream>
#include <iomanip>
#include <vector>
#ifdef PRODUCTION
#include "controller.hpp"
#endif
struct Log {
#ifdef PRODUCTION
  Controller *controller = nullptr;
#endif
  std::ofstream file;
  bool header = true;
  std::ofstream contact_file;
  void put(std::string name, double x) {
    if (header)
      file << "," << name;
    else
      file << "," << x;
  }
  Log(std::string path)
      : file(path),
        contact_file(path.substr(0, path.rfind('/') + 1) + "contacts_" +
                     path.substr(path.rfind('/') + 1)) {
    file.exceptions(std::ios::badbit | std::ios::failbit);
    file << std::setprecision(16);
    contact_file << std::setprecision(16)
                 << "tick,now_us,leg,contact_index,px_W,py_W,pz_W,vx_W,vy_W,vz_"
                    "W,fx_W,fy_W,fz_W\n";
  }
  void row(Plant &p, const Input &i, const Axes &r, const Axes &s,
           double sample, double compute, double physics, double wall,
           double speed) {
    auto d = p.d;
    auto m = p.m;
    if (header)
      file << "tick";
    else
      file << i.now / 2000;
    put("schema", 3);
    put("platform_reason", i.platform_reason);
    put("t", i.now * 1e-6);
    put("mode", i.cmd.mode);
    put("stop", i.cmd.stop);
    put("epoch", i.cmd.epoch);
    put("permit", i.permit);
    put("vx_ref", i.cmd.vx);
    put("height_ref", i.cmd.height);
    put("yaw_ref", i.cmd.yaw);
    put("imu_published_us", i.imu.published_us);
    put("imu_control_consume_us", i.now);
    put("imu_us", i.imu.us);
    put("imu_ok", i.imu.valid);
    put("motor_us", i.motor.us);
    put("motor_ok", i.motor.valid);
    put("eskf_ok", i.filter.valid);
    put("nis", i.filter.nis);
    put("innovation", i.filter.innovation);
    put("update", i.filter.update);
    put("eskf_correction_us", i.correction_us);
    bool corrected = i.correction_us >= 0 && i.imu.valid &&
                     i.correction_us == i.imu.us && i.correction_us <= i.now;
    put("eskf_attempt", corrected);
    put("eskf_r_scale", i.filter.r_scale);
    put("eskf_innovation_valid", corrected && i.filter.accel_norm >= 1e-4f &&
                                     std::isfinite(i.filter.accel_norm));
    put("eskf_nis_valid", corrected &&
        (i.filter.update == ESKF_ACCEPTED ||
         (i.filter.update == ESKF_REJECTED && i.filter.nis > 0)));
    for (int j = 0; j < 6; j++)
      put("P" + std::to_string(j), i.filter.P[j][j]);
    for (int j = 0; j < 4; j++) {
      auto suffix = std::to_string(j);
      put("quat" + suffix, d->qpos[p.freeq + 3 + j]);
      put("est" + suffix, i.filter.q[j]);
    }
    for (int j = 0; j < 3; j++) {
      std::string x(1, "xyz"[j]);
      put("pos_" + x, d->qpos[p.freeq + j]);
      put("vel_" + x, d->qvel[p.freev + j]);
      put("omega_" + x, d->qvel[p.freev + 3 + j]);
      put("gyro_" + x, i.imu.gyro[j]);
      put("acc_" + x, i.imu.acc[j]);
      put("bias_" + x, i.filter.bias[j]);
      put("push_" + x, d->xfrc_applied[6 * p.base + j]);
    }
    for (int l = 0; l < 4; l++) {
      auto prefix = legs[l] + "_";
      auto angle = [&](int n) { return d->qpos[p.q[l][n]]; };
      put(prefix + "branch", angle(3) - angle(2) + angle(1));
      put(prefix + "rod_error", angle(4) + angle(2) - angle(1));
      for (int j = 0; j < 5; j++) {
        auto a = 3 * l + j;
        auto key = prefix + joints[j] + "_";
        put(key + "true", d->qpos[p.q[l][j]]);
        if (j >= 3)
          continue;
        put(key + "vtrue", d->qvel[p.v[a]]);
        put(key + "q", i.motor.q[a]);
        put(key + "dq", i.motor.dq[a]);
        put(key + "request", r[a]);
        put(key + "sent", s[a]);
        put(key + "prev", i.previous[a]);
        put(key + "fb", i.motor.feedback[a]);
      }
      std::vector<mjtNum> jac(3 * m->nv);
      mj_jacSite(m, d, jac.data(), nullptr, p.tip[l]);
      mjtNum velocity[3];
      mju_mulMatVec(velocity, jac.data(), d->qvel, 3, m->nv);
      for (int j = 0; j < 3; j++)
        put(prefix + "fk_true_velocity_W_" + std::string(1, "xyz"[j]),
            velocity[j]);
      double impulse[3] = {};
      for (int e = 0; e < d->nefc; e++)
        if (d->efc_type[e] == mjCNSTR_EQUALITY && d->efc_id[e] == l) {
          // connect contributes three Cartesian rows in equality order.
          int component = 0;
          for (int k = e - 1; k >= 0 && d->efc_type[k] == mjCNSTR_EQUALITY &&
                              d->efc_id[k] == l;
               k--)
            component++;
          if (component < 3)
            impulse[component] = d->efc_force[e] * m->opt.timestep;
        }
      for (int j = 0; j < 3; j++)
        put(prefix + "constraint_impulse_" + std::string(1, "xyz"[j]),
            impulse[j]);
      double force[3] = {}, slip = 0;
      int count = 0;
      for (int k = 0; k < d->ncon; k++) {
        auto &c = d->contact[k];
        int sign = (c.geom[0] == p.floor && c.geom[1] == p.pad[l])   ? 1
                   : (c.geom[1] == p.floor && c.geom[0] == p.pad[l]) ? -1
                                                                     : 0;
        if (!sign || c.efc_address < 0)
          continue;
        double local[6], world[3], vel[6];
        mj_contactForce(m, d, k, local);
        mju_mulMatTVec3(world, c.frame, local);
        mju_addToScl3(force, world, sign);
        int b = m->geom_bodyid[p.pad[l]];
        mju_transformSpatial(vel, d->cvel + 6 * b, 0, c.pos,
                             d->subtree_com + 3 * m->body_rootid[b], nullptr);
        if (!header) {
          contact_file << i.now / 2000 << "," << i.now << "," << legs[l] << ","
                       << k;
          for (int j = 0; j < 3; j++)
            contact_file << "," << c.pos[j];
          for (int j = 3; j < 6; j++)
            contact_file << "," << vel[j];
          for (int j = 0; j < 3; j++)
            contact_file << "," << sign * world[j];
          contact_file << "\n";
        }
        slip = std::max(slip, std::hypot(vel[3], vel[4]));
        count++;
      }
      auto a = lookup(m, mjOBJ_SITE, legs[l] + "_rod_E"),
           b = lookup(m, mjOBJ_SITE, legs[l] + "_shank_E");
      double residual[3];
      mju_sub3(residual, d->site_xpos + 3 * a, d->site_xpos + 3 * b);
      put(prefix + "closure_norm", mju_norm3(residual));
      for (int j = 0; j < 3; j++)
        put(prefix + "closure_" + std::string(1, "xyz"[j]), residual[j]);
      double mu = NAN, tc = NAN;
      for (int j = 0; j < d->ncon; j++) {
        auto &c = d->contact[j];
        if ((c.geom[0] == p.floor && c.geom[1] == p.pad[l]) ||
            (c.geom[1] == p.floor && c.geom[0] == p.pad[l])) {
          mu = c.friction[0];
          tc = c.solref[0];
        }
      }
      put(prefix + "contact_mu", mu);
      put(prefix + "contact_time", tc);
      put(prefix + "contact", count > 0);
      put(prefix + "slip", slip);
      for (int j = 0; j < 3; j++) {
        auto x = std::string(1, "xyz"[j]);
        put(prefix + "foot_" + x, d->site_xpos[3 * p.tip[l] + j]);
        put(prefix + "grf_" + x, force[j]);
      }
    }
    double err = 0;
    for (int k = 0; k < d->nefc; k++)
      if (d->efc_type[k] == mjCNSTR_EQUALITY)
        err = std::max(err, std::abs(d->efc_pos[k]));
    put("residual", err);
    put("contacts", d->ncon);
    put("sample_us", sample);
    put("control_us", compute);
#ifdef PRODUCTION
#include "diagnostics.inc"
#endif
    put("solver_iterations", d->solver_niter[0]);
    put("physics_us", physics);
    put("wall_s", wall);
    put("speed", speed);
    put("dt", m->opt.timestep);
    put("control_dt", .002);
    file << "\n";
    if (header) {
      header = false;
      row(p, i, r, s, sample, compute, physics, wall, speed);
    }
  }
};
