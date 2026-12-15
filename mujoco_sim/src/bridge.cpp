#include "bridge.hpp"
#include <algorithm>
#include <stdexcept>
#include <vector>
int lookup(const mjModel *m, mjtObj type, const std::string &name) {
  int id = mj_name2id(m, type, name.c_str());
  if (id < 0)
    throw std::runtime_error("missing " + name);
  return id;
}
Plant::Plant(Config &c) {
  char error[2048] = {};
  m = mj_loadXML("models/flat.xml", nullptr, error, sizeof error);
  if (!m)
    throw std::runtime_error(error);
  if (m->nu != 12 || m->neq != 4 || m->nv != 26)
    throw std::runtime_error("unexpected topology");
  m->opt.timestep = c.at("step_us") * 1e-6;
  m->opt.iterations = c.at("iterations");
  if (c.count("eq_time"))
    for (int e = 0; e < m->neq; e++) {
      m->eq_solref[2 * e] = c.at("eq_time");
      m->eq_solimp[mjNIMP * e] = c.at("eq_imp");
    }
  if (c.count("tolerance"))
    m->opt.tolerance = c.at("tolerance");
  if (c.count("integrator"))
    m->opt.integrator = int(c.at("integrator"));
  floor = lookup(m, mjOBJ_GEOM, "floor");
  m->geom_friction[3 * floor] = c.at("friction");
  m->geom_solref[2 * floor] = c.at("contact_time");
  // Higher environment priority selects exact ground-pair parameters. Same-leg
  // and other self-contact properties are unchanged.
  m->geom_priority[floor] = 100;
  base = lookup(m, mjOBJ_BODY, "base_link");
  int root = lookup(m, mjOBJ_JOINT, "floating_base");
  freeq = m->jnt_qposadr[root];
  freev = m->jnt_dofadr[root];
  gyro = m->sensor_adr[lookup(m, mjOBJ_SENSOR, "gyro")];
  acc = m->sensor_adr[lookup(m, mjOBJ_SENSOR, "accelerometer")];
  d = mj_makeData(m);
  d->qpos[freeq + 2] = c.at("z");
  double h = c.at("hip"), k = c.at("knee");
  double pose[] = {c.at("roll"), h, k, k - h, h - k};
  for (int l = 0; l < 4; l++) {
    auto prefix = legs[l] + "_";
    tip[l] = lookup(m, mjOBJ_SITE, prefix + "tip");
    pad[l] = lookup(m, mjOBJ_GEOM, prefix + "foot_collision_0");
    for (int i = 0; i < 5; i++) {
      auto name = prefix + joints[i];
      int j = lookup(m, mjOBJ_JOINT, name);
      if (pose[i] < m->jnt_range[2 * j] || pose[i] > m->jnt_range[2 * j + 1])
        throw std::runtime_error("initial range " + name);
      q[l][i] = m->jnt_qposadr[j];
      d->qpos[q[l][i]] = pose[i];
      if (i >= 3)
        continue;
      int a = 3 * l + i;
      v[a] = m->jnt_dofadr[j];
      int u = act[a] = lookup(m, mjOBJ_ACTUATOR, name + "_actuator");
      if (m->actuator_trnid[2 * u] != j ||
          m->actuator_trntype[u] != mjTRN_JOINT ||
          m->actuator_gear[6 * u] != 1 ||
          m->actuator_gainprm[mjNGAIN * u] != 1 ||
          m->actuator_biastype[u] != mjBIAS_NONE ||
          m->actuator_gaintype[u] != mjGAIN_FIXED ||
          m->actuator_dyntype[u] != mjDYN_NONE || !m->actuator_ctrllimited[u])
        throw std::runtime_error("transmission " + name);
    }
  }
  mj_forward(m, d);
}
Plant::~Plant() {
  mj_deleteData(d);
  mj_deleteModel(m);
}
Axes Plant::apply(const Axes &request, bool permit) {
  Axes sent{};
  for (int a = 0; a < 12; a++) {
    int u = act[a];
    auto range = m->actuator_ctrlrange + 2 * u;
    if (!std::isfinite(request[a]))
      throw std::runtime_error("invalid torque");
    d->ctrl[u] = sent[a] =
        permit ? std::clamp(request[a], range[0], range[1]) : 0;
  }
  return sent;
}
Bridge::Bridge(Config &c) : rng(c.at("seed")) {
  eskf_reset(&in.filter, eskf_default);
  // Synthetic stationary bench pre-roll, independent of plant pose.
  float acc[] = {0, 0, ESKF_G}, bias[3] = {};
  if (c.at("prealign"))
    eskf_start(&in.filter, acc, bias);
}
void Bridge::sample(const Plant &p, Config &c, Time t) {
  auto d = p.d;
  bool drop =
      c.count("drop_mask") && t >= c.at("drop_us") && t < c.at("drop_end_us");
  bool fault = t >= c.at("fault_us") && t < c.at("fault_end_us");
  if (t % Time(c.at("imu_us")) == 0 &&
      !(drop && (int(c.at("drop_mask")) & 1))) {
    ImuOracle captured;
    auto &s = captured.data;
    s.us = t;
    s.valid = !(fault && int(c.at("fault_mask")) & 1);
    for (int i = 0; i < 3; i++) {
      s.gyro[i] = d->sensordata[p.gyro + i] + normal(rng) * c.at("gyro_noise");
      s.acc[i] = d->sensordata[p.acc + i] + normal(rng) * c.at("acc_noise");
    }
    int site = lookup(p.m, mjOBJ_SITE, "imu"), body = p.m->site_bodyid[site];
    std::copy_n(d->xquat + 4 * p.base, 4, captured.q_WB.begin());
    mju_mat2Quat(captured.q_WS.data(), d->site_xmat + 9 * site);
    std::copy_n(d->site_xpos + 3 * site, 3, captured.pos_W.begin());
    std::copy_n(p.m->opt.gravity, 3, captured.gravity_W.begin());
    std::copy_n(d->sensordata + p.acc, 3, captured.specific_S.begin());
    std::copy_n(d->sensordata + p.gyro, 3, captured.gyro_S.begin());
    mju_mulMatVec3(captured.specific_W.data(), d->site_xmat + 9 * site,
                   captured.specific_S.data());
    std::vector<mjtNum> J(3 * p.m->nv), D(3 * p.m->nv);
    mj_jacSite(p.m, d, J.data(), nullptr, site);
    mj_jacDot(p.m, d, D.data(), nullptr, d->site_xpos + 3 * site, body);
    for (int a = 0; a < 3; a++)
      for (int v = 0; v < p.m->nv; v++) {
        captured.velocity_W[a] += J[a * p.m->nv + v] * d->qvel[v];
        captured.inertial_a_W[a] +=
            J[a * p.m->nv + v] * d->qacc[v] + D[a * p.m->nv + v] * d->qvel[v];
      }
    imus.push_back(captured);
  }
  if (t % Time(c.at("motor_us")) == 0 &&
      !(drop && (int(c.at("drop_mask")) & 2))) {
    Motor s;
    s.us = t;
    s.valid = !(fault && int(c.at("fault_mask")) & 2);
    for (int i = 0; i < 12; i++) {
      s.q[i] = d->qpos[p.q[i / 3][i % 3]] + normal(rng) * c.at("q_noise");
      s.dq[i] = d->qvel[p.v[i]] + normal(rng) * c.at("dq_noise");
      s.feedback[i] =
          d->qfrc_actuator[p.v[i]] + normal(rng) * c.at("tau_noise");
    }
    motors.push_back(s);
  }
  while (!motors.empty() && motors.front().us + c.at("motor_delay") <= t) {
    in.motor = motors.front();
    motors.pop_front();
  }
  while (!imus.empty() && imus.front().data.us + c.at("imu_delay") <= t) {
    auto captured = imus.front();
    imus.pop_front();
    auto &s = captured.data;
    s.published_us = t;
    in.imu = s;
    auto &f = in.filter;
    std::array<double, 4> prior, prediction;
    prediction.fill(NAN);
    std::copy_n(f.q, 4, prior.begin());
    bool consumed = false;
    if (s.valid) {
      float bias[3] = {};
      if (!f.valid)
        eskf_start(&f, s.acc, bias);
      else if (predicted >= 0) {
        if (eskf_predict(&f, s.gyro, (s.us - predicted) * 1e-6f)) {
          std::copy_n(f.q, 4, prediction.begin());
          eskf_accel(&f, s.acc);
          in.correction_us = s.us;
        } else
          f.valid = false;
      }
      consumed = true;
      predicted = s.us;
    }
    write_trace(captured, t, prior, prediction, consumed);
  }
  in.now = t;
}

void Bridge::write_trace(const ImuOracle &o, Time t,
                         const std::array<double, 4> &prior,
                         const std::array<double, 4> &prediction, bool consumed,
                         bool header_only) {
  if (!trace.is_open())
    return;
  // Header and rows are generated from one schema, including invalid packets.
  static const char *axes = "xyz";
  std::vector<std::string> names = {"schema",          "capture_us",
                                    "sampled_us",      "published_us",
                                    "eskf_consume_us", "valid"};
  std::vector<double> row = {
      3.,        double(o.data.us),          double(o.data.us),
      double(t), consumed ? double(t) : NAN, double(o.data.valid)};
  auto add = [&](const std::string &prefix, const auto &values,
                 const std::string &suffix) {
    for (size_t j = 0; j < values.size(); j++) {
      names.push_back(prefix + suffix[j]);
      row.push_back(values[j]);
    }
  };
  auto floats = [](const float *v) {
    return std::array<double, 3>{v[0], v[1], v[2]};
  };
  add("gyro_S_", floats(o.data.gyro), axes);
  add("specific_S_", floats(o.data.acc), axes);
  add("prior_", prior, "wxyz");
  add("predict_", prediction, "wxyz");
  std::array<double, 4> post;
  post.fill(NAN);
  if (consumed)
    std::copy_n(in.filter.q, 4, post.begin());
  add("post_", post, "wxyz");
  names.push_back("update");
  row.push_back(consumed ? in.filter.update : NAN);
  add("capture_q_WB_", o.q_WB, "wxyz");
  add("capture_q_WS_", o.q_WS, "wxyz");
  add("capture_pos_W_", o.pos_W, axes);
  add("capture_velocity_W_", o.velocity_W, axes);
  add("capture_inertial_a_W_", o.inertial_a_W, axes);
  add("capture_specific_W_", o.specific_W, axes);
  add("capture_specific_S_ideal_", o.specific_S, axes);
  add("capture_gyro_S_ideal_", o.gyro_S, axes);
  add("gravity_W_", o.gravity_W, axes);
  if (trace.tellp() == 0) {
    for (size_t j = 0; j < names.size(); j++)
      trace << (j ? "," : "") << names[j];
    trace << "\n";
  }
  if (header_only)
    return;
  for (size_t j = 0; j < row.size(); j++)
    trace << (j ? "," : "") << row[j];
  trace << "\n";
}

void Bridge::initialize_trace(const std::string &path) {
  trace.open(path);
  trace.exceptions(std::ios::badbit | std::ios::failbit);
  trace.precision(16);
  std::array<double, 4> missing;
  missing.fill(NAN);
  // Use exactly the row writer's schema, but emit no sample.
  write_trace(ImuOracle{}, 0, missing, missing, false, true);
  trace.flush();
}
