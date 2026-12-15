auto &o = controller->out;
auto &g = controller->diag;
put("reason", o.reason);
put("health", o.health);
put("actual_mode", o.mode);
put("stage", g.stage);
put("torque_valid", o.torque_valid);
put("request_stop", o.request_stop);
put("height_est", g.height);
put("accepted_vx", g.accepted_vx);
put("accepted_yaw", g.yaw_rate);
put("accepted_h", g.height_ref);
put("hz", g.cadence_hz);
put("duty", g.duty);
put("clearance", g.clearance);
put("gap", g.gap);
put("violation", g.constraint_violation);
put("qp", g.qp_status);
put("sweeps", g.sweeps);
for (int j = 0; j < 6; j++) {
  auto k = std::to_string(j);
  put("desired" + k, g.desired_wrench[j]);
  put("allocated" + k, g.allocated_wrench[j]);
  put("error" + k, g.residual_wrench[j]);
}
for (int j = 0; j < 3; j++) {
  std::string x(1, "xyz"[j]);
  put("est_pos_" + x, g.base_pos_W[j]);
  put("est_vel_" + x, g.base_vel_W[j]);
}
for (int l = 0; l < 4; l++) {
  auto k = legs[l] + "_";
  put(k + "phase", g.phase[l]);
  put(k + "weight", g.weight[l]);
  put(k + "normal", g.foot[l].normal_N);
  auto evidence = [&](std::string key, dw_evidence e) {
    put(k + key, e.value);
    put(k + key + "_confidence", e.confidence);
    put(k + key + "_ok", e.tag.valid);
    put(k + key + "_sources", e.sources);
    put(k + key + "_us", e.tag.sampled_us);
  };
  evidence("touch", g.foot[l].touch);
  evidence("load", g.foot[l].load);
  evidence("static", g.foot[l].stationary);
  for (int j = 0; j < 3; j++) {
    auto x = std::string(1, "xyz"[j]);
    put(k + "goal_" + x, g.foot_goal_W[l][j]);
    put(k + "force_" + x, g.force_W[l][j]);
    put(k + "fk_" + x, g.foot_B[l][j]);
  }
}

for (int n = 0; n < 6; n++)
  put("profile_" + std::to_string(n), controller->stages[n]);
for (int n = 0; n < 18; n++)
  put("kf" + std::to_string(n), controller->ctx.P[n][n]);
put("diag_tick", g.tick);
put("diag_us", g.now_us);
put("diag_epoch", g.epoch);
put("valid_stages", g.valid_stages);
put("observations", g.observations);
put("transfer", g.transfer);
put("support_ratio", g.support_ratio);
put("support_outage", g.support_outage);
put("torque_usage", g.torque_usage);
put("reacquiring", g.reacquiring);
put("recovery", g.recovery);
put("retries", g.retries);
for (int a = 0; a < 6; a++)
  put("covariance" + std::to_string(a), g.covariance[a]);
for (int a = 0; a < 3; a++)
  put("kf_innovation" + std::to_string(a), g.innovation[a]);
for (int l = 0; l < 4; l++) {
  auto k = legs[l] + "_";
  put(k + "ik_status", g.ik_status[l]);
  put(k + "ik_residual", g.ik_residual[l]);
  put(k + "ik_velocity_status", g.ik_velocity_status[l]);
  put(k + "ik_velocity_residual", g.ik_velocity_residual[l]);
  for (int a = 0; a < 3; a++)
    put(k + "estimated_foot_" + std::string(1, "xyz"[a]), g.foot_W[l][a]);
}
double arrival = 0, speed_error = 0;
for (int a = 0; a < 12; a++) {
  arrival = std::max(
      arrival, std::abs(i.motor.q[a] - controller->params.robot.stand[a % 3]));
  speed_error = std::max(speed_error, std::abs(i.motor.dq[a]));
}
put("arrival_error_observed", arrival);
put("arrival_speed_observed", speed_error);
put("core_imu_window", controller->params.control.imu_us);
put("core_motor_window", controller->params.control.joint_us);
put("diag_revision", DW_DIAG_REV);
put("domain_revision", DW_DOMAIN_REV);
put("rise_error", g.rise_error);
put("rise_load_error", g.rise_load_error);
put("rise_speed", g.rise_speed);
put("rise_height_error", g.rise_height_error);
put("guard_distance", g.guard_distance);
put("guard_arm", g.guard_arm);
put("guard_reason", g.guard_reason);
put("explore_candidate", g.explore_candidate);
put("explore_verified", g.explore_verified);
put("explore_mode", g.explore_mode);
put("explore_evidence", g.explore_evidence);
bool identity =
    (g.tick == o.tick && g.epoch == o.epoch && g.now_us == uint64_t(i.now));
put("rise_diag_valid",
    identity && (g.valid_stages & 16) && g.stage == DW_RISE &&
        controller->ctx.end_s > 0);
bool all_stance = true;
for (auto phase : g.phase)
  all_stance &= phase == DW_STANCE;
put("guard_diag_valid", identity && (g.valid_stages & 32) &&
                            g.stage == DW_WALK && all_stance &&
                            controller->prior_all_stance);
put("joint_ref_valid", identity &&bool(g.valid_stages & 64));
for (int a = 0; a < 12; a++) {
  auto k = legs[a / 3] + "_" + joints[a % 3];
  put(k + "_ref", g.joint_ref[a]);
  put(k + "_speed_ref", g.joint_speed_ref[a]);
}
for (int l = 0; l < 4; l++)
  for (int a = 0; a < 3; a++) {
    auto k = legs[l] + "_";
    auto x = std::string(1, "xyz"[a]);
    put(k + "kinematic_relative_W_" + x, controller->ctx.v[l][a]);
    put(k + "static_velocity_used_W_" + x,
        controller->ctx.v[l][a] + controller->contact_base_velocity[a]);
    put(k + "contact_base_velocity_W_" + x,
        controller->contact_base_velocity[a]);
  }

put("diag_reason", g.reason);
put("guard_geometry_valid",
    identity && (g.valid_stages & 32) && g.stage == DW_WALK && all_stance &&
        controller->prior_all_stance && !(g.guard_reason & 32));
for (int l = 0; l < 4; l++)
  for (int a = 0; a < 3; a++)
    put(legs[l] + "_goal_velocity_W_" + std::string(1, "xyz"[a]),
        g.foot_speed_W[l][a]);

// DW_DIAG_REV 3. A cleared valid tag and RATE_UNCERTAIN are independent
// of the confidence value. The latest FK, contact and KF stages can differ.
static_assert(DW_DIAG_REV == 3 && DW_RATE_UNCERTAIN == 8);
const auto &context = controller->ctx;
bool contact_done = identity && (g.valid_stages & 4);
bool kf_done = identity && (g.valid_stages & 8);
int last_observation = -1;
for (int l = 0; l < 4; ++l) {
  const auto key = legs[l] + "_";
  const auto &st = g.foot[l].stationary;
  put(key + "rate_uncertain", contact_done ?
      double((st.sources & DW_RATE_UNCERTAIN) != 0) : NAN);
  put(key + "recovery_candidate", contact_done ?
      double((g.reacquiring >> l) & 1u) : NAN);
  put(key + "anchor_us", kf_done && context.anchor_stamp[l] ?
      double(context.anchor_stamp[l]) : NAN);
  bool consumed = kf_done && context.observed[l] > controller->prior_observed[l];
  if (consumed)
    last_observation = l;
  put(key + "kf_consumed", kf_done ? double(consumed) : NAN);
  put(key + "kf_observed_us", consumed ? double(context.observed[l]) : NAN);
  for (int j = 0; j < 3; ++j) {
    int a = 3 * l + j;
    auto prefix = key + joints[j] + "_";
    auto stamp = context.joint_stamp[a];
    bool current = contact_done && i.motor.valid && i.motor.us >= 0 &&
                   stamp == uint64_t(i.motor.us) && stamp <= uint64_t(i.now) &&
                   uint64_t(i.now) - stamp <= controller->params.control.joint_us;
    put(prefix + "rate_from_us", current && controller->rate_from[a] ?
        double(controller->rate_from[a]) : NAN);
    put(prefix + "joint_stamp_us", current ? double(stamp) : NAN);
    put(prefix + "previous_q", current && stamp ? context.previous_q[a] : NAN);
    put(prefix + "rate_error", current && controller->rate_from[a] ?
        context.rate_error[a] : NAN);
  }
}
put("kf_innovation_leg", last_observation >= 0 ? double(last_observation) : NAN);
put("kf_innovation_us", last_observation >= 0 ?
    double(context.observed[last_observation]) : NAN);

bool rising = identity && (g.valid_stages & 32) && g.stage == DW_RISE;
put("rise_beta", rising ? g.transfer : NAN);
put("rise_rate", rising && context.end_s > 0 ? g.rise_speed : NAN);
put("rise_bal", rising && context.end_s > 0 ? g.rise_load_error : NAN);
put("coverage", identity && (g.valid_stages & 64) ? g.support_ratio : NAN);
put("rise_u", rising ? std::min(1.f,(context.elapsed-context.phase_delay)/controller->params.control.rise_s) : NAN);
put("rise_udot", rising ? (context.end_s>0 ? 0.f : context.phase_rate/controller->params.control.rise_s) : NAN);
put("rise_lost_s", rising ? context.lost_s : NAN);
put("rise_loaded_s", rising ? context.loaded_s : NAN);
put("rise_acquired", rising ? double(context.acquired) : NAN);
bool lowering = identity && (g.valid_stages & 32) && g.stage == DW_LOWER;
put("park_ready_s", lowering ? context.ready : NAN);
put("release_s", lowering ? context.release_s : NAN);
put("passive_s", lowering ? context.passive_s : NAN);
put("compression_m", identity && (g.valid_stages & 8) ? context.compliance : NAN);
for(int a=0;a<12;a++)
  put("pd_pre_fade_" + std::to_string(a),identity && (g.valid_stages & 64) ? context.pd_part[a] : NAN);
