#include "../src/internal.h"
#include "../src/scheme_a/robot.h"
#include <assert.h>
#include <stdio.h>
static void healthy(dw_context *c, dw_input *i) {
  assert(ctrl_init(c, &dw_default_params));
  *i = (dw_input){
      .dt_us = 2000,
      .q_WB = {1},
      .command = {.mode = DW_TROT, .target_vx = .3f, .target_height = .42f}};
  c->R[0][0] = c->R[1][1] = c->R[2][2] = 1;
  c->diag.stage = DW_WALK;
  c->x[2] = c->diag.height = c->diag.height_ref = .42f;
  c->diag.cadence_hz = 2;
  c->diag.duty = .57f;
  c->diag.clearance = .07f;
  c->diag.support_ratio = 1;
  c->diag.desired_wrench[2] = c->diag.allocated_wrench[2] = 126;
  for (int l = 0; l < 4; l++) {
    memcpy(i->q + l * 3, c->params->robot.stand, 12);
    dw_fk(&c->params->robot, l, i->q + l * 3, c->diag.foot_B[l], c->J[l]);
    c->diag.foot[l].load.value = c->diag.foot[l].touch.value =
        c->diag.foot[l].stationary.value = true;
    c->diag.foot[l].load.tag.valid = c->diag.foot[l].touch.tag.valid =
        c->diag.foot[l].stationary.tag.valid = true;
    c->diag.foot[l].normal_N = 32;
    c->diag.force_W[l][2] = 31.5f;
    c->diag.weight[l] = 1;
  }
}
static void risks(void) {
  for (int kind = 0; kind < 2; kind++)
    for (int scenario = 0; scenario < 5; scenario++) {
      dw_context c;
      dw_input i;
      healthy(&c, &i);
      float cap = .3f, minimum = .3f;
      for (int n = 1; n <= 6000; n++) {
        bool risk = scenario == 1   ? n == 1
                    : scenario == 2 ? (n <= 1000)
                    : scenario == 4 ? true
                    : scenario == 3 ? ((n <= 150) || (n >= 2100 && n < 2250))
                                    : false;
        i.now_us = n * 2000ULL;
        c.since_lift = .05f;
        c.diag.accepted_vx = cap;
        c.x[3] = cap;
        for (int l = 0; l < 4; l++)
          c.v[l][0] = -cap;
        i.dq[0] = kind == 0 && risk ? 14 : 0;
        if (kind == 1 && risk)
          c.v[0][0] = .25f - cap;
        cap = scheme_speed(&c, &i);
        minimum = fminf(minimum, cap);
        GaitRuntime g;
        memcpy(&g, c.scheme_state, sizeof g);
        assert(fabs(g.feedback.support.joint_rate -
                    (kind == 0 && risk ? 14 : 0)) < 1e-6);
        assert(fabs(g.feedback.support.slip - (kind == 1 && risk ? .25 : 0)) <
               1e-6);
        if (n % 125 == 0) {
          c.pair = (n / 125) % 2;
          scheme_commit(&c, &i);
        }
        if (n == 501 && scenario < 2)
          assert(cap > .299f);
      }
      if (scenario < 2)
        assert(minimum > .299f);
      else {
        assert(minimum < .25f);
        if (scenario == 4)
          assert(fabsf(cap - .16f) < 1e-6f);
        else
          assert(cap > .299f);
      }
      printf("risk,kind=%d,scenario=%d,min_cap=%.7g,final_cap=%.7g\n", kind,
             scenario, minimum, cap);
    }
}
static void gather(void) {
  dw_context c;
  dw_input i;
  healthy(&c, &i);
  i.command.target_vx = 0;
  c.diag.accepted_vx = 0;
  for (int episode = 0; episode < 3; episode++) {
    c.diag.stage = DW_WALK;
    c.recover_s = .2f;
    c.retries = 0;
    c.diag.phase[0] = DW_SWING;
    c.phase_s[0] = 0;
    c.released[0] = false;
    assert(plan(&c, &i, .002f, true));
    assert(c.diag.stage == DW_GATHER && c.recover_s == 0);
    c.diag.phase[0] = DW_STANCE;
    for (int n = 0; n < 75; n++)
      assert(plan(&c, &i, .002f, false));
    assert(c.diag.stage == DW_GATHER && c.recover_s > .14f);
    c.diag.foot[0].stationary.value = false;
    assert(plan(&c, &i, .002f, false));
    assert(c.recover_s == 0);
    c.diag.foot[0].stationary.value = true;
    for (int n = 0; n < 99; n++) {
      assert(plan(&c, &i, .002f, false));
      assert(c.diag.stage == DW_GATHER);
    }
    assert(plan(&c, &i, .002f, false));
    assert(c.diag.stage == DW_WALK && c.recover_s == 0);
  }
  c.diag.stage = DW_GATHER;
  c.recover_s = .18f;
  i.command.mode = DW_STAND;
  assert(plan(&c, &i, .002f, false));
  assert(c.diag.stage == DW_SUPPORT && c.recover_s == 0);
  puts("PASS three distinct GATHER episodes, interrupted dwell and mode exit");
}
static void tags(dw_input *i) {
  dw_tag t = {i->now_us, true};
  i->command.tag = i->attitude = i->gyro = i->accel = t;
  for (int a = 0; a < 12; a++)
    i->joint[a] = t;
}
static void unavailable_feedback(void) {
  for (int stale = 0; stale < 2; stale++) {
    dw_context c;
    dw_input i;
    healthy(&c, &i);
    i.now_us = 100000;
    tags(&i);
    GaitRuntime old = {0};
    old.feedback.support.slip = .25;
    old.feedback.support.joint_rate = 14;
    memcpy(c.scheme_state, &old, sizeof old);
    for (int a = 0; a < 12; a++) {
      i.feedback[a] = (dw_tag){i.now_us - c.params->control.joint_us - 1,
                              stale != 0};
      i.tau_feedback[a] = NAN;
    }
    assert(estimate(&c, &i, .002f) >= 0);
    for (int l = 0; l < 4; l++)
      assert(!c.diag.foot[l].load.tag.valid &&
             !c.diag.foot[l].load.value && c.diag.foot[l].normal_N == 0);
    assert(isfinite(scheme_speed(&c, &i)));
    GaitRuntime now;
    memcpy(&now, c.scheme_state, sizeof now);
    assert(now.feedback.support.slip == 0 &&
           now.feedback.support.joint_rate == 0);
  }
  puts("PASS invalid/stale effort cannot create load or retain old risk peaks");
}
static void identity(void) {
  dw_context c;
  dw_input i;
  healthy(&c, &i);
  ctrl_reset(&c);
  dw_output o;
  i = (dw_input){.dt_us = 2000,
                 .epoch = 9,
                 .permitted = true,
                 .q_WB = {1},
                 .specific_force_B = {0, 0, 9.81f},
                 .command.target_height = .42f};
  for (int l = 0; l < 4; l++)
    memcpy(i.q + l * 3, c.params->robot.stand, 12);
  for (int n = 1; n <= 6; n++) {
    i.tick = n;
    i.now_us = n * 2000;
    tags(&i);
    i.command.mode = n == 1 || n >= 4 ? DW_DISABLED : DW_STAND;
    i.command.estop = n == 3;
    ctrl_step(&c, &i, &o);
    assert(c.diag.tick == i.tick && c.diag.epoch == i.epoch &&
           c.diag.now_us == i.now_us);
    if (i.command.mode == DW_DISABLED)
      assert(c.diag.valid_stages == 0 && !o.torque_valid && o.request_stop &&
             c.diag.observations == 0);
  }
  i.command.estop = false;
  i.command.mode = DW_STAND;
  i.tick++;
  i.now_us += 2000;
  tags(&i);
  ctrl_step(&c, &i, &o);
  assert(o.torque_valid);
  // Missing and stale input must be rejected before the default bridge.
  i.tick++;
  i.now_us += 2000;
  tags(&i);
  i.joint[0].valid = false;
  ctrl_step(&c, &i, &o);
  assert(o.reason == DW_JOINT && !o.torque_valid);
  assert(c.diag.tick == i.tick && !c.diag.valid_stages);
  i.tick++;
  i.now_us += 2000;
  tags(&i);
  i.joint[1].sampled_us = i.now_us - c.params->control.joint_us - 1;
  ctrl_step(&c, &i, &o);
  assert(o.reason == DW_JOINT && !o.torque_valid && !c.diag.valid_stages);
  ctrl_reset(&c);
  assert(!c.diag.tick && !c.diag.epoch && !c.diag.now_us && !c.armed);
  // Exercise the completed LOWER -> OFF reset, not just repeated DISABLED.
  c.armed = c.active = true;
  c.epoch = i.epoch;
  c.now = i.now_us;
  c.tick = i.tick;
  c.initialized = true;
  c.diag.stage = DW_LOWER;
  c.elapsed = c.params->control.lower_s + .4f;
  c.ready = .4f;
  c.release_s = c.params->control.transfer_s;
  c.passive_s = c.params->control.settle_s - .001f;
  memcpy(c.q_ref,c.params->robot.park,sizeof c.q_ref);
  memcpy(i.q,c.params->robot.park,sizeof i.q);
  memset(i.dq, 0, sizeof i.dq);
  i.command.mode = DW_DISABLED;
  i.tick++;
  i.now_us += 2000;
  tags(&i);
  ctrl_step(&c, &i, &o);
  assert(o.request_stop && o.health == DW_NORMAL && c.diag.stage == DW_OFF &&
         c.armed);
  assert(c.diag.tick == i.tick && c.diag.epoch == i.epoch &&
         c.diag.now_us == i.now_us && !c.diag.valid_stages);
  puts(
      "PASS normal/off/fault/repeated off/rearm/explicit reset/LOWER identity");
}
int main(void) {
  risks();
  gather();
  unavailable_feedback();
  identity();
}
