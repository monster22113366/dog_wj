/* Production core, Motor, wire codec and two offline serial substitutes. */
#define main isolated_g3_main
#include "g3_motor_app.c"
#undef main
#include "app_attitude.h"
#include "app_control.h"
#include "app_remote.h"
#include "dw_ctrl.h"
static uint32_t scan, observed_stop;
static unsigned zero_foc_frames, nonzero_foc_frames, stop_frames;
static unsigned sb;
static bool inject_stop;
static int imu(void *b, size_t n) {
  assert(n == sizeof(app_attitude_snapshot_t));
  *(app_attitude_snapshot_t *)b =
      (app_attitude_snapshot_t){.gyro_ms = tick,
                                .accel_ms = tick,
                                .gyro_valid = true,
                                .accel_valid = true,
                                .eskf_valid = true,
                                .mount_verified = true,
                                .quaternion = {1},
                                .accel = {0, 0, 9.81f}};
  if (inject_stop) {
    inject_stop = false;
    app_motor_emergency(true);
  }
  return (int)n;
}
static int remote(void *b, size_t n) {
  assert(n == sizeof(app_remote_snapshot_t));
  *(app_remote_snapshot_t *)b = (app_remote_snapshot_t){.sample_ms = tick,
                                                        .mode = sb,
                                                        .verified = true,
                                                        .valid = true,
                                                        .height_axis = 1,
                                                        .yaw_axis = -1};
  return (int)n;
}
static void trace_frame(unsigned channel, unsigned mode) {
  printf("wire channel=%u phase=%u mode=%u torque=%d", channel,
         motor.manager.published.state, mode, frame_torque(&ports[channel]));
  for (unsigned i = 0; i < IM6014_REQUEST_SIZE; ++i)
    printf(" %02x", ports[channel].frame[i]);
  puts("");
}

static void scan_bus(unsigned channel, bool stop_reply, int bad_axis,
                     bool timeout) {
  fake_bus_t *wire = &ports[channel];
  bool stop_required = motor.manager.published.mode == MOTOR_DISABLE ||
                       motor.runtime.stop_epoch != motor.runtime.published_stop;
  unsigned prior = wire->started;
  service_bus(channel, scan, stop_required, false);
  while (wire->started > prior) {
    prior = wire->started;
    unsigned joint = motor.runtime.buses[channel].in_flight;
    assert(joint < MOTOR_COUNT && fixture_profile.joint[joint].bus == channel);
    unsigned mode = frame_mode(wire);
    if (mode == IM6014_STOP) {
      assert(frame_torque(wire) == 0);
      if (++stop_frames <= 2)
        trace_frame(channel, mode);
    } else {
      assert(!stop_required);
      if (motor.manager.published.state == MOTOR_ENTER_FOC) {
        assert(frame_torque(wire) == 0);
        if (++zero_foc_frames <= 2)
          trace_frame(channel, mode);
      } else if (frame_torque(wire)) {
        if (++nonzero_foc_frames <= 2)
          trace_frame(channel, mode);
      }
    }
    wire->reply_stop = mode == IM6014_FOC && stop_reply;
    wire->reply_fault = (int)joint == bad_axis ? 4 : 0;
    wire->reply_position = 0;
    wire->complete = true;
    if (timeout && (int)joint == bad_axis) {
      /* 链路超时由生产 receive 的 WIRE_TIMEOUT 分支处理。 */
      wire->force_timeout = true;
    }
    service_bus(channel, scan, stop_required, false);
  }
}

static void run_tick(bool stop0, bool stop1, int bad, bool timeout, bool skip) {
  ++scan;
  scan_bus(0, stop0, bad, timeout);
  if (!skip)
    scan_bus(1, stop1, bad, timeout);
  tick += MOTOR_PERIOD_MS;
  app_motor_remote(sb, tick, true, false);
  app_motor_attitude(tick, true);
  control_step(&observed_stop);
}
static void boot(uint32_t start) {
  memset(&motor, 0, sizeof motor);
  prime(start);
  scan = observed_stop = sb = 0;
  assert(app_control_register(imu, remote, HAL_GetTick, dwt_get_cycles));app_motor_bind_control(app_control_step);
  run_tick(false, false, -1, false, false);
  assert(motor.manager.published.mode == MOTOR_DISABLE);
}
static void start_entry(void) {
  sb = 1;
  run_tick(false, false, -1, false, false);
  assert(motor.manager.published.state == MOTOR_ENTER_FOC &&
         motor.manager.published.foc_waiting == 0xfff);
}
static void fail_entry(void) {
  static const uint8_t results[] = {
      MOTOR_FOC_TIMED_OUT, MOTOR_FOC_FAILED,  MOTOR_FOC_FAILED,
      MOTOR_FOC_STOPPED,   MOTOR_FOC_STOPPED, MOTOR_FOC_STOPPED,
      MOTOR_FOC_FAILED,    MOTOR_FOC_FAILED,
  };
  static const uint32_t reasons[] = {
      MOTOR_LIMIT_FOC_TIMEOUT, MOTOR_LIMIT_DRIVE, MOTOR_LIMIT_LINK,
      MOTOR_LIMIT_IMU,         MOTOR_LIMIT_ESTOP, MOTOR_LIMIT_REMOTE,
      MOTOR_LIMIT_LINK,        MOTOR_LIMIT_LINK,
  };
  /* 超时、实际电机故障、链路失效、姿态、急停、遥控、过期确认和异常回 STOP。 */
  for (unsigned scenario = 0; scenario < 8; ++scenario) {
    boot(1000);
    start_entry();
    uint32_t epoch = motor.runtime.stop_epoch;
    run_tick(false, true, -1, false, false);
    switch (scenario) {
    case 0:
      for (unsigned i = 0; i < 19; ++i)
        run_tick(false, true, -1, false, false);
      assert(motor.manager.published.reason & MOTOR_LIMIT_FOC_TIMEOUT);
      break;
    case 1:
      run_tick(false, true, 6, false, false);
      break;
    case 2:
      run_tick(false, true, 6, true, false);
      break;
    case 3:
      app_motor_attitude(tick, false);
      break;
    case 4:
      app_motor_emergency(true);
      break;
    case 5:
      app_motor_remote(MOTOR_STAND, tick, false, false);
      break;
    case 6:
      for (unsigned i = 0; i < 4; ++i)
        run_tick(false, true, -1, false, true);
      break;
    case 7:
      run_tick(true, true, -1, false, false);
      break;
    }
    assert(motor.runtime.stop_epoch != epoch && !motor.manager.foc_seen);
    if (scenario == 3) {
      motor_bus_t old = {.sent_entry = true, .tx_epoch = epoch};
      im6014_feedback_t reply = {
          .mode = IM6014_FOC, .voltage = 48, .driver_c = 20};
      apply_feedback(0, &reply, tick, &old);
      assert(!motor.manager.foc_seen);
    }
    ++scan;
    scan_bus(0, false, -1, false);
    scan_bus(1, false, -1, false);
    assert_stop(&ports[0]);
    assert_stop(&ports[1]);
    control_step(&observed_stop);
    app_motor_observation_t observation;
    assert(app_motor_read(&observation, sizeof(observation)) ==
           sizeof(observation));
    const motor_foc_diagnostic_t event = observation.foc_diagnostic;
    assert(event.result == results[scenario] &&
           (event.reason & reasons[scenario]));
    assert(event.attempts == 1 && event.timeouts == (scenario == 0));
    control_step(&observed_stop);
    assert(app_motor_read(&observation, sizeof(observation)) ==
           sizeof(observation));
    assert(observation.foc_diagnostic.result == event.result &&
           observation.foc_diagnostic.reason == event.reason &&
           observation.foc_diagnostic.attempts == event.attempts &&
           observation.foc_diagnostic.timeouts == event.timeouts);
  }
}
int main(void) {
  boot(UINT32_MAX - 7);
  start_entry();
  uint32_t start = motor.manager.published.foc_since;
  for (unsigned j = 0; j < 4; j++) {
    run_tick(true, true, -1, false, false);
    assert(motor.manager.published.foc_since == start &&
           motor.manager.published.foc_confirmed == 0);
    assert(!motor.manager.feedback[0].valid &&
           motor.manager.feedback[0].position_usable);
  }
  run_tick(false, true, -1, false, false);
  assert(motor.manager.published.foc_confirmed == 0x3f &&
         motor.manager.published.foc_waiting == 0xfc0);
  run_tick(false, false, -1, false, false);
  assert(motor.manager.published.state == MOTOR_ACTIVE);
  for (unsigned j = 0; j < 60; j++)
    run_tick(false, false, -1, false, false);
  assert(nonzero_foc_frames && stop_frames && zero_foc_frames);
  app_control_snapshot_t snapshot;
  assert(app_control_read(&snapshot,sizeof snapshot)==sizeof snapshot);
  assert(snapshot.stage == DW_RISE && snapshot.cycles[6] &&
         snapshot.dt_us == 2000);
  assert(snapshot.target_height > .419f && snapshot.target_yaw_rate == -1);
  assert(motor.manager.published.submitted_valid);
  assert(motor.manager.published.submitted[1] != 0 &&
         motor.manager.published.torque[1] == 0);
  inject_stop = true;
  run_tick(false, false, -1, false, false);
  assert(motor.runtime.stop_epoch != motor.runtime.published_stop);
  bus_pass();
  assert_stop(&ports[0]);
  assert_stop(&ports[1]);
  app_motor_emergency(false);
  for (int j = 0; j < 12; j++)
    run_tick(false, false, -1, false, false);
  assert(motor.manager.published.mode == MOTOR_DISABLE);
  fail_entry();
  boot(7000);
  start_entry();
  tick += 2;
  assert(service_bus(0, ++scan, false, false));
  assert(motor.runtime.stop_epoch != motor.runtime.published_stop);
  bus_pass();
  assert_stop(&ports[0]);
  assert_stop(&ports[1]);
  puts("PASS core + Motor: dual bus, wrap, zero FOC, partial replies, entry "
       "faults, stale epoch, late DMA, emergency");
}
