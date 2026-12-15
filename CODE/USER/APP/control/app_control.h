#ifndef APP_CONTROL_H
#define APP_CONTROL_H
#include "../motor/app_motor.h"
#include "dw_ctrl.h"
typedef struct {
  uint64_t tick, now_us;
  uint32_t epoch, valid_stages;
  uint32_t sample_ms, submitted_epoch, sample_valid;
  uint64_t source_us[4];
  float submitted[12], feedback[12];
  dw_diag diag;
  uint32_t peak_cycles[7], runs;
  uint32_t mode, stage, health, reason, phase[4], contact_bits[4], cycles[7],
      dt_us, sweeps;
  int32_t qp_status;
  float pos[3], vel[3], height, touch[4], load[4], stationary[4], goal[4][3],
      cadence, duty, clearance, vx, yaw, height_ref, gap, violation,
      residual[6], target_height, target_yaw_rate, request[12];
} app_control_snapshot_t;
extern app_control_snapshot_t app_control_o01;
typedef int (*control_read_fn)(void *, size_t);
bool app_control_register(control_read_fn attitude, control_read_fn remote,
                          uint32_t (*ms)(void), uint32_t (*cycles)(void));
typedef struct control control_t;
typedef struct {
  int (*read)(control_t *, void *, size_t);
  void (*step)(control_t *, const motor_output_t *, uint32_t, bool,
               motor_target_t *);
} control_ops_t;
typedef struct {
  dw_context core;
  app_control_snapshot_t current, published;
} control_manager_t;
typedef struct {
  uint32_t last_ms, mark, hal_anchor;
  uint64_t us, tick;
  bool anchored;
} control_runtime_t;
struct control {
  const control_ops_t *ops;
  control_manager_t manager;
  control_runtime_t runtime;
};
int app_control_read(void *buf, size_t size);
void app_control_step(const motor_output_t *, uint32_t, bool, motor_target_t *);
#endif
