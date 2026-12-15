#ifndef APP_ATTITUDE_H
#define APP_ATTITUDE_H

#include <stddef.h>
#include <rtthread.h>
#include "bmi088_sample.h"
#include "eskf.h"

typedef struct {
    float raw_gyro[3], raw_accel[3], gyro[3], accel[3], quaternion[4];
    float gravity_body[3], bias[3], covariance[6], euler[3];
    float temperature, dt, accel_norm, nis, r_scale, innovation;
    uint32_t gyro_ms, accel_ms, gyro_age_ms, accel_age_ms;
    uint32_t gyro_samples, accel_samples, drdy[2], lost[2], updates, rejections;
    uint32_t spi_errors, spi_timeouts, resets, work_cycles, accel_late;
    uint8_t status, gyro_valid, accel_valid, eskf_valid, mount_verified, correction, tilt_fault;
} app_attitude_snapshot_t;

typedef struct {
    int8_t mount_axes[3];
    bool mount_verified, tilt_limit_verified;
    float motion_min_up_z;
} attitude_config_t;

typedef struct {
    const attitude_config_t *config;
    eskf_t filter;
    app_attitude_snapshot_t out, published;
    uint32_t gyro_cycles, accel_cycles, init_start, n_gyro, n_accel;
    float sum_gyro[3], sum_accel[3];
    uint32_t accel_sequence, accel_discarded;
    bool accel_pending, gyro_saturated, accel_saturated;
} attitude_manager_t;

typedef struct {
    struct rt_event events;
    uint32_t core_hz;
} attitude_runtime_t;

typedef struct attitude attitude_t;
typedef struct {
    int (*read)(attitude_t *self, void *buf, size_t size);
} attitude_ops_t;
struct attitude {
    const attitude_ops_t *ops;
    attitude_manager_t manager;
    attitude_runtime_t runtime;
};

typedef bool (*attitude_start_fn)(void (*delay_ms)(uint32_t), void (*notify)(void));
typedef bool (*attitude_poll_fn)(bmi088_sample_t *);
typedef bmi088_stats_t (*attitude_stats_fn)(void);
typedef void (*attitude_safety_fn)(uint32_t, bool);

bool app_attitude_register(attitude_start_fn start, attitude_poll_fn poll, attitude_stats_fn stats,
                           attitude_safety_fn safety, uint32_t (*clock_ms)(void),
                           uint32_t (*cycles)(void), uint32_t core_hz);
void app_attitude_thread(void *parameter);
/* buf 指向对齐的 app_attitude_snapshot_t，size 必须等于该类型的 sizeof。
 * 读取时重新核对快照年龄，返回整长或负错误码。 */
int app_attitude_read(void *buf, size_t size);
#endif
