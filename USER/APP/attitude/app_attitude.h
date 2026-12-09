#ifndef APP_ATTITUDE_H
#define APP_ATTITUDE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float raw_gyro[3], raw_accel[3], gyro[3], accel[3], quaternion[4];
    float gravity_body[3], bias[3], covariance[6], euler[3];
    float temperature, dt, accel_norm, nis, r_scale, innovation;
    uint32_t gyro_ms, accel_ms, gyro_age_ms, accel_age_ms;
    uint32_t gyro_samples, accel_samples, drdy[2], lost[2], updates, rejections;
    uint32_t spi_errors, spi_timeouts, resets, work_cycles, accel_late;
    uint8_t status, gyro_valid, accel_valid, eskf_valid, mount_verified, correction, tilt_fault;
} app_attitude_snapshot_t;

extern app_attitude_snapshot_t app_attitude_o01;
bool app_attitude_init(void);
void app_attitude_thread(void *parameter);
app_attitude_snapshot_t app_attitude_snapshot(void);
void app_attitude_observe(void);
#endif
