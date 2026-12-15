#ifndef ESKF_H
#define ESKF_H
#include <stdbool.h>
#include <stdint.h>

#define ESKF_G 9.80665f
typedef enum { ESKF_NO_OBSERVATION, ESKF_ACCEPTED, ESKF_REJECTED, ESKF_NUMERIC_ERROR } eskf_update_t;
typedef struct {
    float gyro_noise, bias_walk, accel_noise;
    bool adaptive;
} eskf_config_t;
typedef struct {
    float q[4], bias[3], P[6][6];
    float dt, accel_norm, innovation, nis, r_scale;
    uint32_t accepted, rejected;
    eskf_update_t update;
    bool valid;
    uint16_t quiet_100us;  // low angular rate, not a stationarity measurement
    eskf_config_t config;
} eskf_t;

extern const eskf_config_t eskf_default;
void eskf_reset(eskf_t *f, eskf_config_t config);
bool eskf_start(eskf_t *f, const float accel[3], const float bias[3]);
bool eskf_predict(eskf_t *f, const float gyro[3], float dt);
eskf_update_t eskf_accel(eskf_t *f, const float accel[3]);
void eskf_gravity(const eskf_t *f, float down[3]);
#endif
