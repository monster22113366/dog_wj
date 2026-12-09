#ifndef MOTOR_LOCAL_H
#define MOTOR_LOCAL_H
#include "motor_policy.h"

enum { MOTOR_REMOTE_MS=100, MOTOR_ATTITUDE_MS=8 };
typedef struct {
    uint32_t remote_ms, attitude_ms;
    uint8_t remote_mode;
    bool remote_valid, remote_estop, attitude_valid;
} motor_local_t;

bool motor_local_attitude_expired(const motor_local_t *local, uint32_t now);
uint32_t motor_local_limit(const motor_local_t *local, motor_mode_t mode, bool bench,
                           bool needs_attitude, uint32_t now);
#endif
