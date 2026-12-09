#include "motor_local.h"

bool motor_local_attitude_expired(const motor_local_t *l, uint32_t now)
{
    return !l->attitude_valid || now - l->attitude_ms > MOTOR_ATTITUDE_MS;
}

uint32_t motor_local_limit(const motor_local_t *l, motor_mode_t mode, bool bench,
                           bool needs_attitude, uint32_t now)
{
    if (mode == MOTOR_DISABLE) return 0;
    if (l->remote_estop) return MOTOR_LIMIT_ESTOP;
    if (bench) return 0;
    if (!l->remote_valid || now - l->remote_ms > MOTOR_REMOTE_MS ||
        (mode == MOTOR_CROUCH ? l->remote_mode != 0 : l->remote_mode != (unsigned)mode)) {
        return MOTOR_LIMIT_REMOTE;
    }
    if (needs_attitude && motor_local_attitude_expired(l, now)) {
        return MOTOR_LIMIT_IMU;
    }
    return 0;
}
