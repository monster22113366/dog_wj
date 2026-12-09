#ifndef REMOTE_LOGIC_H
#define REMOTE_LOGIC_H

#include "sbus.h"

typedef struct {
    uint8_t mode_channel, estop_channel, speed_channel;
    uint16_t low, center, high, mode_low, mode_high, estop_on, estop_off;
    uint16_t timeout_ms;
    uint8_t stable_frames;
    float deadband, max_speed;
    int8_t speed_sign;
    bool verified;
} remote_config_t;

typedef struct {
    uint16_t channels[SBUS_CHANNELS];
    uint32_t stamp, any_ms, valid_frames, lost_frames, failsafe_frames;
    float vx_ref;
    uint8_t mode, candidate, stable;
    bool connected, valid, lost, failsafe, estop, verified;
} remote_state_t;

extern const remote_config_t remote_config;
void remote_decode(remote_state_t *state, const remote_config_t *config, const sbus_frame_t *frame, uint32_t ms);
void remote_expire(remote_state_t *state, const remote_config_t *config, uint32_t now, bool stream_error);
#endif
