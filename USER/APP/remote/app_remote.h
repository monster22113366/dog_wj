#ifndef APP_REMOTE_H
#define APP_REMOTE_H
#include "remote_logic.h"
#include "sbus_uart.h"

typedef struct {
    uint16_t channels[SBUS_CHANNELS];
    uint32_t sample_ms, age_ms, good, lost_frames, failsafe_frames, bad;
    uint32_t bytes, idle, half, full, uart_errors, overwritten;
    float vx_ref;
    uint8_t mode, valid, connected, estop, lost, failsafe, verified;
} app_remote_snapshot_t;

extern app_remote_snapshot_t app_remote_o01;
bool app_remote_init(void);
void app_remote_thread(void *parameter);
app_remote_snapshot_t app_remote_snapshot(void);
void app_remote_observe(void);
#endif
