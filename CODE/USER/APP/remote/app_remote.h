#ifndef APP_REMOTE_H
#define APP_REMOTE_H
#include "sbus.h"
#include "sbus_stream.h"
#include <rtthread.h>

typedef struct {
    uint16_t channels[SBUS_CHANNELS];
    uint32_t sample_ms, age_ms, good, lost_frames, failsafe_frames, bad;
    uint32_t bytes, idle, half, full, uart_errors, overwritten;
    float vx_ref,height_axis,yaw_axis;
    uint8_t mode, valid, connected, estop, lost, failsafe, verified;
} app_remote_snapshot_t;

typedef struct {
    uint8_t mode_channel, estop_channel, speed_channel,height_channel,yaw_channel;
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
    float vx_ref,height_axis,yaw_axis;
    uint8_t mode, candidate, stable;
    bool connected, valid, lost, failsafe, estop, verified;
} remote_state_t;

typedef struct {
    const remote_config_t *config;
    remote_state_t state;
    sbus_parser_t parser;
    app_remote_snapshot_t published;
} remote_manager_t;

typedef struct {
    struct rt_event events;
} remote_runtime_t;

typedef struct remote remote_t;
typedef struct {
    int (*read)(remote_t *self, void *buf, size_t size);
} remote_ops_t;
struct remote {
    const remote_ops_t *ops;
    remote_manager_t manager;
    remote_runtime_t runtime;
};

typedef size_t (*remote_read_stream_fn)(uint8_t [SBUS_UART_CAPACITY], bool *, uint32_t *);
typedef sbus_uart_stats_t (*remote_stream_stats_fn)(void);
typedef void (*remote_safety_fn)(uint8_t, uint32_t, bool, bool);

bool app_remote_register(remote_read_stream_fn read, remote_stream_stats_fn stats,
                         remote_safety_fn safety, uint32_t (*clock_ms)(void));
void app_remote_notify(void);
void app_remote_thread(void *parameter);
/* buf 指向对齐的 app_remote_snapshot_t，size 必须等于该类型的 sizeof。
 * 返回整长或负错误码，失联快照的速度参考为零。 */
int app_remote_read(void *buf, size_t size);
#endif
