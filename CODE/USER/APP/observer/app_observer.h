#ifndef APP_OBSERVER_H
#define APP_OBSERVER_H

#include <stdint.h>
#include "app_motor.h"
#include "app_attitude.h"
#include "app_remote.h"
#include "rtt_transport.h"
#include "../network/network_snapshot.h"

typedef struct {
    uint32_t started;
    uint32_t fast_runs;
    uint32_t observer_runs;
    uint32_t rtos_tick;
    uint32_t uptime_ms;
    uint32_t core_hz;
    uint32_t release_interval_ticks;
    uint32_t release_interval_cycles;
    uint32_t worker_cycles;
    uint32_t skipped_releases;
    uint32_t observer_skipped_releases;
    uint32_t rtt_sent;
    uint32_t rtt_dropped;
    uint32_t rtt_rx_bytes;
    uint32_t rtt_last_byte;
    uint32_t worker_fp_errors;
    uint32_t observer_fp_errors;
} app_runtime_stats_t;

typedef struct {
    uint32_t worker_period, observer_period;
} observer_config_t;

typedef struct {
    const observer_config_t *config;
    app_runtime_stats_t published;
} observer_manager_t;

typedef struct {
    app_runtime_stats_t stats;
} observer_runtime_t;

typedef struct observer observer_t;
typedef struct {
    int (*read)(observer_t *self, void *buf, size_t size);
} observer_ops_t;
struct observer {
    const observer_ops_t *ops;
    observer_manager_t manager;
    observer_runtime_t runtime;
};

/* O01 生成器和 SWD 使用的观测镜像，由 Observer 发布。 */
extern app_motor_observation_t app_motor_observation;
extern app_attitude_snapshot_t app_attitude_o01;
extern app_remote_snapshot_t app_remote_o01;
extern app_network_snapshot_t app_network_o01;
extern volatile app_runtime_stats_t app_runtime_stats;

bool app_observer_register(int (*motor_read)(void *, size_t), int (*attitude_read)(void *, size_t),
                           int (*remote_read)(void *, size_t), rtt_transport_stats_t (*transport_stats)(void),
                           void (*telemetry_advance)(uint32_t, uint16_t, uint32_t),
#ifdef G4_NETWORK
                           int (*network_read)(void *, size_t),
#endif
#ifdef G1_SELF_TEST
                           size_t (*transport_read)(uint8_t *, size_t),
#endif
                           uint32_t (*clock_ms)(void), uint32_t (*cycles)(void), uint32_t core_hz);
/* buf 指向对齐的 app_runtime_stats_t，size 必须等于该类型的 sizeof。
 * 返回最近发布的完整统计快照长度或负错误码。 */
int app_observer_read(void *buf, size_t size);
void app_observer_thread(void *parameter);
#ifdef G1_SELF_TEST
void app_probe_thread(void *parameter);
#endif

#endif
