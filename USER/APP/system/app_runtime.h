#ifndef APP_RUNTIME_H
#define APP_RUNTIME_H

#include <stdint.h>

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

extern volatile app_runtime_stats_t app_runtime_stats;

_Noreturn void app_runtime_start(void);

#endif
