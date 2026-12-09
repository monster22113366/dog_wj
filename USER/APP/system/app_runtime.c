#include "app_runtime.h"

#include "app_motor.h"
#include "app_attitude.h"
#include "app_remote.h"
#include "app_periodic.h"
#include "app_thread.h"
#include "bsp_rtos.h"
#include "dwt.h"
#include "main.h"
#include "rtt_transport.h"
#include "telemetry_generated.h"
#ifdef G3_SELF_TEST
#include "g3_test.h"
#endif

#include <rtthread.h>

enum {
    WORKER_PERIOD = 2U,
    OBSERVER_PERIOD = 10U,
};
_Static_assert(RT_TICK_PER_SECOND == OBSERVER_PERIOD * TELEMETRY_OWNER_HZ,
               "O01 owner frequency must match the observer cadence");

volatile app_runtime_stats_t app_runtime_stats __attribute__((section(".dtcm_bss.g1_stats")));

static void wait_until(uint32_t deadline, uint32_t period)
{
    /* RT-Thread expects the preceding release in its in/out argument. */
    rt_tick_t previous = deadline - period;
#ifdef G1_SELF_TEST
    /* Keep distinct values in a callee-saved FPU register across the suspend. */
    uint32_t marker = UINT32_C(0x3f800000) + period;
    uint32_t observed;
    __asm volatile("vmov s16, %0" : : "r"(marker) : "s16");
#endif
    rt_thread_delay_until(&previous, period);
#ifdef G1_SELF_TEST
    __asm volatile("vmov %0, s16" : "=r"(observed));
    if (observed != marker) {
        if (period == WORKER_PERIOD) {
            ++app_runtime_stats.worker_fp_errors;
        } else {
            ++app_runtime_stats.observer_fp_errors;
        }
    }
#endif
}

#ifdef G1_SELF_TEST
void app_probe_thread(void *argument)
{
    (void)argument;
    uint32_t deadline = rt_tick_get();
    uint32_t last_tick = deadline;
    uint32_t last_cycle = dwt_get_cycles();

    for (;;) {
        wait_until(deadline, WORKER_PERIOD);
        uint32_t now = rt_tick_get();
        uint32_t releases = app_periodic_due(now, &deadline, WORKER_PERIOD);
        if (releases == 0U) {
            continue;
        }
        uint32_t cycle = dwt_get_cycles();
        if (app_runtime_stats.fast_runs != 0U) {
            app_runtime_stats.release_interval_ticks = now - last_tick;
            app_runtime_stats.release_interval_cycles = cycle - last_cycle;
        }
        last_tick = now;
        last_cycle = cycle;
        app_runtime_stats.skipped_releases += releases - 1U;

        ++app_runtime_stats.fast_runs;
        app_runtime_stats.worker_cycles = dwt_elapsed_cycles(cycle);

        /* Drop deadlines crossed while running and keep the original phase. */
        app_runtime_stats.skipped_releases += app_periodic_due(rt_tick_get(), &deadline, WORKER_PERIOD);
    }
}
#endif

void app_observer_thread(void *argument)
{
    (void)argument;
    uint32_t deadline = rt_tick_get();
    uint32_t skipped = 0U;
    app_runtime_stats.started = 1U;
    for (;;) {
        wait_until(deadline, OBSERVER_PERIOD);
        uint32_t tick = rt_tick_get();
        uint32_t releases = app_periodic_due(tick, &deadline, OBSERVER_PERIOD);
        if (releases == 0U) {
            continue;
        }
        app_runtime_stats.observer_skipped_releases += releases - 1U;
        ++app_runtime_stats.observer_runs;
        app_runtime_stats.rtos_tick = tick;
#ifdef G1_SELF_TEST
        uint8_t input[16];
        size_t received = rtt_transport_read(input, sizeof(input));
        if (received != 0U) {
            app_runtime_stats.rtt_last_byte = input[received - 1U];
        }
#endif
        rtt_transport_stats_t transport = rtt_transport_stats();
        app_runtime_stats.rtt_sent = transport.sent_frames;
        app_runtime_stats.rtt_dropped = transport.dropped_frames;
        app_runtime_stats.rtt_rx_bytes = transport.received_bytes;
        app_motor_observe();
        app_attitude_observe();
        app_remote_observe();
        app_runtime_stats.uptime_ms = HAL_GetTick();
        telemetry_poll(releases + skipped, transport.up_free, app_runtime_stats.uptime_ms);
        skipped = app_periodic_due(rt_tick_get(), &deadline, OBSERVER_PERIOD);
        app_runtime_stats.observer_skipped_releases += skipped;
    }
}

_Noreturn void app_runtime_start(void)
{
    app_runtime_stats.core_hz = SystemCoreClock;
    rtt_transport_init();
    telemetry_init(rtt_transport_write, NULL, SystemCoreClock);

    rt_system_timer_init();
    rt_system_scheduler_init();
#ifdef G3_SELF_TEST
    if (!g3_self_test()) {
        Error_Handler();
    }
#endif
    if (!app_motor_init() || !app_attitude_init() || !app_remote_init() ||
        app_threads_prepare() != RT_EOK) {
        Error_Handler();
    }
    rt_thread_idle_init();
    bsp_rtos_start();
}
