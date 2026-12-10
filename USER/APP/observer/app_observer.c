#include "app_observer.h"

#include "app_periodic.h"
#include "telemetry_generated.h"

#include <errno.h>
#include <math.h>
#include <string.h>

enum {
    WORKER_PERIOD = 2U,
    OBSERVER_PERIOD = 10U,
};
_Static_assert(RT_TICK_PER_SECOND == OBSERVER_PERIOD * TELEMETRY_OWNER_HZ,
               "O01 owner frequency must match the observer cadence");

app_motor_observation_t app_motor_observation;
volatile app_runtime_stats_t app_runtime_stats __attribute__((section(".dtcm_bss.g1_stats")));

app_attitude_snapshot_t app_attitude_o01;
app_remote_snapshot_t app_remote_o01;
app_network_snapshot_t app_network_o01;

static int observer_read(observer_t *self, void *buf, size_t size)
{
    if (!buf || size != sizeof(app_runtime_stats_t)) return -EINVAL;
    rt_enter_critical();
    memcpy(buf, &self->manager.published, size);
    rt_exit_critical();
    return (int)size;
}

static const observer_ops_t observer_ops = { .read = observer_read };
static const observer_config_t observer_config = {
    .worker_period = WORKER_PERIOD,
    .observer_period = OBSERVER_PERIOD,
};
static observer_t observer;

static int (*read_motor)(void *, size_t);
static int (*read_attitude)(void *, size_t);
static int (*read_remote)(void *, size_t);
#ifdef G4_NETWORK
static int (*read_network)(void *, size_t);
#endif
static rtt_transport_stats_t (*lower_transport_stats)(void);
static void (*lower_telemetry_advance)(uint32_t, uint16_t, uint32_t);
#ifdef G1_SELF_TEST
static size_t (*lower_transport_read)(uint8_t *, size_t);
#endif
static uint32_t (*lower_clock_ms)(void);
static uint32_t (*lower_cycles)(void);

bool app_observer_register(int (*motor_read)(void *, size_t), int (*attitude_read)(void *, size_t),
                           int (*remote_read)(void *, size_t), rtt_transport_stats_t (*transport_stats)(void),
                           void (*telemetry_advance)(uint32_t, uint16_t, uint32_t),
#ifdef G4_NETWORK
                           int (*network_read)(void *, size_t),
#endif
#ifdef G1_SELF_TEST
                           size_t (*transport_read)(uint8_t *, size_t),
#endif
                           uint32_t (*clock_ms)(void), uint32_t (*cycles)(void), uint32_t core_hz)
{
    if (!motor_read || !attitude_read || !remote_read || !transport_stats || !telemetry_advance ||
        !clock_ms || !cycles) {
        return false;
    }
#ifdef G1_SELF_TEST
    if (!transport_read) return false;
    lower_transport_read = transport_read;
#endif
    observer.ops = &observer_ops;
    observer.manager.config = &observer_config;
    observer.runtime.stats.core_hz = core_hz;
    app_runtime_stats.core_hz = core_hz;
    read_motor = motor_read;
    read_attitude = attitude_read;
    read_remote = remote_read;
#ifdef G4_NETWORK
    if (!network_read) return false;
    read_network = network_read;
#endif
    lower_transport_stats = transport_stats;
    lower_telemetry_advance = telemetry_advance;
    lower_clock_ms = clock_ms;
    lower_cycles = cycles;
    return true;
}

int app_observer_read(void *buf, size_t size)
{
    return observer.ops->read(&observer, buf, size);
}

static void publish_stats(void)
{
    rt_enter_critical();
    observer.manager.published = observer.runtime.stats;
    app_runtime_stats = observer.manager.published;
    rt_exit_critical();
}

static void wait_until(uint32_t deadline, uint32_t period)
{
    /* RT-Thread 的输入输出参数从前一个周期基准开始。 */
    rt_tick_t previous = deadline - period;
#ifdef G1_SELF_TEST
    /* 挂起期间在由被调用方保存的 FPU 寄存器中保留不同标记。 */
    uint32_t marker = UINT32_C(0x3f800000) + period;
    uint32_t observed;
    __asm volatile("vmov s16, %0" : : "r"(marker) : "s16");
#endif
    rt_thread_delay_until(&previous, period);
#ifdef G1_SELF_TEST
    __asm volatile("vmov %0, s16" : "=r"(observed));
    if (observed != marker) {
        if (period == WORKER_PERIOD) {
            ++observer.runtime.stats.worker_fp_errors;
        } else {
            ++observer.runtime.stats.observer_fp_errors;
        }
    }
#endif
}

#ifdef G1_SELF_TEST
void app_probe_thread(void *argument)
{
    (void)argument;
    uint32_t period = observer.manager.config->worker_period;
    uint32_t deadline = rt_tick_get();
    uint32_t last_tick = deadline;
    uint32_t last_cycle = lower_cycles();

    for (;;) {
        wait_until(deadline, period);
        uint32_t now = rt_tick_get();
        uint32_t releases = app_periodic_due(now, &deadline, period);
        if (releases == 0U) {
            continue;
        }
        uint32_t cycle = lower_cycles();
        if (observer.runtime.stats.fast_runs != 0U) {
            observer.runtime.stats.release_interval_ticks = now - last_tick;
            observer.runtime.stats.release_interval_cycles = cycle - last_cycle;
        }
        last_tick = now;
        last_cycle = cycle;
        observer.runtime.stats.skipped_releases += releases - 1U;

        ++observer.runtime.stats.fast_runs;
        observer.runtime.stats.worker_cycles = lower_cycles()-cycle;

        /* 跳过执行期间错过的截止时间，保持原周期相位。 */
        observer.runtime.stats.skipped_releases += app_periodic_due(rt_tick_get(), &deadline, period);
    }
}
#endif

void app_observer_thread(void *argument)
{
    (void)argument;
    uint32_t period = observer.manager.config->observer_period;
    uint32_t deadline = rt_tick_get();
    uint32_t skipped = 0U;
    observer.runtime.stats.started = 1U;
    for (;;) {
        wait_until(deadline, period);
        uint32_t tick = rt_tick_get();
        uint32_t releases = app_periodic_due(tick, &deadline, period);
        if (releases == 0U) {
            continue;
        }
        observer.runtime.stats.observer_skipped_releases += releases - 1U;
        ++observer.runtime.stats.observer_runs;
        observer.runtime.stats.rtos_tick = tick;
#ifdef G1_SELF_TEST
        uint8_t input[16];
        size_t received = lower_transport_read(input, sizeof(input));
        if (received != 0U) {
            observer.runtime.stats.rtt_last_byte = input[received - 1U];
        }
#endif
        rtt_transport_stats_t transport = lower_transport_stats();
        observer.runtime.stats.rtt_sent = transport.sent_frames;
        observer.runtime.stats.rtt_dropped = transport.dropped_frames;
        observer.runtime.stats.rtt_rx_bytes = transport.received_bytes;
        read_motor(&app_motor_observation, sizeof(app_motor_observation));
        read_attitude(&app_attitude_o01, sizeof(app_attitude_o01));
        read_remote(&app_remote_o01, sizeof(app_remote_o01));
#ifdef G4_NETWORK
        read_network(&app_network_o01, sizeof(app_network_o01));
#endif
        const float *q = app_attitude_o01.quaternion;
        float w=q[0], x=q[1], y=q[2], z=q[3];
        app_attitude_o01.euler[0]=atan2f(2*(w*x+y*z),1-2*(x*x+y*y));
        app_attitude_o01.euler[1]=asinf(fminf(1,fmaxf(-1,2*(w*y-z*x))));
        app_attitude_o01.euler[2]=atan2f(2*(w*z+x*y),1-2*(y*y+z*z));
        observer.runtime.stats.uptime_ms = lower_clock_ms();
        publish_stats();
        lower_telemetry_advance(releases + skipped, transport.up_free, observer.runtime.stats.uptime_ms);
        skipped = app_periodic_due(rt_tick_get(), &deadline, period);
        observer.runtime.stats.observer_skipped_releases += skipped;
    }
}
