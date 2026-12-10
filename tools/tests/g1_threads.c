#include "app_thread.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

void app_observer_thread(void *argument) { (void)argument; }
void app_motor_control_thread(void *argument) { (void)argument; }
void app_motor_bus_thread(void *argument) { (void)argument; }
void app_attitude_thread(void *argument) { (void)argument; }
void app_remote_thread(void *argument) { (void)argument; }
#ifdef G4_NETWORK
void app_network_thread(void *argument) { (void)argument; }
#endif
#ifdef G1_SELF_TEST
void app_probe_thread(void *argument) { (void)argument; }
#endif

static const struct {
    const char *name;
    void (*entry)(void *);
    unsigned bytes;
    unsigned priority;
} expected[] = {
    { "g2ctrl", app_motor_control_thread, 3072, 4 },
    { "g2bus", app_motor_bus_thread, 2048, 8 },
    { "g3rc", app_remote_thread, 1536, 6 },
    { "g3imu", app_attitude_thread, 3072, 10 },
#ifdef G1_SELF_TEST
    { "g1probe", app_probe_thread, 1024, 5 },
#endif
    { "o01", app_observer_thread, 2560, 20 },
#ifdef G4_NETWORK
    { "ecm", app_network_thread, 4096, 16 },
#endif
};

enum { THREADS = sizeof(expected) / sizeof(expected[0]) };
static rt_thread_t initialized[THREADS];
static uintptr_t stacks[THREADS];
static unsigned init_count, start_count, fail_init, fail_start;

rt_err_t rt_thread_init(rt_thread_t thread, const char *name, void (*entry)(void *),
                        void *argument, void *stack, rt_uint32_t size,
                        rt_uint8_t priority, rt_uint32_t slice)
{
    unsigned i = init_count++;
    assert(i < THREADS && start_count == 0 && argument == RT_NULL);
    assert(strcmp(name, expected[i].name) == 0 && entry == expected[i].entry);
    assert(size == expected[i].bytes && priority == expected[i].priority && slice == 1);
    assert(((uintptr_t)stack & 7U) == 0U);
    for (unsigned n = 0; n < i; ++n) {
        assert(thread != initialized[n]);
        assert((uintptr_t)stack + size <= stacks[n] ||
               stacks[n] + expected[n].bytes <= (uintptr_t)stack);
    }
    initialized[i] = thread;
    stacks[i] = (uintptr_t)stack;
    return init_count == fail_init ? -RT_ERROR : RT_EOK;
}

rt_err_t rt_thread_startup(rt_thread_t thread)
{
    assert(init_count == THREADS && start_count < THREADS);
    assert(initialized[start_count] == thread);
    ++start_count;
    return start_count == fail_start ? -RT_ERROR : RT_EOK;
}

int main(void)
{
    fail_init = THREADS;
    assert(app_threads_register() == -RT_ERROR && init_count == THREADS && start_count == 0);
    fail_init = 0;
    init_count = 0;
    fail_start = 1;
    assert(app_threads_register() == RT_EOK && init_count == THREADS && start_count == 0);
    assert(app_threads_start() == -RT_ERROR && start_count == 1);
    fail_start = 0;
    init_count = start_count = 0;
    assert(app_threads_register() == RT_EOK && init_count == THREADS && start_count == 0);
    assert(app_threads_start() == RT_EOK && start_count == THREADS);
    printf("PASS: %d static entries, distinct aligned stacks, priorities, slices and fail-fast startup\n", THREADS);
    return 0;
}
