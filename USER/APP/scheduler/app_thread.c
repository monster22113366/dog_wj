#include "app_thread.h"

#define STACK_AXI
#define STACK_DTCM __attribute__((section(".dtcm_bss.app_stack")))
#define THREAD(id, entry, bytes, priority, slice, memory)                          \
    _Static_assert((bytes) % 8 == 0, #id " stack alignment");                       \
    _Static_assert((priority) < RT_THREAD_PRIORITY_MAX - 1, #id " priority");      \
    _Static_assert((slice) > 0, #id " time slice");                                \
    static struct rt_thread id##_thread;                                         \
    _Alignas(8) static rt_uint8_t id##_stack[bytes] STACK_##memory;
#include "app_thread.def"
#undef THREAD

static const struct {
    struct rt_thread *thread;
    const char *name;
    void (*entry)(void *);
    rt_uint8_t *stack;
    rt_uint32_t size;
    rt_uint8_t priority;
    rt_uint32_t slice;
} app_threads[] = {
#define THREAD(id, entry, bytes, priority, slice, memory) \
    { &id##_thread, #id, entry, id##_stack, sizeof(id##_stack), priority, slice },
#include "app_thread.def"
#undef THREAD
};

rt_err_t app_threads_prepare(void)
{
    for (rt_size_t i = 0; i < sizeof(app_threads) / sizeof(app_threads[0]); ++i) {
        rt_err_t result = rt_thread_init(app_threads[i].thread, app_threads[i].name,
                                        app_threads[i].entry, RT_NULL, app_threads[i].stack,
                                        app_threads[i].size, app_threads[i].priority, app_threads[i].slice);
        if (result != RT_EOK) {
            return result;
        }
    }
    for (rt_size_t i = 0; i < sizeof(app_threads) / sizeof(app_threads[0]); ++i) {
        rt_err_t result = rt_thread_startup(app_threads[i].thread);
        if (result != RT_EOK) {
            return result;
        }
    }
    return RT_EOK;
}
