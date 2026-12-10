#ifndef APP_THREAD_H
#define APP_THREAD_H

#include <rtthread.h>

#define THREAD(id, entry, bytes, priority, slice, memory) void entry(void *argument);
#include "app_thread.def"
#undef THREAD

typedef struct {
    struct rt_thread *thread;
    const char *name;
    void (*entry)(void *);
    rt_uint8_t *stack;
    rt_uint32_t size;
    rt_uint8_t priority;
    rt_uint32_t slice;
} app_thread_resource_t;

/* 在内核初始化之后、首次上下文切换之前调用。 */
rt_err_t app_threads_register(void);
rt_err_t app_threads_start(void);

#endif
