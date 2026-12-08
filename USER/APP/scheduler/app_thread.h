#ifndef APP_THREAD_H
#define APP_THREAD_H

#include <rtthread.h>

#define THREAD(id, entry, bytes, priority, slice, memory) void entry(void *argument);
#include "app_thread.def"
#undef THREAD

/* Call after kernel initialization and before the first context switch. */
rt_err_t app_threads_prepare(void);

#endif
