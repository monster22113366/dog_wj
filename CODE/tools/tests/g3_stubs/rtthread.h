#ifndef G3_FAKE_RT_H
#define G3_FAKE_RT_H
#include <stdint.h>
typedef uint32_t rt_tick_t;
typedef uint32_t rt_uint32_t;
typedef uint8_t rt_uint8_t;
typedef uintptr_t rt_base_t;
typedef int rt_err_t;
struct rt_event { unsigned flags; };
#define RT_TICK_PER_SECOND 1000U
#define RT_EOK 0
#define RT_IPC_FLAG_PRIO 0
#define RT_EVENT_FLAG_OR 1
#define RT_EVENT_FLAG_CLEAR 2
#define RT_WAITING_FOREVER (-1)
rt_tick_t rt_tick_get(void);
int rt_thread_delay_until(rt_tick_t *,rt_tick_t);
int rt_thread_mdelay(int32_t);
int rt_thread_delay(rt_tick_t);
typedef int32_t rt_int32_t;
void rt_enter_critical(void);
void rt_exit_critical(void);
int rt_event_init(struct rt_event *,const char *,int);
int rt_event_send(struct rt_event *,rt_uint32_t);
int rt_event_recv(struct rt_event *,rt_uint32_t,int,int,rt_uint32_t *);
#endif
