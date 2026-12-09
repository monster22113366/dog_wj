#include "app_remote.h"

#include "app_motor.h"
#include "main.h"

#include <rtthread.h>
#include <string.h>

static struct rt_event events;
static app_remote_snapshot_t published;
app_remote_snapshot_t app_remote_o01;

static void wake(void) { rt_event_send(&events, 1U); }

bool app_remote_init(void)
{
    if (rt_event_init(&events,"sbus",RT_IPC_FLAG_PRIO)!=RT_EOK) return false;
    sbus_uart_init(wake);
    return true;
}

static void safety(const remote_state_t *s)
{
    app_motor_remote(s->mode,s->stamp,s->valid && s->verified,s->estop && s->verified);
}

void app_remote_thread(void *parameter)
{
    (void)parameter;
    sbus_parser_t parser={0};
    remote_state_t remote={0};
    for (;;) {
        bool broken;
        uint32_t rx_ms=0;
        uint8_t bytes[SBUS_UART_CAPACITY];
        size_t n=sbus_uart_read(bytes,&broken,&rx_ms);
        if (broken) {
            parser.used=0;
            remote_expire(&remote,&remote_config,HAL_GetTick(),true);
            safety(&remote);
        }
        for (size_t i=0; i<n; ++i) {
            sbus_frame_t f;
            if (sbus_feed(&parser,bytes[i],&f)) {
                remote_decode(&remote,&remote_config,&f,rx_ms);
                safety(&remote); /* SD bypasses the ordinary mode stability window. */
            }
        }
        uint32_t now=HAL_GetTick();
        remote_expire(&remote,&remote_config,now,false);
        safety(&remote);
        sbus_uart_stats_t uart=sbus_uart_stats();
        app_remote_snapshot_t out={
            .sample_ms=remote.stamp, .age_ms=remote.valid_frames ? now-remote.stamp : UINT32_MAX,
            .good=remote.valid_frames, .lost_frames=remote.lost_frames,.failsafe_frames=remote.failsafe_frames,
            .bad=parser.bad,.bytes=uart.bytes,.idle=uart.idle,.half=uart.half,.full=uart.full,
            .uart_errors=uart.errors,.overwritten=uart.overwritten,.vx_ref=remote.vx_ref,.mode=remote.mode,
            .valid=remote.valid,.connected=remote.connected,.estop=remote.estop,.lost=remote.lost,
            .failsafe=remote.failsafe,.verified=remote_config.verified,
        };
        memcpy(out.channels,remote.channels,sizeof(out.channels));
        rt_enter_critical();
        published=out;
        rt_exit_critical();
        rt_uint32_t event;
        rt_event_recv(&events,1U,RT_EVENT_FLAG_OR|RT_EVENT_FLAG_CLEAR,5,&event);
    }
}

app_remote_snapshot_t app_remote_snapshot(void)
{
    rt_enter_critical();
    app_remote_snapshot_t out=published;
    uint32_t now=HAL_GetTick();
    rt_exit_critical();
    out.age_ms=out.good ? now-out.sample_ms : UINT32_MAX;
    if (out.age_ms>remote_config.timeout_ms) {
        out.valid=0;
        out.vx_ref=0;
    }
    return out;
}

void app_remote_observe(void) { app_remote_o01=app_remote_snapshot(); }
