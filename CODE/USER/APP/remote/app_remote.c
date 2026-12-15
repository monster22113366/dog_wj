#include "app_remote.h"

#include <errno.h>
#include <math.h>
#include <string.h>

/* 参考 ET07/RF207S，SC 为档位开关，CH2 为自回中输入。 */
static const remote_config_t remote_config = {
    .mode_channel=4, .estop_channel=8, .speed_channel=1,.height_channel=2,.yaw_channel=0,
    .low=353, .center=1024, .high=1695, .mode_low=700, .mode_high=1350,
    .estop_on=1360, .estop_off=1158, .timeout_ms=100, .stable_frames=3,
    .deadband=.12f, .max_speed=.5f, .speed_sign=1, .verified=false,
};

static float axis(const remote_config_t*c,uint16_t raw,float deadband)
{
    float delta=(float)raw-c->center;
    float norm=delta/(delta<0 ? (float)c->center-c->low : (float)c->high-c->center);
    float amount=fminf(1, fabsf(norm));
    return amount>deadband?copysignf((amount-deadband)/(1-deadband),norm):0;
}

static void remote_decode(remote_state_t *s, const remote_config_t *c, const sbus_frame_t *f, uint32_t ms)
{
    memcpy(s->channels, f->ch, sizeof(s->channels));
    s->verified=c->verified;
    s->connected=true;
    s->any_ms=ms;
    s->lost=f->lost;
    s->failsafe=f->failsafe;
    s->lost_frames += f->lost;
    s->failsafe_frames += f->failsafe;
    if (f->lost || f->failsafe) {
        s->valid=false;
        s->stable=0;
        s->vx_ref=s->height_axis=s->yaw_axis=0;
        return;
    }

    uint16_t kill=f->ch[c->estop_channel];
    if (kill>=c->estop_on) s->estop=true;
    else if (kill<=c->estop_off) s->estop=false;

    uint16_t m=f->ch[c->mode_channel];
    uint8_t candidate=m<c->mode_low ? 0U : m<c->mode_high ? 1U : 2U;
    if (s->candidate!=candidate) {
        s->candidate=candidate;
        s->stable=0;
    }
    if (s->stable<c->stable_frames) ++s->stable;
    if (s->stable>=c->stable_frames) s->mode=candidate;
    s->stamp=ms;
    ++s->valid_frames;
    s->valid=s->valid || s->stable>=c->stable_frames;
    bool live=s->valid&&!s->estop;
    s->vx_ref=live?c->max_speed*c->speed_sign*axis(c,f->ch[c->speed_channel],c->deadband):0;
    s->height_axis=live?axis(c,f->ch[c->height_channel],0):0;
    s->yaw_axis=live?-axis(c,f->ch[c->yaw_channel],c->deadband):0;
}

static void remote_expire(remote_state_t *s, const remote_config_t *c, uint32_t now, bool stream_error)
{
    if (stream_error || s->valid_frames==0 || now-s->stamp>c->timeout_ms) {
        s->valid=false;
        s->stable=0;
        s->vx_ref=s->height_axis=s->yaw_axis=0;
    }
    if (s->connected && now-s->any_ms>c->timeout_ms) s->connected=false;
}

static int remote_read(remote_t *self, void *buf, size_t size);
static const remote_ops_t remote_ops = { .read = remote_read };
static remote_t remote;

static remote_read_stream_fn lower_read;
static remote_stream_stats_fn lower_stats;
static remote_safety_fn notify_motor;
static uint32_t (*lower_clock_ms)(void);

void app_remote_notify(void) { rt_event_send(&remote.runtime.events, 1U); }

bool app_remote_register(remote_read_stream_fn read, remote_stream_stats_fn stats,
                         remote_safety_fn safety, uint32_t (*clock_ms)(void))
{
    if (!read || !stats || !safety || !clock_ms) return false;
    remote.ops = &remote_ops;
    remote.manager.config = &remote_config;
    lower_read = read;
    lower_stats = stats;
    notify_motor = safety;
    lower_clock_ms = clock_ms;
    return rt_event_init(&remote.runtime.events, "sbus", RT_IPC_FLAG_PRIO) == RT_EOK;
}

static void safety(const remote_state_t *s)
{
    notify_motor(s->mode,s->stamp,s->valid && s->verified,s->estop && s->verified);
}

void app_remote_thread(void *parameter)
{
    (void)parameter;
    remote_manager_t *manager = &remote.manager;
    sbus_parser_t *parser = &manager->parser;
    remote_state_t *state = &manager->state;
    for (;;) {
        bool broken;
        uint32_t rx_ms=0;
        uint8_t bytes[SBUS_UART_CAPACITY];
        size_t n=lower_read(bytes,&broken,&rx_ms);
        if (broken) {
            parser->used=0;
            remote_expire(state,manager->config,lower_clock_ms(),true);
            safety(state);
        }
        for (size_t i=0; i<n; ++i) {
            sbus_frame_t f;
            if (sbus_feed(parser,bytes[i],&f)) {
                remote_decode(state,manager->config,&f,rx_ms);
                safety(state); /* SD 急停跳过普通模式稳定窗口。 */
            }
        }
        uint32_t now=lower_clock_ms();
        remote_expire(state,manager->config,now,false);
        safety(state);
        sbus_uart_stats_t uart=lower_stats();
        app_remote_snapshot_t out={
            .sample_ms=state->stamp, .age_ms=state->valid_frames ? now-state->stamp : UINT32_MAX,
            .good=state->valid_frames, .lost_frames=state->lost_frames,.failsafe_frames=state->failsafe_frames,
            .bad=parser->bad,.bytes=uart.bytes,.idle=uart.idle,.half=uart.half,.full=uart.full,
            .uart_errors=uart.errors,.overwritten=uart.overwritten,.vx_ref=state->vx_ref,.height_axis=state->height_axis,.yaw_axis=state->yaw_axis,.mode=state->mode,
            .valid=state->valid,.connected=state->connected,.estop=state->estop,.lost=state->lost,
            .failsafe=state->failsafe,.verified=manager->config->verified,
        };
        memcpy(out.channels,state->channels,sizeof(out.channels));
        rt_enter_critical();
        manager->published=out;
        rt_exit_critical();
        rt_uint32_t event;
        rt_event_recv(&remote.runtime.events,1U,RT_EVENT_FLAG_OR|RT_EVENT_FLAG_CLEAR,5,&event);
    }
}

static int remote_read(remote_t *self, void *buf, size_t size)
{
    if (!buf || size != sizeof(app_remote_snapshot_t)) return -EINVAL;
    rt_enter_critical();
    app_remote_snapshot_t out=self->manager.published;
    uint32_t now=lower_clock_ms();
    rt_exit_critical();
    out.age_ms=out.good ? now-out.sample_ms : UINT32_MAX;
    if (out.age_ms>self->manager.config->timeout_ms) {
        out.valid=0;
        out.vx_ref=0;
    }
    memcpy(buf, &out, sizeof(out));
    return (int)size;
}

int app_remote_read(void *buf, size_t size)
{
    return remote.ops->read(&remote, buf, size);
}
