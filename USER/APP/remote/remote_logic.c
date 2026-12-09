#include "remote_logic.h"

#include <math.h>
#include <string.h>

/* ET07/RF207S reference. SC is a detented switch there; CH2 is the centering input. */
const remote_config_t remote_config = {
    .mode_channel=4, .estop_channel=8, .speed_channel=1,
    .low=353, .center=1024, .high=1695, .mode_low=700, .mode_high=1350,
    .estop_on=1360, .estop_off=1158, .timeout_ms=100, .stable_frames=3,
    .deadband=.12f, .max_speed=.5f, .speed_sign=1, .verified=false,
};

void remote_decode(remote_state_t *s, const remote_config_t *c, const sbus_frame_t *f, uint32_t ms)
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
        s->vx_ref=0;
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
    float delta=(float)f->ch[c->speed_channel]-c->center;
    float norm=delta/(delta<0 ? (float)c->center-c->low : (float)c->high-c->center);
    float amount=fminf(1, fabsf(norm));
    s->vx_ref=s->valid && !s->estop && amount>c->deadband ?
              c->speed_sign * copysignf((amount-c->deadband)/(1-c->deadband)*c->max_speed,norm) : 0;
}

void remote_expire(remote_state_t *s, const remote_config_t *c, uint32_t now, bool stream_error)
{
    if (stream_error || s->valid_frames==0 || now-s->stamp>c->timeout_ms) {
        s->valid=false;
        s->stable=0;
        s->vx_ref=0;
    }
    if (s->connected && now-s->any_ms>c->timeout_ms) s->connected=false;
}
