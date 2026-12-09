#include "app_attitude.h"

#include "app_motor.h"
#include "bmi088.h"
#include "dwt.h"
#include "eskf.h"
#include "main.h"

#include <math.h>
#include <rtthread.h>
#include <string.h>

/* Signed 1-based sensor axes for body X/Y/Z. Calibrate the actual installation. */
static const int8_t mount_axes[3]={1,2,3};
static const bool mount_verified=false;
static const bool tilt_limit_verified=false;
static const float motion_min_up_z=.70f; /* Candidate cos(tilt), disabled until the envelope is measured. */

enum { SAMPLE_MAX_MS=8, INIT_WINDOW_MS=350, ASSOCIATE_MS=3 };
typedef struct {
    eskf_t filter;
    app_attitude_snapshot_t out;
    uint32_t gyro_cycles, accel_cycles, init_start, n_gyro, n_accel;
    float sum_gyro[3], sum_accel[3];
    bool accel_pending, gyro_saturated, accel_saturated;
} attitude_t;

static struct rt_event events;
static app_attitude_snapshot_t published;
app_attitude_snapshot_t app_attitude_o01;

static void wake(void) { rt_event_send(&events,1U); }
static void delay(uint32_t ms) { rt_thread_mdelay((rt_int32_t)ms); }

bool app_attitude_init(void)
{
    return rt_event_init(&events,"bmi088",RT_IPC_FLAG_PRIO)==RT_EOK;
}

static void transform(float out[3],const float sensor[3])
{
    for (unsigned i=0;i<3;++i) {
        int8_t axis=mount_axes[i];
        out[i]=axis<0 ? -sensor[-axis-1] : sensor[axis-1];
    }
}

static void clear_window(attitude_t *s)
{
    s->n_gyro=s->n_accel=0;
    memset(s->sum_gyro,0,sizeof(s->sum_gyro));
    memset(s->sum_accel,0,sizeof(s->sum_accel));
}

static float norm(const float v[3])
{
    return sqrtf(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]);
}

static void try_initialize(attitude_t *s, const bmi088_sample_t *sample)
{
    app_attitude_snapshot_t *o=&s->out;
    if (!o->gyro_valid || !o->accel_valid || norm(o->gyro)>.12f ||
        fabsf(norm(o->accel)-ESKF_G)>.70f) {
        clear_window(s);
        return;
    }

    if (s->n_gyro+s->n_accel==0) s->init_start=sample->ms;
    bool gyro=sample->sensor==BMI088_GYRO;
    uint32_t *n=gyro ? &s->n_gyro : &s->n_accel;
    float *sum=gyro ? s->sum_gyro : s->sum_accel;
    const float *v=gyro ? o->gyro : o->accel;
    if (*n != 0) {
        float difference[3];
        for (unsigned i=0;i<3;++i) difference[i]=v[i]-sum[i]/(float)*n;
        if (norm(difference) > (gyro ? .055f : .55f)) {
            clear_window(s);
            return;
        }
    }
    ++*n;
    for (unsigned i=0;i<3;++i) sum[i]+=v[i];
    if (sample->ms-s->init_start>=INIT_WINDOW_MS && s->n_gyro>=300 && s->n_accel>=230) {
        float avg_g[3],avg_a[3];
        for (unsigned i=0;i<3;++i) {
            avg_g[i]=s->sum_gyro[i]/(float)s->n_gyro;
            avg_a[i]=s->sum_accel[i]/(float)s->n_accel;
        }
        eskf_start(&s->filter,avg_a,avg_g);
        s->accel_pending=false;
        clear_window(s);
    }
}

static void process(attitude_t *s,const bmi088_sample_t *sample)
{
    app_attitude_snapshot_t *o=&s->out;
    uint32_t gap=sample->cycles-s->gyro_cycles;
    if (sample->sensor==BMI088_GYRO) {
        if (o->gyro_samples && (gap==0 || sample->ms-o->gyro_ms>10U)) {
            s->filter.valid=false;
            clear_window(s);
            ++o->resets;
        }
        memcpy(o->raw_gyro,sample->value,sizeof(o->raw_gyro));
        transform(o->gyro,sample->value);
        s->gyro_cycles=sample->cycles;
        o->gyro_ms=sample->ms;
        s->gyro_saturated=sample->saturated;
        o->gyro_valid=!sample->saturated;
        ++o->gyro_samples;
    } else {
        memcpy(o->raw_accel,sample->value,sizeof(o->raw_accel));
        transform(o->accel,sample->value);
        s->accel_cycles=sample->cycles;
        s->accel_pending=true;
        o->temperature=sample->temperature;
        o->accel_ms=sample->ms;
        s->accel_saturated=sample->saturated;
        o->accel_valid=!sample->saturated;
        ++o->accel_samples;
    }
    if (sample->saturated) {
        s->filter.valid=false;
        clear_window(s);
        ++o->resets;
        return;
    }
    if (!s->filter.valid) {
        try_initialize(s,sample);
        return;
    }
    if (sample->sensor==BMI088_GYRO &&
        !eskf_predict(&s->filter,o->gyro,(float)gap/(float)SystemCoreClock)) {
        s->filter.valid=false;
        ++o->resets;
    }
    /* Associate each accel with the first prediction at or after that edge. */
    uint32_t age=s->gyro_cycles-s->accel_cycles;
    if (s->filter.valid && s->accel_pending && age<0x80000000U) {
        s->accel_pending=false;
        if (age <= (SystemCoreClock/1000U)*ASSOCIATE_MS && o->accel_valid) {
            if (eskf_accel(&s->filter,o->accel)==ESKF_ACCEPTED) ++o->updates;
            else ++o->rejections;
        } else {
            ++o->accel_late;
        }
    }
}

static void publish(attitude_t *s, uint32_t cycles)
{
    uint32_t now=HAL_GetTick();
    app_attitude_snapshot_t *o=&s->out;
    o->gyro_age_ms=o->gyro_samples ? now-o->gyro_ms : UINT32_MAX;
    o->accel_age_ms=o->accel_samples ? now-o->accel_ms : UINT32_MAX;
    bmi088_stats_t status=bmi088_stats();
    o->gyro_valid=o->gyro_age_ms<=SAMPLE_MAX_MS && !s->gyro_saturated && status.status==BMI088_RUNNING;
    o->accel_valid=o->accel_age_ms<=SAMPLE_MAX_MS && !s->accel_saturated && status.status==BMI088_RUNNING;
    if (!o->gyro_valid || !o->accel_valid) {
        if (s->filter.valid) ++o->resets;
        s->filter.valid=false;
        s->accel_pending=false;
        clear_window(s);
    }
    o->eskf_valid=s->filter.valid;
    o->mount_verified=mount_verified;
    o->status=status.status;
    o->spi_errors=status.spi_error;
    o->spi_timeouts=status.timeouts;
    memcpy(o->drdy,status.drdy,sizeof(o->drdy));
    memcpy(o->lost,status.lost,sizeof(o->lost));
    memcpy(o->quaternion,s->filter.q,sizeof(o->quaternion));
    memcpy(o->bias,s->filter.bias,sizeof(o->bias));
    eskf_gravity(&s->filter,o->gravity_body);
    o->tilt_fault=o->eskf_valid && mount_verified && tilt_limit_verified &&
                  -o->gravity_body[2]<motion_min_up_z;
    for (unsigned i=0;i<6;++i) o->covariance[i]=s->filter.P[i][i];
    o->dt=s->filter.dt;
    o->nis=s->filter.nis;
    o->innovation=s->filter.innovation;
    o->accel_norm=s->filter.accel_norm;
    o->r_scale=s->filter.r_scale;
    o->correction=s->filter.update;
    /* Freshness and installation gate G3 motion. Rejected accel updates alone do not. */
    uint32_t older=o->gyro_age_ms>=o->accel_age_ms ? o->gyro_ms : o->accel_ms;
    app_motor_attitude(older,o->eskf_valid && o->gyro_valid && o->accel_valid &&
                      o->mount_verified && !o->tilt_fault);
    o->work_cycles=dwt_elapsed_cycles(cycles);
    rt_enter_critical();
    published=*o;
    rt_exit_critical();
}

void app_attitude_thread(void *parameter)
{
    (void)parameter;
    static attitude_t state;
    eskf_reset(&state.filter,eskf_default);
    if (!bmi088_start(delay,wake)) {
        publish(&state,dwt_get_cycles());
        for (;;) rt_thread_mdelay(1000);
    }
    for (;;) {
        uint32_t cycles=dwt_get_cycles();
        bmi088_sample_t sample;
        if (bmi088_poll(&sample)) process(&state,&sample);
        publish(&state,cycles);
        rt_uint32_t event;
        rt_event_recv(&events,1U,RT_EVENT_FLAG_OR|RT_EVENT_FLAG_CLEAR,2,&event);
    }
}

app_attitude_snapshot_t app_attitude_snapshot(void)
{
    rt_enter_critical();
    app_attitude_snapshot_t out=published;
    uint32_t now=HAL_GetTick();
    rt_exit_critical();
    out.gyro_age_ms=out.gyro_samples ? now-out.gyro_ms : UINT32_MAX;
    out.accel_age_ms=out.accel_samples ? now-out.accel_ms : UINT32_MAX;
    out.gyro_valid &= out.gyro_age_ms<=SAMPLE_MAX_MS;
    out.accel_valid &= out.accel_age_ms<=SAMPLE_MAX_MS;
    out.eskf_valid &= out.gyro_valid && out.accel_valid;
    return out;
}

void app_attitude_observe(void)
{
    app_attitude_o01=app_attitude_snapshot();
    float *q=app_attitude_o01.quaternion;
    float w=q[0], x=q[1], y=q[2], z=q[3];
    app_attitude_o01.euler[0]=atan2f(2*(w*x+y*z),1-2*(x*x+y*y));
    app_attitude_o01.euler[1]=asinf(fminf(1,fmaxf(-1,2*(w*y-z*x))));
    app_attitude_o01.euler[2]=atan2f(2*(w*z+x*y),1-2*(y*y+z*z));
}
