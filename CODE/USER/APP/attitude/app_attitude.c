#include "app_attitude.h"

#include <errno.h>
#include <math.h>
#include <string.h>

/* 机体 X/Y/Z 分别取带符号的传感器轴，需实机确认。 */
static const attitude_config_t attitude_config = {
    .mount_axes = {1, 2, 3},
    .mount_verified = false,
    .tilt_limit_verified = false,
    .motion_min_up_z = .70f
};

enum { SAMPLE_MAX_MS=8, INIT_WINDOW_MS=350, ASSOCIATE_MS=3 };
static int attitude_read(attitude_t *self, void *buf, size_t size);
static const attitude_ops_t attitude_ops = { .read = attitude_read };
static attitude_t attitude;

static attitude_start_fn lower_start;
static attitude_poll_fn lower_poll;
static attitude_stats_fn lower_stats;
static attitude_safety_fn notify_motor;
static uint32_t (*lower_clock_ms)(void);
static uint32_t (*lower_cycles)(void);

static void wake(void) { rt_event_send(&attitude.runtime.events, 1U); }
static void delay(uint32_t ms) { rt_thread_mdelay((rt_int32_t)ms); }

bool app_attitude_register(attitude_start_fn start, attitude_poll_fn poll, attitude_stats_fn stats,
                           attitude_safety_fn safety, uint32_t (*clock_ms)(void),
                           uint32_t (*cycles)(void), uint32_t core_hz)
{
    if (!start || !poll || !stats || !safety || !clock_ms || !cycles || core_hz == 0U) return false;
    attitude.ops = &attitude_ops;
    attitude.manager.config = &attitude_config;
    attitude.runtime.core_hz = core_hz;
    lower_start = start;
    lower_poll = poll;
    lower_stats = stats;
    notify_motor = safety;
    lower_clock_ms = clock_ms;
    lower_cycles = cycles;
    return rt_event_init(&attitude.runtime.events, "bmi088", RT_IPC_FLAG_PRIO) == RT_EOK;
}

static void transform(const int8_t axes[3], float out[3], const float sensor[3])
{
    for (unsigned i=0;i<3;++i) {
        int8_t axis=axes[i];
        out[i]=axis<0 ? -sensor[-axis-1] : sensor[axis-1];
    }
}

static void clear_window(attitude_manager_t *s)
{
    s->n_gyro=s->n_accel=0;
    memset(s->sum_gyro,0,sizeof(s->sum_gyro));
    memset(s->sum_accel,0,sizeof(s->sum_accel));
}

static float norm(const float v[3])
{
    return sqrtf(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]);
}

static void try_initialize(attitude_manager_t *s, const bmi088_sample_t *sample)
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

static void process(attitude_manager_t *s, const bmi088_sample_t *sample, uint32_t core_hz)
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
        transform(s->config->mount_axes,o->gyro,sample->value);
        s->gyro_cycles=sample->cycles;
        o->gyro_ms=sample->ms;
        s->gyro_saturated=sample->saturated;
        o->gyro_valid=!sample->saturated;
        ++o->gyro_samples;
    } else {
        /* DRDY 序号按传感器递增。先去重，再发布或参与初始化。
         * 短间隔同时检查 DWT 边沿，长间隔允许 DWT 多次回绕。 */
        uint32_t advance=sample->sequence-s->accel_sequence;
        uint32_t ms=sample->ms-o->accel_ms;
        uint32_t cycles=sample->cycles-s->accel_cycles;
        if (o->accel_samples && (!advance || advance>=0x80000000U ||
                              ms>=0x80000000U ||
                              (ms<=SAMPLE_MAX_MS && (!cycles || cycles>=0x80000000U)))) {
            ++s->accel_discarded;
            return;
        }
        s->accel_sequence=sample->sequence;
        memcpy(o->raw_accel,sample->value,sizeof(o->raw_accel));
        transform(s->config->mount_axes,o->accel,sample->value);
        s->accel_cycles=sample->cycles;
        s->accel_pending=true;
        o->temperature=sample->temperature;
        o->accel_ms=sample->ms;
        s->accel_saturated=sample->saturated;
        o->accel_valid=!sample->saturated;
        if (o->accel_samples != UINT32_MAX) ++o->accel_samples;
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
        !eskf_predict(&s->filter,o->gyro,(float)gap/(float)core_hz)) {
        s->filter.valid=false;
        ++o->resets;
    }
    /* 每个加速度样本配对其边沿当时或之后的第一次预测。 */
    uint32_t age=s->gyro_cycles-s->accel_cycles;
    if (s->filter.valid && s->accel_pending && age<0x80000000U) {
        s->accel_pending=false;
        if (age <= (core_hz/1000U)*ASSOCIATE_MS && o->accel_valid) {
            if (eskf_accel(&s->filter,o->accel)==ESKF_ACCEPTED) ++o->updates;
            else ++o->rejections;
        } else {
            ++o->accel_late;
        }
    }
}

static void publish(attitude_manager_t *s, uint32_t cycles)
{
    uint32_t now=lower_clock_ms();
    app_attitude_snapshot_t *o=&s->out;
    o->gyro_age_ms=o->gyro_samples ? now-o->gyro_ms : UINT32_MAX;
    o->accel_age_ms=o->accel_samples ? now-o->accel_ms : UINT32_MAX;
    bmi088_stats_t status=lower_stats();
    o->gyro_valid=o->gyro_age_ms<=SAMPLE_MAX_MS && !s->gyro_saturated && status.status==BMI088_RUNNING;
    o->accel_valid=o->accel_age_ms<=SAMPLE_MAX_MS && !s->accel_saturated && status.status==BMI088_RUNNING;
    if (!o->gyro_valid || !o->accel_valid) {
        if (s->filter.valid) ++o->resets;
        s->filter.valid=false;
        s->accel_pending=false;
        clear_window(s);
    }
    o->eskf_valid=s->filter.valid;
    o->mount_verified=s->config->mount_verified;
    o->status=status.status;
    o->spi_errors=status.spi_error;
    o->spi_timeouts=status.timeouts;
    memcpy(o->drdy,status.drdy,sizeof(o->drdy));
    memcpy(o->lost,status.lost,sizeof(o->lost));
    memcpy(o->quaternion,s->filter.q,sizeof(o->quaternion));
    memcpy(o->bias,s->filter.bias,sizeof(o->bias));
    eskf_gravity(&s->filter,o->gravity_body);
    o->tilt_fault=o->eskf_valid && s->config->mount_verified && s->config->tilt_limit_verified &&
                  -o->gravity_body[2]<s->config->motion_min_up_z;
    for (unsigned i=0;i<6;++i) o->covariance[i]=s->filter.P[i][i];
    o->dt=s->filter.dt;
    o->nis=s->filter.nis;
    o->innovation=s->filter.innovation;
    o->accel_norm=s->filter.accel_norm;
    o->r_scale=s->filter.r_scale;
    o->correction=s->filter.update;
    /* 运动许可要求数据新鲜、安装已确认。单次拒绝加速度观测不撤销许可。 */
    uint32_t older=o->gyro_age_ms>=o->accel_age_ms ? o->gyro_ms : o->accel_ms;
    notify_motor(older,o->eskf_valid && o->gyro_valid && o->accel_valid &&
                      o->mount_verified && !o->tilt_fault);
    o->work_cycles=lower_cycles()-cycles;
    rt_enter_critical();
    s->published=*o;
    rt_exit_critical();
}

void app_attitude_thread(void *parameter)
{
    (void)parameter;
    attitude_manager_t *state = &attitude.manager;
    eskf_reset(&state->filter,eskf_default);
    if (!lower_start(delay,wake)) {
        publish(state,lower_cycles());
        for (;;) rt_thread_mdelay(1000);
    }
    for (;;) {
        uint32_t cycles=lower_cycles();
        bmi088_sample_t sample;
        if (lower_poll(&sample)) process(state, &sample, attitude.runtime.core_hz);
        publish(state,cycles);
        rt_uint32_t event;
        rt_event_recv(&attitude.runtime.events,1U,RT_EVENT_FLAG_OR|RT_EVENT_FLAG_CLEAR,2,&event);
    }
}

static int attitude_read(attitude_t *self, void *buf, size_t size)
{
    if (!buf || size != sizeof(app_attitude_snapshot_t)) return -EINVAL;
    rt_enter_critical();
    app_attitude_snapshot_t out=self->manager.published;
    uint32_t now=lower_clock_ms();
    rt_exit_critical();
    out.gyro_age_ms=out.gyro_samples ? now-out.gyro_ms : UINT32_MAX;
    out.accel_age_ms=out.accel_samples ? now-out.accel_ms : UINT32_MAX;
    out.gyro_valid &= out.gyro_age_ms<=SAMPLE_MAX_MS;
    out.accel_valid &= out.accel_age_ms<=SAMPLE_MAX_MS;
    out.eskf_valid &= out.gyro_valid && out.accel_valid;
    memcpy(buf, &out, sizeof(out));
    return (int)size;
}

int app_attitude_read(void *buf, size_t size)
{
    return attitude.ops->read(&attitude, buf, size);
}
