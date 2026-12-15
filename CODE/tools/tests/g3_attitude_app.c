#include <assert.h>
#include <stdio.h>
#include "app_attitude.c"

uint32_t SystemCoreClock=1000000;
static uint32_t time_us;
static bool motion_permission;
static bmi088_status_t driver_status=BMI088_RUNNING;

uint32_t dwt_get_cycles(void){return time_us;}
uint32_t dwt_elapsed_cycles(uint32_t begin){return time_us-begin;}
uint32_t HAL_GetTick(void){return time_us/1000U;}
bmi088_stats_t bmi088_stats(void){return (bmi088_stats_t){.status=driver_status};}
static bool mock_start(void (*delay)(uint32_t), void (*wake)(void))
{ (void)delay; (void)wake; return true; }
static bool mock_poll(bmi088_sample_t *sample) { (void)sample; return false; }
int rt_event_init(struct rt_event *e, const char *n, int flag)
{ (void)n; (void)flag; e->flags=0; return RT_EOK; }
void rt_enter_critical(void){}
void rt_exit_critical(void){}
void app_motor_attitude(uint32_t tick,bool ready){assert(HAL_GetTick()-tick<1000);motion_permission=ready;}

static void mount_axes_test(void){
 for(int axis=0;axis<3;axis++)for(int sign=-1;sign<=1;sign+=2){
  float raw[3]={0},body[3];raw[axis]=sign;transform(attitude_config.mount_axes,body,raw);
  for(int k=0;k<3;k++)assert(body[k]==raw[k]);
 }
 assert(!attitude_config.mount_verified);
 puts("PASS MC02 mount identity maps both signs of every accel/gyro axis, hardware unverified");
}
int main(void)
{mount_axes_test();
    assert(app_attitude_register(mock_start, mock_poll, bmi088_stats, app_motor_attitude,
                                 HAL_GetTick, dwt_get_cycles, SystemCoreClock));
    assert(app_attitude_read(NULL, sizeof(app_attitude_snapshot_t)) == -EINVAL);
    attitude_manager_t *app=&attitude.manager;
    eskf_reset(&app->filter,eskf_default);
    uint32_t gyro=0,accel=0;
    for (time_us=0;time_us<=525000;time_us+=250) {
        if (time_us%1000==0) {
            bmi088_sample_t s={.value={.012f,-.009f,.018f},.cycles=time_us,.ms=HAL_GetTick(),
                               .sequence=++gyro,.sensor=BMI088_GYRO};
            process(app,&s,attitude.runtime.core_hz);
        }
        if (time_us%1250==0) {
            bmi088_sample_t s={.value={0,0,ESKF_G},.temperature=27,.cycles=time_us,.ms=HAL_GetTick(),
                               .sequence=++accel,.sensor=BMI088_ACCEL};
            process(app,&s,attitude.runtime.core_hz);
        }
        publish(app,time_us);
    }
    app_attitude_snapshot_t at;
    assert(app_attitude_read(&at,sizeof(at)) == (int)sizeof(at));
    assert(at.eskf_valid && at.gyro_valid && at.accel_valid && !motion_permission);
    assert(at.updates>100 && at.updates<at.accel_samples && at.rejections==0);
    assert(fabsf(at.gravity_body[2]+1)<1e-5f && fabsf(at.bias[0]-.012f)<1e-5f);
    assert(at.gyro_samples==526 && at.accel_samples==421 && at.temperature==27);
    unsigned prior=at.updates;
    uint32_t now=(time_us/1000+1)*1000;
    for (;time_us<now+3000;time_us+=250) {
        if (time_us%1000==0) {
            bmi088_sample_t s={.value={.012f,-.009f,.018f},.cycles=time_us,.ms=HAL_GetTick(),
                               .sequence=++gyro,.sensor=BMI088_GYRO};
            process(app,&s,attitude.runtime.core_hz);
        }
    }
    publish(app,time_us);
    assert(app->published.updates==prior);
    time_us+=9000;
    publish(app,time_us);
    assert(!app->published.eskf_valid && !app->published.accel_valid && !app->published.gyro_valid);
    driver_status=BMI088_DMA_LOCKED;
    publish(app,time_us);
    assert(app->published.status==BMI088_DMA_LOCKED && !motion_permission);
    puts("PASS attitude APP: asynchronous 1000/800 samples, stationary bias, once-only corrections, body gravity, age and DMA health");
}
