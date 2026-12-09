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
void rt_enter_critical(void){}
void rt_exit_critical(void){}
void app_motor_attitude(uint32_t tick,bool ready){assert(HAL_GetTick()-tick<1000);motion_permission=ready;}

int main(void)
{
    attitude_t app={0};
    eskf_reset(&app.filter,eskf_default);
    uint32_t gyro=0,accel=0;
    for (time_us=0;time_us<=525000;time_us+=250) {
        if (time_us%1000==0) {
            bmi088_sample_t s={.value={.012f,-.009f,.018f},.cycles=time_us,.ms=HAL_GetTick(),
                               .sequence=++gyro,.sensor=BMI088_GYRO};
            process(&app,&s);
        }
        if (time_us%1250==0) {
            bmi088_sample_t s={.value={0,0,ESKF_G},.temperature=27,.cycles=time_us,.ms=HAL_GetTick(),
                               .sequence=++accel,.sensor=BMI088_ACCEL};
            process(&app,&s);
        }
        publish(&app,time_us);
    }
    app_attitude_snapshot_t at=app_attitude_snapshot();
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
            process(&app,&s);
        }
    }
    publish(&app,time_us);
    assert(published.updates==prior);
    time_us+=9000;
    publish(&app,time_us);
    assert(!published.eskf_valid && !published.accel_valid && !published.gyro_valid);
    driver_status=BMI088_DMA_LOCKED;
    publish(&app,time_us);
    assert(published.status==BMI088_DMA_LOCKED && !motion_permission);
    puts("PASS attitude APP: asynchronous 1000/800 samples, stationary bias, once-only corrections, body gravity, age and DMA health");
}
