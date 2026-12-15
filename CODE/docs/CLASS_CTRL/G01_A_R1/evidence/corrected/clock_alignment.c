#include "app_control.h"
#include "app_attitude.h"
#include "app_remote.h"
#include "dw_ctrl.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static app_attitude_snapshot_t imu;
static app_remote_snapshot_t rc;
static uint32_t hal;

static uint32_t rt_current;
rt_tick_t rt_tick_get(void){return rt_current;}
rt_base_t rt_hw_interrupt_disable(void){return 0;}
void rt_hw_interrupt_enable(rt_base_t l){(void)l;}
void rt_enter_critical(void) {}
void rt_exit_critical(void) {}
static uint32_t read_clock(void) { return hal; }
static uint32_t read_cycles(void) { return 0; }
static int read_attitude(void *dst, size_t n) {
    assert(n == sizeof imu); memcpy(dst, &imu, n); return (int)n;
}
static int read_remote(void *dst, size_t n) {
    assert(n == sizeof rc); memcpy(dst, &rc, n); return (int)n;
}
static app_control_snapshot_t run_sample(motor_output_t *m, unsigned rt,
                                        unsigned hh, unsigned gyro,
                                        dw_mode mode,
                                        bool *enabled) {
    motor_target_t out;
    m->sample_ms = rt;

    hal = hh;rt_current=rt+(hh-(rt+500));
    imu.gyro_ms = imu.accel_ms = gyro;
    rc.sample_ms = 599;
    rc.mode = mode;
    app_control_step(m, 7, true, &out);
    app_control_snapshot_t snap;
    assert(app_control_read(&snap,sizeof snap)==sizeof snap);
    *enabled = out.enable;
    printf("RT=%u HAL=%u Gyro=%u dt_us=%u stage=%u enabled=%u health=%u reason=0x%x\n",
           rt, hh, gyro, snap.dt_us, snap.stage, *enabled, snap.health, snap.reason);
    return snap;
}
static void run_case(bool delayed) {
    printf("%s\n", delayed ? "SysTick between Motor anchor and Control snapshot" : "control case");
    assert(app_control_register(read_attitude, read_remote, read_clock, read_cycles));
    imu = (app_attitude_snapshot_t){.gyro_valid=1,.accel_valid=1,.eskf_valid=1,
             .mount_verified=1,.quaternion={1},.accel={0,0,9.81f}};
    rc = (app_remote_snapshot_t){.valid=1,.verified=1};
    motor_output_t m = {.joint_mask=0xfff};
    for (size_t l=0; l<4; ++l)
        memcpy(m.q+3*l,dw_default_params.robot.fold,3*sizeof(float));
    bool on;
    run_sample(&m,100,600,599,DW_DISABLED,&on);
    assert(!on);
    run_sample(&m,102,602,601,DW_STAND,&on);
    assert(on);
    app_control_snapshot_t x=run_sample(&m,104,604+delayed,601,DW_STAND,&on);
    assert(on && x.health != DW_FAULT);
    assert(app_control_read(NULL,sizeof x)<0 && app_control_read(&x,sizeof x-1)<0);
}
int main(void) { run_case(false); run_case(true); }
