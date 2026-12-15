#include <assert.h>
#include <setjmp.h>
#include <stdio.h>

#include "rtthread.h"
void rt_system_timer_init(void);
void rt_system_scheduler_init(void);
void rt_thread_idle_init(void);
void Error_Handler(void);

#include "app_init.c"

enum {
    RTT=1, TELEMETRY, TIMER, SCHED, BMI088, IM6014, MOTOR, ATTITUDE, REMOTE, CONTROL, OBSERVER,
    RS485, SBUS, THREAD_REGISTER, THREAD_START, IDLE, START
};
static unsigned seen, fail;
static jmp_buf finished;
uint32_t SystemCoreClock = 550000000U;

static bool step(unsigned expected)
{
    assert(++seen == expected);
    return seen != fail;
}

void rtt_transport_register(void) { step(RTT); }
bool telemetry_register(telemetry_write_t write, void *context, uint32_t (*cycles)(void), uint32_t hz)
{
    assert(write == rtt_transport_write && !context && cycles == dwt_get_cycles && hz == SystemCoreClock);
    return step(TELEMETRY);
}
void rt_system_timer_init(void) { step(TIMER); }
void rt_system_scheduler_init(void) { step(SCHED); }
void bmi088_register(void) { step(BMI088); }
void rt_thread_idle_init(void) { step(IDLE); }
void Error_Handler(void) { longjmp(finished, 1); }
_Noreturn void bsp_rtos_start(void) { step(START); longjmp(finished, 2); }

uint32_t HAL_GetTick(void) { return 0; }
uint32_t rt_tick_get(void) { return 19; }
uint32_t dwt_get_cycles(void) { return 0; }
float dwt_cycles_to_us(uint32_t cycles) { return (float)cycles; }

#define UNUSED(x) (void)(x)
bool rtt_transport_write(void *c, const uint8_t *b, size_t n)
{ UNUSED(c); UNUSED(b); UNUSED(n); return true; }
rtt_transport_stats_t rtt_transport_stats(void) { return (rtt_transport_stats_t){0}; }
bool rs485_begin(unsigned c, const uint8_t *b, size_t t, size_t r)
{ UNUSED(c); UNUSED(b); UNUSED(t); UNUSED(r); return true; }
wire_result_t rs485_take(unsigned c, uint8_t *b, size_t n, bool *t)
{ UNUSED(c); UNUSED(b); UNUSED(n); UNUSED(t); return WIRE_PENDING; }
void rs485_cancel(unsigned c) { UNUSED(c); }
void rs485_reject_response(unsigned c) { UNUSED(c); }
bool rs485_ready(unsigned c) { UNUSED(c); return true; }
wire_status_t rs485_status(unsigned c) { UNUSED(c); return WIRE_IDLE; }
uint32_t rs485_rx_ms(unsigned c) { UNUSED(c); return 0; }
bool im6014_begin(unsigned c, const uint8_t b[IM6014_REQUEST_SIZE]) { UNUSED(c); UNUSED(b); return true; }
wire_result_t im6014_take(unsigned c, uint8_t id, im6014_feedback_t *f,
                          im6014_decode_t *d, bool *t, uint32_t *ms)
{ UNUSED(c); UNUSED(id); UNUSED(f); UNUSED(d); UNUSED(t); UNUSED(ms); return WIRE_PENDING; }
void im6014_cancel(unsigned c) { UNUSED(c); }
wire_status_t im6014_status(unsigned c, bool *r)
{ UNUSED(c); UNUSED(r); return WIRE_IDLE; }
void app_motor_bus_notify(void) {}
void app_motor_attitude(uint32_t ms, bool valid) { UNUSED(ms); UNUSED(valid); }
void app_motor_remote(uint8_t mode, uint32_t ms, bool valid, bool estop)
{ UNUSED(mode); UNUSED(ms); UNUSED(valid); UNUSED(estop); }
bool bmi088_start(void (*delay)(uint32_t), void (*notify)(void))
{ UNUSED(delay); UNUSED(notify); assert(false); return false; }
bool bmi088_poll(bmi088_sample_t *sample) { UNUSED(sample); return false; }
bmi088_stats_t bmi088_stats(void) { return (bmi088_stats_t){0}; }
size_t sbus_uart_read(uint8_t b[SBUS_UART_CAPACITY], bool *d, uint32_t *ms)
{ UNUSED(b); UNUSED(d); UNUSED(ms); return 0; }
sbus_uart_stats_t sbus_uart_stats(void) { return (sbus_uart_stats_t){0}; }
void app_remote_notify(void) {}
int app_motor_read(void *b, size_t n) { UNUSED(b); return (int)n; }
int app_attitude_read(void *b, size_t n) { UNUSED(b); return (int)n; }
int app_remote_read(void *b, size_t n) { UNUSED(b); return (int)n; }

bool im6014_register(im6014_wire_begin_fn begin, im6014_wire_take_fn take,
                     im6014_wire_action_fn cancel, im6014_wire_action_fn reject,
                     im6014_wire_ready_fn ready, im6014_wire_status_fn status,
                     im6014_wire_rx_ms_fn rx_ms)
{
    assert(begin == rs485_begin && take == rs485_take && cancel == rs485_cancel);
    assert(reject == rs485_reject_response && ready == rs485_ready);
    assert(status == rs485_status && rx_ms == rs485_rx_ms);
    return step(IM6014);
}
bool app_motor_register(motor_begin_fn begin, motor_take_fn take, motor_cancel_fn cancel,
                        motor_status_fn status, uint32_t (*ms)(void),
                        uint32_t (*cycles)(void), float (*to_us)(uint32_t))
{
    assert(begin == im6014_begin && take == im6014_take && cancel == im6014_cancel);
    assert(status == im6014_status && ms == HAL_GetTick && cycles == dwt_get_cycles && to_us == dwt_cycles_to_us);
    return step(MOTOR);
}
bool app_attitude_register(attitude_start_fn start, attitude_poll_fn poll, attitude_stats_fn stats,
                           attitude_safety_fn safety, uint32_t (*ms)(void),
                           uint32_t (*cycles)(void), uint32_t hz)
{
    assert(start == bmi088_start && poll == bmi088_poll && stats == bmi088_stats);
    assert(safety == app_motor_attitude && ms == HAL_GetTick && cycles == dwt_get_cycles && hz == SystemCoreClock);
    return step(ATTITUDE);
}
bool app_remote_register(remote_read_stream_fn read, remote_stream_stats_fn stats,
                         remote_safety_fn safety, uint32_t (*ms)(void))
{
    assert(read == sbus_uart_read && stats == sbus_uart_stats);
    assert(safety == app_motor_remote && ms == HAL_GetTick);
    return step(REMOTE);
}
void telemetry_poll(uint32_t releases, uint16_t up_free, uint32_t now_ms)
{
    UNUSED(releases); UNUSED(up_free); UNUSED(now_ms);
    assert(false);
}
bool app_control_register(control_read_fn a,control_read_fn r,uint32_t(*ms)(void),uint32_t(*cycles)(void)){assert(a==app_attitude_read && r==app_remote_read && ms==HAL_GetTick && cycles==dwt_get_cycles);return step(CONTROL);}
void app_motor_bind_control(motor_control_fn f){assert(f==app_control_step);}
void app_control_step(const motor_output_t*m,uint32_t e,bool p,motor_target_t*t){UNUSED(m);UNUSED(e);UNUSED(p);UNUSED(t);}
int app_control_read(void*b,size_t s){UNUSED(b);return s;}
bool app_observer_register(int (*control_read)(void*,size_t),int (*motor)(void *, size_t), int (*attitude)(void *, size_t),
                           int (*remote)(void *, size_t), rtt_transport_stats_t (*stats)(void),
                           void (*advance)(uint32_t, uint16_t, uint32_t),
                           uint32_t (*ms)(void), uint32_t (*cycles)(void), uint32_t hz)
{
    assert(control_read==app_control_read);
    assert(motor == app_motor_read && attitude == app_attitude_read && remote == app_remote_read);
    assert(stats == rtt_transport_stats && advance == telemetry_poll);
    assert(ms == HAL_GetTick && cycles == dwt_get_cycles && hz == SystemCoreClock);
    return step(OBSERVER);
}
bool rs485_register(void (*wake)(void), uint32_t (*ms)(void))
{
    assert(wake == app_motor_bus_notify && ms() == rt_tick_get());
    return step(RS485);
}
bool sbus_uart_register(void (*wake)(void))
{
    assert(wake == app_remote_notify);
    return step(SBUS);
}
rt_err_t app_threads_register(void) { return step(THREAD_REGISTER) ? RT_EOK : -1; }
rt_err_t app_threads_start(void) { return step(THREAD_START) ? RT_EOK : -1; }

static void boot(unsigned failure)
{
    seen = 0;
    fail = failure;
    int result = setjmp(finished);
    if (!result) app_init_start();
    assert(seen == (failure ? failure : START));
    assert(result == (failure ? 1 : 2));
}

int main(void)
{
    boot(0);
    boot(TELEMETRY);
    for (unsigned failure=IM6014; failure<=SBUS; ++failure) boot(failure);
    boot(THREAD_REGISTER);
    boot(THREAD_START);
    puts("PASS assembly: injected owners, resource order, scheduler start, fail-closed registration/start");
}
