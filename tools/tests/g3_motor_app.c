#include <assert.h>
#include <setjmp.h>
#include <stdio.h>

#define G2_SELF_TEST 1
#include "app_motor.c"

struct rs485_bus {
    bool busy, cancelled, complete, locked;
    unsigned started, cancels;
    uint8_t frame[IM6014_REQUEST_SIZE];
    uint32_t rx;
};
static rs485_bus_t ports[MOTOR_BUSES];
static uint32_t tick, cycles;
static rt_base_t irq;
static bool race, attitude_race, mailbox, bump, enqueued, one_cycle, one_bus_pass;
static jmp_buf published_once;
static jmp_buf bus_once;

uint32_t HAL_GetTick(void) { return tick; }
rt_tick_t rt_tick_get(void) { return tick; }
void rt_enter_critical(void) {}
void rt_exit_critical(void) {}
int rt_thread_delay_until(rt_tick_t *prev,rt_tick_t dt) { *prev+=dt; tick=*prev; return 0; }
int rt_event_init(struct rt_event *e,const char *n,int flag)
{
    (void)n; (void)flag; e->flags=0; return 0;
}
int rt_event_send(struct rt_event *e,rt_uint32_t flags)
{
    e->flags|=flags;
    if (one_cycle) longjmp(published_once,1);
    return 0;
}
int rt_event_recv(struct rt_event *e,rt_uint32_t flags,int op,int time,rt_uint32_t *out)
{
    if (one_bus_pass) longjmp(bus_once,1);
    (void)flags;(void)op;(void)time;*out=e->flags;e->flags=0;return 0;
}
rt_base_t rt_hw_interrupt_disable(void)
{
    if (race) {
        race=false;
        app_motor_remote(1,tick,true,true);
        app_motor_remote(1,tick,true,false);
    }
    if (attitude_race) {
        attitude_race=false;
        app_motor_attitude(tick,false);
    }
    rt_base_t old=irq;irq=1;return old;
}
void rt_hw_interrupt_enable(rt_base_t level) { irq=level; }
uint32_t dwt_get_cycles(void) { return ++cycles; }
uint32_t dwt_elapsed_cycles(uint32_t start) { return ++cycles-start; }
float dwt_cycles_to_us(uint32_t delta) { return (float)delta; }

void rs485_init(void (*notify)(void),uint32_t (*ms)(void)) { (void)notify; (void)ms; }
rs485_bus_t *rs485_bus(unsigned i) { return &ports[i]; }
bool rs485_ready(rs485_bus_t *bus) { return !bus->busy && !bus->locked; }
rs485_status_t rs485_status(const rs485_bus_t *bus)
{
    return bus->locked ? RS485_LOCKED : bus->busy ? RS485_ACTIVE : RS485_IDLE;
}
uint32_t rs485_rx_ms(const rs485_bus_t *bus) { return bus->rx; }
bool rs485_begin(rs485_bus_t *bus,const uint8_t *tx,size_t n,size_t rx)
{
    assert(!bus->busy && irq && n==20 && rx==26);
    bus->busy=true;
    ++bus->started;
    memcpy(bus->frame,tx,n);
    return true;
}
static unsigned frame_mode(const rs485_bus_t *bus) { return (bus->frame[2]>>4)&7U; }
static int frame_torque(const rs485_bus_t *bus)
{
    unsigned u=bus->frame[4]+256U*bus->frame[5];
    return u<=32767U ? (int)u : (int)u-65536;
}

rs485_result_t rs485_take(rs485_bus_t *bus,uint8_t *r,size_t size,bool *tx_complete)
{
    if (!bus->complete && !bus->cancelled) return RS485_PENDING;
    bus->busy=false;
    if (bus->cancelled) {
        bus->cancelled=false;
        *tx_complete=false;
        return RS485_CANCELLED;
    }
    assert(size==26);
    memset(r,0,size);
    r[0]=0xfc;r[1]=0xee;r[2]=bus->frame[2]&0x7f;r[3]=20;r[4]=30;r[5]=96;
    uint32_t crc=im6014_crc32(r+2,5);
    for (unsigned i=0;i<4;++i) r[22+i]=(uint8_t)(crc>>(8*i));
    *tx_complete=true;bus->complete=false;bus->rx=tick;
    return RS485_RECEIVED;
}
void rs485_cancel(rs485_bus_t *bus) { assert(bus->busy); bus->cancelled=true; ++bus->cancels; }
void rs485_reject_response(rs485_bus_t *bus) { (void)bus; assert(false); }
bool g2_test_protocol(void) { return true; }
void g2_test_poll(void)
{
    if (!mailbox) return;
    float q[MOTOR_COUNT]={.03f};
    if (bump) ++tick;
    enqueued=app_motor_target(MOTOR_STAND,q,40,true);
}

#define J(bus_,id_,sign_,cap_) {.bus=bus_,.id=id_,.sign=sign_,.ratio=38.0f/3.0f,.kp=10,.kd=1, \
 .torque_limit=cap_,.speed_limit=3,.target_rate=2,.angle={-.5f,.6f,-.6f,.7f}}
#define LEG {1,1,{-.5f,.4f,-.7f,.5f}}
const motor_profile_t motor_profile={
    .rs485_verified=true,.control_verified=true,.feedback_age_ms=6,.stable_ms=10,
    .fold_timeout_ms=30,.crouch_ms=100,.fold_speed=.05f,.fold_motion=.02f,
    .driver_max_c=80,.winding_max_c=105,.voltage_min=25,.voltage_max=55,
    .joint={J(0,0,1,.098f),J(0,1,1,.3f),J(0,2,1,.3f),J(0,3,1,.3f),J(0,4,1,.3f),J(0,5,1,.3f),
            J(1,0,-1,.3f),J(1,1,1,.3f),J(1,2,1,.3f),J(1,3,1,.3f),J(1,4,1,.3f),J(1,5,1,.3f)},
    .leg={LEG,LEG,LEG,LEG},
};

static void cycle(void)
{
    one_cycle=true;
    if (!setjmp(published_once)) app_motor_control_thread(NULL);
    one_cycle=false;
}

static void bus_pass(void)
{
    one_bus_pass=true;
    if (!setjmp(bus_once)) app_motor_bus_thread(NULL);
    one_bus_pass=false;
}

static void prime(uint32_t start)
{
    tick=start;
    memset(&local,0,sizeof local);
    memset(ports,0,sizeof ports);
    memset(motors,0,sizeof motors);
    memset(feedback,0,sizeof feedback);
    memset(&published,0,sizeof published);
    stop_epoch=published_stop=0;
    pending_target=pending_fold=false;
    emergency_input=false;
    scanned=0;
    memset(bus_stats,0,sizeof bus_stats);
    assert(app_motor_init() && policy.verified);
    im6014_feedback_t stopped={.mode=IM6014_STOP,.voltage=48,.driver_c=20,.winding_c=20};
    for (unsigned i=0;i<MOTOR_COUNT;++i) motor_feedback_update(&feedback[i],&stopped,tick,true,&motor_profile,i);
    stop_confirmed=0xfff;
    policy.output.calibrated=true;
    policy.healthy=true;
    policy.healthy_since=tick-12;
}

static void mailbox_test(uint32_t start,bool tick_between)
{
    prime(start);
    app_motor_remote(1,tick,true,false);
    mailbox=true;bump=tick_between;enqueued=false;
    cycle();
    assert(enqueued && published.mode==MOTOR_STAND);
    assert(requested.accepted_ms==start+(tick_between ? 1U : 0U));
    assert(published.sample_ms==requested.accepted_ms && !pending_target);
    mailbox=false;
}

static void active_mode(motor_mode_t mode, uint32_t start)
{
    prime(start);
    float q[MOTOR_COUNT]={.02f};
    app_motor_remote((uint8_t)mode,tick,true,false);
    if (mode==MOTOR_MOTION) app_motor_attitude(tick,true);
    assert(app_motor_target(mode,q,0,true));
    cycle();
    assert(published.mode==mode && stop_epoch==published_stop);
}

static void assert_stop(const rs485_bus_t *bus)
{
    assert(bus->started && frame_mode(bus)==IM6014_STOP && frame_torque(bus)==0);
    const uint8_t *packet=bus->frame;
    uint32_t crc=im6014_crc32(packet,4);
    for (unsigned i=0;i<4;++i) assert(packet[16+i]==(uint8_t)(crc>>(8*i)));
}

static void attitude_stop_tests(void)
{
    active_mode(MOTOR_MOTION,1200);
    app_motor_attitude(tick,false);
    app_motor_remote(0,tick,true,false);
    assert(!app_motor_target(MOTOR_CROUCH,NULL,0,false) && stop_epoch==1U);
    bus_pass();
    assert_stop(&ports[0]);
    assert_stop(&ports[1]);
    cycle();
    assert(published.mode==MOTOR_DISABLE);

    active_mode(MOTOR_MOTION,1300);
    app_motor_remote(0,tick,true,false);
    assert(app_motor_target(MOTOR_CROUCH,NULL,0,false));
    cycle();
    assert(published.mode==MOTOR_CROUCH && published.crouch_needs_attitude && stop_epoch==0U);
    app_motor_attitude(tick,false);
    assert(stop_epoch==1U && published_stop==0U);
    bus_pass();
    assert_stop(&ports[0]);
    assert_stop(&ports[1]);
    app_motor_attitude(tick,true);
    app_motor_remote(2,tick,true,false);
    cycle();
    assert(published.mode==MOTOR_DISABLE);
    assert(!published.crouch_needs_attitude && !pending_target);

    active_mode(MOTOR_MOTION,1400);
    app_motor_remote(0,tick,true,false);
    cycle();
    assert(published.crouch_needs_attitude);
    /* 在生产编码已完成、begin 即将屏蔽中断时撤销姿态许可。 */
    attitude_race=true;
    assert(service_bus(0,1,false,false));
    assert(!attitude_race && stop_epoch==1U && !ports[0].started && !ports[1].started);
    bus_pass();
    assert_stop(&ports[0]);
    assert_stop(&ports[1]);

    for (unsigned locked=0;locked<2;++locked) {
        active_mode(MOTOR_MOTION,1500);
        app_motor_remote(0,tick,true,false);
        cycle();
        bus_pass();
        assert(frame_mode(&ports[0])==IM6014_FOC && frame_mode(&ports[1])==IM6014_FOC);
        tick+=MOTOR_ATTITUDE_MS+1;
        ports[0].locked=locked!=0;
        /* 有效位尚在，但样本已过期。实际总线发送前的检查仍必须拦截。 */
        assert(local_limit(MOTOR_CROUCH,tick)==MOTOR_LIMIT_IMU);
        uint32_t epoch=stop_epoch;
        bus_pass();
        assert(stop_epoch==epoch+1);
        assert(ports[0].cancels==1 && ports[1].cancels==1);
        assert_stop(&ports[1]);
        if (locked) {
            assert(ports[0].started==1 && bus_stats[0].recovery==RS485_LOCKED);
        } else {
            assert_stop(&ports[0]);
        }
    }

    active_mode(MOTOR_MOTION,1550);
    app_motor_remote(0,tick,true,false);
    cycle();
    im6014_feedback_t running={.mode=IM6014_FOC,.voltage=48,.driver_c=20,.winding_c=20};
    for (unsigned elapsed=0;elapsed<=motor_profile.crouch_ms;elapsed+=MOTOR_PERIOD_MS) {
        tick+=MOTOR_PERIOD_MS;
        app_motor_attitude(tick,true);
        app_motor_remote(0,tick,true,false);
        for (unsigned i=0;i<MOTOR_COUNT;++i) {
            motor_feedback_update(&feedback[i],&running,tick,false,&motor_profile,i);
        }
        cycle();
    }
    assert(published.state==MOTOR_HOLD_FOLD && published.crouch_needs_attitude);
    app_motor_attitude(tick,false);
    bus_pass();
    assert_stop(&ports[0]);
    assert_stop(&ports[1]);

    active_mode(MOTOR_STAND,1600);
    app_motor_attitude(tick,false);
    bus_pass();
    assert(stop_epoch==0U && frame_mode(&ports[0])==IM6014_FOC);
    app_motor_remote(0,tick,true,false);
    cycle();
    app_motor_attitude(tick,false);
    assert(published.mode==MOTOR_CROUCH && !published.crouch_needs_attitude && stop_epoch==0U);
    assert(local_limit(MOTOR_CROUCH,tick)==0U);
}

int main(void)
{
    mailbox_test(100,false);
    mailbox_test(200,true);
    mailbox_test(UINT32_MAX,true);

    prime(300);
    float q[MOTOR_COUNT]={.02f};
    assert(!app_motor_target(MOTOR_STAND,q,0,true));
    app_motor_remote(2,tick,true,false);
    assert(!app_motor_target(MOTOR_MOTION,q,0,true)); /* IMU uninitialized. */
    app_motor_attitude(tick,true);
    assert(!app_motor_target(MOTOR_MOTION,q,41,true));
    assert(app_motor_target(MOTOR_MOTION,q,40,true));
    app_motor_remote(2,tick,false,false);
    app_motor_remote(2,tick,true,false);
    cycle();
    assert(published.mode==MOTOR_DISABLE && !pending_target);
    assert(!app_motor_target(MOTOR_CROUCH,NULL,0,true));

    prime(500);
    app_motor_remote(1,tick,true,false);
    assert(app_motor_target(MOTOR_STAND,q,0,true));
    cycle();
    assert(published.mode==MOTOR_STAND);
    published.rotor_tau[FR_ROLL]=.098f/motor_profile.joint[FR_ROLL].ratio;
    published.rotor_tau[RL_ROLL]=-.3f/motor_profile.joint[RL_ROLL].ratio;
    assert(service_bus(0,1,false,false) && service_bus(1,1,false,false));
    assert(frame_mode(&ports[0])==IM6014_FOC && frame_torque(&ports[0])==19);
    assert(frame_mode(&ports[1])==IM6014_FOC && frame_torque(&ports[1])==-60);
    app_motor_remote(1,tick,true,true);
    assert(!app_motor_target(MOTOR_STAND,q,0,true));
    assert(service_bus(0,2,true,true) && service_bus(1,2,true,true));
    assert(frame_mode(&ports[0])==IM6014_STOP && frame_torque(&ports[0])==0);
    assert(frame_mode(&ports[1])==IM6014_STOP && frame_torque(&ports[1])==0);
    app_motor_remote(1,tick,true,false);
    assert(service_bus(0,3,false,true));
    assert(frame_mode(&ports[0])==IM6014_STOP);
    cycle();
    assert(published.mode==MOTOR_DISABLE);

    prime(530);
    app_motor_remote(1,tick,true,false);
    assert(app_motor_target(MOTOR_STAND,q,0,true)); cycle();
    assert(service_bus(0,1,false,false));
    ports[0].complete=false;
    ports[0].locked=true;
    app_motor_remote(1,tick,true,true);
    assert(!service_bus(0,2,true,true));
    assert(service_bus(1,2,true,true) && frame_mode(&ports[1])==IM6014_STOP);
    assert(ports[0].started==1 && bus_stats[0].recovery==RS485_LOCKED);

    prime(550);
    app_motor_remote(1,tick,true,false);
    assert(app_motor_target(MOTOR_STAND,q,0,true)); cycle();
    app_motor_remote(0,tick,true,false);
    cycle();
    assert(published.mode==MOTOR_CROUCH && published.state==MOTOR_CROUCHING);
    assert(service_bus(0,1,false,false) && frame_mode(&ports[0])==IM6014_FOC);

    prime(601);
    app_motor_remote(1,tick,true,false);
    assert(app_motor_target(MOTOR_STAND,q,0,true));
    cycle();
    race=true;
    assert(service_bus(0,1,false,false));
    assert(!ports[0].started && stop_epoch!=published_stop);

    prime(900);
    app_motor_remote(2,tick,true,false);
    app_motor_attitude(tick,true);
    assert(app_motor_target(MOTOR_MOTION,q,0,true));
    cycle();
    assert(published.mode==MOTOR_MOTION);
    tick+=9;
    assert(!app_motor_target(MOTOR_MOTION,q,0,false));
    app_motor_attitude(tick,false);
    cycle();
    assert(published.mode==MOTOR_DISABLE && (published.reason&MOTOR_LIMIT_IMU));

    prime(1100);
    published.sample_ms=1096;
    published.feedback_mask=0;
    app_motor_observe();
    assert(app_motor_observation.raw_observed_ms==1100 && app_motor_observation.control_sample_ms==1096);
    assert(app_motor_observation.raw_usable==0xfff && app_motor_observation.valid==0);
    puts("PASS actual motor APP: snapshot clock/mailbox wrap, local permission, stale attitude, two STOP frames, SD race, epoch and O01 domains");
    attitude_stop_tests();
    puts("PASS Motion-to-Crouch: pre/post publication, serialized frame veto, in-flight cancellation, locked bus, no automatic restart, independent Stand");
}
