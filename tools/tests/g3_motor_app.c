#include <assert.h>
#include <setjmp.h>
#include <stdio.h>

#ifndef G4_PRODUCTION_FIXTURE
#define G2_SELF_TEST 1
#endif
#include "app_motor.c"

typedef struct {
    bool busy, cancelled, complete, locked;
    unsigned started, cancels;
    uint8_t frame[IM6014_REQUEST_SIZE];
    uint32_t rx;
    uint8_t reply_fault;
    uint16_t reply_position;
    bool reply_stop, force_timeout;
} fake_bus_t;
static fake_bus_t ports[MOTOR_BUSES];
static uint32_t tick, cycles;
static rt_base_t irq;
#ifdef G4_TEST_FIXTURE
static bool usb_loss_race;
#endif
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
#ifdef G4_TEST_FIXTURE
    if (usb_loss_race) {
        usb_loss_race = false;
        app_motor_network_link(0);
    }
#endif
    rt_base_t old=irq;irq=1;return old;
}
void rt_hw_interrupt_enable(rt_base_t level) { irq=level; }
uint32_t dwt_get_cycles(void) { return ++cycles; }
uint32_t dwt_elapsed_cycles(uint32_t start) { return ++cycles-start; }
float dwt_cycles_to_us(uint32_t delta) { return (float)delta; }

bool rs485_ready(unsigned channel) {
    fake_bus_t *bus = &ports[channel];
    return !bus->busy && !bus->locked; }
wire_status_t rs485_status(unsigned channel)
{
    fake_bus_t *bus = &ports[channel];
    return bus->locked ? WIRE_LOCKED : bus->busy ? WIRE_ACTIVE : WIRE_IDLE;
}
uint32_t rs485_rx_ms(unsigned channel) {
    fake_bus_t *bus = &ports[channel];
    return bus->rx; }
bool rs485_begin(unsigned channel,const uint8_t *tx,size_t n,size_t rx)
{
    fake_bus_t *bus = &ports[channel];
    assert(!bus->busy && irq && n==20 && rx==26);
    bus->busy=true;
    ++bus->started;
    memcpy(bus->frame,tx,n);
    return true;
}
static unsigned frame_mode(const fake_bus_t *bus) { return (bus->frame[2]>>4)&7U; }
static int frame_torque(const fake_bus_t *bus)
{
    unsigned u=bus->frame[4]+256U*bus->frame[5];
    return u<=32767U ? (int)u : (int)u-65536;
}

wire_result_t rs485_take(unsigned channel,uint8_t *r,size_t size,bool *tx_complete)
{
    fake_bus_t *bus = &ports[channel];
    if (!bus->complete && !bus->cancelled) return WIRE_PENDING;
    bus->busy=false;
    if (bus->cancelled) {
        bus->cancelled=false;
        *tx_complete=false;
        return WIRE_CANCELLED;
    }
    if (bus->force_timeout) {
        bus->force_timeout = bus->complete = false;
        *tx_complete = true;
        return WIRE_TIMEOUT;
    }
    assert(size==26);
    memset(r,0,size);
    r[0]=0xfc;r[1]=0xee;r[2]=bus->frame[2] & (bus->reply_stop ? 0x0f : 0x7f);
    r[3]=20;r[4]=30;r[5]=96;
    r[10]=(uint8_t)bus->reply_position;r[11]=(uint8_t)(bus->reply_position>>8);
    r[14]=bus->reply_fault;
    uint32_t crc=im6014_crc32(r+2,5);
    for (unsigned i=0;i<4;++i) r[22+i]=(uint8_t)(crc>>(8*i));
    *tx_complete=true;bus->complete=false;bus->rx=tick;
    return WIRE_RECEIVED;
}
void rs485_cancel(unsigned channel) {
    fake_bus_t *bus = &ports[channel];
    assert(bus->busy); bus->cancelled=true; ++bus->cancels; }
void rs485_reject_response(unsigned channel) {
    fake_bus_t *bus = &ports[channel];
    (void)bus; assert(false); }
bool g2_test_protocol(void) { return true; }
static bool app_motor_target(motor_mode_t mode, const float *q, uint32_t reference_age_ms, bool enable)
{
    app_motor_request_t r = { .mode=mode, .enable=enable, .reference_age_ms=reference_age_ms };
    if (q) memcpy(r.q, q, sizeof(r.q));
    return app_motor_write(&r, sizeof(r)) == (int)sizeof(r);
}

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
static const motor_profile_t fixture_profile={
    .rs485_verified=true,.control_verified=true,.feedback_age_ms=6,.stable_ms=10,
    .fold_timeout_ms=30,.crouch_ms=100,.foc_enter_ms=40,.fold_speed=.05f,.fold_motion=.02f,
    .driver_max_c=80,.winding_max_c=105,.voltage_min=25,.voltage_max=55,
    .joint={J(0,0,1,.098f),J(0,1,1,.3f),J(0,2,1,.3f),J(0,3,1,.3f),J(0,4,1,.3f),J(0,5,1,.3f),
            J(1,0,-1,.3f),J(1,1,1,.3f),J(1,2,1,.3f),J(1,3,1,.3f),J(1,4,1,.3f),J(1,5,1,.3f)},
    .leg={LEG,LEG,LEG,LEG},
};

/* 旧 ACTIVE 专项用例以同拍到达的全轴反馈推进新增切换阶段。 */
static void cycle(void)
{
    one_cycle=true;
    if (!setjmp(published_once)) app_motor_control_thread(NULL);
    one_cycle=false;
    if (motor.manager.published.state == MOTOR_ENTER_FOC) {
        for (unsigned i=0; i<MOTOR_COUNT; ++i) {
            im6014_feedback_t reply = motor.manager.feedback[i].value;
            reply.mode = IM6014_FOC;
            motor_bus_t transaction = {.sent_entry = true, .tx_epoch = motor.runtime.stop_epoch};
            apply_feedback(i, &reply, tick, &transaction);
        }
        uint32_t stop = motor.runtime.published_stop;
        bool pending_mailbox = mailbox;
        mailbox = false;
        control_step(&stop);
        mailbox = pending_mailbox;
    }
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
    memset(&motor.manager.local,0,sizeof motor.manager.local);
    memset(ports,0,sizeof ports);
    memset(motor.runtime.buses,0,sizeof motor.runtime.buses);
    memset(motor.manager.feedback,0,sizeof motor.manager.feedback);
    memset(&motor.manager.published,0,sizeof motor.manager.published);
    motor.runtime.stop_epoch=motor.runtime.published_stop=0;
    motor.manager.pending_target=motor.manager.pending_fold=false;
    motor.manager.foc_seen=0;
    motor.runtime.emergency_input=false;
    motor.runtime.scanned=0;
    memset(motor.runtime.bus_stats,0,sizeof motor.runtime.bus_stats);
    assert(im6014_register(rs485_begin, rs485_take, rs485_cancel, rs485_reject_response,
                            rs485_ready, rs485_status, rs485_rx_ms));
    assert(app_motor_register(im6014_begin, im6014_take, im6014_cancel, im6014_status,
                              HAL_GetTick, dwt_get_cycles, dwt_cycles_to_us));
    motor_policy_init(&motor.manager.policy, &fixture_profile);
    assert(motor.manager.policy.verified);
    im6014_feedback_t stopped={.mode=IM6014_STOP,.voltage=48,.driver_c=20,.winding_c=20};
    for (unsigned i=0;i<MOTOR_COUNT;++i) motor_feedback_update(&motor.manager.feedback[i],&stopped,tick,true,&fixture_profile,i);
    motor.manager.stop_confirmed=0xfff;
    motor.manager.policy.output.calibrated=true;
    motor.manager.policy.healthy=true;
    motor.manager.policy.healthy_since=tick-12;
}

static void mailbox_test(uint32_t start,bool tick_between)
{
    prime(start);
    app_motor_remote(1,tick,true,false);
    mailbox=true;bump=tick_between;enqueued=false;
    cycle();
    assert(enqueued && motor.manager.published.mode==MOTOR_STAND);
    assert(motor.manager.requested.accepted_ms==start+(tick_between ? 1U : 0U));
    assert(motor.manager.published.sample_ms==motor.manager.requested.accepted_ms && !motor.manager.pending_target);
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
    assert(motor.manager.published.mode==mode && motor.runtime.stop_epoch==motor.runtime.published_stop);
}

static void assert_stop(const fake_bus_t *bus)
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
    assert(!app_motor_target(MOTOR_CROUCH,NULL,0,false) && motor.runtime.stop_epoch==1U);
    bus_pass();
    assert_stop(&ports[0]);
    assert_stop(&ports[1]);
    cycle();
    assert(motor.manager.published.mode==MOTOR_DISABLE);

    active_mode(MOTOR_MOTION,1300);
    app_motor_remote(0,tick,true,false);
    assert(app_motor_target(MOTOR_CROUCH,NULL,0,false));
    cycle();
    assert(motor.manager.published.mode==MOTOR_CROUCH && motor.manager.published.crouch_needs_attitude && motor.runtime.stop_epoch==0U);
    app_motor_attitude(tick,false);
    assert(motor.runtime.stop_epoch==1U && motor.runtime.published_stop==0U);
    bus_pass();
    assert_stop(&ports[0]);
    assert_stop(&ports[1]);
    app_motor_attitude(tick,true);
    app_motor_remote(2,tick,true,false);
    cycle();
    assert(motor.manager.published.mode==MOTOR_DISABLE);
    assert(!motor.manager.published.crouch_needs_attitude && !motor.manager.pending_target);

    active_mode(MOTOR_MOTION,1400);
    app_motor_remote(0,tick,true,false);
    cycle();
    assert(motor.manager.published.crouch_needs_attitude);
    /* 在生产编码已完成、begin 即将屏蔽中断时撤销姿态许可。 */
    attitude_race=true;
    assert(service_bus(0,1,false,false));
    assert(!attitude_race && motor.runtime.stop_epoch==1U && !ports[0].started && !ports[1].started);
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
        assert(local_limit(&motor,MOTOR_CROUCH,tick)==MOTOR_LIMIT_IMU);
        uint32_t epoch=motor.runtime.stop_epoch;
        bus_pass();
        assert(motor.runtime.stop_epoch==epoch+1);
        assert(ports[0].cancels==1 && ports[1].cancels==1);
        assert_stop(&ports[1]);
        if (locked) {
            assert(ports[0].started==1 && motor.runtime.bus_stats[0].recovery==WIRE_LOCKED);
        } else {
            assert_stop(&ports[0]);
        }
    }

    active_mode(MOTOR_MOTION,1550);
    app_motor_remote(0,tick,true,false);
    cycle();
    im6014_feedback_t running={.mode=IM6014_FOC,.voltage=48,.driver_c=20,.winding_c=20};
    for (unsigned elapsed=0;elapsed<=fixture_profile.crouch_ms;elapsed+=MOTOR_PERIOD_MS) {
        tick+=MOTOR_PERIOD_MS;
        app_motor_attitude(tick,true);
        app_motor_remote(0,tick,true,false);
        for (unsigned i=0;i<MOTOR_COUNT;++i) {
            motor_feedback_update(&motor.manager.feedback[i],&running,tick,false,&fixture_profile,i);
        }
        cycle();
    }
    assert(motor.manager.published.state==MOTOR_HOLD_FOLD && motor.manager.published.crouch_needs_attitude);
    app_motor_attitude(tick,false);
    bus_pass();
    assert_stop(&ports[0]);
    assert_stop(&ports[1]);

    active_mode(MOTOR_STAND,1600);
    app_motor_attitude(tick,false);
    bus_pass();
    assert(motor.runtime.stop_epoch==0U && frame_mode(&ports[0])==IM6014_FOC);
    app_motor_remote(0,tick,true,false);
    cycle();
    app_motor_attitude(tick,false);
    assert(motor.manager.published.mode==MOTOR_CROUCH && !motor.manager.published.crouch_needs_attitude && motor.runtime.stop_epoch==0U);
    assert(local_limit(&motor,MOTOR_CROUCH,tick)==0U);
}

int main(void)
{
    mailbox_test(100,false);
    mailbox_test(200,true);
    mailbox_test(UINT32_MAX,true);

    prime(300);
    float q[MOTOR_COUNT]={.02f};
    assert(app_motor_write(NULL, sizeof(app_motor_request_t)) == -EINVAL);
    assert(app_motor_write(q, sizeof(q)) == -EINVAL);
    assert(!app_motor_target(MOTOR_STAND,q,0,true));
    app_motor_remote(2,tick,true,false);
    assert(!app_motor_target(MOTOR_MOTION,q,0,true)); /* IMU uninitialized. */
    app_motor_attitude(tick,true);
    assert(!app_motor_target(MOTOR_MOTION,q,41,true));
    assert(app_motor_target(MOTOR_MOTION,q,40,true));
    app_motor_remote(2,tick,false,false);
    app_motor_remote(2,tick,true,false);
    cycle();
    assert(motor.manager.published.mode==MOTOR_DISABLE && !motor.manager.pending_target);
    assert(!app_motor_target(MOTOR_CROUCH,NULL,0,true));

    prime(500);
    app_motor_remote(1,tick,true,false);
    assert(app_motor_target(MOTOR_STAND,q,0,true));
    cycle();
    assert(motor.manager.published.mode==MOTOR_STAND);
    motor.manager.published.rotor_tau[FR_ROLL]=.098f/fixture_profile.joint[FR_ROLL].ratio;
    motor.manager.published.rotor_tau[RL_ROLL]=-.3f/fixture_profile.joint[RL_ROLL].ratio;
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
    assert(motor.manager.published.mode==MOTOR_DISABLE);

    prime(530);
    app_motor_remote(1,tick,true,false);
    assert(app_motor_target(MOTOR_STAND,q,0,true)); cycle();
    assert(service_bus(0,1,false,false));
    ports[0].complete=false;
    ports[0].locked=true;
    app_motor_remote(1,tick,true,true);
    assert(!service_bus(0,2,true,true));
    assert(service_bus(1,2,true,true) && frame_mode(&ports[1])==IM6014_STOP);
    assert(ports[0].started==1 && motor.runtime.bus_stats[0].recovery==WIRE_LOCKED);

    prime(550);
    app_motor_remote(1,tick,true,false);
    assert(app_motor_target(MOTOR_STAND,q,0,true)); cycle();
    app_motor_remote(0,tick,true,false);
    cycle();
    assert(motor.manager.published.mode==MOTOR_CROUCH && motor.manager.published.state==MOTOR_CROUCHING);
    assert(service_bus(0,1,false,false) && frame_mode(&ports[0])==IM6014_FOC);

    prime(601);
    app_motor_remote(1,tick,true,false);
    assert(app_motor_target(MOTOR_STAND,q,0,true));
    cycle();
    race=true;
    assert(service_bus(0,1,false,false));
    assert(!ports[0].started && motor.runtime.stop_epoch!=motor.runtime.published_stop);

    prime(900);
    app_motor_remote(2,tick,true,false);
    app_motor_attitude(tick,true);
    assert(app_motor_target(MOTOR_MOTION,q,0,true));
    cycle();
    assert(motor.manager.published.mode==MOTOR_MOTION);
    tick+=9;
    assert(!app_motor_target(MOTOR_MOTION,q,0,false));
    app_motor_attitude(tick,false);
    cycle();
    assert(motor.manager.published.mode==MOTOR_DISABLE && (motor.manager.published.reason&MOTOR_LIMIT_IMU));

    prime(1100);
    motor.manager.published.sample_ms=1096;
    motor.manager.published.feedback_mask=0;
    app_motor_observation_t app_motor_observation;
    assert(app_motor_read(&app_motor_observation, sizeof(app_motor_observation)) > 0);
    assert(app_motor_observation.raw_observed_ms==1100 && app_motor_observation.control_sample_ms==1096);
    assert(app_motor_observation.raw_usable==0xfff && app_motor_observation.valid==0);
    puts("PASS actual motor APP: snapshot clock/mailbox wrap, local permission, stale attitude, two STOP frames, SD race, epoch and O01 domains");
    attitude_stop_tests();
    puts("PASS Motion-to-Crouch: pre/post publication, serialized frame veto, in-flight cancellation, locked bus, no automatic restart, independent Stand");
    return 0;
}
