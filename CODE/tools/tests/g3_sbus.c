#include "sbus_uart.h"
#include "app_remote.c"
#include "usart.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <setjmp.h>
#include <string.h>

static DMA_HandleTypeDef dma;
UART_HandleTypeDef huart5={.hdmarx=&dma};
uint32_t irq;
static uint8_t *ring;
static uint32_t tick,wr,wakes;

uint32_t HAL_GetTick(void){return tick;}
HAL_DMA_StateTypeDef HAL_DMA_GetState(DMA_HandleTypeDef *h){return h->state;}
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *h,uint8_t *ptr,uint16_t size)
{
    assert(h==&huart5 && size==128 && (uintptr_t)ptr%32==0);
    wr=0;
    ring=ptr;
    dma.left=128;
    dma.pending_tc=false;
    dma.state=HAL_DMA_STATE_BUSY;
    h->RxState=1;
    return HAL_OK;
}
int HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *h){return h->event;}
static void wake(void){++wakes;}
static void event(int ev){
    huart5.event=ev;
    if (ev==HAL_UART_RXEVENT_TC) dma.pending_tc=false;
    HAL_UARTEx_RxEventCallback(&huart5,128-dma.left);
}
static void write_bytes(const uint8_t *data,unsigned n)
{
    for (unsigned i=0;i<n;++i) {
        ring[wr++%128]=data[i];
        dma.left=128-wr%128;
        if (dma.left==64) event(HAL_UART_RXEVENT_HT);
        if (dma.left==128) dma.pending_tc=true;
    }
}

static jmp_buf remote_pass;
static bool motor_allowed, motor_estop;
int rt_event_init(struct rt_event *e, const char *n, int flag)
{ (void)n; (void)flag; e->flags=0; return RT_EOK; }
int rt_event_send(struct rt_event *e, rt_uint32_t bits) { e->flags|=bits; return RT_EOK; }
int rt_event_recv(struct rt_event *e, rt_uint32_t bits, int op, int timeout, rt_uint32_t *seen)
{
    (void)e; (void)bits; (void)op; (void)seen;
    assert(timeout==5);
    longjmp(remote_pass,1);
}
void rt_enter_critical(void) {}
void rt_exit_critical(void) {}
static void motor_permission(uint8_t mode, uint32_t stamp, bool allowed, bool estop)
{
    (void)mode; (void)stamp;
    motor_allowed=allowed;
    motor_estop=estop;
}
static void process_remote(void)
{
    if (!setjmp(remote_pass)) app_remote_thread(NULL);
}
static void pack(uint8_t *out,const uint16_t *channels,uint8_t flags)
{
    memset(out,0,25);
    out[0]=0x0f;
    uint32_t stream=0;
    unsigned shift=0,pos=1;
    for (unsigned i=0;i<16;++i) {
        stream |= (uint32_t)channels[i]<<shift;
        shift+=11;
        while (shift>=8) {
            out[pos++]=(uint8_t)stream;
            stream>>=8;
            shift-=8;
        }
    }
    assert(pos==23);
    out[23]=flags;
}

int main(void)
{
    uint16_t ch[16]={0,1695,2047,511,1695,818,340,296,353,202,802,1078,61,444,999,2010};
    uint8_t bytes[128], frame[25], actual[80];
    pack(frame,ch,3);
    sbus_frame_t decoded;
    assert(sbus_decode(frame,&decoded) && decoded.ch17 && decoded.ch18);
    assert(!memcmp(ch,decoded.ch,sizeof(ch)));
    assert(!sbus_uart_register(NULL));
    assert(sbus_uart_register(wake));
    bool broken;
    uint32_t received;
    assert(sbus_uart_read(bytes,&broken,&received)==0 && broken);
    memset(actual,0x55,sizeof(actual));
    memcpy(actual+45,frame,25);
    tick=6;
    write_bytes(actual,60);
    event(HAL_UART_RXEVENT_IDLE);
    assert(sbus_uart_read(bytes,&broken,&received)==60 && !broken && received==6);
    sbus_parser_t parser={0};
    for (unsigned i=0;i<60;++i) assert(!sbus_feed(&parser,bytes[i],&decoded));
    tick=14;
    write_bytes(actual+60,20);
    write_bytes(actual,48);
    event(HAL_UART_RXEVENT_IDLE); /* IDLE before DMA TC dispatch at the ring boundary. */
    assert(sbus_uart_read(bytes,&broken,&received)==68 && !broken);
    assert(!memcmp(bytes,actual+60,20) && !memcmp(bytes+20,actual,48));
    unsigned good=0;
    for (unsigned i=0;i<68;++i) good+=sbus_feed(&parser,bytes[i],&decoded);
    assert(good==1);
    event(HAL_UART_RXEVENT_TC);
    tick=17;
    write_bytes(frame,25);
    event(HAL_UART_RXEVENT_IDLE);
    assert(sbus_uart_read(bytes,&broken,&received)==25 && !broken && !memcmp(bytes,frame,25));
    tick=33;
    assert(sbus_uart_read(bytes,&broken,&received)==0 && broken);
    sbus_uart_error();
    tick=34;
    assert(sbus_uart_read(bytes,&broken,&received)==0 && broken && dma.state==HAL_DMA_STATE_BUSY);
    dma.state=HAL_DMA_STATE_READY; huart5.RxState=HAL_UART_STATE_READY;
    assert(sbus_uart_read(bytes,&broken,&received)==0 && broken && wr==0);
    assert(wakes>=5 && sbus_uart_stats().full==1 && sbus_uart_stats().errors==1);

    remote_state_t state={0};
    decoded=(sbus_frame_t){0};
    memcpy(decoded.ch,ch,sizeof(ch));
    for (unsigned i=0;i<3;++i) remote_decode(&state,&remote_config,&decoded,UINT32_MAX-2U);
    assert(state.valid && state.mode==2 && state.vx_ref==remote_config.max_speed);
    decoded.ch[1]=353;
    decoded.ch[4]=353;
    remote_decode(&state,&remote_config,&decoded,UINT32_MAX);
    assert(state.valid && state.mode==2 && state.vx_ref<0);
    remote_decode(&state,&remote_config,&decoded,0);
    remote_decode(&state,&remote_config,&decoded,1);
    assert(state.mode==0);
    decoded.ch[8]=1695; remote_decode(&state,&remote_config,&decoded,2);
    assert(state.estop && state.vx_ref==0);
    decoded.ch[8]=353; decoded.lost=true;
    remote_decode(&state,&remote_config,&decoded,3);
    assert(state.estop && !state.valid && state.stamp==2);
    decoded.lost=false; decoded.failsafe=true;
    remote_decode(&state,&remote_config,&decoded,4);
    assert(state.failsafe && state.connected && state.stamp==2);
    remote_expire(&state,&remote_config,105,false);
    assert(!state.connected && !state.valid && state.estop);
    decoded.failsafe=false; decoded.ch[1]=1030;
    for (unsigned i=0;i<3;++i) remote_decode(&state,&remote_config,&decoded,110+i);
    assert(!state.estop && state.valid && state.vx_ref==0);
    for(int j=-1;j<=1;j++){decoded.ch[0]=1024-671*j;decoded.ch[1]=decoded.ch[2]=1024+671*j;remote_decode(&state,&remote_config,&decoded,114+j);assert(state.height_axis==j && state.yaw_axis==j && state.vx_ref==.5f*j);}
    assert(app_remote_register(sbus_uart_read, sbus_uart_stats, motor_permission, HAL_GetTick));
    assert(sbus_uart_register(app_remote_notify));
    app_remote_snapshot_t snapshot;
    assert(app_remote_read(&snapshot,sizeof(snapshot)-1) == -EINVAL);
    ch[8]=1695;
    pack(frame,ch,0);
    for (unsigned i=0;i<3;++i) {
        tick+=5;
        write_bytes(frame,25);
        event(HAL_UART_RXEVENT_IDLE);
        process_remote();
    }
    assert(app_remote_read(&snapshot,sizeof(snapshot)) == (int)sizeof(snapshot));
    assert(snapshot.good==3 && snapshot.estop && !snapshot.verified && !motor_estop && !motor_allowed);
    tick+=101;
    process_remote();
    assert(app_remote_read(&snapshot,sizeof(snapshot)) == (int)sizeof(snapshot));
    assert(!snapshot.connected && !snapshot.valid && snapshot.vx_ref==0);
    puts("PASS remote APP: injected stream, read contract, configuration gate, loss");
    frame[24]=1;
    assert(!sbus_decode(frame,&decoded));
    puts("PASS SBUS byte layout, truncation, DMA HT/TC/IDLE wrap, overrun, UART error, mode stability, velocity, loss and emergency");
}
