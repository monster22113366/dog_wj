#include "usb_ecm.h"
#include "rtthread.h"
#include "main.h"
#include "tusb.h"
#include "device/dcd.h"
#include <assert.h>
#include <stdio.h>

static bool configured, connected, suspended, pending, send_fails;
static unsigned irq, depth, notified, renewals, frames;
static uint32_t gate, tick, event;
g4_rng_t rng;
unsigned oscillator_ready, rng_resets;
uint8_t tud_network_mac_address[6] = {2,0x44};

void tud_event_hook_cb(uint8_t, uint32_t, bool);
void tud_ecm_data_alt_cb(bool);
void tud_mount_cb(void);
void tud_umount_cb(void);
bool tud_network_recv_cb(const uint8_t *, uint16_t);
void OTG_HS_IRQHandler(void);

rt_tick_t rt_tick_get(void) { return tick; }
rt_base_t rt_hw_interrupt_disable(void) { unsigned saved=irq; irq=1; return saved; }
void rt_hw_interrupt_enable(rt_base_t saved) { irq=(unsigned)saved; }
void rt_interrupt_enter(void) { ++depth; }
void rt_interrupt_leave(void) { assert(depth == 1); --depth; }

int HAL_RCCEx_PeriphCLKConfig(RCC_PeriphCLKInitTypeDef *p)
{
    assert(p->UsbClockSelection == RCC_USBCLKSOURCE_PLL3);
    assert(24000000U/p->PLL3.PLL3M * p->PLL3.PLL3N / p->PLL3.PLL3Q == 48000000U);
    assert(p->PLL3.PLL3RGE == RCC_PLL3VCIRANGE_2);
    return HAL_OK;
}
void HAL_NVIC_SetPriority(unsigned n, unsigned p, unsigned sub) { assert(n==OTG_HS_IRQn && p==7 && sub==0); }
void HAL_GPIO_Init(int port, GPIO_InitTypeDef *p) { assert(port==GPIOA && p->Pin==(GPIO_PIN_11|GPIO_PIN_12) && p->Alternate==10); }
void HAL_PWREx_EnableUSBVoltageDetector(void) {}
uint32_t HAL_GetTick(void) { return tick; }
uint32_t HAL_GetUIDw0(void) { return 0x01233456; }
uint32_t HAL_GetUIDw1(void) { return 12; }
uint32_t HAL_GetUIDw2(void) { return 21; }

bool tud_configure(unsigned rp, unsigned id, const tud_configure_dwc2_t *c) { return rp==0 && id==TUD_CFGID_DWC2 && !c->vbus_sensing; }
bool tusb_init(unsigned rp,const tusb_rhport_init_t *c) { return rp==0 && c->role==TUSB_ROLE_DEVICE && c->speed==TUSB_SPEED_FULL; }
void tud_task_ext(unsigned wait, bool in_isr) { assert(wait==0 && !in_isr); }
bool tud_task_event_ready(void) { return pending; }
bool tud_connected(void) { return connected; }
bool tud_mounted(void) { return configured; }
bool tud_suspended(void) { return suspended; }
bool tud_ready(void) { return configured && !suspended; }
void tud_network_recv_renew(void) { ++renewals; }
bool tud_network_can_xmit(uint16_t size) { return size != 0; }
bool tud_ecm_xmit_checked(void *data, uint16_t size) { assert(data && size==14); return !send_fails; }
void tud_int_handler(unsigned rp) { assert(rp==0 && depth==1); tud_event_hook_cb(0,event,true); }

static void link(uint32_t value) { assert(irq==1); ++notified; gate=value; }
static void frame(const uint8_t *data,uint16_t size) { assert(size==14 && data[2]==42); ++frames; }

int main(void)
{
    uint8_t eth[14] = {0,0,42}, mac[6];
    assert(usb_ecm_register(frame, link) && usb_ecm_start());
    usb_ecm_device_mac(mac);
    assert(mac[0] == 2 && mac[5] != tud_network_mac_address[5]);
    rng.DR=7;
    assert(!usb_ecm_nonce() && !rng_resets && usb_ecm_status().boot_status == USB_BOOT_WAIT_CLOCK);
    oscillator_ready = 1;
    assert(!usb_ecm_nonce() && rng_resets == 1 && (rng.CR & RNG_CR_RNGEN));
    rng.SR = RNG_SR_DRDY | RNG_SR_SEIS;
    assert(!usb_ecm_nonce() && rng_resets == 1 && usb_ecm_status().boot_error == USB_BOOT_HISTORY_DISCARDED);
    rng.SR = RNG_SR_CECS | RNG_SR_CEIS | RNG_SR_DRDY;
    tick = 19;
    assert(!usb_ecm_nonce() && rng_resets == 1 && usb_ecm_status().boot_error == USB_BOOT_CLOCK_ERROR);
    tick = 20;
    assert(!usb_ecm_nonce() && rng_resets == 2);
    rng.CR = 0;
    tick = 40;
    assert(!usb_ecm_nonce() && rng_resets == 3 && (rng.CR & RNG_CR_RNGEN));
    rng.SR = RNG_SR_SECS;
    tick = 60;
    assert(!usb_ecm_nonce() && rng_resets == 4 && usb_ecm_status().boot_error == USB_BOOT_SEED_ERROR);
    rng.SR = RNG_SR_DRDY;
    rng.DR = 0;
    assert(!usb_ecm_nonce() && usb_ecm_status().boot_status == USB_BOOT_ZERO);
    rng.DR = 7;
    assert(usb_ecm_nonce()==7 && usb_ecm_status().boot_status == USB_BOOT_READY &&
           usb_ecm_status().boot_restarts == 3);
    connected=configured=true;
    tud_mount_cb();
    usb_ecm_poll();
    assert(!gate);
    tud_ecm_data_alt_cb(true);
    usb_ecm_poll();
    assert(gate==1 && notified==1);
    assert(tud_network_recv_cb(eth,sizeof(eth)) && frames==1);
    usb_ecm_poll();
    assert(renewals==1 && usb_ecm_send(eth,sizeof(eth)));
    send_fails=true;
    assert(!usb_ecm_send(eth,sizeof(eth)));
    tick=50;
    event=DCD_EVENT_SUSPEND;
    suspended=true;
    OTG_HS_IRQHandler();
    assert(!gate && usb_ecm_status().last_loss_ms==50 && usb_ecm_status().disconnects==1);
    OTG_HS_IRQHandler();
    assert(usb_ecm_status().disconnects==1 && notified==2);
    suspended=false;
    pending=true;
    usb_ecm_poll();
    assert(!gate);
    pending=false;
    usb_ecm_poll();
    assert(gate==2);
    tud_ecm_data_alt_cb(false);
    assert(!gate && usb_ecm_status().last_loss==USB_LOSS_ALT);
    tud_ecm_data_alt_cb(true);
    usb_ecm_poll();
    assert(gate==3);
    event=DCD_EVENT_BUS_RESET;
    OTG_HS_IRQHandler();
    usb_ecm_poll();
    assert(!gate && usb_ecm_status().last_loss==USB_LOSS_RESET);
    configured=connected=false;
    tud_umount_cb();
    usb_ecm_poll();
    assert(!usb_ecm_status().configured && usb_ecm_status().disconnects==3);
    puts("PASS production USB BSP with DCD substitutes: FS/PLL3Q, RNG validity, reset/suspend/alt, bounded poll and immediate loss callback");
}
