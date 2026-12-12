#include "usb_ecm.h"

#include "main.h"
#include "tusb.h"
#include "device/dcd.h"

#include <rthw.h>
#include <string.h>

static usb_ecm_t usb;
static const usb_ecm_config_t usb_config = { .irq_priority = 7 };
static usb_frame_fn receive_frame;
static usb_link_fn publish_link;

static void invalidate(uint32_t reason)
{
    rt_base_t level = rt_hw_interrupt_disable();
    ++usb.loss_event;
    if (reason == USB_LOSS_RESET || reason == USB_LOSS_UNPLUG || reason == USB_LOSS_CONFIGURATION) {
        usb.alt = false;
        usb.renew = false;
    }
    if ((usb.status.link_up || usb.status.configured) && !usb.loss_latched) {
        usb.loss_latched = true;
        ++usb.status.disconnects;
        usb.status.last_loss = reason;
        usb.status.last_loss_ms = rt_tick_get();
    }
    if (usb.status.link_up) {
        usb.status.link_up = false;
        publish_link(0);
    }
    rt_hw_interrupt_enable(level);
}

void tud_event_hook_cb(uint8_t rhport, uint32_t event, bool in_isr)
{
    (void)rhport;
    (void)in_isr;
    if (event == DCD_EVENT_BUS_RESET) invalidate(USB_LOSS_RESET);
    if (event == DCD_EVENT_UNPLUGGED) invalidate(USB_LOSS_UNPLUG);
    if (event == DCD_EVENT_SUSPEND) invalidate(USB_LOSS_SUSPEND);
}

void tud_mount_cb(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    usb.loss_latched = false;
    rt_hw_interrupt_enable(level);
}

void tud_umount_cb(void)
{
    invalidate(USB_LOSS_CONFIGURATION);
}

void tud_ecm_data_alt_cb(bool enabled)
{
    usb.alt = enabled;
    if (!enabled) {
        usb.renew = false;
        invalidate(USB_LOSS_ALT);
    }
}

void tud_network_init_cb(void)
{
    usb.renew = false;
    invalidate(USB_LOSS_CONFIGURATION);
}

bool tud_network_default_link_state_cb(void) { return true; }

bool tud_network_recv_cb(const uint8_t *src, uint16_t size)
{
    /* 批次内只暂存一帧，业务线程在 TinyUSB 回调退出后再推进 lwIP。 */
    if (usb.status.link_up && size >= 14 && size <= CFG_TUD_NET_MTU) receive_frame(src, size);
    usb.renew = true;
    return true;
}

uint16_t tud_network_xmit_cb(uint8_t *dst, void *ref, uint16_t len)
{
    memcpy(dst, ref, len);
    return len;
}

static bool start(usb_ecm_t *self)
{
    /* H723 内置 FS PHY。HSE 24 MHz /6 ×96 /8 = 48 MHz，独立于 USART 的 PLL1。 */
    RCC_PeriphCLKInitTypeDef clk = {
        .PeriphClockSelection = RCC_PERIPHCLK_USB,
        .UsbClockSelection = RCC_USBCLKSOURCE_PLL3,
        .PLL3 = {
            .PLL3M = 6, .PLL3N = 96, .PLL3P = 4, .PLL3Q = 8, .PLL3R = 4,
            .PLL3RGE = RCC_PLL3VCIRANGE_2, .PLL3VCOSEL = RCC_PLL3VCOWIDE,
        },
    };
    if (HAL_RCCEx_PeriphCLKConfig(&clk) != HAL_OK) return false;
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitTypeDef pins = {
        .Pin = GPIO_PIN_11 | GPIO_PIN_12, .Mode = GPIO_MODE_AF_PP, .Pull = GPIO_NOPULL,
        .Speed = GPIO_SPEED_FREQ_HIGH, .Alternate = GPIO_AF10_OTG1_FS,
    };
    HAL_GPIO_Init(GPIOA, &pins);
    HAL_PWREx_EnableUSBVoltageDetector();
    __HAL_RCC_USB1_OTG_HS_CLK_ENABLE();
    HAL_NVIC_SetPriority(OTG_HS_IRQn, self->config->irq_priority, 0);

    __HAL_RCC_HSI48_ENABLE();
    self->status.boot_status = USB_BOOT_WAIT_CLOCK;

    /* VBUS 接线待实机确认。总线事件与 Motor 独立租约均可撤销许可。 */
    tud_configure_dwc2_t cfg = CFG_TUD_CONFIGURE_DWC2_DEFAULT;
    cfg.vbus_sensing = false;
    const tusb_rhport_init_t init = { .role = TUSB_ROLE_DEVICE, .speed = TUSB_SPEED_FULL };
    return tud_configure(0, TUD_CFGID_DWC2, &cfg) && tusb_init(0, &init);
}

static void poll(usb_ecm_t *self)
{
    rt_base_t level = rt_hw_interrupt_disable();
    uint32_t initial = self->loss_event;
    rt_hw_interrupt_enable(level);
    tud_task_ext(0, false);

    level = rt_hw_interrupt_disable();
    self->status.connected = tud_connected();
    self->status.configured = tud_mounted();
    self->status.suspended = tud_suspended();
    bool ready = self->alt && tud_ready();
    if (!ready && self->status.link_up) invalidate(USB_LOSS_CONFIGURATION);
    if (ready && !self->status.link_up && initial == self->loss_event && !tud_task_event_ready()) {
        if (++self->status.generation == 0) ++self->status.generation;
        self->status.link_up = true;
        self->loss_latched = false;
        publish_link(self->status.generation);
    }
    bool renew = self->status.link_up && self->renew;
    if (renew) self->renew = false;
    rt_hw_interrupt_enable(level);
    if (renew) tud_network_recv_renew();
}

static bool send(usb_ecm_t *self, const uint8_t *frame, uint16_t size)
{
    return self->status.link_up && tud_ready() && size <= CFG_TUD_NET_MTU &&
           tud_network_can_xmit(size) && tud_ecm_xmit_checked((void *)frame, size);
}

static usb_ecm_status_t status(usb_ecm_t *self)
{
    rt_base_t level = rt_hw_interrupt_disable();
    usb_ecm_status_t snapshot = self->status;
    rt_hw_interrupt_enable(level);
    return snapshot;
}

static bool restart_rng(usb_ecm_t *self, uint32_t now)
{
    enum { RNG_RETRY_MS = 20 };
    if (self->rng_started && now - self->rng_since < RNG_RETRY_MS) return false;
    __HAL_RCC_RNG_CONFIG(RCC_RNGCLKSOURCE_HSI48);
    __HAL_RCC_RNG_CLK_ENABLE();
    __HAL_RCC_RNG_FORCE_RESET();
    __HAL_RCC_RNG_RELEASE_RESET();
    SET_BIT(RNG->CR, RNG_CR_RNGEN);
    if (self->rng_started) ++self->status.boot_restarts;
    self->rng_started = true;
    self->rng_since = now;
    return true;
}

static uint32_t nonce(usb_ecm_t *self)
{
    /* 每次调用最多处理一次采样或复位，USB 与控制线程无需等待随机数。 */
    usb_ecm_status_t *status = &self->status;
    const uint32_t now = rt_tick_get();
    if (!__HAL_RCC_GET_FLAG(RCC_FLAG_HSI48RDY)) {
        status->boot_status = status->boot_error = USB_BOOT_WAIT_CLOCK;
        return 0;
    }
    if (!self->rng_started || status->boot_status == USB_BOOT_WAIT_CLOCK) {
        if (restart_rng(self, now)) status->boot_status = USB_BOOT_WAIT_DATA;
        return 0;
    }

    uint32_t sr = RNG->SR;
    const uint32_t error_flags = RNG_SR_CECS | RNG_SR_SECS | RNG_SR_CEIS | RNG_SR_SEIS;
    bool sampled = !(sr & error_flags) && (RNG->CR & RNG_CR_RNGEN) && (sr & RNG_SR_DRDY);
    uint32_t id = 0;
    if (sampled) {
        id = RNG->DR;
        sr = RNG->SR;
    }
    if (sr & (RNG_SR_CECS | RNG_SR_SECS)) {
        status->boot_status = status->boot_error =
            (sr & RNG_SR_CECS) ? USB_BOOT_CLOCK_ERROR : USB_BOOT_SEED_ERROR;
    } else if (sr & (RNG_SR_CEIS | RNG_SR_SEIS)) {
        /* 外设复位清历史标志，并丢弃错误期间积留的全部数据。 */
        status->boot_status = status->boot_error = USB_BOOT_HISTORY_DISCARDED;
    } else if (sampled) {
        if (id) {
            status->boot_status = USB_BOOT_READY;
            return id;
        }
        status->boot_status = status->boot_error = USB_BOOT_ZERO;
    } else {
        status->boot_status = USB_BOOT_WAIT_DATA;
    }
    if (restart_rng(self, now) && status->boot_status == USB_BOOT_WAIT_DATA) {
        status->boot_error = USB_BOOT_WAIT_DATA;
    }
    return 0;
}

static const usb_ecm_ops_t usb_ops = { start, poll, send, status, nonce };

bool usb_ecm_register(usb_frame_fn frame, usb_link_fn link)
{
    if (!frame || !link) return false;
    usb.ops = &usb_ops;
    usb.config = &usb_config;
    receive_frame = frame;
    publish_link = link;
    uint32_t id = HAL_GetUIDw0() ^ HAL_GetUIDw1() ^ HAL_GetUIDw2();
    for (unsigned i = 0; i < 4; ++i) tud_network_mac_address[i + 2] = (uint8_t)(id >> (8 * i));
    return true;
}

void usb_ecm_device_mac(uint8_t mac[6])
{
    memcpy(mac, tud_network_mac_address, 6);
    mac[5] ^= 1;
}

bool usb_ecm_start(void) { return usb.ops->start(&usb); }
void usb_ecm_poll(void) { usb.ops->poll(&usb); }
bool usb_ecm_send(const uint8_t *frame, uint16_t size) { return usb.ops->send(&usb, frame, size); }
usb_ecm_status_t usb_ecm_status(void) { return usb.ops->status(&usb); }
uint32_t usb_ecm_nonce(void) { return usb.ops->nonce(&usb); }

void OTG_HS_IRQHandler(void)
{
    rt_interrupt_enter();
    tud_int_handler(0);
    rt_interrupt_leave();
}

uint32_t tusb_time_millis_api(void) { return HAL_GetTick(); }
